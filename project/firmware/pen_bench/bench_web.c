// bench_web.c: tiny HTTP server for the bench page (Claude-written, 2026-11-19).
//
// One request per connection ("Connection: close"). Responses larger than the
// TCP send buffer are fed out in pieces from the sent callback. The page itself
// is sent straight from flash; status and command replies are built in a
// per-connection buffer.

#include "bench_web.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lwip/tcp.h"
#include "pico/cyw43_arch.h"

#include "bench_cmd.h"
#include "page_html.h"

#define MAX_CONNECTIONS 4
#define REQUEST_SIZE 768
#define BODY_SIZE 6144
#define HEADER_SIZE 192
#define POLL_INTERVAL 4         // lwIP poll ticks of 0.5 s
#define MAX_IDLE_POLLS 10       // drop a connection that has done nothing for 5 s

typedef struct {
    bool used;
    struct tcp_pcb *pcb;
    char request[REQUEST_SIZE];
    size_t request_length;
    bool responded;
    char header[HEADER_SIZE];
    char body[BODY_SIZE];
    // what is left to send: the header, then either `body` or the page in flash
    const uint8_t *parts[2];
    size_t left[2];
    bool copy[2];
    int idle_polls;
} connection_t;

static connection_t connections[MAX_CONNECTIONS];
static struct tcp_pcb *listener;
static uint32_t requests;

static void release(connection_t *c, bool pcb_alive) {
    if (c->pcb && pcb_alive) {
        tcp_arg(c->pcb, NULL);
        tcp_recv(c->pcb, NULL);
        tcp_sent(c->pcb, NULL);
        tcp_err(c->pcb, NULL);
        tcp_poll(c->pcb, NULL, 0);
        if (tcp_close(c->pcb) != ERR_OK) {
            tcp_abort(c->pcb);
        }
    }
    c->pcb = NULL;
    c->used = false;
}

// Queue as much of the response as the send buffer takes; close when all is queued.
static void send_more(connection_t *c) {
    for (int i = 0; i < 2; i++) {
        while (c->left[i] > 0) {
            u16_t room = tcp_sndbuf(c->pcb);
            if (room == 0) {
                tcp_output(c->pcb);
                return;     // continue from the sent callback
            }
            u16_t n = (u16_t) (c->left[i] < room ? c->left[i] : room);
            err_t e = tcp_write(c->pcb, c->parts[i], n, c->copy[i] ? TCP_WRITE_FLAG_COPY : 0);
            if (e == ERR_MEM) {
                tcp_output(c->pcb);
                return;
            }
            if (e != ERR_OK) {
                release(c, true);
                return;
            }
            c->parts[i] += n;
            c->left[i] -= n;
        }
    }
    tcp_output(c->pcb);
    release(c, true);       // tcp_close still sends everything queued, then FIN
}

static void respond(connection_t *c, const char *status, const char *type,
                    const uint8_t *body, size_t length, bool copy) {
    int h = snprintf(c->header, sizeof c->header,
                     "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                     "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                     status, type, (unsigned) length);
    c->parts[0] = (const uint8_t *) c->header;
    c->left[0] = (size_t) h;
    c->copy[0] = true;
    c->parts[1] = body;
    c->left[1] = length;
    c->copy[1] = copy;
    c->responded = true;
    send_more(c);
}

static int hex_value(char ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}

// Copy the value of query parameter `name` from `query`, URL-decoded.
static bool query_value(const char *query, const char *name, char *out, size_t size) {
    size_t name_length = strlen(name);
    const char *p = query;
    while (p && *p) {
        if (!strncmp(p, name, name_length) && p[name_length] == '=') {
            p += name_length + 1;
            size_t n = 0;
            while (*p && *p != '&' && n + 1 < size) {
                if (*p == '+') {
                    out[n++] = ' ';
                    p++;
                } else if (*p == '%' && hex_value(p[1]) >= 0 && hex_value(p[2]) >= 0) {
                    out[n++] = (char) (hex_value(p[1]) * 16 + hex_value(p[2]));
                    p += 3;
                } else {
                    out[n++] = *p++;
                }
            }
            out[n] = '\0';
            return true;
        }
        p = strchr(p, '&');
        if (p) {
            p++;
        }
    }
    return false;
}

static void json_escape(char *out, size_t size, const char *s) {
    size_t n = 0;
    for (; *s && n + 3 < size; s++) {
        if (*s == '"' || *s == '\\') {
            out[n++] = '\\';
            out[n++] = *s;
        } else if (*s == '\n') {
            out[n++] = '\\';
            out[n++] = 'n';
        } else if ((unsigned char) *s >= 0x20) {
            out[n++] = *s;
        }
    }
    out[n] = '\0';
}

static void handle_request(connection_t *c) {
    requests++;
    char method[8], target[REQUEST_SIZE];
    if (sscanf(c->request, "%7s %767s", method, target) != 2 || strcmp(method, "GET") != 0) {
        static const char text[] = "only GET is supported\n";
        respond(c, "405 Method Not Allowed", "text/plain", (const uint8_t *) text, sizeof text - 1, false);
        return;
    }
    char *query = strchr(target, '?');
    if (query) {
        *query++ = '\0';
    }

    if (!strcmp(target, "/") || !strcmp(target, "/index.html")) {
        respond(c, "200 OK", "text/html; charset=utf-8", PAGE_HTML, PAGE_HTML_LENGTH, false);
        return;
    }
    if (!strcmp(target, "/api/status")) {
        char value[16];
        uint32_t since = (query && query_value(query, "since", value, sizeof value))
                             ? (uint32_t) strtoul(value, NULL, 10) : 0;
        size_t n = bench_status_json(c->body, sizeof c->body, since);
        respond(c, "200 OK", "application/json", (const uint8_t *) c->body, n, true);
        return;
    }
    if (!strcmp(target, "/api/cmd")) {
        char line[96], reply[400], escaped[600];
        if (!query || !query_value(query, "c", line, sizeof line)) {
            snprintf(c->body, sizeof c->body, "{\"ok\":false,\"msg\":\"missing ?c=command\"}");
        } else {
            bool ok = bench_command(line, reply, sizeof reply);
            json_escape(escaped, sizeof escaped, reply);
            snprintf(c->body, sizeof c->body, "{\"ok\":%s,\"msg\":\"%s\"}", ok ? "true" : "false", escaped);
        }
        respond(c, "200 OK", "application/json", (const uint8_t *) c->body, strlen(c->body), true);
        return;
    }
    static const char text[] = "not found\n";
    respond(c, "404 Not Found", "text/plain", (const uint8_t *) text, sizeof text - 1, false);
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    connection_t *c = arg;
    (void) err;
    if (p == NULL) {            // the browser closed its side
        release(c, true);
        return ERR_OK;
    }
    if (!c->responded) {
        size_t room = sizeof c->request - 1 - c->request_length;
        size_t n = p->tot_len < room ? p->tot_len : room;
        pbuf_copy_partial(p, c->request + c->request_length, (u16_t) n, 0);
        c->request_length += n;
        c->request[c->request_length] = '\0';
    }
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    c->idle_polls = 0;
    // The first line holds everything this server needs.
    if (!c->responded && (strstr(c->request, "\r\n") || c->request_length >= sizeof c->request - 1)) {
        handle_request(c);
    }
    return ERR_OK;
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t length) {
    connection_t *c = arg;
    (void) pcb;
    (void) length;
    c->idle_polls = 0;
    if (c->used) {
        send_more(c);
    }
    return ERR_OK;
}

static err_t on_poll(void *arg, struct tcp_pcb *pcb) {
    connection_t *c = arg;
    (void) pcb;
    if (++c->idle_polls >= MAX_IDLE_POLLS) {
        tcp_arg(pcb, NULL);
        tcp_abort(pcb);
        c->pcb = NULL;
        c->used = false;
        return ERR_ABRT;
    }
    if (c->responded) {
        send_more(c);
    }
    return ERR_OK;
}

static void on_error(void *arg, err_t err) {
    connection_t *c = arg;
    (void) err;
    if (c) {
        release(c, false);      // lwIP has already freed the pcb
    }
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    (void) arg;
    if (err != ERR_OK || pcb == NULL) {
        return ERR_VAL;
    }
    connection_t *c = NULL;
    for (int i = 0; i < MAX_CONNECTIONS; i++) {
        if (!connections[i].used) {
            c = &connections[i];
            break;
        }
    }
    if (c == NULL) {            // all busy: the browser will retry
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    memset(c, 0, sizeof *c);
    c->used = true;
    c->pcb = pcb;
    tcp_arg(pcb, c);
    tcp_recv(pcb, on_recv);
    tcp_sent(pcb, on_sent);
    tcp_err(pcb, on_error);
    tcp_poll(pcb, on_poll, POLL_INTERVAL);
    tcp_nagle_disable(pcb);
    return ERR_OK;
}

bool bench_web_init(uint16_t port) {
    cyw43_arch_lwip_begin();
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    bool ok = pcb != NULL && tcp_bind(pcb, IP_ANY_TYPE, port) == ERR_OK;
    if (ok) {
        listener = tcp_listen_with_backlog(pcb, MAX_CONNECTIONS);
        ok = listener != NULL;
    }
    if (ok) {
        tcp_accept(listener, on_accept);
    } else if (pcb != NULL) {
        tcp_close(pcb);
    }
    cyw43_arch_lwip_end();
    return ok;
}

uint32_t bench_web_requests(void) {
    return requests;
}
