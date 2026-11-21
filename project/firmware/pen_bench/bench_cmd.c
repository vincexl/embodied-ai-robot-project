// bench_cmd.c: command parser and JSON status for the bench firmware (Claude-written).
#include "bench_cmd.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico/time.h"

#include "bench_log.h"
#include "bench_stage.h"
#include "bench_config.h"

const char BENCH_HELP[] =
    "commands: home | up | down | jog <steps> | goto <position> | stop | clear\n"
    "          cycle <count> [dwell_ms]\n"
    "          rate <steps/s> | run <%> | hold <%> | idle off|hold|brake\n"
    "          level 0|1 | debounce <readings> | invert 0|1 | span <steps> | press <steps>\n"
    "          micro 1|2|4|8|16 | status\n"
    "positions are steps from the top edge (pen up); + is toward the paper.\n"
    "up/down seek the top/bottom edge of the limiter window; span 0 = learn it on the next down";

static bool reply_with(char *reply, size_t size, const char *refused, const char *ok_text) {
    snprintf(reply, size, "%s", refused ? refused : ok_text);
    return refused == NULL;
}

bool bench_command(const char *line, char *reply, size_t size) {
    char word[16] = "", text[16] = "";
    long a = 0, b = 0, c = 0;   // c only catches the old 3-number cycle
    int n = sscanf(line, "%15s %ld %ld %ld", word, &a, &b, &c);
    if (n < 1) {
        snprintf(reply, size, "empty command");
        return false;
    }
    int args = n - 1;

    if (!strcmp(word, "help")) {
        snprintf(reply, size, "%s", BENCH_HELP);
        return true;
    }
    if (!strcmp(word, "status")) {
        stage_status_t s;
        stage_status(&s);
        snprintf(reply, size, "%s (%s), %s, position %ld, span %ld, beam %s (GP19 = %d)%s%s",
                 stage_job_name(s.job), s.phase, s.homed ? "homed" : "not homed",
                 (long) s.position, (long) s.span, s.blocked ? "BLOCKED" : "clear", s.sensor_raw,
                 s.fault[0] ? ", FAULT: " : "", s.fault);
        return true;
    }
    if (!strcmp(word, "stop")) {
        stage_stop();
        snprintf(reply, size, "stopped");
        return true;
    }
    if (!strcmp(word, "clear")) {
        stage_clear_fault();
        snprintf(reply, size, "fault cleared");
        return true;
    }
    if (!strcmp(word, "home")) {
        return reply_with(reply, size, stage_home(), "homing");
    }
    if (!strcmp(word, "up")) {
        return reply_with(reply, size, stage_up(), "going up to the top edge");
    }
    if (!strcmp(word, "down")) {
        return reply_with(reply, size, stage_down(), "going down to the bottom edge");
    }
    if (!strcmp(word, "jog") && args >= 1) {
        return reply_with(reply, size, stage_jog((int32_t) a), "jogging");
    }
    if (!strcmp(word, "goto") && args >= 1) {
        return reply_with(reply, size, stage_goto((int32_t) a), "moving");
    }
    if (!strcmp(word, "cycle") && args >= 1) {
        if (args >= 3) {
            snprintf(reply, size, "cycle takes <count> [dwell_ms]: down is now the bottom edge");
            return false;
        }
        return reply_with(reply, size, stage_cycle((int32_t) a, args >= 2 ? (int32_t) b : 500),
                          "cycle test started");
    }
    if (!strcmp(word, "rate") && args >= 1) {
        return reply_with(reply, size, stage_set_rate((int32_t) a), "rate set");
    }
    if (!strcmp(word, "run") && args >= 1) {
        return reply_with(reply, size, stage_set_run((int32_t) a), "run duty set");
    }
    if (!strcmp(word, "hold") && args >= 1) {
        return reply_with(reply, size, stage_set_hold((int32_t) a), "hold duty set");
    }
    if (!strcmp(word, "level") && args >= 1) {
        return reply_with(reply, size, stage_set_level((int32_t) a), "sensor level set");
    }
    if (!strcmp(word, "debounce") && args >= 1) {
        return reply_with(reply, size, stage_set_debounce((int32_t) a), "debounce set");
    }
    if (!strcmp(word, "invert") && args >= 1) {
        return reply_with(reply, size, stage_set_invert((int32_t) a), "direction set");
    }
    if (!strcmp(word, "span") && args >= 1) {
        return reply_with(reply, size, stage_set_span((int32_t) a), "span set");
    }
    if (!strcmp(word, "micro") && args >= 1) {
        return reply_with(reply, size, stage_set_micro((int32_t) a), "microsteps set");
    }
    if (!strcmp(word, "press") && args >= 1) {
        return reply_with(reply, size, stage_set_press((int32_t) a), "press set");
    }
    if (!strcmp(word, "idle") && sscanf(line, "%*s %15s", text) == 1) {
        idle_mode_t mode;
        if (!strcmp(text, "off")) {
            mode = IDLE_OFF;
        } else if (!strcmp(text, "hold")) {
            mode = IDLE_HOLD;
        } else if (!strcmp(text, "brake")) {
            mode = IDLE_BRAKE;
        } else {
            snprintf(reply, size, "idle must be off, hold or brake");
            return false;
        }
        return reply_with(reply, size, stage_set_idle(mode), "idle mode set");
    }
    snprintf(reply, size, "not understood: \"%s\"; type help", line);
    return false;
}

// ---------- JSON ----------
typedef struct {
    char *out;
    size_t size, length;
} json_t;

static void put(json_t *j, const char *format, ...) {
    if (j->length >= j->size) {
        return;
    }
    va_list args;
    va_start(args, format);
    int w = vsnprintf(j->out + j->length, j->size - j->length, format, args);
    va_end(args);
    if (w > 0) {
        j->length += (size_t) w;
        if (j->length >= j->size) {
            j->length = j->size - 1;
        }
    }
}

// A JSON string; our own messages never hold control characters, so only quotes
// and backslashes need care.
static void put_string(json_t *j, const char *s) {
    put(j, "\"");
    for (; *s; s++) {
        put(j, (*s == '"' || *s == '\\') ? "'" : "%c", *s);
    }
    put(j, "\"");
}

static void put_errors(json_t *j, const char *name, const stage_errors_t *e) {
    put(j, ",\"%s\":{\"last\":%ld,\"max\":%ld,\"count\":%ld,\"history\":[", name,
        (long) e->last, (long) e->max, (long) e->count);
    for (int32_t i = 0; i < e->history_length; i++) {
        put(j, "%s%ld", i ? "," : "", (long) e->history[i]);
    }
    put(j, "]}");
}

size_t bench_status_json(char *out, size_t size, uint32_t since) {
    stage_status_t s;
    stage_status(&s);
    json_t j = {out, size, 0};

    put(&j, "{\"job\":\"%s\",\"phase\":", stage_job_name(s.job));
    put_string(&j, s.phase);
    put(&j, ",\"homed\":%s,\"position\":%ld,\"target\":%ld,\"sensor_raw\":%d,\"blocked\":%s",
        s.homed ? "true" : "false", (long) s.position, (long) s.target, s.sensor_raw,
        s.blocked ? "true" : "false");
    put(&j, ",\"rate\":%ld,\"run\":%ld,\"hold\":%ld,\"idle\":\"%s\",\"level\":%d,\"debounce\":%ld,"
            "\"invert\":%s,\"span\":%ld,\"press\":%ld,\"micro\":%ld",
        (long) s.rate_hz, (long) s.run_percent, (long) s.hold_percent, stage_idle_name(s.idle),
        s.level, (long) s.debounce, s.invert ? "true" : "false", (long) s.span, (long) s.press, (long) s.micro);
    put(&j, ",\"cycle_done\":%ld,\"cycle_total\":%ld", (long) s.cycle_done, (long) s.cycle_total);
    put_errors(&j, "top", &s.top);
    put_errors(&j, "bottom", &s.bottom);
    put(&j, ",\"steps_total\":%lu,\"fault\":", (unsigned long) s.steps_total);
    put_string(&j, s.fault);
    put(&j, ",\"config\":{\"steps_per_mm\":%.3f,\"stroke\":%d,\"span\":%d,\"press\":%d,\"complete\":%d}",
        (double) PEN_STEPS_PER_MM, PEN_STROKE_STEPS, PEN_SPAN_STEPS, PEN_PRESS_STEPS, PEN_CONFIG_COMPLETE);
    put(&j, ",\"uptime_ms\":%lu", (unsigned long) to_ms_since_boot(get_absolute_time()));

    uint32_t count = blog_count();
    uint32_t first = count > BLOG_SIZE ? count - BLOG_SIZE : 0;
    if (since > first) {
        first = since;
    }
    put(&j, ",\"event_count\":%lu,\"events\":[", (unsigned long) count);
    char text[BLOG_LENGTH];
    bool comma = false;
    for (uint32_t i = first; i < count; i++) {
        if (blog_get(i, text, sizeof text)) {
            put(&j, "%s[%lu,", comma ? "," : "", (unsigned long) i);
            put_string(&j, text);
            put(&j, "]");
            comma = true;
        }
    }
    put(&j, "]}");
    return j.length;
}
