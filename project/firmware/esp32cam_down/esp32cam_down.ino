// Downward ESP32-CAM for the line-marking robot (VS-1): MJPEG stream + photos.
//
// Claude-written (2026-11-20), from the Module 8 photo server
// (module-8-sensor-fusion/firmware/esp32cam_camera). Changes from that version:
//   - a continuous MJPEG stream on port 81, so the ROS node gets ~15-25 frames/s
//     instead of the ~5-10 a /capture poll manages (new TCP connection and a
//     discarded frame per photo);
//   - smaller frames: QVGA (320 x 240) JPEG, sensor in grayscale mode (smaller
//     JPEGs; the line detector only needs brightness);
//   - the flash LED dimmable (PWM) to light the floor under the robot;
//   - each stream part carries X-Timestamp-Ms (ESP32 millis) for latency checks.
//
// Endpoints:
//   http://CAMERA_IP:81/stream          MJPEG stream (multipart/x-mixed-replace)
//   http://CAMERA_IP/capture            one fresh JPEG (?flash=1 for full LED)
//   http://CAMERA_IP/led?duty=40        LED brightness 0-255 (stays set)
//   http://CAMERA_IP/status             sensor, frame size, LED, Wi-Fi, counters (JSON)
//   http://CAMERA_IP/                   preview page with the live stream
//
// Board: AI Thinker ESP32-CAM (OV2640 or OV3660). Build with PlatformIO
// (platformio.ini here) or the Arduino IDE (board "AI Thinker ESP32-CAM",
// Espressif Arduino core 3.x). Copy wifi_config.example.h to wifi_config.h first.

#include <Arduino.h>
#include <WiFi.h>

#include "esp_camera.h"
#include "esp_http_server.h"

#include "wifi_config.h"   // WIFI_SSID and WIFI_PASSWORD (git-ignored; see the example file)

// ===== Settings =====
#define CAMERA_FRAME_SIZE FRAMESIZE_QVGA   // 320 x 240; FRAMESIZE_VGA for 640 x 480
#define CAMERA_JPEG_QUALITY 12             // 0-63, lower = better quality, bigger frame
#define CAMERA_GRAYSCALE 1                 // 1 = sensor grayscale effect
#define CAMERA_VFLIP 1                     // flip if the image is upside down
#define CAMERA_HMIRROR 0                   // mirror if left-right is swapped
#define LED_DUTY_AT_BOOT 0                 // 0-255; set the working value with /led
#define STREAM_PORT 81

// ===== AI Thinker ESP32-CAM pins =====
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_LED_GPIO_NUM 4

static httpd_handle_t web_server = NULL;
static httpd_handle_t stream_server = NULL;
static uint32_t photos_served = 0;
static uint32_t stream_frames = 0;
static int led_duty = LED_DUTY_AT_BOOT;
static int frame_width = 320;
static int frame_height = 240;

#define PART_BOUNDARY "frame"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp-Ms: %lu\r\n\r\n";

static void set_led(int duty) {
    led_duty = constrain(duty, 0, 255);
    ledcWrite(FLASH_LED_GPIO_NUM, led_duty);
}

static bool start_camera() {
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = CAMERA_FRAME_SIZE;
    config.jpeg_quality = CAMERA_JPEG_QUALITY;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;   // always the newest frame: low latency
    if (!psramFound()) {
        Serial.println("No PSRAM found: check the board setting (AI Thinker ESP32-CAM).");
        config.fb_count = 1;
        config.fb_location = CAMERA_FB_IN_DRAM;
    }
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x. Check the ribbon cable.\n", err);
        return false;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (s->id.PID == OV3660_PID) {
        s->set_brightness(s, 1);             // Espressif's OV3660 starting values
        s->set_saturation(s, -2);
    }
    s->set_framesize(s, CAMERA_FRAME_SIZE);  // the OV3660 fix-ups above can reset it
    s->set_vflip(s, CAMERA_VFLIP);
    s->set_hmirror(s, CAMERA_HMIRROR);
#if CAMERA_GRAYSCALE
    s->set_special_effect(s, 2);             // 2 = grayscale on OV2640/OV3660
#endif
    camera_fb_t *fb = esp_camera_fb_get();   // read back the real size
    if (fb) {
        frame_width = fb->width;
        frame_height = fb->height;
        esp_camera_fb_return(fb);
    }
    Serial.printf("Camera ready: sensor 0x%x, %d x %d JPEG.\n", s->id.PID, frame_width,
                  frame_height);
    return true;
}

// A photo taken AFTER this call started, not one waiting in the buffer.
static camera_fb_t *take_fresh_photo() {
    camera_fb_t *old = esp_camera_fb_get();
    if (old) {
        esp_camera_fb_return(old);
    }
    return esp_camera_fb_get();
}

static esp_err_t capture_handler(httpd_req_t *req) {
    bool flash = false;
    char query[32];
    char value[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "flash", value, sizeof(value)) == ESP_OK) {
        flash = atoi(value) == 1;
    }
    int saved = led_duty;
    if (flash) {
        set_led(255);
        delay(150);   // let the auto exposure adjust to the light
    }
    camera_fb_t *fb = take_fresh_photo();
    if (flash) {
        set_led(saved);
    }
    if (!fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t result = httpd_resp_send(req, (const char *) fb->buf, fb->len);
    esp_camera_fb_return(fb);
    photos_served++;
    return result;
}

// Runs until the client disconnects; the stream server has its own task, so
// /capture, /led and /status on port 80 keep answering.
static esp_err_t stream_handler(httpd_req_t *req) {
    char part[128];
    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    while (res == ESP_OK) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            Serial.println("Stream: frame grab failed.");
            res = ESP_FAIL;
            break;
        }
        size_t n = snprintf(part, sizeof(part), STREAM_PART, (unsigned) fb->len,
                            (unsigned long) millis());
        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, part, n);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *) fb->buf, fb->len);
        }
        esp_camera_fb_return(fb);
        stream_frames++;
    }
    return res;
}

static esp_err_t led_handler(httpd_req_t *req) {
    char query[32];
    char value[8];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "duty", value, sizeof(value)) == ESP_OK) {
        set_led(atoi(value));
    }
    char json[32];
    snprintf(json, sizeof(json), "{\"led_duty\":%d}", led_duty);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t status_handler(httpd_req_t *req) {
    sensor_t *s = esp_camera_sensor_get();
    char json[256];
    snprintf(json, sizeof(json),
             "{\"sensor_id\":\"0x%x\",\"width\":%d,\"height\":%d,\"grayscale\":%d,"
             "\"jpeg_quality\":%d,\"led_duty\":%d,\"rssi_dbm\":%d,\"photos_served\":%lu,"
             "\"stream_frames\":%lu,\"uptime_ms\":%lu}",
             s ? s->id.PID : 0, frame_width, frame_height, CAMERA_GRAYSCALE,
             CAMERA_JPEG_QUALITY, led_duty, WiFi.RSSI(), (unsigned long) photos_served,
             (unsigned long) stream_frames, (unsigned long) millis());
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t index_handler(httpd_req_t *req) {
    static const char page[] =
        "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width'>"
        "<title>Downward ESP32-CAM</title></head><body style='font-family:sans-serif'>"
        "<h2>Downward camera</h2><p>LED: "
        "<input type='range' min='0' max='255' value='0' "
        "onchange=\"fetch('/led?duty='+this.value)\"></p>"
        "<img id='s' style='max-width:100%;image-rendering:pixelated'>"
        "<script>document.getElementById('s').src="
        "'http://'+location.hostname+':81/stream';</script></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_sendstr(req, page);
}

static void start_servers() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    if (httpd_start(&web_server, &config) == ESP_OK) {
        httpd_uri_t uris[] = {
            {"/", HTTP_GET, index_handler, NULL},
            {"/capture", HTTP_GET, capture_handler, NULL},
            {"/led", HTTP_GET, led_handler, NULL},
            {"/status", HTTP_GET, status_handler, NULL},
        };
        for (auto &u : uris) {
            httpd_register_uri_handler(web_server, &u);
        }
    } else {
        Serial.println("HTTP server (port 80) failed to start.");
    }
    config.server_port = STREAM_PORT;
    config.ctrl_port += 1;                   // each server needs its own control port
    if (httpd_start(&stream_server, &config) == ESP_OK) {
        httpd_uri_t stream_uri = {"/stream", HTTP_GET, stream_handler, NULL};
        httpd_register_uri_handler(stream_server, &stream_uri);
    } else {
        Serial.println("Stream server (port 81) failed to start.");
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println();
    Serial.println("Downward ESP32-CAM starting.");
    ledcAttach(FLASH_LED_GPIO_NUM, 5000, 8);   // Arduino core 3 LEDC API
    set_led(LED_DUTY_AT_BOOT);

    if (!start_camera()) {
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);   // no modem sleep: steady frame timing
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("Connecting to %s", WIFI_SSID);
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println();
    Serial.printf("Connected. Stream: http://%s:%d/stream\n", WiFi.localIP().toString().c_str(),
                  STREAM_PORT);
    start_servers();
}

void loop() {
    static uint32_t last_report = 0;
    static uint32_t last_frames = 0;
    if (millis() - last_report > 10000) {
        float fps = (stream_frames - last_frames) / ((millis() - last_report) / 1000.0f);
        last_frames = stream_frames;
        last_report = millis();
        Serial.printf("http://%s:%d/stream | %.1f frames/s | Wi-Fi %d dBm | LED %d\n",
                      WiFi.localIP().toString().c_str(), STREAM_PORT, fps, WiFi.RSSI(), led_duty);
    }
    delay(100);
}
