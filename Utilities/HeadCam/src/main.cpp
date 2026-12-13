// HeadCam: the camera in D-O's headbox, for the EKF-SLAM demo (Utilities/EKFSLAM).
//
// Streams MJPEG at http://<ip>:81/stream like the Arduino CameraWebServer example, and stamps every image:
//   X-Timestamp:  when the image was taken, on this board's clock (s since boot) -- always
//   X-Droid-Time: the same moment on the droid's clock (ms, = the droid's millis()) -- only while synchronised
//
// Clock synchronisation: the droid (NewDODroid) writes its time since boot to this board over I2C ten times a
// second (address HEADCAM_I2C_ADDR, 9 bytes: 'T', microseconds as uint64 little-endian; /1000 = its millis()). Each message is stamped with esp_timer on
// arrival; the smallest (arrival - droid time) over the last few seconds is the clock offset plus the shortest
// delivery delay, a constant of well under a millisecond. Without messages (an older droid firmware, no I2C
// connection) X-Droid-Time is left out and the laptop falls back to X-Timestamp.
//
// http://<ip>/ shows the stream, http://<ip>/status the synchronisation state as JSON.

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "HeadCamConfig.h"
#include "ClockSync.h"

// --- clock synchronisation ---------------------------------------------------------------------------------------
static portMUX_TYPE syncMux = portMUX_INITIALIZER_UNLOCKED;
static ClockSync clockSync;
static uint32_t syncBad = 0;

static void onI2CReceive(int n) {
  int64_t now = esp_timer_get_time();
  uint8_t buf[12];
  int len = 0;
  while(Wire.available() && len < (int)sizeof(buf)) buf[len++] = Wire.read();
  while(Wire.available()) Wire.read();
  if(len != 9 || buf[0] != 'T') { syncBad++; return; }
  uint64_t droidUs = 0;
  for(int i = 7; i >= 0; i--) droidUs = (droidUs << 8) | buf[1 + i];
  portENTER_CRITICAL(&syncMux);
  clockSync.received(droidUs, now);
  portEXIT_CRITICAL(&syncMux);
}

// The droid's time (us) for an esp_timer time, if synchronised
static bool toDroidUs(int64_t espUs, int64_t& droidUs) {
  portENTER_CRITICAL(&syncMux);
  bool ok = clockSync.toDroid(espUs, esp_timer_get_time(), droidUs);
  portEXIT_CRITICAL(&syncMux);
  return ok;
}

// --- camera ----------------------------------------------------------------------------------------------------
static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;   // the camera's own I2C, port 1
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = HEADCAM_XCLK_HZ;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = HEADCAM_FRAMESIZE;
  c.jpeg_quality = HEADCAM_JPEG_QUALITY;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;              // always the newest image: no backlog, no added delay
  esp_err_t err = esp_camera_init(&c);
  if(err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  Serial.printf("Camera: sensor PID 0x%x\n", s->id.PID);
  return true;
}

// --- HTTP ------------------------------------------------------------------------------------------------------
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";

static esp_err_t streamHandler(httpd_req_t* req) {
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if(res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  char part[160];
  while(true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if(!fb) { Serial.println("Camera capture failed"); res = ESP_FAIL; break; }
    int64_t espUs = (int64_t)fb->timestamp.tv_sec * 1000000 + fb->timestamp.tv_usec;   // esp_timer, frame start
    int n = snprintf(part, sizeof(part), "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %d.%06d\r\n",
                     (unsigned)fb->len, (int)fb->timestamp.tv_sec, (int)fb->timestamp.tv_usec);
    int64_t droidUs;
    if(toDroidUs(espUs, droidUs)) n += snprintf(part + n, sizeof(part) - n, "X-Droid-Time: %.3f\r\n", droidUs / 1000.0);
    n += snprintf(part + n, sizeof(part) - n, "\r\n");
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if(res == ESP_OK) res = httpd_resp_send_chunk(req, part, n);
    if(res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if(res != ESP_OK) break;                     // the client went away
  }
  return res;
}

static esp_err_t statusHandler(httpd_req_t* req) {
  char buf[256];
  int64_t now = esp_timer_get_time(), droidUs = 0;
  bool synced = toDroidUs(now, droidUs);
  portENTER_CRITICAL(&syncMux);
  int64_t last = clockSync.lastLocalUs();
  int64_t age = last ? now - last : -1;
  int count = clockSync.windowCount();
  unsigned long messages = clockSync.messages, resets = clockSync.resets;
  portEXIT_CRITICAL(&syncMux);
  snprintf(buf, sizeof(buf),
           "{\"synced\":%s,\"droid_ms\":%.3f,\"esp_ms\":%.3f,\"sync_messages\":%lu,\"sync_window\":%d,"
           "\"last_sync_ms_ago\":%.1f,\"resets\":%lu,\"bad\":%lu}\n",
           synced ? "true" : "false", droidUs / 1000.0, now / 1000.0, messages, count,
           age < 0 ? -1.0 : age / 1000.0, resets, (unsigned long)syncBad);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t indexHandler(httpd_req_t* req) {
  static const char* page =
    "<!DOCTYPE html><html><head><meta name=viewport content='width=device-width'><title>HeadCam</title></head>"
    "<body style='font-family:sans-serif;background:#222;color:#ddd'><h3>HeadCam</h3>"
    "<img id=s style='max-width:100%'><pre id=st></pre><script>"
    "document.getElementById('s').src=location.protocol+'//'+location.hostname+':81/stream';"
    "setInterval(()=>fetch('/status').then(r=>r.text()).then(t=>document.getElementById('st').textContent=t),1000);"
    "</script></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static void startServers() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  httpd_handle_t web = nullptr, stream = nullptr;
  httpd_uri_t indexUri = {"/", HTTP_GET, indexHandler, nullptr};
  httpd_uri_t statusUri = {"/status", HTTP_GET, statusHandler, nullptr};
  if(httpd_start(&web, &config) == ESP_OK) {
    httpd_register_uri_handler(web, &indexUri);
    httpd_register_uri_handler(web, &statusUri);
  }
  config.server_port = 81;
  config.ctrl_port += 1;
  httpd_uri_t streamUri = {"/stream", HTTP_GET, streamHandler, nullptr};
  if(httpd_start(&stream, &config) == ESP_OK) httpd_register_uri_handler(stream, &streamUri);
}

// --- main ------------------------------------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("HeadCam");
  pinMode(HEADCAM_LED_PIN, OUTPUT);
  digitalWrite(HEADCAM_LED_PIN, HIGH);           // off

  if(!initCamera()) {
    while(true) { digitalWrite(HEADCAM_LED_PIN, !digitalRead(HEADCAM_LED_PIN)); delay(100); }   // fast blink
  }

  Wire.onReceive(onI2CReceive);
  if(!Wire.begin((uint8_t)HEADCAM_I2C_ADDR, HEADCAM_I2C_SDA, HEADCAM_I2C_SCL, HEADCAM_I2C_FREQ))
    Serial.println("I2C slave failed to start: no clock synchronisation");
  else
    Serial.printf("I2C slave at 0x%02x (SDA %d, SCL %d)\n", HEADCAM_I2C_ADDR, HEADCAM_I2C_SDA, HEADCAM_I2C_SCL);

  WiFi.setSleep(false);                          // modem sleep delays packets by up to a beacon interval
#if defined(HEADCAM_STA_SSID)
  WiFi.mode(WIFI_STA);
  WiFi.begin(HEADCAM_STA_SSID, HEADCAM_STA_PASSWORD);
  Serial.printf("Connecting to %s", HEADCAM_STA_SSID);
  while(WiFi.status() != WL_CONNECTED) { delay(250); Serial.print("."); }
  Serial.printf("\nStream: http://%s:81/stream\n", WiFi.localIP().toString().c_str());
#else
  WiFi.mode(WIFI_AP);
  WiFi.softAP(HEADCAM_AP_SSID, HEADCAM_AP_PASSWORD);
  Serial.printf("Access point \"%s\". Stream: http://%s:81/stream\n", HEADCAM_AP_SSID, WiFi.softAPIP().toString().c_str());
#endif
  startServers();
}

void loop() {
  int64_t d;
  digitalWrite(HEADCAM_LED_PIN, toDroidUs(esp_timer_get_time(), d) ? LOW : HIGH);
  static unsigned long lastPrint = 0;
  if(millis() - lastPrint > 10000) {
    lastPrint = millis();
    Serial.printf("sync: %lu messages, %s\n", (unsigned long)clockSync.messages, toDroidUs(esp_timer_get_time(), d) ? "synchronised" : "not synchronised");
  }
  delay(100);
}
