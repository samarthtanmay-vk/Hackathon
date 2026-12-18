// DrillSense ESP32-CAM application: UART protocol server, capture, quality check,
// reference-compare classifier, optional motion, optional Wi-Fi image server.
#include "cam_app.h"

#include <Arduino.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <freertos/semphr.h>
#include <img_converters.h>

#include "../config/cam_config.h"
#include "../motion/motion.h"
#include "../protocol/ds_protocol.h"
#include "../vision/vision.h"

#if __has_include("../config/secrets.h")
#include "../config/secrets.h"
#define DS_HAVE_WIFI 1
#else
#define DS_HAVE_WIFI 0
#endif

using namespace ds;

// AI-Thinker ESP32-CAM camera pins (standard module pinout)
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

static CameraMotion motion;
static Parser parser;
#if DS_HAVE_WIFI
static WebServer http(80);
#endif
static bool camera_ok = false, wifi_ok = false;
static uint8_t* last_jpeg = nullptr;   // PSRAM copy of the latest inspection image
static size_t last_jpeg_len = 0, last_jpeg_cap = 0;
static uint16_t image_id = 0;
static uint8_t gray[kGrayW * kGrayH];
static uint8_t* ref_good = nullptr;
static uint8_t* ref_empty = nullptr;
static Metrics last_metrics;
static Verdict last_verdict;
static uint16_t last_cycle = 0;
static uint8_t last_seq = 0;
static bool have_last = false;
static uint8_t replay_buf[4][kMaxFrame];
static size_t replay_len[4];
static int replay_n = 0;
static const QualityThresholds kQ = {Q_MIN_BRIGHTNESS, Q_MAX_BRIGHTNESS, Q_MIN_SHARPNESS};
static const RefThresholds kRef = {REF_MATCH_GOOD_MAX, REF_MATCH_EMPTY_MAX};

// ------------------------------------------------------------------ UART
static void sendFrame(MsgType t, uint16_t cycle, uint8_t seq, const Frame* pl, bool remember) {
  Frame f{};
  f.type = t; f.cycle_id = cycle; f.seq = seq; f.len = 0;
  if (pl) { f.len = pl->len; memcpy(f.payload, pl->payload, pl->len); }
  uint8_t buf[kMaxFrame];
  const size_t n = encode(f, buf, sizeof buf);
  Serial.write(buf, n);
  if (remember && replay_n < 4) { memcpy(replay_buf[replay_n], buf, n); replay_len[replay_n++] = n; }
}

static uint16_t motion_cycle = 0;
static uint8_t motion_seq = 0;
static void onMotionProgress(int16_t orbit, int16_t focus, int16_t target, bool moving) {
  Frame p{};
  putMotionProgress(p, {orbit, focus, target, static_cast<uint8_t>(moving), motion.enabledMask()});
  sendFrame(MsgType::MOTION_PROGRESS, motion_cycle, motion_seq, &p, false);
}

static uint8_t flags() {
  uint8_t f = 0;
  if (camera_ok) f |= kCamFlagCameraOk;
  if (motion.enabled()) f |= kCamFlagMotionEnabled;
  if (wifi_ok) f |= kCamFlagWifiOk;
  if (ref_good || ref_empty) f |= kCamFlagHasReference;
  return f;
}

// ------------------------------------------------------------------ camera
static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM; c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM; c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM; c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA;  // 640x480 -> 1/4 scale decode = 160x120
  c.jpeg_quality = 12;
  c.fb_count = psramFound() ? 2 : 1;
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  return esp_camera_init(&c) == ESP_OK;
}

static void flash(bool on) {
#if ENABLE_FLASH_LED
  ledcWrite(PIN_FLASH_LED, on ? FLASH_DUTY : 0);
#else
  (void)on;
#endif
}

// The live stream (own HTTP task) and inspection captures share the camera driver.
static SemaphoreHandle_t cam_lock = nullptr;
static volatile uint32_t stream_frames = 0;
static volatile bool stream_active = false;

static bool captureFrameLocked();
// Captures one frame, keeps the JPEG, and fills `gray` (160x120). Returns false on failure.
static bool captureFrame() {
  if (cam_lock) xSemaphoreTake(cam_lock, portMAX_DELAY);
  const bool ok = captureFrameLocked();
  if (cam_lock) xSemaphoreGive(cam_lock);
  return ok;
}

static bool captureFrameLocked() {
  if (!camera_ok) return false;
  flash(true);
  delay(150);  // let auto-exposure settle on the lit scene
  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) { esp_camera_fb_return(fb); fb = esp_camera_fb_get(); }  // drop a stale buffered frame
  flash(false);
  if (!fb) return false;
  bool ok = false;
  if (last_jpeg_cap < fb->len) {
    free(last_jpeg);
    last_jpeg_cap = fb->len + 4096;
    last_jpeg = static_cast<uint8_t*>(ps_malloc(last_jpeg_cap));
    if (!last_jpeg) last_jpeg_cap = 0;
  }
  if (last_jpeg) {
    memcpy(last_jpeg, fb->buf, fb->len);
    last_jpeg_len = fb->len;
    ++image_id;
    static uint8_t* rgb = nullptr;
    if (!rgb) rgb = static_cast<uint8_t*>(ps_malloc(kGrayW * kGrayH * 2));
    if (rgb && jpg2rgb565(fb->buf, fb->len, rgb, JPG_SCALE_4X)) {
      for (int i = 0; i < kGrayW * kGrayH; ++i) {
        const uint16_t px = (rgb[2 * i] << 8) | rgb[2 * i + 1];  // big-endian RGB565 from the decoder
        const int r = (px >> 11) << 3, g = ((px >> 5) & 0x3F) << 2, b = (px & 0x1F) << 3;
        gray[i] = static_cast<uint8_t>((r * 77 + g * 150 + b * 29) >> 8);
      }
      ok = true;
    }
  }
  esp_camera_fb_return(fb);
  return ok;
}

// Focus sweep when the focus servo is enabled: keep the sharpest frame.
static bool captureBest() {
#if ENABLE_FOCUS_SERVO
  int best_deg = FOCUS_HOME_DEG;
  uint16_t best = 0;
  for (int d = FOCUS_SWEEP_FROM_DEG; d <= FOCUS_SWEEP_TO_DEG; d += FOCUS_SWEEP_STEP_DEG) {
    motion.setFocus(d);
    delay(250);
    if (!captureFrame()) continue;
    const Metrics m = measure(gray, kGrayW, kGrayH, kQ);
    if (m.sharpness > best) { best = m.sharpness; best_deg = d; }
  }
  motion.setFocus(best_deg);
  delay(250);
#endif
  return captureFrame();
}

// ------------------------------------------------------------------ references (LittleFS)
static uint8_t* loadRef(const char* path) {
  File f = LittleFS.open(path, "r");
  if (!f || f.size() != kGrayW * kGrayH) return nullptr;
  uint8_t* p = static_cast<uint8_t*>(ps_malloc(kGrayW * kGrayH));
  if (p) f.read(p, kGrayW * kGrayH);
  return p;
}

[[maybe_unused]] static bool saveRef(const char* path, uint8_t*& slot) {
  if (!captureFrame()) return false;
  File f = LittleFS.open(path, "w");
  if (!f) return false;
  f.write(gray, sizeof gray);
  f.close();
  if (!slot) slot = static_cast<uint8_t*>(ps_malloc(kGrayW * kGrayH));
  if (slot) memcpy(slot, gray, sizeof gray);
  return slot != nullptr;
}

// ------------------------------------------------------------------ protocol handlers
static void doInspection(uint16_t cycle, uint8_t seq, const InspectionRequest& req) {
  (void)req;
  replay_n = 0;
  Frame p{};
  MotionReply mr{};
  mr.status = motion.moveToInspection(mr.angle_deg);
  putMotionReply(p, mr);
  sendFrame(MsgType::SERVO_POSITIONED, cycle, seq, &p, true);
  if (mr.status == MotionStatus::FAILED) return;

  if (!camera_ok) { putU8(p, static_cast<uint8_t>(FailReason::CAMERA_INIT)); sendFrame(MsgType::INSPECTION_FAILED, cycle, seq, &p, true); return; }
  if (!captureBest()) { putU8(p, static_cast<uint8_t>(FailReason::CAPTURE)); sendFrame(MsgType::INSPECTION_FAILED, cycle, seq, &p, true); return; }

  last_metrics = measure(gray, kGrayW, kGrayH, kQ);
  ImageCaptured ic{image_id, static_cast<uint32_t>(last_jpeg_len), last_metrics.quality, last_metrics.sharpness, last_metrics.brightness};
  putImageCaptured(p, ic);
  sendFrame(MsgType::IMAGE_CAPTURED, cycle, seq, &p, true);

  last_verdict = classifyByReference(gray, ref_good, ref_empty, kGrayW * kGrayH, last_metrics.quality, kRef);
  ClassificationResult r{last_verdict.label, kConfidenceNotAvailable, image_id, last_verdict.source,
                         last_verdict.label == BitLabel::NO_BIT ? last_verdict.diff_empty : last_verdict.diff_good};
  putClassification(p, r);
  sendFrame(MsgType::CLASSIFICATION_RESULT, cycle, seq, &p, true);
}

static void onFrame(const Frame& f) {
  Frame p{};
  switch (f.type) {
    case MsgType::PING:
      putCameraReady(p, {kProtocolVersion, flags()});
      sendFrame(MsgType::CAMERA_READY, f.cycle_id, f.seq, &p, false);
      onMotionProgress(motion.angle(), motion.focus(), motion.angle(), false);  // keep the dashboard pose fresh
      return;
    case MsgType::INSPECTION_REQUEST:
    case MsgType::SERVO_HOME: {
      if (have_last && f.cycle_id == last_cycle && f.seq == last_seq) {
        // Duplicate (the C3 resent because our reply was lost): replay, do not redo the work.
        for (int i = 0; i < replay_n; ++i) Serial.write(replay_buf[i], replay_len[i]);
        return;
      }
      have_last = true; last_cycle = f.cycle_id; last_seq = f.seq;
      motion_cycle = f.cycle_id; motion_seq = f.seq;
      if (f.type == MsgType::SERVO_HOME) {
        replay_n = 0;
        MotionReply mr{};
        mr.status = motion.home(mr.angle_deg);
        putMotionReply(p, mr);
        sendFrame(MsgType::SERVO_HOME, f.cycle_id, f.seq, &p, true);
        return;
      }
      InspectionRequest req{};
      if (!getInspectionRequest(f, req)) {
        putU8(p, static_cast<uint8_t>(FailReason::BAD_REQUEST));
        sendFrame(MsgType::INSPECTION_FAILED, f.cycle_id, f.seq, &p, false);
        return;
      }
      doInspection(f.cycle_id, f.seq, req);
      return;
    }
    default:
      putU8(p, 0xEE);  // unsupported message
      sendFrame(MsgType::ERROR, f.cycle_id, f.seq, &p, false);
      return;
  }
}

// ------------------------------------------------------------------ HTTP (optional)
#if DS_HAVE_WIFI
static void cors() { http.sendHeader("Access-Control-Allow-Origin", "*"); http.sendHeader("Cache-Control", "no-store"); }

static void httpStatus() {
  char b[480];
  snprintf(b, sizeof b,
           "{\"fw\":\"" DS_CAM_FW_VERSION "\",\"camera_ok\":%d,\"motion_enabled\":%d,\"angle\":%d,\"focus\":%d,\"image_id\":%u,"
           "\"jpeg_len\":%u,\"brightness\":%u,\"sharpness\":%u,\"quality\":%u,\"label\":\"%s\",\"diff_good\":%u,"
           "\"diff_empty\":%u,\"ref_good\":%d,\"ref_empty\":%d,\"rssi\":%d,\"stream_active\":%d,\"stream_frames\":%lu}",
           camera_ok, motion.enabled(), motion.angle(), motion.focus(), image_id, (unsigned)last_jpeg_len, last_metrics.brightness,
           last_metrics.sharpness, (unsigned)last_metrics.quality, labelName(last_verdict.label), last_verdict.diff_good,
           last_verdict.diff_empty, ref_good != nullptr, ref_empty != nullptr, WiFi.RSSI(), (int)stream_active, (unsigned long)stream_frames);
  cors();
  http.send(200, "application/json", b);
}

static void httpLatest() {
  cors();
  if (!last_jpeg_len) { http.send(404, "text/plain", "no image yet"); return; }
  http.sendHeader("X-Image-Id", String(image_id));
  http.send_P(200, "image/jpeg", reinterpret_cast<const char*>(last_jpeg), last_jpeg_len);
}

static void httpPreview() {  // live preview for aiming/focusing; does not classify
  if (!captureFrame()) { cors(); http.send(500, "text/plain", "capture failed"); return; }
  last_metrics = measure(gray, kGrayW, kGrayH, kQ);
  httpLatest();
}

static void httpRef() {
  cors();
  const String type = http.arg("type");
  bool ok = false;
  if (type == "good") ok = saveRef("/ref_good.gray", ref_good);
  else if (type == "empty") ok = saveRef("/ref_empty.gray", ref_empty);
  else if (type == "clear") {
    LittleFS.remove("/ref_good.gray"); LittleFS.remove("/ref_empty.gray");
    free(ref_good); free(ref_empty); ref_good = ref_empty = nullptr; ok = true;
  }
  http.send(ok ? 200 : 500, "application/json", ok ? "{\"ok\":1}" : "{\"ok\":0}");
}

#endif  // DS_HAVE_WIFI

// ------------------------------------------------------------------ live MJPEG stream (port 81)
// Runs in esp_http_server's own task, so it never blocks the UART protocol loop.
// One client at a time: the dashboard server fans the stream out to every browser.
#if DS_HAVE_WIFI
#define STREAM_BOUNDARY "dsframe"
static esp_err_t streamHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  stream_active = true;
  char part[96];
  esp_err_t res = ESP_OK;
  while (res == ESP_OK) {
    if (!camera_ok) { res = ESP_FAIL; break; }
    if (xSemaphoreTake(cam_lock, pdMS_TO_TICKS(500)) != pdTRUE) continue;  // inspection capture in progress
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { xSemaphoreGive(cam_lock); res = ESP_FAIL; break; }
    const int n = snprintf(part, sizeof part, "\r\n--" STREAM_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                           (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, part, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(fb->buf), fb->len);
    esp_camera_fb_return(fb);
    xSemaphoreGive(cam_lock);
    stream_frames = stream_frames + 1;
    vTaskDelay(pdMS_TO_TICKS(60));  // ~10-12 fps at VGA; leaves air time for the protocol and inspections
  }
  stream_active = false;
  return res;
}

static void startStreamServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  cfg.max_open_sockets = 2;
  httpd_handle_t h = nullptr;
  if (httpd_start(&h, &cfg) != ESP_OK) return;
  httpd_uri_t u = {};
  u.uri = "/stream";
  u.method = HTTP_GET;
  u.handler = streamHandler;
  httpd_register_uri_handler(h, &u);
}
#endif

// ------------------------------------------------------------------ setup / loop
void camSetup() {
  Serial.begin(CAM_LINK_BAUD);  // UART0 = link to the GLYPH C3. No debug prints!
  Serial.setDebugOutput(false);
#if ENABLE_FLASH_LED
  ledcAttach(PIN_FLASH_LED, 5000, 8);
  ledcWrite(PIN_FLASH_LED, 0);
#endif
  cam_lock = xSemaphoreCreateMutex();
  motion.setProgress(&onMotionProgress);
  motion.begin();
  camera_ok = initCamera();
  if (LittleFS.begin(true)) {
    ref_good = loadRef("/ref_good.gray");
    ref_empty = loadRef("/ref_empty.gray");
  }
#if DS_HAVE_WIFI
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DS_HOSTNAME);
  WiFi.begin(DS_WIFI_SSID, DS_WIFI_PASS);
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(100);
  wifi_ok = WiFi.status() == WL_CONNECTED;
  http.on("/status", httpStatus);
  http.on("/latest.jpg", httpLatest);
  http.on("/preview.jpg", httpPreview);
  http.on("/ref", httpRef);
  http.begin();
  startStreamServer();
#endif
  Frame p{};
  putCameraReady(p, {kProtocolVersion, flags()});
  sendFrame(MsgType::CAMERA_READY, 0, 0, &p, false);
}

void camLoop() {
  while (Serial.available()) {
    if (parser.feed(static_cast<uint8_t>(Serial.read()))) onFrame(parser.frame());
  }
#if DS_HAVE_WIFI
  http.handleClient();
  if (wifi_ok && WiFi.status() != WL_CONNECTED) wifi_ok = false;
  if (!wifi_ok && WiFi.status() == WL_CONNECTED) wifi_ok = true;
#endif
  delay(1);
}
