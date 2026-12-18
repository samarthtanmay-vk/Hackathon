// DrillSense main controller application (called from drill_bit_monitor.ino).
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include "drillsense_app.h"

#include "../config/pin_config.h"
#include "../config/system_config.h"
#include "../core/camera_session.h"
#include "../core/state_machine.h"
#include "../core/vibration.h"
#include "../drivers/mpu6050.h"
#include "../drivers/outputs.h"
#include "../protocol/ds_protocol.h"

using namespace ds;

// ------------------------------------------------------------------ globals
static Relay relay;
static Buzzer buzzer;
static RgbLed led;
static Speaker speaker;
static Button button;
static Mpu6050 mpu;
static Preferences prefs;

static FsmConfig makeFsmConfig() {
  FsmConfig c;
  c.spindown_timeout_ms = SPINDOWN_TIMEOUT_MS;
  c.restart_window_ms = RESTART_WINDOW_MS;
  c.max_auto_retries = MAX_AUTO_RETRIES;
  return c;
}
static AnomalyConfig makeAnomalyConfig() {
  AnomalyConfig c;
  c.warmup_ms = VIB_WARMUP_MS;
  c.z_trip = VIB_Z_TRIP;
  c.z_hard = VIB_Z_HARD;
  c.consecutive_to_trip = VIB_CONSECUTIVE_TRIP;
  c.abs_peak_limit_g = VIB_ABS_PEAK_LIMIT_G;
  return c;
}
static StateMachine fsm(makeFsmConfig());
static AnomalyDetector detector(makeAnomalyConfig());
static CameraSession cam;

static ImuSample window_buf[kWindow];
static size_t window_n = 0;
static uint32_t window_start_ms = 0, window_count = 0;
static Features last_feat;
static AnomalyResult last_anom;
static uint8_t quiet_windows = 0;
static uint32_t frozen_count = 0;
static int16_t last_raw_sig[3] = {0};
static uint8_t i2c_fail_streak = 0;
static uint32_t last_reinit_ms = 0;
static bool stream_raw = STREAM_RAW_DEFAULT;
static bool cycle_active = false;
static State last_state = State::BOOT;
static uint32_t last_tel_ms = 0;
static char host_line[160];
static size_t host_len = 0;
static const char* reset_reason = "?";

// ------------------------------------------------------------------ helpers
static void sendToCam(void*, const uint8_t* d, size_t n) { Serial0.write(d, n); }

static const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_SW: return "SOFTWARE";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    default: return "OTHER";
  }
}

static void emitEvent(const char* kind, const char* detail) {
  Serial.printf("{\"t\":\"evt\",\"ms\":%lu,\"cycle\":%u,\"kind\":\"%s\",\"detail\":\"%s\",\"state\":\"%s\"}\n",
                (unsigned long)millis(), fsm.cycleId(), kind, detail, stateName(fsm.state()));
}

static void saveBaseline() {
  prefs.putBytes("baseline", &detector.baseline(), sizeof(Baseline));
}

// Every FSM input goes through here so the relay follows the decision immediately,
// in the same call, before anything else (camera, dashboard, audio) happens.
static void dispatch(const Event& e) {
  fsm.handle(e, millis());
  relay.set(fsm.motorCommand());
}

static void applyActions() {
  Action a;
  while (fsm.popAction(a)) {
    switch (a) {
      case Action::START_ACQUISITION:
        cycle_active = true;
        mpu.resetTimebase();
        window_n = 0;
        quiet_windows = 0;
        detector.startCycle(millis());
        prefs.putUShort("cycle", fsm.cycleId());
        emitEvent("CYCLE_START", "");
        buzzer.play(BuzzPattern::CHIRP);
        break;
      case Action::STOP_ACQUISITION:
        // keep sampling (spindown check + health) but end the logged cycle
        if (detector.learning()) {
          const bool ok = detector.commitLearning();
          if (ok) saveBaseline();
          emitEvent(ok ? "BASELINE_SAVED" : "BASELINE_REJECTED", ok ? "" : "too few healthy windows");
        }
        cycle_active = false;
        emitEvent("CYCLE_END", faultName(fsm.fault()));
        break;
      case Action::REQUEST_FAULT_INSPECTION:
        cam.requestInspection(InspectMode::FAULT_INSPECTION, fsm.cycleId(), fsm.inspectionAttempt(), millis());
        emitEvent("INSPECTION_REQUEST", "fault");
        break;
      case Action::REQUEST_VERIFY_INSPECTION:
        cam.requestInspection(InspectMode::REPLACEMENT_VERIFY, fsm.cycleId(), fsm.inspectionAttempt(), millis());
        emitEvent("INSPECTION_REQUEST", "verify");
        break;
      case Action::REQUEST_HOME:
        cam.requestHome(fsm.cycleId(), millis());
        emitEvent("HOME_REQUEST", "");
        break;
      case Action::CANCEL_CAMERA: cam.cancel(); break;
      case Action::ANNOUNCE_DRILLING_STOP:
        buzzer.play(BuzzPattern::FAULT);
        speaker.announce(Tune::DRILLING_STOP);
        Serial.println("{\"t\":\"announce\",\"key\":\"DRILLING_STOP\",\"text\":\"Drilling stop\"}");
        break;
      case Action::ANNOUNCE_CHANGE_TIP:
        buzzer.play(BuzzPattern::ATTENTION);
        speaker.announce(Tune::CHANGE_TIP);
        Serial.println("{\"t\":\"announce\",\"key\":\"CHANGE_TIP\",\"text\":\"Change the drill tip\"}");
        break;
      case Action::ANNOUNCE_READY:
        buzzer.play(BuzzPattern::READY);
        speaker.announce(Tune::READY);
        Serial.println("{\"t\":\"announce\",\"key\":\"READY\",\"text\":\"Ready to restart\"}");
        break;
      case Action::ANNOUNCE_HEALTHY:
        buzzer.play(BuzzPattern::CHIRP);
        speaker.announce(Tune::HEALTHY);
        Serial.println("{\"t\":\"announce\",\"key\":\"HEALTHY\",\"text\":\"Drill tip looks normal\"}");
        break;
      case Action::ANNOUNCE_RETRY:
        buzzer.play(BuzzPattern::ERROR);
        speaker.announce(Tune::RETRY);
        Serial.println("{\"t\":\"announce\",\"key\":\"RETRY\",\"text\":\"Inspection unclear. Please retry\"}");
        break;
      case Action::NOTIFY_FAULT: {
        char d[64];
        snprintf(d, sizeof d, "%s/%s", faultName(fsm.fault()), vibStatusName(static_cast<VibStatus>(fsm.faultDetail())));
        emitEvent("FAULT", d);
        break;
      }
      case Action::PERSIST_PENDING_ON: prefs.putBool("pending", true); break;
      case Action::PERSIST_PENDING_OFF: prefs.putBool("pending", false); break;
      default: break;
    }
  }
}

static void updateLed() {
  switch (fsm.state()) {
    case State::BOOT: case State::SELF_TEST: led.set(7, 0); break;                 // white
    case State::IDLE: led.set(2, 0); break;                                         // green
    case State::RUNNING: led.set(4, 0); break;                                      // blue
    case State::SPINDOWN: led.set(1, 200); break;                                   // red fast blink
    case State::AWAIT_ARM_UP: case State::RESULT_REVIEW: case State::AWAIT_REPLACEMENT:
    case State::AWAIT_ARM_DOWN: led.set(3, 1000); break;                            // yellow blink: operator
    case State::INSPECTING: case State::VERIFYING: case State::RETURN_HOME: led.set(6, 0); break;  // cyan
    case State::READY_TO_RESTART: led.set(2, 500); break;                           // green blink
    case State::FAULT_LOCKOUT: led.set(1, 0); break;                                // red
  }
}

// ------------------------------------------------------------------ host link
static void emitTelemetry() {
  const uint32_t now = millis();
  const ImageCaptured& im = cam.lastImage();
  const ClassificationResult& cr = cam.lastResult();
  Serial.printf(
      "{\"t\":\"tel\",\"ms\":%lu,\"fw\":\"" DS_FW_VERSION "\",\"state\":\"%s\",\"since_ms\":%lu,\"prompt\":\"%s\","
      "\"cycle\":%u,\"motor_cmd\":%d,\"relay_driven\":%d,\"relay_enabled\":%d,\"fault\":\"%s\",\"vib\":\"%s\","
      "\"sensor_ok\":%d,\"mpu_who\":%u,\"fs\":%.1f,\"fifo_ovf\":%lu,\"i2c_err\":%lu,"
      "\"cam_link\":%d,\"cam_flags\":%u,\"cam_phase\":\"%s\",\"cam_crc_err\":%lu,\"cam_resends\":%lu,\"cam_fail\":%u,"
      "\"motion\":%u,\"angle\":%d,\"focus\":%d,\"target\":%d,\"moving\":%d,\"motion_mask\":%u,\"pose_age_ms\":%lu,"
      "\"label\":\"%s\",\"source\":%u,\"conf\":%u,\"image_id\":%u,\"has_image\":%d,\"quality\":%u,\"sharp\":%u,"
      "\"bright\":%u,\"diff\":%u,\"tip_verified\":%d,\"camera_home\":%d,\"arm_down\":%d,\"dash_ok\":%d,"
      "\"btn_ok\":%d,\"stop_confirmed\":%d,\"retry_needed\":%d,\"attempt\":%u,\"baseline\":%d,\"learning\":%d,"
      "\"learn_windows\":%lu,\"reset\":\"%s\",\"reject\":\"%s\",\"speaker_enabled\":%d,\"speech_clips\":%d}\n",
      (unsigned long)now, stateName(fsm.state()), (unsigned long)(now - fsm.stateSinceMs()), fsm.operatorPrompt(),
      fsm.cycleId(), fsm.motorCommand(), relay.driven(), relay.enabled(), faultName(fsm.fault()),
      vibStatusName(mpu.healthy() ? last_anom.status : VibStatus::SENSOR_FAULT), fsm.sensorOk(), mpu.whoAmI(),
      last_feat.sample_rate_hz, (unsigned long)mpu.fifoOverflows(), (unsigned long)mpu.i2cErrors(),
      cam.linkUp(now), cam.cameraFlags(), camPhaseName(cam.phase()), (unsigned long)cam.crcErrors(),
      (unsigned long)cam.resends(), cam.lastFailReason(), static_cast<unsigned>(cam.lastMotion()), cam.lastAngle(), cam.pose().focus_deg, cam.pose().target_deg,
      cam.pose().moving, cam.pose().enabled_mask, (unsigned long)(cam.hasPose() ? cam.poseAgeMs(now) : 0xFFFFFFFFUL),
      labelName(fsm.lastLabel()), static_cast<unsigned>(fsm.lastSource()), cr.confidence_pct, im.image_id,
      cam.hasImage(), static_cast<unsigned>(im.quality), im.sharpness, im.brightness, cr.diff_score,
      fsm.tipVerified(), fsm.cameraHome(), fsm.armDownConfirmed(), fsm.dashRestartOk(now), fsm.buttonRestartOk(now),
      fsm.stopConfirmed(), fsm.retryNeeded(), fsm.inspectionAttempt(), detector.baseline().valid,
      detector.learning(), (unsigned long)detector.learningWindows(), reset_reason, fsm.lastReject(),
      speaker.enabled(), speaker.hasSpeechClips());
}

static void emitFeatures() {
  Serial.printf(
      "{\"t\":\"feat\",\"ms\":%lu,\"cycle\":%u,\"w\":%lu,\"active\":%d,\"fs\":%.1f,\"mean\":%.4f,\"rms\":%.4f,"
      "\"peak\":%.4f,\"p2p\":%.4f,\"crest\":%.2f,\"kurt\":%.2f,\"grms\":%.2f,\"dom\":%.1f,\"bl\":%.3f,\"bm\":%.3f,"
      "\"bh\":%.3f,\"z\":%.2f,\"zf\":\"%s\",\"vib\":\"%s\",\"trip\":%d}\n",
      (unsigned long)millis(), fsm.cycleId(), (unsigned long)last_feat.window_index, cycle_active,
      last_feat.sample_rate_hz, last_feat.mean_g, last_feat.rms_g, last_feat.peak_g, last_feat.p2p_g,
      last_feat.crest, last_feat.kurtosis, last_feat.gyro_rms_dps, last_feat.dom_freq_hz, last_feat.band_low,
      last_feat.band_mid, last_feat.band_high, last_anom.max_z, AnomalyDetector::featureName(last_anom.max_z_feature),
      vibStatusName(last_anom.status), last_anom.trip);
}

static void emitRaw(const ImuSample* s, int n) {
  // milli-g and deci-deg/s integers keep the line short
  Serial.printf("{\"t\":\"raw\",\"cycle\":%u,\"t0\":%lu,\"n\":%d,\"d\":[", fsm.cycleId(), (unsigned long)s[0].t_us, n);
  for (int i = 0; i < n; ++i) {
    Serial.printf("%s%d,%d,%d,%d,%d,%d", i ? "," : "", (int)lroundf(s[i].ax * 1000), (int)lroundf(s[i].ay * 1000),
                  (int)lroundf(s[i].az * 1000), (int)lroundf(s[i].gx * 10), (int)lroundf(s[i].gy * 10),
                  (int)lroundf(s[i].gz * 10));
  }
  Serial.print("]}\n");
}

static bool jsonStr(const char* line, const char* key, char* out, size_t n) {
  // Minimal extractor for {"key":"value"}; tolerates spaces around the colon.
  char pat[24];
  snprintf(pat, sizeof pat, "\"%s\"", key);
  const char* p = strstr(line, pat);
  while (p) {
    const char* q = p + strlen(pat);
    while (*q == ' ') ++q;
    if (*q == ':') {
      ++q;
      while (*q == ' ') ++q;
      if (*q == '"') {
        ++q;
        size_t i = 0;
        while (*q && *q != '"' && i + 1 < n) out[i++] = *q++;
        out[i] = 0;
        return true;
      }
    }
    p = strstr(p + 1, pat);
  }
  return false;
}

static void handleHostCommand(const char* line) {
  char cmd[24] = {0};
  if (!jsonStr(line, "cmd", cmd, sizeof cmd)) return;
  Event e{};
  bool fsm_event = true;
  if (!strcmp(cmd, "stop")) e.type = EvType::DASH_STOP;
  else if (!strcmp(cmd, "arm_up")) e.type = EvType::DASH_ARM_UP;
  else if (!strcmp(cmd, "arm_down")) e.type = EvType::DASH_ARM_DOWN;
  else if (!strcmp(cmd, "replaced")) e.type = EvType::DASH_REPLACED;
  else if (!strcmp(cmd, "ack")) e.type = EvType::DASH_ACK;
  else if (!strcmp(cmd, "restart")) e.type = EvType::DASH_RESTART;
  else if (!strcmp(cmd, "retry")) e.type = EvType::DASH_RETRY;
  else if (!strcmp(cmd, "clear_fault")) e.type = EvType::DASH_CLEAR_FAULT;
  else if (!strcmp(cmd, "label")) {
    // Operator labels the inspection image on the dashboard. Accepted only where the FSM allows it.
    char lab[16] = {0};
    jsonStr(line, "label", lab, sizeof lab);
    e.type = EvType::CAM_RESULT;
    e.source = ResultSource::OPERATOR;
    if (!strcmp(lab, "NORMAL")) e.label = BitLabel::NORMAL;
    else if (!strcmp(lab, "WORN_OUT")) e.label = BitLabel::WORN_OUT;
    else if (!strcmp(lab, "BROKEN")) e.label = BitLabel::BROKEN;
    else if (!strcmp(lab, "NO_BIT")) e.label = BitLabel::NO_BIT;
    else fsm_event = false;
  } else {
    fsm_event = false;
    if (!strcmp(cmd, "learn_baseline")) { detector.beginLearning(); emitEvent("BASELINE_LEARNING", "next cycles are treated as healthy"); }
    else if (!strcmp(cmd, "cancel_baseline")) { detector.cancelLearning(); emitEvent("BASELINE_CANCELLED", ""); }
    else if (!strcmp(cmd, "clear_baseline")) { Baseline b; detector.setBaseline(b); saveBaseline(); emitEvent("BASELINE_CLEARED", ""); }
    else if (!strcmp(cmd, "raw_on")) stream_raw = true;
    else if (!strcmp(cmd, "raw_off")) stream_raw = false;
    else if (!strcmp(cmd, "status")) { /* telemetry follows */ }
    else { Serial.printf("{\"t\":\"ack\",\"cmd\":\"%s\",\"ok\":0,\"reject\":\"unknown command\"}\n", cmd); return; }
  }
  const State before = fsm.state();
  if (fsm_event) dispatch(e);
  Serial.printf("{\"t\":\"ack\",\"cmd\":\"%s\",\"ok\":1,\"from\":\"%s\",\"to\":\"%s\",\"reject\":\"%s\"}\n", cmd,
                stateName(before), stateName(fsm.state()), fsm.lastReject());
  emitTelemetry();
}

static void pollHost() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (host_len) { host_line[host_len] = 0; handleHostCommand(host_line); host_len = 0; }
    } else if (host_len + 1 < sizeof host_line) host_line[host_len++] = c;
    else host_len = 0;  // overlong line: drop
  }
}

// ------------------------------------------------------------------ sensor
static void sensorFailed(const char* why) {
  if (!mpu.healthy() && !fsm.sensorOk()) return;
  Event e{}; e.type = EvType::SENSOR_FAIL;
  dispatch(e);
  emitEvent("SENSOR_FAIL", why);
}

static void processWindow(uint32_t now) {
  const uint32_t elapsed = now - window_start_ms;
  const float fs = elapsed ? (kWindow * 1000.0f / elapsed) : MPU_SAMPLE_RATE_HZ;
  computeFeatures(window_buf, kWindow, fs, last_feat);
  last_feat.window_index = window_count++;
  window_start_ms = now;
  if (fsm.state() == State::RUNNING) {
    last_anom = detector.update(last_feat, now);
    if (last_anom.trip) {
      Event e{}; e.type = EvType::VIB_TRIP; e.detail = static_cast<uint8_t>(last_anom.status);
      dispatch(e);  // relay goes LOW inside this call
    }
  } else if (fsm.state() == State::SPINDOWN) {
    quiet_windows = last_feat.rms_g < VIB_MOTOR_QUIET_RMS_G ? quiet_windows + 1 : 0;
    if (quiet_windows >= VIB_QUIET_WINDOWS) { Event e{}; e.type = EvType::MOTOR_QUIET; dispatch(e); }
  }
  emitFeatures();
}

static void pollSensor(uint32_t now) {
  if (!mpu.healthy()) {
    if (now - last_reinit_ms >= MPU_REINIT_INTERVAL_MS) {
      last_reinit_ms = now;
      if (mpu.reinit()) {
        i2c_fail_streak = 0; frozen_count = 0; window_n = 0;
        Event e{}; e.type = EvType::SENSOR_OK; dispatch(e);
        emitEvent("SENSOR_OK", "re-initialised");
      }
    }
    return;
  }
  static ImuSample tmp[48];
  const int n = mpu.readFifo(tmp, 48);
  if (n < 0) {
    if (++i2c_fail_streak >= MPU_MAX_I2C_ERRORS) sensorFailed("I2C errors");
    return;
  }
  i2c_fail_streak = 0;
  for (int i = 0; i < n; ++i) {
    const int16_t sig[3] = {(int16_t)(tmp[i].ax * 4096), (int16_t)(tmp[i].ay * 4096), (int16_t)(tmp[i].az * 4096)};
    if (sig[0] == last_raw_sig[0] && sig[1] == last_raw_sig[1] && sig[2] == last_raw_sig[2]) ++frozen_count;
    else frozen_count = 0;
    memcpy(last_raw_sig, sig, sizeof sig);
    if (window_n == 0 && window_count == 0) window_start_ms = now;
    window_buf[window_n++] = tmp[i];
    if (window_n == kWindow) { processWindow(now); window_n = 0; }
  }
  if (frozen_count >= MPU_FROZEN_SAMPLES) { frozen_count = 0; sensorFailed("data frozen"); }
  if (n > 0 && stream_raw && (cycle_active || fsm.state() == State::SPINDOWN)) emitRaw(tmp, n);
}

// ------------------------------------------------------------------ setup / loop
void appSetup() {
  // 1. Outputs safe FIRST (the gate pull-down already holds Q1 off during reset).
  relay.begin(PIN_RELAY, ENABLE_RELAY_OUTPUT);
  relay.forceOff();
  pinMode(PIN_SPEAKER, OUTPUT);
  digitalWrite(PIN_SPEAKER, LOW);

  Serial.begin(HOST_BAUD);  // USB CDC
  led.begin(PIN_LED_RED, PIN_LED_GREEN, PIN_LED_BLUE, ENABLE_RGB_OUTPUT);
  led.set(7, 0);
  led.update(0);
  buzzer.begin(PIN_BUZZER, ENABLE_BUZZER_OUTPUT, BUZZER_IS_PASSIVE);
  speaker.begin(PIN_SPEAKER, ENABLE_SPEAKER_OUTPUT);
  button.begin(PIN_BUTTON);
  reset_reason = resetReasonName(esp_reset_reason());

  // 2. Persistent state: pending inspection survives power loss; reboot never restarts the motor.
  prefs.begin("drillsense", false);
  const bool pending = prefs.getBool("pending", false);
  const uint16_t last_cycle = prefs.getUShort("cycle", 0);
  Baseline b;
  if (prefs.getBytesLength("baseline") == sizeof(Baseline)) prefs.getBytes("baseline", &b, sizeof b);
  detector.setBaseline(b);
  fsm.begin(millis(), pending, last_cycle);

  // 3. Watchdog: a hung loop resets the chip; the relay gate pull-down keeps the motor off.
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = WDT_TIMEOUT_MS;
  wdt.idle_core_mask = 0;
  wdt.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(nullptr);

  // 4. Camera UART
  Serial0.begin(CAM_BAUD, SERIAL_8N1, PIN_CAM_RX, PIN_CAM_TX);
  cam.begin(&sendToCam, nullptr);

  // 5. Sensor + self test
  const bool mpu_ok = mpu.begin(Wire, MPU6050_ADDR, PIN_I2C_SDA, PIN_I2C_SCL);
  const uint32_t t0 = millis();
  while (millis() - t0 < BOOT_CAMERA_WAIT_MS && !cam.linkUp(millis())) {
    esp_task_wdt_reset();
    while (Serial0.available()) cam.feed(static_cast<uint8_t>(Serial0.read()), millis());
    cam.tick(millis());
    delay(5);
  }
  const bool cam_ok = cam.linkUp(millis());
  Serial.printf("{\"t\":\"boot\",\"fw\":\"" DS_FW_VERSION "\",\"reset\":\"%s\",\"mpu\":%d,\"mpu_who\":%u,\"camera\":%d,"
                "\"pending\":%d,\"relay_enabled\":%d,\"speaker_enabled\":%d,\"button_held\":%d}\n",
                reset_reason, mpu_ok, mpu.whoAmI(), cam_ok, pending, ENABLE_RELAY_OUTPUT, ENABLE_SPEAKER_OUTPUT,
                button.heldAtBoot());
  Event e{};
  e.type = (mpu_ok && (cam_ok || !CAMERA_REQUIRED_AT_BOOT)) ? EvType::SELF_TEST_PASS : EvType::SELF_TEST_FAIL;
  dispatch(e);
  if (!cam_ok) emitEvent("CAMERA_NOT_RESPONDING", CAMERA_REQUIRED_AT_BOOT ? "boot blocked" : "warning only");
  if (!mpu_ok) emitEvent("SENSOR_FAIL", "MPU6050 not detected at boot");
  window_start_ms = millis();
}

void appLoop() {
  const uint32_t now = millis();
  esp_task_wdt_reset();

  // Sensor first: it is the path that can stop the motor.
  pollSensor(now);

  while (Serial0.available()) cam.feed(static_cast<uint8_t>(Serial0.read()), now);
  cam.tick(now);
  Event ce;
  while (cam.popEvent(ce)) {
    dispatch(ce);
    emitEvent(evName(ce.type), labelName(ce.label));
  }

  const int b = button.update(now);
  if (b) {
    Event e{}; e.type = b == 1 ? EvType::BTN_SHORT : EvType::BTN_LONG;
    dispatch(e);
    emitEvent(b == 1 ? "BUTTON_SHORT" : "BUTTON_LONG", fsm.lastReject());
  }

  pollHost();
  fsm.tick(now);
  relay.set(fsm.motorCommand());
  applyActions();

  if (fsm.state() != last_state) {
    emitEvent("STATE", stateName(fsm.state()));
    last_state = fsm.state();
    emitTelemetry();
  }
  updateLed();
  led.update(now);
  buzzer.update(now);
  if (now - last_tel_ms >= TELEMETRY_INTERVAL_MS) { last_tel_ms = now; emitTelemetry(); }
}
