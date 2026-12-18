// Host unit tests for the DrillSense pure-logic core. Build: make -C firmware/tests
// These run on the PC. They SIMULATE inputs; they are not hardware tests.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "core/camera_session.h"
#include "core/state_machine.h"
#include "core/vibration.h"
#include "protocol/ds_protocol.h"
#include "vision/vision.h"

using namespace ds;

static int g_fail = 0, g_pass = 0;
#define CHECK(c)                                                         \
  do {                                                                   \
    if (c) ++g_pass;                                                     \
    else { ++g_fail; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } \
  } while (0)
#define TEST(name) static void name()
#define RUN(name) do { printf("%s\n", #name); name(); } while (0)

// ---------------------------------------------------------------- protocol
static std::vector<uint8_t> enc(const Frame& f) {
  uint8_t b[kMaxFrame];
  size_t n = encode(f, b, sizeof b);
  return std::vector<uint8_t>(b, b + n);
}

TEST(protocol_roundtrip) {
  Frame f{};
  f.type = MsgType::CLASSIFICATION_RESULT; f.cycle_id = 0x1234; f.seq = 7;
  putClassification(f, {BitLabel::WORN_OUT, kConfidenceNotAvailable, 42, ResultSource::REFERENCE_COMPARE, 900});
  auto bytes = enc(f);
  CHECK(bytes.size() == kHeaderLen + 7 + 2);
  Parser p; bool got = false;
  for (auto b : bytes) got = p.feed(b) || got;
  CHECK(got);
  ClassificationResult r{};
  CHECK(getClassification(p.frame(), r));
  CHECK(r.label == BitLabel::WORN_OUT && r.image_id == 42 && r.diff_score == 900);
  CHECK(r.confidence_pct == kConfidenceNotAvailable);
  CHECK(p.frame().cycle_id == 0x1234 && p.frame().seq == 7);
}

TEST(protocol_crc_known_vector) { CHECK(crc16(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x29B1); }

TEST(protocol_rejects_corruption_and_resyncs) {
  Frame f{}; f.type = MsgType::PING; f.cycle_id = 1; f.seq = 2; f.len = 0;
  auto good = enc(f);
  auto bad = good; bad[4] ^= 0x01;  // flip a bit in cycle id
  Parser p; int frames = 0;
  // ESP32-C3 ROM boot log garbage, then a corrupt frame, then a good one.
  const char* boot = "ESP-ROM:esp32c3-api1-20210207\r\nrst:0x1 (POWERON),boot:0xc (SPI_FAST_FLASH_BOOT)\r\n\xA5\xA5\x5A";
  for (const char* c = boot; *c; ++c) frames += p.feed(static_cast<uint8_t>(*c));
  for (auto b : bad) frames += p.feed(b);
  CHECK(frames == 0);
  CHECK(p.crcErrors() + p.framingErrors() >= 1);
  for (auto b : good) frames += p.feed(b);
  CHECK(frames == 1);
  CHECK(p.frame().type == MsgType::PING);
}

TEST(protocol_rejects_oversize_and_bad_fields) {
  const uint8_t junk[] = {0xA5, 0x5A, 0x04, 0, 0, 1, 200};  // len 200 > max
  Parser p; int frames = 0;
  for (auto b : junk) frames += p.feed(b);
  CHECK(frames == 0 && p.framingErrors() == 1);
  Frame f{}; f.len = 7; f.payload[0] = 9;  // label 9 invalid
  ClassificationResult r{};
  CHECK(!getClassification(f, r));
  f.payload[0] = 0; f.payload[1] = 150; f.payload[4] = 0;  // confidence 150% invalid
  CHECK(!getClassification(f, r));
}

TEST(protocol_copies_in_sync) {
  auto slurp = [](const char* p) { std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str(); };
  const char* files[] = {"ds_protocol.h", "ds_protocol.cpp"};
  for (auto name : files) {
    std::string a = slurp((std::string("../shared/") + name).c_str());
    std::string b = slurp((std::string("../glyph_c3/drill_bit_monitor/src/protocol/") + name).c_str());
    std::string c = slurp((std::string("../esp32_cam/drillsense_cam/src/protocol/") + name).c_str());
    CHECK(!a.empty() && a == b && a == c);
  }
}

// ---------------------------------------------------------------- vibration
static void synth(std::vector<ImuSample>& s, float fs, float freq, float amp, float noise, unsigned seed) {
  s.resize(kWindow);
  for (size_t i = 0; i < kWindow; ++i) {
    seed = seed * 1103515245u + 12345u;
    float n = ((seed >> 16) & 0x7FFF) / 32768.0f - 0.5f;
    float v = amp * sinf(2 * M_PI * freq * i / fs) + noise * n;
    s[i] = {static_cast<uint32_t>(i * 1000), 0.0f, 0.0f, 1.0f + v, 0.5f, 0.0f, 0.0f};
  }
}

TEST(features_sine) {
  std::vector<ImuSample> s; synth(s, 1000, 125, 0.2f, 0, 1);
  Features f; computeFeatures(s.data(), s.size(), 1000, f);
  CHECK(fabsf(f.rms_g - 0.2f / sqrtf(2)) < 0.01f);
  CHECK(fabsf(f.peak_g - 0.2f) < 0.01f);
  CHECK(fabsf(f.dom_freq_hz - 125) < 4.0f);
  CHECK(fabsf(f.kurtosis - 1.5f) < 0.1f);  // sine kurtosis = 1.5
  CHECK(fabsf(f.crest - sqrtf(2)) < 0.05f);
  CHECK(fabsf(f.mean_g - 1.0f) < 0.01f);
}

static Features feat(float amp, unsigned seed) {
  std::vector<ImuSample> s; synth(s, 1000, 60, amp, 0.02f, seed);
  Features f; computeFeatures(s.data(), s.size(), 1000, f);
  return f;
}

TEST(anomaly_uncalibrated_only_absolute_limit) {
  AnomalyDetector d; d.startCycle(0);
  CHECK(d.update(feat(0.1f, 1), 100).status == VibStatus::WARMUP);
  auto r = d.update(feat(0.1f, 2), 2000);
  CHECK(r.status == VibStatus::UNCALIBRATED && !r.trip);
  r = d.update(feat(8.0f, 3), 2100);
  CHECK(r.trip);
}

TEST(anomaly_baseline_and_debounced_trip) {
  AnomalyDetector d; d.beginLearning(); d.startCycle(0);
  uint32_t t = 2000;
  for (int i = 0; i < 30; ++i) d.update(feat(0.1f, i + 10), t += 256);
  CHECK(!d.commitLearning());  // too few windows
  CHECK(!d.baseline().valid);
  d.beginLearning(); d.startCycle(0); t = 2000;
  for (int i = 0; i < 60; ++i) d.update(feat(0.1f, i + 100), t += 256);
  CHECK(d.commitLearning());
  CHECK(d.baseline().valid);
  d.startCycle(t);
  t += 2000;
  int trips = 0;
  for (int i = 0; i < 20; ++i) trips += d.update(feat(0.1f, i + 500), t += 256).trip;
  CHECK(trips == 0);  // healthy -> no trip
  auto r1 = d.update(feat(0.15f, 900), t += 256);
  auto r2 = d.update(feat(0.15f, 901), t += 256);
  auto r3 = d.update(feat(0.15f, 902), t += 256);
  printf("    z: %.1f %.1f %.1f\n", r1.max_z, r2.max_z, r3.max_z);
  CHECK(!r1.trip && !r2.trip && r3.trip);  // needs 3 consecutive anomalous windows
  CHECK(r3.status != VibStatus::NORMAL);
}

TEST(anomaly_loss_of_load_is_possible_breakage) {
  AnomalyDetector d; d.beginLearning(); d.startCycle(0);
  uint32_t t = 2000;
  for (int i = 0; i < 60; ++i) d.update(feat(0.3f, i + 100), t += 256);
  d.commitLearning(); d.startCycle(t); t += 2000;
  AnomalyResult r;
  for (int i = 0; i < 3; ++i) r = d.update(feat(0.01f, i), t += 256);
  CHECK(r.trip && r.status == VibStatus::POSSIBLE_BREAKAGE);
}

// ---------------------------------------------------------------- state machine
struct Rig {
  StateMachine m;
  uint32_t t = 0;
  std::vector<Action> acts;
  Rig() { m.begin(0, false, 0); ev(EvType::SELF_TEST_PASS); }
  void ev(EvType e, BitLabel l = BitLabel::UNKNOWN, ResultSource s = ResultSource::REFERENCE_COMPARE) {
    Event x{}; x.type = e; x.label = l; x.source = s; m.handle(x, t += 10); drain();
  }
  void drain() { Action a; while (m.popAction(a)) acts.push_back(a); }
  bool did(Action a) { for (auto x : acts) if (x == a) return true; return false; }
  // drive to AWAIT_REPLACEMENT via a worn result
  void toFaultInspection() {
    ev(EvType::BTN_SHORT); ev(EvType::VIB_TRIP); ev(EvType::MOTOR_QUIET); ev(EvType::DASH_ARM_UP);
  }
};

TEST(fsm_boot_motor_off_and_selftest_fail_locks) {
  StateMachine m; m.begin(0, false, 0);
  CHECK(!m.motorCommand());
  Event e{}; e.type = EvType::BTN_SHORT; m.handle(e, 1);
  CHECK(!m.motorCommand() && m.state() == State::SELF_TEST);
  e.type = EvType::SELF_TEST_FAIL; m.handle(e, 2);
  CHECK(m.state() == State::FAULT_LOCKOUT);
  e.type = EvType::BTN_SHORT; m.handle(e, 3);
  CHECK(!m.motorCommand());
}

TEST(fsm_dashboard_alone_never_starts) {
  Rig r;
  r.ev(EvType::DASH_RESTART); r.ev(EvType::DASH_ACK); r.ev(EvType::DASH_ARM_DOWN);
  CHECK(r.m.state() == State::IDLE && !r.m.motorCommand());
  r.ev(EvType::BTN_SHORT);
  CHECK(r.m.state() == State::RUNNING && r.m.motorCommand() && r.m.cycleId() == 1);
}

TEST(fsm_full_workflow_worn_tip) {
  Rig r;
  r.toFaultInspection();
  CHECK(r.did(Action::ANNOUNCE_DRILLING_STOP) && r.did(Action::NOTIFY_FAULT) && r.did(Action::PERSIST_PENDING_ON));
  CHECK(r.m.state() == State::INSPECTING && !r.m.motorCommand());
  CHECK(r.did(Action::REQUEST_FAULT_INSPECTION));
  r.ev(EvType::CAM_RESULT, BitLabel::WORN_OUT);
  CHECK(r.m.state() == State::AWAIT_REPLACEMENT && r.did(Action::ANNOUNCE_CHANGE_TIP));
  r.ev(EvType::BTN_SHORT);
  CHECK(!r.m.motorCommand());
  r.ev(EvType::DASH_REPLACED);
  CHECK(r.m.state() == State::VERIFYING && r.did(Action::REQUEST_VERIFY_INSPECTION));
  r.ev(EvType::CAM_RESULT, BitLabel::NORMAL);
  CHECK(r.m.state() == State::RETURN_HOME && r.m.tipVerified() && r.did(Action::REQUEST_HOME));
  r.ev(EvType::CAM_HOME_DONE);
  CHECK(r.m.state() == State::AWAIT_ARM_DOWN);
  r.ev(EvType::DASH_ARM_DOWN);
  CHECK(r.m.state() == State::READY_TO_RESTART && r.did(Action::PERSIST_PENDING_OFF));
  r.ev(EvType::DASH_RESTART);
  CHECK(!r.m.motorCommand());           // dashboard alone: no
  r.ev(EvType::BTN_SHORT);
  CHECK(r.m.motorCommand() && r.m.cycleId() == 2);
}

TEST(fsm_restart_needs_both_inside_window) {
  Rig r;
  r.toFaultInspection();
  r.ev(EvType::CAM_RESULT, BitLabel::NORMAL);
  CHECK(r.m.state() == State::RESULT_REVIEW);
  r.ev(EvType::DASH_ACK); r.ev(EvType::CAM_HOME_DONE); r.ev(EvType::BTN_LONG);
  CHECK(r.m.state() == State::READY_TO_RESTART);
  r.ev(EvType::BTN_SHORT);
  r.t += 31000; r.m.tick(r.t);           // button confirmation expires
  r.ev(EvType::DASH_RESTART);
  CHECK(!r.m.motorCommand());
  r.ev(EvType::BTN_SHORT);
  CHECK(r.m.motorCommand());
}

TEST(fsm_unknown_never_normal_and_auto_retry) {
  Rig r;
  r.toFaultInspection();
  r.ev(EvType::CAM_RESULT, BitLabel::UNKNOWN);
  CHECK(r.m.state() == State::INSPECTING && r.m.inspectionAttempt() == 2);  // one automatic retry
  r.ev(EvType::CAM_FAILED);
  CHECK(r.m.state() == State::RESULT_REVIEW && r.m.retryNeeded());
  r.ev(EvType::DASH_ACK);                // acknowledging an UNKNOWN must not continue
  CHECK(r.m.state() == State::RESULT_REVIEW && !r.m.tipVerified());
  r.ev(EvType::CAM_RESULT, BitLabel::BROKEN, ResultSource::OPERATOR);  // operator labels from image
  CHECK(r.m.state() == State::AWAIT_REPLACEMENT && r.m.lastSource() == ResultSource::OPERATOR);
}

TEST(fsm_camera_failure_cannot_clear_fault) {
  Rig r;
  r.toFaultInspection();
  for (int i = 0; i < 5; ++i) r.ev(EvType::CAM_FAILED);
  CHECK(!r.m.motorCommand());
  r.ev(EvType::BTN_SHORT); r.ev(EvType::DASH_RESTART); r.ev(EvType::CAM_HOME_DONE);
  CHECK(!r.m.motorCommand() && r.m.state() == State::RESULT_REVIEW);
}

TEST(fsm_verify_failure_keeps_locked) {
  Rig r;
  r.toFaultInspection();
  r.ev(EvType::CAM_RESULT, BitLabel::BROKEN);
  r.ev(EvType::DASH_REPLACED);
  r.ev(EvType::CAM_RESULT, BitLabel::NO_BIT);
  CHECK(r.m.state() == State::AWAIT_REPLACEMENT && !r.m.tipVerified());
  r.ev(EvType::DASH_ARM_DOWN); r.ev(EvType::DASH_RESTART); r.ev(EvType::BTN_SHORT);
  CHECK(!r.m.motorCommand());
}

TEST(fsm_sensor_fail_while_running) {
  Rig r;
  r.ev(EvType::BTN_SHORT);
  CHECK(r.m.motorCommand());
  r.ev(EvType::SENSOR_FAIL);
  CHECK(!r.m.motorCommand() && r.m.state() == State::FAULT_LOCKOUT && r.m.fault() == FaultCode::SENSOR);
  r.ev(EvType::DASH_CLEAR_FAULT);
  CHECK(r.m.state() == State::FAULT_LOCKOUT);  // sensor still bad
  r.ev(EvType::SENSOR_OK); r.ev(EvType::DASH_CLEAR_FAULT);
  CHECK(r.m.state() == State::AWAIT_ARM_UP);   // inspection still required
}

TEST(fsm_start_refused_when_sensor_bad) {
  Rig r;
  r.ev(EvType::SENSOR_FAIL); r.ev(EvType::BTN_SHORT);
  CHECK(!r.m.motorCommand() && strlen(r.m.lastReject()) > 0);
}

TEST(fsm_reboot_with_pending_inspection) {
  StateMachine m; m.begin(0, true, 41);
  Event e{}; e.type = EvType::SELF_TEST_PASS; m.handle(e, 1);
  CHECK(m.state() == State::AWAIT_ARM_UP && m.fault() == FaultCode::POWER_LOSS_DURING_INSPECTION);
  e.type = EvType::BTN_SHORT; m.handle(e, 2);
  CHECK(!m.motorCommand());
}

TEST(fsm_spindown_timeout_unconfirmed) {
  Rig r;
  r.ev(EvType::BTN_SHORT); r.ev(EvType::VIB_TRIP);
  CHECK(r.m.state() == State::SPINDOWN && !r.m.motorCommand());
  r.t += 3500; r.m.tick(r.t);
  CHECK(r.m.state() == State::AWAIT_ARM_UP && !r.m.stopConfirmed());
}

TEST(fsm_operator_stop) {
  Rig r;
  r.ev(EvType::BTN_SHORT); r.ev(EvType::DASH_STOP);
  CHECK(r.m.state() == State::IDLE && !r.m.motorCommand());
}

// ---------------------------------------------------------------- camera session
struct Wire {
  std::vector<std::vector<uint8_t>> sent;
  static void cb(void* ctx, const uint8_t* d, size_t n) { static_cast<Wire*>(ctx)->sent.emplace_back(d, d + n); }
};
static Frame parseOne(const std::vector<uint8_t>& b) { Parser p; for (auto x : b) if (p.feed(x)) return p.frame(); return Frame{}; }
static void reply(CameraSession& s, MsgType t, uint16_t cyc, uint8_t seq, const Frame* pl, uint32_t now) {
  Frame f{}; f.type = t; f.cycle_id = cyc; f.seq = seq;
  if (pl) { f.len = pl->len; memcpy(f.payload, pl->payload, pl->len); }
  for (auto b : enc(f)) s.feed(b, now);
}

TEST(camsession_happy_path) {
  Wire w; CameraSession s; s.begin(&Wire::cb, &w);
  s.requestInspection(InspectMode::FAULT_INSPECTION, 5, 1, 0);
  Frame req = parseOne(w.sent.back());
  CHECK(req.type == MsgType::INSPECTION_REQUEST && req.cycle_id == 5);
  Frame p{};
  putMotionReply(p, {MotionStatus::SKIPPED_MOTION_DISABLED, 0}); reply(s, MsgType::SERVO_POSITIONED, 5, req.seq, &p, 100);
  CHECK(s.phase() == CamPhase::WAIT_CAPTURE);
  putImageCaptured(p, {3, 12000, ImageQuality::OK, 250, 120}); reply(s, MsgType::IMAGE_CAPTURED, 5, req.seq, &p, 200);
  CHECK(s.hasImage() && s.lastImage().image_id == 3);
  putClassification(p, {BitLabel::NO_BIT, kConfidenceNotAvailable, 3, ResultSource::REFERENCE_COMPARE, 50});
  reply(s, MsgType::CLASSIFICATION_RESULT, 5, req.seq, &p, 300);
  Event e{};
  CHECK(s.popEvent(e) && e.type == EvType::CAM_RESULT && e.label == BitLabel::NO_BIT);
}

TEST(camsession_stale_reply_ignored) {
  Wire w; CameraSession s; s.begin(&Wire::cb, &w);
  s.requestInspection(InspectMode::FAULT_INSPECTION, 5, 1, 0);
  Frame req = parseOne(w.sent.back());
  Frame p{}; putClassification(p, {BitLabel::NORMAL, 90, 1, ResultSource::ONBOARD_MODEL, 0});
  reply(s, MsgType::CLASSIFICATION_RESULT, 4, req.seq, &p, 10);                   // old cycle
  reply(s, MsgType::CLASSIFICATION_RESULT, 5, static_cast<uint8_t>(req.seq + 1), &p, 10);  // wrong seq
  Event e{};
  CHECK(!s.popEvent(e) && s.staleFrames() == 2);
}

TEST(camsession_resend_then_fail) {
  Wire w; CameraSession s; s.begin(&Wire::cb, &w);
  s.requestInspection(InspectMode::REPLACEMENT_VERIFY, 9, 1, 0);
  size_t n0 = w.sent.size();
  s.tick(1600); s.tick(3200);
  CHECK(w.sent.size() == n0 + 2);
  CHECK(parseOne(w.sent.back()).seq == parseOne(w.sent[n0 - 1]).seq);  // same seq on resend
  s.tick(4800);
  Event e{};
  CHECK(s.popEvent(e) && e.type == EvType::CAM_FAILED && e.detail == 0xFD);
}

TEST(camsession_home_skipped_counts_as_done) {
  Wire w; CameraSession s; s.begin(&Wire::cb, &w);
  s.requestHome(2, 0);
  Frame req = parseOne(w.sent.back());
  Frame p{}; putMotionReply(p, {MotionStatus::SKIPPED_MOTION_DISABLED, 90});
  reply(s, MsgType::SERVO_HOME, 2, req.seq, &p, 50);
  Event e{};
  CHECK(s.popEvent(e) && e.type == EvType::CAM_HOME_DONE && s.lastMotion() == MotionStatus::SKIPPED_MOTION_DISABLED);
}

TEST(camsession_link_status) {
  Wire w; CameraSession s; s.begin(&Wire::cb, &w);
  CHECK(!s.linkUp(0));
  s.tick(2500);
  CHECK(parseOne(w.sent.back()).type == MsgType::PING);
  Frame p{}; putCameraReady(p, {kProtocolVersion, kCamFlagCameraOk});
  reply(s, MsgType::CAMERA_READY, 0, 0, &p, 2600);
  CHECK(s.linkUp(2700) && (s.cameraFlags() & kCamFlagCameraOk));
  CHECK(!s.linkUp(9000));
}

// ---------------------------------------------------------------- vision (ESP32-CAM)
static std::vector<uint8_t> pattern(int shift, int bright, bool tip) {
  std::vector<uint8_t> g(kGrayW * kGrayH);
  for (int y = 0; y < kGrayH; ++y)
    for (int x = 0; x < kGrayW; ++x) {
      int v = bright + (((x + shift) / 8 + y / 8) % 2 ? 40 : -40);   // textured background
      if (tip && abs(x - 80) < 12 && y > 30) v = 230;                  // the "bit"
      g[y * kGrayW + x] = static_cast<uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v);
    }
  return g;
}
static const QualityThresholds kQt = {35, 220, 60};
static const RefThresholds kRt = {120, 80};

TEST(vision_quality_gates) {
  auto ok = pattern(0, 120, true);
  CHECK(measure(ok.data(), kGrayW, kGrayH, kQt).quality == ImageQuality::OK);
  std::vector<uint8_t> dark(kGrayW * kGrayH, 10), flat(kGrayW * kGrayH, 120);
  CHECK(measure(dark.data(), kGrayW, kGrayH, kQt).quality == ImageQuality::TOO_DARK);
  CHECK(measure(flat.data(), kGrayW, kGrayH, kQt).quality == ImageQuality::BLURRY);
}

TEST(vision_reference_compare) {
  auto good = pattern(0, 120, true), empty = pattern(0, 120, false);
  auto same = pattern(0, 125, true);  // small lighting change
  int n = kGrayW * kGrayH;
  CHECK(refDiff(good.data(), same.data(), n) < 20);
  auto v = classifyByReference(same.data(), good.data(), empty.data(), n, ImageQuality::OK, kRt);
  CHECK(v.label == BitLabel::NORMAL && v.source == ResultSource::REFERENCE_COMPARE);
  v = classifyByReference(empty.data(), good.data(), empty.data(), n, ImageQuality::OK, kRt);
  CHECK(v.label == BitLabel::NO_BIT);
  auto changed = pattern(4, 120, true);  // scene changed: not NORMAL
  v = classifyByReference(changed.data(), good.data(), empty.data(), n, ImageQuality::OK, kRt);
  CHECK(v.label == BitLabel::UNKNOWN);
  v = classifyByReference(same.data(), good.data(), empty.data(), n, ImageQuality::BLURRY, kRt);
  CHECK(v.label == BitLabel::UNKNOWN);   // bad image never classified
  v = classifyByReference(same.data(), nullptr, nullptr, n, ImageQuality::OK, kRt);
  CHECK(v.label == BitLabel::UNKNOWN && v.source == ResultSource::NONE);  // no references
}

TEST(camsession_motion_progress_is_info_only) {
  Wire w; CameraSession s; s.begin(&Wire::cb, &w);
  s.requestInspection(InspectMode::FAULT_INSPECTION, 7, 1, 0);
  Frame req = parseOne(w.sent.back());
  Frame p{}; putMotionProgress(p, {45, 100, 0, 1, 3});
  reply(s, MsgType::MOTION_PROGRESS, 7, req.seq, &p, 50);
  CHECK(s.hasPose() && s.pose().orbit_deg == 45 && s.pose().focus_deg == 100 && s.pose().moving == 1);
  CHECK(s.phase() == CamPhase::WAIT_POSITION);  // progress never counts as positioned
  Event e{};
  CHECK(!s.popEvent(e));
  putMotionProgress(p, {45, 200, 0, 1, 3});      // focus 200 deg is invalid
  reply(s, MsgType::MOTION_PROGRESS, 7, req.seq, &p, 60);
  CHECK(s.pose().focus_deg == 100);
}

int main() {
  RUN(protocol_roundtrip);
  RUN(protocol_crc_known_vector);
  RUN(protocol_rejects_corruption_and_resyncs);
  RUN(protocol_rejects_oversize_and_bad_fields);
  RUN(protocol_copies_in_sync);
  RUN(features_sine);
  RUN(anomaly_uncalibrated_only_absolute_limit);
  RUN(anomaly_baseline_and_debounced_trip);
  RUN(anomaly_loss_of_load_is_possible_breakage);
  RUN(fsm_boot_motor_off_and_selftest_fail_locks);
  RUN(fsm_dashboard_alone_never_starts);
  RUN(fsm_full_workflow_worn_tip);
  RUN(fsm_restart_needs_both_inside_window);
  RUN(fsm_unknown_never_normal_and_auto_retry);
  RUN(fsm_camera_failure_cannot_clear_fault);
  RUN(fsm_verify_failure_keeps_locked);
  RUN(fsm_sensor_fail_while_running);
  RUN(fsm_start_refused_when_sensor_bad);
  RUN(fsm_reboot_with_pending_inspection);
  RUN(fsm_spindown_timeout_unconfirmed);
  RUN(fsm_operator_stop);
  RUN(camsession_happy_path);
  RUN(camsession_stale_reply_ignored);
  RUN(camsession_resend_then_fail);
  RUN(camsession_home_skipped_counts_as_done);
  RUN(camsession_link_status);
  RUN(camsession_motion_progress_is_info_only);
  RUN(vision_quality_gates);
  RUN(vision_reference_compare);
  printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
