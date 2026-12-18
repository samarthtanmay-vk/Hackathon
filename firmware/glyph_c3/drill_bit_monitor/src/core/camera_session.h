// Main-controller side of the camera UART link. Pure C++ (host-tested).
// Tracks one outstanding request, matches replies by cycle_id + seq, retries on
// silence and reports failure on timeout. A request is only "done" when the
// camera says so; sending a command is never treated as success.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "../protocol/ds_protocol.h"
#include "state_machine.h"

namespace ds {

struct CameraSessionConfig {
  uint32_t first_reply_timeout_ms = 1500;  // no reply at all -> resend
  uint8_t max_resends = 2;
  uint32_t inspection_timeout_ms = 20000;  // whole inspection (motion + capture + classify)
  uint32_t home_timeout_ms = 15000;
  uint32_t ping_interval_ms = 2000;
  uint32_t link_lost_ms = 6000;            // no CAMERA_READY for this long -> link down
};

enum class CamPhase : uint8_t { IDLE, WAIT_POSITION, WAIT_CAPTURE, WAIT_RESULT, WAIT_HOME };
const char* camPhaseName(CamPhase p);

class CameraSession {
 public:
  typedef void (*SendFn)(void* ctx, const uint8_t* data, size_t len);
  explicit CameraSession(const CameraSessionConfig& c = CameraSessionConfig()) : cfg_(c) {}
  void begin(SendFn fn, void* ctx) { send_ = fn; ctx_ = ctx; }

  void requestInspection(InspectMode mode, uint16_t cycle_id, uint8_t attempt, uint32_t now);
  void requestHome(uint16_t cycle_id, uint32_t now);
  void cancel() { phase_ = CamPhase::IDLE; }
  void feed(uint8_t b, uint32_t now);
  void tick(uint32_t now);
  bool popEvent(Event& e);

  bool linkUp(uint32_t now) const { return seen_ready_ && now - last_ready_ms_ <= cfg_.link_lost_ms; }
  uint8_t cameraFlags() const { return flags_; }
  CamPhase phase() const { return phase_; }
  const ImageCaptured& lastImage() const { return last_image_; }
  bool hasImage() const { return has_image_; }
  const ClassificationResult& lastResult() const { return last_result_; }
  int16_t lastAngle() const { return last_angle_; }
  // Live pose from MOTION_PROGRESS (commanded, open-loop).
  const MotionProgress& pose() const { return pose_; }
  bool hasPose() const { return has_pose_; }
  uint32_t poseAgeMs(uint32_t now) const { return now - pose_ms_; }
  MotionStatus lastMotion() const { return last_motion_; }
  uint32_t crcErrors() const { return parser_.crcErrors(); }
  uint32_t staleFrames() const { return stale_; }
  uint32_t resends() const { return resends_total_; }
  uint8_t lastFailReason() const { return fail_reason_; }

 private:
  void sendFrame(MsgType t, uint16_t cycle, uint8_t seq, const Frame* payload_src);
  void resend(uint32_t now);
  void finish(const Event& e);
  void onFrame(const Frame& f, uint32_t now);

  CameraSessionConfig cfg_;
  SendFn send_ = nullptr;
  void* ctx_ = nullptr;
  Parser parser_;
  CamPhase phase_ = CamPhase::IDLE;
  uint16_t cycle_ = 0;
  uint8_t seq_ = 0;
  InspectionRequest req_{InspectMode::FAULT_INSPECTION, 0};
  uint32_t sent_ms_ = 0, started_ms_ = 0, last_ping_ms_ = 0, last_ready_ms_ = 0;
  bool got_reply_ = false, seen_ready_ = false, has_image_ = false;
  uint8_t resends_ = 0;
  uint32_t resends_total_ = 0, stale_ = 0;
  uint8_t flags_ = 0, fail_reason_ = 0;
  ImageCaptured last_image_{};
  ClassificationResult last_result_{BitLabel::UNKNOWN, kConfidenceNotAvailable, 0, ResultSource::NONE, 0xFFFF};
  int16_t last_angle_ = 0;
  MotionProgress pose_{90, 90, 90, 0, 0};
  bool has_pose_ = false;
  uint32_t pose_ms_ = 0;
  MotionStatus last_motion_ = MotionStatus::OK;
  static constexpr int kQ = 4;
  Event q_[kQ];
  int qh_ = 0, qt_ = 0;
};

}  // namespace ds
