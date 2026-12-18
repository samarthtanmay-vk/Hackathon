#include "camera_session.h"

namespace ds {

const char* camPhaseName(CamPhase p) {
  switch (p) {
    case CamPhase::IDLE: return "IDLE";
    case CamPhase::WAIT_POSITION: return "WAIT_POSITION";
    case CamPhase::WAIT_CAPTURE: return "WAIT_CAPTURE";
    case CamPhase::WAIT_RESULT: return "WAIT_RESULT";
    case CamPhase::WAIT_HOME: return "WAIT_HOME";
  }
  return "?";
}

void CameraSession::sendFrame(MsgType t, uint16_t cycle, uint8_t seq, const Frame* src) {
  if (!send_) return;
  Frame f{};
  f.type = t;
  f.cycle_id = cycle;
  f.seq = seq;
  f.len = 0;
  if (src) { f.len = src->len; for (uint8_t i = 0; i < src->len; ++i) f.payload[i] = src->payload[i]; }
  uint8_t buf[kMaxFrame];
  const size_t n = encode(f, buf, sizeof(buf));
  if (n) send_(ctx_, buf, n);
}

void CameraSession::requestInspection(InspectMode mode, uint16_t cycle_id, uint8_t attempt, uint32_t now) {
  cycle_ = cycle_id;
  ++seq_;
  req_ = {mode, attempt};
  phase_ = CamPhase::WAIT_POSITION;
  started_ms_ = sent_ms_ = now;
  got_reply_ = false;
  resends_ = 0;
  has_image_ = false;
  Frame p{};
  putInspectionRequest(p, req_);
  sendFrame(MsgType::INSPECTION_REQUEST, cycle_, seq_, &p);
}

void CameraSession::requestHome(uint16_t cycle_id, uint32_t now) {
  cycle_ = cycle_id;
  ++seq_;
  phase_ = CamPhase::WAIT_HOME;
  started_ms_ = sent_ms_ = now;
  got_reply_ = false;
  resends_ = 0;
  sendFrame(MsgType::SERVO_HOME, cycle_, seq_, nullptr);
}

void CameraSession::resend(uint32_t now) {
  ++resends_;
  ++resends_total_;
  sent_ms_ = now;
  if (phase_ == CamPhase::WAIT_HOME) { sendFrame(MsgType::SERVO_HOME, cycle_, seq_, nullptr); return; }
  Frame p{};
  putInspectionRequest(p, req_);
  sendFrame(MsgType::INSPECTION_REQUEST, cycle_, seq_, &p);  // same seq: camera de-duplicates
}

void CameraSession::finish(const Event& e) {
  phase_ = CamPhase::IDLE;
  const int n = (qt_ + 1) % kQ;
  if (n == qh_) return;
  q_[qt_] = e;
  qt_ = n;
}

bool CameraSession::popEvent(Event& e) {
  if (qh_ == qt_) return false;
  e = q_[qh_];
  qh_ = (qh_ + 1) % kQ;
  return true;
}

void CameraSession::feed(uint8_t b, uint32_t now) {
  if (parser_.feed(b)) onFrame(parser_.frame(), now);
}

void CameraSession::onFrame(const Frame& f, uint32_t now) {
  if (f.type == MsgType::CAMERA_READY) {
    CameraReady r{};
    if (getCameraReady(f, r)) { seen_ready_ = true; last_ready_ms_ = now; flags_ = r.flags; }
    return;
  }
  if (f.type == MsgType::MOTION_PROGRESS) {  // informational: never advances a request
    MotionProgress mp{};
    if (getMotionProgress(f, mp)) { pose_ = mp; has_pose_ = true; pose_ms_ = now; last_angle_ = mp.orbit_deg; }
    return;
  }
  if (phase_ == CamPhase::IDLE || f.cycle_id != cycle_ || f.seq != seq_) { ++stale_; return; }
  got_reply_ = true;
  last_ready_ms_ = now;  // any valid reply proves the link
  seen_ready_ = true;
  Event e{};
  switch (f.type) {
    case MsgType::SERVO_POSITIONED: {
      MotionReply m{};
      if (!getMotionReply(f, m)) return;
      last_motion_ = m.status;
      last_angle_ = m.angle_deg;
      if (m.status == MotionStatus::FAILED) { fail_reason_ = static_cast<uint8_t>(FailReason::MOTION); e.type = EvType::CAM_FAILED; e.detail = fail_reason_; finish(e); }
      else if (phase_ == CamPhase::WAIT_POSITION) phase_ = CamPhase::WAIT_CAPTURE;
      return;
    }
    case MsgType::IMAGE_CAPTURED: {
      ImageCaptured ic{};
      if (!getImageCaptured(f, ic)) return;
      last_image_ = ic;
      has_image_ = true;
      phase_ = CamPhase::WAIT_RESULT;
      return;
    }
    case MsgType::CLASSIFICATION_RESULT: {
      ClassificationResult r{};
      if (!getClassification(f, r)) return;
      last_result_ = r;
      e.type = EvType::CAM_RESULT;
      e.label = r.label;
      e.source = r.source;
      finish(e);
      return;
    }
    case MsgType::INSPECTION_FAILED:
    case MsgType::ERROR: {
      uint8_t reason = 0;
      getU8(f, reason);
      fail_reason_ = reason;
      e.type = phase_ == CamPhase::WAIT_HOME ? EvType::CAM_HOME_FAILED : EvType::CAM_FAILED;
      e.detail = reason;
      finish(e);
      return;
    }
    case MsgType::SERVO_HOME: {
      MotionReply m{};
      if (phase_ != CamPhase::WAIT_HOME || !getMotionReply(f, m)) return;
      last_motion_ = m.status;
      last_angle_ = m.angle_deg;
      e.type = m.status == MotionStatus::FAILED ? EvType::CAM_HOME_FAILED : EvType::CAM_HOME_DONE;
      finish(e);
      return;
    }
    default:
      ++stale_;
      return;
  }
}

void CameraSession::tick(uint32_t now) {
  if (phase_ == CamPhase::IDLE) {
    if (now - last_ping_ms_ >= cfg_.ping_interval_ms) {
      last_ping_ms_ = now;
      sendFrame(MsgType::PING, cycle_, 0, nullptr);
    }
    return;
  }
  const uint32_t limit = phase_ == CamPhase::WAIT_HOME ? cfg_.home_timeout_ms : cfg_.inspection_timeout_ms;
  if (now - started_ms_ >= limit) {
    Event e{};
    e.type = phase_ == CamPhase::WAIT_HOME ? EvType::CAM_HOME_FAILED : EvType::CAM_FAILED;
    e.detail = 0xFE;  // timeout
    fail_reason_ = 0xFE;
    finish(e);
    return;
  }
  if (!got_reply_ && now - sent_ms_ >= cfg_.first_reply_timeout_ms) {
    if (resends_ < cfg_.max_resends) resend(now);
    else {
      Event e{};
      e.type = phase_ == CamPhase::WAIT_HOME ? EvType::CAM_HOME_FAILED : EvType::CAM_FAILED;
      e.detail = 0xFD;  // no response
      fail_reason_ = 0xFD;
      finish(e);
    }
  }
}

}  // namespace ds
