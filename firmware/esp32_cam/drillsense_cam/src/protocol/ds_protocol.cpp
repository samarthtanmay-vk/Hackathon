// CANONICAL COPY: firmware/shared/ds_protocol.cpp (see ds_protocol.h).
#include "ds_protocol.h"

#include <string.h>

namespace ds {

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

size_t encode(const Frame& f, uint8_t* out, size_t out_size) {
  if (f.len > kMaxPayload) return 0;
  const size_t total = kHeaderLen + f.len + 2;
  if (out_size < total) return 0;
  out[0] = kSync0;
  out[1] = kSync1;
  out[2] = static_cast<uint8_t>(f.type);
  out[3] = static_cast<uint8_t>(f.cycle_id & 0xFF);
  out[4] = static_cast<uint8_t>(f.cycle_id >> 8);
  out[5] = f.seq;
  out[6] = f.len;
  memcpy(out + kHeaderLen, f.payload, f.len);
  const uint16_t crc = crc16(out + 2, kHeaderLen - 2 + f.len);
  out[kHeaderLen + f.len] = static_cast<uint8_t>(crc & 0xFF);
  out[kHeaderLen + f.len + 1] = static_cast<uint8_t>(crc >> 8);
  return total;
}

static void w16(uint8_t* p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void w32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = (v >> (8 * i)) & 0xFF; }
static uint16_t r16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
static uint32_t r32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | (static_cast<uint32_t>(p[3]) << 24); }

void putU8(Frame& f, uint8_t v) { f.payload[0] = v; f.len = 1; }
bool getU8(const Frame& f, uint8_t& v) { if (f.len < 1) return false; v = f.payload[0]; return true; }

void putInspectionRequest(Frame& f, const InspectionRequest& p) {
  f.payload[0] = static_cast<uint8_t>(p.mode); f.payload[1] = p.attempt; f.len = 2;
}
bool getInspectionRequest(const Frame& f, InspectionRequest& p) {
  if (f.len < 2 || f.payload[0] > 1) return false;
  p.mode = static_cast<InspectMode>(f.payload[0]); p.attempt = f.payload[1]; return true;
}

void putCameraReady(Frame& f, const CameraReady& p) { f.payload[0] = p.protocol_version; f.payload[1] = p.flags; f.len = 2; }
bool getCameraReady(const Frame& f, CameraReady& p) {
  if (f.len < 2) return false;
  p.protocol_version = f.payload[0]; p.flags = f.payload[1]; return true;
}

void putMotionReply(Frame& f, const MotionReply& p) {
  f.payload[0] = static_cast<uint8_t>(p.status); w16(f.payload + 1, static_cast<uint16_t>(p.angle_deg)); f.len = 3;
}
bool getMotionReply(const Frame& f, MotionReply& p) {
  if (f.len < 3 || f.payload[0] > 2) return false;
  p.status = static_cast<MotionStatus>(f.payload[0]); p.angle_deg = static_cast<int16_t>(r16(f.payload + 1)); return true;
}

void putMotionProgress(Frame& f, const MotionProgress& p) {
  w16(f.payload, static_cast<uint16_t>(p.orbit_deg)); w16(f.payload + 2, static_cast<uint16_t>(p.focus_deg));
  w16(f.payload + 4, static_cast<uint16_t>(p.target_deg)); f.payload[6] = p.moving; f.payload[7] = p.enabled_mask; f.len = 8;
}
bool getMotionProgress(const Frame& f, MotionProgress& p) {
  if (f.len < 8) return false;
  p.orbit_deg = static_cast<int16_t>(r16(f.payload)); p.focus_deg = static_cast<int16_t>(r16(f.payload + 2));
  p.target_deg = static_cast<int16_t>(r16(f.payload + 4)); p.moving = f.payload[6]; p.enabled_mask = f.payload[7];
  return p.focus_deg >= 0 && p.focus_deg <= 180 && p.orbit_deg >= -180 && p.orbit_deg <= 180;
}

void putImageCaptured(Frame& f, const ImageCaptured& p) {
  w16(f.payload, p.image_id); w32(f.payload + 2, p.jpeg_len); f.payload[6] = static_cast<uint8_t>(p.quality);
  w16(f.payload + 7, p.sharpness); f.payload[9] = p.brightness; f.len = 10;
}
bool getImageCaptured(const Frame& f, ImageCaptured& p) {
  if (f.len < 10 || f.payload[6] > 4) return false;
  p.image_id = r16(f.payload); p.jpeg_len = r32(f.payload + 2); p.quality = static_cast<ImageQuality>(f.payload[6]);
  p.sharpness = r16(f.payload + 7); p.brightness = f.payload[9]; return true;
}

void putClassification(Frame& f, const ClassificationResult& p) {
  f.payload[0] = static_cast<uint8_t>(p.label); f.payload[1] = p.confidence_pct; w16(f.payload + 2, p.image_id);
  f.payload[4] = static_cast<uint8_t>(p.source); w16(f.payload + 5, p.diff_score); f.len = 7;
}
bool getClassification(const Frame& f, ClassificationResult& p) {
  if (f.len < 7 || f.payload[0] > 4 || f.payload[4] > 4) return false;
  if (f.payload[1] > 100 && f.payload[1] != kConfidenceNotAvailable) return false;
  p.label = static_cast<BitLabel>(f.payload[0]); p.confidence_pct = f.payload[1]; p.image_id = r16(f.payload + 2);
  p.source = static_cast<ResultSource>(f.payload[4]); p.diff_score = r16(f.payload + 5); return true;
}

const char* labelName(BitLabel l) {
  switch (l) {
    case BitLabel::NORMAL: return "NORMAL";
    case BitLabel::WORN_OUT: return "WORN_OUT";
    case BitLabel::BROKEN: return "BROKEN";
    case BitLabel::NO_BIT: return "NO_BIT";
    default: return "UNKNOWN";
  }
}

const char* msgTypeName(MsgType t) {
  switch (t) {
    case MsgType::INSPECTION_REQUEST: return "INSPECTION_REQUEST";
    case MsgType::CAMERA_READY: return "CAMERA_READY";
    case MsgType::IMAGE_CAPTURED: return "IMAGE_CAPTURED";
    case MsgType::CLASSIFICATION_RESULT: return "CLASSIFICATION_RESULT";
    case MsgType::INSPECTION_FAILED: return "INSPECTION_FAILED";
    case MsgType::SERVO_HOME: return "SERVO_HOME";
    case MsgType::SERVO_POSITIONED: return "SERVO_POSITIONED";
    case MsgType::ERROR: return "ERROR";
    case MsgType::PING: return "PING";
    case MsgType::MOTION_PROGRESS: return "MOTION_PROGRESS";
  }
  return "?";
}

static bool knownType(uint8_t t) { return t >= 0x01 && t <= 0x0A; }

bool Parser::feed(uint8_t b) {
  switch (state_) {
    case 0:
      if (b == kSync0) state_ = 1;
      return false;
    case 1:
      if (b == kSync1) { state_ = 2; pos_ = 0; need_ = kHeaderLen - 2; }
      else if (b != kSync0) state_ = 0;
      return false;
    default:
      break;
  }
  buf_[pos_++] = b;
  if (pos_ == kHeaderLen - 2) {  // type, cycle(2), seq, len received
    if (!knownType(buf_[0]) || buf_[4] > kMaxPayload) {
      ++framing_errors_;
      state_ = (b == kSync0) ? 1 : 0;
      return false;
    }
    need_ = kHeaderLen - 2 + buf_[4] + 2;
  }
  if (pos_ < need_) return false;
  state_ = 0;
  const size_t body = need_ - 2;
  const uint16_t got = static_cast<uint16_t>(buf_[body] | (buf_[body + 1] << 8));
  if (crc16(buf_, body) != got) { ++crc_errors_; return false; }
  frame_.type = static_cast<MsgType>(buf_[0]);
  frame_.cycle_id = static_cast<uint16_t>(buf_[1] | (buf_[2] << 8));
  frame_.seq = buf_[3];
  frame_.len = buf_[4];
  memcpy(frame_.payload, buf_ + 5, frame_.len);
  return true;
}

}  // namespace ds
