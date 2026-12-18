// DrillSense UART protocol between the GLYPH C3 (main controller) and the ESP32-CAM.
// CANONICAL COPY: firmware/shared/ds_protocol.h. Copies live in both sketches
// (Arduino cannot include files outside the sketch folder). Run
// `python tools/sync_shared.py` after editing; the host tests fail if copies drift.
//
// Pure C++ (no Arduino headers), so it is unit-tested on the PC.
//
// Frame layout (all multi-byte fields little-endian):
//   0xA5 0x5A | type u8 | cycle_id u16 | seq u8 | len u8 | payload[len] | crc16 u16
// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type..payload.
// The parser resynchronises on the next 0xA5 0x5A after any error, so the
// ESP32-C3 ROM boot log that appears on GPIO21 after every reset is discarded.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ds {

constexpr uint8_t kSync0 = 0xA5;
constexpr uint8_t kSync1 = 0x5A;
constexpr uint8_t kMaxPayload = 48;
constexpr size_t kHeaderLen = 7;  // sync0 sync1 type cycle(2) seq len
constexpr size_t kMaxFrame = kHeaderLen + kMaxPayload + 2;
constexpr uint8_t kProtocolVersion = 1;

enum class MsgType : uint8_t {
  INSPECTION_REQUEST = 0x01,     // C3 -> CAM  payload: InspectionRequest
  CAMERA_READY = 0x02,           // CAM -> C3  payload: CameraReady (also reply to PING)
  IMAGE_CAPTURED = 0x03,         // CAM -> C3  payload: ImageCaptured
  CLASSIFICATION_RESULT = 0x04,  // CAM -> C3  payload: ClassificationResult
  INSPECTION_FAILED = 0x05,      // CAM -> C3  payload: u8 FailReason
  SERVO_HOME = 0x06,             // C3 -> CAM request (no payload); CAM -> C3 reply payload: MotionReply
  SERVO_POSITIONED = 0x07,       // CAM -> C3  payload: MotionReply
  ERROR = 0x08,                  // either way payload: u8 error code
  PING = 0x09,                   // C3 -> CAM  no payload; CAM answers CAMERA_READY
  MOTION_PROGRESS = 0x0A,        // CAM -> C3  payload: MotionProgress (sent ~every 100 ms while moving,
                                 //            and once when motion ends). Informational only: never
                                 //            counts as "positioned".
};

enum class InspectMode : uint8_t { FAULT_INSPECTION = 0, REPLACEMENT_VERIFY = 1 };

// Primary classification states required by the spec, plus UNKNOWN.
// UNKNOWN covers low confidence, bad image and "no validated model".
enum class BitLabel : uint8_t { NORMAL = 0, WORN_OUT = 1, BROKEN = 2, NO_BIT = 3, UNKNOWN = 4 };

enum class ResultSource : uint8_t {
  NONE = 0,               // nothing ran (UNKNOWN)
  REFERENCE_COMPARE = 1,  // on-camera comparison against operator-captured reference images
  ONBOARD_MODEL = 2,      // on-camera trained model (not shipped yet)
  HOST_MODEL = 3,         // laptop-side model via dashboard
  OPERATOR = 4,           // human looked at the image on the dashboard
};

enum class MotionStatus : uint8_t { OK = 0, SKIPPED_MOTION_DISABLED = 1, FAILED = 2 };

enum class ImageQuality : uint8_t { OK = 0, TOO_DARK = 1, TOO_BRIGHT = 2, BLURRY = 3, CAPTURE_ERROR = 4 };

enum class FailReason : uint8_t {
  CAMERA_INIT = 1,
  CAPTURE = 2,
  QUALITY = 3,
  MOTION = 4,
  BUSY = 5,
  BAD_REQUEST = 6,
};

constexpr uint8_t kConfidenceNotAvailable = 0xFF;

struct Frame {
  MsgType type;
  uint16_t cycle_id;
  uint8_t seq;
  uint8_t len;
  uint8_t payload[kMaxPayload];
};

// ---- Payload structs (encoded field by field, never memcpy'd, so layout is explicit) ----
struct InspectionRequest { InspectMode mode; uint8_t attempt; };
struct CameraReady { uint8_t protocol_version; uint8_t flags; };  // flags: see kCamFlag*
constexpr uint8_t kCamFlagCameraOk = 0x01;
constexpr uint8_t kCamFlagMotionEnabled = 0x02;
constexpr uint8_t kCamFlagWifiOk = 0x04;
constexpr uint8_t kCamFlagHasReference = 0x08;
struct MotionReply { MotionStatus status; int16_t angle_deg; };
// Live camera pose. Angles are the COMMANDED (open-loop) positions: there is no
// encoder or homing switch, so a stepper that skips steps is not detected.
struct MotionProgress {
  int16_t orbit_deg;      // orbit ring angle (+90 = park/home, 0 = inspect by default)
  int16_t focus_deg;      // focus servo angle 0..180
  int16_t target_deg;     // where the orbit is heading
  uint8_t moving;         // 1 while moving
  uint8_t enabled_mask;   // bit0 stepper enabled, bit1 focus servo enabled
};
struct ImageCaptured {
  uint16_t image_id;
  uint32_t jpeg_len;
  ImageQuality quality;
  uint16_t sharpness;   // Laplacian variance of the downscaled grey image, clipped to 65535
  uint8_t brightness;   // mean grey level 0..255
};
struct ClassificationResult {
  BitLabel label;
  uint8_t confidence_pct;  // kConfidenceNotAvailable unless a calibrated model provides one
  uint16_t image_id;
  ResultSource source;
  uint16_t diff_score;     // reference-compare score (0 = identical); 0xFFFF when not computed
};

uint16_t crc16(const uint8_t* data, size_t len);

// Encodes a frame into out (size >= kMaxFrame). Returns bytes written, 0 on error.
size_t encode(const Frame& f, uint8_t* out, size_t out_size);

// Builders: fill f.payload/f.len for a given payload struct.
void putInspectionRequest(Frame& f, const InspectionRequest& p);
void putCameraReady(Frame& f, const CameraReady& p);
void putMotionReply(Frame& f, const MotionReply& p);
void putImageCaptured(Frame& f, const ImageCaptured& p);
void putClassification(Frame& f, const ClassificationResult& p);
void putMotionProgress(Frame& f, const MotionProgress& p);
void putU8(Frame& f, uint8_t v);

// Readers: return false when the payload is too short or a field is out of range.
bool getInspectionRequest(const Frame& f, InspectionRequest& p);
bool getCameraReady(const Frame& f, CameraReady& p);
bool getMotionReply(const Frame& f, MotionReply& p);
bool getImageCaptured(const Frame& f, ImageCaptured& p);
bool getClassification(const Frame& f, ClassificationResult& p);
bool getMotionProgress(const Frame& f, MotionProgress& p);
bool getU8(const Frame& f, uint8_t& v);

const char* labelName(BitLabel l);
const char* msgTypeName(MsgType t);

// Streaming parser: feed one byte at a time; returns true when a complete,
// CRC-valid frame is available in frame().
class Parser {
 public:
  bool feed(uint8_t b);
  const Frame& frame() const { return frame_; }
  uint32_t crcErrors() const { return crc_errors_; }
  uint32_t framingErrors() const { return framing_errors_; }
  void reset() { state_ = 0; }

 private:
  uint8_t buf_[kMaxFrame];
  size_t pos_ = 0;
  uint8_t state_ = 0;  // 0 sync0, 1 sync1, 2 body
  size_t need_ = 0;
  Frame frame_{};
  uint32_t crc_errors_ = 0;
  uint32_t framing_errors_ = 0;
};

}  // namespace ds
