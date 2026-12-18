// Camera motion: 28BYJ-48 orbit stepper (ULN2003) + optional focus servo.
// Both are compile-time gated OFF (see cam_config.h). When disabled, every call
// returns SKIPPED_MOTION_DISABLED so the main controller knows nothing moved.
// No homing switch exists: the orbit is assumed parked at ORBIT_HOME_DEG at power-up.
#pragma once
#include <Arduino.h>

#include "../protocol/ds_protocol.h"

namespace ds {

class CameraMotion {
 public:
  // Called ~every 100 ms while moving and once when a move ends (live pose for the dashboard).
  typedef void (*ProgressFn)(int16_t orbit_deg, int16_t focus_deg, int16_t target_deg, bool moving);
  void setProgress(ProgressFn fn) { progress_ = fn; }
  void begin();
  bool enabled() const;
  MotionStatus moveToInspection(int16_t& angle_out);
  MotionStatus home(int16_t& angle_out);
  MotionStatus moveOrbitTo(int16_t deg);
  void setFocus(int deg);
  int16_t angle() const { return orbit_deg_; }
  int16_t focus() const { return focus_deg_; }
  uint8_t enabledMask() const;
  void release();  // de-energise stepper coils (they get hot)

 private:
  void stepOnce(int dir);
  void report(int16_t target, bool moving, bool force);
  ProgressFn progress_ = nullptr;
  int16_t focus_deg_ = 90;
  uint32_t last_report_ms_ = 0;
  int16_t orbit_deg_ = 90;
  long pos_steps_ = 0;  // relative to home
  int phase_ = 0;
};

}  // namespace ds
