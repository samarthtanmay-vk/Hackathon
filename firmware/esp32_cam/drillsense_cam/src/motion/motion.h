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
  void begin();
  bool enabled() const;
  MotionStatus moveToInspection(int16_t& angle_out);
  MotionStatus home(int16_t& angle_out);
  MotionStatus moveOrbitTo(int16_t deg);
  void setFocus(int deg);
  int16_t angle() const { return orbit_deg_; }
  void release();  // de-energise stepper coils (they get hot)

 private:
  void stepOnce(int dir);
  int16_t orbit_deg_ = 90;
  long pos_steps_ = 0;  // relative to home
  int phase_ = 0;
};

}  // namespace ds
