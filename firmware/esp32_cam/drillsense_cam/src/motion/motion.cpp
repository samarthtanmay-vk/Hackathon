#include "motion.h"

#include "../config/cam_config.h"

namespace ds {

static const uint8_t kHalfStep[8][4] = {{1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
                                        {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};
static const int kStepPins[4] = {PIN_STEP_IN1, PIN_STEP_IN2, PIN_STEP_IN3, PIN_STEP_IN4};

bool CameraMotion::enabled() const { return ENABLE_STEPPER || ENABLE_FOCUS_SERVO; }

void CameraMotion::begin() {
  orbit_deg_ = ORBIT_HOME_DEG;
  pos_steps_ = 0;
#if ENABLE_STEPPER
  for (int p : kStepPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
#endif
#if ENABLE_FOCUS_SERVO
  ledcAttach(PIN_FOCUS_SERVO, 50, 14);
  setFocus(FOCUS_HOME_DEG);
#endif
}

void CameraMotion::stepOnce(int dir) {
  phase_ = (phase_ + (dir > 0 ? 1 : 7)) % 8;
  for (int i = 0; i < 4; ++i) digitalWrite(kStepPins[i], kHalfStep[phase_][i]);
  pos_steps_ += dir;
}

void CameraMotion::release() {
#if ENABLE_STEPPER
  for (int p : kStepPins) digitalWrite(p, LOW);
#endif
}

MotionStatus CameraMotion::moveOrbitTo(int16_t deg) {
#if ENABLE_STEPPER
  if (deg < ORBIT_MIN_DEG || deg > ORBIT_MAX_DEG) return MotionStatus::FAILED;
  const float steps_per_ring_deg = STEPS_PER_OUTPUT_REV * ORBIT_GEAR_RATIO / 360.0f;
  const long target = lroundf((deg - ORBIT_HOME_DEG) * steps_per_ring_deg);
  while (pos_steps_ != target) {
    stepOnce(target > pos_steps_ ? 1 : -1);
    delayMicroseconds(STEP_INTERVAL_US);
    if ((pos_steps_ & 255) == 0) yield();
  }
  release();
  orbit_deg_ = deg;
  return MotionStatus::OK;
#else
  (void)deg;
  return MotionStatus::SKIPPED_MOTION_DISABLED;
#endif
}

void CameraMotion::setFocus(int deg) {
#if ENABLE_FOCUS_SERVO
  deg = constrain(deg, 0, 180);
  const uint32_t us = SERVO_MIN_US + (uint32_t)(SERVO_MAX_US - SERVO_MIN_US) * deg / 180;
  ledcWrite(PIN_FOCUS_SERVO, us * 16384UL / 20000UL);
#else
  (void)deg;
#endif
}

MotionStatus CameraMotion::moveToInspection(int16_t& angle_out) {
  MotionStatus s = moveOrbitTo(ORBIT_INSPECT_DEG);
  angle_out = orbit_deg_;
  if (s == MotionStatus::OK) delay(MOTION_SETTLE_MS);
  return s;
}

MotionStatus CameraMotion::home(int16_t& angle_out) {
  MotionStatus s = moveOrbitTo(ORBIT_HOME_DEG);
#if ENABLE_FOCUS_SERVO
  setFocus(FOCUS_HOME_DEG);
#endif
  angle_out = orbit_deg_;
  return s;
}

}  // namespace ds
