#include "motion.h"

#include "../config/cam_config.h"

namespace ds {

static const uint8_t kHalfStep[8][4] = {{1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
                                        {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};
static const int kStepPins[4] = {PIN_STEP_IN1, PIN_STEP_IN2, PIN_STEP_IN3, PIN_STEP_IN4};

bool CameraMotion::enabled() const { return ENABLE_STEPPER || ENABLE_FOCUS_SERVO; }
uint8_t CameraMotion::enabledMask() const { return (ENABLE_STEPPER ? 1 : 0) | (ENABLE_FOCUS_SERVO ? 2 : 0); }

void CameraMotion::report(int16_t target, bool moving, bool force) {
  if (!progress_) return;
  const uint32_t now = millis();
  if (!force && now - last_report_ms_ < 100) return;
  last_report_ms_ = now;
  progress_(orbit_deg_, focus_deg_, target, moving);
}

void CameraMotion::begin() {
  orbit_deg_ = ORBIT_HOME_DEG;
  focus_deg_ = FOCUS_HOME_DEG;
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
  report(deg, true, true);
  while (pos_steps_ != target) {
    stepOnce(target > pos_steps_ ? 1 : -1);
    delayMicroseconds(STEP_INTERVAL_US);
    orbit_deg_ = static_cast<int16_t>(lroundf(ORBIT_HOME_DEG + pos_steps_ / steps_per_ring_deg));
    report(deg, true, false);
    if ((pos_steps_ & 255) == 0) yield();
  }
  release();
  orbit_deg_ = deg;
  report(deg, false, true);
  return MotionStatus::OK;
#else
  report(deg, false, true);  // fixed camera: report where it is assumed to be
  return MotionStatus::SKIPPED_MOTION_DISABLED;
#endif
}

void CameraMotion::setFocus(int deg) {
#if ENABLE_FOCUS_SERVO
  deg = constrain(deg, 0, 180);
  focus_deg_ = static_cast<int16_t>(deg);  // commanded angle (hobby servos give no position feedback)
  report(orbit_deg_, true, true);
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
