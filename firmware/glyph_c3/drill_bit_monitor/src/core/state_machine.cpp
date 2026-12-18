#include "state_machine.h"

namespace ds {

const char* stateName(State s) {
  switch (s) {
    case State::BOOT: return "BOOT";
    case State::SELF_TEST: return "SELF_TEST";
    case State::IDLE: return "IDLE";
    case State::RUNNING: return "RUNNING";
    case State::SPINDOWN: return "SPINDOWN";
    case State::AWAIT_ARM_UP: return "AWAIT_ARM_UP";
    case State::INSPECTING: return "INSPECTING";
    case State::RESULT_REVIEW: return "RESULT_REVIEW";
    case State::AWAIT_REPLACEMENT: return "AWAIT_REPLACEMENT";
    case State::VERIFYING: return "VERIFYING";
    case State::RETURN_HOME: return "RETURN_HOME";
    case State::AWAIT_ARM_DOWN: return "AWAIT_ARM_DOWN";
    case State::READY_TO_RESTART: return "READY_TO_RESTART";
    case State::FAULT_LOCKOUT: return "FAULT_LOCKOUT";
  }
  return "?";
}

const char* evName(EvType e) {
  static const char* n[] = {"SELF_TEST_PASS", "SELF_TEST_FAIL", "BTN_SHORT", "BTN_LONG", "DASH_STOP",
                            "DASH_ARM_UP", "DASH_ARM_DOWN", "DASH_REPLACED", "DASH_ACK", "DASH_RESTART",
                            "DASH_RETRY", "DASH_CLEAR_FAULT", "VIB_TRIP", "SENSOR_FAIL", "SENSOR_OK",
                            "MOTOR_QUIET", "CAM_RESULT", "CAM_FAILED", "CAM_HOME_DONE", "CAM_HOME_FAILED"};
  const unsigned i = static_cast<unsigned>(e);
  return i < sizeof(n) / sizeof(n[0]) ? n[i] : "?";
}

const char* faultName(FaultCode f) {
  switch (f) {
    case FaultCode::NONE: return "NONE";
    case FaultCode::VIBRATION: return "VIBRATION";
    case FaultCode::SENSOR: return "SENSOR";
    case FaultCode::SELF_TEST: return "SELF_TEST";
    case FaultCode::CAMERA: return "CAMERA";
    case FaultCode::OPERATOR_STOP: return "OPERATOR_STOP";
    case FaultCode::POWER_LOSS_DURING_INSPECTION: return "POWER_LOSS_DURING_INSPECTION";
  }
  return "?";
}

const char* actionName(Action a) {
  static const char* n[] = {"NONE", "START_ACQUISITION", "STOP_ACQUISITION", "REQUEST_FAULT_INSPECTION",
                            "REQUEST_VERIFY_INSPECTION", "REQUEST_HOME", "CANCEL_CAMERA",
                            "ANNOUNCE_DRILLING_STOP", "ANNOUNCE_CHANGE_TIP", "ANNOUNCE_READY",
                            "ANNOUNCE_HEALTHY", "ANNOUNCE_RETRY", "NOTIFY_FAULT", "PERSIST_PENDING_ON",
                            "PERSIST_PENDING_OFF"};
  const unsigned i = static_cast<unsigned>(a);
  return i < sizeof(n) / sizeof(n[0]) ? n[i] : "?";
}

const char* StateMachine::operatorPrompt() const {
  switch (state_) {
    case State::BOOT:
    case State::SELF_TEST: return "Wait: running self-test";
    case State::IDLE: return sensor_ok_ ? "Press the START button to drill" : "Vibration sensor not ready: check MPU6050 wiring";
    case State::RUNNING: return "Drilling: monitoring vibration";
    case State::SPINDOWN: return "Motor stopped: wait for the spindle to stop";
    case State::AWAIT_ARM_UP: return "Lift the arm to the camera, then confirm (dashboard or hold button 2 s)";
    case State::INSPECTING: return "Inspecting the tip: keep clear";
    case State::RESULT_REVIEW:
      return retry_needed_ ? "Result unclear: retry inspection, label it from the image, or replace the tip"
                           : "Tip looks NORMAL: acknowledge to continue, or replace it anyway";
    case State::AWAIT_REPLACEMENT: return "CHANGE THE DRILL TIP, then confirm replacement";
    case State::VERIFYING: return "Verifying the new tip: keep clear";
    case State::RETURN_HOME: return camera_home_ ? "Camera home" : "Returning camera home (retry if it fails)";
    case State::AWAIT_ARM_DOWN: return "Lower the arm to the drilling position, then confirm";
    case State::READY_TO_RESTART: return "READY TO RESTART: confirm on dashboard AND press the button";
    case State::FAULT_LOCKOUT: return "FAULT: fix the cause, then clear the fault";
  }
  return "";
}

void StateMachine::push(Action a) {
  const int n = (qt_ + 1) % kQ;
  if (n == qh_) return;  // full: drop (main loop drains every iteration)
  q_[qt_] = a;
  qt_ = n;
}

bool StateMachine::popAction(Action& a) {
  if (qh_ == qt_) return false;
  a = q_[qh_];
  qh_ = (qh_ + 1) % kQ;
  return true;
}

void StateMachine::enter(State s, uint32_t now) {
  state_ = s;
  state_since_ = now;
  last_reject_ = "";
}

void StateMachine::begin(uint32_t now, bool resume_pending, uint16_t last_cycle_id) {
  cycle_id_ = last_cycle_id;
  resume_pending_ = resume_pending;
  pending_ = resume_pending;
  enter(State::SELF_TEST, now);
}

void StateMachine::startCycle(uint32_t now) {
  ++cycle_id_;
  if (cycle_id_ == 0) cycle_id_ = 1;
  fault_ = FaultCode::NONE;
  fault_detail_ = 0;
  tip_verified_ = camera_home_ = arm_down_ = stop_confirmed_ = retry_needed_ = false;
  dash_ok_ = btn_ok_ = false;
  last_label_ = BitLabel::UNKNOWN;
  last_source_ = ResultSource::NONE;
  enter(State::RUNNING, now);
  push(Action::START_ACQUISITION);
}

void StateMachine::trip(FaultCode f, uint8_t detail, uint32_t now) {
  fault_ = f;
  fault_detail_ = detail;
  pending_ = true;
  push(Action::STOP_ACQUISITION);
  push(Action::PERSIST_PENDING_ON);
  push(Action::NOTIFY_FAULT);
  push(Action::ANNOUNCE_DRILLING_STOP);
  enter(f == FaultCode::SENSOR ? State::FAULT_LOCKOUT : State::SPINDOWN, now);
}

void StateMachine::requestInspection(bool verify, uint32_t now) {
  retry_needed_ = false;
  ++attempt_;
  enter(verify ? State::VERIFYING : State::INSPECTING, now);
  push(verify ? Action::REQUEST_VERIFY_INSPECTION : Action::REQUEST_FAULT_INSPECTION);
}

void StateMachine::onCameraResult(const Event& e, uint32_t now) {
  const bool verify = state_ == State::VERIFYING;
  const bool failed = e.type == EvType::CAM_FAILED;
  const BitLabel label = failed ? BitLabel::UNKNOWN : e.label;
  last_label_ = label;
  last_source_ = failed ? ResultSource::NONE : e.source;

  if (label == BitLabel::UNKNOWN) {
    if (attempt_ <= cfg_.max_auto_retries) { requestInspection(verify, now); return; }
    retry_needed_ = true;
    push(Action::ANNOUNCE_RETRY);
    enter(verify ? State::AWAIT_REPLACEMENT : State::RESULT_REVIEW, now);
    retry_needed_ = true;
    return;
  }
  if (label == BitLabel::NORMAL) {
    if (verify) { tip_verified_ = true; enter(State::RETURN_HOME, now); push(Action::REQUEST_HOME); }
    else { push(Action::ANNOUNCE_HEALTHY); enter(State::RESULT_REVIEW, now); }
    return;
  }
  // WORN_OUT, BROKEN, NO_BIT: keep motor disabled, ask for a new tip.
  push(Action::ANNOUNCE_CHANGE_TIP);
  enter(State::AWAIT_REPLACEMENT, now);
}

void StateMachine::handle(const Event& e, uint32_t now) {
  // Events that apply in every state.
  if (e.type == EvType::SENSOR_FAIL) {
    sensor_ok_ = false;
    if (state_ == State::RUNNING) trip(FaultCode::SENSOR, 0, now);
    return;
  }
  if (e.type == EvType::SENSOR_OK) { sensor_ok_ = true; return; }

  switch (state_) {
    case State::BOOT:
      break;

    case State::SELF_TEST:
      if (e.type == EvType::SELF_TEST_PASS) {
        sensor_ok_ = true;
        if (resume_pending_) { fault_ = FaultCode::POWER_LOSS_DURING_INSPECTION; enter(State::AWAIT_ARM_UP, now); }
        else enter(State::IDLE, now);
      } else if (e.type == EvType::SELF_TEST_FAIL) {
        fault_ = FaultCode::SELF_TEST;
        enter(State::FAULT_LOCKOUT, now);
      }
      break;

    case State::IDLE:
      if (e.type == EvType::BTN_SHORT) {
        if (!sensor_ok_) reject("Start refused: vibration sensor not healthy");
        else startCycle(now);
      } else if (e.type == EvType::DASH_RESTART) {
        reject("Dashboard cannot start the motor: press the physical button");
      }
      break;

    case State::RUNNING:
      if (e.type == EvType::VIB_TRIP) trip(FaultCode::VIBRATION, e.detail, now);
      else if (e.type == EvType::BTN_SHORT || e.type == EvType::DASH_STOP) {
        fault_ = FaultCode::OPERATOR_STOP;
        push(Action::STOP_ACQUISITION);
        enter(State::IDLE, now);
      }
      break;

    case State::SPINDOWN:
      if (e.type == EvType::MOTOR_QUIET) { stop_confirmed_ = true; attempt_ = 0; enter(State::AWAIT_ARM_UP, now); }
      break;

    case State::AWAIT_ARM_UP:
      if (e.type == EvType::DASH_ARM_UP || e.type == EvType::BTN_LONG) { attempt_ = 0; requestInspection(false, now); }
      else if (e.type == EvType::BTN_SHORT) reject("Motor locked: inspection required first");
      break;

    case State::INSPECTING:
    case State::VERIFYING:
      if (e.type == EvType::CAM_RESULT || e.type == EvType::CAM_FAILED) onCameraResult(e, now);
      else if (e.type == EvType::BTN_SHORT) reject("Ignored: inspection in progress");
      break;

    case State::RESULT_REVIEW:
      if (e.type == EvType::CAM_RESULT && e.source == ResultSource::OPERATOR) { attempt_ = 99; onCameraResult(e, now); }
      else if (!retry_needed_ && (e.type == EvType::DASH_ACK || e.type == EvType::BTN_LONG)) {
        tip_verified_ = true;  // inspection of the existing tip returned NORMAL and the operator accepted it
        enter(State::RETURN_HOME, now);
        push(Action::REQUEST_HOME);
      } else if (retry_needed_ && (e.type == EvType::DASH_RETRY || e.type == EvType::BTN_LONG)) {
        attempt_ = 0;
        requestInspection(false, now);
      } else if (e.type == EvType::DASH_REPLACED) {
        attempt_ = 0;
        requestInspection(true, now);
      } else if (e.type == EvType::BTN_SHORT) reject("Motor locked: finish the inspection first");
      break;

    case State::AWAIT_REPLACEMENT:
      if (e.type == EvType::DASH_REPLACED || e.type == EvType::BTN_LONG || e.type == EvType::DASH_RETRY) {
        attempt_ = 0;
        requestInspection(true, now);
      } else if (e.type == EvType::CAM_RESULT && e.source == ResultSource::OPERATOR && retry_needed_) {
        // operator labels the unclear verification image
        state_ = State::VERIFYING;
        attempt_ = 99;
        onCameraResult(e, now);
      } else if (e.type == EvType::BTN_SHORT) reject("Motor locked: replace and verify the tip first");
      break;

    case State::RETURN_HOME:
      if (e.type == EvType::CAM_HOME_DONE) { camera_home_ = true; enter(State::AWAIT_ARM_DOWN, now); }
      else if (e.type == EvType::CAM_HOME_FAILED) reject("Camera did not confirm home: retry");
      else if (e.type == EvType::DASH_RETRY || e.type == EvType::BTN_LONG) push(Action::REQUEST_HOME);
      break;

    case State::AWAIT_ARM_DOWN:
      if (e.type == EvType::DASH_ARM_DOWN || e.type == EvType::BTN_LONG) {
        arm_down_ = true;
        pending_ = false;
        dash_ok_ = btn_ok_ = false;
        push(Action::PERSIST_PENDING_OFF);
        push(Action::ANNOUNCE_READY);
        enter(State::READY_TO_RESTART, now);
      }
      break;

    case State::READY_TO_RESTART:
      if (e.type == EvType::DASH_RESTART) { dash_ok_ = true; dash_ok_at_ = now; }
      else if (e.type == EvType::BTN_SHORT) { btn_ok_ = true; btn_ok_at_ = now; }
      else break;
      if (!sensor_ok_) { reject("Restart refused: vibration sensor not healthy"); break; }
      if (!(tip_verified_ && camera_home_ && arm_down_)) { reject("Restart refused: interlocks incomplete"); break; }
      if (dashRestartOk(now) && buttonRestartOk(now)) startCycle(now);
      else reject(dash_ok_ ? "Dashboard confirmed: now press the physical button" : "Button pressed: now confirm on the dashboard");
      break;

    case State::FAULT_LOCKOUT:
      if (e.type == EvType::DASH_CLEAR_FAULT || e.type == EvType::BTN_LONG) {
        if (!sensor_ok_) { reject("Cannot clear: vibration sensor still failing"); break; }
        if (pending_) { attempt_ = 0; enter(State::AWAIT_ARM_UP, now); }
        else { fault_ = FaultCode::NONE; enter(State::IDLE, now); }
      }
      break;
  }
}

void StateMachine::tick(uint32_t now) {
  if (state_ == State::SPINDOWN && now - state_since_ >= cfg_.spindown_timeout_ms) {
    stop_confirmed_ = false;  // proceed, but the dashboard shows "stop not confirmed by sensor"
    attempt_ = 0;
    enter(State::AWAIT_ARM_UP, now);
  }
  if (state_ == State::READY_TO_RESTART) {
    if (dash_ok_ && now - dash_ok_at_ > cfg_.restart_window_ms) dash_ok_ = false;
    if (btn_ok_ && now - btn_ok_at_ > cfg_.restart_window_ms) btn_ok_ = false;
  }
}

}  // namespace ds
