// DrillSense finite state machine. Pure C++ (no Arduino), host-tested.
//
// Safety contract (tested in firmware/tests/test_state_machine.cpp):
//  * motorCommand() is true ONLY in RUNNING. Every other state means motor OFF.
//  * Entering RUNNING from IDLE needs a physical button press.
//  * Entering RUNNING after a fault needs BOTH a dashboard confirmation and a
//    physical button press inside restart_window_ms. Dashboard alone never starts it.
//  * Camera / UART / dashboard failures can never clear a fault or move forward.
//  * UNKNOWN is never treated as NORMAL.
//  * A pending inspection survives reboot (caller persists pendingInspection()).
#pragma once
#include <stdint.h>

#include "../protocol/ds_protocol.h"

namespace ds {

enum class State : uint8_t {
  BOOT, SELF_TEST, IDLE, RUNNING, SPINDOWN, AWAIT_ARM_UP, INSPECTING, RESULT_REVIEW,
  AWAIT_REPLACEMENT, VERIFYING, RETURN_HOME, AWAIT_ARM_DOWN, READY_TO_RESTART, FAULT_LOCKOUT,
};
const char* stateName(State s);

enum class EvType : uint8_t {
  SELF_TEST_PASS, SELF_TEST_FAIL,
  BTN_SHORT, BTN_LONG,
  DASH_STOP, DASH_ARM_UP, DASH_ARM_DOWN, DASH_REPLACED, DASH_ACK, DASH_RESTART, DASH_RETRY, DASH_CLEAR_FAULT,
  VIB_TRIP, SENSOR_FAIL, SENSOR_OK, MOTOR_QUIET,
  CAM_RESULT, CAM_FAILED, CAM_HOME_DONE, CAM_HOME_FAILED,
};
const char* evName(EvType e);

enum class FaultCode : uint8_t { NONE, VIBRATION, SENSOR, SELF_TEST, CAMERA, OPERATOR_STOP, POWER_LOSS_DURING_INSPECTION };
const char* faultName(FaultCode f);

struct Event {
  EvType type;
  BitLabel label = BitLabel::UNKNOWN;          // CAM_RESULT
  ResultSource source = ResultSource::NONE;    // CAM_RESULT
  uint8_t detail = 0;                          // VIB_TRIP: VibStatus; CAM_FAILED: FailReason
};

enum class Action : uint8_t {
  NONE, START_ACQUISITION, STOP_ACQUISITION, REQUEST_FAULT_INSPECTION, REQUEST_VERIFY_INSPECTION,
  REQUEST_HOME, CANCEL_CAMERA, ANNOUNCE_DRILLING_STOP, ANNOUNCE_CHANGE_TIP, ANNOUNCE_READY,
  ANNOUNCE_HEALTHY, ANNOUNCE_RETRY, NOTIFY_FAULT, PERSIST_PENDING_ON, PERSIST_PENDING_OFF,
};
const char* actionName(Action a);

struct FsmConfig {
  uint32_t spindown_timeout_ms = 3000;  // max wait for MPU to confirm the motor stopped
  uint32_t restart_window_ms = 30000;   // both confirmations must fall inside this window
  uint8_t max_auto_retries = 1;         // automatic re-inspection on UNKNOWN / failure
};

class StateMachine {
 public:
  explicit StateMachine(const FsmConfig& c = FsmConfig()) : cfg_(c) {}

  // Call once at boot. resume_pending = an inspection was pending when power was lost.
  void begin(uint32_t now_ms, bool resume_pending, uint16_t last_cycle_id);
  void handle(const Event& e, uint32_t now_ms);
  void tick(uint32_t now_ms);

  // Outputs
  bool motorCommand() const { return state_ == State::RUNNING; }
  State state() const { return state_; }
  uint32_t stateSinceMs() const { return state_since_; }
  uint16_t cycleId() const { return cycle_id_; }
  FaultCode fault() const { return fault_; }
  uint8_t faultDetail() const { return fault_detail_; }
  BitLabel lastLabel() const { return last_label_; }
  ResultSource lastSource() const { return last_source_; }
  bool sensorOk() const { return sensor_ok_; }
  bool tipVerified() const { return tip_verified_; }
  bool cameraHome() const { return camera_home_; }
  bool armDownConfirmed() const { return arm_down_; }
  bool dashRestartOk(uint32_t now) const { return dash_ok_ && now - dash_ok_at_ <= cfg_.restart_window_ms; }
  bool buttonRestartOk(uint32_t now) const { return btn_ok_ && now - btn_ok_at_ <= cfg_.restart_window_ms; }
  bool stopConfirmed() const { return stop_confirmed_; }
  bool retryNeeded() const { return retry_needed_; }
  bool pendingInspection() const { return pending_; }
  uint8_t inspectionAttempt() const { return attempt_; }
  const char* lastReject() const { return last_reject_; }
  const char* operatorPrompt() const;  // the single thing the operator must do now

  // Action queue (drained by the main loop)
  bool popAction(Action& a);

 private:
  void enter(State s, uint32_t now);
  void push(Action a);
  void startCycle(uint32_t now);
  void trip(FaultCode f, uint8_t detail, uint32_t now);
  void requestInspection(bool verify, uint32_t now);
  void onCameraResult(const Event& e, uint32_t now);
  void reject(const char* why) { last_reject_ = why; }

  FsmConfig cfg_;
  State state_ = State::BOOT;
  uint32_t state_since_ = 0;
  uint16_t cycle_id_ = 0;
  FaultCode fault_ = FaultCode::NONE;
  uint8_t fault_detail_ = 0;
  BitLabel last_label_ = BitLabel::UNKNOWN;
  ResultSource last_source_ = ResultSource::NONE;
  bool sensor_ok_ = false;
  bool resume_pending_ = false;
  bool pending_ = false;
  bool tip_verified_ = false;
  bool camera_home_ = false;
  bool arm_down_ = false;
  bool stop_confirmed_ = false;
  bool retry_needed_ = false;
  bool dash_ok_ = false, btn_ok_ = false;
  uint32_t dash_ok_at_ = 0, btn_ok_at_ = 0;
  uint8_t attempt_ = 0;
  const char* last_reject_ = "";
  static constexpr int kQ = 16;
  Action q_[kQ];
  int qh_ = 0, qt_ = 0;
};

}  // namespace ds
