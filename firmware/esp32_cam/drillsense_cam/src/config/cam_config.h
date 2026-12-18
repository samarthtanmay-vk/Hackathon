// ESP32-CAM (AI-Thinker, OV2640) configuration for DrillSense.
#pragma once

#define DS_CAM_FW_VERSION "0.1.0"

// ============ LINK TO THE GLYPH C3 ============
// UART0 (GPIO1 TX, GPIO3 RX) is the ONLY free UART pair: GPIO12/13/14/15/2 are used by
// the orbit stepper + focus servo, GPIO4 is the flash LED, GPIO16 is PSRAM.
// UART0 is also the flashing/console port: unplug J8 before flashing, and NEVER print
// debug text on Serial in this firmware (it would corrupt the protocol).
#define CAM_LINK_BAUD 115200

// ============ MOTION (from camera_orbit/README.md, NOT bench-validated) ============
// The rig has ONE focus servo + ONE 28BYJ-48 orbit stepper, not two pan/tilt servos.
#define ENABLE_STEPPER       0   // ULN2003 IN1..IN4
#define PIN_STEP_IN1         14
#define PIN_STEP_IN2         15
#define PIN_STEP_IN3         2   // strapping pin: low/floating at boot is fine
#define PIN_STEP_IN4         12  // strapping pin: MUST be low at boot (flash voltage). Driven only after boot.
#define STEPS_PER_OUTPUT_REV 4096  // half-step
#define ORBIT_GEAR_RATIO     5.0f  // ring : pinion (80T : 16T)
#define STEP_INTERVAL_US     2000
#define ORBIT_HOME_DEG       90    // power-up park position (no homing switch exists)
#define ORBIT_INSPECT_DEG    0     // calibrate on the rig
#define ORBIT_MIN_DEG        -90
#define ORBIT_MAX_DEG        90

#define ENABLE_FOCUS_SERVO   0   // MG995 received instead of MG90S/SG90: does not fit the cradle.
#define PIN_FOCUS_SERVO      13  // Recommendation: fixed focus (twist the lens once), leave disabled.
#define SERVO_MIN_US         600
#define SERVO_MAX_US         2400
#define FOCUS_HOME_DEG       90
#define FOCUS_SWEEP_FROM_DEG 60
#define FOCUS_SWEEP_TO_DEG   120
#define FOCUS_SWEEP_STEP_DEG 10
#define MOTION_SETTLE_MS     400

// ============ ILLUMINATION ============
#define ENABLE_FLASH_LED     1   // on-board white LED on GPIO4, PWM-dimmed for repeatable lighting
#define PIN_FLASH_LED        4
#define FLASH_DUTY           40  // 0..255. The LED is very bright; keep it low.

// ============ IMAGE QUALITY GATES (starting points, tune on the rig) ============
#define Q_MIN_BRIGHTNESS     35
#define Q_MAX_BRIGHTNESS     220
#define Q_MIN_SHARPNESS      60   // Laplacian variance on the 160x120 grey image

// ============ REFERENCE-COMPARE CLASSIFIER (UNCALIBRATED) ============
// The operator stores two reference images from the dashboard: a known-good tip and
// the empty holder. Mean absolute difference (0..255 x 10) to each is computed.
// These thresholds are placeholders: run docs/HARDWARE_TESTS.md T9 to set them.
#define REF_MATCH_GOOD_MAX   120  // diff to good reference <= this -> NORMAL (matches known-good)
#define REF_MATCH_EMPTY_MAX  80   // diff to empty reference <= this -> NO_BIT
// Anything else -> UNKNOWN (changed from the good reference, cause not classified on-device).
// WORN_OUT / BROKEN come from the operator (dashboard) or a host model, never from this heuristic.
