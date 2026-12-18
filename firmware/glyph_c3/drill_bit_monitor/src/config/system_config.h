// DrillSense system configuration: feature gates, timings and detector defaults.
// Every numeric threshold here is a STARTING POINT, not a validated value.
#pragma once

#define DS_FW_VERSION "0.1.0"

// ============ HARDWARE OUTPUT GATES ============
// Unverified outputs stay disabled. The firmware still runs the full logic and
// reports what it WOULD do ("relay_cmd") so the dashboard can be tested safely.
// Enable only after the matching bench test in docs/HARDWARE_TESTS.md passes.
#define ENABLE_RELAY_OUTPUT    0  // T3: relay NO/NC, contact rating, motor stall current, 5 V rail sag
#define ENABLE_SPEAKER_OUTPUT  0  // T6: speaker on Q3 with no amplifier; beeps only unless clips added
#define ENABLE_BUZZER_OUTPUT   1  // on-board BZ1 via Q2 (low risk)
#define ENABLE_RGB_OUTPUT      1  // on-board D1 (low risk)
#define BUZZER_IS_PASSIVE      0  // 1 = drive a tone with LEDC; 0 = active buzzer (DC on/off)

// ============ BOOT CHECKS ============
#define CAMERA_REQUIRED_AT_BOOT 0  // 1 = refuse IDLE until the ESP32-CAM answers. 0 = warn only
                                   // (inspection still cannot be skipped: no camera = no restart path
                                   //  except operator labelling from the dashboard image)
#define BOOT_CAMERA_WAIT_MS     4000

// ============ MPU6050 ============
#define MPU_SAMPLE_RATE_HZ      1000  // DLPF 184 Hz, SMPLRT_DIV 0
#define MPU_ACCEL_FS_G          8     // +-8 g
#define MPU_GYRO_FS_DPS         1000  // +-1000 dps
#define MPU_MAX_I2C_ERRORS      5     // consecutive failed reads -> SENSOR_FAIL
#define MPU_FROZEN_SAMPLES      300   // identical raw samples in a row -> SENSOR_FAIL
#define MPU_REINIT_INTERVAL_MS  1000  // retry init while failed

// ============ VIBRATION / ANOMALY (see core/vibration.h) ============
#define VIB_WARMUP_MS           1500
#define VIB_Z_TRIP              6.0f
#define VIB_Z_HARD              12.0f
#define VIB_CONSECUTIVE_TRIP    3
#define VIB_ABS_PEAK_LIMIT_G    3.5f  // only used while no baseline exists (UNCALIBRATED)
#define VIB_MOTOR_QUIET_RMS_G   0.03f // spindown "stopped" check (unvalidated)
#define VIB_QUIET_WINDOWS       2

// ============ BUTTON ============
#define BTN_DEBOUNCE_MS         30
#define BTN_LONG_MS             2000   // long press = "confirm" (arm up / replaced / arm down / clear)

// ============ WORKFLOW ============
#define SPINDOWN_TIMEOUT_MS     3000
#define RESTART_WINDOW_MS       30000
#define MAX_AUTO_RETRIES        1

// ============ HOST LINK (USB CDC to the dashboard laptop) ============
#define HOST_BAUD               921600 // ignored by USB CDC, used if you switch to a USB-UART
#define TELEMETRY_INTERVAL_MS   200
#define STREAM_RAW_DEFAULT      1      // raw IMU samples to the host while a cycle is active

// ============ CAMERA UART ============
#define CAM_BAUD                115200

// ============ WATCHDOG ============
#define WDT_TIMEOUT_MS          3000
