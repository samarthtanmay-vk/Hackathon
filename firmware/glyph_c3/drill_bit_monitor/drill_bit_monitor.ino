// DrillSense main controller firmware: PCB Cupid GLYPH C3 (ESP32-C3), board v2.1.
//
// Arduino IDE: board "ESP32C3 Dev Module", "USB CDC On Boot: Enabled" (Serial = native USB
// to the dashboard laptop; Serial0 = UART0 on GPIO20/21 to the ESP32-CAM).
// arduino-cli: see firmware/README.md.
//
// Structure (everything under src/ is compiled by the Arduino IDE automatically):
//   src/config     pin map + feature gates + thresholds
//   src/core       pure logic, unit-tested on the PC: state machine, vibration, camera session
//   src/protocol   UART protocol shared with the ESP32-CAM (copy of firmware/shared)
//   src/drivers    MPU6050, relay, buzzer, RGB, speaker, button
//
//   src/app        setup/loop logic: wiring the core to the drivers
// Host link (USB CDC, 1 JSON object per line), documented in docs/HOST_LINK.md.

#include "src/app/drillsense_app.h"

void setup() { appSetup(); }
void loop() { appLoop(); }
