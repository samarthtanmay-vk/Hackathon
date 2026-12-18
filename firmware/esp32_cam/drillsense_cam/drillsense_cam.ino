// DrillSense ESP32-CAM firmware (AI-Thinker ESP32-CAM, OV2640).
//
// Arduino IDE: board "AI Thinker ESP32-CAM" (PSRAM enabled).
// UNPLUG the J8 link to the GLYPH C3 while flashing: UART0 is both the flash port
// and the protocol link. Optional Wi-Fi: copy src/config/secrets.example.h to secrets.h.
//
//   src/protocol  UART protocol shared with the GLYPH C3 (copy of firmware/shared)
//   src/vision    image quality metrics + reference-compare classifier (host-tested)
//   src/motion    28BYJ-48 orbit stepper + focus servo (disabled by default)
//   src/app       protocol server, capture pipeline, HTTP image server

#include "src/app/cam_app.h"

void setup() { camSetup(); }
void loop() { camLoop(); }
