# DrillSense firmware

| Folder | Board | What it does |
|---|---|---|
| `glyph_c3/drill_bit_monitor/` | PCB Cupid GLYPH C3 (ESP32-C3), main board v2.1 | state machine, MPU6050 vibration, relay, button, LED, buzzer, speaker, camera link, USB link to the dashboard |
| `esp32_cam/drillsense_cam/` | AI-Thinker ESP32-CAM (OV2640) | capture, image quality, reference-compare classifier, optional orbit stepper / focus servo, Wi-Fi image server |
| `shared/` | n/a | canonical UART protocol (copied into both sketches) |
| `tests/` | your PC | host unit tests for all pure logic |

Read `../docs/DRILLSENSE_SOFTWARE.md` first. It covers status, flaws and safety.

## Safety defaults
The relay (motor), speaker, stepper and focus servo outputs are **disabled** in firmware until their
bench tests pass (`../docs/HARDWARE_TESTS.md`). The dashboard shows "dry run" while the relay is
disabled. Add a hardware E-stop in series with the motor before enabling the relay.

## Build: Arduino IDE 2.x
1. Boards Manager: install **esp32 by Espressif Systems**, version 3.x (built and tested with 3.3.9).
2. GLYPH C3: open `glyph_c3/drill_bit_monitor/drill_bit_monitor.ino`.
   Board **ESP32C3 Dev Module**, **USB CDC On Boot: Enabled**. Upload over the Glyph's USB-C.
3. ESP32-CAM: open `esp32_cam/drillsense_cam/drillsense_cam.ino`. Board **AI Thinker ESP32-CAM**.
   Optional Wi-Fi: copy `src/config/secrets.example.h` to `src/config/secrets.h` and fill it in.
   **Unplug J8 (the link to the C3) while flashing.** Flash with the GMOD USB-TTL (IO0 to GND, reset).

No external libraries are needed. Everything comes from the ESP32 core.

## Build: arduino-cli (what was used to verify the build)
```bash
arduino-cli core install esp32:esp32@3.3.9
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc --warnings all firmware/glyph_c3/drill_bit_monitor
arduino-cli compile --fqbn esp32:esp32:esp32cam --warnings all firmware/esp32_cam/drillsense_cam
# upload
arduino-cli upload -p COM5 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc firmware/glyph_c3/drill_bit_monitor
```

Results on 2026-12-18 (arduino-esp32 3.3.9):

| Sketch | Result | Flash | RAM |
|---|---|---|---|
| GLYPH C3 | builds, 0 warnings in project code | 380,560 B (29%) | 26,744 B (8%) |
| ESP32-CAM, no Wi-Fi | builds, 0 warnings | 521,705 B (16%) | |
| ESP32-CAM, with `secrets.h` | builds, 0 warnings | 1,086,297 B (34%) | |

## Host unit tests (no hardware)
```bash
make -C firmware/tests          # needs g++ (Linux/macOS, or WSL/MSYS2 on Windows)
```
On 2026-12-18 this gave `94 checks passed, 0 failed` (protocol, vibration features, anomaly
detection, state machine, restart interlocks, camera session, vision). It is built with
AddressSanitizer and UBSan.

## Editing the protocol
Edit `shared/ds_protocol.*`, then run `python tools/sync_shared.py`. The tests fail if the copies differ.

## ESP-IDF
The sketches build on arduino-esp32 3.3.9, which is based on ESP-IDF 5.5. The `core/`, `protocol/` and
`vision/` code is plain C++ and drops into an ESP-IDF component unchanged. Only `drivers/` and `app/`
use Arduino APIs. Your original ESP-IDF v5.5.7 project was not available for comparison.
