# DrillSense software: report, status and design review

This is the entry point for the DrillSense firmware and dashboard. It covers the
first-deliverable inspection report, what is built, what is only simulated, the
flaws in the idea, and which extras are worth having.

Related documents:
[pin map + wiring](PIN_MAP_AND_WIRING.md) ·
[UART protocol](UART_PROTOCOL.md) ·
[state machine](STATE_MACHINE.md) ·
[host link (USB JSON)](HOST_LINK.md) ·
[hardware tests](HARDWARE_TESTS.md) ·
[firmware build](../firmware/README.md) ·
[dashboard](../dashboard/README.md)

---

## 1. First deliverable: project inspection (Stage A)

### 1.1 Existing project structure
`D:\DrillSense\my_firmware\drill_bit_monitor` was **not available** to this work.
It is not in the GitHub repo, the project files, or the cloud session. The repo held
only a README and empty folders. So nothing was reused or overwritten. When you
have the old project, compare its MPU code with `src/drivers/mpu6050.cpp` before
you merge anything.

Sources that were used:

| Source | Used for |
|---|---|
| `DrillSense_v2.1_schematic_3D_BOM.zip` → `DrillSense_v2.1_netlist.csv` (from the submitted gerbers) | Every GLYPH C3 pin. It matches your GPIO table exactly. |
| `camera_orbit/README.md`, `focus_v2/README.md` | ESP32-CAM motion pins: ULN2003 on GPIO14/15/2/12, focus servo on GPIO13 |
| `bit_wear_dataset/README.md` + `labels.csv` | What the vision side can honestly claim |
| Your spec + the GLYPH C3 v2.1 instructions | Workflow, states, rules |

### 1.2 Implementation status (before this work)
Nothing existed. Everything was NOT_IMPLEMENTED.

### 1.3 Reusable modules
There was no code to reuse. The new code is split so most of it can be reused on a
real CNC later: everything in `src/core/` and `src/vision/` is plain C++ with no
Arduino dependency.

### 1.4 GPIO conflict report (GLYPH C3, board v2.1)

| Pin | Use | Conflict / risk | Handling |
|---|---|---|---|
| GPIO2 | Button (active-low, 10k pull-up) | **Strapping pin.** Holding the button during reset can change boot. | The firmware ignores a press that was held at boot until it is released. Don't press during reset. |
| GPIO20/21 | Camera UART (RX/TX) | **UART0.** The ROM boot log goes out on GPIO21 at every reset. | Framed protocol with CRC-16 and resync. The boot log is discarded and tested. Logs use native USB (Serial = USB CDC). |
| GPIO18/19 | Native USB | Reserved | Kept for USB CDC (dashboard link + flashing). |
| GPIO1 | Blue LED | Shared with the Glyph's on-board LED | Harmless: both light together. |
| GPIO0 | Green LED | XTAL_32K pin on C3 | Fine as GPIO, no 32 kHz crystal is used. |
| GPIO8, GPIO9 | Not routed on v2.1 | Strapping pins (GPIO9 = BOOT) | **No free routed pin is left** for an arm limit switch, motor-driver enable, servo or stepper. |
| ESP32-CAM GPIO1/3 | Link to C3 (J8) | **The CAM's flash/console UART** | Unplug J8 to flash the CAM. The CAM firmware never prints debug text. |
| ESP32-CAM GPIO12 | Stepper IN4 | Strapping pin (flash voltage), must be low at boot | Driven only after boot, and only if `ENABLE_STEPPER=1`. |
| ESP32-CAM GPIO2/12/14/15 | Stepper | Shared with the SD card | Don't use the SD card. |
| ESP32-CAM GPIO4 | Flash LED | Also SD | Used at low PWM as the inspection light. |

### 1.5 Hardware dependencies still unresolved

1. **There is no separate motor driver.** K1 switches +5 V straight to J5 (MOTOR+). The relay
   *is* the motor control, so the spec's "driver enable + relay" is one output here (GPIO6).
2. **Relay contact wiring.** K1 pad 4 is unconnected, so the motor is assumed to sit on the NO contact
   (coil off means motor off). This needs a meter check (test T3).
3. **Power budget.** The motor, relay coil, buzzer, both ESP32s and the ESP32-CAM flash LED all share
   one USB-C 5 V rail. BO motor inrush or stall, plus Wi-Fi TX peaks, can brown out the boards.
4. **Speaker.** Q3 + R5 drive an 8 Ω speaker with no amplifier and no DAC, so it can play tones and
   crude PWM speech at best (test T6).
5. **Arm position.** There is no sensor and no free pin for one. Operator confirmation is used
   (a 2 s button hold or the dashboard).
6. **Camera motion.** The rig has **one focus servo + one 28BYJ-48 orbit stepper**, driven from the
   ESP32-CAM. That does not match the spec's two pan/tilt servos. You received an **MG995** instead
   of an MG90S. It does not fit the cradle and can draw over 1 A at stall. **The recommendation is
   fixed focus**: twist the lens once, and keep `ENABLE_FOCUS_SERVO 0`.
7. **No homing switch** on the orbit. The firmware assumes the camera is parked at +90° at power-up.
8. **E-stop.** There is no hardware emergency stop on the board.

### 1.6 Implementation sequence used
1. Pure-logic core first, unit-tested on the PC: protocol, vibration features, anomaly detector,
   state machine, camera session.
2. Drivers with every unverified output gated off.
3. GLYPH C3 application, built with arduino-esp32 3.3.9 (ESP-IDF 5.5 based).
4. ESP32-CAM firmware, built with and without Wi-Fi.
5. Dashboard server, simulator and responsive UI. Browser-tested end to end on desktop and phone sizes.

### 1.7 Files created
Nothing existing was modified apart from the root `README.md` status and `.gitignore`.

```
firmware/shared/ds_protocol.{h,cpp}              canonical UART protocol
firmware/glyph_c3/drill_bit_monitor/             GLYPH C3 sketch
  drill_bit_monitor.ino
  src/config/{pin_config.h,system_config.h}
  src/core/{state_machine,vibration,camera_session}.{h,cpp}
  src/drivers/{mpu6050,outputs}.{h,cpp}, audio_clips.h
  src/app/drillsense_app.{h,cpp}
  src/protocol/ (copy)
firmware/esp32_cam/drillsense_cam/               ESP32-CAM sketch
  src/config/{cam_config.h,secrets.example.h}
  src/vision/vision.{h,cpp}, src/motion/motion.{h,cpp}, src/app/cam_app.{h,cpp}
  src/protocol/ (copy)
firmware/tests/{Makefile,test_main.cpp}          host unit tests
dashboard/server.py, dashboard/static/index.html, dashboard/tests/
tools/sync_shared.py, tools/wav_to_header.py
docs/*.md
```

---

## 2. Feature status

Status words: IMPLEMENTED, BUILD_VERIFIED, SIMULATED, BENCH_TESTED, HARDWARE_VALIDATED,
NOT_IMPLEMENTED. **Nothing is BENCH_TESTED or HARDWARE_VALIDATED yet**, because no board was
available to this work.

| Feature | Status | Notes |
|---|---|---|
| Central GPIO config (v2.1 netlist) | BUILD_VERIFIED | `pin_config.h` |
| Safe boot: relay LOW first, gate pull-down | BUILD_VERIFIED | hardware T1 pending |
| Button debounce, short and long press, held-at-boot guard | BUILD_VERIFIED | |
| Relay control | BUILD_VERIFIED, **output disabled** | `ENABLE_RELAY_OUTPUT 0` until T3 |
| MPU6050 FIFO driver at 1 kHz, clone IDs accepted | BUILD_VERIFIED | T2 pending |
| Sensor health (I²C errors, frozen data, re-init) | BUILD_VERIFIED | |
| Raw data logging (USB → CSV per cycle) | BUILD_VERIFIED + SIMULATED | `dashboard/logs/` |
| Features: RMS, peak, p2p, std, crest, kurtosis, gyro RMS, FFT dominant frequency, 3 bands | IMPLEMENTED + unit-tested | |
| Anomaly detection against a learned healthy baseline | IMPLEMENTED + unit-tested | thresholds are not validated |
| Hypotheses: abnormal / possible wear / damage / breakage | IMPLEMENTED + unit-tested | hypotheses, not diagnoses |
| State machine (14 states) and restart interlock (button AND dashboard) | IMPLEMENTED + unit-tested | 12 FSM tests |
| Pending inspection survives reboot (NVS) | BUILD_VERIFIED | |
| Spindown confirmed by the MPU (no current sensor) | BUILD_VERIFIED + SIMULATED | |
| Watchdog (3 s, panic reset) | BUILD_VERIFIED | |
| UART protocol (framing, CRC, resync, retries, timeouts, stale rejection) | IMPLEMENTED + unit-tested | T5 pending |
| ESP32-CAM capture, quality gates, flash LED lighting | BUILD_VERIFIED | T7 pending |
| Reference-compare classifier (NORMAL / NO_BIT / UNKNOWN) | IMPLEMENTED + unit-tested | uncalibrated, T9 |
| WORN_OUT / BROKEN classification | **NOT_IMPLEMENTED on device** | operator decides from the image; see section 3 |
| Orbit stepper + focus servo | BUILD_VERIFIED, **outputs disabled** | T8 |
| RGB status colours, buzzer patterns | BUILD_VERIFIED | T4 |
| Speaker tones and PCM speech clip player | BUILD_VERIFIED, **output disabled** | T6 |
| Dashboard (responsive, live charts, interlocks, history, operator labels) | IMPLEMENTED + browser-tested with the simulator | |
| Voice on the dashboard device ("Drilling stop", "Change the drill tip") | IMPLEMENTED | browser text-to-speech |
| Phone push notifications (ntfy) | IMPLEMENTED, not tested against the live service | |
| Image + label dataset capture from your rig | IMPLEMENTED | needs the CAM on Wi-Fi |
| Live 3D rig view on the dashboard (moves from telemetry only) | IMPLEMENTED + browser-tested with the simulator | |
| ESP32-CAM live MJPEG stream (port 81) + dashboard relay | BUILD_VERIFIED (relay tested with a fake MJPEG source) | needs the CAM on Wi-Fi; test on the rig with T7 |
| Hardware E-stop | NOT_IMPLEMENTED (hardware) | must be added, see section 3 |

---

## 3. Flaws and risks in the idea, most important first

1. **There is no hardware emergency stop.** Software and Wi-Fi must never be the only way to stop.
   Put a latching mushroom E-stop in series with the motor supply at J5. That cuts the motor
   regardless of firmware state. It is cheap and the biggest safety gain available.
2. **A screw head doesn't wear like a drill bit.** It isn't cutting anything, so there is no cutting
   load, and real wear signatures (rising torque, chatter) can't appear. What the rig can honestly
   show:
   - imbalance: stick a blob of tape or putty on the holder, and RMS and peak rise
   - a loose holder: kurtosis and crest rise
   - a knock: a spike
   - the bit falling out: RMS drops, which shows as POSSIBLE_BREAKAGE

   Present it as "abnormal-vibration detection plus visual confirmation", not "wear prediction".
3. **The dataset doesn't match the task.** `bit_wear_dataset` has `sharp/worn/blunt` labels. The
   images are product-catalog crops (all new, about 20 px) and microscope photos of carbide turning
   inserts. It has no BROKEN or NO_BIT classes and no photos from your camera. An ESP32-CAM model
   trained on it would not be valid, so the firmware **doesn't claim on-device wear classification**:
   - The camera reports NORMAL only when the image matches a known-good reference you captured.
   - It reports NO_BIT when the image matches the empty holder.
   - Anything else is UNKNOWN.
   - You decide WORN_OUT or BROKEN from the image on the dashboard, and that's recorded as OPERATOR.

   Every image and label is saved to `dashboard/logs/images/`, which is how you build a real dataset.
4. **One 5 V rail for everything.** A BO motor stall, the relay coil, ESP32-CAM Wi-Fi bursts and the
   flash LED together can brown out the controller. A brownout resets the C3 with the motor off,
   which is safe but looks like a crash. The dashboard shows `reset: BROWNOUT` when that happens.
   Power the motor from its own supply through K1, or at least add bulk capacitance at J5 and J8.
5. **"The relay stops the motor immediately"** is not quite true. The motor coasts after power is
   removed, and the 256 ms analysis windows plus the 3-window debounce add about 0.8 s
   (0.26 s for a hard spike) before the trip. The FSM waits for the MPU to see the spindle stop
   before inspection.
6. **Spoken audio from J6 isn't realistic.** A MOSFET with no amplifier can't produce clear speech,
   and there's no free pin for a DFPlayer. The phrases are spoken by the dashboard device (laptop
   or phone). The speaker plays distinct tone patterns, or crude recorded clips if you generate them.
7. **The spec's camera motion doesn't match the rig.** See 1.5 item 6. The code has a motion
   interface (`CameraMotion`) so pan/tilt servos can be added later without touching the workflow.
8. **"Scan the replaced tip, then return home"** assumes known camera positions. With no homing
   switch, a stepper that misses steps drifts. Fixed focus plus a fixed camera is the reliable
   choice for the demo.
9. **Browser pop-up notifications on a phone need HTTPS.** Over plain `http://<laptop-ip>` they're
   blocked, so phone push goes through the ntfy app instead.

---

## 4. Extras: built, and suggested

These are built because each one fixes a real gap:

- **Dry-run gates for every unverified output.** You can run the whole workflow with the motor
  unpowered and the dashboard says so. Enable outputs one test at a time.
- **The MPU confirms the motor stopped.** Without a current sensor this is the only feedback that
  the relay really cut the motor.
- **A pending inspection survives power loss.** Unplugging the board mid-fault can't skip the
  inspection. It comes back up asking for the arm.
- **Operator labelling from the dashboard.** This keeps the demo honest and working without a
  trained model, and it builds your own labelled dataset as a side effect.
- **Reference-image compare.** It's simple, explainable, and calibrated on your rig in a minute.
- **Phone push (ntfy) and voice on the laptop or phone.** These meet the "notify mobile" and "say
  it out loud" requirements with hardware you already have.
- **A full simulator.** It drives the dashboard without the rig, for development and as a backup
  demo if hardware fails on the day.

These are suggested, in order of value:

1. A hardware E-stop in the motor line (about ₹150).
2. A separate supply for the motor, or at least 470–1000 µF at J5.
3. A short calibration session: 5 healthy runs → `Learn baseline` → 5 runs each of imbalance and
   loose holder. Then tune `VIB_Z_TRIP` from the logged features instead of guessing.
4. 50% overlapping windows. That halves the detection delay, and the C3 has the CPU for it.
5. Baseline profiles per tip or material when this moves to a real spindle.

---

## 5. Known limitations

- The arm position is operator-confirmed. There's no sensor.
- The camera image needs the ESP32-CAM on Wi-Fi. Over UART only results travel.
- Thresholds are placeholders until the calibration session above.
- `ENABLE_RELAY_OUTPUT` is 0. **The motor will not run until you pass T3 and set it to 1.**
- The simulator copies the firmware rules, but it is separate Python code. The C++ unit tests
  are the reference for behaviour.
