# Hardware test procedures

Software tests (host unit tests, the simulator, compilation) **do not** prove anything about
the hardware. Run these on the bench in order. Record the result, date and who ran it, and
only then change the matching `ENABLE_*` gate. Mark a feature BENCH_TESTED only after its test passes.

Tools: multimeter, USB cable, laptop with the dashboard, a 2 A 5 V supply, and a hardware E-stop
in series with J5.

| ID | Test | Steps | Pass criteria | Gate it unlocks |
|---|---|---|---|---|
| T1 | Safe boot | Flash C3. With the motor disconnected, meter GPIO6 and the J5 output while pressing reset 10 times, unplugging/replugging USB, and holding the button during reset. | GPIO6 stays LOW. J5 never shows 5 V. The dashboard shows state IDLE and reset reason. | (none) |
| T2 | MPU6050 | Connect J3. Open the dashboard. Tap the sensor. Unplug SDA while idle. | `mpu_who` 0x68 (or clone ID), `fs` ≈ 1000 Hz, `fifo_ovf` not rising, taps visible. Unplugging gives SENSOR_FAIL within 1 s, and replugging re-inits. | (none) |
| T3 | Relay + motor | Motor **disconnected**: set `ENABLE_RELAY_OUTPUT 1`, press start, and confirm a click and 5 V at J5. Stop: 0 V. Then connect the motor and measure the 5 V rail dip at start with a meter or scope. | Relay follows `motor_cmd`. NO contact confirmed (0 V at J5 with the coil off). The rail stays above 4.6 V and the board doesn't reset. The E-stop cuts the motor. | `ENABLE_RELAY_OUTPUT 1` |
| T4 | LED + buzzer | Step through the states with the simulator-like workflow on real hardware. | The colours match `updateLed()` and each buzzer pattern is distinct. | (already 1) |
| T5 | UART link | Flash the CAM (J8 unplugged), reconnect J8, and reset both boards in any order. | `cam_link` up within 4 s. `cam_crc_err` may rise during boot only. PING works for 10 min with no resends. | (none) |
| T6 | Speaker | Set `ENABLE_SPEAKER_OUTPUT 1`. Trigger DRILLING_STOP. Touch Q3 and R5 after 10 plays. | Tones are audible. Q3 and R5 are only warm. If you generated clips, speech is intelligible from 1 m. | `ENABLE_SPEAKER_OUTPUT 1` |
| T7 | Capture quality | Put the CAM on Wi-Fi. Open Live preview on the dashboard. Twist the lens until sharp at the bit position. | `quality` OK, `sharp` above `Q_MIN_SHARPNESS`, and the image is centred on the tip. | (none) |
| T8 | Orbit/focus motion | Only if used. Park the ring at +90°, set `ENABLE_STEPPER 1`, and run 20 inspection/home cycles. | It returns to the same mark within ±2°, with no missed steps and no brownout. | `ENABLE_STEPPER 1` |
| T9 | Reference calibration | Save "good" and "empty" references. Run 10 inspections each with: the same good tip, tip removed, a worn/damaged tip. Read `diff` from the dashboard. | Choose `REF_MATCH_GOOD_MAX` and `REF_MATCH_EMPTY_MAX` between the groups with margin. Write the numbers down here. | thresholds |
| T10 | Vibration calibration | Learn a baseline (5 healthy runs). Then do 5 runs each of: healthy, tape imbalance, loosened holder, bit removed. | Healthy runs: no trip. Every fault run trips within 2 s. Tune `VIB_Z_TRIP` from `dashboard/logs/features_*.csv`. | thresholds |
| T11 | Full workflow | Run the complete workflow 10 times, including one power cut during AWAIT_REPLACEMENT. | No automatic restart in any case. After the power cut it resumes in AWAIT_ARM_UP. | demo-ready |

## Results log

| Test | Date | Result | Measured values | By |
|---|---|---|---|---|
| T1 | | | | |
| T2 | | | | |
| T3 | | | | |
