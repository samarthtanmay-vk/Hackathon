# DrillSense in Wokwi

Simulates the DrillSense device on [wokwi.com](https://wokwi.com) with an ESP32-C3 (stand-in for the Glyph C3).

## Run it

1. Open <https://wokwi.com/projects/new/esp32-c3>.
2. Replace the `sketch.ino` tab with [`sketch.ino`](sketch.ino).
3. Replace the `diagram.json` tab with [`diagram.json`](diagram.json).
4. Press the green ▶ button. Sign in and press **Save** if you want to keep it.

No extra libraries are needed (the MPU-6050 is read with plain `Wire`).

## What you will see

| Part | Pin | Role |
| --- | --- | --- |
| MPU-6050 | SDA 4, SCL 5 | Vibration pod |
| IR sensor input | GPIO1 (real board) | One pulse per spindle turn. In the sim a timer fakes the pulses and calls the same IR handler |
| Potentiometer | GPIO0 | Sim only: spindle RPM, 300 to 3000 |
| Relay module + red LED | GPIO3 | CNC Feed Hold (LED shows when it is engaged) |
| RGB LED, common cathode | R 6, G 7, B 10 | Blue learning, green OK, yellow worn, flashing red broken |
| Buzzer | GPIO2 | Two beeps when worn, siren when broken |
| Button 1 NORMAL (green) | GPIO8 | Sharp bit. Also clears the alarm (new bit fitted) |
| Button 2 WORN (yellow) | GPIO9 | Bit dulls a little more each hole |
| Button 3 BROKEN (red) | GPIO1 | Bit snaps in the next hole |

Keyboard keys 1, 2 and 3 press the buttons too (click the circuit first).

A fake machine drills one hole every 4.5 s (2.5 s idle, 2 s cutting). The first 5 holes teach the baseline. After that every hole is graded and printed:

```
hole | dur_ms | rpm_idle | rpm_cut | drop% | rms_g | peak_g | wear_x | grade
   6 |   2100 |     1650 |    1584 |   4.0 | 0.251 |  0.290 |   1.00 | OK
```

On a break the relay trips at once (Feed Hold), the fake machine stops plunging, the LED flashes red and the buzzer sounds until you press NORMAL.

## Not simulated

* **NAU8325 I2S speaker**: Wokwi has no NAU8325, so `speakerAlert()` prints `[SPEAKER] ...` instead.
* **ESP32-CAM**: separate board that takes the hole photos; `cameraSnap()` prints `[CAMERA] ...`.
* **Real vibration**: Wokwi's MPU-6050 only holds still values you set by clicking it. The firmware reads it over I2C and adds a synthetic drilling vibration on top (`SIM_MODE 1`).
* The current sensor was dropped from the design.

## Moving to the real Glyph C3

Set `#define SIM_MODE 0`. That turns off the synthetic vibration, the fake IR pulses and the WORN/BROKEN buttons, puts the IR sensor interrupt back on GPIO1, and makes button 1 the alarm ACK button. (Wokwi does not drive GPIO18/19 as plain inputs on the C3, so the sim avoids them.) Check every pin against the Glyph C3 silkscreen and add the real I2S pins for the NAU8325 before flashing.
