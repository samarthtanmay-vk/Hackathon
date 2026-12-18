# Pin map, power and wiring

Source: the v2.1 gerber netlist (`DrillSense_v2.1_netlist.csv` in the project files) and the
camera-orbit README. **These are documented connections, not bench-validated ones.**

## GLYPH C3 (main controller)

| Function | GPIO | Net | Driver | Config | Firmware gate |
|---|---:|---|---|---|---|
| RGB red | 3 | LED_R_GPIO3 | R8 → D1 | active-high | `ENABLE_RGB_OUTPUT 1` |
| RGB green | 0 | LED_G_GPIO0 | R9 → D1 | active-high | same |
| RGB blue | 1 | LED_B_GPIO1 | R10 → D1 (+ on-board LED) | active-high | same |
| Button | 2 | BTN_GPIO2 | SW1 to GND, R11 10k pull-up | active-low, **strapping** | always on |
| MPU6050 SDA | 4 | I2C_SDA | J3 pin 4 | 400 kHz | always on |
| MPU6050 SCL | 5 | I2C_SCL | J3 pin 3 | | |
| Relay (motor) | 6 | RELAY_GPIO6 | R1 → Q1 → K1 coil, R2 pull-down | HIGH = coil on | `ENABLE_RELAY_OUTPUT 0` |
| Buzzer | 7 | BUZ_GPIO7 | R3 → Q2 → BZ1, R4 pull-down | HIGH = on | `ENABLE_BUZZER_OUTPUT 1` |
| Speaker | 10 | SPK_GPIO10 | R6 → Q3 → J6 via R5, R7 pull-down | PWM | `ENABLE_SPEAKER_OUTPUT 0` |
| Camera TX | 21 | UART_TX_GPIO21 | J8 pin 3 → CAM U0R (GPIO3) | UART0 115200 8N1 | |
| Camera RX | 20 | UART_RX_GPIO20 | J8 pin 4 ← CAM U0T (GPIO1) | | |
| USB | 18/19 | (Glyph USB-C) | | USB CDC: dashboard + flashing | reserved |
| Free | 8, 9 | not routed | | strapping | none |

## ESP32-CAM (AI-Thinker)

| Function | GPIO | Notes | Firmware gate |
|---|---:|---|---|
| Link TX → C3 RX | 1 | U0TXD, also the flash port | always on |
| Link RX ← C3 TX | 3 | U0RXD | always on |
| ULN2003 IN1..IN4 | 14, 15, 2, 12 | GPIO12 must be low at boot; the SD card can't be used | `ENABLE_STEPPER 0` |
| Focus servo | 13 | MG995 doesn't fit and draws a lot; fixed focus recommended | `ENABLE_FOCUS_SERVO 0` |
| Flash LED | 4 | used dimmed as the inspection light | `ENABLE_FLASH_LED 1` |
| Camera bus | 0, 5, 18, 19, 21–27, 32, 34–36, 39 | standard AI-Thinker map | |

## Power distribution (as built on v2.1)

```
USB-C J1 (5 V) ──D5── Glyph VBUS
       │
       ├── +5V rail ── K1 coil (via Q1) ──┐
       │             ├─ K1 contact ── J5 MOTOR+ (C2 100 µF, D6 flyback) ── BO motor ── GND
       │             ├─ BZ1 (via Q2)
       │             ├─ J6 speaker (via R5, Q3)
       │             ├─ J8 pin 1 → ESP32-CAM 5V   (camera + Wi-Fi + flash LED, up to ~400 mA peaks)
       │             └─ J7 power out (5V, 3V3)     → ULN2003 + 28BYJ-48 (~240 mA when energised)
       │   C1 100 µF, C3 220 µF, C4 10 µF, D2 TVS
       └── Glyph 3V3 ── J3 → MPU6050
```

Risks:
- Everything shares the USB-C 5 V supply. Use a supply rated at least 2 A and keep the
  motor-to-board leads short. A separate motor supply switched by K1 is strongly recommended.
- Prevent two supplies feeding 5 V at once. Don't power the Glyph from its own USB and the J1
  USB-C at the same time unless D5 isolates them as intended. Check this with a meter.
- **Add a hardware E-stop in series with MOTOR+ at J5.**

## Wiring checklist (before enabling outputs)
1. J3: MPU 3V3/GND/SCL/SDA match the header order (3V3, GND, SCL, SDA). AD0 to GND.
2. J8: 5V, GND, C3 TX → CAM GPIO3, C3 RX ← CAM GPIO1. **TX goes to RX.**
3. J5: the motor sits on K1's NO contact. With the coil off, there must be no voltage at J5 (T3).
4. Common ground between the C3, the CAM and the ULN2003.
