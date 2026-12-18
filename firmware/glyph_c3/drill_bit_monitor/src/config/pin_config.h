// GLYPH C3 (ESP32-C3) pin map for the DrillSense v2.1 main board.
//
// SOURCE: v2.1 gerber netlist (project files: DrillSense_v2.1_schematic_3D_BOM.zip,
// DrillSense_v2.1_netlist.csv) and Dev's reviewed GPIO table. They agree exactly.
// STATUS: documented board connections, NOT bench-validated.
//
// Do not reassign without explaining the conflict and getting approval.
#pragma once

// ---- RGB status LED D1 (common cathode, via R8/R9/R10) ----
#define PIN_LED_RED     3   // net LED_R_GPIO3, active-high
#define PIN_LED_GREEN   0   // net LED_G_GPIO0, active-high
#define PIN_LED_BLUE    1   // net LED_B_GPIO1, active-high, shared with Glyph's on-board LED

// ---- Operator button SW1 ----
#define PIN_BUTTON      2   // net BTN_GPIO2, active-low, external 10k pull-up R11.
                            // GPIO2 is a STRAPPING pin: do not hold the button during reset.

// ---- MPU6050 on header J3 (3V3, GND, SCL, SDA) ----
#define PIN_I2C_SDA     4   // net I2C_SDA
#define PIN_I2C_SCL     5   // net I2C_SCL
#define MPU6050_ADDR    0x68  // AD0 -> GND

// ---- Low-side MOSFET outputs (SI2302, 10k gate pull-downs keep them OFF at boot) ----
#define PIN_RELAY       6   // net RELAY_GPIO6 -> Q1 -> K1 coil. HIGH = coil energised.
                            // K1 switches +5V to MOTOR+ (J5). K1 pad 4 is unconnected, so the motor
                            // is assumed to be on the NO contact: coil OFF = motor OFF. UNVERIFIED.
#define PIN_BUZZER      7   // net BUZ_GPIO7 -> Q2 -> BZ1 (5 V buzzer). HIGH = on.
#define PIN_SPEAKER     10  // net SPK_GPIO10 -> Q3 -> J6 speaker via R5. No amplifier, no DAC.

// ---- Camera UART on header J8 (5V, GND, TX, RX) ----
#define PIN_CAM_TX      21  // net UART_TX_GPIO21 (UART0 TX: ROM boot log also appears here)
#define PIN_CAM_RX      20  // net UART_RX_GPIO20 (UART0 RX)

// ---- Reserved ----
// GPIO18/19: native USB (Serial = USB CDC). Keep free.
// GPIO8, GPIO9: not routed on v2.1 (GPIO8/9 are strapping pins; GPIO9 is BOOT).
// There is NO free routed GPIO for an arm-position switch, motor driver enable,
// servo or stepper on the C3. Arm position is confirmed by the operator.
