/*
 * DrillSense firmware (Wokwi simulation + real Glyph C3)
 * ------------------------------------------------------
 * Brain:      Glyph C3 (ESP32-C3). Wokwi part: esp32-c3-devkitm-1.
 * Vibration:  MPU-6050 pod on I2C (0x68).
 * Spindle:    IR sensor, one pulse per spindle turn -> RPM.
 * Outputs:    Relay -> CNC Feed Hold input, RGB LED (common cathode),
 *             buzzer, I2S speaker (NAU8325, stubbed to Serial here).
 * Camera:     ESP32-CAM takes the hole photos. It is a separate board and
 *             is NOT simulated; we only print where it would be triggered.
 *
 * What it does
 *   1. Detects each hole from the vibration: RMS goes above the idle level
 *      when the bit enters the work, and drops back when it leaves.
 *   2. Learns a baseline (mean RMS, peak RMS, RPM drop) over the first
 *      BASELINE_HOLES holes. Assumes a good bit is fitted at power up.
 *   3. Grades every later hole: OK, WORN or BROKEN.
 *   4. On a break (big vibration spike) it trips the Feed Hold relay at once,
 *      turns the LED red, sounds the buzzer and the speaker alert.
 *   5. Prints a one-line log per hole to Serial.
 *
 * SIM_MODE = 1 (Wokwi):
 *   - The Wokwi MPU-6050 only gives static values, so the firmware adds a
 *     synthetic drilling vibration on top of the real I2C reading.
 *   - GPIO9 generates the "IR sensor" pulses (wired to GPIO1 in the diagram).
 *     The potentiometer sets the spindle RPM, and cutting load slows it.
 *   - Buttons pick the bit scenario: NORMAL (1), WORN (2), BROKEN (3).
 *     NORMAL also means "new bit fitted": it clears a latched alarm.
 * SIM_MODE = 0 (real Glyph C3):
 *   - No synthetic vibration and no pulse generator. The NORMAL button pin is
 *     used as the alarm ACK / reset button. Check the pin map against the
 *     Glyph C3 silkscreen before flashing.
 */

#include <Arduino.h>
#include <Wire.h>
#include "esp_timer.h"

#define SIM_MODE 1

// ---------------- Pin map ----------------
const int PIN_RPM_POT   = 0;   // SIM: potentiometer sets spindle RPM (ADC)
const int PIN_IR        = 1;   // IR sensor input, 1 pulse per turn
const int PIN_BUZZER    = 2;
const int PIN_RELAY     = 3;   // HIGH = Feed Hold engaged
const int PIN_SDA       = 4;
const int PIN_SCL       = 5;
const int PIN_LED_R     = 6;
const int PIN_LED_G     = 7;
const int PIN_LED_B     = 10;
const int PIN_BTN_NORMAL = 8;  // SIM: NORMAL scenario. Real: ACK / reset.
const int PIN_IR_SIM_OUT = 9;  // SIM: fake IR pulses, wired to PIN_IR
const int PIN_BTN_WORN   = 18; // SIM only (USB D- on the real board)
const int PIN_BTN_BROKEN = 19; // SIM only (USB D+ on the real board)
// I2S to NAU8325 (real board, not simulated): BCLK, LRCLK, DOUT pins TBD.

// ---------------- Tuning ----------------
const uint8_t  MPU_ADDR        = 0x68;
const uint32_t SAMPLE_US       = 5000;   // 200 Hz accel sampling
const uint32_t WINDOW_MS       = 200;    // RMS window
const float    IDLE_THRESH_G   = 0.10f;  // RMS above this = bit is cutting
const int      START_WINDOWS   = 2;      // windows above threshold to start a hole
const int      END_WINDOWS     = 2;      // windows below threshold to end a hole
const uint32_t MIN_HOLE_MS     = 300;
const int      BASELINE_HOLES  = 5;
const float    WORN_RMS_X      = 1.35f;  // mean RMS vs baseline
const float    WORN_DROP_PTS   = 4.0f;   // extra RPM drop (% points) vs baseline
const float    BREAK_PEAK_X    = 3.0f;   // peak RMS vs baseline peak
const float    BREAK_ABS_G     = 1.0f;   // used before the baseline is ready

// ---------------- State ----------------
enum Grade { G_LEARN, G_OK, G_WORN, G_BROKEN };
enum Scenario { SC_NORMAL, SC_WORN, SC_BROKEN };

struct Baseline {
  int n = 0;
  float sumRms = 0, sumPeak = 0, sumDrop = 0;
  float meanRms() const  { return n ? sumRms / n : 0; }
  float meanPeak() const { return n ? sumPeak / n : 0; }
  float meanDrop() const { return n ? sumDrop / n : 0; }
  bool ready() const { return n >= BASELINE_HOLES; }
} base;

struct Hole {
  bool active = false;
  uint32_t startMs = 0;
  float sumRms = 0, peakRms = 0;
  int windows = 0;
  float rpmIdle = 0;
  float rpmMinCut = 1e9;
  bool tripped = false;
} hole;

int   holeCount = 0;
Grade lastGrade = G_LEARN;
bool  alarmLatched = false;
int   aboveCount = 0, belowCount = 0;
float rpmIdleAvg = 0;              // RPM while not cutting

// accel high-pass state
float lpX = 0, lpY = 0, lpZ = 1.0f;
bool  mpuOk = false;

// RMS window
double winSumSq = 0;
int    winN = 0;
uint32_t winStartMs = 0, lastSampleUs = 0;

// IR / RPM
volatile uint32_t irLastUs = 0, irPeriodUs = 0;
float rpm = 0;

// buzzer
uint32_t buzzUntilMs = 0;
int beepsLeft = 0;
uint32_t nextBeepMs = 0;

#if SIM_MODE
Scenario scenario = SC_NORMAL;
// Fake drilling cycle: idle, then plunge, then retract...
const uint32_t SIM_IDLE_MS = 2500, SIM_CUT_MS = 2000;
bool     simCutting = false;
uint32_t simPhaseStartMs = 0;
int      simCutIndex = 0;          // holes drilled by the fake machine
float    simWear = 0;              // 0 = sharp, grows while WORN is selected
esp_timer_handle_t irTimer = nullptr;
uint32_t irHalfPeriodUs = 0;
volatile bool irLevel = false;
#endif

void clearAlarm();

// ---------------- Helpers ----------------
const char* gradeName(Grade g) {
  switch (g) {
    case G_LEARN: return "LEARN";
    case G_OK: return "OK";
    case G_WORN: return "WORN";
    default: return "BROKEN";
  }
}

void setLed(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, r);
  digitalWrite(PIN_LED_G, g);
  digitalWrite(PIN_LED_B, b);
}

void speakerAlert(const char* msg) {
  // Real board: play a stored voice clip over I2S to the NAU8325 amp.
  // Wokwi has no NAU8325, so we print the clip that would play.
  Serial.print("[SPEAKER] ");
  Serial.println(msg);
}

void cameraSnap(int holeNo) {
  // Real system: pulse a GPIO / send UART to the ESP32-CAM to grab a photo.
  Serial.printf("[CAMERA] ESP32-CAM would photograph hole #%d now (not simulated)\n", holeNo);
}

void beep(int count) {
  beepsLeft = count;
  nextBeepMs = millis();
}

void IRAM_ATTR irIsr() {
  uint32_t now = micros();
  uint32_t dt = now - irLastUs;
  if (dt > 2000) {               // ignore glitches (> 30,000 RPM)
    irPeriodUs = dt;
    irLastUs = now;
  }
}

// ---------------- MPU-6050 ----------------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x00);  // wake up
  mpuWrite(0x1A, 0x03);  // DLPF 44 Hz
  mpuWrite(0x1C, 0x08);  // accel +-4 g
  return true;
}

bool mpuReadAccel(float& ax, float& ay, float& az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  ax = x / 8192.0f; ay = y / 8192.0f; az = z / 8192.0f;   // +-4 g scale
  return true;
}

// ---------------- Simulation ----------------
#if SIM_MODE
float randn() {  // rough gaussian, mean 0, sd 1
  float s = 0;
  for (int i = 0; i < 4; i++) s += (esp_random() & 0xFFFF) / 65535.0f;
  return (s - 2.0f) * 1.732f;
}

void irTimerCb(void*) {
  irLevel = !irLevel;
  digitalWrite(PIN_IR_SIM_OUT, irLevel);
}

void simSetRpm(float targetRpm) {
  if (targetRpm < 60) targetRpm = 60;
  uint32_t half = (uint32_t)(30.0e6f / targetRpm);   // half period in us
  if (irHalfPeriodUs && abs((int32_t)half - (int32_t)irHalfPeriodUs) < (int32_t)(half / 200)) return;
  irHalfPeriodUs = half;
  esp_timer_stop(irTimer);
  esp_timer_start_periodic(irTimer, half);
}

// Synthetic vibration (g, RMS-ish amplitude) for this instant.
float simVibAmplitude(uint32_t now) {
  if (!simCutting) return 0.02f;                       // spindle idle
  uint32_t t = now - simPhaseStartMs;
  switch (scenario) {
    case SC_NORMAL: return 0.25f;
    case SC_WORN:   return 0.25f * (1.6f + simWear);   // rougher cut
    case SC_BROKEN:
      if (t < 600)  return 0.28f;                      // cutting...
      if (t < 800)  return 1.6f;                       // snap!
      return 0.03f;                                    // no bit, no load
  }
  return 0.02f;
}

// Load slows the spindle. Returns % drop for this instant.
float simRpmDropPct(uint32_t now) {
  if (!simCutting) return 0;
  uint32_t t = now - simPhaseStartMs;
  switch (scenario) {
    case SC_NORMAL: return 4.0f;
    case SC_WORN:   return 9.0f + 4.0f * simWear;
    case SC_BROKEN: return t < 800 ? 5.0f : 0.0f;
  }
  return 0;
}

void simUpdate(uint32_t now) {
  // fake machine: stops plunging while Feed Hold is engaged
  if (!simCutting && !alarmLatched && now - simPhaseStartMs >= SIM_IDLE_MS) {
    simCutting = true; simPhaseStartMs = now; simCutIndex++;
  } else if (simCutting && now - simPhaseStartMs >= SIM_CUT_MS) {
    simCutting = false; simPhaseStartMs = now;
    if (scenario == SC_WORN) simWear = min(simWear + 0.15f, 1.0f);
  }
  if (alarmLatched && simCutting && digitalRead(PIN_RELAY)) {
    simCutting = false; simPhaseStartMs = now;          // feed held, bit retracts
  }
  float potRpm = 300 + analogRead(PIN_RPM_POT) * (2700.0f / 4095.0f);
  simSetRpm(potRpm * (1.0f - simRpmDropPct(now) / 100.0f));
}

void simButtons() {
  static bool prevN = true, prevW = true, prevB = true;
  bool n = digitalRead(PIN_BTN_NORMAL), w = digitalRead(PIN_BTN_WORN), b = digitalRead(PIN_BTN_BROKEN);
  if (prevN && !n) {
    scenario = SC_NORMAL; simWear = 0;
    Serial.println(F(">> Scenario: NORMAL (new sharp bit fitted)"));
    if (alarmLatched) clearAlarm();
  }
  if (prevW && !w) { scenario = SC_WORN; Serial.println(F(">> Scenario: WORN (bit dulls a little every hole)")); }
  if (prevB && !b) { scenario = SC_BROKEN; Serial.println(F(">> Scenario: BROKEN (bit will snap in the next hole)")); }
  prevN = n; prevW = w; prevB = b;
}
#endif

// ---------------- Alarm ----------------
void tripAlarm(const char* why) {
  if (alarmLatched) return;
  alarmLatched = true;
  digitalWrite(PIN_RELAY, HIGH);
  Serial.printf("!!! FEED HOLD: %s (hole #%d). Relay ON.\n", why, holeCount + 1);
  speakerAlert("Bit broken. Feed hold engaged. Change the bit.");
  cameraSnap(holeCount + 1);
}

void clearAlarm() {
  alarmLatched = false;
  digitalWrite(PIN_RELAY, LOW);
  noTone(PIN_BUZZER);
  lastGrade = base.ready() ? G_OK : G_LEARN;
  Serial.println(F("Alarm cleared. Relay OFF. Resuming."));
}

void updateOutputs(uint32_t now) {
  static int lastPhase = -1;
  if (alarmLatched) {
    int on = (now / 250) % 2;
    if (on != lastPhase) {               // only touch outputs when the phase flips
      lastPhase = on;
      setLed(on, false, false);
      tone(PIN_BUZZER, on ? 2500 : 1800);
    }
    return;
  }
  lastPhase = -1;
  switch (lastGrade) {
    case G_LEARN: setLed(false, false, true); break;
    case G_OK:    setLed(false, true, false); break;
    case G_WORN:  setLed(true, true, false); break;   // yellow
    default:      setLed(true, false, false); break;
  }
  // short beeps for WORN
  if (beepsLeft > 0 && now >= nextBeepMs) {
    tone(PIN_BUZZER, 2000);
    buzzUntilMs = now + 80;
    nextBeepMs = now + 200;
    beepsLeft--;
  }
  if (buzzUntilMs && now >= buzzUntilMs) { noTone(PIN_BUZZER); buzzUntilMs = 0; }
}

// ---------------- Hole logic ----------------
void printHeader() {
  Serial.println(F("hole | dur_ms | rpm_idle | rpm_cut | drop% | rms_g | peak_g | wear_x | grade"));
  Serial.println(F("-----+--------+----------+---------+-------+-------+--------+--------+-------"));
}

void finishHole(uint32_t now) {
  uint32_t dur = now - hole.startMs;
  hole.active = false;
  if (dur < MIN_HOLE_MS && !hole.tripped) return;

  holeCount++;
  float meanRms = hole.sumRms / max(hole.windows, 1);
  float rpmCut = hole.rpmMinCut > 1e8 ? hole.rpmIdle : hole.rpmMinCut;
  float drop = hole.rpmIdle > 0 ? 100.0f * (hole.rpmIdle - rpmCut) / hole.rpmIdle : 0;
  float wearX = base.ready() ? meanRms / base.meanRms() : 0;

  Grade g;
  if (hole.tripped) {
    g = G_BROKEN;
  } else if (!base.ready()) {
    base.n++; base.sumRms += meanRms; base.sumPeak += hole.peakRms; base.sumDrop += drop;
    g = G_LEARN;
  } else if (hole.peakRms > BREAK_PEAK_X * base.meanPeak()) {
    g = G_BROKEN;
  } else if (wearX > WORN_RMS_X || drop > base.meanDrop() + WORN_DROP_PTS) {
    g = G_WORN;
  } else {
    g = G_OK;
  }

  Serial.printf("%4d | %6lu | %8.0f | %7.0f | %5.1f | %5.3f | %6.3f | %6.2f | %s\n",
                holeCount, (unsigned long)dur, hole.rpmIdle, rpmCut, drop,
                meanRms, hole.peakRms, wearX, gradeName(g));
  if (g == G_LEARN && base.ready())
    Serial.printf("Baseline learned: rms %.3f g, peak %.3f g, rpm drop %.1f%%\n",
                  base.meanRms(), base.meanPeak(), base.meanDrop());

  if (g == G_BROKEN) {
    tripAlarm("broken bit");
  } else if (g == G_WORN) {
    beep(2);
    if (lastGrade != G_WORN) speakerAlert("Bit is wearing. Plan a bit change.");
  }
  lastGrade = g;
}

void processWindow(float rms, uint32_t now) {
  // RPM idle tracking (only while not cutting)
  if (!hole.active && rpm > 0) rpmIdleAvg = rpmIdleAvg == 0 ? rpm : 0.8f * rpmIdleAvg + 0.2f * rpm;

  if (!hole.active) {
    aboveCount = rms > IDLE_THRESH_G ? aboveCount + 1 : 0;
    if (aboveCount >= START_WINDOWS) {
      hole = Hole();
      hole.active = true;
      hole.startMs = now - WINDOW_MS * START_WINDOWS;
      hole.rpmIdle = rpmIdleAvg;
      belowCount = 0;
    }
  }
  if (hole.active) {
    hole.sumRms += rms; hole.windows++;
    if (rms > hole.peakRms) hole.peakRms = rms;
    if (rpm > 0 && rpm < hole.rpmMinCut) hole.rpmMinCut = rpm;

    // Instant break check: trip Feed Hold without waiting for the hole to end.
    float limit = base.ready() ? BREAK_PEAK_X * base.meanPeak() : BREAK_ABS_G;
    if (!hole.tripped && rms > limit) {
      hole.tripped = true;
      tripAlarm("vibration spike");
    }
    belowCount = rms < IDLE_THRESH_G ? belowCount + 1 : 0;
    if (belowCount >= END_WINDOWS) finishHole(now);
  }
}

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(200);
  pinMode(PIN_RELAY, OUTPUT); digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_LED_R, OUTPUT); pinMode(PIN_LED_G, OUTPUT); pinMode(PIN_LED_B, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BTN_NORMAL, INPUT_PULLUP);
  pinMode(PIN_IR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), irIsr, FALLING);

#if SIM_MODE
  pinMode(PIN_BTN_WORN, INPUT_PULLUP);
  pinMode(PIN_BTN_BROKEN, INPUT_PULLUP);
  pinMode(PIN_IR_SIM_OUT, OUTPUT);
  esp_timer_create_args_t args = {};
  args.callback = irTimerCb;
  args.name = "ir_sim";
  esp_timer_create(&args, &irTimer);
  simSetRpm(1500);
#endif

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuOk = mpuInit();

  Serial.println(F("\n=== DrillSense ==="));
  Serial.printf("MPU-6050: %s\n", mpuOk ? "found at 0x68" : "NOT FOUND");
  Serial.println(F("NAU8325 I2S speaker: stubbed to Serial. ESP32-CAM: not simulated."));
#if SIM_MODE
  Serial.println(F("SIM: buttons 1=NORMAL 2=WORN 3=BROKEN. Pot = spindle RPM."));
#endif
  Serial.printf("Learning baseline over the first %d holes (blue LED)...\n", BASELINE_HOLES);
  printHeader();
  setLed(false, false, true);
  winStartMs = millis();
}

void loop() {
  uint32_t now = millis();
  uint32_t us = micros();

#if SIM_MODE
  simButtons();                          // every loop so short taps are not missed
  static uint32_t lastSimMs = 0;
  if (now - lastSimMs >= 20) {           // 50 Hz is plenty, keeps Wokwi fast
    lastSimMs = now;
    simUpdate(now);
  }
#else
  static bool prevAck = true;
  bool ack = digitalRead(PIN_BTN_NORMAL);
  if (prevAck && !ack && alarmLatched) clearAlarm();
  prevAck = ack;
#endif

  // RPM from IR period (0 if no pulse for 500 ms)
  noInterrupts();
  uint32_t per = irPeriodUs, last = irLastUs;
  interrupts();
  float inst = (per && (us - last) < 500000) ? 60.0e6f / per : 0;
  rpm = (rpm == 0 || inst == 0) ? inst : 0.7f * rpm + 0.3f * inst;

  // Accel sampling
  if (us - lastSampleUs >= SAMPLE_US) {
    lastSampleUs = us;
    float ax = 0, ay = 0, az = 1;
    if (mpuOk) mpuReadAccel(ax, ay, az);
    lpX += 0.02f * (ax - lpX); lpY += 0.02f * (ay - lpY); lpZ += 0.02f * (az - lpZ);
    float dx = ax - lpX, dy = ay - lpY, dz = az - lpZ;
#if SIM_MODE
    float a = simVibAmplitude(now) / 1.732f;   // spread over 3 axes
    dx += a * randn(); dy += a * randn(); dz += a * randn();
#endif
    winSumSq += dx * dx + dy * dy + dz * dz;
    winN++;
  }

  if (now - winStartMs >= WINDOW_MS && winN > 0) {
    float rms = sqrt(winSumSq / winN);
    winSumSq = 0; winN = 0; winStartMs = now;
    processWindow(rms, now);
  }

  static uint32_t lastOutMs = 0;
  if (now - lastOutMs >= 10) { lastOutMs = now; updateOutputs(now); }

  delay(1);   // let the CPU idle; keeps the Wokwi simulation near real time
}
