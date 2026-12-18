#include "outputs.h"

#include "../config/system_config.h"
#include "audio_clips.h"

namespace ds {

// ---------------------------------------------------------------- Relay
void Relay::begin(int pin, bool enabled) {
  pin_ = pin;
  enabled_ = enabled;
  digitalWrite(pin_, LOW);
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
}

void Relay::set(bool on) {
  cmd_ = on;
  const bool drive = enabled_ && on;
  if (drive != driven_) {
    digitalWrite(pin_, drive ? HIGH : LOW);
    driven_ = drive;
  }
}

void Relay::forceOff() {
  cmd_ = false;
  digitalWrite(pin_, LOW);
  driven_ = false;
}

// ---------------------------------------------------------------- Buzzer
static const uint16_t kChirp[] = {60, 0};
static const uint16_t kFault[] = {400, 150, 400, 150, 400, 150, 1200, 0};
static const uint16_t kAttention[] = {120, 120, 120, 0};
static const uint16_t kReady[] = {80, 80, 80, 80, 300, 0};
static const uint16_t kError[] = {800, 200, 800, 0};

void Buzzer::begin(int pin, bool enabled, bool passive) {
  pin_ = pin;
  enabled_ = enabled;
  passive_ = passive;
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
  if (passive_ && enabled_) ledcAttach(pin_, 2700, 8);
}

void Buzzer::drive(bool on) {
  if (!enabled_) return;
  if (passive_) ledcWrite(pin_, on ? 128 : 0);
  else digitalWrite(pin_, on ? HIGH : LOW);
}

void Buzzer::play(BuzzPattern p) {
  switch (p) {
    case BuzzPattern::CHIRP: seq_ = kChirp; break;
    case BuzzPattern::FAULT: seq_ = kFault; break;
    case BuzzPattern::ATTENTION: seq_ = kAttention; break;
    case BuzzPattern::READY: seq_ = kReady; break;
    case BuzzPattern::ERROR: seq_ = kError; break;
    default: seq_ = nullptr; drive(false); return;
  }
  idx_ = 0;
  next_ = millis() + seq_[0];
  drive(true);
}

void Buzzer::update(uint32_t now) {
  if (!seq_ || static_cast<int32_t>(now - next_) < 0) return;
  ++idx_;
  if (seq_[idx_] == 0) { seq_ = nullptr; drive(false); return; }
  drive(idx_ % 2 == 0);
  next_ = now + seq_[idx_];
}

// ---------------------------------------------------------------- RGB
void RgbLed::begin(int r, int g, int b, bool enabled) {
  r_ = r; g_ = g; b_ = b;
  enabled_ = enabled;
  for (int p : {r_, g_, b_}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
}

void RgbLed::set(uint8_t colour, uint16_t period_ms) { colour_ = colour; period_ = period_ms; }

void RgbLed::update(uint32_t now) {
  if (!enabled_) return;
  const bool on = period_ == 0 || (now % period_) < period_ / 2;
  const uint8_t c = on ? colour_ : 0;
  digitalWrite(r_, (c & 1) ? HIGH : LOW);
  digitalWrite(g_, (c & 2) ? HIGH : LOW);
  digitalWrite(b_, (c & 4) ? HIGH : LOW);
}

// ---------------------------------------------------------------- Speaker
struct ToneStep { uint16_t hz; uint16_t ms; };
static const ToneStep kToneStop[] = {{880, 250}, {0, 80}, {660, 250}, {0, 80}, {440, 500}, {0, 0}};
static const ToneStep kToneChange[] = {{523, 180}, {659, 180}, {784, 180}, {0, 120}, {523, 180}, {659, 180}, {784, 300}, {0, 0}};
static const ToneStep kToneReady[] = {{660, 120}, {880, 240}, {0, 0}};
static const ToneStep kToneHealthy[] = {{784, 150}, {1046, 250}, {0, 0}};
static const ToneStep kToneRetry[] = {{440, 150}, {0, 100}, {440, 150}, {0, 0}};

bool Speaker::hasSpeechClips() const { return kClipDrillingStopLen > 0 && kClipChangeTipLen > 0; }

void Speaker::begin(int pin, bool enabled) {
  pin_ = pin;
  enabled_ = enabled;
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
  if (!enabled_) return;
  TaskHandle_t h = nullptr;
  xTaskCreate(&Speaker::task, "ds_speaker", 3072, this, 1, &h);
  task_ = h;
}

void Speaker::announce(Tune t) {
  if (enabled_) pending_ = t;
}

static void playPcm(int pin, const uint8_t* clip, uint32_t len) {
  // 8 kHz unsigned 8-bit PCM as PWM duty on a ~78 kHz carrier; the speaker and
  // R5 low-pass it. Quality is "walkie-talkie" at best. UNVERIFIED on hardware.
  ledcAttach(pin, 78125, 8);
  uint32_t t = micros();
  for (uint32_t i = 0; i < len; ++i) {
    ledcWrite(pin, clip[i]);
    t += 125;
    while (static_cast<int32_t>(micros() - t) < 0) { }
    if ((i & 1023) == 0) vTaskDelay(0);
  }
  ledcWrite(pin, 0);
  ledcDetach(pin);
  digitalWrite(pin, LOW);
}

static void playTones(int pin, const ToneStep* s) {
  for (; s->ms; ++s) {
    if (s->hz) { ledcAttach(pin, s->hz, 8); ledcWrite(pin, 64); }
    vTaskDelay(pdMS_TO_TICKS(s->ms));
    if (s->hz) { ledcWrite(pin, 0); ledcDetach(pin); digitalWrite(pin, LOW); }
  }
}

void Speaker::task(void* arg) {
  Speaker* self = static_cast<Speaker*>(arg);
  for (;;) {
    const Tune t = self->pending_;
    if (t == Tune::NONE) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    self->pending_ = Tune::NONE;
    switch (t) {
      case Tune::DRILLING_STOP:
        if (kClipDrillingStopLen) playPcm(self->pin_, kClipDrillingStop, kClipDrillingStopLen);
        else playTones(self->pin_, kToneStop);
        break;
      case Tune::CHANGE_TIP:
        if (kClipChangeTipLen) playPcm(self->pin_, kClipChangeTip, kClipChangeTipLen);
        else playTones(self->pin_, kToneChange);
        break;
      case Tune::READY: playTones(self->pin_, kToneReady); break;
      case Tune::HEALTHY: playTones(self->pin_, kToneHealthy); break;
      case Tune::RETRY: playTones(self->pin_, kToneRetry); break;
      default: break;
    }
  }
}

// ---------------------------------------------------------------- Button
void Button::begin(int pin) {
  pin_ = pin;
  pinMode(pin_, INPUT);  // external 10k pull-up R11
  raw_ = stable_ = digitalRead(pin_) == LOW;
  held_at_boot_ = stable_;
  armed_ = !stable_;     // a button held through reset must be released before it counts
  changed_ = millis();
}

int Button::update(uint32_t now) {
  const bool r = digitalRead(pin_) == LOW;
  if (r != raw_) { raw_ = r; changed_ = now; }
  if (now - changed_ < BTN_DEBOUNCE_MS || r == stable_) {
    if (stable_ && armed_ && !long_fired_ && now - down_at_ >= BTN_LONG_MS) { long_fired_ = true; return 2; }
    return 0;
  }
  stable_ = r;
  if (stable_) { down_at_ = now; long_fired_ = false; return 0; }
  // released
  if (!armed_) { armed_ = true; return 0; }
  if (long_fired_) return 0;
  return 1;
}

}  // namespace ds
