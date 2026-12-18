// Relay, buzzer, RGB LED and speaker drivers + the push button.
// Each output has a compile-time enable gate (config/system_config.h). A disabled
// output keeps its pin driven LOW and only records what it was asked to do.
#pragma once
#include <Arduino.h>

namespace ds {

class Relay {
 public:
  void begin(int pin, bool enabled);
  void set(bool on);       // call every loop with the FSM's motorCommand()
  bool commanded() const { return cmd_; }   // what the logic wants
  bool driven() const { return driven_; }   // what the pin is actually doing
  bool enabled() const { return enabled_; }
  void forceOff();         // immediate, used by fault paths and before reboot
 private:
  int pin_ = -1;
  bool enabled_ = false, cmd_ = false, driven_ = false;
};

enum class BuzzPattern : uint8_t { NONE, CHIRP, FAULT, ATTENTION, READY, ERROR };
enum class Tune : uint8_t { NONE, DRILLING_STOP, CHANGE_TIP, READY, HEALTHY, RETRY };

class Buzzer {
 public:
  void begin(int pin, bool enabled, bool passive);
  void play(BuzzPattern p);
  void update(uint32_t now);
 private:
  void drive(bool on);
  int pin_ = -1;
  bool enabled_ = false, passive_ = false;
  const uint16_t* seq_ = nullptr;  // on,off,on,off... ms; 0 terminates
  int idx_ = 0;
  uint32_t next_ = 0;
};

class RgbLed {
 public:
  void begin(int r, int g, int b, bool enabled);
  // colour bits: 1 = red, 2 = green, 4 = blue. period_ms 0 = steady.
  void set(uint8_t colour, uint16_t period_ms);
  void update(uint32_t now);
 private:
  int r_ = -1, g_ = -1, b_ = -1;
  bool enabled_ = false;
  uint8_t colour_ = 0;
  uint16_t period_ = 0;
};

// Speaker on Q3 (no amplifier). With ENABLE_SPEAKER_OUTPUT=1 it plays either an
// 8 kHz 8-bit PCM clip (PWM, if clips were generated with tools/wav_to_header.py)
// or a distinct tone sequence. Playback runs in its own low-priority task.
class Speaker {
 public:
  void begin(int pin, bool enabled);
  void announce(Tune t);
  bool enabled() const { return enabled_; }
  bool hasSpeechClips() const;
 private:
  static void task(void* arg);
  int pin_ = -1;
  bool enabled_ = false;
  volatile Tune pending_ = Tune::NONE;
  void* task_ = nullptr;
};

class Button {
 public:
  void begin(int pin);
  // returns 1 short press, 2 long press, 0 nothing. Long fires while held.
  int update(uint32_t now);
  bool pressed() const { return stable_; }
  bool heldAtBoot() const { return held_at_boot_; }
 private:
  int pin_ = -1;
  bool raw_ = false, stable_ = false, long_fired_ = false, held_at_boot_ = false, armed_ = false;
  uint32_t changed_ = 0, down_at_ = 0;
};

}  // namespace ds
