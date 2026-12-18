// MPU6050 driver using the on-chip FIFO, so samples are evenly spaced at the
// configured rate even when the main loop is busy. Timestamps are derived from
// the sample index (exact spacing) and anchored to micros() at cycle start.
#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "../core/vibration.h"

namespace ds {

class Mpu6050 {
 public:
  bool begin(TwoWire& w, uint8_t addr, int sda, int scl);
  bool reinit();
  // Reads all complete samples from the FIFO (up to max). Returns count, -1 on I2C error.
  int readFifo(ImuSample* out, int max);
  bool healthy() const { return ok_; }
  uint8_t whoAmI() const { return who_; }
  uint32_t fifoOverflows() const { return overflows_; }
  uint32_t i2cErrors() const { return i2c_errors_; }
  uint32_t samplesTotal() const { return total_; }
  void resetTimebase() { index_ = 0; }
  // Last raw sample (counts), for raw logging.
  const int16_t* lastRaw() const { return raw_; }
  float accelScale() const { return accel_lsb_; }
  float gyroScale() const { return gyro_lsb_; }

 private:
  bool write(uint8_t reg, uint8_t v);
  bool read(uint8_t reg, uint8_t* buf, size_t n);
  TwoWire* w_ = nullptr;
  uint8_t addr_ = 0x68;
  int sda_ = -1, scl_ = -1;
  bool ok_ = false;
  uint8_t who_ = 0;
  uint32_t overflows_ = 0, i2c_errors_ = 0, total_ = 0, index_ = 0;
  int16_t raw_[6] = {0};
  float accel_lsb_ = 4096.0f, gyro_lsb_ = 32.8f;
};

}  // namespace ds
