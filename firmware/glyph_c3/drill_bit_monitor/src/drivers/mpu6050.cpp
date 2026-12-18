#include "mpu6050.h"

#include "../config/system_config.h"

namespace ds {

namespace {
constexpr uint8_t REG_SMPLRT_DIV = 0x19, REG_CONFIG = 0x1A, REG_GYRO_CONFIG = 0x1B, REG_ACCEL_CONFIG = 0x1C,
                  REG_FIFO_EN = 0x23, REG_INT_STATUS = 0x3A, REG_USER_CTRL = 0x6A, REG_PWR_MGMT_1 = 0x6B,
                  REG_FIFO_COUNTH = 0x72, REG_FIFO_R_W = 0x74, REG_WHO_AM_I = 0x75;
constexpr int kBytesPerSample = 12;  // accel xyz + gyro xyz (temperature not in FIFO)
}  // namespace

bool Mpu6050::write(uint8_t reg, uint8_t v) {
  w_->beginTransmission(addr_);
  w_->write(reg);
  w_->write(v);
  return w_->endTransmission() == 0;
}

bool Mpu6050::read(uint8_t reg, uint8_t* buf, size_t n) {
  w_->beginTransmission(addr_);
  w_->write(reg);
  if (w_->endTransmission(false) != 0) return false;
  if (w_->requestFrom(static_cast<int>(addr_), static_cast<int>(n)) != static_cast<int>(n)) return false;
  for (size_t i = 0; i < n; ++i) buf[i] = w_->read();
  return true;
}

bool Mpu6050::begin(TwoWire& w, uint8_t addr, int sda, int scl) {
  w_ = &w;
  addr_ = addr;
  sda_ = sda;
  scl_ = scl;
  w_->begin(sda_, scl_, 400000);
  w_->setTimeOut(20);
  return reinit();
}

bool Mpu6050::reinit() {
  ok_ = false;
  if (!read(REG_WHO_AM_I, &who_, 1)) return false;
  // Genuine parts return 0x68. Many GY-521 clones return 0x70, 0x72 or 0x98 and work
  // the same for accel/gyro; accept them but report the ID to the dashboard.
  if (who_ != 0x68 && who_ != 0x70 && who_ != 0x72 && who_ != 0x98) return false;
  if (!write(REG_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);
  bool ok = write(REG_PWR_MGMT_1, 0x01);            // wake, PLL with gyro X clock
  delay(10);
  ok &= write(REG_CONFIG, 0x01);                     // DLPF 184 Hz -> 1 kHz internal rate
  ok &= write(REG_SMPLRT_DIV, static_cast<uint8_t>(1000 / MPU_SAMPLE_RATE_HZ - 1));
  ok &= write(REG_GYRO_CONFIG, 0x10);                // +-1000 dps -> 32.8 LSB/dps
  ok &= write(REG_ACCEL_CONFIG, 0x10);               // +-8 g -> 4096 LSB/g
  ok &= write(REG_USER_CTRL, 0x04);                  // FIFO reset
  delay(2);
  ok &= write(REG_USER_CTRL, 0x40);                  // FIFO enable
  ok &= write(REG_FIFO_EN, 0x78);                    // accel + gyro xyz into FIFO
  accel_lsb_ = 4096.0f;
  gyro_lsb_ = 32.8f;
  ok_ = ok;
  return ok;
}

int Mpu6050::readFifo(ImuSample* out, int max) {
  uint8_t st = 0, cnt[2];
  if (!read(REG_INT_STATUS, &st, 1) || !read(REG_FIFO_COUNTH, cnt, 2)) { ++i2c_errors_; return -1; }
  uint16_t count = (cnt[0] << 8) | cnt[1];
  if ((st & 0x10) || count >= 1020) {  // FIFO overflow: data is misaligned, reset it
    ++overflows_;
    write(REG_USER_CTRL, 0x44);
    return 0;
  }
  int n = count / kBytesPerSample;
  if (n > max) n = max;
  int got = 0;
  uint8_t buf[kBytesPerSample * 10];
  while (got < n) {
    const int chunk = min(n - got, 10);  // Wire buffer is 128 bytes
    if (!read(REG_FIFO_R_W, buf, chunk * kBytesPerSample)) { ++i2c_errors_; return got ? got : -1; }
    for (int k = 0; k < chunk; ++k) {
      const uint8_t* p = buf + k * kBytesPerSample;
      for (int j = 0; j < 6; ++j) raw_[j] = static_cast<int16_t>((p[2 * j] << 8) | p[2 * j + 1]);
      ImuSample& s = out[got + k];
      s.t_us = static_cast<uint32_t>(static_cast<uint64_t>(index_++) * 1000000ULL / MPU_SAMPLE_RATE_HZ);
      s.ax = raw_[0] / accel_lsb_; s.ay = raw_[1] / accel_lsb_; s.az = raw_[2] / accel_lsb_;
      s.gx = raw_[3] / gyro_lsb_; s.gy = raw_[4] / gyro_lsb_; s.gz = raw_[5] / gyro_lsb_;
    }
    got += chunk;
  }
  total_ += got;
  return got;
}

}  // namespace ds
