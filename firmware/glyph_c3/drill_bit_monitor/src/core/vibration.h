// Vibration feature extraction and anomaly detection. Pure C++ (host-tested).
//
// HONESTY NOTE: every threshold here is a configurable starting point, not a
// validated result. The detector compares each window against a baseline that
// the operator records on known-healthy cycles; without a baseline only a coarse
// absolute safety limit is active and the dashboard says "UNCALIBRATED".
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ds {

struct ImuSample {
  uint32_t t_us;           // timestamp derived from FIFO sample index (µs since cycle start)
  float ax, ay, az;        // g
  float gx, gy, gz;        // deg/s
};

constexpr size_t kWindow = 256;  // samples per analysis window (256 ms at 1 kHz)

struct Features {
  uint32_t window_index = 0;
  float sample_rate_hz = 0;
  float mean_g = 0;        // mean |a| (gravity + offset)
  float rms_g = 0;         // RMS of |a| with mean removed (dynamic vibration)
  float std_g = 0;         // same as rms_g for zero-mean, kept separately for clarity
  float peak_g = 0;        // max |dynamic|
  float p2p_g = 0;         // max - min of |a|
  float crest = 0;         // peak / rms
  float kurtosis = 0;      // impulsiveness (3 = Gaussian)
  float gyro_rms_dps = 0;  // RMS of |gyro| with mean removed
  float dom_freq_hz = 0;   // dominant frequency of the dynamic signal (FFT)
  float band_low = 0;      // energy fraction 0..fs/8
  float band_mid = 0;      // fs/8..fs/4
  float band_high = 0;     // fs/4..fs/2
};

// Computes features over exactly kWindow samples. sample_rate_hz is the measured rate.
void computeFeatures(const ImuSample* s, size_t n, float sample_rate_hz, Features& out);

// In-place radix-2 FFT (n power of two). Exposed for tests.
void fftRadix2(float* re, float* im, size_t n);

// ---- Anomaly detection ----
enum class VibStatus : uint8_t {
  WARMUP = 0,            // motor just started, transient ignored
  NORMAL = 1,
  ABNORMAL = 2,          // outside baseline, cause unknown
  POSSIBLE_WEAR = 3,     // sustained moderate rise in RMS / high band energy
  POSSIBLE_DAMAGE = 4,   // impulsive (kurtosis / crest) behaviour
  POSSIBLE_BREAKAGE = 5, // sudden large change: spike or loss of load
  UNCALIBRATED = 6,      // no baseline; only absolute limit active
  SENSOR_FAULT = 7,
};
const char* vibStatusName(VibStatus s);

constexpr int kNumTracked = 5;  // rms, peak, kurtosis, gyro_rms, band_high

struct Baseline {
  bool valid = false;
  uint32_t windows = 0;
  float mean[kNumTracked] = {0};
  float m2[kNumTracked] = {0};  // Welford accumulator
  float stdev(int i) const;
  void reset();
  void add(const Features& f);
};

struct AnomalyConfig {
  uint32_t warmup_ms = 1500;          // ignore motor spin-up transient
  float z_trip = 6.0f;                // per-feature z-score counted as anomalous
  float z_hard = 12.0f;               // single-window immediate trip
  uint8_t consecutive_to_trip = 3;    // debounce: N anomalous windows in a row
  float z_wear = 3.0f;                // EWMA z above this for wear_windows -> POSSIBLE_WEAR
  uint16_t wear_windows = 40;         // ~10 s at 256 ms windows
  float abs_peak_limit_g = 3.5f;      // coarse absolute limit used when UNCALIBRATED (unvalidated)
  float min_std_floor = 0.005f;       // avoids divide-by-~0 on very quiet baselines
  uint32_t min_baseline_windows = 40; // need ~10 s of healthy running to accept a baseline
};

struct AnomalyResult {
  VibStatus status = VibStatus::WARMUP;
  bool trip = false;     // true -> stop the motor now
  float max_z = 0;       // largest z-score this window
  int max_z_feature = -1;
};

class AnomalyDetector {
 public:
  explicit AnomalyDetector(const AnomalyConfig& c = AnomalyConfig()) : cfg_(c) {}
  void setConfig(const AnomalyConfig& c) { cfg_ = c; }
  const AnomalyConfig& config() const { return cfg_; }
  void startCycle(uint32_t now_ms);
  AnomalyResult update(const Features& f, uint32_t now_ms);

  // Baseline learning: call beginLearning(), run healthy cycles, then commitLearning().
  void beginLearning() { learning_ = true; candidate_.reset(); }
  bool learning() const { return learning_; }
  bool commitLearning();  // returns false (and keeps the old baseline) if too few windows
  void cancelLearning() { learning_ = false; }
  const Baseline& baseline() const { return base_; }
  void setBaseline(const Baseline& b) { base_ = b; }
  uint32_t learningWindows() const { return candidate_.windows; }

  static float featureValue(const Features& f, int i);
  static const char* featureName(int i);

 private:
  AnomalyConfig cfg_;
  Baseline base_;
  Baseline candidate_;
  bool learning_ = false;
  uint32_t cycle_start_ms_ = 0;
  uint8_t consecutive_ = 0;
  float ewma_rms_z_ = 0;
  uint16_t wear_count_ = 0;
};

}  // namespace ds
