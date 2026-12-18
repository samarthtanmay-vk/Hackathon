#include "vibration.h"

#include <math.h>

namespace ds {

void fftRadix2(float* re, float* im, size_t n) {
  for (size_t i = 1, j = 0; i < n; ++i) {  // bit reversal
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  for (size_t len = 2; len <= n; len <<= 1) {
    const float ang = -2.0f * static_cast<float>(M_PI) / static_cast<float>(len);
    const float wr = cosf(ang), wi = sinf(ang);
    for (size_t i = 0; i < n; i += len) {
      float cr = 1.0f, ci = 0.0f;
      for (size_t k = 0; k < len / 2; ++k) {
        const size_t a = i + k, b = i + k + len / 2;
        const float xr = re[b] * cr - im[b] * ci;
        const float xi = re[b] * ci + im[b] * cr;
        re[b] = re[a] - xr; im[b] = im[a] - xi;
        re[a] += xr; im[a] += xi;
        const float nr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr;
        cr = nr;
      }
    }
  }
}

void computeFeatures(const ImuSample* s, size_t n, float fs, Features& out) {
  static float re[kWindow], im[kWindow];
  if (n > kWindow) n = kWindow;
  out.sample_rate_hz = fs;
  if (n < 8) return;
  float mag[kWindow], gmag[kWindow];
  double sum = 0, gsum = 0;
  float mn = 1e9f, mx = -1e9f;
  for (size_t i = 0; i < n; ++i) {
    mag[i] = sqrtf(s[i].ax * s[i].ax + s[i].ay * s[i].ay + s[i].az * s[i].az);
    gmag[i] = sqrtf(s[i].gx * s[i].gx + s[i].gy * s[i].gy + s[i].gz * s[i].gz);
    sum += mag[i]; gsum += gmag[i];
    if (mag[i] < mn) mn = mag[i];
    if (mag[i] > mx) mx = mag[i];
  }
  const float mean = static_cast<float>(sum / n), gmean = static_cast<float>(gsum / n);
  double m2 = 0, m4 = 0, g2 = 0;
  float peak = 0;
  for (size_t i = 0; i < n; ++i) {
    const float d = mag[i] - mean;
    const double d2 = static_cast<double>(d) * d;
    m2 += d2; m4 += d2 * d2;
    const float gd = gmag[i] - gmean;
    g2 += static_cast<double>(gd) * gd;
    if (fabsf(d) > peak) peak = fabsf(d);
    // Hann window for the spectrum
    const float w = 0.5f - 0.5f * cosf(2.0f * static_cast<float>(M_PI) * i / (n - 1));
    re[i] = d * w; im[i] = 0;
  }
  for (size_t i = n; i < kWindow; ++i) { re[i] = 0; im[i] = 0; }
  m2 /= n; m4 /= n;
  out.mean_g = mean;
  out.rms_g = sqrtf(static_cast<float>(m2));
  out.std_g = out.rms_g;
  out.peak_g = peak;
  out.p2p_g = mx - mn;
  out.crest = out.rms_g > 1e-6f ? peak / out.rms_g : 0;
  out.kurtosis = m2 > 1e-12 ? static_cast<float>(m4 / (m2 * m2)) : 0;
  out.gyro_rms_dps = sqrtf(static_cast<float>(g2 / n));

  fftRadix2(re, im, kWindow);
  double total = 0, lo = 0, mid = 0, hi = 0, best = 0;
  size_t best_k = 0;
  const size_t half = kWindow / 2;
  for (size_t k = 1; k < half; ++k) {  // skip DC
    const double p = static_cast<double>(re[k]) * re[k] + static_cast<double>(im[k]) * im[k];
    total += p;
    if (k < half / 4) lo += p; else if (k < half / 2) mid += p; else hi += p;
    if (p > best) { best = p; best_k = k; }
  }
  out.dom_freq_hz = static_cast<float>(best_k) * fs / kWindow;
  out.band_low = total > 0 ? static_cast<float>(lo / total) : 0;
  out.band_mid = total > 0 ? static_cast<float>(mid / total) : 0;
  out.band_high = total > 0 ? static_cast<float>(hi / total) : 0;
}

const char* vibStatusName(VibStatus s) {
  switch (s) {
    case VibStatus::WARMUP: return "WARMUP";
    case VibStatus::NORMAL: return "NORMAL";
    case VibStatus::ABNORMAL: return "ABNORMAL";
    case VibStatus::POSSIBLE_WEAR: return "POSSIBLE_WEAR";
    case VibStatus::POSSIBLE_DAMAGE: return "POSSIBLE_DAMAGE";
    case VibStatus::POSSIBLE_BREAKAGE: return "POSSIBLE_BREAKAGE";
    case VibStatus::UNCALIBRATED: return "UNCALIBRATED";
    case VibStatus::SENSOR_FAULT: return "SENSOR_FAULT";
  }
  return "?";
}

float Baseline::stdev(int i) const { return windows > 1 ? sqrtf(m2[i] / (windows - 1)) : 0; }
void Baseline::reset() { *this = Baseline(); }
void Baseline::add(const Features& f) {
  ++windows;
  for (int i = 0; i < kNumTracked; ++i) {
    const float x = AnomalyDetector::featureValue(f, i);
    const float d = x - mean[i];
    mean[i] += d / windows;
    m2[i] += d * (x - mean[i]);
  }
}

float AnomalyDetector::featureValue(const Features& f, int i) {
  switch (i) {
    case 0: return f.rms_g;
    case 1: return f.peak_g;
    case 2: return f.kurtosis;
    case 3: return f.gyro_rms_dps;
    default: return f.band_high;
  }
}
const char* AnomalyDetector::featureName(int i) {
  static const char* names[kNumTracked] = {"rms", "peak", "kurtosis", "gyro_rms", "band_high"};
  return (i >= 0 && i < kNumTracked) ? names[i] : "none";
}

void AnomalyDetector::startCycle(uint32_t now_ms) {
  cycle_start_ms_ = now_ms;
  consecutive_ = 0;
  ewma_rms_z_ = 0;
  wear_count_ = 0;
}

bool AnomalyDetector::commitLearning() {
  learning_ = false;
  if (candidate_.windows < cfg_.min_baseline_windows) return false;
  candidate_.valid = true;
  base_ = candidate_;
  return true;
}

AnomalyResult AnomalyDetector::update(const Features& f, uint32_t now_ms) {
  AnomalyResult r;
  if (now_ms - cycle_start_ms_ < cfg_.warmup_ms) { r.status = VibStatus::WARMUP; return r; }
  if (learning_) candidate_.add(f);

  if (!base_.valid) {
    r.status = VibStatus::UNCALIBRATED;
    if (f.peak_g > cfg_.abs_peak_limit_g) { r.trip = true; r.status = VibStatus::ABNORMAL; r.max_z_feature = 1; }
    return r;
  }

  float z[kNumTracked];
  int arg = 0;
  float best = 0;
  for (int i = 0; i < kNumTracked; ++i) {
    float sd = base_.stdev(i);
    const float rel = 0.05f * fabsf(base_.mean[i]);
    if (sd < rel) sd = rel;
    if (sd < cfg_.min_std_floor) sd = cfg_.min_std_floor;
    z[i] = (featureValue(f, i) - base_.mean[i]) / sd;
    if (fabsf(z[i]) > best) { best = fabsf(z[i]); arg = i; }
  }
  r.max_z = best;
  r.max_z_feature = arg;

  ewma_rms_z_ = 0.9f * ewma_rms_z_ + 0.1f * z[0];
  wear_count_ = (ewma_rms_z_ > cfg_.z_wear || z[4] > cfg_.z_wear) ? wear_count_ + 1 : 0;

  const bool anomalous = best >= cfg_.z_trip;
  consecutive_ = anomalous ? consecutive_ + 1 : 0;

  if (!anomalous) {
    if (wear_count_ >= cfg_.wear_windows) { r.status = VibStatus::POSSIBLE_WEAR; r.trip = true; }
    else r.status = VibStatus::NORMAL;
    return r;
  }
  // Characterise the anomaly. These are hypotheses for the operator, not a diagnosis.
  if (z[0] <= -cfg_.z_trip) r.status = VibStatus::POSSIBLE_BREAKAGE;          // sudden loss of load
  else if (best >= cfg_.z_hard) r.status = VibStatus::POSSIBLE_BREAKAGE;      // violent spike
  else if (arg == 2 || f.crest > 6.0f) r.status = VibStatus::POSSIBLE_DAMAGE; // impulsive
  else r.status = VibStatus::ABNORMAL;
  r.trip = (consecutive_ >= cfg_.consecutive_to_trip) || best >= cfg_.z_hard;
  return r;
}

}  // namespace ds
