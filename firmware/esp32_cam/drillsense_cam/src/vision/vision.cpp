#include "vision.h"

#include <stdlib.h>

namespace ds {

Metrics measure(const uint8_t* g, int w, int h, const QualityThresholds& t) {
  Metrics m;
  if (!g || w < 3 || h < 3) return m;
  uint64_t sum = 0;
  for (int i = 0; i < w * h; ++i) sum += g[i];
  m.brightness = static_cast<uint8_t>(sum / (w * h));
  double s = 0, s2 = 0;
  int n = 0;
  for (int y = 1; y < h - 1; ++y) {
    for (int x = 1; x < w - 1; ++x) {
      const int c = y * w + x;
      const int lap = g[c - 1] + g[c + 1] + g[c - w] + g[c + w] - 4 * g[c];
      s += lap; s2 += static_cast<double>(lap) * lap; ++n;
    }
  }
  const double mean = s / n;
  double var = s2 / n - mean * mean;
  if (var > 65535) var = 65535;
  m.sharpness = static_cast<uint16_t>(var);
  if (m.brightness < t.min_bright) m.quality = ImageQuality::TOO_DARK;
  else if (m.brightness > t.max_bright) m.quality = ImageQuality::TOO_BRIGHT;
  else if (m.sharpness < t.min_sharp) m.quality = ImageQuality::BLURRY;
  else m.quality = ImageQuality::OK;
  return m;
}

uint16_t refDiff(const uint8_t* a, const uint8_t* b, int n) {
  if (!a || !b || n <= 0) return 0xFFFF;
  int64_t sa = 0, sb = 0;
  for (int i = 0; i < n; ++i) { sa += a[i]; sb += b[i]; }
  const int ma = static_cast<int>(sa / n), mb = static_cast<int>(sb / n);
  uint64_t d = 0;
  for (int i = 0; i < n; ++i) d += abs((a[i] - ma) - (b[i] - mb));
  return static_cast<uint16_t>(d * 10 / n);
}

Verdict classifyByReference(const uint8_t* gray, const uint8_t* good_ref, const uint8_t* empty_ref, int n,
                            ImageQuality q, const RefThresholds& t) {
  Verdict v;
  if (q != ImageQuality::OK) return v;  // a bad image is never classified
  v.diff_good = refDiff(gray, good_ref, n);
  v.diff_empty = refDiff(gray, empty_ref, n);
  if (!good_ref && !empty_ref) return v;  // nothing to compare against
  v.source = ResultSource::REFERENCE_COMPARE;
  const bool near_empty = empty_ref && v.diff_empty <= t.empty_max;
  const bool near_good = good_ref && v.diff_good <= t.good_max;
  if (near_empty && (!near_good || v.diff_empty < v.diff_good)) v.label = BitLabel::NO_BIT;
  else if (near_good) v.label = BitLabel::NORMAL;
  else v.label = BitLabel::UNKNOWN;  // changed: the operator or a host model decides WORN_OUT vs BROKEN
  return v;
}

}  // namespace ds
