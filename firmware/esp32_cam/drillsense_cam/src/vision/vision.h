// Image quality metrics and the reference-compare classifier. Pure C++ (host-tested).
// The decision function is the classifier INTERFACE: replace classifyByReference()
// with a trained model later and keep the same Verdict output.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "../protocol/ds_protocol.h"

namespace ds {

constexpr int kGrayW = 160, kGrayH = 120;

struct QualityThresholds { uint8_t min_bright, max_bright; uint16_t min_sharp; };

struct Metrics {
  uint8_t brightness = 0;   // mean grey
  uint16_t sharpness = 0;   // Laplacian variance, clipped
  ImageQuality quality = ImageQuality::CAPTURE_ERROR;
};

Metrics measure(const uint8_t* gray, int w, int h, const QualityThresholds& t);

// Mean absolute difference x10 after removing each image's mean brightness (so a
// small lighting change does not dominate). 0 = identical, 2550 = opposite.
uint16_t refDiff(const uint8_t* a, const uint8_t* b, int n);

struct RefThresholds { uint16_t good_max, empty_max; };

struct Verdict {
  BitLabel label = BitLabel::UNKNOWN;
  ResultSource source = ResultSource::NONE;
  uint16_t diff_good = 0xFFFF, diff_empty = 0xFFFF;
};

// good_ref / empty_ref may be null (not captured yet).
Verdict classifyByReference(const uint8_t* gray, const uint8_t* good_ref, const uint8_t* empty_ref, int n,
                            ImageQuality q, const RefThresholds& t);

}  // namespace ds
