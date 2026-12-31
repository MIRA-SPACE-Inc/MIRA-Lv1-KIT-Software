#pragma once
#include <stdint.h>

constexpr uint8_t WHITE_SAMPLE_COUNT = 4;
constexpr uint16_t WHITE_MIN_CLEAR = 64;
constexpr uint16_t WHITE_MIN_CHANNEL = 8;

struct WhiteReference {
  uint16_t chipId;
  uint16_t rgb[3];
};
static_assert(sizeof(WhiteReference) == 8, "Unexpected NVS white reference format");

inline bool validWhiteReference(const WhiteReference& reference, uint16_t saturation) {
  if (reference.chipId != 0x44 && reference.chipId != 0x4d) return false;
  for (const auto channel : reference.rgb)
    if (channel < WHITE_MIN_CHANNEL || channel >= saturation) return false;
  return true;
}

class WhiteSamples {
 public:
  const char* add(const uint16_t (&rgb)[3], uint16_t clear) {
    if (clear < WHITE_MIN_CLEAR) return "too_dark";
    for (int i = 0; i < 3; ++i) {
      if (rgb[i] < WHITE_MIN_CHANNEL) return "too_dark";
      if (!count || rgb[i] < low[i]) low[i] = rgb[i];
      if (!count || rgb[i] > high[i]) high[i] = rgb[i];
      // Allow eight counts of noise or 20% of the smallest reading per channel.
      if (high[i] - low[i] > 8 && (high[i] - low[i]) * 5 > low[i]) return "unstable";
      sum[i] += rgb[i];
    }
    ++count;
    return count == WHITE_SAMPLE_COUNT ? "ready" : "measuring";
  }

  WhiteReference average(uint8_t chipId) const {
    WhiteReference reference{chipId, {}};
    for (int i = 0; i < 3; ++i)
      reference.rgb[i] = (sum[i] + WHITE_SAMPLE_COUNT / 2) / WHITE_SAMPLE_COUNT;
    return reference;
  }

  uint8_t count = 0;

 private:
  uint16_t low[3]{}, high[3]{};
  uint32_t sum[3]{};
};
