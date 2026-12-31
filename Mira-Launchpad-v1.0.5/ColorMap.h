#pragma once
#include <stdint.h>
#include <algorithm>
#include <cmath>
#include <cstring>

struct MappedColor { uint8_t r,g,b; const char* name; };

inline MappedColor mapColor(uint16_t r, uint16_t g, uint16_t b, uint16_t clear,
                            float whiteR, float whiteG, float whiteB) {
  const bool calibrated = whiteR > 0 && whiteG > 0 && whiteB > 0;
  const float R = r / (calibrated ? whiteR : 1.f);
  const float G = g / (calibrated ? whiteG : 1.f);
  const float B = b / (calibrated ? whiteB : 1.f);
  const float high = std::max(R, std::max(G,B));
  const float low = std::min(R, std::min(G,B));
  const float span = high-low;
  if (clear < 8 || high <= 0) return {0,0,0,"dark"};
  auto channel = [high](float x) { return uint8_t(std::lround(x/high * 255)); };
  if (span/high < .20f) return {255,255,255,"white"};
  float hue = 60 * (high == R ? (G-B)/span : high == G ? 2+(B-R)/span : 4+(R-G)/span);
  if (hue < 0) hue += 360;
  const char* name = hue < 15 || hue >= 345 ? "red" : hue < 42 ? "orange" :
                     hue < 70 ? "yellow" : hue < 165 ? "green" : hue < 195 ? "cyan" :
                     hue < 260 ? "blue" : hue < 300 ? "purple" : "pink";
  return {channel(R),channel(G),channel(B),name};
}

// Drive classified colors with a high-saturation palette so unrelated channels
// do not tint primary colors on the physical emitters.
inline MappedColor ledPalette(const MappedColor& source) {
  static constexpr MappedColor palette[] = {
    {255,0,0,"red"}, {255,40,0,"orange"}, {255,175,0,"yellow"},
    {0,255,0,"green"}, {0,235,235,"cyan"}, {0,0,255,"blue"},
    {110,0,255,"purple"}, {255,0,95,"pink"}
  };
  for (const auto& entry : palette)
    if (std::strcmp(source.name, entry.name) == 0) return entry;
  return source; // Keep white and darkness unchanged.
}
