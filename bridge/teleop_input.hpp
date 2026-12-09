#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace r1d {

struct TeleopAxes {
  float lx = 0.f;
  float rx = 0.f;
  float ry = 0.f;
  float trigger = 0.f;
  float ly = 0.f;
};

inline bool decodeWirelessRemote(const std::array<std::uint8_t, 40>& raw,
                                 TeleopAxes& axes) {
  if (raw[0] != 0x55 || raw[1] != 0x51) return false;

  std::memcpy(&axes.lx, raw.data() + 4, sizeof(float));
  std::memcpy(&axes.rx, raw.data() + 8, sizeof(float));
  std::memcpy(&axes.ry, raw.data() + 12, sizeof(float));
  std::memcpy(&axes.trigger, raw.data() + 16, sizeof(float));
  std::memcpy(&axes.ly, raw.data() + 20, sizeof(float));

  const std::array<float, 5> values{
      axes.lx, axes.rx, axes.ry, axes.trigger, axes.ly};
  for (float value : values) {
    if (!std::isfinite(value) || std::abs(value) > 1.05f) return false;
  }
  return true;
}

inline bool requestsChassisTeleop(const TeleopAxes& axes) {
  constexpr float kTakeoverDeadband = 0.10f;
  return std::abs(axes.ly) >= kTakeoverDeadband ||
         std::abs(axes.rx) >= kTakeoverDeadband;
}

inline bool chassisSticksCentered(const TeleopAxes& axes) {
  constexpr float kReleaseDeadband = 0.06f;
  return std::abs(axes.ly) <= kReleaseDeadband &&
         std::abs(axes.rx) <= kReleaseDeadband;
}

}  // namespace r1d
