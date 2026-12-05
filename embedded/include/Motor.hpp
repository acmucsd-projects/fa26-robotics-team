#pragma once
#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstdint>

constexpr uint8_t SERVO1{1};
constexpr uint8_t SERVO2{2};

template <std::floating_point T> constexpr T invLerp(T a, T b, T v) noexcept {
  if (a == b) {
    return T{0};
  }
  return (v - a) / (b - a);
}

template <std::floating_point T>
constexpr T mapClamped(T inMin, T inMax, T outMin, T outMax, T v) noexcept {
  return std::lerp(outMin, outMax, std::clamp(invLerp(inMin, inMax, v), T{0}, T{1}));
}

constexpr short sround(float v) noexcept {
  return static_cast<short>(v >= 0.0F ? v + 0.5F : v - 0.5F);
}

// Maps [-angleLimit, angleLimit] -> [minPos, maxPos] linearly.
class AngleMapper {
  float angleLimit_;
  short minPos_;
  short maxPos_;

public:
  constexpr AngleMapper(float angleLimit, short minPos, short maxPos) noexcept
      : angleLimit_{angleLimit}, minPos_{minPos}, maxPos_{maxPos} {}

  [[nodiscard]] constexpr float toAngle(short pos) const noexcept {
    return mapClamped<float>(minPos_, maxPos_, -angleLimit_, angleLimit_, pos);
  }

  [[nodiscard]] constexpr short toPos(float angle) const noexcept {
    return sround(mapClamped<float>(-angleLimit_, angleLimit_, minPos_, maxPos_, angle));
  }
};

// Servo 1 (yaw/pan): -90 to 90 degrees
inline constexpr AngleMapper MAPPER1{90.0F, 978, 3024};

// Servo 2 (pitch/tilt): -45 to 45 degrees
inline constexpr AngleMapper MAPPER2{45.0F, 1925, 2949};

[[nodiscard]] int movePos(float yaw, float pitch);
[[nodiscard]] int motorsBegin();
