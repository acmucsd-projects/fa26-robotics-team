#pragma once
#include "Vector.hpp"
#include <Arduino.h>
#include <cmath>
#include <numbers>

// Complementary filter: blends gyro, accel, encoder's angle for yaw and pitch (in degrees)
struct ComplementaryFilter {
  float pitch{};
  float yaw{};

  constexpr ComplementaryFilter(float alpha = 0.7F, float beta = 0.2F) noexcept
      : alpha_{alpha}, beta_{beta} {}

  // dt = seconds since the last update.
  constexpr void update(Vec3f gyro, Vec3f accel, float encoderYaw, float encoderPitch,
                        float dt) noexcept {
    // Pitch seen by gravity, used radians because atan2f needs that
    float accelPitch{std::atan2f(-accel.x(), std::sqrtf(sq(accel.y()) + sq(accel.z()))) *
                     (180.0F * std::numbers::inv_pi_v<float>)};

    // no history yet, so start from the accel angle.
    if (!started_) {
      pitch = (beta_ * accelPitch) + ((1 - beta_) * encoderPitch);
      yaw = encoderYaw;
      started_ = true;
    } else {
      pitch = (alpha_ * (pitch + (gyro.y() * dt))) + (beta_ * encoderPitch) +
              ((1 - alpha_ - beta_) * accelPitch);
      yaw = (alpha_ * (yaw + (gyro.z() * dt))) + ((1 - alpha_) * encoderYaw);
    }
  }

private:
  const float alpha_; // Weight of gyro integration
  const float beta_;  // Weight of encoder's value
  bool started_ = false;
};
