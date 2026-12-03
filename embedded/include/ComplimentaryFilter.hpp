#pragma once
#include "IMU.hpp"
#include <math.h>

// Complementary filter: blends gyro and accel for angles
//   gyro:  smooth and fast, but slowly drifts (we add up small errors forever)
//   accel: never drifts (gravity always points down), but jumps on every bump
// Gyro for quick moves and lets the accel slowly pull he angle back.
struct ComplementaryFilter {
  // 0.98 = 98% gyro, 2% accel. Higher = smoother but slower to fix drift.
  // 0.98 fixes drift in about 50 loops, so a faster loop fixes it faster.
  float alpha = 0.98f;
  // Both in degrees.
  float tilt = 0;
  float pan = 0;

  // dt = seconds since the last update.
  void update(Vec3f gyro, Vec3f accel, float dt) {
    // Tilt seen by gravity alone. 57.29578 turns radians into degrees.
    float accelTilt =
        atan2f(-accel.x(), sqrtf(accel.y() * accel.y() + accel.z() * accel.z())) * 57.29578f;

    // no history yet, so start from the accel angle.
    if (!started) {
      tilt = accelTilt;
      started = true;
    } else {
      tilt = alpha * (tilt + gyro.y() * dt) + (1 - alpha) * accelTilt;
    }
    pan += gyro.z() * dt;
  }

private:
  bool started = false;
};
