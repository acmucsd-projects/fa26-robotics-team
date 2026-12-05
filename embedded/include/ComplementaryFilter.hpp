#pragma once
#include <math.h>
#include "Vector.hpp"
#include <numbers>

// Complementary filter: blends gyro, accel, encoder's angle for angles
struct ComplementaryFilter {
  // Both in degrees.
  float tilt = 0.0F;
  float pan = 0.0F;

  ComplementaryFilter(float alpha = 0.8F, float beta = 0.1F);

  // dt = seconds since the last update.
  void update(Vec3f gyro, Vec3f accel, float encoderPan, float encoderTilt, float dt);

private:
  const float alpha_; // Weight of gyro integration
  const float beta_;  // Weight of encoder's value
  bool started_ = false;
};
