#include "ComplementaryFilter.hpp"
#include <math.h>
#include <numbers>

ComplementaryFilter::ComplementaryFilter(float alpha, float beta): alpha_{alpha}, beta_{beta} {}

void ComplementaryFilter::update(Vec3f gyro, Vec3f accel, float encoderPan, float encoderTilt, float dt) {
  // Tilt seen by gravity alone. 57.29578 turns radians into degrees.
  float accelTilt = atan2f(-accel.x(), sqrtf(accel.y() * accel.y() + accel.z() * accel.z())) *
                    (180.0F * std::numbers::inv_pi_v<float>);

  // no history yet, so start from the accel angle.
  if (!started_) {
    tilt = (beta_ * accelTilt) + ((1 - beta_) * encoderTilt);
    pan = encoderPan;
    started_ = true;
  } else {
    tilt = (alpha_ * (tilt + (gyro.y() * dt))) + (beta_ * encoderTilt) +
           ((1 - alpha_ - beta_) * accelTilt);
    pan = (alpha_ * (pan + (gyro.z() * dt))) + ((1 - alpha_) * encoderPan);
  }
}
