#pragma once

#include "Sensors.h"

struct PendulumState {
  bool valid = false;
  float angleDeg = 0.0f;
  float angularRateDps = 0.0f;
  float imuGxDps = 0.0f;
  float imuGyDps = 0.0f;
  float imuGzDps = 0.0f;
};

class StateEstimator {
 public:
  void update(const AS5600Sample &encoder, const MPU6050Sample &imu, float dtSeconds);
  void zeroAtCurrentAngle();
  const PendulumState &state() const { return state_; }
  float zeroOffsetDeg() const { return zeroOffsetDeg_; }

 private:
  static float wrapSignedDeg(float angleDeg);

  PendulumState state_;
  bool hasPreviousAngle_ = false;
  float previousRawAngleDeg_ = 0.0f;
  float continuousAngleDeg_ = 0.0f;
  float zeroOffsetDeg_ = 0.0f;
};
