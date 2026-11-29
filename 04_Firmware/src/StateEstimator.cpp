#include "StateEstimator.h"

#include "Config.h"

float StateEstimator::wrapSignedDeg(float angleDeg) {
  while (angleDeg > 180.0f) {
    angleDeg -= 360.0f;
  }
  while (angleDeg <= -180.0f) {
    angleDeg += 360.0f;
  }
  return angleDeg;
}

void StateEstimator::update(const AS5600Sample &encoder, const MPU6050Sample &imu,
                            float dtSeconds) {
  state_.imuGxDps = imu.gxDps;
  state_.imuGyDps = imu.gyDps;
  state_.imuGzDps = imu.gzDps;
  state_.valid = encoder.communicationOk && encoder.magnetDetected && imu.communicationOk;

  if (!encoder.communicationOk || dtSeconds <= 0.0f) {
    return;
  }

  if (!hasPreviousAngle_) {
    previousRawAngleDeg_ = encoder.angleDeg;
    continuousAngleDeg_ = encoder.angleDeg;
    hasPreviousAngle_ = true;
    state_.angleDeg = wrapSignedDeg(continuousAngleDeg_ - zeroOffsetDeg_);
    return;
  }

  const float deltaDeg = wrapSignedDeg(encoder.angleDeg - previousRawAngleDeg_);
  previousRawAngleDeg_ = encoder.angleDeg;
  continuousAngleDeg_ += deltaDeg;

  const float measuredRateDps = deltaDeg / dtSeconds;
  state_.angularRateDps +=
      Config::RATE_FILTER_ALPHA * (measuredRateDps - state_.angularRateDps);
  state_.angleDeg = wrapSignedDeg(continuousAngleDeg_ - zeroOffsetDeg_);
}

void StateEstimator::zeroAtCurrentAngle() {
  zeroOffsetDeg_ = continuousAngleDeg_;
  state_.angleDeg = 0.0f;
}
