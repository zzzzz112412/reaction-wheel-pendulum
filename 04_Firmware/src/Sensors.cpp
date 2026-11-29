#include "Sensors.h"

#include <math.h>

namespace {

constexpr uint8_t AS5600_STATUS = 0x0B;
constexpr uint8_t AS5600_RAW_ANGLE_HIGH = 0x0C;
constexpr uint8_t AS5600_AGC = 0x1A;
constexpr uint8_t AS5600_MAGNITUDE_HIGH = 0x1B;

constexpr uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;

}  // namespace

void AS5600Sensor::begin(int sdaPin, int sclPin, uint32_t clockHz) {
  bus_.begin(sdaPin, sclPin);
  bus_.setClock(clockHz);
}

bool AS5600Sensor::probe() {
  bus_.beginTransmission(0x36);
  return bus_.endTransmission() == 0;
}

bool AS5600Sensor::read8(uint8_t reg, uint8_t &value) {
  bus_.beginTransmission(0x36);
  bus_.write(reg);
  if (bus_.endTransmission(false) != 0 ||
      bus_.requestFrom(static_cast<uint8_t>(0x36), static_cast<uint8_t>(1)) != 1) {
    return false;
  }
  value = bus_.read();
  return true;
}

bool AS5600Sensor::read12(uint8_t reg, uint16_t &value) {
  bus_.beginTransmission(0x36);
  bus_.write(reg);
  if (bus_.endTransmission(false) != 0 ||
      bus_.requestFrom(static_cast<uint8_t>(0x36), static_cast<uint8_t>(2)) != 2) {
    return false;
  }
  value = ((static_cast<uint16_t>(bus_.read()) << 8) | bus_.read()) & 0x0FFF;
  return true;
}

AS5600Sample AS5600Sensor::read() {
  AS5600Sample sample;
  uint8_t status = 0;
  sample.communicationOk =
      read12(AS5600_RAW_ANGLE_HIGH, sample.rawAngle) &&
      read12(AS5600_MAGNITUDE_HIGH, sample.magnitude) &&
      read8(AS5600_AGC, sample.agc) && read8(AS5600_STATUS, status);

  if (!sample.communicationOk) {
    return sample;
  }

  sample.angleDeg = sample.rawAngle * 360.0f / 4096.0f;
  sample.magnetDetected = (status & 0x20) != 0;
  sample.magnetTooWeak = (status & 0x10) != 0;
  sample.magnetTooStrong = (status & 0x08) != 0;
  return sample;
}

void MPU6050Sensor::begin(int sdaPin, int sclPin, uint32_t clockHz) {
  bus_.begin(sdaPin, sclPin);
  bus_.setClock(clockHz);
}

bool MPU6050Sensor::probe() {
  bus_.beginTransmission(0x68);
  return bus_.endTransmission() == 0;
}

bool MPU6050Sensor::wake() {
  bus_.beginTransmission(0x68);
  bus_.write(MPU6050_PWR_MGMT_1);
  bus_.write(0x00);
  return bus_.endTransmission() == 0;
}

int16_t MPU6050Sensor::readInt16() {
  return static_cast<int16_t>((static_cast<uint16_t>(bus_.read()) << 8) | bus_.read());
}

bool MPU6050Sensor::readRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx,
                            int16_t &gy, int16_t &gz) {
  bus_.beginTransmission(0x68);
  bus_.write(MPU6050_ACCEL_XOUT_H);
  if (bus_.endTransmission(false) != 0 ||
      bus_.requestFrom(static_cast<uint8_t>(0x68), static_cast<uint8_t>(14)) != 14) {
    return false;
  }

  ax = readInt16();
  ay = readInt16();
  az = readInt16();
  readInt16();  // Temperature is not used yet.
  gx = readInt16();
  gy = readInt16();
  gz = readInt16();
  return true;
}

MPU6050Sample MPU6050Sensor::read() {
  MPU6050Sample sample;
  int16_t ax = 0;
  int16_t ay = 0;
  int16_t az = 0;
  int16_t gx = 0;
  int16_t gy = 0;
  int16_t gz = 0;
  sample.communicationOk = readRaw(ax, ay, az, gx, gy, gz);
  if (!sample.communicationOk) {
    return sample;
  }

  sample.axG = ax / 16384.0f;
  sample.ayG = ay / 16384.0f;
  sample.azG = az / 16384.0f;
  sample.gxDps = gx / 131.0f - gxBiasDps_;
  sample.gyDps = gy / 131.0f - gyBiasDps_;
  sample.gzDps = gz / 131.0f - gzBiasDps_;
  sample.accelRollDeg = atan2f(sample.ayG, sample.azG) * 180.0f / PI;
  sample.accelPitchDeg =
      atan2f(-sample.axG, sqrtf(sample.ayG * sample.ayG + sample.azG * sample.azG)) *
      180.0f / PI;
  return sample;
}

bool MPU6050Sensor::calibrateGyro(uint16_t sampleCount, uint16_t delayMs) {
  float gxSum = 0.0f;
  float gySum = 0.0f;
  float gzSum = 0.0f;
  uint16_t validSamples = 0;

  gxBiasDps_ = 0.0f;
  gyBiasDps_ = 0.0f;
  gzBiasDps_ = 0.0f;

  for (uint16_t i = 0; i < sampleCount; ++i) {
    int16_t ax = 0;
    int16_t ay = 0;
    int16_t az = 0;
    int16_t gx = 0;
    int16_t gy = 0;
    int16_t gz = 0;
    if (readRaw(ax, ay, az, gx, gy, gz)) {
      gxSum += gx / 131.0f;
      gySum += gy / 131.0f;
      gzSum += gz / 131.0f;
      ++validSamples;
    }
    delay(delayMs);
  }

  if (validSamples < sampleCount * 0.9f) {
    return false;
  }

  gxBiasDps_ = gxSum / validSamples;
  gyBiasDps_ = gySum / validSamples;
  gzBiasDps_ = gzSum / validSamples;
  return true;
}
