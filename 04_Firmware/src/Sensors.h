#pragma once

#include <Arduino.h>
#include <Wire.h>

struct AS5600Sample {
  bool communicationOk = false;
  bool magnetDetected = false;
  bool magnetTooWeak = false;
  bool magnetTooStrong = false;
  uint16_t rawAngle = 0;
  uint16_t magnitude = 0;
  uint8_t agc = 0;
  float angleDeg = 0.0f;
};

struct MPU6050Sample {
  bool communicationOk = false;
  float axG = 0.0f;
  float ayG = 0.0f;
  float azG = 0.0f;
  float gxDps = 0.0f;
  float gyDps = 0.0f;
  float gzDps = 0.0f;
  float accelPitchDeg = 0.0f;
  float accelRollDeg = 0.0f;
};

class AS5600Sensor {
 public:
  explicit AS5600Sensor(TwoWire &bus) : bus_(bus) {}

  void begin(int sdaPin, int sclPin, uint32_t clockHz);
  bool probe();
  AS5600Sample read();

 private:
  bool read8(uint8_t reg, uint8_t &value);
  bool read12(uint8_t reg, uint16_t &value);

  TwoWire &bus_;
};

class MPU6050Sensor {
 public:
  explicit MPU6050Sensor(TwoWire &bus) : bus_(bus) {}

  void begin(int sdaPin, int sclPin, uint32_t clockHz);
  bool probe();
  bool wake();
  MPU6050Sample read();
  bool calibrateGyro(uint16_t sampleCount, uint16_t delayMs);

 private:
  bool readRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy,
               int16_t &gz);
  int16_t readInt16();

  TwoWire &bus_;
  float gxBiasDps_ = 0.0f;
  float gyBiasDps_ = 0.0f;
  float gzBiasDps_ = 0.0f;
};
