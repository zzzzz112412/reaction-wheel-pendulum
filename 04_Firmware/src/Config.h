#pragma once

#include <Arduino.h>

namespace Config {

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t I2C_CLOCK_HZ = 100000;

constexpr uint8_t AS5600_SDA_PIN = 23;
constexpr uint8_t AS5600_SCL_PIN = 5;
constexpr uint8_t AS5600_ADDRESS = 0x36;

constexpr uint8_t MPU6050_SDA_PIN = 4;
constexpr uint8_t MPU6050_SCL_PIN = 15;
constexpr uint8_t MPU6050_ADDRESS = 0x68;

constexpr uint32_t SENSOR_PERIOD_US = 5000;   // 200 Hz
constexpr uint32_t TELEMETRY_PERIOD_MS = 50;  // 20 Hz
constexpr float RATE_FILTER_ALPHA = 0.18f;

}  // namespace Config
