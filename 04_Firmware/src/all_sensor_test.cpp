#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t MPU6050_ADDRESS = 0x68;

TwoWire sharedBus(0);    // Motor AS5600 -> Encoder_0: SDA0 IO19, SCL0 IO18 (V3 wiring)
TwoWire separateBus(1);  // Pivot AS5600 -> Encoder_1: SDA1 IO23, SCL1 IO5 (V3 wiring)

bool writeRegister(TwoWire &bus, uint8_t address, uint8_t reg, uint8_t value) {
  bus.beginTransmission(address);
  bus.write(reg);
  bus.write(value);
  return bus.endTransmission() == 0;
}

bool readBytes(TwoWire &bus, uint8_t address, uint8_t reg, uint8_t *data,
               uint8_t length) {
  bus.beginTransmission(address);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) {
    return false;
  }
  if (bus.requestFrom(address, length) != length) {
    return false;
  }
  for (uint8_t i = 0; i < length; ++i) {
    data[i] = bus.read();
  }
  return true;
}

struct AS5600Reading {
  bool ok;
  float angleDeg;
  uint8_t status;
  uint8_t agc;
  uint16_t magnitude;
};

AS5600Reading readAS5600(TwoWire &bus) {
  AS5600Reading result{};
  uint8_t data[2];

  if (!readBytes(bus, AS5600_ADDRESS, 0x0B, &result.status, 1) ||
      !readBytes(bus, AS5600_ADDRESS, 0x1A, &result.agc, 1) ||
      !readBytes(bus, AS5600_ADDRESS, 0x1B, data, 2)) {
    return result;
  }
  result.magnitude = (static_cast<uint16_t>(data[0]) << 8) | data[1];

  if (!readBytes(bus, AS5600_ADDRESS, 0x0C, data, 2)) {
    return result;
  }
  const uint16_t rawAngle =
      ((static_cast<uint16_t>(data[0]) << 8) | data[1]) & 0x0FFF;
  result.angleDeg = rawAngle * 360.0f / 4096.0f;
  result.ok = true;
  return result;
}

const char *magnetText(const AS5600Reading &reading) {
  if (!reading.ok) return "COMM_FAIL";
  if (reading.status & 0x20) return "MAGNET_OK";
  if (reading.status & 0x10) return "TOO_WEAK/FAR";
  if (reading.status & 0x08) return "TOO_STRONG/CLOSE";
  return "NO_MAGNET";
}

struct MPU6050Reading {
  bool ok;
  int16_t rawAx;
  int16_t rawAy;
  int16_t rawAz;
  float axG;
  float ayG;
  float azG;
  float gxDps;
  float gyDps;
  float gzDps;
};

MPU6050Reading readMPU6050() {
  MPU6050Reading result{};
  uint8_t data[14];
  if (!readBytes(sharedBus, MPU6050_ADDRESS, 0x3B, data, sizeof(data))) {
    return result;
  }

  auto readSignedWord = [&](uint8_t index) {
    return static_cast<int16_t>((static_cast<uint16_t>(data[index]) << 8) |
                                data[index + 1]);
  };

  result.rawAx = readSignedWord(0);
  result.rawAy = readSignedWord(2);
  result.rawAz = readSignedWord(4);
  result.axG = result.rawAx / 16384.0f;
  result.ayG = result.rawAy / 16384.0f;
  result.azG = result.rawAz / 16384.0f;
  result.gxDps = readSignedWord(8) / 131.0f;
  result.gyDps = readSignedWord(10) / 131.0f;
  result.gzDps = readSignedWord(12) / 131.0f;
  result.ok = true;
  return result;
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  sharedBus.begin(19, 18, 100000);
  separateBus.begin(23, 5, 100000);
  const bool mpuWakeOk = writeRegister(sharedBus, MPU6050_ADDRESS, 0x6B, 0x01);
  writeRegister(sharedBus, MPU6050_ADDRESS, 0x6C, 0x00);
  writeRegister(sharedBus, MPU6050_ADDRESS, 0x1C, 0x00);
  writeRegister(sharedBus, MPU6050_ADDRESS, 0x1B, 0x00);
  delay(100);

  uint8_t whoAmI = 0;
  uint8_t power1 = 0;
  uint8_t power2 = 0;
  readBytes(sharedBus, MPU6050_ADDRESS, 0x75, &whoAmI, 1);
  readBytes(sharedBus, MPU6050_ADDRESS, 0x6B, &power1, 1);
  readBytes(sharedBus, MPU6050_ADDRESS, 0x6C, &power2, 1);

  Serial.println();
  Serial.println("All-sensor dynamic test; motor output is disabled.");
  Serial.printf("MPU6050 wake: %s\n", mpuWakeOk ? "OK" : "FAIL");
  Serial.printf("MPU registers: WHO_AM_I=0x%02X PWR_MGMT_1=0x%02X PWR_MGMT_2=0x%02X\n",
                whoAmI, power1, power2);
  Serial.println(
      "PIVOT: angle/status/agc/magnitude | MOTOR: angle/status/agc/magnitude | "
      "MPU: accel[g], gyro[dps]");
}

void loop() {
  const AS5600Reading pivot = readAS5600(separateBus);
  const AS5600Reading motor = readAS5600(sharedBus);
  const MPU6050Reading imu = readMPU6050();

  Serial.printf(
      "PIVOT %.2f %s AGC=%u MAG=%u | MOTOR %.2f %s AGC=%u MAG=%u | "
      "MPU A[%.3f %.3f %.3f] RAW[%d %d %d] G[%.2f %.2f %.2f]\n",
      pivot.angleDeg, magnetText(pivot), pivot.agc, pivot.magnitude,
      motor.angleDeg, magnetText(motor), motor.agc, motor.magnitude, imu.axG,
      imu.ayG, imu.azG, imu.rawAx, imu.rawAy, imu.rawAz, imu.gxDps, imu.gyDps,
      imu.gzDps);

  delay(100);
}
