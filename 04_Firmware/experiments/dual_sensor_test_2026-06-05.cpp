#include <Arduino.h>
#include <Wire.h>
#include <math.h>

constexpr uint8_t AS5600_SDA_PIN = 23;
constexpr uint8_t AS5600_SCL_PIN = 5;
constexpr uint8_t MPU6050_SDA_PIN = 4;
constexpr uint8_t MPU6050_SCL_PIN = 15;

constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t AS5600_STATUS = 0x0B;
constexpr uint8_t AS5600_RAW_ANGLE_HIGH = 0x0C;
constexpr uint8_t AS5600_AGC = 0x1A;
constexpr uint8_t AS5600_MAGNITUDE_HIGH = 0x1B;

constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU6050_ACCEL_XOUT_H = 0x3B;

TwoWire AS5600Bus = TwoWire(0);
TwoWire IMUBus = TwoWire(1);

bool writeRegister(TwoWire &bus, uint8_t address, uint8_t reg, uint8_t value) {
  bus.beginTransmission(address);
  bus.write(reg);
  bus.write(value);
  return bus.endTransmission() == 0;
}

bool readRegister8(TwoWire &bus, uint8_t address, uint8_t reg, uint8_t &value) {
  bus.beginTransmission(address);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) {
    return false;
  }

  if (bus.requestFrom(address, static_cast<uint8_t>(1)) != 1) {
    return false;
  }

  value = bus.read();
  return true;
}

bool readRegister12(TwoWire &bus, uint8_t address, uint8_t highReg, uint16_t &value) {
  bus.beginTransmission(address);
  bus.write(highReg);
  if (bus.endTransmission(false) != 0) {
    return false;
  }

  if (bus.requestFrom(address, static_cast<uint8_t>(2)) != 2) {
    return false;
  }

  const uint8_t highByte = bus.read();
  const uint8_t lowByte = bus.read();
  value = ((static_cast<uint16_t>(highByte) << 8) | lowByte) & 0x0FFF;
  return true;
}

bool readAS5600(uint16_t &rawAngle, uint16_t &magnitude, uint8_t &agc, uint8_t &status) {
  return readRegister12(AS5600Bus, AS5600_ADDRESS, AS5600_RAW_ANGLE_HIGH, rawAngle) &&
         readRegister12(AS5600Bus, AS5600_ADDRESS, AS5600_MAGNITUDE_HIGH, magnitude) &&
         readRegister8(AS5600Bus, AS5600_ADDRESS, AS5600_AGC, agc) &&
         readRegister8(AS5600Bus, AS5600_ADDRESS, AS5600_STATUS, status);
}

int16_t readInt16(TwoWire &bus) {
  const uint8_t highByte = bus.read();
  const uint8_t lowByte = bus.read();
  return static_cast<int16_t>((static_cast<uint16_t>(highByte) << 8) | lowByte);
}

bool readMpu6050Raw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &temp,
                    int16_t &gx, int16_t &gy, int16_t &gz) {
  IMUBus.beginTransmission(MPU6050_ADDRESS);
  IMUBus.write(MPU6050_ACCEL_XOUT_H);
  if (IMUBus.endTransmission(false) != 0) {
    return false;
  }

  if (IMUBus.requestFrom(MPU6050_ADDRESS, static_cast<uint8_t>(14)) != 14) {
    return false;
  }

  ax = readInt16(IMUBus);
  ay = readInt16(IMUBus);
  az = readInt16(IMUBus);
  temp = readInt16(IMUBus);
  gx = readInt16(IMUBus);
  gy = readInt16(IMUBus);
  gz = readInt16(IMUBus);
  return true;
}

bool probe(TwoWire &bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

void printAS5600Status(uint8_t status) {
  if (status & 0x20) {
    Serial.print("MD");
  } else if (status & 0x10) {
    Serial.print("ML-too-far");
  } else if (status & 0x08) {
    Serial.print("MH-too-close");
  } else {
    Serial.print("no-magnet");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("Project_Hubless_Pendulum dual sensor test");
  Serial.println("AS5600: SDA=IO23, SCL=IO5, address=0x36");
  Serial.println("MPU6050: SDA=IO4, SCL=IO15, address=0x68");

  AS5600Bus.begin(AS5600_SDA_PIN, AS5600_SCL_PIN);
  AS5600Bus.setClock(100000);
  IMUBus.begin(MPU6050_SDA_PIN, MPU6050_SCL_PIN);
  IMUBus.setClock(100000);

  Serial.print("AS5600 probe: ");
  Serial.println(probe(AS5600Bus, AS5600_ADDRESS) ? "OK" : "FAILED");
  Serial.print("MPU6050 probe: ");
  Serial.println(probe(IMUBus, MPU6050_ADDRESS) ? "OK" : "FAILED");

  if (writeRegister(IMUBus, MPU6050_ADDRESS, MPU6050_PWR_MGMT_1, 0x00)) {
    Serial.println("MPU6050 wake OK");
  } else {
    Serial.println("MPU6050 wake FAILED");
  }
}

void loop() {
  uint16_t rawAngle = 0;
  uint16_t magnitude = 0;
  uint8_t agc = 0;
  uint8_t status = 0;
  int16_t axRaw = 0;
  int16_t ayRaw = 0;
  int16_t azRaw = 0;
  int16_t tempRaw = 0;
  int16_t gxRaw = 0;
  int16_t gyRaw = 0;
  int16_t gzRaw = 0;

  const bool as5600Ok = readAS5600(rawAngle, magnitude, agc, status);
  const bool imuOk = readMpu6050Raw(axRaw, ayRaw, azRaw, tempRaw, gxRaw, gyRaw, gzRaw);

  if (as5600Ok) {
    const float angleDeg = rawAngle * 360.0f / 4096.0f;
    Serial.print("AS5600 angle=");
    Serial.print(angleDeg, 2);
    Serial.print(" raw=");
    Serial.print(rawAngle);
    Serial.print(" mag=");
    Serial.print(magnitude);
    Serial.print(" agc=");
    Serial.print(agc);
    Serial.print(" status=");
    printAS5600Status(status);
  } else {
    Serial.print("AS5600 read failed");
  }

  Serial.print(" | ");

  if (imuOk) {
    const float ax = axRaw / 16384.0f;
    const float ay = ayRaw / 16384.0f;
    const float az = azRaw / 16384.0f;
    const float gx = gxRaw / 131.0f;
    const float gy = gyRaw / 131.0f;
    const float gz = gzRaw / 131.0f;
    const float rollDeg = atan2f(ay, az) * 180.0f / PI;
    const float pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;

    Serial.print("MPU pitch=");
    Serial.print(pitchDeg, 2);
    Serial.print(" roll=");
    Serial.print(rollDeg, 2);
    Serial.print(" accel=");
    Serial.print(ax, 2);
    Serial.print(",");
    Serial.print(ay, 2);
    Serial.print(",");
    Serial.print(az, 2);
    Serial.print(" gyro=");
    Serial.print(gx, 1);
    Serial.print(",");
    Serial.print(gy, 1);
    Serial.print(",");
    Serial.print(gz, 1);
  } else {
    Serial.print("MPU6050 read failed");
  }

  Serial.println();

  delay(200);
}
