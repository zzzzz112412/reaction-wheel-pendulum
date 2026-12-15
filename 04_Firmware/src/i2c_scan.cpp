#include <Arduino.h>
#include <Wire.h>

TwoWire sharedBus(0);
TwoWire separateBus(1);

bool readRegister(TwoWire &bus, uint8_t address, uint8_t reg, uint8_t &value) {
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

void scanBus(TwoWire &bus, const char *name, uint8_t sda, uint8_t scl) {
  Serial.printf("%s (SDA=IO%u, SCL=IO%u):", name, sda, scl);

  uint8_t count = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    bus.beginTransmission(address);
    if (bus.endTransmission() == 0) {
      Serial.printf(" 0x%02X", address);
      ++count;
    }
  }

  if (count == 0) {
    Serial.print(" no devices");
  }
  Serial.println();
}

void scanSharedAt(uint32_t clockHz) {
  sharedBus.setClock(clockHz);
  Serial.printf("Shared bus at %lu Hz:", clockHz);

  uint8_t count = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    sharedBus.beginTransmission(address);
    if (sharedBus.endTransmission() == 0) {
      Serial.printf(" 0x%02X", address);
      ++count;
    }
  }
  if (count == 0) {
    Serial.print(" no devices");
  }

  uint8_t status = 0;
  if (readRegister(sharedBus, 0x36, 0x0B, status)) {
    Serial.printf(" | AS5600 STATUS=0x%02X", status);
  } else {
    Serial.print(" | AS5600 direct read failed");
  }
  uint8_t whoAmI = 0;
  uint8_t power1 = 0;
  if (readRegister(sharedBus, 0x68, 0x75, whoAmI) &&
      readRegister(sharedBus, 0x68, 0x6B, power1)) {
    Serial.printf(" | MPU WHO=0x%02X PWR1=0x%02X", whoAmI, power1);
  } else {
    Serial.print(" | MPU register read failed");
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  sharedBus.begin(19, 18, 100000);
  separateBus.begin(23, 5, 100000);

  Serial.println();
  Serial.println("Safe two-bus I2C diagnostic; motor output is disabled.");
  Serial.println("Expected shared bus (Encoder_0, IO19/IO18): 0x36 (motor AS5600)");
  Serial.println("Expected separate bus (Encoder_1, IO23/IO5): 0x36 (pivot AS5600)");
}

void loop() {
  Serial.println("---- scan cycle ----");
  scanSharedAt(10000);
  scanSharedAt(25000);
  scanSharedAt(50000);
  scanSharedAt(100000);
  scanBus(separateBus, "Separate bus", 23, 5);
  delay(3000);
}
