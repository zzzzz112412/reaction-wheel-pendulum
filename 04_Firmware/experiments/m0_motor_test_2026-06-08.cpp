#include <Arduino.h>
#include <SimpleFOC.h>

constexpr int M0_PWM_A = 32;
constexpr int M0_PWM_B = 33;
constexpr int M0_PWM_C = 25;
constexpr int MOTOR_ENABLE = 12;
constexpr int VIN_SENSE = 13;

constexpr int MOTOR_POLE_PAIRS = 7;
constexpr float UNDERVOLTAGE_THRESHOLD = 11.1f;
constexpr float DEFAULT_MOTOR_VOLTAGE_LIMIT = 0.8f;
constexpr float DEFAULT_TEST_VELOCITY_RAD_S = 2.0f;
constexpr unsigned long TEST_DURATION_MS = 5000;

BLDCMotor motor(MOTOR_POLE_PAIRS);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, MOTOR_ENABLE);

bool motorReady = false;
bool testRunning = false;
unsigned long testStartMs = 0;
String serialLine;
float voltageLimit = DEFAULT_MOTOR_VOLTAGE_LIMIT;
float targetVelocity = DEFAULT_TEST_VELOCITY_RAD_S;

float readVinVolts() {
  return analogReadMilliVolts(VIN_SENSE) * 8.5f / 1000.0f;
}

bool prepareMotor() {
  if (motorReady) {
    return true;
  }

  const float vin = readVinVolts();
  if (vin < UNDERVOLTAGE_THRESHOLD) {
    Serial.print("VIN too low: ");
    Serial.print(vin, 2);
    Serial.println(" V. Connect 12 V motor power before GO.");
    return false;
  }

  driver.voltage_power_supply = vin;
  driver.init();

  motor.linkDriver(&driver);
  motor.voltage_limit = voltageLimit;
  motor.velocity_limit = 8.0f;
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();
  motor.disable();

  motorReady = true;
  Serial.print("M0 motor ready. VIN=");
  Serial.print(vin, 2);
  Serial.print(" V, voltage_limit=");
  Serial.print(voltageLimit, 2);
  Serial.println(" V");
  return true;
}

void stopMotor(const char *reason) {
  if (motorReady) {
    motor.disable();
  }
  testRunning = false;
  Serial.print("M0 stopped: ");
  Serial.println(reason);
}

void startTest() {
  if (!prepareMotor()) {
    return;
  }

  motor.enable();
  testStartMs = millis();
  testRunning = true;
  Serial.print("M0 running for ");
  Serial.print(TEST_DURATION_MS / 1000);
  Serial.print(" s at ");
  Serial.print(targetVelocity, 2);
  Serial.println(" rad/s. Type STOP to stop early.");
}

void setVoltageLimit(float newLimit) {
  voltageLimit = newLimit;
  if (motorReady) {
    motor.voltage_limit = voltageLimit;
  }
  Serial.print("Voltage limit set to ");
  Serial.print(voltageLimit, 2);
  Serial.println(" V");
}

void setTargetVelocity(float newVelocity) {
  targetVelocity = newVelocity;
  Serial.print("Target velocity set to ");
  Serial.print(targetVelocity, 2);
  Serial.println(" rad/s");
}

void handleCommand(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "GO") {
    if (testRunning) {
      Serial.println("Test already running.");
    } else {
      startTest();
    }
  } else if (command == "STOP") {
    stopMotor("serial STOP");
  } else if (command == "VIN") {
    Serial.print("VIN=");
    Serial.print(readVinVolts(), 2);
    Serial.println(" V");
  } else if (command == "V1") {
    setVoltageLimit(0.8f);
  } else if (command == "V2") {
    setVoltageLimit(1.2f);
  } else if (command == "V3") {
    setVoltageLimit(1.6f);
  } else if (command == "SLOW") {
    setTargetVelocity(1.0f);
  } else if (command == "FAST") {
    setTargetVelocity(4.0f);
  } else if (command == "DIR") {
    setTargetVelocity(-targetVelocity);
  } else if (command == "STATUS") {
    Serial.print("VIN=");
    Serial.print(readVinVolts(), 2);
    Serial.print(" V, voltage_limit=");
    Serial.print(voltageLimit, 2);
    Serial.print(" V, target_velocity=");
    Serial.print(targetVelocity, 2);
    Serial.println(" rad/s");
  } else if (command.length() > 0) {
    Serial.println("Commands: GO, STOP, VIN, STATUS, V1, V2, V3, SLOW, FAST, DIR");
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      handleCommand(serialLine);
      serialLine = "";
    } else {
      serialLine += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);

  Serial.println();
  Serial.println("Project Hubless Pendulum - M0 motor smoke-free test");
  Serial.println("Motor: connect 3 phase wires to M0 A/B/C. Do NOT install flywheel yet.");
  Serial.println("Power: connect USB first. Connect 12 V motor power only after wiring check.");
  Serial.println("Serial commands: VIN, STATUS, V1, V2, V3, SLOW, FAST, DIR, GO, STOP");
  Serial.print("Current VIN=");
  Serial.print(readVinVolts(), 2);
  Serial.println(" V");
}

void loop() {
  readSerialCommands();

  if (testRunning) {
    const float vin = readVinVolts();
    if (vin < UNDERVOLTAGE_THRESHOLD) {
      stopMotor("VIN undervoltage");
      return;
    }

    motor.move(targetVelocity);

    if (millis() - testStartMs >= TEST_DURATION_MS) {
      stopMotor("5 s test complete");
    }
  }
}
