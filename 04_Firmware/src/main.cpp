#include <Arduino.h>
#include <Wire.h>

#include "Config.h"
#include "Sensors.h"
#include "StateEstimator.h"

enum class SystemMode {
  WAITING_FOR_SENSORS,
  READY,
  FAULT,
};

TwoWire encoderBus(0);
TwoWire imuBus(1);
AS5600Sensor encoder(encoderBus);
MPU6050Sensor imu(imuBus);
StateEstimator estimator;

AS5600Sample encoderSample;
MPU6050Sample imuSample;
SystemMode mode = SystemMode::WAITING_FOR_SENSORS;

bool streamEnabled = true;
String commandLine;
uint32_t previousSensorUs = 0;
uint32_t previousTelemetryMs = 0;

const char *modeName(SystemMode value) {
  switch (value) {
    case SystemMode::READY:
      return "READY";
    case SystemMode::FAULT:
      return "FAULT";
    default:
      return "WAITING";
  }
}

const char *magnetStatus() {
  if (!encoderSample.communicationOk) {
    return "COMM_FAIL";
  }
  if (encoderSample.magnetDetected) {
    return "MD_OK";
  }
  if (encoderSample.magnetTooWeak) {
    return "ML_TOO_FAR";
  }
  if (encoderSample.magnetTooStrong) {
    return "MH_TOO_CLOSE";
  }
  return "NO_MAGNET";
}

void updateMode() {
  if (!encoderSample.communicationOk || !imuSample.communicationOk) {
    mode = SystemMode::FAULT;
  } else if (!encoderSample.magnetDetected) {
    mode = SystemMode::WAITING_FOR_SENSORS;
  } else {
    mode = SystemMode::READY;
  }
}

void sampleSensors() {
  const uint32_t nowUs = micros();
  if (nowUs - previousSensorUs < Config::SENSOR_PERIOD_US) {
    return;
  }

  float dtSeconds = (nowUs - previousSensorUs) / 1000000.0f;
  if (previousSensorUs == 0 || dtSeconds > 0.1f) {
    dtSeconds = Config::SENSOR_PERIOD_US / 1000000.0f;
  }
  previousSensorUs = nowUs;

  encoderSample = encoder.read();
  imuSample = imu.read();
  estimator.update(encoderSample, imuSample, dtSeconds);
  updateMode();
}

void printStatus() {
  const PendulumState &state = estimator.state();
  Serial.print("mode=");
  Serial.print(modeName(mode));
  Serial.print(" as5600=");
  Serial.print(encoderSample.communicationOk ? "OK" : "FAIL");
  Serial.print(" magnet=");
  Serial.print(magnetStatus());
  Serial.print(" mpu6050=");
  Serial.print(imuSample.communicationOk ? "OK" : "FAIL");
  Serial.print(" zero=");
  Serial.print(estimator.zeroOffsetDeg(), 2);
  Serial.print(" angle=");
  Serial.print(state.angleDeg, 2);
  Serial.print(" rate=");
  Serial.print(state.angularRateDps, 2);
  Serial.println(" dps");
}

void printTelemetry() {
  if (!streamEnabled || millis() - previousTelemetryMs < Config::TELEMETRY_PERIOD_MS) {
    return;
  }
  previousTelemetryMs = millis();

  const PendulumState &state = estimator.state();
  Serial.print("DATA,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(modeName(mode));
  Serial.print(",");
  Serial.print(state.angleDeg, 3);
  Serial.print(",");
  Serial.print(state.angularRateDps, 3);
  Serial.print(",");
  Serial.print(imuSample.gxDps, 3);
  Serial.print(",");
  Serial.print(imuSample.gyDps, 3);
  Serial.print(",");
  Serial.print(imuSample.gzDps, 3);
  Serial.print(",");
  Serial.print(encoderSample.magnitude);
  Serial.print(",");
  Serial.print(encoderSample.agc);
  Serial.print(",");
  Serial.println(magnetStatus());
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  HELP        show this list");
  Serial.println("  STATUS      print current sensor and state status");
  Serial.println("  ZERO        set current AS5600 angle as pendulum zero");
  Serial.println("  CAL_GYRO    calibrate MPU6050 while completely still");
  Serial.println("  STREAM ON   enable 20 Hz CSV telemetry");
  Serial.println("  STREAM OFF  disable telemetry");
  Serial.println("Motor output is intentionally disabled in this firmware.");
}

void handleCommand(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "HELP") {
    printHelp();
  } else if (command == "STATUS") {
    printStatus();
  } else if (command == "ZERO") {
    if (encoderSample.communicationOk && encoderSample.magnetDetected) {
      estimator.zeroAtCurrentAngle();
      Serial.println("Pendulum zero set.");
    } else {
      Serial.println("ZERO rejected: AS5600 magnet is not valid.");
    }
  } else if (command == "CAL_GYRO") {
    Serial.println("Keep MPU6050 completely still. Calibrating for about 2 seconds...");
    const bool ok = imu.calibrateGyro(400, 5);
    Serial.println(ok ? "Gyro calibration complete." : "Gyro calibration failed.");
  } else if (command == "STREAM ON") {
    streamEnabled = true;
    Serial.println("Telemetry enabled.");
  } else if (command == "STREAM OFF") {
    streamEnabled = false;
    Serial.println("Telemetry disabled.");
  } else if (command.length() > 0) {
    Serial.println("Unknown command. Type HELP.");
  }
}

void readCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (commandLine.length() > 0) {
        handleCommand(commandLine);
        commandLine = "";
      }
    } else {
      commandLine += c;
    }
  }
}

void setup() {
  Serial.begin(Config::SERIAL_BAUD);
  delay(1000);

  encoder.begin(Config::AS5600_SDA_PIN, Config::AS5600_SCL_PIN, Config::I2C_CLOCK_HZ);
  imu.begin(Config::MPU6050_SDA_PIN, Config::MPU6050_SCL_PIN, Config::I2C_CLOCK_HZ);

  Serial.println();
  Serial.println("Project Hubless Pendulum - sensing and state-estimation firmware");
  Serial.println("Motor output: DISABLED");
  Serial.print("AS5600 probe: ");
  Serial.println(encoder.probe() ? "OK" : "FAILED");
  Serial.print("MPU6050 probe: ");
  Serial.println(imu.probe() ? "OK" : "FAILED");
  Serial.print("MPU6050 wake: ");
  Serial.println(imu.wake() ? "OK" : "FAILED");
  printHelp();
  Serial.println("CSV: DATA,time_ms,mode,angle_deg,rate_dps,gx,gy,gz,magnitude,agc,magnet");
}

void loop() {
  readCommands();
  sampleSensors();
  printTelemetry();
}
