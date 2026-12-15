#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>

namespace Hardware {
constexpr int kMotorPwmA = 32;
constexpr int kMotorPwmB = 33;
constexpr int kMotorPwmC = 25;
constexpr int kMotorEnable = 12;
constexpr int kMotorPolePairs = 7;

// V3 wiring (01_Docs/Wiring_Guide.md): same as the official DengFOC pendulum.
constexpr int kSharedSda = 19;  // Motor AS5600 -> Encoder_0 (SDA0)
constexpr int kSharedScl = 18;  // SCL0
constexpr int kPivotSda = 23;   // Pivot AS5600 -> Encoder_1 (SDA1)
constexpr int kPivotScl = 5;    // SCL1
constexpr uint8_t kAs5600Address = 0x36;
}  // namespace Hardware

namespace Limits {
constexpr float kSupplyVoltage = 24.0f;  // 24 V 4 A supply (Wiring_Guide 2.1); limits below unchanged
constexpr float kBalanceVoltageLimit = 2.5f;
constexpr float kMotorVoltageLimit = 6.0f;
constexpr float kAlignVoltage = 1.5f;
constexpr float kArmAngleDeg = 8.0f;
constexpr float kArmRateDps = 35.0f;
constexpr float kTripAngleDeg = 25.0f;
constexpr float kTripRateDps = 550.0f;
constexpr float kArmWheelSpeedRadS = 12.0f;
constexpr float kTripWheelSpeedRadS = 90.0f;
constexpr float kKickMaxPivotTravelDeg = 12.0f;
constexpr float kKickMaxWheelSpeedRadS = 35.0f;
constexpr uint32_t kControlPeriodUs = 5000;    // 200 Hz outer loop
constexpr uint32_t kTelemetryPeriodMs = 100;  // 10 Hz
constexpr uint32_t kSensorTimeoutMs = 50;
}  // namespace Limits

enum class Mode { SAFE, FOC_READY, ARMED, FAULT };

TwoWire sharedBus(0);
TwoWire pivotBus(1);
MagneticSensorI2C motorSensor(AS5600_I2C);
BLDCMotor motor(Hardware::kMotorPolePairs);
BLDCDriver3PWM driver(Hardware::kMotorPwmA, Hardware::kMotorPwmB,
                      Hardware::kMotorPwmC, Hardware::kMotorEnable);

Mode mode = Mode::SAFE;
String faultReason = "none";
String serialLine;

bool focReady = false;
bool pivotZeroValid = false;
bool pivotValid = false;
float pivotZeroDeg = 0.0f;
float pivotRawDeg = 0.0f;
float pendulumAngleDeg = 0.0f;
float pendulumRateDps = 0.0f;
float wheelSpeedRadS = 0.0f;
float voltageCommand = 0.0f;
float kickVoltage = 2.5f;
uint32_t kickDurationMs = 300;

// Conservative starting values. Tune on the real mechanism.
float gainAngle = 0.040f;      // V/deg
float gainRate = 0.0030f;      // V/(deg/s)
float gainWheel = 0.0040f;     // V/(rad/s), wheel desaturation damping
float controlSign = 1.0f;

uint32_t previousControlUs = 0;
uint32_t previousTelemetryMs = 0;
uint32_t lastValidSensorMs = 0;

float clampFloat(float value, float low, float high) {
  return value < low ? low : (value > high ? high : value);
}

float wrapSignedDeg(float angleDeg) {
  while (angleDeg > 180.0f) angleDeg -= 360.0f;
  while (angleDeg <= -180.0f) angleDeg += 360.0f;
  return angleDeg;
}

const char* modeName() {
  switch (mode) {
    case Mode::FOC_READY: return "FOC_READY";
    case Mode::ARMED: return "ARMED";
    case Mode::FAULT: return "FAULT";
    default: return "SAFE";
  }
}

bool readBytes(TwoWire& bus, uint8_t address, uint8_t reg, uint8_t* data,
               uint8_t length) {
  bus.beginTransmission(address);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) return false;
  if (bus.requestFrom(address, length) != length) return false;
  for (uint8_t i = 0; i < length; ++i) data[i] = bus.read();
  return true;
}

bool probeAddress(TwoWire& bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

bool readPivot(float& angleDeg) {
  uint8_t status = 0;
  uint8_t data[2] = {};
  if (!readBytes(pivotBus, Hardware::kAs5600Address, 0x0B, &status, 1) ||
      !readBytes(pivotBus, Hardware::kAs5600Address, 0x0C, data, 2)) {
    return false;
  }
  if ((status & 0x20) == 0) return false;
  const uint16_t raw =
      ((static_cast<uint16_t>(data[0]) << 8) | data[1]) & 0x0FFF;
  angleDeg = raw * 360.0f / 4096.0f;
  return true;
}

bool readMotorEncoder(float& angleDeg) {
  uint8_t status = 0;
  uint8_t data[2] = {};
  if (!readBytes(sharedBus, Hardware::kAs5600Address, 0x0B, &status, 1) ||
      !readBytes(sharedBus, Hardware::kAs5600Address, 0x0C, data, 2)) {
    return false;
  }
  if ((status & 0x20) == 0) return false;
  const uint16_t raw =
      ((static_cast<uint16_t>(data[0]) << 8) | data[1]) & 0x0FFF;
  angleDeg = raw * 360.0f / 4096.0f;
  return true;
}

void disableOutput() {
  voltageCommand = 0.0f;
  if (focReady) {
    motor.move(0.0f);
    motor.disable();
  } else {
    digitalWrite(Hardware::kMotorEnable, LOW);
  }
}

void stopTo(Mode nextMode, const String& reason) {
  disableOutput();
  mode = nextMode;
  faultReason = reason;
  Serial.print(nextMode == Mode::FAULT ? "FAULT: " : "STOP: ");
  Serial.println(reason);
}

void trip(const String& reason) { stopTo(Mode::FAULT, reason); }

void sampleOuterLoop(float dt) {
  float newPivotDeg = 0.0f;
  pivotValid = readPivot(newPivotDeg);
  if (!pivotValid) return;

  const float deltaDeg = wrapSignedDeg(newPivotDeg - pivotRawDeg);
  pivotRawDeg = newPivotDeg;
  pendulumAngleDeg =
      pivotZeroValid ? wrapSignedDeg(pivotRawDeg - pivotZeroDeg) : 0.0f;

  const float encoderRateDps = deltaDeg / dt;
  // Gyro-free rate estimate. The low-pass filter suppresses AS5600 quantization
  // noise while preserving enough response for the near-upright controller.
  pendulumRateDps += 0.22f * (encoderRateDps - pendulumRateDps);
  wheelSpeedRadS = motor.shaft_velocity;
  lastValidSensorMs = millis();
}

void updateBalanceControl() {
  if (mode != Mode::ARMED) return;
  if (!pivotValid || millis() - lastValidSensorMs > Limits::kSensorTimeoutMs) {
    trip("pivot AS5600 timeout");
    return;
  }
  if (motorSensor.currWireError != 0) {
    trip("motor AS5600 I2C error");
    return;
  }
  if (fabsf(pendulumAngleDeg) > Limits::kTripAngleDeg) {
    trip("pendulum angle limit");
    return;
  }
  if (fabsf(pendulumRateDps) > Limits::kTripRateDps) {
    trip("pendulum rate limit");
    return;
  }
  if (fabsf(wheelSpeedRadS) > Limits::kTripWheelSpeedRadS) {
    trip("reaction wheel speed limit");
    return;
  }

  const float feedback = gainAngle * pendulumAngleDeg +
                         gainRate * pendulumRateDps +
                         gainWheel * wheelSpeedRadS;
  voltageCommand =
      clampFloat(controlSign * feedback, -Limits::kBalanceVoltageLimit,
                 Limits::kBalanceVoltageLimit);
  motor.move(voltageCommand);
}

void printStatus() {
  Serial.printf(
      "STATUS mode=%s foc=%d zero=%d pivot=%d motorErr=%u angle=%.2f "
      "rate=%.2f wheel=%.2f Uq=%.3f Kp=%.4f Kd=%.4f Kw=%.4f sign=%.0f "
      "kick=%.1fV/%lums fault=%s\n",
      modeName(), focReady, pivotZeroValid, pivotValid,
      motorSensor.currWireError, pendulumAngleDeg, pendulumRateDps,
      wheelSpeedRadS, voltageCommand, gainAngle, gainRate, gainWheel,
      controlSign, kickVoltage, static_cast<unsigned long>(kickDurationMs),
      faultReason.c_str());
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  INIT       run motor FOC alignment (wheel will move)");
  Serial.println("  DIAG       2.0 V open-loop sweep while logging Motor AS5600");
  Serial.println("  KICK 1|-1  configurable reaction-direction pulse at hanging bottom");
  Serial.println("  KICKV V    pulse voltage (0.5..6.0 V, stopped only)");
  Serial.println("  KICKMS ms  pulse duration (50..300 ms, stopped only)");
  Serial.println("  ZERO       define the currently hand-held position as upright");
  Serial.println("  ARM        enable balancing if all safety checks pass");
  Serial.println("  STOP       immediately disable motor output");
  Serial.println("  CLEAR      clear a latched fault; motor remains disabled");
  Serial.println("  KP value   angle gain in V/deg (0..0.15)");
  Serial.println("  KD value   rate gain in V/(deg/s) (0..0.02)");
  Serial.println("  KW value   wheel damping in V/(rad/s) (0..0.03)");
  Serial.println("  SIGN 1|-1 change feedback direction while stopped");
  Serial.println("  STATUS     print one status line");
}

void runMotorSweepDiagnostic() {
  if (mode == Mode::ARMED) {
    Serial.println("DIAG rejected: STOP first.");
    return;
  }

  disableOutput();
  float startDeg = 0.0f;
  if (!readMotorEncoder(startDeg)) {
    trip("Motor AS5600 invalid before DIAG");
    return;
  }

  constexpr float kDiagnosticVoltage = 2.0f;
  float previousDeg = startDeg;
  float continuousDeg = startDeg;
  float minimumDeg = continuousDeg;
  float maximumDeg = continuousDeg;
  int validSamples = 0;

  Serial.printf("DIAG start motorAngle=%.2f deg voltage=%.1f V\n", startDeg,
                kDiagnosticVoltage);
  motor.enable();
  delay(100);
  for (int i = 0; i <= 500; ++i) {
    const float electricalAngle = _3PI_2 + _2PI * i / 500.0f;
    motor.setPhaseVoltage(kDiagnosticVoltage, 0.0f, electricalAngle);
    delay(2);
    if (i % 10 == 0) {
      float angleDeg = 0.0f;
      if (readMotorEncoder(angleDeg)) {
        continuousDeg += wrapSignedDeg(angleDeg - previousDeg);
        previousDeg = angleDeg;
        minimumDeg = min(minimumDeg, continuousDeg);
        maximumDeg = max(maximumDeg, continuousDeg);
        ++validSamples;
      }
    }
  }
  motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
  motor.disable();

  const float netMovementDeg = continuousDeg - startDeg;
  const float spanDeg = maximumDeg - minimumDeg;
  Serial.printf(
      "DIAG end motorAngle=%.2f deg net=%.2f deg span=%.2f deg samples=%d\n",
      previousDeg, netMovementDeg, spanDeg, validSamples);
  if (validSamples < 45) {
    trip("Motor AS5600 communication failed during DIAG");
  } else if (spanDeg < 3.0f) {
    trip("DIAG detected no motor movement");
  } else {
    mode = Mode::SAFE;
    faultReason = "none";
    Serial.println("DIAG detected motor movement; output is disabled.");
  }
}

void runReactionKick(float direction) {
  if (mode == Mode::ARMED) {
    Serial.println("KICK rejected: STOP first.");
    return;
  }
  if (!focReady || mode == Mode::FAULT) {
    Serial.println("KICK rejected: run INIT and clear faults first.");
    return;
  }
  if (!pivotValid || fabsf(pendulumRateDps) > 10.0f) {
    Serial.println("KICK rejected: pivot AS5600 must be valid and arm must be still.");
    return;
  }

  motor.loopFOC();
  wheelSpeedRadS = motor.shaft_velocity;
  if (motorSensor.currWireError != 0 ||
      fabsf(wheelSpeedRadS) > Limits::kArmWheelSpeedRadS) {
    Serial.println("KICK rejected: motor AS5600 invalid or wheel still moving.");
    return;
  }

  disableOutput();
  float startPivotDeg = 0.0f;
  if (!readPivot(startPivotDeg)) {
    trip("pivot AS5600 invalid before KICK");
    return;
  }

  direction = direction < 0.0f ? -1.0f : 1.0f;
  float previousPivotDeg = startPivotDeg;
  float travelDeg = 0.0f;
  float minimumTravelDeg = 0.0f;
  float maximumTravelDeg = 0.0f;
  float pulseEndWheelSpeedRadS = 0.0f;
  int validSamples = 0;
  int firstTravelDirection = 0;
  bool aborted = false;
  String abortReason = "none";

  Serial.printf(
      "KICK start sign=%.0f voltage=%.2f duration_ms=%lu pivot=%.2f\n",
      direction, kickVoltage, static_cast<unsigned long>(kickDurationMs),
      startPivotDeg);

  motor.enable();
  delay(50);
  const uint32_t pulseStartUs = micros();
  const uint32_t kickDurationUs = kickDurationMs * 1000UL;
  while (micros() - pulseStartUs < kickDurationUs) {
    motor.loopFOC();
    motor.move(direction * kickVoltage);

    float currentPivotDeg = 0.0f;
    if (readPivot(currentPivotDeg)) {
      travelDeg += wrapSignedDeg(currentPivotDeg - previousPivotDeg);
      previousPivotDeg = currentPivotDeg;
      minimumTravelDeg = min(minimumTravelDeg, travelDeg);
      maximumTravelDeg = max(maximumTravelDeg, travelDeg);
      ++validSamples;
      if (firstTravelDirection == 0 && fabsf(travelDeg) >= 0.25f) {
        firstTravelDirection = travelDeg > 0.0f ? 1 : -1;
      }
    }

    if (motorSensor.currWireError != 0) {
      aborted = true;
      abortReason = "motor AS5600 I2C error";
      break;
    }
    if (fabsf(travelDeg) > Limits::kKickMaxPivotTravelDeg) {
      aborted = true;
      abortReason = "KICK pivot travel limit";
      break;
    }
    if (fabsf(motor.shaft_velocity) > Limits::kKickMaxWheelSpeedRadS) {
      aborted = true;
      abortReason = "KICK wheel speed limit";
      break;
    }
    delayMicroseconds(1000);
  }

  pulseEndWheelSpeedRadS = motor.shaft_velocity;
  motor.move(0.0f);
  motor.loopFOC();
  motor.disable();
  voltageCommand = 0.0f;

  pivotRawDeg = previousPivotDeg;
  pendulumAngleDeg =
      pivotZeroValid ? wrapSignedDeg(pivotRawDeg - pivotZeroDeg) : 0.0f;
  pendulumRateDps = 0.0f;
  wheelSpeedRadS = pulseEndWheelSpeedRadS;
  pivotValid = validSamples > 0;
  lastValidSensorMs = millis();
  previousControlUs = micros();

  Serial.printf(
      "KICK result sign=%.0f travel=%.3f min=%.3f max=%.3f wheel=%.2f samples=%d\n",
      direction, travelDeg, minimumTravelDeg, maximumTravelDeg,
      pulseEndWheelSpeedRadS, validSamples);

  if (aborted) {
    trip(abortReason);
    return;
  }
  if (validSamples < 20 || firstTravelDirection == 0) {
    Serial.println("KICK inconclusive: pivot motion was too small; output is disabled.");
    return;
  }

  const int responseMapping = firstTravelDirection * static_cast<int>(direction);
  const int recommendedSign = -responseMapping;
  Serial.printf(
      "KICK direction detected: first pivot motion=%s; recommended balance SIGN %d\n",
      firstTravelDirection > 0 ? "positive" : "negative", recommendedSign);
  Serial.println("KICK complete; output is disabled. Verify with the opposite pulse after the arm and wheel stop.");
}

void initializeFoc() {
  if (mode == Mode::ARMED) {
    Serial.println("INIT rejected: STOP first.");
    return;
  }
  Serial.println("FOC alignment starting. Hold the frame; keep clear of the wheel.");
  motor.enable();
  const int result = motor.initFOC();
  if (result == 0) {
    focReady = false;
    trip("FOC alignment failed");
    return;
  }
  focReady = true;
  mode = Mode::FOC_READY;
  faultReason = "none";
  disableOutput();
  Serial.println("FOC alignment passed; motor disabled. Run ZERO, then ARM.");
}

void armBalance() {
  if (!focReady || mode == Mode::FAULT) {
    Serial.println("ARM rejected: initialize FOC and clear faults first.");
    return;
  }
  if (!pivotZeroValid || !pivotValid ||
      !probeAddress(sharedBus, Hardware::kAs5600Address) ||
      motorSensor.currWireError != 0) {
    Serial.println("ARM rejected: both AS5600 sensors and ZERO are required.");
    return;
  }
  if (fabsf(pendulumAngleDeg) > Limits::kArmAngleDeg ||
      fabsf(pendulumRateDps) > Limits::kArmRateDps ||
      fabsf(wheelSpeedRadS) > Limits::kArmWheelSpeedRadS) {
    Serial.println("ARM rejected: hold upright and still; wheel must be slow.");
    return;
  }
  voltageCommand = 0.0f;
  faultReason = "none";
  motor.enable();
  motor.move(0.0f);
  mode = Mode::ARMED;
  Serial.println("ARMED. Release gently; send STOP or tip beyond 25 deg to disable.");
}

void handleCommand(String command) {
  command.trim();
  String upper = command;
  upper.toUpperCase();
  if (upper == "HELP") {
    printHelp();
  } else if (upper == "STATUS") {
    printStatus();
  } else if (upper == "INIT") {
    initializeFoc();
  } else if (upper == "DIAG") {
    runMotorSweepDiagnostic();
  } else if (upper == "KICK 1" || upper == "KICK +1") {
    runReactionKick(1.0f);
  } else if (upper == "KICK -1") {
    runReactionKick(-1.0f);
  } else if (upper.startsWith("KICKV ") && mode != Mode::ARMED) {
    kickVoltage = clampFloat(command.substring(6).toFloat(), 0.5f,
                             Limits::kMotorVoltageLimit);
    printStatus();
  } else if (upper.startsWith("KICKMS ") && mode != Mode::ARMED) {
    kickDurationMs = static_cast<uint32_t>(
        clampFloat(command.substring(7).toFloat(), 50.0f, 300.0f));
    printStatus();
  } else if (upper == "CAL") {
    Serial.println("CAL is not needed: this firmware uses two AS5600 sensors only.");
  } else if (upper == "ZERO") {
    if (mode == Mode::ARMED || !pivotValid) {
      Serial.println("ZERO rejected: STOP first and check pivot sensor.");
    } else {
      pivotZeroDeg = pivotRawDeg;
      pivotZeroValid = true;
      pendulumAngleDeg = 0.0f;
      Serial.println("Upright zero stored in RAM.");
    }
  } else if (upper == "ARM") {
    armBalance();
  } else if (upper == "STOP") {
    stopTo(focReady ? Mode::FOC_READY : Mode::SAFE, "serial stop");
  } else if (upper == "CLEAR") {
    disableOutput();
    mode = focReady ? Mode::FOC_READY : Mode::SAFE;
    faultReason = "none";
    Serial.println("Fault cleared; motor remains disabled.");
  } else if (upper.startsWith("KP ") && mode != Mode::ARMED) {
    gainAngle = clampFloat(command.substring(3).toFloat(), 0.0f, 0.15f);
    printStatus();
  } else if (upper.startsWith("KD ") && mode != Mode::ARMED) {
    gainRate = clampFloat(command.substring(3).toFloat(), 0.0f, 0.02f);
    printStatus();
  } else if (upper.startsWith("KW ") && mode != Mode::ARMED) {
    gainWheel = clampFloat(command.substring(3).toFloat(), 0.0f, 0.03f);
    printStatus();
  } else if (upper.startsWith("SIGN ") && mode != Mode::ARMED) {
    controlSign = command.substring(5).toFloat() < 0.0f ? -1.0f : 1.0f;
    printStatus();
  } else if (upper.length() > 0) {
    Serial.println("Unknown or unsafe command. Type HELP; STOP before tuning.");
  }
}

void readCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) handleCommand(serialLine);
      serialLine = "";
    } else if (serialLine.length() < 80) {
      serialLine += c;
    }
  }
}

void setup() {
  pinMode(Hardware::kMotorEnable, OUTPUT);
  digitalWrite(Hardware::kMotorEnable, LOW);
  Serial.begin(115200);
  delay(800);
  SimpleFOCDebug::enable(&Serial);

  // 100 kHz is the verified stable speed for the installed harness.
  sharedBus.begin(Hardware::kSharedSda, Hardware::kSharedScl, 100000);
  pivotBus.begin(Hardware::kPivotSda, Hardware::kPivotScl, 100000);
  motorSensor.init(&sharedBus);
  motor.linkSensor(&motorSensor);

  driver.voltage_power_supply = Limits::kSupplyVoltage;
  driver.voltage_limit = Limits::kMotorVoltageLimit;
  driver.init();
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit = Limits::kMotorVoltageLimit;
  motor.voltage_sensor_align = Limits::kAlignVoltage;
  motor.velocity_limit = Limits::kTripWheelSpeedRadS;
  motor.LPF_velocity.Tf = 0.01f;
  motor.init();
  motor.disable();

  pivotValid = readPivot(pivotRawDeg);
  if (pivotValid) lastValidSensorMs = millis();

  Serial.println();
  Serial.println("Project Hubless Pendulum - ENCODER-ONLY SAFE balance FOC test");
  Serial.println("Motor output is DISABLED. Commands are not persistent after reset.");
  const bool motorEncoderPresent =
      probeAddress(sharedBus, Hardware::kAs5600Address);
  Serial.printf("PivotAS5600=%s MotorAS5600=%s err=%u MPU=NOT_USED\n",
                pivotValid ? "OK" : "FAIL",
                motorEncoderPresent ? "OK" : "FAIL",
                motorSensor.currWireError);
  printHelp();
}

void loop() {
  readCommands();

  if (focReady) motor.loopFOC();

  const uint32_t nowUs = micros();
  if (nowUs - previousControlUs >= Limits::kControlPeriodUs) {
    float dt = (nowUs - previousControlUs) / 1000000.0f;
    if (previousControlUs == 0 || dt <= 0.0f || dt > 0.05f) {
      dt = Limits::kControlPeriodUs / 1000000.0f;
    }
    previousControlUs = nowUs;
    sampleOuterLoop(dt);
    updateBalanceControl();
  }

  if (millis() - previousTelemetryMs >= Limits::kTelemetryPeriodMs) {
    previousTelemetryMs = millis();
    printStatus();
  }
}
