// Three-mode pendulum firmware (env: momentum).
//
//   Mode A  cart held, reaction wheel balances (= project 1; also works with no rail)
//   Mode B  wheel off, cart swings up and balances
//   Mode C  cart swings up, cart + wheel balance
//
// Control logic lives in lib/MomentumCore (unit-tested on a PC, test/host/).
// This file is only the hardware glue: SimpleFOC wheel, two AS5600, TMC2209
// step/dir through FastAccelStepper (RMT driver, so it does not fight SimpleFOC
// for the MCPWM unit), limit switches, NVS settings and the serial console.
// Wiring: 01_Docs/Wiring_Guide.md and 01_Docs/Rail_Interface.md.
#include <Arduino.h>
#include <FastAccelStepper.h>
#include <Preferences.h>
#include <SimpleFOC.h>
#include <Wire.h>

#include "MomentumCore.h"

namespace pins {
constexpr int kWheelPwmA = 32, kWheelPwmB = 33, kWheelPwmC = 25, kWheelEnable = 12;
constexpr int kWheelSda = 19, kWheelScl = 18;  // Encoder_0: wheel AS5600
constexpr int kPivotSda = 23, kPivotScl = 5;   // Encoder_1: pivot AS5600
constexpr int kStep = 17;                      // expansion port 1, TX1
constexpr int kDir = 16;                       // expansion port 1, RX1
constexpr int kLimit = 15;                     // expansion port 2; two NC switches in series to GND
constexpr int kLed = 4;                        // expansion port 2; WS2812B bar (not driven here)
}  // namespace pins

namespace hw {
constexpr float kSupplyVoltage = 24.0f;        // 24 V supply (Wiring_Guide 2.1)
constexpr float kWheelVoltageLimit = 6.0f;
constexpr float kAlignVoltage = 1.5f;
constexpr int kPolePairs = 7;
constexpr uint8_t kAs5600 = 0x36;
constexpr float kStepsPerMeter = 200.0f * 8.0f / 0.040f;  // 1/8 microstep, GT2 20T = 40 mm/rev
constexpr float kHardLimit = 0.155f;           // switch trip point, m from centre
constexpr uint32_t kControlUs = 2000;          // 500 Hz
constexpr uint32_t kTelemetryMs = 50;
constexpr float kRateAlpha = 0.3f;
}  // namespace hw

TwoWire wheelBus(0);
TwoWire pivotBus(1);
MagneticSensorI2C wheelSensor(AS5600_I2C);
BLDCMotor wheel(hw::kPolePairs);
BLDCDriver3PWM wheelDriver(pins::kWheelPwmA, pins::kWheelPwmB, pins::kWheelPwmC, pins::kWheelEnable);
FastAccelStepperEngine engine;
FastAccelStepper* cart = nullptr;
Preferences prefs;

mc::Controller ctl;
mc::Measurement z;
mc::Command cmd;

struct Settings {
  float pivotZeroDeg = 0.0f;
  bool zeroValid = false;
  float pivotSign = 1.0f;  // +1: theta grows when the arm tips towards +X
  float wheelSign = 1.0f;  // +1: positive U pushes positive theta back
  bool cartDirHighUp = true;
  bool railFitted = true;
  uint8_t mode = 0;
} cfg;

bool focReady = false;
bool wheelEnabled = false;
bool cartMoving = false;
float pivotRawDeg = 0.0f, prevThetaRad = 0.0f;
uint32_t lastControlUs = 0, lastTelemetryMs = 0;
bool telemetry = true;
String line;

enum class HomeStep { IDLE, SEEK, BACKOFF, CENTRE };
HomeStep homeStep = HomeStep::IDLE;

// ------------------------------------------------------------------ settings
void loadSettings() {
  prefs.begin("momentum", true);
  cfg.pivotZeroDeg = prefs.getFloat("zero", 0.0f);
  cfg.zeroValid = prefs.getBool("zeroOk", false);
  cfg.pivotSign = prefs.getFloat("sP", 1.0f);
  cfg.wheelSign = prefs.getFloat("sW", 1.0f);
  cfg.cartDirHighUp = prefs.getBool("sX", true);
  cfg.railFitted = prefs.getBool("rail", true);
  cfg.mode = prefs.getUChar("mode", 0);
  prefs.end();
}

void saveSettings() {
  prefs.begin("momentum", false);
  prefs.putFloat("zero", cfg.pivotZeroDeg);
  prefs.putBool("zeroOk", cfg.zeroValid);
  prefs.putFloat("sP", cfg.pivotSign);
  prefs.putFloat("sW", cfg.wheelSign);
  prefs.putBool("sX", cfg.cartDirHighUp);
  prefs.putBool("rail", cfg.railFitted);
  prefs.putUChar("mode", static_cast<uint8_t>(ctl.mode()));
  prefs.end();
}

// ------------------------------------------------------------------ sensors
bool readAs5600(TwoWire& bus, float& deg) {
  uint8_t status = 0, d[2] = {};
  bus.beginTransmission(hw::kAs5600);
  bus.write(0x0B);
  if (bus.endTransmission(false) != 0 || bus.requestFrom(hw::kAs5600, (uint8_t)1) != 1) return false;
  status = bus.read();
  if ((status & 0x20) == 0) return false;  // magnet not detected
  bus.beginTransmission(hw::kAs5600);
  bus.write(0x0C);
  if (bus.endTransmission(false) != 0 || bus.requestFrom(hw::kAs5600, (uint8_t)2) != 2) return false;
  d[0] = bus.read();
  d[1] = bus.read();
  deg = (((uint16_t)d[0] << 8 | d[1]) & 0x0FFF) * 360.0f / 4096.0f;
  return true;
}

void sense(float dt) {
  float deg;
  z.pivotOk = readAs5600(pivotBus, deg);
  if (z.pivotOk) {
    pivotRawDeg = deg;
    const float theta = mc::wrapPi(cfg.pivotSign * (deg - cfg.pivotZeroDeg) * DEG_TO_RAD);
    const float raw = mc::wrapPi(theta - prevThetaRad) / dt;
    z.thetaDot += hw::kRateAlpha * (raw - z.thetaDot);
    z.theta = theta;
    prevThetaRad = theta;
  }
  z.zeroValid = cfg.zeroValid;
  z.focReady = focReady;
  z.wheelOk = focReady && wheelSensor.currWireError == 0;
  z.omega = cfg.wheelSign * wheel.shaft_velocity;
  z.cartPresent = cfg.railFitted && cart != nullptr;
  z.limitOk = !z.cartPresent || digitalRead(pins::kLimit) == LOW;  // NC to GND: LOW = closed = OK
  if (cart) {
    z.x = cart->getCurrentPosition() / hw::kStepsPerMeter;
    z.xDot = cart->getCurrentSpeedInMilliHz() / 1000.0f / hw::kStepsPerMeter;
  }
}

// ------------------------------------------------------------------ actuators
void wheelOff() {
  if (wheelEnabled) {
    wheel.move(0.0f);
    wheel.disable();
    wheelEnabled = false;
  }
}

void applyWheel(const mc::Command& c) {
  if (!focReady || !c.wheelEnable) {
    wheelOff();
    return;
  }
  if (!wheelEnabled) {
    wheel.enable();
    wheelEnabled = true;
  }
  wheel.move(cfg.wheelSign * c.wheelVolt);
}

void cartStop() {
  if (cart && cartMoving) {
    cart->setAcceleration(static_cast<int32_t>(ctl.limits.cartAccel * hw::kStepsPerMeter));
    cart->stopMove();
    cartMoving = false;
  }
}

void applyCart(const mc::Command& c) {
  if (!cart || !z.cartPresent) return;
  if (!c.cartEnable) {
    cartStop();
    return;
  }
  cart->setSpeedInHz(static_cast<uint32_t>(ctl.limits.cartSpeed * hw::kStepsPerMeter));
  cart->moveByAcceleration(static_cast<int32_t>(c.cartAccel * hw::kStepsPerMeter));
  cartMoving = true;
}

void allStop() {
  wheelOff();
  cartStop();
}

// ------------------------------------------------------------------ homing
void homeTick() {
  if (ctl.state() != mc::State::HOMING || !cart) return;
  const bool closed = digitalRead(pins::kLimit) == LOW;
  switch (homeStep) {
    case HomeStep::SEEK:  // slow towards -X until a switch opens
      if (!closed) {
        cart->forceStopAndNewPosition(static_cast<int32_t>(-hw::kHardLimit * hw::kStepsPerMeter));
        cart->setSpeedInHz(static_cast<uint32_t>(0.005f * hw::kStepsPerMeter));
        cart->runForward();
        homeStep = HomeStep::BACKOFF;
      }
      break;
    case HomeStep::BACKOFF:  // creep back until it closes again
      if (closed) {
        cart->stopMove();
        cart->setSpeedInHz(static_cast<uint32_t>(0.15f * hw::kStepsPerMeter));
        cart->setAcceleration(static_cast<int32_t>(1.0f * hw::kStepsPerMeter));
        cart->moveTo(0);
        homeStep = HomeStep::CENTRE;
      }
      break;
    case HomeStep::CENTRE:
      if (!cart->isRunning()) {
        homeStep = HomeStep::IDLE;
        z.homed = true;
        const char* why;
        ctl.request(mc::Request::HOME_DONE, z, &why);
        Serial.println("HOME done: cart at centre (x = 0).");
      }
      break;
    default:
      break;
  }
}

void startHome() {
  const char* why;
  z.homed = false;
  if (!ctl.request(mc::Request::HOME_START, z, &why)) {
    Serial.printf("HOME rejected: %s\n", why);
    return;
  }
  cart->setSpeedInHz(static_cast<uint32_t>(0.03f * hw::kStepsPerMeter));
  cart->setAcceleration(static_cast<int32_t>(0.5f * hw::kStepsPerMeter));
  cart->runBackward();
  cartMoving = true;
  homeStep = HomeStep::SEEK;
  Serial.println("HOME: moving towards -X (idler end) at 30 mm/s.");
}

// ------------------------------------------------------------------ console
void status() {
  Serial.printf("S mode=%s state=%s fault=%s zero=%d foc=%d rail=%d homed=%d limit=%s "
                "theta=%.2fdeg rate=%.1fdps x=%.1fmm xd=%.3fm/s w=%.1frad/s U=%.2fV u=%.2fm/s2 "
                "signs P%+.0f W%+.0f X%d\n",
                mc::modeName(ctl.mode()), mc::stateName(ctl.state()), ctl.fault(), cfg.zeroValid, focReady,
                cfg.railFitted, z.homed, z.limitOk ? "closed" : "OPEN", z.theta * RAD_TO_DEG,
                z.thetaDot * RAD_TO_DEG, z.x * 1000.0f, z.xDot, z.omega, cmd.wheelVolt, cmd.cartAccel,
                cfg.pivotSign, cfg.wheelSign, cfg.cartDirHighUp);
}

void help() {
  Serial.println(
      "Commands (settings marked * are saved in flash):\n"
      "  MODE A|B|C   choose mode (pendulum must hang still)*\n"
      "  RAIL 0|1     rail fitted? 0 = fixed base, mode A only*\n"
      "  INIT         wheel FOC alignment (wheel moves)\n"
      "  ZERO         hold the arm exactly upright, then send: stores upright*\n"
      "  HOME         find -X limit, then drive to centre\n"
      "  SWING        swing up from hanging and catch\n"
      "  ARM          balance from hand-held upright (within 8 deg)\n"
      "  STOP / CLEAR stop everything / clear a fault\n"
      "  JOG mm       move the cart (READY only): +mm must go towards the motor end\n"
      "  PULSE V      0.2 s wheel pulse at hanging: theta change must be negative for V>0\n"
      "  SIGNP / SIGNW / SIGNX   flip pivot / wheel / cart direction*\n"
      "  TEL 0|1      telemetry lines on/off; STATUS one line");
}

void handle(String c) {
  c.trim();
  c.toUpperCase();
  const char* why = "";
  if (c == "HELP") {
    help();
  } else if (c == "STATUS") {
    status();
  } else if (c.startsWith("MODE ")) {
    const char m = c.charAt(5);
    const mc::Mode mm = m == 'B' ? mc::Mode::B_CART : (m == 'C' ? mc::Mode::C_BOTH : mc::Mode::A_WHEEL);
    if (ctl.setMode(mm, z, &why)) {
      saveSettings();
      Serial.printf("Mode %s.\n", mc::modeName(mm));
    } else {
      Serial.printf("MODE rejected: %s\n", why);
    }
  } else if (c.startsWith("RAIL ")) {
    cfg.railFitted = c.substring(5).toInt() != 0;
    saveSettings();
    status();
  } else if (c == "INIT") {
    if (ctl.state() == mc::State::SWINGUP || ctl.state() == mc::State::BALANCE) {
      Serial.println("INIT rejected: STOP first.");
      return;
    }
    wheel.enable();
    focReady = wheel.initFOC() != 0;
    wheel.disable();
    wheelEnabled = false;
    Serial.println(focReady ? "INIT ok, wheel off." : "INIT failed.");
  } else if (c == "ZERO") {
    if (!z.pivotOk) {
      Serial.println("ZERO rejected: pivot encoder not readable.");
      return;
    }
    cfg.pivotZeroDeg = pivotRawDeg;
    cfg.zeroValid = true;
    saveSettings();
    Serial.println("Upright stored in flash.");
  } else if (c == "HOME") {
    if (!cart || !cfg.railFitted) {
      Serial.println("HOME rejected: no rail (RAIL 1 to enable).");
      return;
    }
    startHome();
  } else if (c == "SWING" || c == "ARM") {
    if (ctl.request(c == "SWING" ? mc::Request::SWING : mc::Request::ARM, z, &why)) {
      Serial.printf("%s: mode %s.\n", c.c_str(), mc::modeName(ctl.mode()));
    } else {
      Serial.printf("%s rejected: %s\n", c.c_str(), why);
    }
  } else if (c == "STOP") {
    ctl.request(mc::Request::STOP, z, &why);
    homeStep = HomeStep::IDLE;
    allStop();
    Serial.println("Stopped.");
  } else if (c == "CLEAR") {
    ctl.request(mc::Request::CLEAR, z, &why);
    Serial.println("Cleared; outputs off.");
  } else if (c.startsWith("JOG ")) {
    if (!cart || ctl.state() != mc::State::READY) {
      Serial.println("JOG rejected: HOME first, and only in READY.");
      return;
    }
    const float mm = constrain(c.substring(4).toFloat(), -100.0f, 100.0f);
    const float target = constrain(z.x + mm / 1000.0f, -ctl.limits.cartSoft, ctl.limits.cartSoft);
    cart->setSpeedInHz(static_cast<uint32_t>(0.1f * hw::kStepsPerMeter));
    cart->setAcceleration(static_cast<int32_t>(1.0f * hw::kStepsPerMeter));
    cart->moveTo(static_cast<int32_t>(target * hw::kStepsPerMeter));
  } else if (c.startsWith("PULSE ")) {
    if (!focReady || ctl.state() == mc::State::SWINGUP || ctl.state() == mc::State::BALANCE) {
      Serial.println("PULSE rejected: INIT first, and not while running.");
      return;
    }
    const float v = constrain(c.substring(6).toFloat(), -6.0f, 6.0f);
    const float t0 = z.theta;
    wheel.enable();
    const uint32_t start = millis();
    while (millis() - start < 200) {
      wheel.loopFOC();
      wheel.move(cfg.wheelSign * v);
    }
    wheel.move(0);
    wheel.disable();
    delay(150);
    sense(0.35f);
    Serial.printf("PULSE %.1f V: theta moved %.1f deg (V>0 should give a negative change).\n", v,
                  mc::wrapPi(z.theta - t0) * RAD_TO_DEG);
  } else if (c == "SIGNP") {
    cfg.pivotSign = -cfg.pivotSign;
    cfg.zeroValid = false;
    saveSettings();
    Serial.println("Pivot sign flipped; ZERO again.");
  } else if (c == "SIGNW") {
    cfg.wheelSign = -cfg.wheelSign;
    saveSettings();
    status();
  } else if (c == "SIGNX") {
    if (cart) {
      cfg.cartDirHighUp = !cfg.cartDirHighUp;
      cart->setDirectionPin(pins::kDir, cfg.cartDirHighUp);
      saveSettings();
      z.homed = false;
      Serial.println("Cart direction flipped; HOME again.");
    }
  } else if (c.startsWith("TEL ")) {
    telemetry = c.substring(4).toInt() != 0;
  } else if (c.length()) {
    Serial.println("Unknown command, try HELP.");
  }
}

void readSerial() {
  while (Serial.available()) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (line.length()) handle(line);
      line = "";
    } else if (line.length() < 60) {
      line += ch;
    }
  }
}

// ------------------------------------------------------------------ main
void setup() {
  pinMode(pins::kWheelEnable, OUTPUT);
  digitalWrite(pins::kWheelEnable, LOW);
  pinMode(pins::kLimit, INPUT_PULLUP);  // plus the external 10k pull-up
  Serial.begin(115200);
  delay(500);
  loadSettings();

  wheelBus.begin(pins::kWheelSda, pins::kWheelScl, 100000);
  pivotBus.begin(pins::kPivotSda, pins::kPivotScl, 100000);
  wheelSensor.init(&wheelBus);
  wheel.linkSensor(&wheelSensor);
  wheelDriver.voltage_power_supply = hw::kSupplyVoltage;
  wheelDriver.voltage_limit = hw::kWheelVoltageLimit;
  wheelDriver.init();
  wheel.linkDriver(&wheelDriver);
  wheel.controller = MotionControlType::torque;
  wheel.torque_controller = TorqueControlType::voltage;
  wheel.foc_modulation = FOCModulationType::SpaceVectorPWM;
  wheel.voltage_limit = hw::kWheelVoltageLimit;
  wheel.voltage_sensor_align = hw::kAlignVoltage;
  wheel.LPF_velocity.Tf = 0.01f;
  wheel.init();
  wheel.disable();

  engine.init();
#if defined(SUPPORT_SELECT_DRIVER_TYPE)
  cart = engine.stepperConnectToPin(pins::kStep, DRIVER_RMT);
#else
  cart = engine.stepperConnectToPin(pins::kStep);
#endif
  if (cart) {
    cart->setDirectionPin(pins::kDir, cfg.cartDirHighUp);
    cart->setAcceleration(static_cast<int32_t>(1.0f * hw::kStepsPerMeter));
    cart->setSpeedInHz(static_cast<uint32_t>(0.1f * hw::kStepsPerMeter));
  }

  const char* why;
  sense(hw::kControlUs * 1e-6f);
  ctl.setMode(static_cast<mc::Mode>(cfg.mode > 2 ? 0 : cfg.mode), z, &why);

  Serial.println("\nMomentum pendulum, three modes. Outputs are OFF. Type HELP.");
  Serial.printf("pivot=%s wheelEnc=%s rail=%s limit=%s stepper=%s\n", z.pivotOk ? "OK" : "FAIL",
                wheelSensor.currWireError == 0 ? "OK" : "FAIL", cfg.railFitted ? "yes" : "no",
                z.limitOk ? "closed" : "OPEN", cart ? "OK" : "FAIL");
  status();
}

void loop() {
  readSerial();
  if (focReady) wheel.loopFOC();

  const uint32_t now = micros();
  if (now - lastControlUs >= hw::kControlUs) {
    float dt = (now - lastControlUs) * 1e-6f;
    if (lastControlUs == 0 || dt > 0.02f) dt = hw::kControlUs * 1e-6f;
    lastControlUs = now;
    sense(dt);
    homeTick();
    const mc::State before = ctl.state();
    if (before != mc::State::HOMING) {
      cmd = ctl.step(z);
      if (ctl.state() == mc::State::FAULT || ctl.state() == mc::State::SAFE || ctl.state() == mc::State::READY) {
        allStop();
        if (ctl.state() == mc::State::FAULT && before != mc::State::FAULT) Serial.printf("FAULT: %s\n", ctl.fault());
      } else {
        applyWheel(cmd);
        applyCart(cmd);
      }
    } else if (!z.limitOk && homeStep == HomeStep::IDLE) {
      ctl.trip("limit during homing");
      allStop();
    }
  }

  if (telemetry && millis() - lastTelemetryMs >= hw::kTelemetryMs) {
    lastTelemetryMs = millis();
    Serial.printf("T,%lu,%s,%s,%.2f,%.1f,%.1f,%.3f,%.1f,%.2f,%.2f\n", millis(), mc::modeName(ctl.mode()),
                  mc::stateName(ctl.state()), z.theta * RAD_TO_DEG, z.thetaDot * RAD_TO_DEG, z.x * 1000.0f, z.xDot,
                  z.omega, cmd.wheelVolt, cmd.cartAccel);
  }
}
