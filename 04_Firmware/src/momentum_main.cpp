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
#include <NeoPixelBus.h>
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
constexpr int kLed = 4;                        // expansion port 2; WS2812B bar, DIN end at +X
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
constexpr uint32_t kI2cHz = 400000;            // AS5600 does 1 MHz; drop to 100000 if the 50 cm wheel lead errors
constexpr int kLedCount = 5;
constexpr uint8_t kLedMax = 70;                // of 255: keeps 5 LEDs well under the 3.3 V regulator budget
constexpr uint32_t kLedMs = 33;                // 30 fps
}  // namespace hw

TwoWire wheelBus(0);
TwoWire pivotBus(1);
MagneticSensorI2C wheelSensor(AS5600_I2C);
BLDCMotor wheel(hw::kPolePairs);
BLDCDriver3PWM wheelDriver(pins::kWheelPwmA, pins::kWheelPwmB, pins::kWheelPwmC, pins::kWheelEnable);
FastAccelStepperEngine engine;
FastAccelStepper* cart = nullptr;
Preferences prefs;
// I2S1 + DMA: does not block the CPU and does not touch the RMT (stepper) or MCPWM (wheel).
NeoPixelBus<NeoGrbFeature, NeoEsp32I2s1Ws2812xMethod> strip(hw::kLedCount, pins::kLed);

mc::Controller ctl;
mc::Measurement z;
mc::Command cmd;
mc::GestureUi ui;
mc::AutoStart autoStart;

struct Settings {
  float pivotZeroDeg = 0.0f;
  bool zeroValid = false;
  float pivotSign = 1.0f;  // +1: theta grows when the arm tips towards +X
  float wheelSign = 1.0f;  // +1: positive U pushes positive theta back
  bool cartDirHighUp = true;
  bool railFitted = true;
  uint8_t mode = 0;
  bool gestures = true;     // pendulum-as-button UI
  bool demoLoop = false;    // restart by itself after a fall
  float focZero = NOT_SET;  // stored wheel alignment: skips the INIT wiggle at power-up
  int8_t focDir = 0;        // 0 = unknown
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
  cfg.gestures = prefs.getBool("ui", true);
  cfg.demoLoop = prefs.getBool("loop", false);
  cfg.focZero = prefs.getFloat("fZero", NOT_SET);
  cfg.focDir = prefs.getChar("fDir", 0);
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
  prefs.putBool("ui", cfg.gestures);
  prefs.putBool("loop", cfg.demoLoop);
  prefs.putFloat("fZero", cfg.focZero);
  prefs.putChar("fDir", cfg.focDir);
  prefs.end();
}

// ------------------------------------------------------------------ sensors
bool readAs5600(TwoWire& bus, float& deg, bool checkMagnet) {
  uint8_t status = 0, d[2] = {};
  if (checkMagnet) {  // every 25th read: halves the bus time per sample
    bus.beginTransmission(hw::kAs5600);
    bus.write(0x0B);
    if (bus.endTransmission(false) != 0 || bus.requestFrom(hw::kAs5600, (uint8_t)1) != 1) return false;
    status = bus.read();
    if ((status & 0x20) == 0) return false;  // magnet not detected
  }
  bus.beginTransmission(hw::kAs5600);
  bus.write(0x0C);
  if (bus.endTransmission(false) != 0 || bus.requestFrom(hw::kAs5600, (uint8_t)2) != 2) return false;
  d[0] = bus.read();
  d[1] = bus.read();
  deg = (((uint16_t)d[0] << 8 | d[1]) & 0x0FFF) * 360.0f / 4096.0f;
  return true;
}

void sense(float dt) {
  static uint8_t n = 0;
  static bool magnetOk = false;
  float deg;
  const bool check = n++ % 25 == 0;
  bool ok = readAs5600(pivotBus, deg, check);
  if (check) magnetOk = ok;
  z.pivotOk = ok && magnetOk;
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

// ------------------------------------------------------------------ wheel INIT
// forceAlign: wiggle the wheel to find the electrical zero and store it.
// Otherwise a stored alignment is reused (no motion at power-up).
bool wheelInit(bool forceAlign) {
  if (forceAlign || cfg.focDir == 0 || cfg.focZero == NOT_SET) {
    wheel.zero_electric_angle = NOT_SET;
    wheel.sensor_direction = Direction::UNKNOWN;
  } else {
    wheel.zero_electric_angle = cfg.focZero;
    wheel.sensor_direction = cfg.focDir > 0 ? Direction::CW : Direction::CCW;
  }
  wheel.enable();
  focReady = wheel.initFOC() != 0;
  wheel.disable();
  wheelEnabled = false;
  if (focReady) {
    cfg.focZero = wheel.zero_electric_angle;
    cfg.focDir = wheel.sensor_direction == Direction::CW ? 1 : -1;
    saveSettings();
  }
  return focReady;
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

void startHome(bool alreadyRequested = false) {
  const char* why;
  z.homed = false;
  if (!alreadyRequested && !ctl.request(mc::Request::HOME_START, z, &why)) {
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
      "  TEL 0|1      telemetry lines on/off; STATUS one line\n"
      "  UI 0|1       pendulum gestures on/off*  (hold the arm 20-70 deg out for 1 s:\n"
      "               bob on the +X side = next mode, on the -X side = GO)\n"
      "  GO           what the GO gesture does: INIT/HOME if needed, damp, swing up\n"
      "  LOOP 0|1     demo loop: after a fall, damp and swing up again (max 5 tries)*\n"
      "  DAMP         bring a swinging pendulum to rest");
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
    autoStart.cancel();
    Serial.println(wheelInit(true) ? "INIT ok (alignment stored), wheel off." : "INIT failed.");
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
    autoStart.cancel();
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
  } else if (c.startsWith("UI ")) {
    cfg.gestures = c.substring(3).toInt() != 0;
    saveSettings();
    Serial.printf("Gestures %s.\n", cfg.gestures ? "on" : "off");
  } else if (c.startsWith("LOOP ")) {
    cfg.demoLoop = c.substring(5).toInt() != 0;
    autoStart.loop = cfg.demoLoop;
    saveSettings();
    Serial.printf("Demo loop %s.\n", cfg.demoLoop ? "on" : "off");
  } else if (c == "GO") {
    autoStart.go();
    Serial.println("GO: hands off.");
  } else if (c == "DAMP") {
    Serial.println(ctl.request(mc::Request::DAMP, z, &why) ? "Damping." : why);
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

// ------------------------------------------------------------------ status bar
// Five LEDs, index 0 at +X. One colour per mode, the pattern says the state.
RgbColor modeColour(mc::Mode m) {
  switch (m) {
    case mc::Mode::A_WHEEL: return RgbColor(0, 170, 255);  // cyan
    case mc::Mode::B_CART: return RgbColor(255, 110, 0);   // amber
    default: return RgbColor(190, 0, 255);                 // violet
  }
}

RgbColor scale(RgbColor c, float k) {
  k = constrain(k, 0.0f, 1.0f) * hw::kLedMax / 255.0f;
  return RgbColor(c.R * k, c.G * k, c.B * k);
}

void fillTo(RgbColor c, float level) {  // bar graph, 0..1 lights 0..5 LEDs (last one partly)
  for (int i = 0; i < hw::kLedCount; ++i) strip.SetPixelColor(i, scale(c, level * hw::kLedCount - i));
}

void renderLeds() {
  static uint32_t last = 0;
  const uint32_t ms = millis();
  if (ms - last < hw::kLedMs) return;
  last = ms;
  const float t = ms * 1e-3f;
  const RgbColor mc_ = modeColour(ctl.mode());
  strip.ClearTo(RgbColor(0));
  const mc::State s = ctl.state();
  if (s == mc::State::FAULT && !autoStart.busy()) {
    const bool on = fmodf(t, 0.5f) < 0.25f;
    for (int i = 0; i < hw::kLedCount; ++i) strip.SetPixelColor(i, scale(RgbColor(255, 0, 0), on ? 1.0f : 0.1f));
  } else if (!cfg.zeroValid) {  // needs set-up over USB
    strip.SetPixelColor(2, scale(RgbColor(255, 255, 255), fmodf(t, 1.0f) < 0.5f ? 0.6f : 0.0f));
  } else if (ui.side() != 0) {  // gesture being held: fill up towards the trigger
    const RgbColor c = ui.side() > 0 ? modeColour(mc::nextMode(ctl.mode(), z.cartPresent)) : RgbColor(0, 255, 60);
    fillTo(c, ui.progress());
  } else if (s == mc::State::HOMING) {  // scanner
    const float p = (sinf(t * 4.0f) * 0.5f + 0.5f) * (hw::kLedCount - 1);
    for (int i = 0; i < hw::kLedCount; ++i) strip.SetPixelColor(i, scale(mc_, 1.0f - fabsf(i - p)));
  } else if (s == mc::State::DAMPING || autoStart.busy()) {  // hands off: running dots
    const int k = static_cast<int>(t * 8.0f) % hw::kLedCount;
    strip.SetPixelColor(k, scale(RgbColor(255, 255, 255), 0.8f));
    strip.SetPixelColor(hw::kLedCount - 1 - k, scale(mc_, 0.8f));
  } else if (s == mc::State::SWINGUP) {  // energy meter: full bar = enough to reach the top
    fillTo(mc_, 1.0f + ctl.energy(z) / (2.0f * ctl.limits.mgl));
  } else if (s == mc::State::BALANCE) {  // spirit level: the light leans the way the arm leans
    const float p = 2.0f - constrain(z.theta / (4.0f * DEG_TO_RAD), -1.0f, 1.0f) * 2.0f;
    for (int i = 0; i < hw::kLedCount; ++i) strip.SetPixelColor(i, scale(mc_, 1.0f - 0.8f * fabsf(i - p)));
  } else {  // idle: slow breathing in the mode colour
    const float b = 0.15f + 0.45f * (0.5f - 0.5f * cosf(t * 2.0f));
    for (int i = 0; i < hw::kLedCount; ++i) strip.SetPixelColor(i, scale(mc_, b));
  }
  strip.Show();
}

// ------------------------------------------------------------------ hands-free UI
void runUi(float dt) {
  if (cfg.gestures) {
    switch (ui.update(z, ctl.state(), dt)) {
      case mc::UiAction::NEXT_MODE: {
        const char* why;
        const mc::Mode m = mc::nextMode(ctl.mode(), z.cartPresent);
        mc::Measurement hang = z;  // the arm is held out on purpose: judge "still" only
        hang.theta = PI;
        if (ctl.state() == mc::State::FAULT) ctl.request(mc::Request::CLEAR, z, &why);
        if (ctl.setMode(m, hang, &why)) {
          saveSettings();
          Serial.printf("Gesture: mode %s.\n", mc::modeName(m));
        }
        break;
      }
      case mc::UiAction::GO:
        autoStart.go();
        Serial.println("Gesture: GO, hands off.");
        break;
      default:
        break;
    }
  }
  switch (autoStart.update(ctl, z, dt)) {
    case mc::AutoAction::DO_INIT:
      Serial.println(wheelInit(false) ? "Auto: wheel ready." : "Auto: wheel INIT failed.");
      break;
    case mc::AutoAction::DO_HOME:
      startHome(true);  // AutoStart has already moved the controller to HOMING
      break;
    case mc::AutoAction::STARTED:
      Serial.printf("Auto: swing-up, mode %s.\n", mc::modeName(ctl.mode()));
      break;
    case mc::AutoAction::GAVE_UP:
      Serial.printf("Auto: stopped (%s).\n", ctl.fault());
      break;
    default:
      break;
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

  strip.Begin();
  strip.ClearTo(RgbColor(0));
  strip.Show();
  autoStart.loop = cfg.demoLoop;

  wheelBus.begin(pins::kWheelSda, pins::kWheelScl, hw::kI2cHz);
  pivotBus.begin(pins::kPivotSda, pins::kPivotScl, hw::kI2cHz);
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
  if (cfg.focDir != 0) wheelInit(false);  // stored alignment: no motion, wheel ready at once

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
    runUi(dt);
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

  renderLeds();
  if (telemetry && millis() - lastTelemetryMs >= hw::kTelemetryMs) {
    lastTelemetryMs = millis();
    Serial.printf("T,%lu,%s,%s,%.2f,%.1f,%.1f,%.3f,%.1f,%.2f,%.2f\n", millis(), mc::modeName(ctl.mode()),
                  mc::stateName(ctl.state()), z.theta * RAD_TO_DEG, z.thetaDot * RAD_TO_DEG, z.x * 1000.0f, z.xDot,
                  z.omega, cmd.wheelVolt, cmd.cartAccel);
  }
}
