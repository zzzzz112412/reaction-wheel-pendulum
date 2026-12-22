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
//
// 12-19 (second external review): the -X (home) switch and the +X switch / E-stop permit are now two inputs
// (IO15 / IO4; the LED strip that used IO4 is dropped from the first build). Homing (with a direction test),
// jogging and the wheel test pulse are controller states (lib/MomentumCore, host-tested); this file only
// carries out the stepper operations they ask for.
// Wiring: 01_Docs/Wiring_Guide.md and 01_Docs/Rail_Interface.md.
#include <Arduino.h>
#include <FastAccelStepper.h>
#include <Preferences.h>
#include <SimpleFOC.h>
#include <Wire.h>

#include "MomentumCore.h"
#include "momentum_web.h"

namespace pins {
constexpr int kWheelPwmA = 32, kWheelPwmB = 33, kWheelPwmC = 25, kWheelEnable = 12;
constexpr int kWheelSda = 19, kWheelScl = 18;  // Encoder_0: wheel AS5600
constexpr int kPivotSda = 23, kPivotScl = 5;   // Encoder_1: pivot AS5600
constexpr int kStep = 17;                      // expansion port 1, TX1
constexpr int kDir = 16;                       // expansion port 1, RX1
// Both inputs come from a PC817 whose LED is fed by 24 V through the switch (10 k): LOW = switch closed and
// powered. Open switch, broken wire or no 24 V = HIGH (10 k pull-up to 3.3 V). Wiring_Guide.md section 4B.
constexpr int kMinusSw = 15;                   // expansion port 2: -X (home) switch, fed from the unswitched 24 V
constexpr int kPlusSw = 4;                     // expansion port 2: +X switch, fed from the E-stop-switched 24 V
constexpr int kVmSense = 15;                   // lean build: PC817 module output, LOW = 24 V present (see sense())
}  // namespace pins

namespace hw {
constexpr float kSupplyVoltage = 24.0f;        // 24 V supply (Wiring_Guide 2.1)
constexpr float kWheelVoltageLimit = 12.0f;      // hard cap on the q-axis command; Limits::wheelVolt (12) and swingVolt (6.5) sit under it
// 12-19 (external review): the driver's phase window used to be 12 V too. With SVPWM the largest q voltage
// that stays linear is window/sqrt(3) = 6.9 V, so 12 V commands were clipped. The window is now the full
// supply (24 V -> 13.9 V linear q); the motor command is still capped at 12 V above.
constexpr float kDriverPhaseLimit = 24.0f;
constexpr uint8_t kStepPlanMs = 4;             // FastAccelStepper forward planning (default 20 ms); RMT in-flight is 1 ms
constexpr float kAlignVoltage = 1.5f;
constexpr int kPolePairs = 7;
constexpr uint8_t kAs5600 = 0x36;
constexpr float kStepsPerMeter = 200.0f * 8.0f / 0.040f;  // 1/8 microstep, GT2 20T = 40 mm/rev
constexpr float kHardLimit = 0.150f;           // nominal switch trip point (150 +- 2 mm, cam on the rail end), m from centre
constexpr uint8_t kDebounce = 2;               // consecutive open reads (2 ms apart) before an input counts as open
constexpr float kStillOmega = 3.0f;            // rad/s: wheel counts as stopped below this
constexpr uint32_t kControlUs = 2000;          // 500 Hz
constexpr uint32_t kTelemetryMs = 50;
constexpr float kRateAlpha = 0.3f;
constexpr uint32_t kI2cHz = 400000;            // AS5600 does 1 MHz; drop to 100000 if the 50 cm wheel lead errors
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
mc::GestureUi ui;
mc::AutoStart autoStart;
mc::Homing homing;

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
  bool wifi = true;         // phone hotspot (momentum_web.cpp)
} cfg;

// Flywheel sets (third review P1-09): the whole parameter set changes at once with WHEEL 85 | 100, never key by
// key. Values = 01_Docs/calc/flywheel_small_results.md (4 significant digits, the stability figures there are
// computed from exactly these numbers).
struct WheelSet {
  int d;
  float kA[3], kB[4], kC[2][5], mgl, jp;
};
#ifdef MOMENTUM_LEAN
// Lean build (12-22): only the all-printed Ø100 wheel without the metal ring (flywheel_v4 P100N, 45.6 g).
// Values = 01_Docs/calc/lean_study.py -> lean_results.md (cart speed limit 0.5 m/s).
const WheelSet kWheels[] = {
    {100, {56.50f, 5.820f, 0.1557f}, {-41.92f, -4.363f, -39.70f, -16.72f},
     {{-31.28f, -3.488f, 38.15f, -10.11f, -0.1145f}, {-82.16f, -8.783f, -261.3f, -68.50f, -0.2751f}}, 0.1295f, 1.5536e-3f},
};
constexpr int kDefaultWheel = 100;
#else
const WheelSet kWheels[] = {
    {85, {52.13f, 5.347f, 0.1333f}, {-44.64f, -4.685f, -37.18f, -17.29f},
     {{-34.93f, -5.547f, 29.48f, -24.30f, -0.1608f}, {-84.35f, -8.762f, -160.9f, -56.01f, -0.2007f}}, 0.1195f, 1.431e-3f},
    {100, {59.44f, 6.133f, 0.1662f}, {-41.86f, -4.355f, -39.44f, -16.68f},
     {{-31.81f, -3.666f, 35.66f, -10.27f, -0.1438f}, {-80.82f, -8.661f, -231.5f, -65.96f, -0.2882f}}, 0.1362f, 1.636e-3f},
};
constexpr int kDefaultWheel = 85;
#endif
int wheelD = kDefaultWheel;

bool wheelKnown(int d) {
  for (const WheelSet& w : kWheels)
    if (w.d == d) return true;
  return false;
}

void applyWheelSet(int d) {
  for (const WheelSet& w : kWheels) {
    if (w.d != d) continue;
    auto& g = ctl.gains;
    for (int i = 0; i < 3; ++i) g.kA[i] = w.kA[i];
    for (int i = 0; i < 4; ++i) g.kB[i] = w.kB[i];
    for (int r = 0; r < 2; ++r)
      for (int i = 0; i < 5; ++i) g.kC[r][i] = w.kC[r][i];
    ctl.limits.mgl = w.mgl;
    ctl.limits.jp = w.jp;
    wheelD = d;
  }
}

// Tunable from the phone / serial: SET name value, SAVEGAINS, RESETGAINS.
struct Tunable {
  const char* name;
  float* v;
  float scale;  // shown value = *v * scale (deg for angles)
  float lo, hi; // allowed range of the shown value (12-19 external review #5: SET took any float)
  bool limit;   // a safety limit: only changed while everything is stopped
};
Tunable tunables[] = {
    {"kA0", &ctl.gains.kA[0], 1, 0, 200, false}, {"kA1", &ctl.gains.kA[1], 1, 0, 30, false},
    {"kA2", &ctl.gains.kA[2], 1, 0, 1, false},
    {"swingAccel", &ctl.gains.swingAccel, 1, 1, 10, false}, {"swingVolt", &ctl.gains.swingVolt, 1, 2, 10, false},
    {"dampCartK", &ctl.gains.dampCartK, 1, 0, 5, false}, {"dampWheelK", &ctl.gains.dampWheelK, 1, 0, 5, false},
    {"dampAccel", &ctl.gains.dampAccel, 1, 0, 6, false}, {"dampVolt", &ctl.gains.dampVolt, 1, 0, 6, false},
    {"centerKp", &ctl.gains.centerKp, 1, 0, 100, false}, {"centerKd", &ctl.gains.centerKd, 1, 0, 30, false},
    {"catchDeg", &ctl.limits.catchAngle, RAD_TO_DEG, 10, 30, true}, {"tripDeg", &ctl.limits.tripAngle, RAD_TO_DEG, 15, 40, true},
    {"wheelVolt", &ctl.limits.wheelVolt, 1, 3, 12, true}, {"cartAccel", &ctl.limits.cartAccel, 1, 2, 15, true},
#ifdef MOMENTUM_LEAN
    {"cartSpeed", &ctl.limits.cartSpeed, 1, 0.1f, 0.5f, true},  // lean: no brake chopper, the bus capacitor is sized for 0.5 m/s
#else
    {"cartSpeed", &ctl.limits.cartSpeed, 1, 0.1f, 0.7f, true},  // third review P0-07: no more than the 0.7 the end energy is sized for
#endif
};
constexpr int kTunables = sizeof(tunables) / sizeof(tunables[0]);
float tunableDefaults[kTunables];

// Cross-checks between tunables (shown units). Returns nullptr when the set is consistent.
const char* tunablesInconsistent() {
  const auto& g = ctl.gains;
  const auto& l = ctl.limits;
  if (g.swingVolt > l.wheelVolt || g.dampVolt > l.wheelVolt) return "swingVolt / dampVolt must be <= wheelVolt";
  if (g.swingAccel > l.cartAccel || g.dampAccel > l.cartAccel) return "swingAccel / dampAccel must be <= cartAccel";
  if (l.catchAngle >= l.tripAngle) return "catchDeg must be < tripDeg";
  return nullptr;
}

bool focReady = false;
bool wheelEnabled = false;
float pivotRawDeg = 0.0f, prevThetaRad = 0.0f;
uint32_t lastControlUs = 0, lastTelemetryMs = 0;
float dtMax = 0.0f;              // longest control period seen while running (STATUS)
bool telemetry = true;
String line;
bool moveRejected = false;       // the stepper library refused the last homing operation (Homing fails on it)
uint32_t stopHoldUntilMs = 0;    // after a STOP: commands that start motion are refused until then
int32_t jogTarget = 0;
uint32_t jogDeadlineMs = 0;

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
  cfg.wifi = prefs.getBool("wifi", true);
  const int storedWheel = prefs.getUChar("wheel", kDefaultWheel);
  applyWheelSet(wheelKnown(storedWheel) ? storedWheel : kDefaultWheel);
  // Saved tunables belong to the wheel they were saved with: another wheel -> ignore them (no mixed sets).
  const bool gainsMatch = prefs.getUChar("gWheel", kDefaultWheel) == wheelD;
  for (int i = 0; i < kTunables; ++i) {
    tunableDefaults[i] = *tunables[i].v;
    if (!gainsMatch) continue;
    const float v = prefs.getFloat(tunables[i].name, *tunables[i].v);
    const float shown = v * tunables[i].scale;
    if (isfinite(v) && shown >= tunables[i].lo && shown <= tunables[i].hi) *tunables[i].v = v;  // else keep the default
  }
  prefs.end();
  if (tunablesInconsistent()) {  // a stored set that contradicts itself: fall back to all defaults
    for (int i = 0; i < kTunables; ++i) *tunables[i].v = tunableDefaults[i];
  }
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
  prefs.putBool("wifi", cfg.wifi);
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
  // move() refreshes shaft_velocity even while the driver is disabled; call it when the wheel is off so
  // mode C never takes over with a stale wheel speed (12-19 external review).
  if (focReady && !wheelEnabled) wheel.move(0.0f);
  z.omega = cfg.wheelSign * wheel.shaft_velocity;
  z.cartPresent = cfg.railFitted && cart != nullptr;
  z.pivotRaw = pivotRawDeg * DEG_TO_RAD;
  z.dt = dt;
  // Debounced: one noisy read does not trip, two in a row (4 ms) do. LOW = closed and powered.
#ifdef MOMENTUM_LEAN
  // Lean build: no limit switches, no E-stop button. The ends are printed hard stops at +-160; the soft limits and
  // the stop prediction (cartSoft / cartStop) stay, the position comes from HOME with the cart at the 0 mark.
  // IO15 = output of an off-the-shelf PC817 opto module in the drive box (Codex / Dot PR 27): input across the
  // 24 V WAGOs, output transistor to GND, pulled up to the V4 3.3 V. LOW = LED on = 24 V present. The pin never
  // sees more than 3.3 V. HIGH = no 24 V, an open input or output wire, or IO15's reset pull-up: all read as
  // "no 24 V", so the existing permit logic stops everything, drops the queue, invalidates HOME and needs CLEAR.
  // The opto threshold is only a few volts: it proves "24 V gone", not "torque still available" (Lean_Build §4).
  // Own counter: IO4 / IO15 limit inputs of the full build are not read at all here (Codex PR 27 round 2).
  static uint8_t vmOff = 0;
  vmOff = digitalRead(pins::kVmSense) == LOW ? 0 : (vmOff < 255 ? vmOff + 1 : 255);  // counts "no 24 V" reads
  z.minusOk = true;
  z.plusOk = vmOff < hw::kDebounce;
#else
  static uint8_t minusOpen = 0, plusOpen = 0;
  minusOpen = digitalRead(pins::kMinusSw) == LOW ? 0 : (minusOpen < 255 ? minusOpen + 1 : 255);
  plusOpen = digitalRead(pins::kPlusSw) == LOW ? 0 : (plusOpen < 255 ? plusOpen + 1 : 255);
  z.minusOk = minusOpen < hw::kDebounce;
  z.plusOk = plusOpen < hw::kDebounce;
#endif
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

// stopMove() does not pick up a new acceleration by itself (FastAccelStepper: "no update on stopMove()"):
// set brakeAccel (what the overrun prediction assumes) first. Whether the cart still moves is always asked
// from the library (isRunning), never from a flag of ours (12-19 second review: the flag was cleared too early).
void cartStop() {
  if (cart && cart->isRunning()) {
    cart->setAcceleration(static_cast<int32_t>(ctl.limits.brakeAccel * hw::kStepsPerMeter));
    cart->applySpeedAcceleration();
    cart->stopMove();
  }
}

// E-stop / 24 V gone, homing failed: drop everything queued so nothing old runs when power comes back.
// forceStop() still plays out the queue (FastAccelStepper 2.0.2: "the stepper command queue will be processed"),
// forceStopAndNewPosition() aborts it (third review P0-01). The position is lost: HOME is invalid anyway.
void cartDrop() {
  if (cart && cart->isRunning()) cart->forceStopAndNewPosition(cart->getCurrentPosition());
}

bool cartRunning() { return cart && cart->isRunning(); }

void applyCart(const mc::Command& c) {
  if (!cart || !z.cartPresent) return;
  if (!c.cartEnable) {
    cartStop();
    return;
  }
  cart->setSpeedInHz(static_cast<uint32_t>(ctl.limits.cartSpeed * hw::kStepsPerMeter));
  cart->moveByAcceleration(static_cast<int32_t>(c.cartAccel * hw::kStepsPerMeter));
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
// The sequence (direction test, seek, back-off, centre, arrival check) is mc::Homing; this only drives the stepper.
void homeFail(const char* why) {
  cartDrop();
  homing.abort();
  autoStart.disarm();
  ctl.trip(why);
  web::con.printf("HOME failed: %s. CLEAR, then HOME again.\n", why);
}

void homeTick(float dt) {
  if (ctl.state() != mc::State::HOMING || !cart) {
    if (homing.busy()) homing.abort();
    return;
  }
  const mc::Homing::Op op = homing.update(z, cartRunning(), moveRejected, dt);
  moveRejected = false;
  auto run = [](float speed, float accel, bool forward) {
    cart->setSpeedInHz(static_cast<uint32_t>(speed * hw::kStepsPerMeter));
    cart->setAcceleration(static_cast<int32_t>(accel * hw::kStepsPerMeter));
    moveRejected = (forward ? cart->runForward() : cart->runBackward()) != MOVE_OK;  // checked next period
  };
  switch (op) {
    case mc::Homing::Op::DIR_TEST:
      cart->setSpeedInHz(static_cast<uint32_t>(homing.dirTestSpeed * hw::kStepsPerMeter));
      cart->setAcceleration(static_cast<int32_t>(homing.dirTestAccel * hw::kStepsPerMeter));
      moveRejected = cart->move(-static_cast<int32_t>(homing.dirTestDist * hw::kStepsPerMeter)) != MOVE_OK;
      web::con.println("HOME: arm still, 4 mm direction test...");
      break;
    case mc::Homing::Op::SEEK:
      run(homing.seekSpeed, homing.seekAccel, false);
      web::con.println("HOME: direction OK, moving towards -X (idler end) at 30 mm/s.");
      break;
    case mc::Homing::Op::CREEP_PLUS: run(homing.creepSpeed, homing.seekAccel, true); break;
    case mc::Homing::Op::CREEP_MINUS: run(homing.creepSpeed, homing.seekAccel, false); break;
    case mc::Homing::Op::SET_CREEP:
      cart->forceStopAndNewPosition(static_cast<int32_t>(-hw::kHardLimit * hw::kStepsPerMeter));
      run(homing.creepSpeed, homing.seekAccel, true);
      break;
    case mc::Homing::Op::STOP:
      cartStop();
      break;
    case mc::Homing::Op::SET_ZERO:
      // Lean: the test moved the cart 4 mm towards -X from the 0 mark, so it is now at -dirTestDist.
      cart->forceStopAndNewPosition(-static_cast<int32_t>(homing.dirTestDist * hw::kStepsPerMeter));
      cart->setSpeedInHz(static_cast<uint32_t>(homing.centreSpeed * hw::kStepsPerMeter));
      cart->setAcceleration(static_cast<int32_t>(homing.centreAccel * hw::kStepsPerMeter));
      moveRejected = cart->moveTo(0) != MOVE_OK;
      web::con.println("HOME: direction OK, cart back on the 0 mark.");
      break;
    case mc::Homing::Op::CENTRE:
      cart->setSpeedInHz(static_cast<uint32_t>(homing.centreSpeed * hw::kStepsPerMeter));
      cart->setAcceleration(static_cast<int32_t>(homing.centreAccel * hw::kStepsPerMeter));
      moveRejected = cart->moveTo(0) != MOVE_OK;
      break;
    case mc::Homing::Op::DONE: {
      const char* why;
      if (ctl.request(mc::Request::HOME_DONE, z, &why))
#ifdef MOMENTUM_LEAN
        web::con.println("HOME done: x = 0 is where you put the cart (the 0 mark). Push it there BEFORE every HOME.");
#else
        web::con.printf("HOME done: cart at centre (x = 0). Two touches agreed within %.2f mm.\n", homing.touchGap() * 1000.0f);
#endif
      else homeFail(why);
      break;
    }
    case mc::Homing::Op::FAIL:
      homeFail(homing.failReason());
      break;
    default:
      break;
  }
}

void startHome(bool alreadyRequested = false) {
  const char* why;
  if (!alreadyRequested && !ctl.request(mc::Request::HOME_START, z, &why)) {
    web::con.printf("HOME rejected: %s\n", why);
    return;
  }
  moveRejected = false;
  if (!homing.start(z, ctl.limits.hangRate, &why)) {
    const char* w2;
    ctl.request(mc::Request::STOP, z, &w2);
    autoStart.disarm();
    web::con.printf("HOME rejected: %s\n", why);
    return;
  }
#ifdef MOMENTUM_LEAN
  web::con.println("HOME (lean): cart must be on the 0 mark. Arm still, then a 4 mm direction test and back to 0...");
#else
  web::con.println("HOME: waiting for the arm to hang still, then a 4 mm direction test (the arm must swing towards +X)...");
#endif
}

// ------------------------------------------------------------------ jog
void jogTick() {
  if (ctl.state() != mc::State::JOGGING || !cart) return;
  const char* why;
  if (cartRunning()) {
    if ((int32_t)(millis() - jogDeadlineMs) > 0) {
      cartStop();
      ctl.trip("jog timed out");
    }
    return;
  }
  if (cart->getCurrentPosition() == jogTarget) {
    ctl.request(mc::Request::JOG_DONE, z, &why);
    web::con.printf("JOG done: x = %.1f mm\n", z.x * 1000.0f);
  } else {
    ctl.trip("jog stopped short of the target");
  }
}

// ------------------------------------------------------------------ console
void status() {
  web::con.printf("S mode=%s state=%s fault=%s zero=%d foc=%d rail=%d homed=%d -X=%s +X/estop=%s "
                "theta=%.2fdeg rate=%.1fdps x=%.1fmm xd=%.3fm/s w=%.1frad/s U=%.2fV u=%.2fm/s2 "
                "signs P%+.0f W%+.0f X%d turns=%+.2f%s dtMax=%.1fms loop=%s wheel=%d permitLatched=%d\n",
                mc::modeName(ctl.mode()), mc::stateName(ctl.state()), ctl.fault(), cfg.zeroValid, focReady,
                cfg.railFitted, ctl.homed(), z.minusOk ? "closed" : "OPEN", z.plusOk ? "closed" : "OPEN",
                z.theta * RAD_TO_DEG, z.thetaDot * RAD_TO_DEG, z.x * 1000.0f, z.xDot, z.omega, cmd.wheelVolt,
                cmd.cartAccel, cfg.pivotSign, cfg.wheelSign, cfg.cartDirHighUp, ctl.turns(),
                ctl.turnsKnown() ? "" : "(unknown)", dtMax * 1000.0f, autoStart.armed() ? "armed" : "off", wheelD,
                ctl.permitLost());
}

void help() {
  web::con.println(
      "Commands (settings marked * are saved in flash):\n"
      "  MODE A|B|C   choose mode (pendulum must hang still)*\n"
      "  RAIL 0|1     rail fitted? 0 = fixed base, mode A only*\n"
      "  INIT         wheel FOC alignment (wheel moves)\n"
      "  ZERO         hold the arm exactly upright, then send: stores upright*\n"
#ifdef MOMENTUM_LEAN
      "  HOME         cart ON THE 0 MARK first: 4 mm direction test, then x = 0 there\n"
#else
      "  HOME         4 mm direction test, find the -X switch, drive to centre\n"
#endif
      "  SWING        swing up from hanging and catch\n"
      "  ARM          balance from hand-held upright (within 8 deg)\n"
      "  STOP / CLEAR stop everything / clear a fault\n"
      "  JOG mm       move the cart (READY, homed): +mm must go towards the motor end\n"
      "  PULSE V      0.2 s wheel pulse at hanging (SAFE/READY): theta change must be negative for V>0\n"
      "  SIGNP / SIGNW / SIGNX   flip pivot / wheel / cart direction*\n"
      "  TEL 0|1      telemetry lines on/off; STATUS one line\n"
      "  UI 0|1       pendulum gestures on/off*  (hold the arm 20-70 deg out for 1 s:\n"
      "               bob on the +X side = next mode, on the -X side = GO)\n"
      "  GO           what the GO gesture does: INIT/HOME if needed, damp, swing up\n"
      "  LOOP 0|1     demo loop: after a fall, damp and swing up again (max 5 tries)*\n"
      "  DAMP         bring a swinging pendulum to rest\n"
      "  SET k v / GAINS / SAVEGAINS / RESETGAINS   tune gains live*  (range-checked; limits only while stopped)\n"
      "  UNWOUND      arm cable hangs straight (look first!): turn counter = 0. Needed after every power-up;\n"
      "               the GO gesture counts as this confirmation too\n"
      "  WHEEL 85|100 which flywheel is fitted: switches the whole gain set (idle only)*\n"
      "  WIFI 0|1     phone hotspot MOMENTUM-xxxx (password momentum), page 192.168.4.1*");
}

// Settings that change what "safe" means (zero, signs, rail, limits, saving), diagnostics and OTA are only
// accepted while nothing moves: controller idle, stepper queue empty (asked from the library), wheel driver
// off AND the wheel actually stopped. 12-19 second review.
bool still() {
  const mc::State st = ctl.state();
  return (st == mc::State::SAFE || st == mc::State::READY || st == mc::State::FAULT) && !cartRunning() &&
         !wheelEnabled && fabsf(z.omega) < hw::kStillOmega;
}

bool stillOrSay(const char* what) {
  const bool ok = still();
  if (!ok) web::con.printf("%s rejected: STOP first and wait until nothing moves.\n", what);
  return ok;
}

void stopAll(const char* how) {
  const char* why;
  stopHoldUntilMs = millis() + 1000;  // commands that start motion are refused for 1 s after any STOP
  ctl.request(mc::Request::STOP, z, &why);
  autoStart.disarm();  // STOP also ends the demo loop: only a new GO / SWING starts again
  homing.abort();
  allStop();
  web::con.println(how);
}

void handle(String c) {
  c.trim();
  c.toUpperCase();
  const char* why = "";
  // Third review P0-06: one admission rule for every command that starts motion (serial, phone, gestures use
  // the same Controller::request checks; this adds the 1 s hold after a STOP).
  static const char* const kMotion[] = {"HOME", "SWING", "ARM", "GO", "DAMP", "JOG", "PULSE", "INIT", "WHEEL"};
  for (const char* m : kMotion) {
    if (c.startsWith(m) && (int32_t)(millis() - stopHoldUntilMs) < 0) {
      web::con.printf("%s refused: sent within 1 s of a STOP.\n", m);
      return;
    }
  }
  if (c == "HELP") {
    help();
  } else if (c == "STATUS") {
    status();
  } else if (c.startsWith("MODE ")) {
    const char m = c.charAt(5);
    const mc::Mode mm = m == 'B' ? mc::Mode::B_CART : (m == 'C' ? mc::Mode::C_BOTH : mc::Mode::A_WHEEL);
    if (ctl.setMode(mm, z, &why)) {
      saveSettings();
      web::con.printf("Mode %s.\n", mc::modeName(mm));
    } else {
      web::con.printf("MODE rejected: %s\n", why);
    }
  } else if (c.startsWith("RAIL ")) {
    if (!stillOrSay("RAIL")) return;
    cfg.railFitted = c.substring(5).toInt() != 0;
    ctl.unhome();
    saveSettings();
    status();
  } else if (c == "INIT") {
    if (!stillOrSay("INIT")) return;
    if (ctl.state() == mc::State::FAULT || !z.plusOk) {
      web::con.println("INIT rejected: CLEAR the fault first (needs 24 V on and the E-stop released).");
      return;
    }
    if (!z.pivotOk || fabsf(z.thetaDot) > ctl.limits.hangRate || (z.zeroValid && !ctl.hangingStill(z))) {
      web::con.println("INIT rejected: let the pendulum hang still (the wheel wiggles).");
      return;
    }
    autoStart.cancel();
    web::con.println(wheelInit(true) ? "INIT ok (alignment stored), wheel off." : "INIT failed.");
  } else if (c == "ZERO") {
    if (!stillOrSay("ZERO")) return;
    if (!z.pivotOk) {
      web::con.println("ZERO rejected: pivot encoder not readable.");
      return;
    }
    cfg.pivotZeroDeg = pivotRawDeg;
    cfg.zeroValid = true;
    saveSettings();
    web::con.println("Upright stored in flash.");
  } else if (c == "HOME") {
    if (!cart || !cfg.railFitted) {
      web::con.println("HOME rejected: no rail (RAIL 1 to enable).");
      return;
    }
    startHome();
  } else if (c == "SWING" || c == "ARM") {
    if (ctl.request(c == "SWING" ? mc::Request::SWING : mc::Request::ARM, z, &why)) {
      autoStart.arm();
      web::con.printf("%s: mode %s.\n", c.c_str(), mc::modeName(ctl.mode()));
    } else {
      web::con.printf("%s rejected: %s\n", c.c_str(), why);
    }
  } else if (c == "STOP") {
    stopAll("Stopped (demo loop off until the next GO).");
  } else if (c == "CLEAR") {
    if (ctl.request(mc::Request::CLEAR, z, &why)) web::con.println("Cleared; outputs off.");
    else web::con.printf("CLEAR rejected: %s\n", why);
  } else if (c.startsWith("JOG ")) {
    if (!cart || !stillOrSay("JOG")) return;
    if (!ctl.request(mc::Request::JOG, z, &why)) {
      web::con.printf("JOG rejected: %s\n", why);
      return;
    }
    const float mm = constrain(c.substring(4).toFloat(), -100.0f, 100.0f);
    const float target = constrain(z.x + mm / 1000.0f, -ctl.limits.cartSoft, ctl.limits.cartSoft);
    cart->setSpeedInHz(static_cast<uint32_t>(0.1f * hw::kStepsPerMeter));
    cart->setAcceleration(static_cast<int32_t>(1.0f * hw::kStepsPerMeter));
    jogTarget = static_cast<int32_t>(target * hw::kStepsPerMeter);
    jogDeadlineMs = millis() + 1000 + static_cast<uint32_t>(fabsf(target - z.x) / 0.1f * 1000.0f);
    if (cart->moveTo(jogTarget) != MOVE_OK) {
      ctl.trip("stepper refused the jog");
      web::con.println("JOG failed: the stepper library refused the move.");
    }
  } else if (c.startsWith("PULSE ")) {
    if (!stillOrSay("PULSE")) return;
    ctl.setPulseVolt(constrain(c.substring(6).toFloat(), -6.0f, 6.0f));
    if (!ctl.request(mc::Request::PULSE, z, &why)) web::con.printf("PULSE rejected: %s\n", why);
  } else if ((c == "SIGNP" || c == "SIGNW" || c == "SIGNX") && !stillOrSay(c.c_str())) {
    return;
  } else if (c == "SIGNP") {
    cfg.pivotSign = -cfg.pivotSign;  // the turn counter runs on the raw angle: not affected
    cfg.zeroValid = false;
    saveSettings();
    web::con.println("Pivot sign flipped; ZERO again.");
  } else if (c == "SIGNW") {
    cfg.wheelSign = -cfg.wheelSign;
    saveSettings();
    status();
  } else if (c == "SIGNX") {
    if (cart) {
      cfg.cartDirHighUp = !cfg.cartDirHighUp;
      cart->setDirectionPin(pins::kDir, cfg.cartDirHighUp);
      saveSettings();
      ctl.unhome();
      web::con.println("Cart direction flipped; HOME again.");
    }
  } else if (c.startsWith("SET ")) {
    const int sp = c.indexOf(' ', 4);
    const String name = sp > 0 ? c.substring(4, sp) : "";
    const String num = sp > 0 ? c.substring(sp + 1) : "";
    char* end = nullptr;
    const float val = strtof(num.c_str(), &end);
    if (num.length() == 0 || end == num.c_str() || *end != '\0' || !isfinite(val)) {
      web::con.println("SET rejected: not a number.");
      return;
    }
    for (int i = 0; i < kTunables; ++i) {
      if (name.equalsIgnoreCase(tunables[i].name)) {
        const Tunable& t = tunables[i];
        if (t.limit && !stillOrSay("SET (safety limit)")) return;  // gains any time: that is how you tune
        if (val < t.lo || val > t.hi) {
          web::con.printf("SET rejected: %s must be %g..%g\n", t.name, t.lo, t.hi);
          return;
        }
        const float old = *t.v;
        *t.v = val / t.scale;
        if (const char* bad = tunablesInconsistent()) {
          *t.v = old;
          web::con.printf("SET rejected: %s\n", bad);
          return;
        }
        web::con.printf("%s = %g (read back %g; this power-up, SAVEGAINS to keep)\n", t.name, val, *t.v * t.scale);
        return;
      }
    }
    web::con.println("SET name value; names: see GAINS.");
  } else if (c == "GAINS") {
    for (int i = 0; i < kTunables; ++i)
      web::con.printf("%s=%g%s", tunables[i].name, *tunables[i].v * tunables[i].scale, i % 4 == 3 ? "\n" : "  ");
    web::con.println();
  } else if (c == "SAVEGAINS" || c == "RESETGAINS") {
    if (!stillOrSay(c.c_str())) return;
    const bool reset = c == "RESETGAINS";
    prefs.begin("momentum", false);
    for (int i = 0; i < kTunables; ++i) {
      if (reset) {
        *tunables[i].v = tunableDefaults[i];
        prefs.remove(tunables[i].name);
      } else {
        prefs.putFloat(tunables[i].name, *tunables[i].v);
      }
    }
    prefs.putUChar("gWheel", static_cast<uint8_t>(wheelD));
    prefs.end();
    web::con.println(reset ? "Gains back to the built-in defaults." : "Gains saved to flash.");
  } else if (c.startsWith("WHEEL ")) {
    if (!stillOrSay("WHEEL")) return;
    const int d = c.substring(6).toInt();
    if (!wheelKnown(d)) {
#ifdef MOMENTUM_LEAN
      web::con.println("Lean build: only WHEEL 100 (all-printed, no ring)");
#else
      web::con.println("WHEEL 85 or WHEEL 100");
#endif
      return;
    }
    // The whole set at once; tuned values saved for the other wheel are dropped (RESETGAINS), FOC alignment kept
    // (same motor). The upright zero changes with the wheel's mass: ZERO again.
    for (int i = 0; i < kTunables; ++i) *tunables[i].v = tunableDefaults[i];
    applyWheelSet(d);
    for (int i = 0; i < kTunables; ++i) tunableDefaults[i] = *tunables[i].v;
    prefs.begin("momentum", false);
    for (int i = 0; i < kTunables; ++i) prefs.remove(tunables[i].name);
    prefs.putUChar("wheel", static_cast<uint8_t>(d));
    prefs.putUChar("gWheel", static_cast<uint8_t>(d));
    prefs.end();
    cfg.zeroValid = false;
    saveSettings();
    web::con.printf("Flywheel %d: whole gain set (A, B, C, mgl, jp) switched, saved tuning dropped. ZERO again.\n", d);
  } else if (c == "UNWOUND") {
    if (!stillOrSay("UNWOUND")) return;
    if (ctl.confirmUnwound(z, &why)) web::con.println("Arm turn counter = 0 (you confirmed the cable hangs straight).");
    else web::con.printf("UNWOUND rejected: %s\n", why);
  } else if (c.startsWith("WIFI ")) {
    cfg.wifi = c.substring(5).toInt() != 0;
    saveSettings();
    web::con.printf("Wi-Fi hotspot %s after the next power-up.\n", cfg.wifi ? "on" : "off");
  } else if (c.startsWith("UI ")) {
    cfg.gestures = c.substring(3).toInt() != 0;
    saveSettings();
    web::con.printf("Gestures %s.\n", cfg.gestures ? "on" : "off");
  } else if (c.startsWith("LOOP ")) {
    cfg.demoLoop = c.substring(5).toInt() != 0;
    autoStart.loop = cfg.demoLoop;
    saveSettings();
    web::con.printf("Demo loop %s.\n", cfg.demoLoop ? "on" : "off");
  } else if (c == "GO") {
    autoStart.go();
    web::con.println(ctl.turnsKnown() ? "GO: hands off." : "GO: hands off (arm turn count unknown: UNWOUND first or it will stop).");
  } else if (c == "DAMP") {
    web::con.println(ctl.request(mc::Request::DAMP, z, &why) ? "Damping." : why);
  } else if (c.startsWith("TEL ")) {
    telemetry = c.substring(4).toInt() != 0;
  } else if (c.length()) {
    web::con.println("Unknown command, try HELP.");
  }
}

void publishWeb() {
  static uint32_t last = 0;
  if (millis() - last < 50) return;
  last = millis();
  web::Snapshot s;
  s.ms = millis();
  s.mode = mc::modeName(ctl.mode())[0];
  strncpy(s.state, mc::stateName(ctl.state()), sizeof(s.state) - 1);
  strncpy(s.fault, ctl.fault(), sizeof(s.fault) - 1);
  s.thetaDeg = z.theta * RAD_TO_DEG;
  s.rateDps = z.thetaDot * RAD_TO_DEG;
  s.xMm = z.x * 1000.0f;
  s.xDot = z.xDot;
  s.omega = z.omega;
  s.volt = cmd.wheelVolt;
  s.accel = cmd.cartAccel;
  s.zeroOk = cfg.zeroValid;
  s.focOk = focReady;
  s.rail = cfg.railFitted;
  s.homed = ctl.homed();
  s.minusOk = z.minusOk;
  s.plusOk = z.plusOk;
  s.turnsKnown = ctl.turnsKnown();
  s.turns = ctl.turns();
  s.still = still();
  s.gestures = cfg.gestures;
  s.loop = cfg.demoLoop;
  web::publish(s);
}

void readSerial() {
  char buf[64];
  while (web::nextCommand(buf, sizeof(buf))) {
    web::con.printf("> %s\n", buf);
    handle(String(buf));
  }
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

// ------------------------------------------------------------------ hands-free UI
void runUi(float dt) {
  if (cfg.gestures) {
    switch (ui.update(z, ctl.state(), dt)) {
      case mc::UiAction::NEXT_MODE: {
        const char* why;
        const mc::Mode m = mc::nextMode(ctl.mode(), z.cartPresent);
        mc::Measurement hang = z;  // the arm is held out on purpose: judge "still" only
        hang.theta = PI;
        if (ctl.state() == mc::State::FAULT) {
          if (!ctl.faultRetryable() || ctl.permitLost()) {
            web::con.printf("Gesture ignored: fault \"%s\" needs CLEAR from the phone.\n", ctl.fault());
            break;
          }
          ctl.request(mc::Request::CLEAR, z, &why);
        }
        if (ctl.setMode(m, hang, &why)) {
          saveSettings();
          web::con.printf("Gesture: mode %s.\n", mc::modeName(m));
        }
        break;
      }
      case mc::UiAction::GO: {
        // A person is at the machine holding the arm: that counts as "the cable hangs straight" (Operation_Guide).
        const char* why;
        if ((int32_t)(millis() - stopHoldUntilMs) < 0) break;  // same 1 s hold after STOP as the commands
        if (!ctl.turnsKnown() && !ctl.confirmUnwound(z, &why)) {
          web::con.printf("Gesture GO ignored: %s\n", why);
          break;
        }
        autoStart.go();
        web::con.println("Gesture: GO, hands off.");
        break;
      }
      default:
        break;
    }
  }
  switch (autoStart.update(ctl, z, dt)) {
    case mc::AutoAction::DO_INIT:
      if (cfg.focDir == 0 || cfg.focZero == NOT_SET) {  // would wiggle the wheel: only by hand (INIT)
        web::con.println("Auto: the wheel has no stored alignment. Send INIT by hand first (arm hanging still).");
        focReady = false;  // AutoStart sees INIT failed and gives up
      } else {
        web::con.println(wheelInit(false) ? "Auto: wheel ready." : "Auto: wheel INIT failed.");
      }
      break;
    case mc::AutoAction::DO_HOME:
      startHome(true);  // AutoStart has already moved the controller to HOMING
      break;
    case mc::AutoAction::NEEDS_MANUAL_HOME:
      web::con.println("Auto: the cart has no valid HOME. Put the centring gauge in, push the cart against it, "
                       "take the gauge out, send HOME, then GO again.");
      break;
    case mc::AutoAction::STARTED:
      web::con.printf("Auto: swing-up, mode %s.\n", mc::modeName(ctl.mode()));
      break;
    case mc::AutoAction::GAVE_UP:
      web::con.printf("Auto: stopped (%s).\n", ctl.fault());
      break;
    default:
      break;
  }
}

// ------------------------------------------------------------------ main
void setup() {
  pinMode(pins::kWheelEnable, OUTPUT);
  digitalWrite(pins::kWheelEnable, LOW);
#ifdef MOMENTUM_LEAN
  pinMode(pins::kVmSense, INPUT_PULLUP);  // plus the module pull-up; a loose output wire reads "no 24 V"
#else
  pinMode(pins::kMinusSw, INPUT_PULLUP);  // plus the external 10 k pull-up + 100 nF at the optocoupler
  pinMode(pins::kPlusSw, INPUT_PULLUP);
#endif
  Serial.begin(115200);
  delay(500);
#ifdef MOMENTUM_LEAN
  homing.manualZero = true;
  autoStart.manualHome = true;   // GO / LOOP never set the manual origin by themselves
  ctl.limits.cartSpeed = 0.5f;   // lean_results.md: bus stays <= 25.9 V with the 2200 uF capacitor at this speed
  ctl.limits.wheelTrip = 70.0f;  // swing-up peaks ~50 rad/s (Ø100 printed wheel, 5 V); 70 caps the regen bound (lean_results §3)
  ctl.gains.swingVolt = 5.0f;
  ctl.gains.swingAccel = 5.0f;
#endif
  loadSettings();
  web::begin(cfg.wifi);

  autoStart.loop = cfg.demoLoop;

  wheelBus.begin(pins::kWheelSda, pins::kWheelScl, hw::kI2cHz);
  pivotBus.begin(pins::kPivotSda, pins::kPivotScl, hw::kI2cHz);
  wheelSensor.init(&wheelBus);
  wheel.linkSensor(&wheelSensor);
  wheelDriver.voltage_power_supply = hw::kSupplyVoltage;
  wheelDriver.voltage_limit = hw::kDriverPhaseLimit;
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
    cart->setForwardPlanningTimeInMs(hw::kStepPlanMs);
    cart->setAcceleration(static_cast<int32_t>(1.0f * hw::kStepsPerMeter));
    cart->setSpeedInHz(static_cast<uint32_t>(0.1f * hw::kStepsPerMeter));
  }

  const char* why;
  sense(hw::kControlUs * 1e-6f);
  ctl.setMode(static_cast<mc::Mode>(cfg.mode > 2 ? 0 : cfg.mode), z, &why);

  web::con.println("\nMomentum pendulum, three modes. Outputs are OFF. Type HELP.");
  web::con.printf("pivot=%s wheelEnc=%s rail=%s -X=%s +X/estop=%s stepper=%s\n", z.pivotOk ? "OK" : "FAIL",
                wheelSensor.currWireError == 0 ? "OK" : "FAIL", cfg.railFitted ? "yes" : "no",
                z.minusOk ? "closed" : "OPEN", z.plusOk ? "closed" : "OPEN", cart ? "OK" : "FAIL");
  web::con.println("Arm turn count unknown after power-up: look that the arm cable hangs straight, then UNWOUND\n"
                   "(or use the GO gesture, which counts as that check).");
  if (cfg.wifi) web::con.printf("Phone: join Wi-Fi %s (password momentum), open http://192.168.4.1\n", web::ssid());
  status();
}

void loop() {
  if (web::otaBusy()) {  // flashing over Wi-Fi (only ever started while still()): hold everything off
    if (ctl.state() != mc::State::SAFE && ctl.state() != mc::State::FAULT) {
      const char* why = nullptr;
      ctl.request(mc::Request::STOP, z, &why);
    }
    autoStart.disarm();
    homing.abort();
    allStop();
    delay(5);
    return;
  }
  if (web::takeStop()) {  // the phone's STOP skips the command queue ...
    stopAll("STOP (phone).");
    web::flushCommands();  // ... and drops what was queued before it (an old GO / HOME must not run after it)
  }
  readSerial();
  if (focReady) wheel.loopFOC();

  const uint32_t now = micros();
  if (now - lastControlUs >= hw::kControlUs) {
    float dt = (now - lastControlUs) * 1e-6f;
    if (lastControlUs == 0) dt = hw::kControlUs * 1e-6f;
    lastControlUs = now;
    sense(dt);
    const mc::State before = ctl.state();
    if (before != mc::State::SAFE && before != mc::State::FAULT && before != mc::State::READY) dtMax = fmaxf(dtMax, dt);
    cmd = ctl.step(z);  // every state: the safety checks run while homing / jogging / idle too
    const mc::State s = ctl.state();
    if (s == mc::State::FAULT && before != mc::State::FAULT) {
      web::con.printf("FAULT: %s\n", ctl.fault());
      homing.abort();
    }
    // Third review P0-01: checked EVERY period, not only on entering FAULT. A permit that opens while a fall is
    // already latched still drops the queue and ends the demo loop; any later non-retryable cause disarms too.
    if (!z.plusOk || ctl.permitLost()) {
      cartDrop();
      homing.abort();
      if (autoStart.armed() || autoStart.busy()) {
        autoStart.disarm();
        web::con.println("Stop permit lost: demo loop off. Release the E-stop, CLEAR, then GO again.");
      }
    }
    if (s == mc::State::FAULT && !ctl.faultRetryable()) autoStart.disarm();
    if (s == mc::State::HOMING) {
      wheelOff();
      homeTick(dt);
    } else if (s == mc::State::JOGGING) {
      wheelOff();
      jogTick();
    } else if (s == mc::State::SWINGUP || s == mc::State::BALANCE || s == mc::State::DAMPING || s == mc::State::PULSE) {
      applyWheel(cmd);
      applyCart(cmd);
    } else {
      allStop();
    }
    float dTh;
    if (ctl.takePulseResult(&dTh))
      web::con.printf("PULSE: theta moved %.1f deg (V>0 should give a negative change).\n", dTh * RAD_TO_DEG);
    runUi(dt);
  }

  web::setOtaAllowed(still());
  publishWeb();
  if (telemetry && millis() - lastTelemetryMs >= hw::kTelemetryMs) {
    lastTelemetryMs = millis();
    Serial.printf("T,%lu,%s,%s,%.2f,%.1f,%.1f,%.3f,%.1f,%.2f,%.2f\n", millis(), mc::modeName(ctl.mode()),
                  mc::stateName(ctl.state()), z.theta * RAD_TO_DEG, z.thetaDot * RAD_TO_DEG, z.x * 1000.0f, z.xDot,
                  z.omega, cmd.wheelVolt, cmd.cartAccel);
  }
}
