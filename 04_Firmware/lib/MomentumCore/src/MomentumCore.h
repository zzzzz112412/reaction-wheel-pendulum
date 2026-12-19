// MomentumCore: hardware-independent controller for the three-mode pendulum.
//
//   Mode A  cart held still, reaction wheel balances      (= project 1)
//   Mode B  wheel driver off, cart swings up and balances (cart-pole)
//   Mode C  cart swings up, cart + wheel balance together
//
// Pure C++ (no Arduino), so it is unit-tested on a PC: see test/host/.
// Units are SI. Sign conventions (01_Docs/Rail_Interface.md, cart_sim.py):
//   theta  pendulum angle from upright, + when tipped towards +X   [rad]
//   x      cart position, + towards +X, 0 = centre of travel        [m]
//   omega  wheel speed relative to the arm                          [rad/s]
//   U      wheel voltage, U > 0 pushes a positive theta back        [V]
//   u      cart acceleration, + towards +X                          [m/s^2]
// Gains come from 01_Docs/calc/cart_sim.py (B, C) and pendulum_sizing.py (A).
#pragma once

#include <stdint.h>

namespace mc {

enum class Mode : uint8_t { A_WHEEL, B_CART, C_BOTH };
enum class State : uint8_t { SAFE, HOMING, READY, SWINGUP, BALANCE, FAULT, DAMPING };

const char* modeName(Mode m);
const char* stateName(State s);

struct Measurement {
  float theta = 0.0f;
  float thetaDot = 0.0f;
  float omega = 0.0f;
  float x = 0.0f;
  float xDot = 0.0f;
  bool pivotOk = false;     // pivot encoder read OK this cycle
  bool wheelOk = false;     // wheel encoder / FOC healthy
  bool focReady = false;    // wheel FOC alignment done
  bool zeroValid = false;   // upright zero known
  bool cartPresent = true;  // false = no rail (fixed base); B/C refused
  bool homed = false;       // cart position known
  bool limitOk = true;      // both NC limit switches closed
};

struct Command {
  bool wheelEnable = false;
  float wheelVolt = 0.0f;
  bool cartEnable = false;  // false = stepper stops and holds
  float cartAccel = 0.0f;
};

struct Gains {
  // Mode A:  U = kA . [theta, thetaDot, omega]
  float kA[3] = {52.13f, 5.347f, 0.1333f};   // Ø85 flywheel (calc/flywheel_small_study.py)
  // Mode B:  u = -kB . [theta, thetaDot, x, xDot]
  // B/C are delay-robust (12-19 external review): stable with 0-24 ms of stepper latency in the linear
  // model incl. the thetaDot filter; the old pure-LQR gains went unstable from 2 ms and chattered at the
  // 15 m/s^2 limit. calc/cart_sim.py gains() / flywheel_small_study.py, Ø85 flywheel.
  float kB[4] = {-51.2f, -5.3f, -64.1f, -23.8f};
  // Mode C:  [u, U] = -kC . [theta, thetaDot, x, xDot, omega]
  float kC[2][5] = {{-38.88f, -4.751f, 41.88f, -26.32f, -0.1779f},
                    {-71.29f, -6.772f, -156.0f, -40.3f, -0.1553f}};
  // Swing-up
  float swingAccel = 6.0f;     // m/s^2, cart pumping (B, C)
  float swingVolt = 6.5f;      // V, wheel pumping (A): gentle, ~5 pumps, ~3.5 s with the Ø85 wheel
  float centerKp = 40.0f;      // keeps the cart near x = 0 while pumping
  float centerKd = 10.0f;
  float holdKp = 60.0f;        // mode A: cart position hold (if not locked)
  float holdKd = 15.0f;
  // Damping (bring a swinging pendulum to rest before a new swing-up)
  float dampAccel = 3.0f;      // m/s^2 max, cart (B, C)
  float dampCartK = 1.5f;      // m/s^2 per rad/s of thetaDot*cos(theta)
  float dampCenterKp = 8.0f;   // soft centring while damping (the stiff one fights the damping)
  float dampCenterKd = 8.0f;
  float dampVolt = 3.0f;       // V max, wheel (A)
  float dampWheelK = 1.0f;     // V per rad/s
  float dampTimeout = 30.0f;   // s, then give up (SAFE)
};

struct Limits {
  float wheelVolt = 12.0f;        // |U| max (balance peaks only; pumping uses swingVolt)
  float cartAccel = 15.0f;        // |u| max
  float cartSpeed = 1.0f;         // |xDot| max (also set in the stepper driver)
  float cartSoft = 0.140f;        // |x| soft limit
  float cartStop = 0.145f;        // where a braking cart must have stopped by. 12-19: the limit switches
                                  // (on the cart, pressed by rail-end cams) trip at 0.150 +- 0.003, the rubber
                                  // bumpers touch at 0.157 and the hard stop is 0.160.
  float brakeAccel = 15.0f;       // m/s^2 the stepper brakes with after a trip (= cartAccel)
  float cartLatency = 0.006f;     // s from a stop command to the belt slowing: step queue (4 ms forward planning)
                                  // + one 2 ms control period. 12-19 external review: the brake prediction ignored it.
  float catchAngle = 0.436f;      // 25 deg: swing-up -> balance
  float tripAngle = 0.524f;       // 30 deg: balance fault
  float armAngle = 0.140f;        // 8 deg: manual ARM from hand-held upright
  float armRate = 0.61f;          // 35 deg/s
  float hangAngle = 0.087f;       // 5 deg from straight down counts as hanging
  float hangRate = 0.35f;         // 20 deg/s
  float wheelTrip = 120.0f;       // rad/s (12 V no-load ≈ 125; Ø85 needs more speed than Ø120 for the same momentum)
  float pumpEnergyMargin = 1.02f; // pump until E >= margin * E_top (mode A)
  float mgl = 0.1195f;            // N m       (V3 arm + Ø85 flywheel)
  float jp = 1.431e-3f;           // kg m^2
  float controlPeriod = 0.002f;   // s, step() rate
  // The arm cable has ~25 cm of slack: it takes about two full turns of the arm before it pulls tight.
  // turns() counts whole-arm rotations since power-up (the encoder is absolute, so hand unwinding is
  // tracked too). Past maxTurns: fault; starting needs |turns| <= maxTurns - 0.5. 12-19 external review #4.
  float maxTurns = 1.5f;
};

enum class Request : uint8_t { HOME_DONE, HOME_START, SWING, ARM, STOP, CLEAR, DAMP };

class Controller {
 public:
  Gains gains;
  Limits limits;

  Mode mode() const { return mode_; }
  State state() const { return state_; }
  const char* fault() const { return fault_; }

  // Mode can only change while nothing is moving (SAFE/READY) and the
  // pendulum hangs still, so a switch never happens mid-motion.
  bool setMode(Mode m, const Measurement& z, const char** why);
  bool request(Request r, const Measurement& z, const char** why);

  // Call at a fixed rate (500 Hz). Returns the actuator command.
  Command step(const Measurement& z);

  // Energy relative to upright: 0 at the top at rest, -2 mgl hanging still.
  float energy(const Measurement& z) const;
  bool hangingStill(const Measurement& z) const;
  void trip(const char* why);

  // Arm rotations since power-up (+ = theta increasing). Power up with the cable hanging straight.
  float turns() const { return turns_; }
  void resetTurns() { turns_ = 0.0f; }

 private:
  Command swingup(const Measurement& z);
  Command balance(const Measurement& z);
  Command cartHold(const Measurement& z) const;
  Command damp(const Measurement& z);
  bool needsCart() const { return mode_ != Mode::A_WHEEL; }

  Mode mode_ = Mode::A_WHEEL;
  State state_ = State::SAFE;
  const char* fault_ = "none";
  float dampT_ = 0.0f;
  float turns_ = 0.0f;
  float prevTh_ = 0.0f;
  bool haveTh_ = false;
};

// ---------------------------------------------------------------- gesture UI
// Lets the machine run without a laptop: the pendulum itself is the button.
// From hanging still, push the arm out to one side (20..70 deg off the bottom)
// and hold it still there for holdTime:
//   +X side (towards the bearing block / stepper motor)  ->  NEXT_MODE
//   -X side                                               ->  GO (start)
// One action per gesture: the arm must come back near the bottom before the
// next one counts. Only active while nothing moves (SAFE / READY / FAULT) and
// the upright zero is known.
enum class UiAction : uint8_t { NONE, NEXT_MODE, GO };

class GestureUi {
 public:
  float holdTime = 1.0f;    // s
  float minOffset = 0.35f;  // 20 deg off the bottom
  float maxOffset = 1.22f;  // 70 deg
  float stillRate = 0.35f;  // 20 deg/s
  float rearm = 0.17f;      // back within 10 deg of the bottom re-arms

  UiAction update(const Measurement& z, State s, float dt);
  float progress() const { return holdTime > 0.0f ? t_ / holdTime : 0.0f; }  // 0..1 while holding
  int side() const { return side_; }  // +1, -1, 0
  void reset() { t_ = 0.0f; side_ = 0; latched_ = true; }

 private:
  float t_ = 0.0f;
  int side_ = 0;
  bool latched_ = true;  // start latched: the arm has to be seen at the bottom first
};

// Next mode in the A -> B -> C cycle; B and C are skipped without a rail.
Mode nextMode(Mode m, bool cartPresent);

// ---------------------------------------------------------------- auto start
// Runs the start-up chain after a GO gesture (or after a fall in demo loop):
// hands-off pause -> CLEAR -> wheel INIT if needed -> HOME if needed ->
// actively damp the swing (DAMPING) -> hang still -> SWING. INIT and HOME are
// hardware jobs, so update() returns what the hardware layer has to do next.
enum class AutoAction : uint8_t { NONE, DO_INIT, DO_HOME, STARTED, GAVE_UP };

class AutoStart {
 public:
  float handsOff = 1.0f;    // s after the gesture before anything moves
  float settle = 0.5f;      // s hanging still before the swing-up
  bool loop = false;        // demo loop: start again after "fell over"
  int maxRetries = 5;       // consecutive falls before the loop gives up
  float goodRun = 10.0f;    // s of balance that resets the retry count

  void go() { step_ = Step::HANDS_OFF; t_ = 0.0f; }
  void cancel() { step_ = Step::IDLE; t_ = 0.0f; }
  bool busy() const { return step_ != Step::IDLE; }
  AutoAction update(Controller& c, const Measurement& z, float dt);

 private:
  enum class Step : uint8_t { IDLE, HANDS_OFF, INIT, HOME, DAMP };
  Step step_ = Step::IDLE;
  float t_ = 0.0f, balanceT_ = 0.0f;
  int retries_ = 0;
};

// True only for faults a gesture or the demo loop may clear by itself ("fell over").
bool faultIsRetryable(const char* why);
float clampf(float v, float lo, float hi);
float wrapPi(float a);

}  // namespace mc
