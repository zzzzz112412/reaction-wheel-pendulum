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
//
// 12-19 (second external review): the safety checks run in EVERY state, not only while balancing;
// the -X (home) switch and the +X switch / stop permit are two separate inputs; homing, jogging and the
// wheel test pulse are states of their own (Homing below is host-tested), and the arm turn counter runs on
// the raw encoder angle, becomes "unknown" after a reading gap or a power-up, and needs a person to confirm.
// 12-19 (third review): a lost stop permit is LATCHED (only a person's CLEAR ends it, the demo loop / gestures
// never), a second cause while already in FAULT makes the fault non-retryable, homing waits for the arm to be
// still before the direction test and touches the -X switch twice, timers run on the measured period, the
// brake prediction integrates every queued command, and the wheel checks follow the wheel actually in use.
#pragma once

#include <stdint.h>

namespace mc {

enum class Mode : uint8_t { A_WHEEL, B_CART, C_BOTH };
enum class State : uint8_t { SAFE, HOMING, READY, SWINGUP, BALANCE, FAULT, DAMPING, JOGGING, PULSE };

const char* modeName(Mode m);
const char* stateName(State s);

struct Measurement {
  float theta = 0.0f;
  float thetaDot = 0.0f;
  float omega = 0.0f;
  float x = 0.0f;
  float xDot = 0.0f;
  float pivotRaw = 0.0f;    // raw pivot encoder angle [rad], not touched by ZERO / SIGNP (turn counter)
  float dt = 0.002f;        // time since the previous step() [s] (loop-late guard)
  bool pivotOk = false;     // pivot encoder read OK this cycle
  bool wheelOk = false;     // wheel encoder / FOC healthy
  bool focReady = false;    // wheel FOC alignment done
  bool zeroValid = false;   // upright zero known
  bool cartPresent = true;  // false = no rail (fixed base); B/C refused
  bool minusOk = true;      // -X switch closed (IO15). Open = cart at -X end, or its wire is broken
  bool plusOk = true;       // +X switch closed AND stop permit present (IO4): open = +X end, E-stop, 24 V off or wire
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
  // B/C are delay-robust: designed against 0-24 ms of stepper latency in the linear model with the
  // firmware's thetaDot filter AND (mode C) the 10 ms wheel-speed filter. calc/flywheel_small_study.py.
  // 12-19 second review: re-optimised with the wheel filter and over 0-24 ms (worst |eig| of these 4-digit values B 0.98964, C 0.97875;
  // the previous set reached 1.001 at 24 ms in mode C once the wheel filter was modelled).
  float kB[4] = {-44.64f, -4.685f, -37.18f, -17.29f};
  // Mode C:  [u, U] = -kC . [theta, thetaDot, x, xDot, omega]
  float kC[2][5] = {{-34.93f, -5.547f, 29.48f, -24.30f, -0.1608f},
                    {-84.35f, -8.762f, -160.9f, -56.01f, -0.2007f}};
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
  // 12-19 (second review): 1.0 -> 0.7 m/s. Swing-up at 6 m/s^2 peaks at ~0.55 m/s, so 0.7 costs nothing, and the
  // energy a coasting cart (E-stop = driver off) brings into the end damper drops from 0.37 J to 0.18 J.
  float cartSpeed = 0.7f;         // |xDot| max (also set in the stepper driver)
  float cartSoft = 0.140f;        // |x| soft limit
  float cartStop = 0.145f;        // where a braking cart must have stopped by. The switches trip at 150 +- 2,
                                  // the RB0806 dampers touch at 154.2, the hard stop is 160.
  float brakeAccel = 15.0f;       // m/s^2 the stepper brakes with after a trip (= cartAccel)
  float cartLatency = 0.010f;     // s from a command to the belt following it: 4 ms forward planning + RMT queue +
                                  // one 2 ms control period, plus margin for Wi-Fi jitter (loop-late trips at 8 ms).
  float cartMargin = 0.002f;      // m, position error + switch tolerance kept in reserve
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
  float lateTrip = 0.008f;        // s: a control period longer than this while running = fault
  float swingTimeout = 15.0f;     // s: swing-up that has not caught by then = fault (cable, friction, wrong gains)
  // The arm cable has ~25 cm of slack: about two full turns of the arm before it pulls tight.
  // Past maxTurns: fault; starting needs |turns| <= maxTurns - 0.5 and a KNOWN count.
  float maxTurns = 1.5f;
  float turnsLostAfter = 0.1f;    // s without a pivot reading -> count unknown (half a turn needs > 31 rad/s)
  float pulseOn = 0.2f, pulseWait = 0.15f;  // s: PULSE test
};

enum class Request : uint8_t { HOME_DONE, HOME_START, SWING, ARM, STOP, CLEAR, DAMP, JOG, JOG_DONE, PULSE };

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
  void setPulseVolt(float v) { pulseVolt_ = v; }

  // Call at a fixed rate (500 Hz), in EVERY state (also while homing / jogging). Returns the actuator command.
  Command step(const Measurement& z);

  // Energy relative to upright: 0 at the top at rest, -2 mgl hanging still.
  float energy(const Measurement& z) const;
  bool hangingStill(const Measurement& z) const;
  void trip(const char* why);

  // Cart position is known (homed). Lost on any fault with the rail fitted, any limit / permit loss,
  // RAIL or SIGNX changes. Only HOME sets it.
  bool homed() const { return homed_; }
  void unhome() { homed_ = false; }

  // Arm rotations since the count was confirmed (sign follows the raw encoder). Unknown after power-up
  // and after > turnsLostAfter without a pivot reading.
  float turns() const { return turns_; }
  bool turnsKnown() const { return turnsKnown_; }
  // A person confirms the arm cable hangs straight: arm within 75 deg of the bottom and still. Returns false if not.
  bool confirmUnwound(const Measurement& z, const char** why);

  // PULSE result: theta change [rad] of the last completed pulse; true once per completed pulse.
  bool takePulseResult(float* dTheta);

  // Latched when the +X / stop-permit input opened at ANY time (E-stop, 24 V off), whatever the state.
  // The hardware layer drops the step queue at once. Only a manual CLEAR (phone / serial) ends the latch;
  // the demo loop and the gestures refuse to clear it.
  bool permitLost() const { return permitLost_; }
  // The demo loop / a gesture may clear this fault by itself: the only cause since the last CLEAR was
  // "fell over" (any later cause, also one raised while already in FAULT, makes it false).
  bool faultRetryable() const { return state_ == State::FAULT && retryable_; }

 private:
  Command swingup(const Measurement& z);
  Command balance(const Measurement& z);
  Command cartHold(const Measurement& z) const;
  Command damp(const Measurement& z);
  Command pulse(const Measurement& z);
  bool needsCart() const { return mode_ != Mode::A_WHEEL; }
  void track(const Measurement& z);
  bool supervise(const Measurement& z);
  const char* inputsBad(const Measurement& z) const;

  Mode mode_ = Mode::A_WHEEL;
  State state_ = State::SAFE;
  State pulseReturn_ = State::SAFE;
  const char* fault_ = "none";
  float dampT_ = 0.0f, swingT_ = 0.0f, pulseT_ = 0.0f;
  float pulseVolt_ = 0.0f, pulseTh0_ = 0.0f, pulseResult_ = 0.0f;
  bool pulseDone_ = false;
  float turns_ = 0.0f, prevRaw_ = 0.0f, lostT_ = 0.0f;
  bool haveRaw_ = false, turnsKnown_ = false;
  bool homed_ = false, permitLost_ = false, retryable_ = false;
  // Cart commands issued but not yet executed by the stepper (newest last): the brake prediction plays
  // them back in order instead of assuming the newest one for the whole latency (third review P0-07).
  static const int kQ = 16;
  float accelHist_[kQ] = {};
  int histN_ = 0;
  void pushAccel(float a);
  void clearAccel() { histN_ = 0; }
  float brakeEnd(const Measurement& z) const;
};

// ---------------------------------------------------------------- homing
// Host-testable homing sequence. The hardware layer calls update() every control period while the
// controller is in HOMING and carries out the returned operation on the stepper. It reports `running`
// (the stepper still moves) and `rejected` (the stepper library refused the LAST operation: any refusal fails).
//   (STILL)    no operation: wait until the hanging arm is still (theta range < stillRange for stillTime),
//              so a residual swing can not fake or hide the direction response (third review P0-02)
//   DIR_TEST   move dirTestDist towards -X (dirTestSpeed, dirTestAccel): the hanging pendulum must swing
//              towards +X (theta goes down). Wrong way = DIR or pivot sign reversed: stop before the seek.
//   SEEK       run towards -X at seekSpeed until the -X switch opens (at most seekMaxDist)
//   STOP       decelerate to a stop
//   CREEP_PLUS / CREEP_MINUS  run slowly (creepSpeed) towards +X / -X
//   SET_CREEP  set the position to -hardLimit (stop at once, creep speed) and creep towards +X
//   CENTRE     moveTo(0) at centreSpeed / centreAccel
//   DONE / FAIL  finished (failReason())
// Order: STILL, DIR_TEST, SEEK (first touch, fast), STOP, CREEP_PLUS until the switch closes + clearDist,
// STOP, CREEP_MINUS (second touch, slow) -> both touches must agree within touchTol, SET_CREEP until it closes
// again (release within backoffMax), STOP, CENTRE, arrival check. Every step has a time and a distance bound.
class Homing {
 public:
  enum class Op : uint8_t { NONE, DIR_TEST, SEEK, STOP, CREEP_PLUS, CREEP_MINUS, SET_CREEP, CENTRE, DONE, FAIL, SET_ZERO };
  // Lean build (12-22, no limit switches): the operator pushes the cart to the 0 mark before HOME. The 4 mm
  // direction test still runs; when it passes the sequence returns SET_ZERO (the caller sets the position to
  // -dirTestDist, i.e. 0 at the mark) and then CENTRE back to x = 0. No switch is sought.
  bool manualZero = false;
  float hardLimit = 0.150f;      // m, nominal -X switch trip point
  float stillRange = 0.006f;     // rad (0.34 deg): theta range that counts as "still" ...
  float stillTime = 0.4f;        // s ... over this window (> half a swing period of 0.69 s)
  float stillTimeout = 15.0f;    // s
  float dirTestDist = 0.004f, dirTestSpeed = 0.1f, dirTestAccel = 3.0f;
  float dirTestTime = 0.2f;      // s observed
  float dirTestMin = 0.0105f;    // rad (0.6 deg): the swing that proves the direction (model: 1.67 deg)
  float moveTimeout = 1.5f;      // s: the 4 mm test move (~0.08 s) or a STOP must have finished by then
  float seekSpeed = 0.03f, seekAccel = 0.5f;
  float seekMaxDist = 0.33f;     // m: more than the whole travel (300 mm + switch window): then fail
  float creepSpeed = 0.005f;
  float clearDist = 0.003f;      // m past the point where the switch closes again, before the second touch
  float touchTol = 0.0015f;      // m: first (fast) and second (slow) touch must agree
  float backoffMax = 0.010f;     // m: the switch must close again within this distance
  float centreSpeed = 0.15f, centreAccel = 1.0f, arriveTol = 0.0001f, centreTimeout = 4.0f;

  // Start: returns false (why) if the sequence cannot start. Needs the upright ZERO (the arm must hang).
  bool start(const Measurement& z, float hangRate, const char** why);
  Op update(const Measurement& z, bool running, bool rejected, float dt);
  void abort() { step_ = Step::IDLE; }
  bool busy() const { return step_ != Step::IDLE; }
  const char* failReason() const { return why_; }
  float touchGap() const { return x2_ - x1_; }  // second minus first touch [m] (STATUS / test)

 private:
  enum class Step : uint8_t { IDLE, STILL, DIR_TEST, SEEK, STOP1, RELEASE1, STOP2, RETOUCH, RELEASE2, STOP3, CENTRE };
  Op fail(const char* why) { why_ = why; step_ = Step::IDLE; return Op::FAIL; }
  Op go(Step s, Op op) { step_ = s; t_ = 0.0f; return op; }
  Step step_ = Step::IDLE;
  float t_ = 0.0f, th0_ = 0.0f, dMin_ = 0.0f, dMax_ = 0.0f, wMin_ = 0.0f, wMax_ = 0.0f, wT_ = 0.0f, wRef_ = 0.0f;
  float x0_ = 0.0f, x1_ = 0.0f, x2_ = 0.0f, xr_ = 0.0f;
  bool issued_ = false, released_ = false;
  const char* why_ = "";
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
// The demo loop only restarts after a fall while ARMED: a manual start (GO, SWING, ARM) arms it,
// STOP, a non-retryable fault or giving up disarms it (12-19 second review: STOP did not stop the loop).
enum class AutoAction : uint8_t { NONE, DO_INIT, DO_HOME, STARTED, GAVE_UP, NEEDS_MANUAL_HOME };

class AutoStart {
 public:
  float handsOff = 1.0f;    // s after the gesture before anything moves
  float settle = 0.5f;      // s hanging still before the swing-up
  bool loop = false;        // demo loop: start again after "fell over"
  int maxRetries = 5;       // consecutive falls before the loop gives up
  float initWait = 40.0f;   // s: wheel INIT waits this long for the arm to hang still (it aligns with torque)
  float goodRun = 10.0f;    // s of balance that resets the retry count
  // Lean build (12-22, Codex PR 27): the cart origin is set by a person (centring gauge, then HOME). The chain
  // must never home by itself: a cart mode without a valid HOME stops with NEEDS_MANUAL_HOME (disarmed).
  bool manualHome = false;

  void go() { step_ = Step::HANDS_OFF; t_ = 0.0f; armed_ = true; }
  void cancel() { step_ = Step::IDLE; t_ = 0.0f; }
  void arm() { armed_ = true; retries_ = 0; }
  void disarm() { armed_ = false; cancel(); }
  bool armed() const { return armed_; }
  bool busy() const { return step_ != Step::IDLE; }
  AutoAction update(Controller& c, const Measurement& z, float dt);

 private:
  enum class Step : uint8_t { IDLE, HANDS_OFF, INIT, HOME, DAMP };
  Step step_ = Step::IDLE;
  float t_ = 0.0f, balanceT_ = 0.0f;
  int retries_ = 0;
  bool armed_ = false, initIssued_ = false;
};

// True only for faults a gesture or the demo loop may clear by itself ("fell over").
bool faultIsRetryable(const char* why);
float clampf(float v, float lo, float hi);
float wrapPi(float a);

}  // namespace mc
