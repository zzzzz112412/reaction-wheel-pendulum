#include "MomentumCore.h"

#include <math.h>
#include <string.h>

namespace mc {

static const float kPi = 3.14159265f;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float wrapPi(float a) {
  while (a > kPi) a -= 2.0f * kPi;
  while (a <= -kPi) a += 2.0f * kPi;
  return a;
}

static float sgn(float v) { return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f); }

const char* modeName(Mode m) {
  switch (m) {
    case Mode::A_WHEEL: return "A";
    case Mode::B_CART: return "B";
    default: return "C";
  }
}

const char* stateName(State s) {
  switch (s) {
    case State::SAFE: return "SAFE";
    case State::HOMING: return "HOMING";
    case State::READY: return "READY";
    case State::SWINGUP: return "SWINGUP";
    case State::BALANCE: return "BALANCE";
    case State::DAMPING: return "DAMPING";
    case State::JOGGING: return "JOGGING";
    case State::PULSE: return "PULSE";
    default: return "FAULT";
  }
}

// Fault texts. Pointers are compared in faultIsRetryable(), so keep each text in one place.
static const char* const kFellOver = "fell over";
static const char* const kMinusOpen = "-X limit switch open (or its wire)";
static const char* const kPlusOpen = "+X limit, E-stop pressed or 24 V off";

float Controller::energy(const Measurement& z) const {
  return 0.5f * limits.jp * z.thetaDot * z.thetaDot + limits.mgl * (cosf(z.theta) - 1.0f);
}

bool Controller::hangingStill(const Measurement& z) const {
  return fabsf(wrapPi(z.theta - kPi)) < limits.hangAngle && fabsf(z.thetaDot) < limits.hangRate;
}

void Controller::trip(const char* why) {
  if (state_ != State::FAULT) {
    fault_ = why;  // keep the first cause for the display ...
    retryable_ = faultIsRetryable(why);
  } else if (!faultIsRetryable(why)) {
    retryable_ = false;  // ... but a later, worse cause decides whether anything may clear it by itself
  }
  // The cart position is a step count: after a fault in a cart mode, or while the cart was being driven
  // (homing, jogging), it can no longer be trusted. Limit / permit faults unhome in every mode (supervise()).
  if (needsCart() || state_ == State::HOMING || state_ == State::JOGGING) homed_ = false;
  state_ = State::FAULT;
  clearAccel();
}

// Which safety input is open right now (nullptr = all fine). Checked in every state.
const char* Controller::inputsBad(const Measurement& z) const {
  if (!z.plusOk) return kPlusOpen;                     // also the E-stop permit: checked with or without the rail
  if (z.cartPresent && !z.minusOk) return kMinusOpen;
  return nullptr;
}

bool Controller::setMode(Mode m, const Measurement& z, const char** why) {
  *why = "ok";
  if (state_ != State::SAFE && state_ != State::READY) {
    *why = "STOP first";
    return false;
  }
  if (m != Mode::A_WHEEL && !z.cartPresent) {
    *why = "no rail: only mode A";
    return false;
  }
  if (z.zeroValid && z.pivotOk && !hangingStill(z)) {
    *why = "let the pendulum hang still first";
    return false;
  }
  mode_ = m;
  return true;
}

bool Controller::confirmUnwound(const Measurement& z, const char** why) {
  *why = "ok";
  if (!z.pivotOk) { *why = "pivot encoder not readable"; return false; }
  // Third review P0-06: without ZERO the angle means nothing, and a moving arm can not be judged.
  if (!z.zeroValid) { *why = "ZERO first (the arm position must be known)"; return false; }
  if (fabsf(wrapPi(z.theta - kPi)) > 1.31f || fabsf(z.thetaDot) > limits.hangRate) {
    *why = "the arm must hang (within 75 deg of the bottom) and be still";
    return false;
  }
  turns_ = 0.0f;
  turnsKnown_ = true;
  lostT_ = 0.0f;
  return true;
}

bool Controller::takePulseResult(float* dTheta) {
  if (!pulseDone_) return false;
  pulseDone_ = false;
  *dTheta = pulseResult_;
  return true;
}

bool Controller::request(Request r, const Measurement& z, const char** why) {
  *why = "ok";
  const bool idle = state_ == State::SAFE || state_ == State::READY;
  switch (r) {
    case Request::STOP:
      if (state_ != State::FAULT) state_ = homed_ ? State::READY : State::SAFE;
      return true;
    case Request::CLEAR:
      if (state_ != State::FAULT) return true;
      if (const char* bad = inputsBad(z)) { *why = bad; return false; }
      if (turnsKnown_ && fabsf(turns_) > limits.maxTurns - 0.5f) {
        *why = "arm cable wound up: turn the arm back by hand, then UNWOUND";
        return false;
      }
      state_ = State::SAFE;
      fault_ = "none";
      permitLost_ = false;  // only here: a person's CLEAR (never the demo loop, see AutoStart)
      retryable_ = false;
      return true;
    case Request::HOME_START:
      if (!idle) { *why = "STOP first"; return false; }
      if (!z.cartPresent) { *why = "no rail"; return false; }
      if (const char* bad = inputsBad(z)) { *why = bad; return false; }
      homed_ = false;
      state_ = State::HOMING;
      return true;
    case Request::HOME_DONE:
      if (state_ != State::HOMING) { *why = "not homing"; return false; }
      homed_ = true;
      state_ = State::READY;
      return true;
    case Request::JOG:
      if (state_ != State::READY || !homed_) { *why = "HOME first, and only in READY"; return false; }
      if (const char* bad = inputsBad(z)) { *why = bad; return false; }
      state_ = State::JOGGING;
      return true;
    case Request::JOG_DONE:
      if (state_ == State::JOGGING) state_ = State::READY;
      return true;
    case Request::PULSE:
      if (!idle) { *why = "STOP first"; return false; }
      if (!z.focReady || !z.wheelOk) { *why = "run INIT (wheel FOC) first"; return false; }
      if (const char* bad = inputsBad(z)) { *why = bad; return false; }
      if (!turnsKnown_) { *why = "arm turn count unknown: UNWOUND first"; return false; }
      if (!z.zeroValid || !z.pivotOk || !hangingStill(z)) { *why = "pendulum must hang still (ZERO done)"; return false; }
      pulseReturn_ = state_;
      pulseT_ = 0.0f;
      pulseTh0_ = z.theta;
      state_ = State::PULSE;
      return true;
    case Request::DAMP:
    case Request::SWING:
    case Request::ARM: {
      if (state_ == State::FAULT) { *why = "CLEAR first"; return false; }
      if (state_ == State::SWINGUP || state_ == State::BALANCE) return r != Request::DAMP;
      if (!idle && state_ != State::DAMPING) { *why = "busy (homing / jogging / pulse)"; return false; }
      if (!z.zeroValid || !z.pivotOk) { *why = "pivot encoder / ZERO missing"; return false; }
      if (mode_ != Mode::B_CART && !z.focReady) { *why = "run INIT (wheel FOC) first"; return false; }
      if (const char* bad = inputsBad(z)) { *why = bad; return false; }
      if (needsCart() && !homed_) { *why = "run HOME first"; return false; }
      if (!turnsKnown_) { *why = "arm turn count unknown: check the cable hangs straight, then UNWOUND (or the GO gesture)"; return false; }
      if (fabsf(turns_) > limits.maxTurns - 0.5f) { *why = "arm cable wound up: turn the arm back by hand"; return false; }
      if (r == Request::DAMP) {
        state_ = State::DAMPING;
        dampT_ = 0.0f;
      } else if (r == Request::SWING) {
        if (!hangingStill(z)) { *why = "pendulum must hang still"; return false; }
        state_ = State::SWINGUP;
        swingT_ = 0.0f;
      } else {
        if (fabsf(z.theta) > limits.armAngle || fabsf(z.thetaDot) > limits.armRate) {
          *why = "hold upright and still";
          return false;
        }
        state_ = State::BALANCE;
      }
      return true;
    }
  }
  return false;
}

Command Controller::cartHold(const Measurement& z) const {
  Command c;
  if (!homed_) return c;  // not homed: stepper just holds where it is
  c.cartEnable = true;
  c.cartAccel = clampf(-gains.holdKp * z.x - gains.holdKd * z.xDot, -limits.cartAccel, limits.cartAccel);
  return c;
}

Command Controller::damp(const Measurement& z) {
  dampT_ += fmaxf(z.dt, limits.controlPeriod);  // measured period: a slow loop can not stretch the limit
  if (hangingStill(z) || dampT_ > gains.dampTimeout) {
    state_ = homed_ ? State::READY : State::SAFE;
    return Command();
  }
  Command c;
  if (mode_ == Mode::A_WHEEL) {
    c = cartHold(z);
    c.wheelEnable = true;
    c.wheelVolt = clampf(gains.dampWheelK * z.thetaDot, -gains.dampVolt, gains.dampVolt);
    return c;
  }
  // B, C: the opposite of the swing-up pump, plus centring.
  const float s = z.thetaDot * cosf(z.theta);
  c.cartEnable = true;
  c.cartAccel = clampf(gains.dampCartK * s, -gains.dampAccel, gains.dampAccel) - gains.dampCenterKp * z.x -
                gains.dampCenterKd * z.xDot;
  c.cartAccel = clampf(c.cartAccel, -limits.cartAccel, limits.cartAccel);
  return c;
}

Command Controller::pulse(const Measurement& z) {
  pulseT_ += fmaxf(z.dt, limits.controlPeriod);
  Command c;
  if (pulseT_ < limits.pulseOn) {
    c.wheelEnable = true;
    c.wheelVolt = clampf(pulseVolt_, -6.0f, 6.0f);
    return c;
  }
  if (pulseT_ >= limits.pulseOn + limits.pulseWait) {
    pulseResult_ = wrapPi(z.theta - pulseTh0_);
    pulseDone_ = true;
    state_ = pulseReturn_ == State::READY && homed_ ? State::READY : State::SAFE;
  }
  return c;  // wheel off while waiting
}

Command Controller::swingup(const Measurement& z) {
  swingT_ += fmaxf(z.dt, limits.controlPeriod);
  if (fabsf(z.theta) < limits.catchAngle) {
    state_ = State::BALANCE;
    return balance(z);
  }
  if (swingT_ > limits.swingTimeout) {
    trip("swing-up took too long");
    return Command();
  }
  Command c;
  if (mode_ == Mode::A_WHEEL) {
    c = cartHold(z);
    c.wheelEnable = true;
    const float e = energy(z);
    if (e < (limits.pumpEnergyMargin - 1.0f) * limits.mgl) {
      c.wheelVolt = fabsf(z.thetaDot) > 1e-3f ? -gains.swingVolt * sgn(z.thetaDot) : gains.swingVolt;
    }
    return c;
  }
  // B, C: Astrom-Furuta energy pumping with the cart; wheel driver off.
  const float e = energy(z);
  const float s = z.thetaDot * cosf(z.theta);
  float pump = -gains.swingAccel * clampf(-e / (0.3f * limits.mgl), -1.0f, 1.0f) * (s > 0.0f ? 1.0f : -1.0f);
  if (fabsf(z.thetaDot) < 0.05f && fabsf(wrapPi(z.theta - kPi)) < 0.2f) pump = gains.swingAccel;
  c.cartEnable = true;
  c.cartAccel = clampf(pump - gains.centerKp * z.x - gains.centerKd * z.xDot, -limits.cartAccel, limits.cartAccel);
  return c;
}

Command Controller::balance(const Measurement& z) {
  if (fabsf(z.theta) > limits.tripAngle) {
    trip(kFellOver);
    return Command();
  }
  Command c;
  if (mode_ == Mode::A_WHEEL) {
    c = cartHold(z);
    c.wheelEnable = true;
    c.wheelVolt = gains.kA[0] * z.theta + gains.kA[1] * z.thetaDot + gains.kA[2] * z.omega;
  } else if (mode_ == Mode::B_CART) {
    c.cartEnable = true;
    c.cartAccel = -(gains.kB[0] * z.theta + gains.kB[1] * z.thetaDot + gains.kB[2] * z.x + gains.kB[3] * z.xDot);
  } else {
    const float s[5] = {z.theta, z.thetaDot, z.x, z.xDot, z.omega};
    float u = 0.0f, U = 0.0f;
    for (int i = 0; i < 5; ++i) {
      u -= gains.kC[0][i] * s[i];
      U -= gains.kC[1][i] * s[i];
    }
    c.cartEnable = true;
    c.cartAccel = u;
    c.wheelEnable = true;
    c.wheelVolt = U;
  }
  c.cartAccel = clampf(c.cartAccel, -limits.cartAccel, limits.cartAccel);
  c.wheelVolt = clampf(c.wheelVolt, -limits.wheelVolt, limits.wheelVolt);
  return c;
}

// Arm turn counter on the raw encoder angle (ZERO / SIGNP do not touch it). A gap in the readings long
// enough for half a turn makes the count unknown.
void Controller::track(const Measurement& z) {
  // A single period longer than the gap limit is a gap too, even if both readings around it are valid
  // (third review P0-06: 500 ms between two good samples kept the count "known").
  if (z.dt > limits.turnsLostAfter) {
    turnsKnown_ = false;
    haveRaw_ = false;
  }
  if (!z.pivotOk) {
    lostT_ += z.dt;
    if (lostT_ > limits.turnsLostAfter) {
      turnsKnown_ = false;
      haveRaw_ = false;
    }
    return;
  }
  lostT_ = 0.0f;
  if (haveRaw_) turns_ += wrapPi(z.pivotRaw - prevRaw_) / (2.0f * kPi);
  prevRaw_ = z.pivotRaw;
  haveRaw_ = true;
}

// Safety checks that run in every state. Returns true if it tripped this period.
bool Controller::supervise(const Measurement& z) {
  if (const char* bad = inputsBad(z)) {
    // Homing owns the -X switch: it is SUPPOSED to open there. Everything else is a fault.
    const bool homingMinus = state_ == State::HOMING && bad == kMinusOpen;
    if (!homingMinus) {
      if (bad == kPlusOpen) permitLost_ = true;  // latched in every state, also when already in FAULT
      homed_ = false;
      const bool was = state_ == State::FAULT;
      trip(bad);  // in FAULT: keeps the first text, but makes the fault non-retryable
      if (!was) return true;
    }
  }
  const bool running = state_ == State::SWINGUP || state_ == State::BALANCE || state_ == State::DAMPING ||
                       state_ == State::PULSE;
  const bool moving = running || state_ == State::JOGGING;
  if (moving && z.dt > limits.lateTrip) { trip("control loop late"); return true; }
  if (running && !z.pivotOk) { trip("pivot encoder lost"); return true; }
  if (running && turnsKnown_ && fabsf(turns_) > limits.maxTurns) { trip("arm cable wound up"); return true; }
  if (running && !turnsKnown_) { trip("arm turn count lost"); return true; }
  // Wheel checks follow the wheel actually driven: also a PULSE in mode B (third review P0-06).
  const bool wheelInUse = (running && mode_ != Mode::B_CART) || state_ == State::PULSE;
  if (wheelInUse && !z.wheelOk) { trip("wheel encoder lost"); return true; }
  if (wheelInUse && fabsf(z.omega) > limits.wheelTrip) { trip("wheel too fast"); return true; }
  // Mode A drives the cart too while homed (position hold): supervise it the same way.
  const bool cartActive = (running && (needsCart() || homed_)) || state_ == State::JOGGING;
  if (cartActive && fabsf(z.x) > limits.cartSoft + 0.002f) { trip("cart soft limit"); return true; }
  if (cartActive && brakeEnd(z) > limits.cartStop - limits.cartMargin) {
    trip("cart would overrun the end");
    return true;
  }
  return false;
}

void Controller::pushAccel(float a) {
  if (histN_ == kQ) {
    for (int i = 1; i < kQ; ++i) accelHist_[i - 1] = accelHist_[i];
    --histN_;
  }
  accelHist_[histN_++] = a;
}

// Where the cart stops at the latest (|x|): every command issued within the last cartLatency is still in the
// step queue and runs first, in the order issued, one control period each (speed-limited); then the brake ramp.
// Third review P0-07: the old prediction applied only the newest command for the whole latency.
float Controller::brakeEnd(const Measurement& z) const {
  const int n = static_cast<int>(limits.cartLatency / limits.controlPeriod + 0.5f);
  float v = z.xDot, x = z.x;
  const float T = limits.controlPeriod;
  for (int k = 0; k < n; ++k) {
    // Fewer than n commands so far: the oldest one known stands in for the missing ones (conservative:
    // moveByAcceleration keeps an acceleration until the next command).
    const int i = histN_ - n + k;
    const float a = histN_ == 0 ? 0.0f : accelHist_[i < 0 ? 0 : i];
    const float v1 = clampf(v + a * T, -limits.cartSpeed, limits.cartSpeed);
    x += 0.5f * (v + v1) * T;
    v = v1;
  }
  return fabsf(x + v * fabsf(v) / (2.0f * limits.brakeAccel));
}

Command Controller::step(const Measurement& z) {
  track(z);
  if (supervise(z)) {
    clearAccel();
    return Command();
  }
  Command c;
  switch (state_) {
    case State::SWINGUP: c = swingup(z); break;
    case State::BALANCE: c = balance(z); break;
    case State::DAMPING: c = damp(z); break;
    case State::PULSE: c = pulse(z); break;
    default: clearAccel(); return Command();  // SAFE, READY, FAULT, HOMING, JOGGING: the hardware layer owns it
  }
  // Never push further out past the speed limit.
  if ((z.xDot >= limits.cartSpeed && c.cartAccel > 0.0f) || (z.xDot <= -limits.cartSpeed && c.cartAccel < 0.0f)) {
    c.cartAccel = 0.0f;
  }
  if (c.cartEnable) pushAccel(c.cartAccel);
  else clearAccel();  // cartStop(): the brake ramp replaces the queue
  return c;
}

// ---------------------------------------------------------------- homing
bool Homing::start(const Measurement& z, float hangRate, const char** why) {
  *why = "ok";
  if (!z.minusOk) { *why = "-X switch already open: press the E-stop, push the cart to the middle by hand"; return false; }
  if (!z.plusOk) { *why = "+X switch open / E-stop / 24 V off"; return false; }
  if (!z.pivotOk) { *why = "pivot encoder not readable (needed for the direction test)"; return false; }
  if (!z.zeroValid) { *why = "ZERO first (the direction test needs the arm hanging)"; return false; }
  if (fabsf(wrapPi(z.theta - kPi)) > 0.26f || fabsf(z.thetaDot) > hangRate) {
    *why = "let the arm hang (within 15 deg of the bottom) first";
    return false;
  }
  step_ = Step::STILL;
  t_ = wT_ = 0.0f;
  wRef_ = z.theta;   // window reference: deviations are wrapped against it (hanging sits at +-pi)
  wMin_ = wMax_ = 0.0f;
  x0_ = z.x;
  released_ = issued_ = false;
  return true;
}

Homing::Op Homing::update(const Measurement& z, bool running, bool rejected, float dt) {
  if (step_ == Step::IDLE) return Op::NONE;
  t_ += dt;
  if (!z.plusOk) return fail("+X switch / E-stop opened while homing");
  if (rejected) return fail("the stepper refused a homing move");
  if (step_ != Step::STILL && step_ != Step::DIR_TEST && fabsf(z.x - x0_) > seekMaxDist)
    return fail("homing moved further than the whole rail: switch or wiring fault");
  switch (step_) {
    case Step::IDLE:
      return Op::NONE;
    case Step::STILL: {
      // A residual swing turns round with zero speed too (third review P0-02: +3 deg passed the old test).
      // Wait until theta stays inside stillRange for stillTime (> half a period): amplitude < 0.17 deg.
      if (!z.pivotOk) return fail("pivot encoder lost before the direction test");
      if (!z.minusOk) return fail("-X switch opened before the direction test");
      // Round-4 Codex review: theta is wrapped to +-pi and hanging IS +-pi, so compare wrapped deviations from a
      // window reference, never raw theta (a 0.1 deg jitter across the seam looked like a 2 pi swing).
      const float w = wrapPi(z.theta - wRef_);
      if (w < wMin_) wMin_ = w;
      if (w > wMax_) wMax_ = w;
      if (wMax_ - wMin_ > stillRange) { wRef_ = z.theta; wMin_ = wMax_ = 0.0f; wT_ = 0.0f; }
      wT_ += dt;
      if (wT_ >= stillTime) {
        th0_ = wrapPi(wRef_ + 0.5f * (wMin_ + wMax_));
        dMin_ = dMax_ = 0.0f;
        x0_ = z.x;
        return go(Step::DIR_TEST, Op::DIR_TEST);
      }
      if (t_ > stillTimeout) return fail("the arm keeps swinging: hold it still for a moment, then HOME again");
      return Op::NONE;
    }
    case Step::DIR_TEST: {
      if (!z.minusOk) return fail("-X switch opened during the direction test: start nearer the middle");
      if (!z.pivotOk) return fail("pivot encoder lost during the direction test");
      const float d = wrapPi(z.theta - th0_);
      if (d < dMin_) dMin_ = d;
      if (d > dMax_) dMax_ = d;
      if (running) return t_ > moveTimeout ? fail("the 4 mm test move did not finish") : Op::NONE;
      if (t_ < dirTestTime) return Op::NONE;
      // Accelerating towards -X swings the hanging bob towards +X: theta goes DOWN first.
      if (dMin_ <= -dirTestMin && -dMin_ > 2.0f * dMax_) {
        x0_ = z.x;
        if (manualZero) {
          issued_ = false;
          return go(Step::CENTRE, Op::SET_ZERO);
        }
        return go(Step::SEEK, Op::SEEK);
      }
      if (dMax_ >= dirTestMin && dMax_ > 2.0f * -dMin_)
        return fail("cart moved towards +X (or the pivot sign is wrong): check SIGNP, then SIGNX");
      return fail("direction test: no clear swing. Let the arm hang free and still, then HOME again");
    }
    case Step::SEEK:  // first touch, fast
      if (!z.minusOk) { x1_ = z.x; return go(Step::STOP1, Op::STOP); }
      if (t_ > seekMaxDist / seekSpeed + 3.0f) return fail("no -X switch found");
      return Op::NONE;
    case Step::STOP1:
      if (running) return t_ > moveTimeout ? fail("stepper did not stop") : Op::NONE;
      if (z.minusOk) return fail("-X switch closed again by itself: loose wire?");
      return go(Step::RELEASE1, Op::CREEP_PLUS);
    case Step::RELEASE1:  // creep back until the switch closes, then clearDist further
      if (z.minusOk && !released_) { released_ = true; xr_ = z.x; }
      if (!z.minusOk && released_) return fail("-X switch flickers: check its wire");
      if (!released_ && z.x - x1_ > backoffMax + 0.010f) return fail("-X switch did not close again");
      if (released_ && z.x >= xr_ + clearDist) return go(Step::STOP2, Op::STOP);
      if (t_ > (backoffMax + 0.010f + clearDist) / creepSpeed + 3.0f) return fail("back-off timed out");
      return Op::NONE;
    case Step::STOP2:
      if (running) return t_ > moveTimeout ? fail("stepper did not stop") : Op::NONE;
      return go(Step::RETOUCH, Op::CREEP_MINUS);
    case Step::RETOUCH:  // second touch, slow: must agree with the first one
      if (!z.minusOk) {
        x2_ = z.x;
        if (fabsf(x2_ - x1_) > touchTol) return fail("the two touches of the -X switch disagree: loose wire or switch?");
        return go(Step::RELEASE2, Op::SET_CREEP);
      }
      if (t_ > (clearDist + touchTol + 0.005f) / creepSpeed + 3.0f) return fail("second touch of the -X switch not found");
      return Op::NONE;
    case Step::RELEASE2:  // position is now -hardLimit at the slow edge; creep off it
      if (z.minusOk) return go(Step::STOP3, Op::STOP);
      if (z.x > -hardLimit + backoffMax || t_ > backoffMax / creepSpeed + 3.0f) return fail("-X switch did not close again");
      return Op::NONE;
    case Step::STOP3:
      if (!z.minusOk) return fail("-X switch opened again");
      if (running) return t_ > moveTimeout ? fail("stepper did not stop") : Op::NONE;
      issued_ = false;
      return go(Step::CENTRE, Op::CENTRE);
    case Step::CENTRE:
      if (!z.minusOk) return fail("-X switch opened while centring");
      if (t_ > centreTimeout) return fail("centring timed out");
      if (running) return Op::NONE;
      if (fabsf(z.x) > arriveTol) return fail("cart stopped short of the centre");
      step_ = Step::IDLE;
      return Op::DONE;
  }
  return Op::NONE;
}

// ---------------------------------------------------------------- UI / auto start
Mode nextMode(Mode m, bool cartPresent) {
  if (!cartPresent) return Mode::A_WHEEL;
  return m == Mode::A_WHEEL ? Mode::B_CART : (m == Mode::B_CART ? Mode::C_BOTH : Mode::A_WHEEL);
}

UiAction GestureUi::update(const Measurement& z, State s, float dt) {
  const bool idle = s == State::SAFE || s == State::READY || s == State::FAULT;
  if (!idle || !z.zeroValid || !z.pivotOk) {
    t_ = 0.0f;
    side_ = 0;
    latched_ = true;
    return UiAction::NONE;
  }
  const float off = wrapPi(z.theta - kPi);  // offset from straight down; < 0 when the bob is pushed towards +X
  const float a = fabsf(off);
  if (a < rearm) latched_ = false;
  const int side = off < 0.0f ? 1 : -1;  // +1 = bob on the +X side
  if (latched_ || a < minOffset || a > maxOffset || fabsf(z.thetaDot) > stillRate) {
    t_ = 0.0f;
    side_ = (!latched_ && a >= minOffset && a <= maxOffset) ? side : 0;
    return UiAction::NONE;
  }
  if (side != side_) t_ = 0.0f;
  side_ = side;
  t_ += dt;
  if (t_ < holdTime) return UiAction::NONE;
  t_ = 0.0f;
  latched_ = true;
  return side > 0 ? UiAction::NEXT_MODE : UiAction::GO;
}

bool faultIsRetryable(const char* why) { return why != nullptr && strcmp(why, kFellOver) == 0; }

AutoAction AutoStart::update(Controller& c, const Measurement& z, float dt) {
  const char* why;
  if (c.state() == State::BALANCE) {
    balanceT_ += dt;
    if (balanceT_ > goodRun) retries_ = 0;
  } else {
    balanceT_ = 0.0f;
  }
  const bool wheel = c.mode() != Mode::B_CART;
  const bool cart = c.mode() != Mode::A_WHEEL;
  auto giveUp = [&]() {
    disarm();
    return AutoAction::GAVE_UP;
  };
  // Third review P0-01: a lost stop permit (E-stop, 24 V off) ends the chain and the demo loop for good,
  // whatever the state or the first fault was. Only a new GO / SWING after a manual CLEAR starts again.
  if (c.permitLost()) {
    if (armed_ || step_ != Step::IDLE) return giveUp();
    return AutoAction::NONE;
  }
  switch (step_) {
    case Step::IDLE:
      if (loop && armed_ && c.faultRetryable() && !c.permitLost()) {
        if (retries_ >= maxRetries) return giveUp();
        ++retries_;
        step_ = Step::HANDS_OFF;
        t_ = 0.0f;
      }
      return AutoAction::NONE;
    case Step::HANDS_OFF:  // give the hand time to leave the machine
      if (c.state() == State::SWINGUP || c.state() == State::BALANCE || c.state() == State::HOMING) {
        cancel();
        return AutoAction::NONE;
      }
      t_ += dt;
      if (t_ < handsOff) return AutoAction::NONE;
      // Only a plain fall may be cleared by a gesture / the demo loop. Limit, overrun, overspeed,
      // encoder and homing faults need CLEAR from the phone or serial (a person looks first).
      if (c.state() == State::FAULT && !c.faultRetryable()) return giveUp();
      if (!c.request(Request::CLEAR, z, &why)) return giveUp();
      step_ = Step::INIT;
      t_ = 0.0f;
      initIssued_ = false;
      return AutoAction::NONE;
    case Step::INIT:
      if (wheel && !z.focReady) {
        if (initIssued_) return giveUp();  // INIT failed
        // The wheel aligns with torque: only with the arm hanging still (third review P0-06). Wait for it.
        t_ += dt;
        if (!z.zeroValid || !z.pivotOk || t_ > initWait) return giveUp();
        if (!c.hangingStill(z)) return AutoAction::NONE;
        initIssued_ = true;
        return AutoAction::DO_INIT;
      }
      step_ = Step::HOME;
      if (cart && !c.homed()) {
        if (manualHome) {
          disarm();
          return AutoAction::NEEDS_MANUAL_HOME;
        }
        if (!c.request(Request::HOME_START, z, &why)) return giveUp();
        return AutoAction::DO_HOME;
      }
      return AutoAction::NONE;
    case Step::HOME:
      if (c.state() == State::HOMING) return AutoAction::NONE;
      if (c.state() == State::FAULT) return giveUp();
      step_ = Step::DAMP;
      t_ = 0.0f;
      if (!c.hangingStill(z) && !c.request(Request::DAMP, z, &why)) return giveUp();
      return AutoAction::NONE;
    case Step::DAMP:
      if (c.state() == State::DAMPING) return AutoAction::NONE;
      if (c.state() == State::FAULT) return giveUp();
      t_ = c.hangingStill(z) ? t_ + dt : 0.0f;
      if (t_ < settle) {
        if (t_ == 0.0f && fabsf(z.thetaDot) > 2.0f * c.limits.hangRate) c.request(Request::DAMP, z, &why);
        return AutoAction::NONE;
      }
      cancel();
      return c.request(Request::SWING, z, &why) ? AutoAction::STARTED : giveUp();
  }
  return AutoAction::NONE;
}

}  // namespace mc
