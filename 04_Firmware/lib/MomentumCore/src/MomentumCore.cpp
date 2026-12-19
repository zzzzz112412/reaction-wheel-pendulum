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
    default: return "FAULT";
  }
}

float Controller::energy(const Measurement& z) const {
  return 0.5f * limits.jp * z.thetaDot * z.thetaDot + limits.mgl * (cosf(z.theta) - 1.0f);
}

bool Controller::hangingStill(const Measurement& z) const {
  return fabsf(wrapPi(z.theta - kPi)) < limits.hangAngle && fabsf(z.thetaDot) < limits.hangRate;
}

void Controller::trip(const char* why) {
  state_ = State::FAULT;
  fault_ = why;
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

bool Controller::request(Request r, const Measurement& z, const char** why) {
  *why = "ok";
  switch (r) {
    case Request::STOP:
      if (state_ != State::FAULT) state_ = State::SAFE;
      return true;
    case Request::CLEAR:
      if (state_ == State::FAULT && fabsf(turns_) > limits.maxTurns - 0.5f) {
        *why = "arm cable wound up: turn the arm back by hand first";
        return false;
      }
      if (state_ == State::FAULT) {
        state_ = State::SAFE;
        fault_ = "none";
      }
      return true;
    case Request::HOME_START:
      if (state_ != State::SAFE && state_ != State::READY) { *why = "STOP first"; return false; }
      if (!z.cartPresent) { *why = "no rail"; return false; }
      if (!z.limitOk) { *why = "limit switch open: push the cart to the middle"; return false; }
      state_ = State::HOMING;
      return true;
    case Request::HOME_DONE:
      if (state_ == State::HOMING) state_ = State::READY;
      return true;
    case Request::DAMP:
    case Request::SWING:
    case Request::ARM: {
      if (state_ == State::FAULT) { *why = "CLEAR first"; return false; }
      if (state_ == State::SWINGUP || state_ == State::BALANCE) return r != Request::DAMP;
      if (state_ == State::HOMING) { *why = "homing"; return false; }
      if (!z.zeroValid || !z.pivotOk) { *why = "pivot encoder / ZERO missing"; return false; }
      if (mode_ != Mode::B_CART && !z.focReady) { *why = "run INIT (wheel FOC) first"; return false; }
      if (needsCart() && !z.homed) { *why = "run HOME first"; return false; }
      if (needsCart() && !z.limitOk) { *why = "limit switch / e-stop loop open"; return false; }
      if (fabsf(turns_) > limits.maxTurns - 0.5f) { *why = "arm cable wound up: turn the arm back by hand"; return false; }
      if (r == Request::DAMP) {
        state_ = State::DAMPING;
        dampT_ = 0.0f;
      } else if (r == Request::SWING) {
        if (!hangingStill(z)) { *why = "pendulum must hang still"; return false; }
        state_ = State::SWINGUP;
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
  if (!z.homed) return c;  // not homed: stepper just holds where it is
  c.cartEnable = true;
  c.cartAccel = clampf(-gains.holdKp * z.x - gains.holdKd * z.xDot, -limits.cartAccel, limits.cartAccel);
  return c;
}

Command Controller::damp(const Measurement& z) {
  dampT_ += limits.controlPeriod;
  if (hangingStill(z) || dampT_ > gains.dampTimeout) {
    state_ = State::SAFE;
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

Command Controller::swingup(const Measurement& z) {
  if (fabsf(z.theta) < limits.catchAngle) {
    state_ = State::BALANCE;
    return balance(z);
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
    trip("fell over");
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

Command Controller::step(const Measurement& z) {
  // Count whole-arm rotations every period (also while idle, so unwinding by hand is followed).
  if (z.pivotOk) {
    if (haveTh_) turns_ += wrapPi(z.theta - prevTh_) / (2.0f * kPi);
    prevTh_ = z.theta;
    haveTh_ = true;
  }
  const bool active = state_ == State::SWINGUP || state_ == State::BALANCE || state_ == State::DAMPING;
  if (active) {
    if (!z.pivotOk) trip("pivot encoder lost");
    else if (fabsf(turns_) > limits.maxTurns) trip("arm cable wound up");
    else if (mode_ != Mode::B_CART && !z.wheelOk) trip("wheel encoder lost");
    else if (fabsf(z.omega) > limits.wheelTrip && mode_ != Mode::B_CART) trip("wheel too fast");
    else if (needsCart() && !z.limitOk) trip("limit switch or e-stop");
    else if (needsCart() && fabsf(z.x) > limits.cartSoft) trip("cart soft limit");
    // At 1 m/s the cart needs 33 mm to stop: trip early enough that it stops before the switch.
    // Queued steps keep running at the current speed for cartLatency before the ramp starts.
    else if (needsCart() &&
             fabsf(z.x + z.xDot * limits.cartLatency + z.xDot * fabsf(z.xDot) / (2.0f * limits.brakeAccel)) > limits.cartStop)
      trip("cart would overrun the end");
  }
  if (state_ == State::FAULT || state_ == State::SAFE || state_ == State::HOMING) return Command();
  if (state_ == State::READY) return Command();  // stepper holds, wheel off
  Command c = state_ == State::SWINGUP ? swingup(z) : (state_ == State::DAMPING ? damp(z) : balance(z));
  // Never push further out past the speed limit.
  if ((z.xDot >= limits.cartSpeed && c.cartAccel > 0.0f) || (z.xDot <= -limits.cartSpeed && c.cartAccel < 0.0f)) {
    c.cartAccel = 0.0f;
  }
  return c;
}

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

bool faultIsRetryable(const char* why) { return why != nullptr && strcmp(why, "fell over") == 0; }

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
    cancel();
    return AutoAction::GAVE_UP;
  };
  switch (step_) {
    case Step::IDLE:
      if (loop && c.state() == State::FAULT && strcmp(c.fault(), "fell over") == 0) {
        if (retries_ >= maxRetries) {
          loop = false;
          return AutoAction::GAVE_UP;
        }
        ++retries_;
        go();
      }
      return AutoAction::NONE;
    case Step::HANDS_OFF:  // give the hand time to leave the machine
      if (c.state() == State::SWINGUP || c.state() == State::BALANCE || c.state() == State::HOMING) {
        cancel();
        return AutoAction::NONE;
      }
      t_ += dt;
      if (t_ < handsOff) return AutoAction::NONE;
      // 12-19: only a plain fall may be cleared by a gesture / the demo loop. Limit, overrun, overspeed,
      // encoder and homing faults need CLEAR from the phone or serial (a person looks first).
      if (c.state() == State::FAULT && !faultIsRetryable(c.fault())) return giveUp();
      c.request(Request::CLEAR, z, &why);
      step_ = Step::INIT;
      if (wheel && !z.focReady) return AutoAction::DO_INIT;
      return AutoAction::NONE;
    case Step::INIT:
      if (wheel && !z.focReady) return giveUp();  // INIT failed
      step_ = Step::HOME;
      if (cart && !z.homed) {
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
      return c.request(Request::SWING, z, &why) ? AutoAction::STARTED : AutoAction::GAVE_UP;
  }
  return AutoAction::NONE;
}

}  // namespace mc
