#include "MomentumCore.h"

#include <math.h>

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
    case Request::SWING:
    case Request::ARM: {
      if (state_ == State::FAULT) { *why = "CLEAR first"; return false; }
      if (state_ == State::SWINGUP || state_ == State::BALANCE) return true;
      if (!z.zeroValid || !z.pivotOk) { *why = "pivot encoder / ZERO missing"; return false; }
      if (mode_ != Mode::B_CART && !z.focReady) { *why = "run INIT (wheel FOC) first"; return false; }
      if (needsCart() && !z.homed) { *why = "run HOME first"; return false; }
      if (needsCart() && !z.limitOk) { *why = "limit switch open"; return false; }
      if (r == Request::SWING) {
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
  const bool active = state_ == State::SWINGUP || state_ == State::BALANCE;
  if (active) {
    if (!z.pivotOk) trip("pivot encoder lost");
    else if (mode_ != Mode::B_CART && !z.wheelOk) trip("wheel encoder lost");
    else if (fabsf(z.omega) > limits.wheelTrip && mode_ != Mode::B_CART) trip("wheel too fast");
    else if (needsCart() && !z.limitOk) trip("limit switch");
    else if (needsCart() && fabsf(z.x) > limits.cartSoft) trip("cart soft limit");
  }
  if (state_ == State::FAULT || state_ == State::SAFE || state_ == State::HOMING) return Command();
  if (state_ == State::READY) return Command();  // stepper holds, wheel off
  Command c = state_ == State::SWINGUP ? swingup(z) : balance(z);
  // Never push further out past the speed limit.
  if ((z.xDot >= limits.cartSpeed && c.cartAccel > 0.0f) || (z.xDot <= -limits.cartSpeed && c.cartAccel < 0.0f)) {
    c.cartAccel = 0.0f;
  }
  return c;
}

}  // namespace mc
