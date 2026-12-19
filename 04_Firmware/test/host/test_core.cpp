// Host test for MomentumCore: closed loop against the same plant as
// 01_Docs/calc/cart_sim.py (V3 arm + Ø85 flywheel, stepper = commanded acceleration).
//   g++ -std=c++17 -O2 -I../../lib/MomentumCore/src test_core.cpp ../../lib/MomentumCore/src/MomentumCore.cpp -o t && ./t
#include <cmath>
#include <cstdio>
#include <string>

#include "MomentumCore.h"

using namespace mc;

static const double MGL = 0.119476, JP = 1.43089e-3, IW = 5.32101e-5, ML = 0.012179;  // V3 arm + Ø85 flywheel
static const double A_MOT = 0.0115749, KT = 0.0954930, TAU_F = 1.5e-3;
// Stepper latency: the cart executes the acceleration computed this many control periods earlier
// (FastAccelStepper forward planning 4 ms + RMT queue). 12-19 external review #13.
static int gLatencySteps = 3;
static double gTailAccelMax = 0;  // max |cart accel| actually executed in the last second of sim()
static const double TS = 0.002, DT = 2e-4, Q = 0.087890625 * M_PI / 180.0;

struct Plant {
  double th, thd = 0, w = 0, x = 0, xd = 0;
};

struct Run {
  bool balanced = false;
  double tCatch = -1, xMax = 0, thRms = 0;
  State end = State::SAFE;
};

static Run sim(Controller& c, Mode m, double th0, Request req, bool cart, double tEnd, double pushAt = -1, double pushDps = 0) {
  Plant p{th0};
  Measurement z;
  z.zeroValid = true; z.focReady = true; z.cartPresent = cart; z.homed = cart; z.limitOk = true;
  z.pivotOk = true; z.wheelOk = true;
  auto measure = [&](double prev, double& rate) {
    double meas = std::round(std::remainder(p.th, 2 * M_PI) / Q) * Q;
    double raw = (meas - prev) / TS;
    if (raw > M_PI / TS) raw -= 2 * M_PI / TS;
    if (raw < -M_PI / TS) raw += 2 * M_PI / TS;
    rate += 0.3 * (raw - rate);
    return meas;
  };
  double prev = std::round(std::remainder(p.th, 2 * M_PI) / Q) * Q, rate = 0;
  z.theta = prev; z.thetaDot = 0; z.x = 0; z.xDot = 0; z.omega = 0;
  const char* why;
  {  // the mode is chosen while the pendulum hangs still, then it is lifted / released
    Measurement hang = z;
    hang.theta = M_PI; hang.thetaDot = 0;
    if (!c.setMode(m, hang, &why)) { std::printf("  setMode refused: %s\n", why); return {}; }
  }
  if (!c.request(req, z, &why)) { std::printf("  request refused: %s\n", why); return {}; }
  Run r;
  Command cmd;
  double tailSq = 0; int tailN = 0; bool pushed = false;
  double uq[64] = {0}; int uqHead = 0; double uExec = 0;  // latency ring buffer
  gTailAccelMax = 0;
  for (double t = 0, tn = 0; t < tEnd; t += DT) {
    if (pushAt >= 0 && !pushed && t >= pushAt) { p.thd += pushDps * M_PI / 180; pushed = true; }
    if (t >= tn - 1e-12) {
      double meas = measure(prev, rate);
      prev = meas;
      z.theta = meas; z.thetaDot = rate; z.x = p.x; z.xDot = p.xd; z.omega = p.w;
      State before = c.state();
      cmd = c.step(z);
      if (before == State::SWINGUP && c.state() == State::BALANCE) r.tCatch = t;
      uq[(uqHead + gLatencySteps) % 64] = cmd.cartEnable ? cmd.cartAccel : 0.0;
      uExec = uq[uqHead]; uq[uqHead] = 0; uqHead = (uqHead + 1) % 64;
      tn += TS;
    }
    double u = cmd.cartEnable ? uExec : -40 * p.xd;  // disabled stepper: stops quickly
    if (!cart) u = 0;
    if (t > tEnd - 1.0) gTailAccelMax = std::fmax(gTailAccelMax, std::fabs(u));
    auto f = [&](double th, double thd, double w, double out[3]) {
      double tau = cmd.wheelEnable ? A_MOT * (cmd.wheelVolt - KT * w) : 0.0;
      double fr = TAU_F * std::tanh(thd / 0.01);
      double thdd = (MGL * std::sin(th) - ML * u * std::cos(th) - tau - fr) / JP;
      out[0] = thd; out[1] = thdd; out[2] = tau / IW - thdd;
    };
    double k1[3], k2[3], k3[3], k4[3];
    f(p.th, p.thd, p.w, k1);
    f(p.th + DT / 2 * k1[0], p.thd + DT / 2 * k1[1], p.w + DT / 2 * k1[2], k2);
    f(p.th + DT / 2 * k2[0], p.thd + DT / 2 * k2[1], p.w + DT / 2 * k2[2], k3);
    f(p.th + DT * k3[0], p.thd + DT * k3[1], p.w + DT * k3[2], k4);
    p.th += DT / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
    p.thd += DT / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
    p.w += DT / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
    p.xd += u * DT; p.x += p.xd * DT;
    r.xMax = std::fmax(r.xMax, std::fabs(p.x));
    if (t > tEnd - 1.0) { double a = std::remainder(p.th, 2 * M_PI); tailSq += a * a; ++tailN; }
  }
  r.end = c.state();
  r.thRms = std::sqrt(tailSq / tailN) * 180 / M_PI;
  // 1.5 deg: pivot friction + AS5600 steps leave a slow (~0.9 s) +-1.4 deg sway with the delay-robust gains.
  r.balanced = r.end == State::BALANCE && r.thRms < 1.5;
  return r;
}


// One plant integration step (RK4) under a command; shared by the auto tests.
static void plantStep(Plant& p, const Command& cmd, bool cart) {
  double u = cmd.cartEnable ? cmd.cartAccel : -40 * p.xd;
  if (!cart) u = 0;
  auto f = [&](double th, double thd, double w, double out[3]) {
    double tau = cmd.wheelEnable ? A_MOT * (cmd.wheelVolt - KT * w) : 0.0;
    double fr = TAU_F * std::tanh(thd / 0.01);
    double thdd = (MGL * std::sin(th) - ML * u * std::cos(th) - tau - fr) / JP;
    out[0] = thd; out[1] = thdd; out[2] = tau / IW - thdd;
  };
  double k1[3], k2[3], k3[3], k4[3];
  f(p.th, p.thd, p.w, k1);
  f(p.th + DT / 2 * k1[0], p.thd + DT / 2 * k1[1], p.w + DT / 2 * k1[2], k2);
  f(p.th + DT / 2 * k2[0], p.thd + DT / 2 * k2[1], p.w + DT / 2 * k2[2], k3);
  f(p.th + DT * k3[0], p.thd + DT * k3[1], p.w + DT * k3[2], k4);
  p.th += DT / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
  p.thd += DT / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
  p.w += DT / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
  p.xd += u * DT; p.x += p.xd * DT;
}

struct AutoRun {
  double tDampDone = -1, tSwing = -1, tBalance = -1, xMax = 0;
  int inits = 0, homes = 0;
  State end = State::SAFE;
};

// Whole hands-free chain: the pendulum is released at offset th0 from straight
// down (it swings), AutoStart runs INIT / HOME / DAMP / SWING by itself.
static AutoRun simAuto(Mode m, double offDeg, bool cart, double tEnd, bool focReady, bool homed) {
  Controller c;
  AutoStart a;
  Plant p{M_PI + offDeg * M_PI / 180};
  Measurement z;
  z.zeroValid = true; z.focReady = focReady; z.cartPresent = cart; z.homed = homed; z.limitOk = true;
  z.pivotOk = true; z.wheelOk = true;
  const char* why;
  { Measurement hang = z; hang.theta = M_PI; c.setMode(m, hang, &why); }
  a.go();
  AutoRun r;
  Command cmd;
  double prev = std::remainder(p.th, 2 * M_PI), rate = 0;
  int homeTicks = -1;
  for (double t = 0, tn = 0; t < tEnd; t += DT) {
    if (t >= tn - 1e-12) {
      double meas = std::round(std::remainder(p.th, 2 * M_PI) / Q) * Q;
      double raw = (meas - prev) / TS;
      if (raw > M_PI / TS) raw -= 2 * M_PI / TS;
      if (raw < -M_PI / TS) raw += 2 * M_PI / TS;
      rate += 0.3 * (raw - rate);
      prev = meas;
      z.theta = meas; z.thetaDot = rate; z.x = p.x; z.xDot = p.xd; z.omega = p.w;
      if (homeTicks >= 0 && --homeTicks < 0) {  // pretend homing took 1 s and left x = 0
        z.homed = true; p.x = 0; p.xd = 0;
        c.request(Request::HOME_DONE, z, &why);
      }
      State before = c.state();
      AutoAction act = a.update(c, z, TS);
      if (act == AutoAction::DO_INIT) { z.focReady = true; ++r.inits; }
      if (act == AutoAction::DO_HOME) { homeTicks = 500; ++r.homes; }
      cmd = (c.state() == State::HOMING) ? Command() : c.step(z);
      if (before == State::DAMPING && c.state() == State::SAFE) r.tDampDone = t;
      if (act == AutoAction::STARTED) r.tSwing = t;
      if (before == State::SWINGUP && c.state() == State::BALANCE) r.tBalance = t;
      tn += TS;
    }
    plantStep(p, cmd, cart);
    r.xMax = std::fmax(r.xMax, std::fabs(p.x));
  }
  r.end = c.state();
  return r;
}

static int fails = 0;
static void check(bool ok, const char* name) {
  std::printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok) ++fails;
}

int main() {
  {
    Controller c;
    Run r = sim(c, Mode::B_CART, M_PI - 1e-3, Request::SWING, true, 8.0);
    std::printf("  B swing-up: catch %.2f s, |x|max %.0f mm, end %s, rms %.2f deg\n", r.tCatch, r.xMax * 1e3, stateName(r.end), r.thRms);
    check(r.balanced && r.tCatch > 0 && r.tCatch < 4 && r.xMax < 0.14, "mode B swings up and balances inside the soft limit");
  }
  {
    Controller c;
    Run r = sim(c, Mode::C_BOTH, M_PI - 1e-3, Request::SWING, true, 8.0);
    std::printf("  C swing-up: catch %.2f s, |x|max %.0f mm, end %s, rms %.2f deg\n", r.tCatch, r.xMax * 1e3, stateName(r.end), r.thRms);
    check(r.balanced && r.tCatch > 0 && r.tCatch < 4 && r.xMax < 0.14, "mode C swings up and balances inside the soft limit");
  }
  {
    Controller c;
    Run r = sim(c, Mode::A_WHEEL, M_PI - 1e-3, Request::SWING, false, 8.0);
    std::printf("  A swing-up (no rail): catch %.2f s, end %s, rms %.2f deg (%s)\n", r.tCatch, stateName(r.end), r.thRms, c.fault());
    check(r.balanced && r.tCatch > 0 && r.tCatch < 5, "mode A swings up with the wheel and balances (no rail)");
  }
  {
    Controller c;
    Run r = sim(c, Mode::A_WHEEL, 3 * M_PI / 180, Request::ARM, true, 4.0, 2.0, 40);
    std::printf("  A ARM at 3 deg + 40 deg/s push: end %s, |x|max %.1f mm, rms %.2f deg\n", stateName(r.end), r.xMax * 1e3, r.thRms);
    check(r.balanced && r.xMax < 0.002, "mode A balances on the rail with the cart held");
  }
  {  // arm cable wind-up counter (12-19 external review #4)
    Controller c;
    Measurement m;
    m.zeroValid = true; m.focReady = true; m.cartPresent = false; m.pivotOk = true; m.wheelOk = true; m.limitOk = true;
    m.theta = M_PI; m.thetaDot = 0;
    const char* why;
    c.setMode(Mode::A_WHEEL, m, &why);
    // turn the arm 1.2 times by hand while idle: counted, still allowed to start (limit 1.5 - 0.5 = 1.0? no: refused)
    double th = M_PI;
    for (int i = 0; i < 1200; ++i) { th += 2 * M_PI * 1.2 / 1200; m.theta = std::remainder(th, 2 * M_PI); c.step(m); }
    m.theta = M_PI; m.thetaDot = 0;
    const bool refused = !c.request(Request::SWING, m, &why);
    std::printf("  wound 1.2 turns: turns %.2f, SWING %s (%s)\n", c.turns(), refused ? "refused" : "accepted", why);
    for (int i = 0; i < 1200; ++i) { th -= 2 * M_PI * 1.2 / 1200; m.theta = std::remainder(th, 2 * M_PI); c.step(m); }
    m.theta = M_PI;
    const bool ok = c.request(Request::SWING, m, &why);
    std::printf("  unwound by hand: turns %.2f, SWING %s\n", c.turns(), ok ? "accepted" : why);
    check(refused && ok && std::fabs(c.turns()) < 0.01, "arm turn counter blocks starts when wound and follows hand unwinding");
    // while running (damping a spinning arm): past 1.5 turns -> fault, not retryable, CLEAR refused until unwound
    c.request(Request::STOP, m, &why);
    m.thetaDot = 0;
    const bool damping = c.request(Request::DAMP, m, &why);
    std::printf("  DAMP %s\n", damping ? "started" : why);
    for (int i = 0; i < 2000 && c.state() != State::FAULT; ++i) { th += 2 * M_PI * 2.0 / 2000; m.theta = std::remainder(th, 2 * M_PI); m.thetaDot = 6; c.step(m); }
    const bool clr = c.request(Request::CLEAR, m, &why);
    std::printf("  spun while running: state %s, fault %s, turns %.2f, CLEAR %s\n", stateName(c.state()), c.fault(), c.turns(), clr ? "accepted" : "refused");
    check(c.state() == State::FAULT && !faultIsRetryable(c.fault()) && !clr, "winding past 1.5 turns faults and CLEAR waits for unwinding");
  }
  {  // delay robustness (12-19 external review #13): 12 ms of stepper latency, B must stay calm
    gLatencySteps = 6;
    Controller c;
    Run r = sim(c, Mode::B_CART, 2 * M_PI / 180, Request::ARM, true, 5.0, 1.0, 40);
    std::printf("  B with 12 ms latency: end %s, rms %.2f deg, last-second |u|max %.1f m/s^2\n", stateName(r.end), r.thRms, gTailAccelMax);
    check(r.balanced && gTailAccelMax < 5.0, "mode B balances calmly with 12 ms stepper latency");
    Controller old;
    const float kOld[4] = {-381.9f, -27.5f, -175.7f, -116.8f};  // pre-12-19 pure LQR gains
    for (int i = 0; i < 4; ++i) old.gains.kB[i] = kOld[i];
    Run ro = sim(old, Mode::B_CART, 2 * M_PI / 180, Request::ARM, true, 5.0, 1.0, 40);
    std::printf("  (old LQR gains, same latency: last-second |u|max %.1f m/s^2)\n", gTailAccelMax);
    check(gTailAccelMax > 10.0, "old LQR gains chatter at the accel limit with latency (model sanity)");
    (void)ro;
    gLatencySteps = 3;
  }
  {
    Controller c;
    Run r = sim(c, Mode::B_CART, 0.0, Request::ARM, true, 5.0, 2.0, 80);
    std::printf("  B push 80 deg/s: mode %s, end %s, |x|max %.0f mm\n", modeName(c.mode()), stateName(r.end), r.xMax * 1e3);
    check(c.mode() == Mode::B_CART && r.balanced && r.xMax < 0.14, "mode B rejects an 80 deg/s push");
  }
  {
    Controller c;
    Measurement z;
    z.zeroValid = z.pivotOk = z.focReady = z.homed = true; z.cartPresent = false;
    z.theta = M_PI;
    const char* why;
    check(!c.setMode(Mode::B_CART, z, &why), "B refused without rail");
    z.cartPresent = true;
    z.theta = 1.0; z.thetaDot = 2.0;
    check(!c.setMode(Mode::C_BOTH, z, &why), "mode change refused while swinging");
    z.theta = M_PI; z.thetaDot = 0;
    check(c.setMode(Mode::B_CART, z, &why), "mode change allowed when hanging still");
    z.homed = false;
    check(!c.request(Request::SWING, z, &why), "B swing refused before HOME");
    z.homed = true;
    check(c.request(Request::SWING, z, &why), "B swing accepted after HOME");
    z.limitOk = false;
    c.step(z);
    check(c.state() == State::FAULT, "open limit switch trips a fault");
    check(!c.setMode(Mode::A_WHEEL, z, &why), "mode change refused in FAULT");
    c.request(Request::CLEAR, z, &why);
    z.limitOk = true;
    check(c.request(Request::SWING, z, &why), "swing accepted again after CLEAR");
    z.x = 0.125; z.xDot = 1.0;  // inside the soft limit but needs 33 mm to stop
    c.step(z);
    check(c.state() == State::FAULT && std::string(c.fault()) == "cart would overrun the end",
          "fast cart near the end trips before the soft limit (braking distance)");
    c.request(Request::CLEAR, z, &why);
    z.x = 0.0; z.xDot = 0.0;
    check(c.request(Request::SWING, z, &why), "swing accepted again");
    z.x = 0.112; z.xDot = 1.0;  // 112 + 33.3 = 145.3 < 150 without latency, + 6 mm of queued steps = 151.3
    c.step(z);
    check(c.state() == State::FAULT && std::string(c.fault()) == "cart would overrun the end",
          "brake prediction includes the step-queue latency");
    check(faultIsRetryable("fell over") && !faultIsRetryable("limit switch") && !faultIsRetryable("cart would overrun the end"),
          "only a fall may be cleared by a gesture / the demo loop");
  }
  {  // gesture UI
    GestureUi ui;
    Measurement z;
    z.zeroValid = z.pivotOk = true;
    auto hold = [&](double offDeg, double secs) {
      UiAction got = UiAction::NONE;
      z.theta = M_PI + offDeg * M_PI / 180; z.thetaDot = 0;
      for (double t = 0; t < secs; t += 0.002) {
        UiAction a = ui.update(z, State::SAFE, 0.002f);
        if (a != UiAction::NONE) got = a;
      }
      return got;
    };
    check(hold(-40, 1.5) == UiAction::NONE, "gesture ignored until the arm has been seen at the bottom");
    hold(0, 0.1);
    check(hold(-40, 0.5) == UiAction::NONE, "gesture needs the full hold time");
    hold(0, 0.1);
    check(hold(-40, 1.2) == UiAction::NEXT_MODE, "bob held on the +X side = NEXT_MODE");
    check(hold(-40, 2.0) == UiAction::NONE, "one action per gesture");
    hold(0, 0.1);
    check(hold(+40, 1.2) == UiAction::GO, "bob held on the -X side = GO");
    hold(0, 0.1);
    check(hold(+90, 2.0) == UiAction::NONE, "beyond 70 deg is not a gesture");
    hold(0, 0.1);
    z.theta = M_PI - 0.7; z.thetaDot = 0;
    bool none = true;
    for (int i = 0; i < 1000; ++i) none &= ui.update(z, State::BALANCE, 0.002f) == UiAction::NONE;
    check(none, "gestures ignored while running");
    check(nextMode(Mode::A_WHEEL, true) == Mode::B_CART && nextMode(Mode::C_BOTH, true) == Mode::A_WHEEL &&
              nextMode(Mode::A_WHEEL, false) == Mode::A_WHEEL, "mode cycle A->B->C->A, A only without rail");
  }
  {
    AutoRun r = simAuto(Mode::B_CART, 50, true, 20.0, false, false);
    std::printf("  B hands-free from a 50 deg release: homes %d, damped %.2f s, swing %.2f s, balance %.2f s, |x|max %.0f mm, end %s\n",
                r.homes, r.tDampDone, r.tSwing, r.tBalance, r.xMax * 1e3, stateName(r.end));
    check(r.homes == 1 && r.tDampDone > 0 && r.tDampDone < 8 && r.tBalance > 0 && r.end == State::BALANCE && r.xMax < 0.14,
          "mode B: GO -> HOME -> damp -> swing-up -> balance, no laptop");
  }
  {
    AutoRun r = simAuto(Mode::A_WHEEL, -50, false, 25.0, false, false);
    std::printf("  A hands-free from a 50 deg release: inits %d, damped %.2f s, swing %.2f s, balance %.2f s, end %s\n",
                r.inits, r.tDampDone, r.tSwing, r.tBalance, stateName(r.end));
    check(r.inits == 1 && r.tDampDone > 0 && r.tBalance > 0 && r.end == State::BALANCE,
          "mode A: GO -> INIT -> wheel damps -> swing-up -> balance");
  }
  {
    AutoRun r = simAuto(Mode::C_BOTH, 50, true, 20.0, true, true);
    std::printf("  C hands-free (already homed): damped %.2f s, balance %.2f s, end %s\n", r.tDampDone, r.tBalance, stateName(r.end));
    check(r.homes == 0 && r.tBalance > 0 && r.end == State::BALANCE, "mode C: no re-home when already homed");
  }
  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
