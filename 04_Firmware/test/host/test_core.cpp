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
// Wheel speed as the firmware sees it: SimpleFOC LPF_velocity Tf = 10 ms updated every 2 ms
// (alpha = Tf / (Tf + Ts) = 5/6). 12-19 second review: the old test read the true wheel speed.
static const double W_ALPHA = 0.01 / (0.01 + 0.002);
static double gTailAccelMax = 0;  // max |cart accel| actually executed in the last second of sim()
static const double TS = 0.002, DT = 2e-4, Q = 0.087890625 * M_PI / 180.0;

struct Plant {
  double th, thd = 0, w = 0, x = 0, xd = 0;
};

// Bring a fresh controller to "homed, cable confirmed straight" the way the firmware does.
static void prepare(Controller& c, Measurement z) {
  const char* why;
  z.theta = M_PI; z.thetaDot = 0;
  c.confirmUnwound(z, &why);
  if (z.cartPresent) {
    c.request(Request::HOME_START, z, &why);
    c.request(Request::HOME_DONE, z, &why);
  }
}

struct Run {
  bool balanced = false;
  double tCatch = -1, xMax = 0, thRms = 0;
  State end = State::SAFE;
};

static Run sim(Controller& c, Mode m, double th0, Request req, bool cart, double tEnd, double pushAt = -1, double pushDps = 0) {
  Plant p{th0};
  Measurement z;
  z.zeroValid = true; z.focReady = true; z.cartPresent = cart;
  z.pivotOk = true; z.wheelOk = true;
  prepare(c, z);
  double wf = 0;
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
      wf = W_ALPHA * wf + (1 - W_ALPHA) * p.w;
      z.theta = meas; z.pivotRaw = meas; z.thetaDot = rate; z.x = p.x; z.xDot = p.xd; z.omega = wf;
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
  int inits = 0, homes = 0, needHome = 0;
  State end = State::SAFE;
};

// Whole hands-free chain: the pendulum is released at offset th0 from straight
// down (it swings), AutoStart runs INIT / HOME / DAMP / SWING by itself.
static AutoRun simAuto(Mode m, double offDeg, bool cart, double tEnd, bool focReady, bool homed, bool manualHome = false) {
  Controller c;
  AutoStart a;
  a.manualHome = manualHome;
  Plant p{M_PI + offDeg * M_PI / 180};
  Measurement z;
  z.zeroValid = true; z.focReady = focReady; z.cartPresent = cart;
  z.pivotOk = true; z.wheelOk = true;
  const char* why;
  { Measurement hang = z; hang.theta = M_PI; c.setMode(m, hang, &why); c.confirmUnwound(hang, &why);
    if (homed) { c.request(Request::HOME_START, hang, &why); c.request(Request::HOME_DONE, hang, &why); } }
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
      z.theta = meas; z.pivotRaw = meas; z.thetaDot = rate; z.x = p.x; z.xDot = p.xd; z.omega = p.w;
      if (homeTicks >= 0 && --homeTicks < 0) {  // pretend homing took 1 s and left x = 0
        p.x = 0; p.xd = 0;
        c.request(Request::HOME_DONE, z, &why);
      }
      State before = c.state();
      AutoAction act = a.update(c, z, TS);
      if (act == AutoAction::DO_INIT) { z.focReady = true; ++r.inits; }
      if (act == AutoAction::DO_HOME) { homeTicks = 500; ++r.homes; }
      if (act == AutoAction::NEEDS_MANUAL_HOME) ++r.needHome;
      cmd = c.step(z);
      if (before == State::DAMPING && (c.state() == State::SAFE || c.state() == State::READY)) r.tDampDone = t;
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
  {  // arm cable wind-up counter (12-19 second review: raw angle, unknown after power-up / gaps, person confirms)
    Controller c;
    Measurement m;
    m.zeroValid = true; m.focReady = true; m.cartPresent = false; m.pivotOk = true; m.wheelOk = true;
    m.theta = M_PI; m.pivotRaw = 1.0f; m.thetaDot = 0;
    const char* why;
    c.setMode(Mode::A_WHEEL, m, &why);
    c.step(m);
    const bool unknownRefused = !c.request(Request::SWING, m, &why);
    std::printf("  power-up: turns known %d, SWING %s (%s)\n", c.turnsKnown(), unknownRefused ? "refused" : "accepted", why);
    check(!c.turnsKnown() && unknownRefused, "after power-up the turn count is unknown and starts are refused");
    m.theta = M_PI + 1.5; m.thetaDot = 0;
    check(!c.confirmUnwound(m, &why), "UNWOUND refused with the arm out at 86 deg");
    m.theta = M_PI + 0.6;
    check(c.confirmUnwound(m, &why) && c.turnsKnown(), "UNWOUND (or the GO gesture) with the arm held 34 deg out is accepted");
    // turn the arm 1.2 times by hand while idle: counted, start refused
    double raw = 1.0, th = M_PI;
    auto turn = [&](double turns, int n, double rate) {
      for (int i = 0; i < n; ++i) {
        raw += 2 * M_PI * turns / n; th += 2 * M_PI * turns / n;
        m.pivotRaw = std::remainder(raw, 2 * M_PI); m.theta = std::remainder(th, 2 * M_PI); m.thetaDot = rate; c.step(m);
      }
    };
    turn(1.2, 1200, 0);
    m.theta = M_PI; m.thetaDot = 0;
    const bool refused = !c.request(Request::SWING, m, &why);
    std::printf("  wound 1.2 turns: turns %.2f, SWING %s (%s)\n", c.turns(), refused ? "refused" : "accepted", why);
    turn(-1.2, 1200, 0);
    m.theta = M_PI;
    const bool ok = c.request(Request::SWING, m, &why);
    std::printf("  unwound by hand: turns %.2f, SWING %s\n", c.turns(), ok ? "accepted" : why);
    check(refused && ok && std::fabs(c.turns()) < 0.01, "arm turn counter blocks starts when wound and follows hand unwinding");
    c.request(Request::STOP, m, &why);
    // ZERO / SIGNP change theta, not the raw angle: no phantom turn
    m.theta = std::remainder(m.theta + 2.5, 2 * M_PI); c.step(m); m.theta = -m.theta; c.step(m);
    check(std::fabs(c.turns()) < 0.01, "a new ZERO / SIGNP does not add a phantom turn (counter on the raw angle)");
    // a 0.2 s reading gap: count unknown
    m.pivotOk = false;
    for (int i = 0; i < 100; ++i) c.step(m);
    m.pivotOk = true; c.step(m);
    check(!c.turnsKnown(), "a 0.2 s pivot reading gap makes the turn count unknown");
    m.theta = M_PI; m.thetaDot = 0; c.confirmUnwound(m, &why);
    // while running (damping a spinning arm): past 1.5 turns -> fault, not retryable, CLEAR refused until unwound
    const bool damping = c.request(Request::DAMP, m, &why);
    std::printf("  DAMP %s\n", damping ? "started" : why);
    for (int i = 0; i < 2000 && c.state() != State::FAULT; ++i) {
      raw += 2 * M_PI * 2.0 / 2000; th += 2 * M_PI * 2.0 / 2000;
      m.pivotRaw = std::remainder(raw, 2 * M_PI); m.theta = std::remainder(th, 2 * M_PI); m.thetaDot = 6; c.step(m);
    }
    const bool clr = c.request(Request::CLEAR, m, &why);
    std::printf("  spun while running: state %s, fault %s, turns %.2f, CLEAR %s (%s)\n", stateName(c.state()), c.fault(), c.turns(), clr ? "accepted" : "refused", why);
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
    // 20 ms latency with the firmware's wheel-speed filter (12-19 second review: mode C was at the edge)
    gLatencySteps = 10;
    Controller cc;
    Run rc = sim(cc, Mode::C_BOTH, 2 * M_PI / 180, Request::ARM, true, 6.0, 1.0, 40);
    std::printf("  C with 20 ms latency + 10 ms wheel filter: end %s, rms %.2f deg, last-second |u|max %.1f m/s^2\n", stateName(rc.end), rc.thRms, gTailAccelMax);
    check(rc.balanced && gTailAccelMax < 5.0, "mode C balances with 20 ms stepper latency and the wheel-speed filter");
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
    z.zeroValid = z.pivotOk = z.focReady = z.wheelOk = true; z.cartPresent = false;
    z.theta = M_PI;
    const char* why;
    c.confirmUnwound(z, &why);
    check(!c.setMode(Mode::B_CART, z, &why), "B refused without rail");
    z.cartPresent = true;
    z.theta = 1.0; z.thetaDot = 2.0;
    check(!c.setMode(Mode::C_BOTH, z, &why), "mode change refused while swinging");
    z.theta = M_PI; z.thetaDot = 0;
    check(c.setMode(Mode::B_CART, z, &why), "mode change allowed when hanging still");
    check(!c.request(Request::SWING, z, &why), "B swing refused before HOME");
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    check(c.homed() && c.request(Request::SWING, z, &why), "B swing accepted after HOME");
    z.minusOk = false;
    c.step(z);
    check(c.state() == State::FAULT && !c.homed(), "open -X switch trips a fault and invalidates HOME");
    check(!c.setMode(Mode::A_WHEEL, z, &why), "mode change refused in FAULT");
    check(!c.request(Request::CLEAR, z, &why), "CLEAR refused while the switch is still open");
    z.minusOk = true;
    check(c.request(Request::CLEAR, z, &why), "CLEAR accepted once it is closed");
    check(!c.request(Request::SWING, z, &why), "swing refused after the limit trip until HOME again");
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    check(c.request(Request::SWING, z, &why), "swing accepted after HOME again");
    // brake prediction: cartLatency 10 ms, brake 15 m/s^2, stop target 145 - 2 mm margin
    z.x = 0.121; z.xDot = 0.7;  // 121 + 7 + 16.3 = 144.3 > 143
    c.step(z);
    check(c.state() == State::FAULT && std::string(c.fault()) == "cart would overrun the end",
          "fast cart near the end trips before the soft limit (braking distance + latency)");
    z.x = 0; z.xDot = 0; c.request(Request::CLEAR, z, &why);
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    // queued acceleration (12-19 second review P1-07): same x, v; only the command already in the queue differs
    auto queued = [&](float thetaSign) {
      Controller k; Measurement q = z;
      k.confirmUnwound(q, &why); k.setMode(Mode::B_CART, q, &why);
      k.request(Request::HOME_START, q, &why); k.request(Request::HOME_DONE, q, &why);
      q.theta = 0.0f; k.request(Request::ARM, q, &why);
      q.theta = thetaSign * 0.3f; q.x = 0.0f; q.xDot = 0.0f; k.step(q);  // u = -kB0 * theta -> +-15 m/s^2 queued
      q.x = 0.126f; q.xDot = 0.5f; k.step(q);
      return k.state() == State::FAULT;
    };
    const bool outward = queued(+1.0f), inward = queued(-1.0f);
    std::printf("  x 126 mm, 0.5 m/s: trips with +15 m/s^2 queued %d, with -15 queued %d\n", outward, inward);
    check(outward && !inward, "brake prediction counts the acceleration already in the step queue");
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
  {  // lean build (Codex PR 27): never set the manual origin by itself
    AutoRun r = simAuto(Mode::B_CART, 50, true, 10.0, false, false, true);
    std::printf("  lean B GO without HOME: homes %d, manual-home stops %d, swing %.2f s, end %s\n",
                r.homes, r.needHome, r.tSwing, stateName(r.end));
    check(r.homes == 0 && r.needHome == 1 && r.tSwing < 0, "lean: AutoStart never homes by itself, asks for a manual HOME");
    AutoRun h = simAuto(Mode::B_CART, 50, true, 20.0, false, true, true);
    check(h.homes == 0 && h.needHome == 0 && h.end == State::BALANCE, "lean: with a manual HOME done, GO swings up and balances");
  }
  {  // lean build (Codex PR 27): 24 V switched off with USB still powering the ESP32 = plusOk false (IO15 divider)
    Controller c; AutoStart a; a.manualHome = true; a.loop = true;
    Measurement z; z.pivotOk = z.zeroValid = z.focReady = z.wheelOk = true; z.cartPresent = true; z.theta = M_PI; z.pivotRaw = M_PI;
    const char* why;
    c.setMode(Mode::B_CART, z, &why); c.confirmUnwound(z, &why);
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    const bool homedBefore = c.homed();
    z.plusOk = false; c.step(z); a.update(c, z, TS);
    z.plusOk = true;
    for (int i = 0; i < 2000; ++i) { c.step(z); if (a.update(c, z, TS) == AutoAction::DO_HOME) break; }
    check(homedBefore && !c.homed() && c.permitLost() && c.state() == State::FAULT && !a.armed(),
          "lean: 24 V off latches, HOME invalid, stays in FAULT when 24 V returns (manual CLEAR + HOME)");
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
  {  // stop permit / +X switch in every state (12-19 second review P0-01)
    Controller c;
    Measurement z;
    z.zeroValid = z.pivotOk = z.focReady = z.wheelOk = true; z.cartPresent = true; z.theta = M_PI;
    const char* why;
    c.confirmUnwound(z, &why);
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    check(c.state() == State::READY, "READY after HOME");
    z.plusOk = false;  // E-stop pressed with USB still powering the board
    c.step(z);
    check(c.state() == State::FAULT && c.permitLost() && !c.homed(), "E-stop while idle (READY): fault, queue dropped, HOME invalid");
    check(!c.request(Request::CLEAR, z, &why), "CLEAR refused while the E-stop is pressed");
    z.plusOk = true;
    check(c.request(Request::CLEAR, z, &why) && c.state() == State::SAFE, "released + CLEAR -> SAFE (no automatic restart)");
    check(!c.request(Request::JOG, z, &why), "JOG refused until HOME again");
    // no rail (RAIL 0): the -X input is ignored, the E-stop permit is not
    Controller a; Measurement y = z; y.cartPresent = false; y.minusOk = false;
    a.confirmUnwound(y, &why); a.step(y);
    check(a.state() == State::SAFE, "RAIL 0: -X input ignored");
    y.plusOk = false; a.step(y);
    check(a.state() == State::FAULT, "RAIL 0: the E-stop permit still trips");
  }
  {  // homing sequence (host-side stepper + pendulum)
    struct Bench { double x = 0, v = 0, target = 0; enum { IDLE, MOVE, RUN } mode = IDLE; double speed = 0, accel = 0; int dir = 0; };
    // th0Deg: arm offset from straight down at the start (released from rest). flickerAt: the -X input reads
    // open for 6 ms at this time (loose wire). stuck: the stepper never reports "stopped".
    auto runHome = [&](double xStart, int dirSign, bool estopMidway, const char** failWhy, double th0Deg = 0,
                       double flickerAt = -1, bool stuck = false, bool manual = false) {
      Controller c; Homing h; Bench b; Plant p{M_PI + th0Deg * M_PI / 180};
      h.manualZero = manual;
      Measurement z; z.zeroValid = z.pivotOk = z.focReady = z.wheelOk = true; z.cartPresent = true;
      const char* why;
      b.x = xStart;
      double prev = std::round(std::remainder(p.th, 2 * M_PI) / Q) * Q, rate = 0;
      auto meas = [&]() {
        double m = std::round(std::remainder(p.th, 2 * M_PI) / Q) * Q;
        double raw = std::remainder(m - prev, 2 * M_PI) / TS; rate += 0.3 * (raw - rate); prev = m;
        z.theta = m; z.pivotRaw = m; z.thetaDot = rate;
        const double xs = b.x;                               // true position; switch trips at -150 / +150
        z.minusOk = xs > -0.150; z.plusOk = xs < 0.150;
        if (manual) z.minusOk = z.plusOk = true;   // lean build: no switches (inputs forced closed)
        z.x = 0; z.xDot = 0;
      };
      meas();
      c.confirmUnwound(z, &why);
      if (!c.request(Request::HOME_START, z, &why) || !h.start(z, c.limits.hangRate, &why)) { *failWhy = why; return false; }
      double offset = 0;  // controller position = b.x + offset (step counter)
      bool rejected = false;
      for (double t = 0; t < 60; t += TS) {
        if (estopMidway && t > 2.0) z.plusOk = false;
        if (flickerAt > 0 && t > flickerAt && t < flickerAt + 0.006) z.minusOk = false;
        Command cmd = c.step(z);
        (void)cmd;
        if (c.state() == State::FAULT) { *failWhy = c.fault(); return false; }
        z.x = b.x + offset;
        Homing::Op op = h.update(z, stuck || b.mode != Bench::IDLE, rejected, TS);
        switch (op) {
          case Homing::Op::DIR_TEST: b.mode = Bench::MOVE; b.target = b.x - dirSign * h.dirTestDist; b.speed = h.dirTestSpeed; b.accel = h.dirTestAccel; break;
          case Homing::Op::SEEK: b.mode = Bench::RUN; b.dir = -dirSign; b.speed = h.seekSpeed; b.accel = h.seekAccel; break;
          case Homing::Op::CREEP_PLUS: b.mode = Bench::RUN; b.dir = dirSign; b.speed = h.creepSpeed; b.accel = h.seekAccel; break;
          case Homing::Op::CREEP_MINUS: b.mode = Bench::RUN; b.dir = -dirSign; b.speed = h.creepSpeed; b.accel = h.seekAccel; break;
          case Homing::Op::SET_CREEP: offset = -0.150 - b.x; b.v = 0; b.mode = Bench::RUN; b.dir = dirSign; b.speed = h.creepSpeed; b.accel = h.seekAccel; break;
          case Homing::Op::STOP: b.mode = Bench::IDLE; b.v = 0; break;
          case Homing::Op::SET_ZERO: offset = -h.dirTestDist - b.x; b.mode = Bench::MOVE; b.target = 0 - offset; b.speed = h.centreSpeed; b.accel = h.centreAccel; break;
          case Homing::Op::CENTRE: b.mode = Bench::MOVE; b.target = 0 - offset; b.speed = h.centreSpeed; b.accel = h.centreAccel; break;
          case Homing::Op::DONE: c.request(Request::HOME_DONE, z, &why); *failWhy = "done"; return c.homed() && std::fabs(b.x + offset) < 1e-4;
          case Homing::Op::FAIL: *failWhy = h.failReason(); return false;
          default: break;
        }
        // bench stepper: trapezoid, 10 sub-steps; the pendulum sees the cart acceleration
        for (int k = 0; k < 10; ++k) {
          const double dt = TS / 10; double a = 0;
          if (b.mode == Bench::RUN) {
            double want = b.dir * b.speed; a = std::fabs(want - b.v) < b.accel * dt ? (want - b.v) / dt : (want > b.v ? b.accel : -b.accel);
            if (b.dir * 1 == 0) a = 0;
          } else if (b.mode == Bench::MOVE) {
            double d = b.target - b.x; double stopD = b.v * b.v / (2 * b.accel);
            if (std::fabs(d) < 2e-6 && std::fabs(b.v) < 0.01) { b.x = b.target; b.v = 0; b.mode = Bench::IDLE; }
            else if (std::fabs(d) <= stopD + 1e-6 && d * b.v > 0) a = -b.v * b.v / (2 * std::fabs(d)) * (b.v > 0 ? 1 : -1);
            else a = (d > 0 ? 1 : -1) * b.accel;
            if (std::fabs(b.v + a * dt) > b.speed && a * b.v > 0) a = 0;
          }
          b.v += a * dt; b.x += b.v * dt;
          Command u; u.cartEnable = true; u.cartAccel = a * dirSign;  // the pendulum feels the REAL motion
          // (the plant's u is in +X; a reversed DIR means the real motion is mirrored)
          Command real; real.cartEnable = true; real.cartAccel = a;
          for (int j = 0; j < 1; ++j) {
            const double dtP = dt;
            double thdd = (MGL * std::sin(p.th) - ML * real.cartAccel * std::cos(p.th) - TAU_F * std::tanh(p.thd / 0.01)) / JP;
            p.thd += thdd * dtP; p.th += p.thd * dtP;
          }
          (void)u;
        }
        meas();
        z.x = b.x + offset;
      }
      *failWhy = "timeout"; return false;
    };
    const char* why = "";
    {  // lean build (manual zero): cart put on the 0 mark (true x = 0) -> direction test, back to the mark, x = 0 there
      double endX = 0;
      bool okm = runHome(0.0, +1, false, &why, 0, -1, false, true);
      std::printf("  lean HOME from the 0 mark: %s (%s)\n", okm ? "done" : "failed", why);
      check(okm, "lean HOME: direction test, then x = 0 at the start mark, no switch sought");
      okm = runHome(0.0, -1, false, &why, 0, -1, false, true);
      std::printf("  lean HOME with DIR reversed: %s (%s)\n", okm ? "done" : "refused", why);
      check(!okm, "lean HOME: reversed DIR still refused by the direction test");
      (void)endX;
    }
    bool ok = runHome(0.02, +1, false, &why);
    std::printf("  HOME from x = +20 mm: %s (%s)\n", ok ? "done at 0" : "failed", why);
    check(ok, "HOME: direction test, seek, back-off, centre, arrival checked");
    ok = runHome(0.02, -1, false, &why);
    std::printf("  HOME with DIR reversed: %s (%s)\n", ok ? "done" : "refused", why);
    check(!ok && std::string(why).find("towards +X") != std::string::npos, "HOME stops after 4 mm when the cart moves the wrong way");
    ok = runHome(0.02, +1, true, &why);
    std::printf("  E-stop during the seek: %s (%s)\n", ok ? "done" : "stopped", why);
    check(!ok && std::string(why).find("E-stop") != std::string::npos, "E-stop during HOME is never taken for the home switch");
    ok = runHome(-0.151, +1, false, &why);
    std::printf("  start on the -X switch: %s (%s)\n", ok ? "done" : "refused", why);
    check(!ok, "HOME refused when the -X switch is already open");
    // Third review P0-02: a residual swing of 3-4 deg let a REVERSED direction pass the old test.
    bool allRefused = true, allDone = true;
    for (double off : {-4.0, -3.0, -1.5, 1.5, 3.0, 4.0, 8.0}) {
      const char* w = "";
      const bool rev = runHome(0.02, -1, false, &w, off);
      const bool fwd = runHome(0.02, +1, false, &why, off);
      std::printf("  start swinging %+.1f deg: DIR reversed -> %s (%s); correct -> %s\n", off, rev ? "PASSED" : "refused", w,
                  fwd ? "done" : why);
      allRefused = allRefused && !rev && std::string(w).find("towards +X") != std::string::npos;
      allDone = allDone && fwd;
    }
    check(allRefused, "HOME: reversed DIR refused for every starting swing up to 8 deg (stillness gate)");
    check(allDone, "HOME: correct DIR completes after the arm settles, for every starting swing up to 8 deg");
    ok = runHome(0.02, +1, false, &why, 0, 1.0);
    std::printf("  -X input flickers 6 ms in mid-seek: %s (%s)\n", ok ? "done" : "stopped", why);
    check(!ok, "HOME: a short -X wire break in mid-seek is not taken for the switch (two touches must agree)");
    ok = runHome(0.02, +1, false, &why, 0, -1, true);
    std::printf("  stepper never reports stopped: %s (%s)\n", ok ? "done" : "stopped", why);
    check(!ok && std::string(why).find("did not finish") != std::string::npos, "HOME: a test move that never ends fails (no endless busy)");
    {
      Homing h; Measurement z; const char* w;
      z.zeroValid = false; z.pivotOk = true; z.theta = M_PI;
      check(!h.start(z, 0.35f, &w), "HOME refused without ZERO");
    }
    {  // Round-4 Codex review: hanging sits on the +-pi seam; 0.09 deg jitter across it must count as still
      Homing h; Measurement z; const char* w;
      z.zeroValid = z.pivotOk = z.plusOk = z.minusOk = true; z.theta = wrapPi(float(M_PI) + 0.000767f);
      bool started = h.start(z, 0.35f, &w), dirTest = false;
      for (int i = 0; i < 7500 && !dirTest; ++i) {  // 15 s at 2 ms
        z.theta = wrapPi(float(M_PI) + ((i / 50) % 2 ? -0.000767f : 0.000767f));
        Homing::Op op = h.update(z, false, false, 0.002f);
        if (op == Homing::Op::FAIL) break;
        dirTest = (op == Homing::Op::DIR_TEST);
      }
      check(started && dirTest, "HOME: jitter across the +-pi seam at the bottom counts as still (direction test starts)");
    }
  }
  {  // JOG, PULSE, loop-late, swing timeout, STOP disarms the demo loop
    Controller c; Measurement z; const char* why;
    z.zeroValid = z.pivotOk = z.focReady = z.wheelOk = true; z.cartPresent = true; z.theta = M_PI;
    c.confirmUnwound(z, &why);
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    check(c.request(Request::JOG, z, &why) && c.state() == State::JOGGING, "JOG is a state of its own (not READY, so nothing stops it)");
    Command k = c.step(z);
    check(c.state() == State::JOGGING && !k.cartEnable, "JOGGING survives a control step");
    z.x = 0.15f; c.step(z);
    check(c.state() == State::FAULT, "a jog past the soft limit trips");
    z.x = 0; c.request(Request::CLEAR, z, &why);
    c.setPulseVolt(2.0f);
    check(c.request(Request::PULSE, z, &why) && c.state() == State::PULSE, "PULSE accepted when hanging still and idle");
    int n = 0; float d = 0; bool got = false;
    for (; n < 400 && !got; ++n) { Command q = c.step(z); if (n == 10) check(q.wheelEnable && q.wheelVolt == 2.0f, "PULSE drives the wheel"); got = c.takePulseResult(&d); }
    check(got && n > 170 && n < 180 && c.state() == State::SAFE, "PULSE ends by itself after 0.35 s and reports");
    z.theta = M_PI - 0.5f;
    check(!c.request(Request::PULSE, z, &why), "PULSE refused while swinging");
    z.theta = M_PI;
    c.request(Request::SWING, z, &why);
    z.dt = 0.012f; c.step(z);
    check(c.state() == State::FAULT && std::string(c.fault()) == "control loop late", "a 12 ms control period while running trips");
    z.dt = 0.002f; c.request(Request::CLEAR, z, &why);
    c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
    c.limits.swingTimeout = 1.0f;
    c.request(Request::SWING, z, &why);
    for (int i = 0; i < 600 && c.state() == State::SWINGUP; ++i) c.step(z);  // the hanging arm never gets up (no plant)
    check(c.state() == State::FAULT && std::string(c.fault()) == "swing-up took too long", "swing-up has a time limit");
    // demo loop: armed -> a fall restarts; STOP disarms -> it does not
    AutoStart a; a.loop = true;
    Controller f; Measurement y = z; f.confirmUnwound(y, &why);
    f.request(Request::HOME_START, y, &why); f.request(Request::HOME_DONE, y, &why);
    a.arm(); f.trip("fell over"); a.update(f, y, TS);
    check(a.busy(), "demo loop restarts after a fall while armed");
    a.disarm(); a.update(f, y, TS);
    check(!a.busy() && !a.armed(), "STOP disarms: no restart after the fall");
  }
  {  // third external review (12-19) regressions, cases from the reviewer's repro_r3.cpp
    auto ok = []() { Measurement z; z.theta = M_PI; z.pivotOk = z.zeroValid = z.focReady = z.wheelOk = true; return z; };
    const char* why = "";
    {  // P0-01: fall, then the permit opens and comes back: never a restart without a person
      Controller c; AutoStart a; Measurement z = ok();
      c.confirmUnwound(z, &why);
      c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
      c.request(Request::SWING, z, &why);
      z.theta = 0; c.step(z); z.theta = 1; c.step(z);  // balance, then fell over
      a.loop = true; a.arm(); a.update(c, z, TS);
      z.theta = M_PI;
      bool armedWhileOpen = true;
      for (int i = 0; i < 3000; ++i) {
        z.plusOk = i >= 100;
        c.step(z);
        a.update(c, z, TS);
        if (i == 99) armedWhileOpen = a.armed();
      }
      std::printf("  fall + permit lost 0.2 s + restored, 6 s later: %s, fault %s, loop %s\n", stateName(c.state()), c.fault(),
                  a.armed() ? "armed" : "off");
      check(c.state() == State::FAULT && c.permitLost() && !c.faultRetryable() && !a.armed() && !armedWhileOpen,
            "fall, then E-stop, then release: stays in FAULT, demo loop disarmed (no swing-up without a person)");
      a.go();
      for (int i = 0; i < 1000; ++i) { c.step(z); a.update(c, z, TS); }
      check(c.state() == State::FAULT, "even a GO does nothing until a manual CLEAR after a lost permit");
      check(c.request(Request::CLEAR, z, &why) && c.state() == State::SAFE && !c.permitLost(),
            "manual CLEAR ends the latch and leaves everything off (SAFE, not homed)");
      check(!c.homed(), "HOME is invalid after the permit was lost");
    }
    {  // a second, non-retryable cause while already in FAULT (here the -X wire) also stops the loop
      Controller c; AutoStart a; Measurement z = ok();
      c.confirmUnwound(z, &why);
      c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
      c.trip("fell over"); a.loop = true; a.arm();
      z.minusOk = false; c.step(z); z.minusOk = true;
      a.update(c, z, TS);
      check(!c.faultRetryable() && !a.busy(), "fell over + -X opened afterwards: not retryable, no restart");
    }
    {  // P0-06: UNWOUND needs ZERO and a still arm; a 0.5 s period makes the count unknown
      Controller c; Measurement z = ok();
      z.zeroValid = false; z.theta = 0; z.thetaDot = 2;
      check(!c.confirmUnwound(z, &why), "UNWOUND refused without ZERO");
      z = ok(); z.thetaDot = 2;
      check(!c.confirmUnwound(z, &why), "UNWOUND refused while the arm moves (2 rad/s)");
      z = ok(); c.confirmUnwound(z, &why); c.step(z); z.dt = 0.5f; c.step(z);
      check(!c.turnsKnown(), "a 500 ms gap between two valid readings makes the turn count unknown");
    }
    {  // P0-06: a late loop while jogging in mode A invalidates HOME
      Controller c; Measurement z = ok(); z.cartPresent = true;
      c.confirmUnwound(z, &why);
      c.request(Request::HOME_START, z, &why); c.request(Request::HOME_DONE, z, &why);
      c.request(Request::JOG, z, &why); z.dt = 0.012f; c.step(z);
      check(c.state() == State::FAULT && !c.homed(), "mode A: a fault while jogging invalidates HOME");
    }
    {  // P0-06: PULSE in mode B is supervised like any wheel use; refused with the turn count unknown
      Controller c; Measurement z = ok();
      c.setMode(Mode::B_CART, z, &why); c.setPulseVolt(2);
      check(!c.request(Request::PULSE, z, &why), "PULSE refused while the arm turn count is unknown");
      c.confirmUnwound(z, &why);
      c.request(Request::PULSE, z, &why);
      z.wheelOk = false;
      Command u = c.step(z);
      check(c.state() == State::FAULT && !u.wheelEnable, "mode B PULSE with the wheel sensor lost: fault, wheel off");
    }
    {  // P0-06: the swing-up limit runs on the measured period (6 ms periods: still 15 s, not 45 s)
      Controller c; Measurement z = ok(); c.confirmUnwound(z, &why);
      c.limits.lateTrip = 0.010f;  // let 6 ms through to see the timer
      c.request(Request::SWING, z, &why);
      z.dt = 0.006f; int n = 0;
      while (c.state() == State::SWINGUP && n < 10000) { c.step(z); ++n; }
      std::printf("  swing-up timer with 6 ms periods: fault after %.1f s\n", n * 0.006);
      check(c.state() == State::FAULT && n * 0.006 < 15.1, "swing-up time limit counts real time");
    }
    {  // P0-07: queued commands are played back in order (reviewer's 4 x +15 then -15 at 128 mm, 0.55 m/s)
      auto endAfter = [&](float a4, float a1) {
        Controller k; Measurement q = ok(); q.cartPresent = true;
        k.confirmUnwound(q, &why); k.setMode(Mode::B_CART, q, &why);
        k.request(Request::HOME_START, q, &why); k.request(Request::HOME_DONE, q, &why);
        q.theta = 0; k.request(Request::ARM, q, &why);
        // drive the history with theta so that u = -kB0 * theta = a (kB0 < 0, clamp 15)
        for (int i = 0; i < 5; ++i) { q.theta = (i < 4 ? a4 : a1) / 15.0f * 0.4f; k.step(q); }
        q.theta = 0; q.x = 0.128f; q.xDot = 0.55f;
        k.step(q);
        return k.state() == State::FAULT;
      };
      const bool mixed = endAfter(+15, -15), allBack = endAfter(-15, -15);
      std::printf("  128 mm, 0.55 m/s, queue 4x(+15) then -15: trips %d; 5x(-15): trips %d\n", mixed, allBack);
      check(mixed && !allBack, "brake prediction plays back the whole queue, not only the last command");
    }
  }
  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
