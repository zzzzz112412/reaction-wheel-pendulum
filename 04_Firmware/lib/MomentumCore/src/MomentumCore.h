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
enum class State : uint8_t { SAFE, HOMING, READY, SWINGUP, BALANCE, FAULT };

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
  float kA[3] = {65.52f, 6.805f, 0.2121f};
  // Mode B:  u = -kB . [theta, thetaDot, x, xDot]
  float kB[4] = {-382.2f, -27.59f, -175.7f, -116.8f};
  // Mode C:  [u, U] = -kC . [theta, thetaDot, x, xDot, omega]
  float kC[2][5] = {{-285.1f, -12.89f, 67.45f, -1.875f, -0.1777f},
                    {-75.32f, -4.971f, -93.12f, -23.61f, -0.1277f}};
  // Swing-up
  float swingAccel = 6.0f;     // m/s^2, cart pumping (B, C)
  float swingVolt = 6.0f;      // V, wheel pumping (A)
  float centerKp = 40.0f;      // keeps the cart near x = 0 while pumping
  float centerKd = 10.0f;
  float holdKp = 60.0f;        // mode A: cart position hold (if not locked)
  float holdKd = 15.0f;
};

struct Limits {
  float wheelVolt = 6.0f;         // |U| max
  float cartAccel = 15.0f;        // |u| max
  float cartSpeed = 1.0f;         // |xDot| max (also set in the stepper driver)
  float cartSoft = 0.140f;        // |x| soft limit
  float catchAngle = 0.436f;      // 25 deg: swing-up -> balance
  float tripAngle = 0.524f;       // 30 deg: balance fault
  float armAngle = 0.140f;        // 8 deg: manual ARM from hand-held upright
  float armRate = 0.61f;          // 35 deg/s
  float hangAngle = 0.087f;       // 5 deg from straight down counts as hanging
  float hangRate = 0.35f;         // 20 deg/s
  float wheelTrip = 90.0f;        // rad/s
  float pumpEnergyMargin = 1.02f; // pump until E >= margin * E_top (mode A)
  float mgl = 0.1502f;            // N m       (pendulum_sizing.V3)
  float jp = 1.806e-3f;           // kg m^2
};

enum class Request : uint8_t { HOME_DONE, HOME_START, SWING, ARM, STOP, CLEAR };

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

 private:
  Command swingup(const Measurement& z);
  Command balance(const Measurement& z);
  Command cartHold(const Measurement& z) const;
  bool needsCart() const { return mode_ != Mode::A_WHEEL; }

  Mode mode_ = Mode::A_WHEEL;
  State state_ = State::SAFE;
  const char* fault_ = "none";
};

float clampf(float v, float lo, float hi);
float wrapPi(float a);

}  // namespace mc
