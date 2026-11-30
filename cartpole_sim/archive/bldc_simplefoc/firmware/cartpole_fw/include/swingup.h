// swingup.h: the swing-up controller for the swing-up CHALLENGE
// (cartpole_swingup_challenge.pdf). A line-for-line copy of SwingUp.step() in
// your swingup.py, the same way balance_pid.h copies BalancePID.
//
// Mode "swing": the firmware calls step() every 5 ms while the pendulum is
// more than CATCH_ANGLE from upright, adds the acceleration you return into
// the speed command, and hands over to the PID inside CATCH_ANGLE.
//
// As supplied it returns 0: the cart stays still.
#pragma once
#include <math.h>

class SwingUp {
 public:
  float t = 0;                       // time since the swing-up started (s)

  void reset() { t = 0; }

  // x (m), v (m/s), theta (rad, 0 = upright, +-pi = hanging), omega (rad/s).
  // Return the cart acceleration in m/s^2.
  float step(float x, float v, float theta, float omega, float dt) {
    t += dt;
    // TODO: your swing-up controller
    (void)x; (void)v; (void)theta; (void)omega;
    return 0.0f;
  }
};
