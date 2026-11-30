// balance_pid.h: the PID balance controller. A line-for-line copy of
// BalancePID in pid_balance.py, so what you tuned in simulation runs here.
//
// YOU fill in step(). Copy it from your finished pid_balance.py.
#pragma once
#include <math.h>

struct PidGains {
  float kp = 0, ki = 0, kd = 0;      // angle loop
  float kpx = 0, kix = 0, kdx = 0;   // position loop
};

class BalancePID {
 public:
  PidGains g;
  float theta_ref_max = 0.10f;   // rad
  float a_max = 15.0f;           // m/s^2
  float v_max = 0.8f;            // m/s
  float i_max = 0.5f;
  float v_cmd = 0, int_x = 0, int_e = 0, a = 0;

  void reset(float v_now) { v_cmd = v_now; int_x = 0; int_e = 0; a = 0; }

  // x (m), v (m/s), theta (rad, 0 = upright), omega (rad/s), dt (s).
  // Returns the cart speed command in m/s.
  float step(float x, float v, float theta, float omega, float dt) {
    // TODO 1: outer loop -> theta_ref (same as pid_balance.py)
    // TODO 2: inner loop -> a
    // TODO 3: v_cmd += a*dt, clamped
    (void)x; (void)v; (void)theta; (void)omega; (void)dt;
    return v_cmd;
  }

 private:
  static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }
};
