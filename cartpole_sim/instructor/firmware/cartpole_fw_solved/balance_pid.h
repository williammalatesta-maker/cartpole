// balance_pid.h: the PID balance controller. A line-for-line copy of
// BalancePID in pid_balance.py, so what you tuned in simulation runs here.
//
// INSTRUCTOR SOLUTION. Default gains from the PID guide's worked design.
#pragma once
#include <math.h>

struct PidGains {
  float kp = 54.0f, ki = 0.0f, kd = 6.5f;      // angle loop
  float kpx = 0.22f, kix = 0.15f, kdx = 0.22f; // position loop (kix: see pid_balance.py)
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
    int_x = clampf(int_x + x * dt, i_max);
    // theta_ref: the angle loop's reference (setpoint), the lean to ask for.
    float theta_ref = -(g.kpx * x + g.kix * int_x + g.kdx * v);
    theta_ref = clampf(theta_ref, theta_ref_max);
    float e = theta - theta_ref;
    int_e = clampf(int_e + e * dt, i_max);
    a = clampf(g.kp * e + g.ki * int_e + g.kd * omega, a_max);
    v_cmd = clampf(v_cmd + a * dt, v_max);
    return v_cmd;
  }

 private:
  static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }
};
