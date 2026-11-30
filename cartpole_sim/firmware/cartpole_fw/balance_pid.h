// balance_pid.h: the PID balance controller. A line-for-line copy of
// BalancePID in pid_balance.py, so what you tuned in simulation runs here.
//
// YOU fill in step() (section 11.6.1 of the PID guide), and put your tuned gains
// as the defaults in PidGains below.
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
    // The same three TODOs as BalancePID.step() in pid_balance.py, line for line.
    // Gains are g.kp, g.ki, g.kd, g.kpx, g.kix, g.kdx; limits theta_ref_max, a_max,
    // v_max, i_max; clampf(value, limit) keeps a value between -limit and +limit.
    //
    // theta_ref: the angle loop's reference (setpoint), the lean to ask for.
    // TODO 1  Position loop -> theta_ref. Its first line, as an example of the
    //   translation:  int_x = clampf(int_x + x * dt, i_max);
    //   then theta_ref = -(kpx * x + kix * int_x + kdx * v), clamped to theta_ref_max.
    // TODO 2  Angle loop -> a
    //   float e = theta - theta_ref;  integrate e into int_e (clamped to i_max);
    //   a = kp * e + ki * int_e + kd * omega, clamped to a_max.
    // TODO 3  Speed command
    //   v_cmd = v_cmd + a * dt, clamped to v_max.
    (void)x; (void)v; (void)theta; (void)omega; (void)dt;   // delete this line
    return v_cmd;
  }

 private:
  static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }
};
