// swingup.h (INSTRUCTOR SOLUTION): energy-pumping swing-up, a line-for-line
// copy of SwingUp.step() in instructor/swingup.py. The numbers below are for the
// real reference cart-pole; instructor/swingup.py keeps the placeholder model's.
#pragma once
#include <math.h>

class SwingUp {
 public:
  float t = 0;
  // Pendulum: measured on the reference cart-pole (30 Nov 2026): hub 7 g + rod 26 g
  // + end mass 21 g, CG 183.5 mm from the pivot, inertia about the pivot from the
  // free swing test (fit_swing.py), l_e = I / (m L_CG) = 263 mm. With the
  // placeholder numbers (l_e 202 mm) the swing-up misjudged the swing's energy,
  // arrived too fast and ran out of track: 0 of 90 simulated swing-ups balanced.
  // Your own cart-pole: put in M_PEND, L_CG and I_PIVOT from Step 10.
  const float M_PEND = 0.054f, L_CG = 0.1835f, I_PIVOT = 2.609e-3f, G = 9.81f;
  // E_AIM: aim this much above the energy needed to reach upright. 1.04 caught
  // and balanced 90 of 90 simulated swing-ups with the measured pendulum (0, 10
  // and 20 ms of extra delay); 1.08 left some arriving too fast (about 2 rad/s);
  // 1.02 often never got there. If it never quite reaches the top, try 1.06.
  const float A = 1.4f, E_AIM = 1.04f, K_E = 3.0f, KX = 10.0f, KV = 4.0f;

  void reset() { t = 0; }

  float step(float x, float v, float theta, float omega, float dt) {
    t += dt;
    float pump;
    if (t < 0.1f) {
      pump = A;                                   // start pulse: push...
    } else if (t < 0.2f) {
      pump = -A;                                  // ...then pull
    } else {
      float e_up = M_PEND * G * L_CG;
      float E = 0.5f * I_PIVOT * omega * omega + e_up * cosf(theta);
      float size = clampf(K_E * A * (E - E_AIM * e_up) / e_up, A);
      float s = omega * cosf(theta);
      pump = size * (s > 0 ? 1.0f : (s < 0 ? -1.0f : 0.0f));
    }
    return clampf(pump - KX * x - KV * v, 3.0f);
  }

 private:
  static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }
};
