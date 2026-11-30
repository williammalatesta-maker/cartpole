// swingup.h (INSTRUCTOR SOLUTION): energy-pumping swing-up, a line-for-line
// copy of SwingUp.step() in instructor/swingup.py.
#pragma once
#include <math.h>

class SwingUp {
 public:
  float t = 0;
  // Pendulum: placeholder model. Replace with the measured values.
  const float M_PEND = 0.04f, L_CG = 0.15f, I_PIVOT = 1.211e-3f, G = 9.81f;
  const float A = 1.4f, E_AIM = 1.08f, K_E = 3.0f, KX = 10.0f, KV = 4.0f;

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
