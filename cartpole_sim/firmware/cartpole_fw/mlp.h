// mlp.h: runs the small neural networks exported by export_policy.py.
// Network: obs -> Linear -> tanh -> Linear -> tanh -> Linear -> action.
// The weights live in nn_policy.h (balancing) and nn_swing.h (swing-up),
// which export_policy.py writes.
#pragma once
#include <math.h>
#include "nn_policy.h"
#include "nn_swing.h"

#define MLP_MAX 64   // largest layer this code accepts

// The arithmetic, for any network of this shape. Weight matrices are passed
// flat: W1[j * n_obs + i] is row j, column i.
static inline float mlp_run(const float* obs, int n_obs, int n1, int n2, const float* scale,
                            const float* W1, const float* B1, const float* W2, const float* B2,
                            const float* W3, float B3) {
  float in[MLP_MAX], h1[MLP_MAX], h2[MLP_MAX];
  for (int i = 0; i < n_obs; i++) in[i] = obs[i] * scale[i];
  for (int j = 0; j < n1; j++) {
    float s = B1[j];
    for (int i = 0; i < n_obs; i++) s += W1[j * n_obs + i] * in[i];
    h1[j] = tanhf(s);
  }
  for (int j = 0; j < n2; j++) {
    float s = B2[j];
    for (int i = 0; i < n1; i++) s += W2[j * n1 + i] * h1[i];
    h2[j] = tanhf(s);
  }
  float out = B3;
  for (int i = 0; i < n2; i++) out += W3[i] * h2[i];
  return out > 1.0f ? 1.0f : (out < -1.0f ? -1.0f : out);
}

// The balancing network. obs: NN_OBS raw values in the SAME order and units as
// cartpole_env.py. Returns the action in -1..1 (times NN_A_MAX for m/s^2).
static inline float mlp_policy(const float* obs) {
  return mlp_run(obs, NN_OBS, NN_H1, NN_H2, NN_OBS_SCALE, &NN_W1[0][0], NN_B1,
                 &NN_W2[0][0], NN_B2, NN_W3, NN_B3);
}

// The swing-up network. obs: SW_OBS raw values as in cartpole_swing_env.py
// (x, v, sin theta, cos theta, omega, previous action). Times SW_A_MAX for m/s^2.
static inline float mlp_swing(const float* obs) {
  return mlp_run(obs, SW_OBS, SW_H1, SW_H2, SW_OBS_SCALE, &SW_W1[0][0], SW_B1,
                 &SW_W2[0][0], SW_B2, SW_W3, SW_B3);
}
