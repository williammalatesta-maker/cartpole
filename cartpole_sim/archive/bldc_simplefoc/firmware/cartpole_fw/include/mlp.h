// mlp.h: runs the small neural network exported by export_policy.py.
// Network: obs -> Linear -> tanh -> Linear -> tanh -> Linear -> action.
// The weights live in nn_policy.h, which export_policy.py writes.
#pragma once
#include <math.h>
#include "nn_policy.h"

// obs: NN_OBS raw values in the SAME order and units as cartpole_env.py.
// Returns the action in -1..1 (multiply by NN_A_MAX for m/s^2).
static inline float mlp_policy(const float* obs) {
  float in[NN_OBS], h1[NN_H1], h2[NN_H2];
  for (int i = 0; i < NN_OBS; i++) in[i] = obs[i] * NN_OBS_SCALE[i];
  for (int j = 0; j < NN_H1; j++) {
    float s = NN_B1[j];
    for (int i = 0; i < NN_OBS; i++) s += NN_W1[j][i] * in[i];
    h1[j] = tanhf(s);
  }
  for (int j = 0; j < NN_H2; j++) {
    float s = NN_B2[j];
    for (int i = 0; i < NN_H1; i++) s += NN_W2[j][i] * h1[i];
    h2[j] = tanhf(s);
  }
  float out = NN_B3;
  for (int i = 0; i < NN_H2; i++) out += NN_W3[i] * h2[i];
  return out > 1.0f ? 1.0f : (out < -1.0f ? -1.0f : out);
}
