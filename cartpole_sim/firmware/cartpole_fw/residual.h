// residual.h: a small correction network on top of the balancing network, trained
// on the real cart-pole (instructor/residual_rl/). Instructor extension, firmware 1.4.0.
//
// In nn mode, with the residual on:
//     a = base(obs) * NN_A_MAX + (residual(obs) + noise) * RES_A_MAX,
// clamped to +-NN_A_MAX. The residual's weights live in RAM and are sent over
// the serial port ({"cmd":"res_w"}), so a new round needs no rebuild. They are
// lost at power-off: send them again (train_residual.py upload).
//
// Network: obs -> Linear -> tanh -> Linear -> tanh -> Linear -> tanh.
// The same NN_OBS inputs as the balancing network, scaled by NN_OBS_SCALE.
// Its last layer starts at zero, so a fresh residual outputs exactly 0.
// The weights are one flat array in this order (train_residual.py writes it):
//     W1[RES_H][NN_OBS], b1[RES_H], W2[RES_H][RES_H], b2[RES_H], W3[RES_H], b3
#pragma once
#include <math.h>
#include <stdint.h>
#include "nn_policy.h"

#ifndef RES_H
#define RES_H 16                       // hidden units per layer
#endif
#ifndef RES_A_MAX
#define RES_A_MAX 2.0f                 // m/s^2 for a residual output of 1: the most it can change
#endif
#define RES_N (RES_H * NN_OBS + RES_H + RES_H * RES_H + RES_H + RES_H + 1)

static float resP[RES_N];              // all zero at power-up: a residual of 0

static inline float res_run(const float* obs) {
  const float* W1 = resP;
  const float* B1 = W1 + RES_H * NN_OBS;
  const float* W2 = B1 + RES_H;
  const float* B2 = W2 + RES_H * RES_H;
  const float* W3 = B2 + RES_H;
  const float B3 = W3[RES_H];
  float in[NN_OBS], h1[RES_H], h2[RES_H];
  for (int i = 0; i < NN_OBS; i++) in[i] = obs[i] * NN_OBS_SCALE[i];
  for (int j = 0; j < RES_H; j++) {
    float s = B1[j];
    for (int i = 0; i < NN_OBS; i++) s += W1[j * NN_OBS + i] * in[i];
    h1[j] = tanhf(s);
  }
  for (int j = 0; j < RES_H; j++) {
    float s = B2[j];
    for (int i = 0; i < RES_H; i++) s += W2[j * RES_H + i] * h1[i];
    h2[j] = tanhf(s);
  }
  float out = B3;
  for (int i = 0; i < RES_H; i++) out += W3[i] * h2[i];
  return tanhf(out);
}

// A fingerprint of the weights, the same as res_id() in residual_rl/res_common.py:
// FNV-1a over the float32 bytes. The PC checks it after an upload.
static inline uint32_t res_id() {
  uint32_t h = 2166136261u;
  const uint8_t* b = (const uint8_t*)resP;
  for (unsigned i = 0; i < sizeof(resP); i++) { h ^= b[i]; h *= 16777619u; }
  return h;
}

// Gaussian noise for exploration (Box-Muller on a uniform source in 0..1).
static inline float res_gauss(float (*uniform)()) {
  float u1 = uniform(), u2 = uniform();
  if (u1 < 1e-7f) u1 = 1e-7f;
  return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}
