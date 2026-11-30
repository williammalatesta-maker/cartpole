// nn_policy.h: PLACEHOLDER. Run export_policy.py to replace this file with
// your trained network. With all-zero weights the "nn" mode outputs zero.
#pragma once
#define NN_OBS 5
#define NN_H1 32
#define NN_H2 32
#define NN_A_MAX 15.0f
#define NN_TRAINED 0
static const float NN_OBS_SCALE[NN_OBS] = {10.0f, 2.0f, 5.0f, 0.2f, 1.0f};
static const float NN_W1[NN_H1][NN_OBS] = {{0}};
static const float NN_B1[NN_H1] = {0};
static const float NN_W2[NN_H2][NN_H1] = {{0}};
static const float NN_B2[NN_H2] = {0};
static const float NN_W3[NN_H2] = {0};
static const float NN_B3 = 0.0f;
