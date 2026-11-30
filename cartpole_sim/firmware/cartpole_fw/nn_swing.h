// nn_swing.h: PLACEHOLDER. Run "python export_policy.py --swing" to replace this
// file with your trained swing-up network (section 14.9 of the swing-up challenge).
// With all-zero weights the "nnswing" mode refuses to start.
#pragma once
#define SW_OBS 6
#define SW_H1 32
#define SW_H2 32
#define SW_A_MAX 5.0f
#define SW_TRAINED 0
static const float SW_OBS_SCALE[SW_OBS] = {10.0f, 2.0f, 1.0f, 1.0f, 0.1f, 1.0f};
static const float SW_W1[SW_H1][SW_OBS] = {{0}};
static const float SW_B1[SW_H1] = {0};
static const float SW_W2[SW_H2][SW_H1] = {{0}};
static const float SW_B2[SW_H2] = {0};
static const float SW_W3[SW_H2] = {0};
static const float SW_B3 = 0.0f;
