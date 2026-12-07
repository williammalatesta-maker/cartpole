"""
res_common.py: what the residual trainer, the simulation and the firmware must agree
on: the reward, the observation, the residual network's shape and its flat weight order.

The firmware side is residual.h (firmware 1.4.1). In nn mode with the residual on:
    a = base(obs) * A_MAX + residual(obs) * RES_A_MAX     (clamped to +-A_MAX)
and the base network's "previous action" input is that applied a / A_MAX.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.abspath(os.path.join(HERE, "..", ".."))       # cartpole_sim/
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

DT = 0.005           # s, one control step
A_MAX = 15.0         # m/s^2 for a base action of 1 (firmware NN_A_MAX)
RES_A_MAX = 2.0      # m/s^2 for a residual of 1 (residual.h RES_A_MAX)
RES_H = 16           # residual hidden units (residual.h RES_H)
FALL_ANGLE = 0.50    # rad (firmware FALL_ANGLE)
I_MAX_X = 0.5        # m*s, the int_x clamp (nn_inputs.py)

# The reward v3 was trained with (instructor/trained_friction_v3/README.txt):
W_CENTER, W_SPEED, W_EFFORT, W_JERK = 0.3, 0.0, 0.05, 2.0
FALL_REWARD = -10.0


def reward(x, v, theta, a, a_prev):
    """cartpole_env.py's reward. a, a_prev: the applied action in A_MAX units (-1..1)."""
    return (1.0 - 0.5 * (theta / 0.2) ** 2 - W_CENTER * (x / 0.10) ** 2
            - W_SPEED * min((v / 0.2) ** 2, 1.0) - W_EFFORT * a ** 2
            - W_JERK * (a - a_prev) ** 2)


class Base:
    """The frozen balancing network (policy_weights.npz), as the firmware runs it."""

    def __init__(self, path):
        w = np.load(path)
        self.w = {k: np.asarray(w[k], np.float64) for k in w.files}
        self.scale = self.w["obs_scale"]
        self.n_obs = len(self.scale)
        from nn_inputs import weights_id
        self.nn_id = weights_id(path)

    def __call__(self, raw):
        w = self.w
        h = np.tanh(w["W1"] @ (np.asarray(raw) * self.scale) + w["b1"])
        h = np.tanh(w["W2"] @ h + w["b2"])
        return float(np.clip(w["W3"] @ h + w["b3"], -1.0, 1.0))


def res_size(n_obs):
    return RES_H * n_obs + RES_H + RES_H * RES_H + RES_H + RES_H + 1


def res_forward(flat, raw, scale):
    """The residual, exactly as res_run() in residual.h (float32 weights)."""
    n = len(scale)
    p = np.asarray(flat, np.float32).astype(np.float64)
    i = 0
    W1 = p[i:i + RES_H * n].reshape(RES_H, n); i += RES_H * n
    b1 = p[i:i + RES_H]; i += RES_H
    W2 = p[i:i + RES_H * RES_H].reshape(RES_H, RES_H); i += RES_H * RES_H
    b2 = p[i:i + RES_H]; i += RES_H
    W3 = p[i:i + RES_H]; i += RES_H
    b3 = p[i]
    h = np.tanh(W1 @ (np.asarray(raw) * scale) + b1)
    h = np.tanh(W2 @ h + b2)
    return float(np.tanh(W3 @ h + b3))


def res_id(flat):
    """FNV-1a over the float32 bytes: res_id() in residual.h."""
    h = 2166136261
    for b in np.asarray(flat, np.float32).tobytes():
        h = ((h ^ b) * 16777619) & 0xFFFFFFFF
    return h


def obs_raw(x, v, theta, omega, a_prev, int_x, n_obs):
    raw = [x, v, theta, omega, a_prev]
    if n_obs > 5:
        raw.append(int_x)
    return np.array(raw, np.float64)
