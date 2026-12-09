"""
cartpole_swing_env.py (INSTRUCTOR SOLUTION): a training environment for a
network that SWINGS the pendulum up from hanging, for the RL track of the
swing-up challenge (section 14.9 of cartpole_swingup_challenge.pdf).

The network's job is to bring the pendulum over the top slowly. The PID
catches it there: as soon as catchable() is true, the PID takes over,
exactly as the firmware's "nnswing" mode does. Training does not include
the catch: the reward simply pays for being up, slow and centered, and a
network that has learned that passes through the catch window again and
again, so the PID gets its chance.

  Action: one number in -1..1. Times SW_A_MAX it is the cart acceleration.
  Observation (6 numbers): x, v, sin(theta), cos(theta), omega, previous action.
      sin and cos instead of theta: theta jumps from +pi to -pi each time the
      pendulum passes the bottom, and a network would see that as a huge jump.
  Episode: starts hanging (theta near pi). Ends at the soft limit (with a
      penalty), or after EPISODE_SECONDS.
  Randomization: the same as the balancing environment (cartpole_env.py).
"""
import math
import numpy as np
from gymnasium import spaces
from cartpole import X_SOFT_LIMIT
from cartpole_env import CartPoleBalanceEnv, V_MAX

SW_A_MAX = 5.0                # m/s^2 for action = 1 (firmware SW_A_MAX)
CATCH_ANGLE = 0.15            # rad: the balancer takes over inside this (firmware CATCH_ANGLE)
CATCH_OMEGA = 1.5             # rad/s: ...if it is turning slower than this,
CATCH_X = 0.04                # m: ...the cart has room left to balance,
CATCH_V = 0.15                # m/s: ...and is not running away
EPISODE_SECONDS = 10.0
E_TARGET = 1.03              # aim a little above upright: losses on the way up
RAIL_PENALTY = 50.0           # hitting the soft limit
SW_OBS_SCALE = np.array([10.0, 2.0, 1.0, 1.0, 0.1, 1.0], dtype=np.float32)
SW_OBS_NAMES = ["x", "v", "sin_theta", "cos_theta", "omega", "a_prev"]


class CartPoleSwingEnv(CartPoleBalanceEnv):

    def __init__(self, randomize=True):
        super().__init__(randomize)
        self.max_steps = round(EPISODE_SECONDS / self.cp.dt)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(6,), dtype=np.float32)
        # The pendulum's natural frequency squared, w0^2 = m g l / I (about the
        # pivot), from the model: used to measure its energy in _reward().
        b = self.cp.model.body("pendulum")
        m, l = b.mass[0], float(np.linalg.norm(b.ipos))
        self.w0_sq = m * 9.81 * l / (b.inertia[0] + m * l * l)

    def reset(self, seed=None, options=None):
        super(CartPoleBalanceEnv, self).reset(seed=seed)
        self._randomize()
        r = self.np_random
        # Swing-up: pivot damping 3.5-7x the free-swing fit. A real run (9 Dec 2026) loses energy like ~5x:
        # large swings lose more energy on the real cart than the free-swing fit says.
        self.cp.model.dof_damping[1] = self._nominal["pivot_damping"] * r.uniform(3.5, 7.0)
        s = self.cp.reset(theta=math.pi + r.uniform(-0.15, 0.15), x=r.uniform(-0.02, 0.02))
        self.cp.data.qvel[1] = r.uniform(-0.5, 0.5)
        self.v_cmd, self.a_prev, self.steps = 0.0, 0.0, 0
        self.queue = [0.0] * (self.delay + 1)
        return self._get_obs(s), {}

    def step(self, action):
        a = float(np.clip(action[0], -1.0, 1.0))
        self.v_cmd = float(np.clip(self.v_cmd + a * SW_A_MAX * self.cp.dt, -V_MAX, V_MAX))
        self.queue.append(self.v_cmd)
        self.cp.set_velocity(self.queue.pop(0))
        s = self.cp.step()
        self.steps += 1

        reward = self._reward(s, a)
        caught = catchable(s)
        rail = abs(s["x"]) > X_SOFT_LIMIT
        if rail:
            reward = -RAIL_PENALTY         # crashing never pays
        truncated = self.steps >= self.max_steps
        self.a_prev = a
        return self._get_obs(s), reward, rail, truncated, {"caught": caught}

    def _get_obs(self, s):
        th = s["theta"] + self.theta_offset
        raw = np.array([s["x"], s["v"], math.sin(th), math.cos(th), s["omega"], self.a_prev],
                       dtype=np.float32)
        return raw * SW_OBS_SCALE

    def _reward(self, s, a):
        # Up to 1 per step: 1 upright, still and centered; about 0 hanging
        # still. Ending early at the rail loses all the reward still to come.
        # Energy in units of m g l: -1 hanging still, +1 upright and still.
        # Rewarding the right ENERGY (not just height) shows the network that
        # swinging higher each time is progress, even while it is still low.
        energy = 0.5 * s["omega"] ** 2 / self.w0_sq + math.cos(s["theta"])
        energy_gap = min(abs(energy - E_TARGET) / 2, 1.0)          # 0 = just enough
        low = (1.0 - math.cos(s["theta"])) / 2                # 0 upright, 1 hanging
        off_center = (s["x"] / X_SOFT_LIMIT) ** 2
        effort = a ** 2
        jerk = (a - self.a_prev) ** 2
        # Near the top, a moving cart makes the catch run into the rail: pay for
        # a still, centered cart there, and a bonus inside the catch window.
        near_top = max(0.0, math.cos(s["theta"]))          # 0 below horizontal, 1 upright
        cart_moving = min((s["v"] / CATCH_V) ** 2, 4.0) / 4
        bonus = 0.5 if catchable(s) else 0.0
        # Keep a margin to the soft limit: nothing inside 90 mm, growing to 0.5 at the limit.
        rail_margin = 0.5 * (max(0.0, abs(s["x"]) - 0.09) / (X_SOFT_LIMIT - 0.09)) ** 2
        return (1.0 - 0.5 * energy_gap - 0.5 * low - 0.3 * off_center - 0.02 * effort - 0.1 * jerk
                - 0.3 * near_top ** 4 * cart_moving - rail_margin + bonus)


def catchable(s):
    """True when the balancer can take over (the same test as the firmware)."""
    return (abs(s["theta"]) < CATCH_ANGLE and abs(s["omega"]) < CATCH_OMEGA
            and abs(s["x"]) < CATCH_X and abs(s["v"]) < CATCH_V)
