"""
res_sim.py: the simulated cart-pole running nn mode with a residual, step for step as
firmware 1.4.0 does it. The trainer warms its critic up here, and --sim runs of
cart_residual.py make logs in the real format from it (to test the whole loop).

Model: the reference cart (instructor/reference_model/scene.xml) with the values the
sim-to-real check settled on (7 Dec 2026): COMMAND_DELAY 1, SENSOR_DELAY 0.7, pivot
frictionloss 2.0e-4 (stiff). Each episode randomizes around them, narrowly.
"""
import math

import numpy as np

import res_common as C
import cartpole
from cartpole import CartPole

SCENE = C.SIM_DIR + "/instructor/reference_model/scene.xml"
X_SOFT_LIMIT = 0.135          # the reference cart's soft limit (config.h)
FRICTION = (1.5e-4, 3.0e-4)   # pivot frictionloss range, N m (2.0e-4 measured in closed loop)
SENSOR_DELAY = (0.5, 1.0)     # 5 ms periods (0.7 measured)
ZERO_ERROR = math.radians(0.2)
KICK_A = (2.0, 5.0)           # m/s^2 for 50 ms, every 3-6 s: like collect's kicks
KICK_EVERY = (3.0, 6.0)


class ResSimCart:
    def __init__(self, base, seed=0, randomize=True, kicks=True, scene=SCENE,
                 x_soft_limit=X_SOFT_LIMIT):
        cartpole.COMMAND_DELAY = 1
        self.cp = CartPole(scene, quantize=True)
        self.pend = self.cp.model.joint("pend_hinge").dofadr[0]
        self.base, self.rng = base, np.random.default_rng(seed)
        self.randomize, self.kicks, self.x_soft = randomize, kicks, x_soft_limit

    def reset(self):
        r, cp = self.rng, self.cp
        if self.randomize:
            cp.model.dof_frictionloss[self.pend] = r.uniform(*FRICTION)
            cp.sensor_delay = r.uniform(*SENSOR_DELAY)
            self.zero = r.uniform(-ZERO_ERROR, ZERO_ERROR)
        else:
            cp.model.dof_frictionloss[self.pend] = 2.0e-4
            cp.sensor_delay, self.zero = 0.7, 0.0
        cp._rng = np.random.default_rng(r.integers(1 << 30))
        self.s = cp.reset(theta=r.uniform(-0.04, 0.04))
        self.v_cmd = self.a_prev = self.int_x = 0.0
        self.kick_ticks, self.kick_a = 0, 0.0
        self.next_kick = r.uniform(*KICK_EVERY) / C.DT
        self.steps = 0
        return self._obs()

    def _obs(self):
        """runNetwork(): int_x first, then the inputs; the base action too."""
        s = self.s
        self.int_x = float(np.clip(self.int_x + s["x"] * C.DT, -C.I_MAX_X, C.I_MAX_X))
        self.raw = C.obs_raw(s["x"], s["v"], s["theta"] + self.zero, s["omega"],
                             self.a_prev, self.int_x, self.base.n_obs)
        self.a_base = self.base(self.raw)
        return self.raw

    def step(self, r):
        """r: the residual's action (noise included), -1..1. Returns obs, reward, fell, info."""
        r = float(np.clip(r, -1.0, 1.0))
        a = float(np.clip(self.a_base * C.A_MAX + r * C.RES_A_MAX, -C.A_MAX, C.A_MAX))
        self.v_cmd = float(np.clip(self.v_cmd + a * C.DT, -0.8, 0.8))
        k = 0.0
        if self.kicks and self.steps >= self.next_kick:
            self.kick_a = self.rng.choice([-1, 1]) * self.rng.uniform(*KICK_A)
            self.kick_ticks = 10
            self.next_kick = self.steps + self.rng.uniform(*KICK_EVERY) / C.DT
        if self.kick_ticks > 0:
            self.kick_ticks -= 1
            k = self.kick_a
            self.v_cmd = float(np.clip(self.v_cmd + k * C.DT, -0.8, 0.8))
        row = {"x": self.s["x"], "v": self.s["v"], "theta": self.s["theta"] + self.zero,
               "omega": self.s["omega"], "v_cmd": self.v_cmd, "a_cmd": a,
               "nn": self.a_base, "r": r, "ix": self.int_x, "kick": k}
        self.cp.set_velocity(self.v_cmd)
        self.s = self.cp.step()
        self.steps += 1
        an = a / C.A_MAX
        rew = C.reward(self.s["x"], self.s["v"], self.s["theta"] + self.zero, an, self.a_prev)
        self.a_prev = an
        fell = abs(self.s["theta"]) > C.FALL_ANGLE or abs(self.s["x"]) > self.x_soft
        if fell:
            rew = C.FALL_REWARD
        obs = self.raw if fell else self._obs()
        return obs, rew, fell, row
