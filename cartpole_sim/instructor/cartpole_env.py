"""
cartpole_env.py (INSTRUCTOR SOLUTION): the training environment for
reinforcement learning.

A Gymnasium environment wrapped around CartPole (cartpole.py). One env step
is one 5 ms control period, exactly like one pass of the firmware's 200 Hz
loop.

  Action (what the network outputs):
      one number in -1..1. Times A_MAX it is the cart acceleration in m/s^2,
      integrated to a speed command for the stepper: the SAME interface the
      PID controller uses, so the firmware treats both the same way.

  Observation (what the network sees):
      [x, v, theta, omega, previous action], each multiplied by OBS_SCALE
      so they are all roughly -1..1. These are the numbers the firmware
      already has every 5 ms. Nothing the real robot cannot measure.

  Reward: +1 for every step it stays up, minus penalties for leaning,
      for being off center, for large actions and for jumpy actions.

  Episode ends: pendulum past FALL_ANGLE or cart past X_SOFT_LIMIT (the same
      checks that make the firmware fault), or after EPISODE_SECONDS.

  Domain randomization: every reset changes the masses, friction, motor
      strength, delay and the encoder zero a little, so the network cannot
      rely on the simulation being exactly right.

  Pushes: every few seconds the cart gets a kick or the pendulum a flick, so
      the network learns to recover and to come back to the center.
"""
import math
import numpy as np
import gymnasium as gym
from gymnasium import spaces
from cartpole import CartPole, X_SOFT_LIMIT, SENSOR_DELAY
from nn_inputs import I_MAX_X

A_MAX = 15.0                  # m/s^2 for action = 1  (firmware NN_A_MAX)
V_MAX = 0.8                   # m/s speed command limit (firmware V_MAX)
FALL_ANGLE = 0.50             # rad (firmware FALL_ANGLE)
ARM_ANGLE = 0.05              # rad: real runs start within this of upright
START_ANGLE = 0.10            # rad: training starts anywhere within this (wider than real)
EPISODE_SECONDS = 10.0        # long enough that slow drift toward the rail ends the episode

# Pushes during training, so the network learns to recover, not just to stand
# still. Every 1.5 to 3.5 s one of two things happens, at random:
#   a kick: 100 ms of extra cart acceleration, like the firmware's kick command
#   a flick: the pendulum suddenly gets extra angular speed, like a finger flick
PUSHES = True
PUSH_EVERY = (1.5, 3.5)       # s between pushes
KICK_A = (2.0, 10.0)          # m/s^2, size of a kick
KICK_MS = 100
FLICK_OMEGA = (0.3, 1.5)      # rad/s, size of a flick
THETA_OFFSET = 0.015          # rad (~0.9 deg): largest encoder zero error trained for
OBS_SCALE = np.array([10.0, 2.0, 5.0, 0.2, 1.0], dtype=np.float32)
OBS_NAMES = ["x", "v", "theta", "omega", "a_prev"]

# A sixth input: the integral of x, as the PID's kix uses it (nn_inputs.py). The
# firmware (1.3.8 and later) adds it when the exported network has 6 inputs.
INTEGRAL_INPUT = False

# Cart-speed penalty, W_SPEED * min((v / 0.2 m/s)^2, 1). 0 trains the original trained_example's reward.
# It damps the slow centering motion: kdx up, kpx down (network_gains.py, lqr_reward.py).
# Capped at 1 so fast moves during pushes can't make an upright step negative.
W_SPEED = 0.0
W_EFFORT = 0.05       # weight of the a^2 effort term (0.05: original trained_example)
W_JERK = 0.5          # weight of the (a - a_prev)^2 jerk term (0.5: original trained_example)
# Per-episode sensor delay: SENSOR_DELAY plus this many 5 ms periods (times the
# randomization width). (-0.4, 0.6): original trained_example.
SENSOR_DELAY_SPREAD = (-0.4, 0.6)
W_CENTER = 0.3        # weight of the (x / 0.10 m)^2 centering term (0.3: original trained_example)
if INTEGRAL_INPUT:
    OBS_SCALE = np.append(OBS_SCALE, np.float32(2.0))   # +-0.5 m*s (the clamp) -> +-1
    OBS_NAMES = OBS_NAMES + ["int_x"]

# True while cartpole.xml still has its PLACEHOLDER numbers (training before
# the real cart-pole is built and measured). The physics is then much less
# certain, so every range below is made about twice as wide, and the
# pendulum's falling rate is varied too. Set it back to False once the model
# has measured values, and retrain (section 12.7 of the RL guide).
WIDE_RANDOMIZATION = False

# Pivot dry friction, N m: None trains on the model's frictionloss only. A range,
# e.g. (1e-4, 4e-4), picks a new value each randomized episode. Use it with a stiff
# pivot friction in cartpole.xml (solreffriction="0.002 1" on pend_hinge): MuJoCo's
# default friction is soft and lets slow motion creep through, so it misses the
# slow sway that pivot friction causes on the real cart-pole (test_pivot.py measures it).
PIVOT_FRICTION = None


class CartPoleBalanceEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, randomize=True, pushes=None, start_angle=START_ANGLE):
        self.cp = CartPole()
        self.randomize = randomize
        self.pushes = PUSHES and randomize if pushes is None else pushes
        self.start_angle = start_angle
        self.max_steps = round(EPISODE_SECONDS / self.cp.dt)
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(len(OBS_NAMES),), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        m = self.cp.model
        self._nominal = {
            "cart_mass": m.body("cart").mass[0],
            "cart_inertia": m.body("cart").inertia.copy(),
            "pend_mass": m.body("pendulum").mass[0],
            "pend_inertia": m.body("pendulum").inertia.copy(),
            "armature": m.dof_armature[0],
            "rail_friction": m.dof_frictionloss[0],
            "rail_damping": m.dof_damping[0],
            "pivot_damping": m.dof_damping[1],
            "pivot_friction": m.dof_frictionloss[1],
            "f_hold": self.cp.f_hold,          # stepper force (holding force)
        }

    # ------------------------------------------------------- randomization
    def _randomize(self):
        m, n, r = self.cp.model, self._nominal, self.np_random
        if not self.randomize:
            k = dict.fromkeys(["cart", "pend", "arm", "fric", "gain", "piv", "pend_i"], 1.0)
            self.delay, self.theta_offset = 0, 0.0
            self.cp.sensor_delay = SENSOR_DELAY
        else:
            w = 2.0 if WIDE_RANDOMIZATION else 1.0

            def around_1(spread):                        # 1 +/- spread*w, never below 0.2
                return r.uniform(max(0.2, 1 - spread * w), 1 + spread * w)
            k = {"cart": around_1(0.2), "pend": around_1(0.15), "arm": around_1(0.3),
                 "fric": around_1(0.5), "gain": around_1(0.15),
                 "piv": r.uniform(0.5 / w, 2.0 * w),
                 # inertia about the CG on its own: changes how fast it falls
                 "pend_i": around_1(0.25) if WIDE_RANDOMIZATION else 1.0}
            self.delay = int(r.integers(0, 3 if WIDE_RANDOMIZATION else 2))  # extra 5 ms periods
            self.theta_offset = r.uniform(-THETA_OFFSET, THETA_OFFSET) * w   # zero error
            # angle-reading delay around the measured SENSOR_DELAY: 2 ms less to 3 ms more
            self.cp.sensor_delay = max(0.0, SENSOR_DELAY + r.uniform(*SENSOR_DELAY_SPREAD) * w)
        m.body("cart").mass[0] = n["cart_mass"] * k["cart"]
        m.body("cart").inertia[:] = n["cart_inertia"] * k["cart"]
        m.body("pendulum").mass[0] = n["pend_mass"] * k["pend"]
        m.body("pendulum").inertia[:] = n["pend_inertia"] * k["pend"] * k["pend_i"]
        m.dof_armature[0] = n["armature"] * k["arm"]
        m.dof_frictionloss[0] = n["rail_friction"] * k["fric"]
        m.dof_damping[0] = n["rail_damping"] * k["fric"]
        m.dof_damping[1] = n["pivot_damping"] * k["piv"]
        m.dof_frictionloss[1] = (r.uniform(*PIVOT_FRICTION)
                                 if self.randomize and PIVOT_FRICTION else n["pivot_friction"])
        self.cp.f_hold = n["f_hold"] * k["gain"]          # stepper strength

    # ------------------------------------------------------------- gym API
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self._randomize()
        r = self.np_random
        s = self.cp.reset(theta=r.uniform(-self.start_angle, self.start_angle),
                          x=r.uniform(-0.04, 0.04))
        self.cp.data.qvel[1] = r.uniform(-0.4, 0.4)
        self.kick_a, self.kick_ticks = 0.0, 0
        self.next_push = self._push_gap() if self.pushes else None
        self.v_cmd = 0.0
        self.a_prev = 0.0
        self.int_x = 0.0                                    # INTEGRAL_INPUT only
        self.queue = [0.0] * (self.delay + 1)
        self.steps = 0
        return self._get_obs(s), {}

    def _push_gap(self):
        return round(self.np_random.uniform(*PUSH_EVERY) / self.cp.dt)

    def _push(self):
        """A kick or a flick, chosen at random (see PUSHES at the top)."""
        r = self.np_random
        sign = r.choice([-1.0, 1.0])
        if r.random() < 0.5:
            self.kick_a = sign * r.uniform(*KICK_A)
            self.kick_ticks = round(KICK_MS / 1000 / self.cp.dt)
        else:
            self.cp.data.qvel[1] += sign * r.uniform(*FLICK_OMEGA)
        self.next_push = self.steps + self._push_gap()

    def step(self, action):
        a = float(np.clip(action[0], -1.0, 1.0))
        if self.next_push is not None and self.steps >= self.next_push:
            self._push()
        # acceleration -> speed command, exactly like the firmware
        a_total = a * A_MAX
        if self.kick_ticks > 0:                             # a kick adds to it, like the firmware
            self.kick_ticks -= 1
            a_total += self.kick_a
        self.v_cmd = float(np.clip(self.v_cmd + a_total * self.cp.dt, -V_MAX, V_MAX))
        self.queue.append(self.v_cmd)
        self.cp.set_velocity(self.queue.pop(0))          # optional extra delay
        s = self.cp.step()
        self.steps += 1
        self.int_x = float(np.clip(self.int_x + s["x"] * self.cp.dt, -I_MAX_X, I_MAX_X))

        reward = self._reward(s, a)
        fell = abs(s["theta"]) > FALL_ANGLE or abs(s["x"]) > X_SOFT_LIMIT
        if fell:
            reward = -10.0                                  # falling is bad...
        truncated = self.steps >= self.max_steps            # ...surviving is the goal
        self.a_prev = a
        return self._get_obs(s), reward, fell, truncated, {}

    # --------------------------------------------- the design decisions
    def _get_obs(self, s):
        raw = [s["x"], s["v"], s["theta"] + self.theta_offset, s["omega"], self.a_prev]
        if INTEGRAL_INPUT:
            raw.append(self.int_x)
        raw = np.array(raw, dtype=np.float32)
        return raw * OBS_SCALE

    def _reward(self, s, a):
        lean = (s["theta"] / 0.2) ** 2           # 0.2 rad (11 deg) costs 1
        off_center = (s["x"] / 0.10) ** 2   # fixed 0.10 m, not X_SOFT_LIMIT: a longer
                                            # track must not make centering matter less
        effort = a ** 2
        jerk = (a - self.a_prev) ** 2            # change since the last step: chatter
        speed = min((s["v"] / 0.2) ** 2, 1.0)
        return (1.0 - 0.5 * lean - W_CENTER * off_center - W_SPEED * speed
                - W_EFFORT * effort - W_JERK * jerk)


# ------------------------------------------------------------------ helpers
def load_policy_fn(path="policy_weights.npz"):
    """The exported network as a plain function of the RAW observation.

    Same arithmetic as mlp.h in the firmware: scale, two tanh layers, linear
    output, clip to -1..1. Used by evaluate_policy.py and fake_cartpole.py.
    """
    w = np.load(path)

    def policy(raw_obs):
        h = np.asarray(raw_obs, dtype=np.float32) * w["obs_scale"]
        h = np.tanh(w["W1"] @ h + w["b1"])
        h = np.tanh(w["W2"] @ h + w["b2"])
        return float(np.clip(w["W3"] @ h + w["b3"], -1.0, 1.0))
    policy.n_obs = len(w["obs_scale"])          # 5, or 6 with int_x (nn_inputs.py)
    return policy
