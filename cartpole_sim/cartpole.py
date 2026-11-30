"""
cartpole.py: the simulated cart-pole.

CartPole wraps the MuJoCo model in scene.xml so that it behaves like the real
cart-pole firmware:

  * It runs at a fixed control rate (200 Hz, the same as the ESP32 loop).
  * You command the CART SPEED in m/s, the same as the firmware's "v" command.
  * A step generator, like FastAccelStepper on the ESP32, turns that into step
    pulses: the step rate moves toward the commanded speed no faster than
    STEP_ACCEL, and every step moves the target position by one microstep.
  * The stepper (cartpole.xml) pulls the cart toward that target like a stiff
    spring, up to the force the motor can make at its current speed. Ask for
    more and it SKIPS STEPS: the cart falls behind, and nothing tells the
    ESP32 (self.lost_m keeps the score, for tests).
  * Readings are what the ESP32 knows: x and v from the steps it has sent
    (not from a sensor!), theta from the 12-bit AS5600, and omega worked out
    the way the firmware does it: change in angle over one control period,
    then a light low-pass filter.

The real cart-pole has the same methods in real_cartpole.py, so code you
write against one can be pointed at the other.
"""
import math
import numpy as np
import mujoco

# ---- Numbers that must match the firmware's config.h (model verification guide) ----
CONTROL_HZ = 200                 # outer control loop rate on the ESP32
PULLEY_RADIUS = 0.00637          # m, GT2 20-tooth pulley: 20 x 2 mm / (2 pi)  PLACEHOLDER
FULL_STEPS = 200                 # full steps per motor turn (1.8 degree stepper)
MICROSTEPS = 16                  # TMC2209 microstepping
STEP_ACCEL = 15.0                # m/s^2, step generator's acceleration limit
V_MAX = 0.8                      # m/s, largest speed command accepted
ENCODER_COUNTS = 4096            # pendulum AS5600 is 12-bit: 4096 steps per turn
SPEED_FILTER = 0.3               # low-pass weight on new omega samples (0..1)
ENCODER_NOISE = 0.0              # encoder jitter, RMS in encoder steps (test_noise.py measures it)
COMMAND_DELAY = 0                # extra 5 ms periods between a speed command and the steps
                                 # (compare_runs.py measures it: ms / 5, rounded)
SENSOR_DELAY = 0                 # extra 5 ms periods between the cart moving and the angle
                                 # reading changing (fit_frequency.py measures it). Fractions
                                 # work: 0.6 = 3 ms, e.g. the AS5600's own filter
X_SOFT_LIMIT = 0.10              # m, firmware stops the cart beyond this
PULL_IN_SPEED = 0.06             # m/s, below this a stalled stepper falls back into step

STEP_M = 2 * math.pi * PULLEY_RADIUS / (FULL_STEPS * MICROSTEPS)   # m per microstep
FULL_STEP_M = STEP_M * MICROSTEPS                                  # m per full step


def wrap_angle(a):
    """Wrap an angle to the range -pi .. pi."""
    return (a + math.pi) % (2 * math.pi) - math.pi


class CartPole:
    def __init__(self, scene="scene.xml", quantize=True):
        self.model = mujoco.MjModel.from_xml_path(scene)
        self.data = mujoco.MjData(self.model)
        self.dt = 1.0 / CONTROL_HZ
        self.substeps = round(self.dt / self.model.opt.timestep)
        self.quantize = quantize
        self.sensor_delay = SENSOR_DELAY           # periods; training randomizes it per episode
        self._rng = np.random.default_rng(0)       # encoder noise (ENCODER_NOISE)
        self.v_max = V_MAX
        self.step_accel = STEP_ACCEL
        act = self.model.actuator("cart_motor")
        self.kp = act.gainprm[0]                        # N/m, stepper "spring"
        self.kv = -act.biasprm[2]                       # N s/m
        self.f_hold = act.forcerange[1]                 # N, holding force
        self.v_corner = self.model.numeric("stepper_corner_speed").data[0]
        self.f_scale = 1.0          # homing turns the motor current down (< 1)
        self.reset()

    # ------------------------------------------------------------------ setup
    def reset(self, theta=0.0, x=0.0):
        """Put the cart at x (m) and the pendulum at theta (rad, 0 = upright)."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0] = x
        self.data.qpos[1] = theta
        mujoco.mj_forward(self.model, self.data)
        self.time = 0.0
        self.v_target = 0.0
        self._v_latest = self.v_command = 0.0
        self._v_queue = [0.0] * COMMAND_DELAY      # commands on their way (COMMAND_DELAY)
        self.drive = "vel"            # "vel" (also idle = hold) or "off"
        self.v_gen = 0.0              # step rate the generator is producing, m/s
        self.x_steps = x              # where the steps say the cart is, m
        self.lost_m = 0.0             # steps skipped so far (true - counted), m
        self.desync = False           # True while the motor is out of step
        self._theta_hist = [self._raw_angle()] * 4              # recent angles (sensor_delay)
        self._theta_last = self._pendulum()
        self.state = {"t": 0.0, "x": self._x_count(), "v": 0.0,
                      "theta": self._theta_last, "omega": 0.0}
        return self.state

    # --------------------------------------------------------------- commands
    def set_velocity(self, v):
        """Command the cart speed in m/s (clipped to +/- v_max).

        Like the firmware's "vel" mode: the step rate ramps to it at STEP_ACCEL.
        """
        if self.drive == "off":
            # Motor back on: the rotor snaps to wherever the cart now is, but the
            # step count still says where it was before. Hence: home again.
            self.v_gen = 0.0
            self.lost_m = self.data.qpos[0] - self._x_count()
        self.drive = "vel"
        self._v_latest = self.v_command = float(np.clip(v, -self.v_max, self.v_max))
        if not COMMAND_DELAY:
            self.v_target = self._v_latest

    def set_idle(self):
        """Stop and HOLD the cart (firmware "idle"): ramp to zero speed, motor on."""
        self.set_velocity(0.0)

    def set_off(self):
        """Driver disabled (firmware "off"): the cart rolls freely. The ESP32
        can no longer count where the cart is, so the real one must be homed
        again afterward."""
        self.drive = "off"
        self.v_target = self.v_gen = self._v_latest = 0.0
        self._v_queue = [0.0] * COMMAND_DELAY

    def step(self):
        """Run one control period (5 ms), then read the sensors.

        Inside it, the step generator and stepper run once per physics step (1 ms).
        """
        if COMMAND_DELAY and self.drive != "off":
            self._v_queue.append(self._v_latest)
            self.v_target = self._v_queue.pop(0)
        ts = self.model.opt.timestep
        fr = self.model.actuator_forcerange[0]
        for _ in range(self.substeps):
            if self.drive == "off":
                fr[:] = 0.0
                self.data.ctrl[0] = self.data.qpos[0]
            else:
                # step generator: speed ramps toward the command
                dv = self.v_target - self.v_gen
                lim = self.step_accel * ts
                self.v_gen += max(-lim, min(lim, dv))
                self.x_steps += self.v_gen * ts
                if self.desync:
                    # Out of step: the rotor no longer follows the pulses and the
                    # cart just coasts, until the step rate is slow enough to
                    # pull the rotor back into step.
                    self.lost_m = self.data.qpos[0] - self._x_count()
                    if abs(self.v_gen) < PULL_IN_SPEED:
                        self.desync = False
                    fr[:] = 0.0
                    self.data.ctrl[0] = self.data.qpos[0]
                    mujoco.mj_step(self.model, self.data)
                    continue
                target = self._x_count() + self.lost_m       # where the rotor is pulled to
                # force available at this speed (falls as 1/speed above the corner)
                v_true = abs(self.data.qvel[0])
                f_lim = self.f_hold * self.f_scale * min(1.0, self.v_corner / max(v_true, 1e-6))
                fr[:] = (-f_lim, f_lim)
                err = target - self.data.qpos[0]
                f_want = self.kp * err + self.kv * (self.v_gen - self.data.qvel[0])
                if abs(f_want) > f_lim and abs(err) > 2 * FULL_STEP_M:
                    # The rotor slips past the magnetic poles: steps are lost.
                    # Above the pull-in speed it falls out of step completely.
                    self.lost_m -= err
                    target = self.data.qpos[0]
                    if abs(self.v_gen) >= PULL_IN_SPEED:
                        self.desync = True
                self.data.ctrl[0] = target + self.kv / self.kp * self.v_gen
            mujoco.mj_step(self.model, self.data)
        self.time += self.dt
        return self.read()

    @property
    def stalled(self):
        """True once any steps have been skipped since reset (the real ESP32
        cannot know this; tests use it)."""
        return abs(self.lost_m) > FULL_STEP_M

    # ---------------------------------------------------------------- sensors
    def _x_count(self):
        """Cart position from the step count, in whole microsteps."""
        if self.quantize:
            return round(self.x_steps / STEP_M) * STEP_M
        return self.x_steps

    def _raw_angle(self):
        """The pendulum angle with encoder noise, before the encoder's steps."""
        theta = self.data.sensor("pend_theta").data[0]
        if ENCODER_NOISE > 0:
            theta += self._rng.normal(0.0, ENCODER_NOISE * 2 * math.pi / ENCODER_COUNTS)
        return theta

    def _encoder(self, theta):
        """What the encoder reports for this angle: whole steps, wrapped."""
        if self.quantize:
            step = 2 * math.pi / ENCODER_COUNTS
            theta = math.floor(theta / step) * step
        return wrap_angle(theta)

    def _pendulum(self):
        return self._encoder(self._raw_angle())

    def _delayed_angle(self):
        """The angle sensor_delay periods ago (SENSOR_DELAY unless training changes
        it; fractions interpolate between the two nearest readings), then through
        the encoder's steps."""
        raw = self._raw_angle()
        if not self.sensor_delay:
            return self._encoder(raw)
        self._theta_hist.append(raw)
        d = self.sensor_delay
        i = int(math.floor(d))
        f = d - i
        need = i + 2
        del self._theta_hist[:-need]
        h = self._theta_hist
        a = h[-1 - i] if len(h) > i else h[0]
        b = h[-2 - i] if len(h) > i + 1 else a
        return self._encoder(a + f * wrap_angle(b - a))

    def read(self):
        """Return the state the firmware would see: t, x, v, theta, omega.

        x and v come from the step generator (what the ESP32 has sent), not from
        a sensor. If steps were skipped they differ from the true position.
        """
        theta = self._delayed_angle()
        w_raw = wrap_angle(theta - self._theta_last) / self.dt
        self._theta_last = theta
        a = SPEED_FILTER
        moving = self.drive != "off"
        self.state = {
            "t": self.time,
            "x": self._x_count() if moving else self.state["x"],
            "v": self.v_gen,
            "theta": theta,
            "omega": a * w_raw + (1 - a) * self.state["omega"],
        }
        return self.state

    def true_state(self):
        """Perfect values straight from MuJoCo (for plots and checking)."""
        d = self.data
        return {"x": d.qpos[0], "v": d.qvel[0],
                "theta": wrap_angle(d.qpos[1]), "omega": d.qvel[1],
                "force": d.sensor("belt_force").data[0]}

    def out_of_bounds(self, theta_limit=0.5):
        """True if the cart passed the soft limit or the pendulum fell over."""
        s = self.state
        return abs(s["x"]) > X_SOFT_LIMIT or abs(s["theta"]) > theta_limit
