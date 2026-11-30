"""
cartpole.py: the simulated cart-pole.

CartPole wraps the MuJoCo model in scene.xml so that it behaves like the real
cart-pole firmware:

  * It runs at a fixed control rate (200 Hz, the same as the ESP32 loop).
  * You command the CART SPEED in m/s, the same as the firmware's "v" command.
  * SimpleFOC's velocity loop (a PI controller on a filtered motor speed) runs
    here at 1 kHz with the SAME gains as the firmware, and chooses the motor
    voltage. The motor model in cartpole.xml turns that voltage into belt force.
  * Sensor readings come back in 12-bit steps, like the two AS5600 encoders,
    and speeds are worked out the way the firmware does it: change in angle
    over one control period, then a light low-pass filter.

The real cart-pole has the same methods in real_cartpole.py, so code you
write against one can be pointed at the other.
"""
import math
import numpy as np
import mujoco

# ---- Numbers that must match the real hardware (see the model verification guide) ----
CONTROL_HZ = 200                 # outer control loop rate on the ESP32
PULLEY_RADIUS = 0.00637          # m, GT2 20-tooth pulley: 20 x 2 mm / (2 pi)  PLACEHOLDER
ENCODER_COUNTS = 4096            # AS5600 is 12-bit: 4096 steps per turn
SPEED_FILTER = 0.3               # low-pass weight on new speed samples (0..1)
X_SOFT_LIMIT = 0.10              # m, firmware stops the cart beyond this

# ---- SimpleFOC velocity loop. Copy of the values in firmware config.h ----
# SimpleFOC works in MOTOR units: rad/s in, volts out.
VEL_P = 0.10                     # V per (rad/s)      motor.PID_velocity.P
VEL_I = 3.0                      # V per rad          motor.PID_velocity.I
VEL_RAMP = 1000.0                # V/s                motor.PID_velocity.output_ramp
VEL_TF = 0.005                   # s                  motor.LPF_velocity.Tf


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
        self.u_max = self.model.actuator("cart_motor").ctrlrange[1]  # voltage_limit
        self.v_max = 0.8          # m/s, largest speed command accepted
        act = self.model.actuator("cart_motor")
        self.motor_G = act.gainprm[0]                   # N per volt
        self.motor_Ke = -act.biasprm[2] / act.gainprm[0]  # V per (m/s)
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
        self.drive = "vel"            # "vel", "volt" or "idle", like the firmware modes
        self.u_target = 0.0
        self._foc_reset()
        self._last = self._encoders()
        self.state = {"t": 0.0, "x": self._last[0], "v": 0.0,
                      "theta": self._last[1], "omega": 0.0}
        return self.state

    # --------------------------------------------------------------- commands
    def set_velocity(self, v):
        """Command the cart speed in m/s (clipped to +/- v_max).

        Like the firmware's "vel" mode: SimpleFOC's PI loop holds the speed.
        """
        if self.drive != "vel":
            self._foc_reset()
        self.drive = "vel"
        self.v_target = float(np.clip(v, -self.v_max, self.v_max))

    def set_voltage(self, u):
        """Apply a fixed motor voltage Uq in volts, no speed loop.

        Like the firmware's "volt" mode. Used for the motor tests in the
        model verification guide.
        """
        self.drive = "volt"
        self.u_target = float(np.clip(u, -self.u_max, self.u_max))

    def set_idle(self):
        """Motor switched off: the cart rolls freely (firmware "idle")."""
        self.drive = "idle"

    def step(self):
        """Run one control period (5 ms), then read the sensors.

        Inside it, SimpleFOC's velocity loop runs once per physics step (1 ms).
        """
        for _ in range(self.substeps):
            if self.drive == "vel":
                self.data.ctrl[0] = self._foc_velocity_loop(self.v_target)
            elif self.drive == "volt":
                self.data.ctrl[0] = self.u_target
            else:
                # Driver off: no voltage AND no back-EMF braking. The motor model
                # always brakes by G*Ke*v, so feed exactly the voltage that
                # cancels it, which leaves zero belt force.
                self.data.ctrl[0] = self.motor_Ke * self.data.qvel[0]
            mujoco.mj_step(self.model, self.data)
        self.time += self.dt
        return self.read()

    # ------------------------------------------------- SimpleFOC velocity loop
    def _foc_reset(self):
        self._foc_angle = self._motor_angle()
        self._foc_vel = 0.0               # filtered motor speed, rad/s
        self._foc_err = 0.0
        self._foc_int = 0.0
        self._foc_out = 0.0

    def _motor_angle(self):
        """Motor shaft angle (rad) as the motor's AS5600 reports it."""
        angle = self.data.qpos[0] / PULLEY_RADIUS
        if self.quantize:
            step = 2 * math.pi / ENCODER_COUNTS
            angle = math.floor(angle / step) * step
        return angle

    def _foc_velocity_loop(self, v_cart):
        """One pass of SimpleFOC: filtered speed -> PI -> voltage Uq."""
        ts = self.model.opt.timestep
        angle = self._motor_angle()
        raw = (angle - self._foc_angle) / ts
        self._foc_angle = angle
        a = VEL_TF / (VEL_TF + ts)                    # SimpleFOC LowPassFilter
        self._foc_vel = a * self._foc_vel + (1 - a) * raw

        err = v_cart / PULLEY_RADIUS - self._foc_vel  # rad/s at the motor
        lim = self.u_max
        self._foc_int += VEL_I * ts * 0.5 * (err + self._foc_err)
        self._foc_int = max(-lim, min(lim, self._foc_int))
        out = VEL_P * err + self._foc_int
        step = VEL_RAMP * ts                          # output_ramp
        out = max(self._foc_out - step, min(self._foc_out + step, out))
        out = max(-lim, min(lim, out))
        self._foc_err, self._foc_out = err, out
        return out

    # ---------------------------------------------------------------- sensors
    def _encoders(self):
        """Cart position and pendulum angle as the two AS5600s report them."""
        x = self.data.sensor("cart_x").data[0]
        theta = self.data.sensor("pend_theta").data[0]
        if self.quantize:
            step = 2 * math.pi / ENCODER_COUNTS
            motor_angle = np.floor(x / PULLEY_RADIUS / step) * step
            x = motor_angle * PULLEY_RADIUS
            theta = np.floor(theta / step) * step
        return x, wrap_angle(theta)

    def read(self):
        """Return the state the firmware would see: t, x, v, theta, omega."""
        x, theta = self._encoders()
        v_raw = (x - self._last[0]) / self.dt
        w_raw = wrap_angle(theta - self._last[1]) / self.dt
        self._last = (x, theta)
        a = SPEED_FILTER
        self.state = {
            "t": self.time,
            "x": x,
            "v": a * v_raw + (1 - a) * self.state["v"],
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
