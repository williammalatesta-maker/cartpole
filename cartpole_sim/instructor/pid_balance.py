"""
pid_balance.py (INSTRUCTOR SOLUTION): balance the simulated pendulum.

Every 5 ms, step() turns the state into a speed command (section 11.2):

  position loop:  theta_ref = -(Kpx*x + Kix*int_x + Kdx*v)     the lean to ask for
                  (ref = reference: the setpoint the angle loop is told to hold)
  angle loop:     e = theta - theta_ref
                  a = Kp*e + Ki*int_e + Kd*omega                the cart acceleration
  speed command:  v_cmd = v_cmd + a*dt                          sent to the stepper

The firmware's balance_pid.h is a line-for-line copy of BalancePID.step().

Run with (section 11.5):
  python pid_balance.py --plot      no viewer: 10 s run, a flick at 4 s, prints a
                                    one-line result and saves pid_run.png
  python pid_balance.py             viewer: Right / Left arrow flicks the pendulum
  python pid_balance.py --push      viewer, and a flick every 3 s
  python pid_balance.py --live      viewer, plus a live plot

Try gains without editing the file (any of kp ki kd kpx kix kdx; the rest come
from GAINS below), with --plot or the viewer:
  python pid_balance.py --plot --gains kp=69 kd=9.5 kpx=0.225 kix=0.11 kdx=0.23

Robustness tests (add to --plot; section 11.5.3):
  --flick 1.0         size of the flick at 4 s, rad/s (default 0.6)
  --delay 1           one extra 5 ms delay before each speed command
  --heavier 15        pendulum mass and inertia 15% higher
  --zero-error 1      the controller's theta is off by 1 degree
"""
import os as _os, sys as _sys   # lets "python instructor/<file>.py" run from the main folder
_sys.path.insert(1, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import argparse
import math
import numpy as np
from cartpole import CartPole

# ---- Gains (same names as the firmware's {"cmd":"gains"} message) ----
# Work these out in sections 11.3 and 11.4 of cartpole_pid_guide.pdf, then tune
# them in section 11.5. Start with the position loop OFF (kpx = kix = kdx = 0).
GAINS = dict(kp=54.0, ki=0.0, kd=6.5,        # angle loop:  a per rad, per rad*s, per rad/s
             kpx=0.22, kix=0.15, kdx=0.22)   # position loop: rad per m, per m*s, per m/s
# kix 0.15, not 0.10: on the reference cart-pole the larger integral holds down a slow
# (0.25-0.35 Hz) sway the model does not show: kix 0.05 / 0.10 / 0.15 gave 9.3 / 3.4 / 0.6 mm
# RMS of cart motion standing still (1 Dec 2026), with the same kick margin (8 m/s^2).
THETA_REF_MAX = 0.10      # rad, most lean the position loop may ask for
A_MAX = 15.0              # m/s^2, acceleration limit
V_MAX = 0.8               # m/s, speed command limit
I_MAX = 0.5               # integrator clamps (anti-windup)


class BalancePID:
    def __init__(self, dt, **gains):
        self.dt = dt
        self.g = dict(GAINS, **gains)
        self.reset()

    def reset(self, v_now=0.0):
        self.v_cmd = v_now
        self.int_x = 0.0
        self.int_e = 0.0
        self.a = 0.0

    def step(self, s):
        """s = state dict: s["x"] (m), s["v"] (m/s), s["theta"] (rad, 0 = upright),
        s["omega"] (rad/s). Returns the speed command self.v_cmd (m/s)."""
        g, dt = self.g, self.dt       # gains: g["kp"], g["kpx"], ...; dt = 0.005 s
        # Use clamp(value, limit) (below) to keep a value between -limit and +limit.

        # 1. Position loop -> theta_ref
        self.int_x = clamp(self.int_x + s["x"] * dt, I_MAX)
        theta_ref = -(g["kpx"] * s["x"] + g["kix"] * self.int_x + g["kdx"] * s["v"])
        theta_ref = clamp(theta_ref, THETA_REF_MAX)

        # 2. Angle loop -> self.a. Derivative on the MEASURED rate (omega), not
        # on e: a sudden change in theta_ref then gives no kick.
        e = s["theta"] - theta_ref
        self.int_e = clamp(self.int_e + e * dt, I_MAX)
        self.a = clamp(g["kp"] * e + g["ki"] * self.int_e + g["kd"] * s["omega"], A_MAX)

        # 3. Speed command
        self.v_cmd = clamp(self.v_cmd + self.a * dt, V_MAX)
        return self.v_cmd


def clamp(x, lim):
    return max(-lim, min(lim, x))


# --------------------------------------------------------------- supplied below
def run_plot(flick=0.6, delay=0, heavier=0.0, zero_error=0.0, seconds=10.0, flick_at=4.0):
    """10 s from 3 degrees off, a flick at 4 s. Prints one line and saves pid_run.png."""
    cp = CartPole()
    if heavier:                                   # a heavier pendulum than the model
        b = cp.model.body("pendulum").id
        cp.model.body_mass[b] *= 1 + heavier / 100
        cp.model.body_inertia[b] *= 1 + heavier / 100
    s = cp.reset(theta=math.radians(3))
    pid = BalancePID(cp.dt)
    queue = [0.0] * delay                         # extra delay: older commands first
    log, fell = [], None
    for k in range(round(seconds / cp.dt)):
        seen = dict(s, theta=s["theta"] + math.radians(zero_error))
        queue.append(pid.step(seen))
        cp.set_velocity(queue.pop(0))
        if abs(cp.time - flick_at) < cp.dt / 2:
            cp.data.qvel[1] += flick
        s = cp.step()
        log.append((s["t"], s["x"], s["theta"], pid.a, pid.v_cmd))
        if cp.out_of_bounds():
            fell = s["t"]
            break
    log = np.array(log)
    settled = log[log[:, 0] > 1.0]
    if fell is not None:
        print(f"FELL or hit the rail at t = {fell:.2f} s")
    else:
        print(f"balanced {seconds:.0f} s: max |x| {1000 * np.abs(log[:, 1]).max():.0f} mm, "
              f"RMS lean after 1 s {np.degrees(np.sqrt(np.mean(settled[:, 2] ** 2))):.2f} deg, "
              f"x at the end {1000 * log[-1, 1]:+.0f} mm")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(7, 6))
    ax[0].plot(log[:, 0], np.degrees(log[:, 2])); ax[0].set_ylabel("theta (deg)")
    ax[1].plot(log[:, 0], log[:, 1] * 1000); ax[1].set_ylabel("x (mm)")
    ax[2].plot(log[:, 0], log[:, 3]); ax[2].set_ylabel("a (m/s²)")
    ax[2].set_xlabel("time (s)")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig("pid_run.png", dpi=120)
    print("saved pid_run.png")


def run_viewer(push=False, live=False):
    from viewer_tools import balance_viewer
    cp = CartPole()
    balance_viewer(cp, BalancePID(cp.dt), "PID", push=push, live=live)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--push", action="store_true")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--flick", type=float, default=0.6)
    ap.add_argument("--delay", type=int, default=0)
    ap.add_argument("--heavier", type=float, default=0.0)
    ap.add_argument("--zero-error", type=float, default=0.0)
    ap.add_argument("--gains", nargs="+", metavar="NAME=VALUE", default=[],
                    help="override gains, e.g. --gains kp=69 kd=9.5")
    a = ap.parse_args()
    for item in a.gains:
        name, _, value = item.partition("=")
        if name not in GAINS or not value:
            raise SystemExit(f"--gains: expected NAME=VALUE with NAME one of "
                             f"{', '.join(GAINS)}, got '{item}'")
        GAINS[name] = float(value)
    print("gains: " + ", ".join(f"{k}={v:g}" for k, v in GAINS.items()))
    if a.plot:
        run_plot(a.flick, a.delay, a.heavier, a.zero_error)
    else:
        run_viewer(push=a.push, live=a.live)
