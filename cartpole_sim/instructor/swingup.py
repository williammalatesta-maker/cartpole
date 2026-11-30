"""
swingup.py (INSTRUCTOR SOLUTION): swing the pendulum up from hanging, then
hand over to the balance controller.

Energy pumping. The pendulum's energy (0 = CG level with the pivot):
    E = 1/2 I w^2 + m g l cos(theta)        hanging: -m g l    upright: +m g l
The cart's acceleration a changes it at the rate dE/dt = -m l a w cos(theta),
so a = -A * sign(w cos(theta)) always adds energy. We scale A down as E nears
the target (aim 8% above upright, so it arrives with a little speed to spare),
add a weak spring-damper that keeps the cart near the center, and start with a
push-then-pull pulse that sets it swinging without leaving the cart moving.

Run with:   python swingup.py --plot      (no viewer: saves swingup_run.png)
            python swingup.py             (viewer)
"""
import os as _os, sys as _sys   # lets "python instructor/<file>.py" run from the main folder
_sys.path.insert(1, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import math
import sys
import time
import numpy as np
from cartpole import CartPole
from pid_balance import BalancePID

CATCH_ANGLE = 0.15        # rad: hand over to the PID inside this (firmware CATCH_ANGLE)
V_MAX = 0.8

# Pendulum numbers: placeholder model (replace with your measurements)
M_PEND, L_CG, I_PIVOT, G = 0.04, 0.15, 1.211e-3, 9.81


class SwingUp:
    A = 1.4               # m/s^2, largest pumping acceleration
    E_AIM = 1.08          # aim 8% above the energy needed to reach upright
    K_E = 3.0             # how quickly the pumping fades as E nears the aim
    KX, KV = 10.0, 4.0    # centering spring and damper on the cart

    def __init__(self, dt):
        self.dt = dt
        self.reset()

    def reset(self):
        self.t = 0.0

    def step(self, s):
        """s: state dict. Returns the cart acceleration in m/s^2."""
        self.t += self.dt
        th, w = s["theta"], s["omega"]
        if self.t < 0.1:                       # start pulse: push...
            pump = self.A
        elif self.t < 0.2:                     # ...then pull: no speed left over
            pump = -self.A
        else:
            e_up = M_PEND * G * L_CG
            E = 0.5 * I_PIVOT * w * w + e_up * math.cos(th)
            size = max(-self.A, min(self.A, self.K_E * self.A * (E - self.E_AIM * e_up) / e_up))
            pump = size * np.sign(w * math.cos(th))
        a = pump - self.KX * s["x"] - self.KV * s["v"]
        return max(-3.0, min(3.0, a))


def run(cp, swing, pid, seconds, on_step=None):
    """Swing up, then balance. Returns a log: t, x, theta, a, phase (0 swing, 1 PID)."""
    s = cp.reset(theta=math.pi)
    swing.reset()
    v_cmd, caught, log = 0.0, False, []
    for _ in range(round(seconds / cp.dt)):
        if not caught and abs(s["theta"]) < CATCH_ANGLE:
            caught = True
            pid.reset(v_cmd)                   # keep the current speed command
        if caught:
            v_cmd = pid.step(s)
            a = pid.a
        else:
            a = swing.step(s)
            v_cmd = max(-V_MAX, min(V_MAX, v_cmd + a * cp.dt))
        cp.set_velocity(v_cmd)
        s = cp.step()
        log.append((s["t"], s["x"], s["theta"], a, float(caught)))
        if on_step:
            on_step()
        if cp.out_of_bounds(theta_limit=99) or (caught and abs(s["theta"]) > 0.5):
            print(f"failed at t = {s['t']:.2f} s ({'fell' if caught else 'rail'})")
            break
    return np.array(log)


if __name__ == "__main__":
    cp = CartPole()
    swing, pid = SwingUp(cp.dt), BalancePID(cp.dt)
    if "--plot" in sys.argv:
        L = run(cp, swing, pid, 15.0)
        caught = L[L[:, 4] > 0]
        print(f"caught at t = {caught[0, 0]:.2f} s" if len(caught) else "never caught")
        print(f"largest |x| {np.max(np.abs(L[:, 1])) * 1000:.0f} mm")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 6))
        ax[0].plot(L[:, 0], np.degrees(L[:, 2])); ax[0].set_ylabel("theta (deg)")
        ax[1].plot(L[:, 0], L[:, 1] * 1000); ax[1].set_ylabel("x (mm)")
        ax[2].plot(L[:, 0], L[:, 3]); ax[2].set_ylabel("a (m/s²)"); ax[2].set_xlabel("time (s)")
        for a_ in ax:
            a_.grid(alpha=0.3)
        fig.tight_layout(); fig.savefig("swingup_run.png", dpi=120)
        print("saved swingup_run.png")
    else:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(cp.model, cp.data) as viewer:
            viewer.cam.azimuth, viewer.cam.elevation = 105, -18
            viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]

            def draw():
                viewer.sync()
                time.sleep(cp.dt)
            while viewer.is_running():
                run(cp, swing, pid, 15.0, on_step=draw)
