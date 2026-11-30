"""
swingup.py: the swing-up CHALLENGE (cartpole_swingup_challenge.pdf).
Swing the pendulum up from hanging, then hand over to your balance controller.
YOU write SwingUp.step(). The rest (the handover, the plot, the viewer) works.

Run with:   python swingup.py --plot      (no viewer: saves swingup_run.png)
            python swingup.py             (viewer)
"""
import math
import sys
import time
import numpy as np
from cartpole import CartPole
from pid_balance import BalancePID

CATCH_ANGLE = 0.15        # rad: hand over to the PID inside this (firmware CATCH_ANGLE)
V_MAX = 0.8

# Pendulum numbers: placeholder model (replace with your measurements)
M_PEND, L_CG, I_PIVOT, G = 0.04, 0.15, 1.211e-3, 9.81   # kg, m, kg m^2, m/s^2


class SwingUp:
    def __init__(self, dt):
        self.dt = dt
        self.reset()

    def reset(self):
        self.t = 0.0          # time since the swing-up started

    def step(self, s):
        """s: state dict (x, v, theta, omega; theta = +-pi when hanging).

        Return the cart acceleration in m/s^2. It is added up into the speed
        command for you, exactly as in the firmware.
        TODO: your swing-up controller (see the challenge handout's hints).
        """
        self.t += self.dt
        return 0.0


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
