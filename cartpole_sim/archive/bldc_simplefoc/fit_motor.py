"""
fit_motor.py: find the motor and rail numbers that make the simulation
match your coast-down and voltage-step logs.

    python fit_motor.py --G 1.40 logs/coast_real.csv logs/motor_steps_real.csv

--G is the force per volt from the stall test (test_motor.py stall). It is
held fixed; the script adjusts four numbers in cartpole.xml:

    armature      cart_slide   motor rotor + pulley inertia seen at the cart (kg)
    damping       cart_slide   viscous rail friction (N per m/s)
    frictionloss  cart_slide   dry rail friction (N)
    Ke                         back-EMF (V per m/s); biasprm third value = -G*Ke

How it works: every run in the logs where the motor was OFF (coast)
or at a FIXED voltage (steps) is replayed in the simulation from the same
starting state with the same input. scipy then nudges the four numbers
until the simulated speed matches the logged speed as closely as possible.
Coast runs pin down the friction (the motor is not involved), the
voltage runs then pin down armature and Ke.

Writes motor_fit.png with logged and simulated speeds on top of each other.
"""
import argparse
import math
import numpy as np
from scipy.optimize import least_squares
from bench import load_csv
from cartpole import CartPole


def segments(path):
    """Runs of rows where the motor was off (idle) or at a fixed voltage (volt).

    Each run starts from the row JUST BEFORE it, where the cart was at rest
    or moving steadily, so the logged (filtered) speed is the true speed.
    """
    d = load_csv(path)
    n = len(d["t"])
    open_loop = [m in ("idle", "volt") for m in d["mode"]]
    segs, i = [], 1
    while i < n:
        if open_loop[i] and not open_loop[i - 1]:
            j = i
            while j < n and open_loop[j]:
                j += 1
            if j - i >= 20:
                segs.append({"t": np.array(d["t"][i - 1:j]), "x": np.array(d["x"][i - 1:j]),
                             "v": np.array(d["v"][i - 1:j]),
                             "theta": np.array(d["theta"][i - 1:j]),
                             "omega": np.array(d["omega"][i - 1:j]),
                             "u": np.array(d["u"][i - 1:j]), "mode": d["mode"][i - 1:j]})
            i = j
        i += 1
    return segs


def simulate(cp, seg, params, G):
    """Replay one run: start from its first row, apply each row's input."""
    arm, damp, fric, Ke = params
    m = cp.model
    m.dof_armature[0], m.dof_damping[0], m.dof_frictionloss[0] = arm, damp, fric
    m.actuator_gainprm[0, 0] = G
    m.actuator_biasprm[0, 2] = -G * Ke
    cp.motor_G, cp.motor_Ke = G, Ke
    cp.reset(theta=seg["theta"][0], x=seg["x"][0])
    cp.data.qvel[0], cp.data.qvel[1] = seg["v"][0], seg["omega"][0]
    cp.state["v"], cp.state["omega"] = seg["v"][0], seg["omega"][0]
    v, x = [seg["v"][0]], [seg["x"][0]]
    for k in range(1, len(seg["t"])):
        if seg["mode"][k] == "idle":
            cp.set_idle()
        else:
            cp.set_voltage(seg["u"][k])
        # a lost telemetry packet leaves a gap: step through it
        for _ in range(max(1, round((seg["t"][k] - seg["t"][k - 1]) / cp.dt))):
            st = cp.step()
        v.append(st["v"]); x.append(st["x"])
    return np.array(v), np.array(x)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("files", nargs="+")
    p.add_argument("--G", type=float, required=True, help="N per volt from the stall test")
    a = p.parse_args()
    segs = [s for f in a.files for s in segments(f)]
    print(f"{len(segs)} runs to match "
          f"({sum(s['mode'][1] == 'idle' for s in segs)} coast, "
          f"{sum(s['mode'][1] == 'volt' for s in segs)} fixed voltage)")
    cp = CartPole()
    m = cp.model
    start = [m.dof_armature[0], m.dof_damping[0], m.dof_frictionloss[0], cp.motor_Ke]

    def residuals(params):
        """Speed errors (m/s) and position errors (x10, so 1 mm counts as 0.01 m/s)."""
        out = []
        for s in segs:
            v, x = simulate(cp, s, params, a.G)
            out += [v - s["v"], 10 * (x - s["x"])]
        return np.concatenate(out)

    fit = least_squares(residuals, start, bounds=([0, 0, 0, 0.5], [1, 20, 5, 50]),
                        x_scale=[0.05, 0.5, 0.2, 2.0], diff_step=1e-2)
    arm, damp, fric, Ke = fit.x
    def v_rms(params):
        return math.sqrt(np.mean(np.concatenate(
            [simulate(cp, s, params, a.G)[0] - s["v"] for s in segs]) ** 2))
    print(f"\nRMS speed error {v_rms(fit.x) * 1000:.1f} mm/s  (before fitting {v_rms(start) * 1000:.1f})")
    print("Put these in cartpole.xml:")
    print(f'  cart_slide   armature="{arm:.3f}" damping="{damp:.2f}" frictionloss="{fric:.2f}"')
    print(f'  cart_motor   gainprm="{a.G:.3f}" biasprm="0 0 {-a.G * Ke:.2f}"     (Ke = {Ke:.2f} V per m/s)')

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 3.6))
    t0 = 0.0
    for i, s in enumerate(segs):
        tt = s["t"] - s["t"][0] + t0
        ax.plot(tt, s["v"], color="#2a78d6", lw=1.2, label="logged" if i == 0 else None)
        ax.plot(tt, simulate(cp, s, fit.x, a.G)[0], color="#eb6834", lw=1.2, ls="--",
                label="simulated (fitted)" if i == 0 else None)
        t0 = tt[-1] + 0.05
    ax.set_xlabel("time (s), runs placed end to end"); ax.set_ylabel("cart speed (m/s)")
    ax.grid(alpha=0.3); ax.legend(); fig.tight_layout(); fig.savefig("motor_fit.png", dpi=120)
    print("saved motor_fit.png")


if __name__ == "__main__":
    main()
