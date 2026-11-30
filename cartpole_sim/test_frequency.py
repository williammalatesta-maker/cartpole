"""
test_frequency.py: shake the cart gently at several frequencies and log how
the hanging pendulum answers (sim-to-real handout, "Frequency test").

    python test_frequency.py --sim
    python test_frequency.py --port COM5
    python fit_frequency.py logs/freq_real.csv logs/freq_sim.csv

The cart moves back and forth smoothly, x = X (1 - cos 2 pi f t), for several
whole cycles at each frequency f, then rests 2 s. The frequencies are set
relative to the pendulum's natural swing frequency fn in your model
(0.4 fn ... 3 fn). The ones near fn are left out: there the swing builds up
too far. X is up to 30 mm, smaller at high frequencies so the cart never
accelerates harder than 1.5 m/s^2.

How big the swing is for each millimeter of cart motion, and how late it
comes, depends on the pendulum's length, mass and inertia, the pivot
friction, the belt, and any delay between a step and the cart actually
moving. fit_frequency.py compares the real and simulated answers frequency by
frequency, and says which numbers in the model to look at.

Real cart-pole: home it, let the pendulum hang perfectly still, press Enter,
and keep your hands off for about a minute and a half.
Writes logs/freq_real.csv or logs/freq_sim.csv.
"""
import argparse
import math
import numpy as np
import mujoco
from bench import add_args, make_bench, save_csv

RATIOS = [0.4, 0.6, 0.75, 1.3, 1.6, 2.0, 3.0]     # f / fn
X_MAX, A_PEAK = 0.030, 1.5                         # m, m/s^2
CYCLES, MIN_S, REST_S, SETTLE_CYCLES = 8, 5.0, 2.0, 2


def natural_frequency(scene="scene.xml"):
    """fn of the pendulum in the model, Hz: sqrt(m g d / I_pivot) / 2 pi, with
    I_pivot straight from MuJoCo's mass matrix (pivot joint, hanging)."""
    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    jnt = m.joint("pend_hinge")
    d.qpos[jnt.qposadr[0]] = math.pi                  # hanging
    mujoco.mj_forward(m, d)
    full = np.zeros((m.nv, m.nv))
    try:
        mujoco.mj_fullM(m, d, full)                   # MuJoCo 4
    except TypeError:
        mujoco.mj_fullM(m, full, d.qM)                # MuJoCo 3
    dof = jnt.dofadr[0]
    inertia = full[dof, dof]
    body = jnt.bodyid[0]
    dist = float(np.linalg.norm(d.subtree_com[body] - d.xanchor[jnt.id]))
    return math.sqrt(m.body_subtreemass[body] * 9.81 * dist / inertia) / (2 * math.pi)


def schedule(fn):
    """[(f, X, t_start, t_end_of_shaking)] and the total time."""
    out, t = [], 1.0
    for r in RATIOS:
        f = r * fn
        x = min(X_MAX, A_PEAK / (2 * math.pi * f) ** 2)
        n = max(CYCLES, math.ceil(MIN_S * f)) + SETTLE_CYCLES
        out.append((f, x, t, t + n / f))
        t += n / f + REST_S
    return out, t


def speed_at(t, sched):
    for f, x, t0, t1 in sched:
        if t0 <= t < t1:
            w = 2 * math.pi * f
            return x * w * math.sin(w * (t - t0))
    return 0.0


def main():
    p = add_args(argparse.ArgumentParser(description=__doc__.split("\n")[1]))
    a = p.parse_args()
    fn = natural_frequency(a.scene)
    sched, total = schedule(fn)
    print(f"model's natural frequency fn = {fn:.3f} Hz; testing "
          + ", ".join(f"{f:.2f}" for f, *_ in sched) + f" Hz; about {total:.0f} s")
    bench = make_bench(a)
    bench.start(theta=math.pi, x=0.0)
    bench.mode("vel")
    rows = bench.run(total, every=lambda t: bench.set_velocity(speed_at(t, sched)))
    bench.set_velocity(0.0)
    bench.mode("idle")
    save_csv(rows, f"logs/freq_{bench.name}.csv")
    print("next: python fit_frequency.py logs/freq_real.csv logs/freq_sim.csv")


if __name__ == "__main__":
    main()
