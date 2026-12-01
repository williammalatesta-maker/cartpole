"""
test_pivot.py: how much the pivot sticks (sim-to-real handout, "Pivot friction").

    python test_pivot.py --port COM5
    python test_pivot.py --sim
    python test_pivot.py --sim --scene instructor/reference_model/scene.xml
    python test_pivot.py --analyse logs/pivot_real.csv     (again, from a saved run)

The pendulum hangs. Several times, alternating left and right, the cart gives
it a short nudge (a small swing of a few degrees), then holds still while
the swing dies out. Two things are measured:

  where it stops    A pendulum with no friction always comes to rest exactly
                    at the bottom. Static friction stops it anywhere within a
                    band around the bottom. The band's half-width, theta_s,
                    gives the torque the pivot holds at rest:
                        m g l_cg sin(theta_s)
                    The same torque holds it near the top, so this is also
                    how far from vertical it can stay up on its own.
  how it dies out   Dry friction takes the same angle off every swing (air
                    and grease take a percentage). That fixed loss gives the
                    friction while it moves.

Compare the two torques with the model's pivot frictionloss (cartpole.xml).
Run it after each change to the pivot (an axial nut, the bearings): lower is
better. about 3 minutes in all.

Real cart-pole: home it, let the pendulum hang still, press Enter, and keep
hands and air (fans!) away from it. Writes logs/pivot_real.csv or pivot_sim.csv.
"""
import argparse
import math
import numpy as np
import mujoco
from bench import add_args, make_bench, save_csv

NUDGE_V = [0.10, 0.12, 0.14, 0.16, 0.18, 0.20, 0.22, 0.24]   # m/s, alternating directions:
NUDGES = len(NUDGE_V)    # different sizes (about 3 to 8 deg of swing), so the pendulum
NUDGE_S = 0.2            # stops at different places across the band
HOLD_S = 20.0            # s to let each swing die out
G = 9.81


def pendulum_mgl(scene):
    """m g l_cg of the model's pendulum (N m per radian of small tilt)."""
    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    jnt = m.joint("pend_hinge")
    mujoco.mj_forward(m, d)
    body = jnt.bodyid[0]
    dist = float(np.linalg.norm(d.subtree_com[body] - d.xanchor[jnt.id]))
    return m.body_subtreemass[body] * G * dist, float(m.dof_frictionloss[jnt.dofadr[0]])


def schedule():
    """[(t_start_of_nudge, direction)], total time."""
    out, t = [], 1.0
    for i in range(NUDGES):
        out.append((t, (1 if i % 2 == 0 else -1) * NUDGE_V[i]))
        t += NUDGE_S * 2 + HOLD_S
    return out, t


def speed_at(t, sched):
    # out and back, so the cart ends where it started: +v then -v
    for t0, v in sched:
        if t0 <= t < t0 + NUDGE_S:
            return v
        if t0 + NUDGE_S <= t < t0 + 2 * NUDGE_S:
            return -v
    return 0.0


def analyse(d, sched, mgl):
    if isinstance(d, list):                    # rows from bench.run: make columns
        d = {k: [r[k] for r in d] for k in ("t", "theta")}
    t = np.array(d["t"]) - d["t"][0]
    phi = np.degrees(np.unwrap(d["theta"]))
    phi = phi - 180.0 * np.round(np.median(phi) / 180.0)        # degrees from hanging
    windows = []
    for t0, _ in sched:
        a, b = t0 + 2 * NUDGE_S, t0 + 2 * NUDGE_S + HOLD_S
        sel = (t >= a) & (t < b)
        if sel.sum() >= 200:
            windows.append((t[sel], phi[sel], b))
    # pass 1: where each swing stopped; the true bottom is the middle of that band
    rests, tails = [], []
    for ts, y, b in windows:
        tail = y[ts > b - 1.0]
        tails.append(float(np.mean(y[ts > b - 4.0])))
        if np.ptp(tail) <= 0.2:                # stopped by the end (else: still swinging)
            rests.append(float(np.mean(tail)))
    bottom = (max(rests) + min(rests)) / 2 if len(rests) >= 2 else float(np.median(tails))
    # pass 2: swing peaks measured from the true bottom. Dry friction takes the same
    # angle off each half swing; air and grease a percentage of it.
    losses, starts = [], []
    for ts, y, b in windows:
        z = y - bottom
        # one peak per half swing: the largest angle between crossings of the bottom
        sgn = np.sign(z)
        cross = np.where((sgn[:-1] * sgn[1:]) < 0)[0] + 1
        edges = np.concatenate([[0], cross, [len(z)]])
        amps = np.array([np.max(np.abs(z[i:j])) for i, j in zip(edges[:-1], edges[1:])
                         if j - i > 2])
        amps = amps[amps > 0.3]
        starts.append(float(amps[0]) if len(amps) else 0.0)
        if len(amps) >= 3:
            losses.append((amps[:-1], amps[:-1] - amps[1:]))
    return np.array(rests), losses, np.array(starts)


def main():
    import sys
    sched, total = schedule()
    if "--analyse" in sys.argv:                # a saved run: no cart-pole needed
        q = argparse.ArgumentParser()
        q.add_argument("--analyse", metavar="CSV", required=True)
        q.add_argument("--scene", default="scene.xml")
        a = q.parse_args()
        from bench import load_csv
        mgl, fl_model = pendulum_mgl(a.scene)
        report(load_csv(a.analyse), sched, mgl, fl_model, a.analyse)
        return
    p = add_args(argparse.ArgumentParser(description=__doc__.split("\n")[1]))
    a = p.parse_args()
    mgl, fl_model = pendulum_mgl(a.scene)
    bench = make_bench(a)
    bench.start(theta=math.pi, x=0.0)
    bench.mode("vel")
    rows = bench.run(total, every=lambda t: bench.set_velocity(speed_at(t, sched)))
    bench.set_velocity(0.0)
    bench.mode("idle")
    save_csv(rows, f"logs/pivot_{bench.name}.csv")
    report(rows, sched, mgl, fl_model, bench.name)


def report(rows, sched, mgl, fl_model, name):
    rests, losses, starts = analyse(rows, sched, mgl)
    print(f"\n{name}: {len(rests)} of {NUDGES} swings came to a stop within {HOLD_S:.0f} s "
          f"(swings started at {np.mean(starts):.1f} deg on average)")
    band = None
    if len(rests) >= 3:
        band = (rests.max() - rests.min()) / 2                   # half-width, deg
        hold = mgl * math.sin(math.radians(band))
        print(f"  rest angles      {', '.join(f'{r:+.2f}' for r in rests)} deg")
        print(f"  holding band     +-{band:.2f} deg  ->  static friction about {hold:.2e} N m")
    else:
        print("  the swings kept going: the pivot hardly sticks (good). No holding band to measure")
    if len(losses):
        A = np.concatenate([a for a, _ in losses]); D = np.concatenate([d for _, d in losses])
        p_, c_ = np.polyfit(A, D, 1)                             # D = p A + c
        loss = max(0.0, float(c_))
        moving = mgl * math.radians(loss) / 2
        print(f"  swing loss       {loss:.3f} deg per half swing (fixed part)  ->  moving friction "
              f"about {moving:.2e} N m")
        print(f"                   plus {100 * max(0.0, p_):.1f}% of the swing per half swing (air, grease)")
        if band is not None and moving > 0 and band >= 2 * 360 / 4096:
            print(f"  sticking ratio   {hold / moving:.1f}  (static / moving: about 1 is a smooth "
                  f"pivot, 2 or more sticks)")
        print(f"  for the model:   frictionloss=\"{moving:.2e}\" on the pivot joint in cartpole.xml")
    print(f"  model's pivot frictionloss {fl_model:.2e} N m (would hold +-"
          f"{math.degrees(math.asin(min(1, fl_model / mgl))):.2f} deg)")
    if band is None:
        return
    print(f"  near upright, a pivot like this can stay up on its own within about "
          f"+-{band:.2f} deg of vertical")
    if band < 2 * 360 / 4096:
        print("  (that is within 2 encoder steps: as little as this test can see. The pivot holds"
              " no more\n   than it drags while moving: no sign of stiction, so no sticking ratio)")
        return


if __name__ == "__main__":
    main()
