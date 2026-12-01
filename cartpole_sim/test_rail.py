"""
test_rail.py: does "upright" read the same everywhere along the rail?

    python test_rail.py --port COM5
    python test_rail.py --sim
    python test_rail.py --analyse logs/rail_real.csv     (again, from a saved run)

The angle the encoder reports is measured from the cart. If the rail bows, sags
or twists, the cart tilts a little differently at each position, and every
angle it reports (upright and hanging alike) is off by that tilt. A controller
then sees a lean that is not there, and how much depends on where the cart is.

The pendulum hangs. The cart moves slowly to 5 positions along the rail, out and
back (0, -1/2, -1, -1/2, 0, +1/2, +1, +1/2, 0 of 80% of the soft limit), and at
each one holds still until the pendulum has stopped. The rest angle at each
position, against x, is the rail's tilt profile:

  slope       a tilt that changes steadily along the rail, in degrees per 100 mm
              and rad/m. It acts like a change to the PID's kpx (rad of lean
              per m): kpx_effective = kpx + slope (negative: weaker centering).
  curve       a bow: the tilt changes faster near the ends than at the center.
  repeat      the same position visited twice, from opposite sides: how well the
              rest angle repeats (pivot friction, encoder steps). Tilt
              differences smaller than this are not real.

Real cart-pole: home it, let the pendulum hang still, press Enter, and keep air
and hands away from it. About 2 minutes. Writes logs/rail_real.csv or rail_sim.csv.
"""
import argparse
import math
import sys
import numpy as np
from bench import add_args, make_bench, save_csv, load_csv
from cartpole import X_SOFT_LIMIT

STEPS = [0, -0.5, -1, -0.5, 0, 0.5, 1, 0.5, 0]   # x positions, as fractions of X_END
X_END = 0.8 * X_SOFT_LIMIT
V_MOVE, A_MOVE = 0.03, 0.3   # m/s, m/s^2: gentle, so the pendulum hardly swings
HOLD_S = 8.0                 # s at each position; the rest angle is the last 2 s
SETTLE_PTP = 0.2             # deg: still moving if the last 2 s spread more than this
KPX = 0.22                   # rad/m, the reference PID's position gain (for comparison)


def speed_profile(d):
    """Speed against time for a move of d metres: ramp, cruise, ramp. Returns (v(t), T)."""
    s = math.copysign(1.0, d)
    d = abs(d)
    v = min(V_MOVE, math.sqrt(d * A_MOVE))         # short moves never reach V_MOVE
    t_ramp = v / A_MOVE
    T = d / v + t_ramp

    def vel(t):
        if t < 0 or t >= T:
            return 0.0
        return s * min(v, A_MOVE * t, A_MOVE * (T - t))
    return vel, T


def run_test(bench):
    rows, holds, x_now = [], [], 0.0
    bench.start(theta=math.pi, x=0.0)
    bench.mode("vel")
    for i, f in enumerate(STEPS):
        target = f * X_END
        d = target - x_now
        if abs(d) > 1e-4:
            vel, T = speed_profile(d)
            rows += bench.run(T + 0.05, every=lambda t, vel=vel: bench.set_velocity(vel(t)))
        bench.set_velocity(0.0)
        t0 = len(rows)
        rows += bench.run(HOLD_S, every=lambda t: bench.set_velocity(0.0))
        holds.append((t0, len(rows)))
        x_now = target
        print(f"  position {i + 1} of {len(STEPS)}: x = {1000 * rows[-1]['x']:+.0f} mm")
    bench.set_velocity(0.0)
    bench.mode("idle")
    for r in rows:                     # mark the holds in the log, for --analyse
        r["mode"] = "move"
    for k, (a, b) in enumerate(holds):
        for r in rows[a:b]:
            r["mode"] = f"hold{k}"
    return rows


def analyse(d):
    """d: columns (load_csv) or rows. Returns [(x mm, rest deg, settled, index)]."""
    if isinstance(d, list):
        d = {k: [r[k] for r in d] for k in ("t", "x", "theta", "mode")}
    t = np.array(d["t"], float)
    x = np.array(d["x"], float) * 1000
    phi = np.degrees(np.unwrap(np.array(d["theta"], float)))
    phi = phi - 180.0 * np.round(np.median(phi) / 180.0)          # degrees from hanging
    mode = np.array([str(m) for m in d["mode"]])
    out = []
    for k in range(len(STEPS)):
        sel = mode == f"hold{k}"
        if sel.sum() < 50:
            continue
        tail = sel & (t > t[sel].max() - 2.0)
        out.append((float(np.mean(x[tail])), float(np.mean(phi[tail])),
                    bool(np.ptp(phi[tail]) <= SETTLE_PTP), k))
    return out


def report(res, name):
    print(f"\n{name}: rest angle (degrees from hanging) at each position")
    print("     x (mm)   rest (deg)")
    for xm, r, ok, k in res:
        print(f"   {xm:+7.0f}    {r:+7.3f}{'' if ok else '   (still swinging: left out)'}")
    good = [(xm, r) for xm, r, ok, _ in res if ok]
    if len(good) < 4:
        print("  too few positions settled to measure: keep air and hands away, and retry")
        return
    X = np.array([g[0] for g in good]) / 1000.0
    R = np.array([g[1] for g in good])
    # repeatability: the same position visited more than once
    pairs = {}
    for xm, r in good:
        pairs.setdefault(round(xm / 5) * 5, []).append(r)
    rep = [np.ptp(v) for v in pairs.values() if len(v) > 1]
    rep = float(np.max(rep)) if rep else float("nan")
    p1 = np.polyfit(X, R, 1)
    slope = p1[0] / 10.0                                         # deg per 100 mm
    slope_rad = math.radians(p1[0])                              # rad per m
    p2 = np.polyfit(X, R, 2)
    end = X_END
    bow = p2[0] * end ** 2                                       # deg at the ends vs the line
    print(f"  repeat           same position, visited twice: within {rep:.3f} deg"
          "  (differences smaller than this are not real)")
    print(f"  slope            {slope:+.3f} deg per 100 mm  =  {slope_rad:+.3f} rad/m")
    print(f"  curve            ends {bow:+.3f} deg away from a straight line (a bow)")
    span = slope * 2 * end * 10
    seen = max(2 * rep, 0.25) if rep == rep else 0.25      # smallest real difference, deg
    if abs(span) < seen and abs(bow) < seen / 2:
        print(f"  -> the rail reads the same everywhere, within what this test can see "
              f"(about {seen:.2f} deg from end to end)")
        return
    pct = 100 * slope_rad / KPX
    print(f"  -> over +-{1000 * end:.0f} mm, upright reads {abs(span):.2f} deg differently "
          f"from one end to the other.")
    print(f"     For the PID (kpx {KPX} rad/m) that {'adds' if slope_rad > 0 else 'takes away'} "
          f"{abs(pct):.0f}% of the position loop's pull to center")
    print(f"     (kpx acts like {KPX + slope_rad:.3f}). For the model: an angle error of "
          f"{slope_rad:+.3f} rad per m of x.")


def main():
    if "--analyse" in sys.argv:                # a saved run: no cart-pole needed
        q = argparse.ArgumentParser()
        q.add_argument("--analyse", metavar="CSV", required=True)
        a = q.parse_args()
        report(analyse(load_csv(a.analyse)), a.analyse)
        return
    p = add_args(argparse.ArgumentParser(description=__doc__.split("\n")[1]))
    a = p.parse_args()
    bench = make_bench(a)
    rows = run_test(bench)
    save_csv(rows, f"logs/rail_{bench.name}.csv")
    report(analyse(rows), bench.name)


if __name__ == "__main__":
    main()
