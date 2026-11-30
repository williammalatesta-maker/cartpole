"""
test_stall.py: section 10.3.2 of the model verification guide. How hard can the stepper push?

A stepper does exactly what the step pulses say, until the force it needs is
more than it can make. Then it skips steps, and nothing tells the ESP32. This
test finds that limit: at each top speed it makes fast moves with harder and
harder accelerations, and after each set checks whether steps were lost.

    python test_stall.py --sim
    python test_stall.py --port COM5
    python fit_stall.py logs/stall_real.csv

How it checks for skipped steps:
  * real: it homes after each set. The firmware reports how far its step
    count was off when the cart reached the end stop ("err"). Homing itself
    is not perfect, so the test first homes five times in a row to measure
    how much homing alone scatters, and counts a set as skipped only when
    it is off by clearly more than that (--lost-limit sets it by hand).
  * sim: the simulation knows exactly (CartPole.lost_m).

Let the pendulum hang still. Each set: three fast moves from x = -60 mm to
+60 mm at the given top speed and acceleration, each followed by a slow,
gentle return. Writes logs/stall_sim.csv or logs/stall_real.csv.
"""
import argparse
import csv
import math
import os
from bench import add_args, make_bench, go_to
from cartpole import STEP_ACCEL

SPEEDS = [0.2, 0.4, 0.6, 0.8]                 # m/s
ACCELS = [10, 15, 20, 25, 30, 40, 50, 65, 80]   # m/s^2
LOST_LIMIT = 0.002     # m: the smallest limit. Each skip is 4 full steps (0.8 mm),
                       # and a real skip during a fast move loses many of them.
HOMING_TRIES = 5
X0, X1 = -0.06, 0.06   # m

ap = add_args(argparse.ArgumentParser())
ap.add_argument("--lost-limit", type=float, default=None,
                help="mm off at homing that counts as skipped steps (default: measured)")
args = ap.parse_args()
bench = make_bench(args)
bench.start(theta=math.pi, x=0.0)
lost_limit = LOST_LIMIT
if bench.name == "real":
    print("The test moves the cart between -60 mm and +60 mm, so homing must leave it in "
          "the MIDDLE of the rail, with at least 75 mm of travel to the hard stop on each "
          "side (so that X_SOFT_LIMIT, 15 mm inside it, is at least 60 mm). If it does not, "
          "HOME_END_X in config.h does not match your rail: measure it first (section "
          "10.2.2 of the model verification guide).")
    if input("Is the cart in the middle of the rail now? [y/N] ").strip().lower() != "y":
        bench.mode("idle")
        raise SystemExit("Set HOME_END_X (section 10.2.2), upload, and run this again.")
    input("Let the pendulum hang still, then press Enter...")
    if args.lost_limit is not None:
        lost_limit = args.lost_limit / 1000
    else:
        print(f"Homing {HOMING_TRIES} times in a row, to see how well homing repeats...")
        errs = []
        for i in range(HOMING_TRIES):
            e = bench.lost_steps()
            if i > 0:                         # the first one only sets the zero
                errs.append(e)
                print(f"  homing {i + 1}: off by {e * 1000:+.1f} mm")
        spread = max(abs(e) for e in errs)
        lost_limit = max(LOST_LIMIT, 2 * spread + 0.001)
        print(f"Homing repeats to within {spread * 1000:.1f} mm, so a set counts as "
              f"skipped steps when it is off by more than {lost_limit * 1000:.1f} mm.")
        if spread > 0.005:
            raise SystemExit("Homing scatters by more than 5 mm: too much to find skipped "
                             "steps with. Make homing repeat better first (section 8.7 of "
                             "the build guide), or set --lost-limit by hand.")


def fast_moves(v, a):
    bench.set_accel(a)
    for _ in range(3):
        go_to(bench, X0)
        bench.set_accel(a)
        T = (X1 - X0) / v                     # with equal ramps, distance = v * T
        bench.run(T + 0.4, every=lambda t: bench.set_velocity(v if t < T else 0.0))
        bench.set_accel(5.0)                  # slow, gentle return
    bench.set_accel(STEP_ACCEL)


rows = []
for v in SPEEDS:
    for a in ACCELS:
        before = bench.lost_steps()
        bench.recenter()
        fast_moves(v, a)
        lost = bench.lost_steps() - (before if bench.name == "sim" else 0.0)
        ok = abs(lost) < lost_limit
        rows.append((v, a, round(lost * 1000, 2), int(ok)))
        print(f"top speed {v:.1f} m/s, acceleration {a:3d} m/s^2: "
              f"{'OK' if ok else 'SKIPPED STEPS'} (off by {lost * 1000:.1f} mm)")
        if not ok:
            break                             # harder accelerations will fail too
    if bench.name == "sim":
        bench.start(theta=math.pi, x=0.0)     # a fresh simulation for the next speed
bench.mode("idle")

path = f"logs/stall_{bench.name}.csv"
os.makedirs("logs", exist_ok=True)
with open(path, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["speed", "accel", "lost_mm", "ok"])
    w.writerows(rows)
print(f"saved {path}")
