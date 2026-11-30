"""
test_velocity_step.py: section 10.3.3 of the model verification guide. The whole-system check.

The stepper drives the cart through speed steps while the pendulum hangs.
The cart's motion AND the pendulum swing it causes are logged.

  0 - 5.5 s   gentle steps (0.15 m/s): how the pendulum responds to the cart.
  5.5 - 11 s  hard steps (0.8 m/s, on the full STEP_ACCEL ramp): the same,
              harder, and a check that no steps are lost at full speed.

Run it on both, then compare:

    python test_velocity_step.py --sim
    python test_velocity_step.py --port COM5
    python compare_runs.py logs/velstep_real.csv logs/velstep_sim.csv

This is the whole-system step response test. The cart follows the steps in
both, so look at the swing: if it does not match, look at the pendulum
numbers (section 10.3.1). If the real cart ends up somewhere else than the
simulated one, it skipped steps: see 10.3.2.
"""
import argparse
import math
from bench import add_args, make_bench, save_csv, go_to

V_GENTLE = 0.15     # m/s
V_HARD = 0.8        # m/s, top speed

args = add_args(argparse.ArgumentParser()).parse_args()
bench = make_bench(args)
bench.start(theta=math.pi, x=-0.03)
go_to(bench, -0.03)
if bench.name == "real":
    input("Wait until the pendulum hangs still, then press Enter...")


STEPS = [(0.5, 0.9, V_GENTLE),         # (start, end, speed): 60 mm right
         (3.0, 3.4, -V_GENTLE),        # 60 mm back
         (6.0, 6.1, V_HARD),           # hard: about 80 mm right
         (8.5, 8.6, -V_HARD)]          # hard: back
sent = set()


def profile(t):
    """Each speed step is sent once, with its length: the ESP32 times it itself, to
    the control period, so PC and USB timing jitter cannot change how far the cart
    goes. Between steps, zero is resent (so the 2 s command timeout never trips),
    but not until a step has surely ended."""
    for i, (start, end, speed) in enumerate(STEPS):
        if t >= start and i not in sent:
            sent.add(i)
            bench.set_velocity(speed, ms=1000 * (end - start))
            return
        if start - 0.05 <= t < end + 0.1:
            return
    bench.set_velocity(0.0)


bench.mode("vel")
rows = bench.run(11.0, every=profile)
bench.mode("idle")
save_csv(rows, f"logs/velstep_{bench.name}.csv")
