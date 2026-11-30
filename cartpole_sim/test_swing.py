"""
test_swing.py: section 10.3.1 of the model verification guide. Let the pendulum swing freely and log it.

The cart is held still by the motor, so the pendulum swings like a clock
pendulum. Its period tells you the pendulum's inertia, and the way the
swing dies away tells you the pivot friction.

    python test_swing.py --sim
    python test_swing.py --port COM5

Real cart-pole: before you start, the pendulum must hang perfectly still
and you must have sent zero_pend (see section 8.6 of the build guide). When
the script says so, lift the pendulum about 20 degrees to one side and let
go (do not push).
Writes logs/swing_sim.csv or logs/swing_real.csv. Then run fit_swing.py.
"""
import argparse
import math
from bench import add_args, make_bench, save_csv

args = add_args(argparse.ArgumentParser()).parse_args()
bench = make_bench(args)
bench.start(theta=math.pi - math.radians(20))      # sim: start 20 deg out
bench.mode("vel")
bench.set_velocity(0.0)
if bench.name == "real":
    print("Lift the pendulum ~20 degrees, hold it still... let go NOW.")
rows = bench.run(20.0, every=lambda t: bench.set_velocity(0.0))
bench.mode("idle")
save_csv(rows, f"logs/swing_{bench.name}.csv")
