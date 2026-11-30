"""
sim_vs_real.py: the same moves on the model and on the real cart-pole,
plotted together (student guide, Step 9).

    python sim_vs_real.py --port COM5      (or --port auto, or --port fake)

The cart starts at the center with the pendulum hanging still. It moves to
-50 mm, holds, moves to +50 mm, holds, and comes back to 0, holding 3 s after
each move so the swing it leaves behind can be seen. Every command is the
same in both runs. The script saves both runs to logs/ and plots the cart
position and the pendulum's swing (degrees from hanging) on top of each other.
"""
import argparse
import math
import matplotlib.pyplot as plt
from bench import SimBench, RealBench, save_csv
from cartpole import wrap_angle

MOVES = [(-0.05, 1.5, 3.0), (0.05, 2.0, 3.0), (0.0, 1.5, 3.0)]   # target m, move s, hold s
GAIN, SPEED = 4.0, 0.1            # same P controller as go_to(): v = 4 (target - x), capped


def run_moves(bench):
    bench.start(theta=math.pi, x=0.0)
    bench.mode("vel")
    rows = bench.run(1.0, every=lambda t: bench.set_velocity(0.0))
    for target, move_s, hold_s in MOVES:
        def drive(t, target=target):
            x = bench.state()["x"]
            bench.set_velocity(max(-SPEED, min(SPEED, GAIN * (target - x))))
        rows += bench.run(move_s, every=drive)
        rows += bench.run(hold_s, every=lambda t: bench.set_velocity(0.0))
    bench.mode("idle")
    t0 = rows[0]["t"]
    for r in rows:
        r["t"] -= t0
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--port", required=True, help="COM5, /dev/ttyUSB0, auto or fake")
    args = ap.parse_args()

    print("simulation run...")
    sim = run_moves(SimBench())
    save_csv(sim, "logs/sim_vs_real_sim.csv")

    print("real run: the cart will move +/-50 mm.")
    real_bench = RealBench(None if args.port == "auto" else args.port)
    real = run_moves(real_bench)
    real_bench.cp.close()
    save_csv(real, "logs/sim_vs_real_real.csv")

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    for rows, name, style in ((sim, "model", "-"), (real, "real", "-")):
        t = [r["t"] for r in rows]
        ax1.plot(t, [1000 * r["x"] for r in rows], style, label=name)
        ax2.plot(t, [math.degrees(wrap_angle(r["theta"] - math.pi)) for r in rows],
                 style, label=name)
    ax1.set_ylabel("cart x (mm)")
    ax2.set_ylabel("swing (deg from hanging)")
    ax2.set_xlabel("time (s)")
    for ax in (ax1, ax2):
        ax.grid(alpha=0.3)
        ax.legend()
    fig.suptitle("Same moves: the rough model versus the real cart-pole")
    fig.tight_layout()
    fig.savefig("logs/sim_vs_real.png", dpi=120)
    print("saved logs/sim_vs_real.png")
    plt.show()


if __name__ == "__main__":
    main()
