"""
test_noise.py: how much the sensors jitter when nothing moves (sim-to-real
handout, "Sensor noise").

    python test_noise.py --port COM5
    python test_noise.py --sim

The cart holds still (the motor stays on) and the pendulum hangs still for
10 s. Nothing moves, so every change in the readings is noise:

  angle jitter   RMS and largest change of theta, in encoder steps (0.088 deg)
  speed noise    RMS of omega, the speed the firmware works out from theta
  hanging angle  how far "hanging" reads from +-pi. For information only: the
                 AS5600 is not perfectly linear, so hanging and upright need not
                 read exactly 180 deg apart. Balancing needs upright right:
                 check_shadow.py measures it, THETA_TRIM corrects it

The model's encoder is perfectly steady (ENCODER_NOISE = 0 in cartpole.py).
If the real angle jitters by more than about a third of a step RMS, put the
number this script prints into ENCODER_NOISE, so the simulation and training
see the same jitter, and retrain. Jitter of more than about 1.5 steps usually
means a magnet that is off center or too far from the AS5600.

Real cart-pole: home it, let the pendulum hang and wait until it is perfectly
still (touch it to stop it), then press Enter. Do not touch the table.
Writes logs/noise_real.csv or logs/noise_sim.csv.
"""
import argparse
import math
import numpy as np
from bench import add_args, make_bench, save_csv
from cartpole import ENCODER_COUNTS

STEP = 2 * math.pi / ENCODER_COUNTS
SECONDS = 10.0


def main():
    p = add_args(argparse.ArgumentParser(description=__doc__.split("\n")[1]))
    a = p.parse_args()
    bench = make_bench(a)
    bench.start(theta=math.pi, x=0.0)
    bench.mode("vel")
    bench.run(1.0, every=lambda t: bench.set_velocity(0.0))          # settle
    rows = bench.run(SECONDS, every=lambda t: bench.set_velocity(0.0))
    bench.mode("idle")
    save_csv(rows, f"logs/noise_{bench.name}.csv")

    th = np.unwrap([r["theta"] for r in rows])
    w = np.array([r["omega"] for r in rows])
    dev = (th - np.mean(th)) / STEP
    hang = math.degrees((np.mean(th) % (2 * math.pi)) - math.pi)     # 0 = exactly hanging
    rms = float(np.sqrt(np.mean(dev ** 2)))
    # Noise jumps from reading to reading; a swing changes smoothly. If the
    # reading-to-reading changes are small next to the spread, it is a swing.
    swinging = rms > 1.0 and np.std(np.diff(dev)) < 0.5 * np.std(dev)
    print(f"\n{bench.name}: {len(rows)} readings over {SECONDS:.0f} s, nothing moving")
    print(f"  angle jitter   RMS {rms:.2f} encoder steps, largest {np.max(np.abs(dev)):.1f} "
          f"steps ({math.degrees(np.max(np.abs(dev)) * STEP):.2f} deg)")
    print(f"  speed noise    RMS {np.sqrt(np.mean(w ** 2)):.3f} rad/s (omega, after the firmware's filter)")
    print(f"  hanging angle  {hang:+.2f} deg from +-180 (for information: balancing needs\n"
          f"                 upright right, not hanging. check_shadow.py measures upright;\n"
          f"                 THETA_TRIM corrects it. Redoing zero_pend moves both by the same\n"
          f"                 amount, so it can make upright worse)")
    if swinging:
        print("  -> the pendulum was still swinging, so this is not noise: let it hang until it is "
              "perfectly still (touch it gently to stop it) and run again")
    elif rms < 0.33:
        print("  -> steady: the model's ENCODER_NOISE = 0 is right")
    else:
        print(f"  -> set ENCODER_NOISE = {rms:.2f} in cartpole.py, then retrain the network")
        if rms > 1.5:
            print("     that is a lot: check that the magnet is centered over the AS5600 and 1-3 mm away")


if __name__ == "__main__":
    main()
