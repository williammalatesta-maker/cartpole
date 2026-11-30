"""
compare_runs.py: plot a real log and a simulated log of the same test on
top of each other, and put a number on how different they are.

    python compare_runs.py logs/velstep_real.csv logs/velstep_sim.csv

Saves compare.png (x, v and the pendulum angle) and prints the RMS
difference of each over the run.

It measures two delays. First, inside each run, how long the steps (v, counted
from the step generator) take to follow the speed command (v_cmd). The firmware
logs both, so USB timing does not enter. If the real cart-pole takes longer
than the model, the difference goes into COMMAND_DELAY in cartpole.py.

Then it finds the time shift that lines the two runs up best. First on the
cart (x): on the real one, commands travel over USB, so its moves start a few
ms later; that says nothing about the model. Then on the pendulum, with the
cart already lined up: if the real swing still lags the simulated one, the
real cart-pole has delay the model does not, and the number printed is how
much (sim-to-real handout, "Delay").
"""
import sys
import math
import numpy as np
from bench import load_csv

if len(sys.argv) < 3:
    raise SystemExit(__doc__)
real, sim = load_csv(sys.argv[1]), load_csv(sys.argv[2])


def swing(d):
    """Pendulum angle measured from hanging, in degrees."""
    return np.degrees([(th % (2 * math.pi)) - math.pi for th in d["theta"]])


t = np.array(sim["t"])
# x is plotted as the distance moved since the start: the two runs start a millimeter
# or two apart (go_to stops within 2 mm of its target), and that is not what this
# test is about.
rows = [("x moved (mm)", lambda d: (np.array(d["x"]) - d["x"][0]) * 1000),
        ("v (m/s)", lambda d: np.array(d["v"])),
        ("swing (deg)", swing)]

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 6.5))
for a, (name, get) in zip(ax, rows):
    yr = np.interp(t, real["t"], get(real))         # put real on the sim's time grid
    ys = get(sim)
    a.plot(t, yr, color="#2a78d6", lw=1.3, label="real")
    a.plot(t, ys, color="#eb6834", lw=1.3, ls="--", label="sim")
    a.set_ylabel(name); a.grid(alpha=0.3)
    rms = math.sqrt(np.mean((yr - ys) ** 2))
    size = np.max(np.abs(yr)) or 1.0
    print(f"{name:12s} RMS difference {rms:.4g}   ({100 * rms / size:.0f}% of the largest value)")
ax[0].legend(); ax[-1].set_xlabel("time (s)")


def best_shift(get, base=0.0):
    """The shift (s) of the real run that makes it match the sim best."""
    ys = get(sim)
    best = (None, 0.0)
    for sh in np.arange(-0.100, 0.1005, 0.001):
        yr = np.interp(t + base + sh, real["t"], get(real))
        e = math.sqrt(np.mean((yr - ys) ** 2))
        if best[0] is None or e < best[0]:
            best = (e, base + sh)
    return best[1], best[0]


def command_lag(d):
    """How late v follows v_cmd within one run (s)."""
    tt, v, vc = np.array(d["t"]), np.array(d["v"]), np.array(d["v_cmd"])
    if np.ptp(vc) == 0:
        return None
    errs = [(math.sqrt(np.mean((v - np.interp(tt - L, tt, vc)) ** 2)), L)
            for L in np.arange(0.0, 0.1005, 0.001)]
    return min(errs)[1]


lr, ls = command_lag(real), command_lag(sim)
if lr is not None and ls is not None:
    extra = lr - ls
    print(f"\nsteps follow the speed command after: real {lr * 1000:.0f} ms, sim {ls * 1000:.0f} ms "
          f"(the ramp takes part of it in both)")
    if extra >= 0.004:
        print(f"  the real one is {extra * 1000:.0f} ms slower: set COMMAND_DELAY = "
              f"{max(1, round(extra / 0.005))} in cartpole.py")
sx, _ = best_shift(rows[0][1])
sw, ew = best_shift(swing, sx)
print(f"time shift that lines up the cart:      {sx * 1000:+.0f} ms (command timing over USB; ignore)")
print(f"time shift that lines up the pendulum: {sw * 1000:+.0f} ms, so the pendulum lags by a further "
      f"{(sw - sx) * 1000:+.0f} ms (RMS difference then {ew:.3g} deg)")
if abs(sw - sx) >= 0.008:
    print("  more than one 5 ms control period: the real pendulum answers later than the model's;"
          " measure it properly with test_frequency.py (sim-to-real handout, 'Delay')")
fig.tight_layout(); fig.savefig("compare.png", dpi=120)
print("saved compare.png")
