"""
fit_frequency.py: compare how the real and the simulated pendulum answer the
cart's shaking in test_frequency.py (sim-to-real handout, "Frequency test").

    python fit_frequency.py logs/freq_real.csv logs/freq_sim.csv
    python fit_frequency.py logs/freq_real.csv logs/freq_sim.csv --scene other_scene.xml

Use the same --scene as test_frequency.py: the frequencies come from that
model's natural frequency, so all three runs must use the same model.

For each frequency it measures, in both logs:
  gain   how many degrees the pendulum swings per millimeter of cart motion
  phase  how far the swing is behind (or ahead of) the cart, in degrees

and prints real / sim side by side. A frequency counts as matching when the
gains agree within 15% and the phases within 10 degrees. The pattern of the
misses points at the part of the model to fix:

  every gain off by about the same factor   pulley radius (cart travel) or the
                                            pendulum's length and mass
  misses only next to fn (0.75 and 1.3 fn)  the natural frequency: redo the
                                            free swing test (section 10.3.1)
  phase lag that grows with frequency       delay between the steps and the
                                            angle reading: SENSOR_DELAY
Saves frequency.png (gain and phase against frequency).
"""
import math
import sys
import numpy as np
from bench import load_csv
from test_frequency import natural_frequency, schedule, SETTLE_CYCLES

GAIN_TOL, PHASE_TOL = 0.15, 10.0


def answer(d, sched):
    """Complex gain (deg per mm) of the swing relative to the cart, per frequency."""
    t = np.array(d["t"])
    x = np.array(d["x"]) * 1000.0
    phi = np.degrees(np.unwrap(d["theta"]))
    phi = phi - 180.0 * np.round(np.median(phi) / 180.0)          # degrees from hanging
    out = []
    for f, _, t0, t1 in sched:
        w = 2 * math.pi * f
        a0 = t0 + SETTLE_CYCLES / f
        n_cyc = math.floor((t1 - a0) * f)
        sel = (t >= a0) & (t < a0 + n_cyc / f)
        ts = t[sel] - a0
        best = None
        for wn in np.linspace(0.6, 1.6, 51) * fn_model * 2 * math.pi:   # leftover free swing
            if abs(wn - w) < 0.15 * w:
                continue
            cols = [np.cos(w * ts), np.sin(w * ts), np.ones_like(ts), ts,
                    np.cos(wn * ts), np.sin(wn * ts)]
            A = np.stack(cols, 1)
            cx = np.linalg.lstsq(A, x[sel], rcond=None)[0]
            cp, res = np.linalg.lstsq(A, phi[sel], rcond=None)[:2]
            r = res[0] if len(res) else np.sum((A @ cp - phi[sel]) ** 2)
            if best is None or r < best[0]:
                best = (r, cx, cp)
        _, cx, cp = best
        X = cx[0] - 1j * cx[1]                                     # phasors
        P = cp[0] - 1j * cp[1]
        out.append(P / X)
    return np.array(out)


SCENE = "scene.xml"
if "--scene" in sys.argv:
    i = sys.argv.index("--scene")
    SCENE = sys.argv[i + 1]
    del sys.argv[i:i + 2]
if len(sys.argv) < 3:
    raise SystemExit(__doc__)
fn_model = natural_frequency(SCENE)
sched, _ = schedule(fn_model)
freqs = np.array([s[0] for s in sched])
real, sim = answer(load_csv(sys.argv[1]), sched), answer(load_csv(sys.argv[2]), sched)
print(f"model's fn = {fn_model:.3f} Hz\n")
print(f"{'f (Hz)':>7} {'f/fn':>5} | {'gain real':>9} {'sim':>6} {'ratio':>6} | "
      f"{'phase real':>10} {'sim':>6} {'diff':>6} | match")
ratio = np.abs(real) / np.abs(sim)
dphase = np.degrees(np.angle(real / sim))
ok = (np.abs(ratio - 1) < GAIN_TOL) & (np.abs(dphase) < PHASE_TOL)
for i, f in enumerate(freqs):
    print(f"{f:7.2f} {f / fn_model:5.2f} | {abs(real[i]):9.3f} {abs(sim[i]):6.3f} {ratio[i]:6.2f} | "
          f"{np.degrees(np.angle(real[i])):10.0f} {np.degrees(np.angle(sim[i])):6.0f} "
          f"{dphase[i]:+6.1f} | {'yes' if ok[i] else 'NO'}")
print("  (gain in degrees of swing per mm of cart motion; phase of the swing relative to the cart)")

near = (freqs / fn_model > 1.0) & (freqs / fn_model < 1.7)     # just above fn: most sensitive to fn
far = freqs / fn_model >= 1.9
low = freqs < fn_model
fn_off = bool(np.any(np.abs(dphase[near]) >= PHASE_TOL))
delay = -np.mean(np.radians(dphase[far]) / (2 * math.pi * freqs[far]))
print(f"\n{ok.sum()} of {len(ok)} frequencies match (gain within {GAIN_TOL:.0%}, phase within {PHASE_TOL:.0f} deg)")
if fn_off:
    print("delay: not measured, because the natural frequency does not match yet (fix that first)")
else:
    print(f"delay the model lacks, from the phase at 2 fn and above: {delay * 1000:+.0f} ms"
          + ("  (one control period or less: fine)" if abs(delay) <= 0.005 else ""))
if not ok.all() or fn_off:
    print("what to look at, in this order:")
    if np.std(ratio) < 0.08 and abs(np.mean(ratio) - 1) >= GAIN_TOL:
        print(f"  * every gain is off by about x{np.mean(ratio):.2f}: check PULLEY_RADIUS (does "
              "'move 100' really move the cart 100 mm?)")
    if fn_off:
        print("  * the natural frequency differs: the pendulum's length, masses or inertia "
              "(sections 10.2.4-10.2.6 and the free swing test, 10.3.1)")
    elif np.any(np.abs(ratio[low] - 1) >= GAIN_TOL):
        print("  * the gains below fn differ: the pendulum's mass and where it sits "
              "(sections 10.2.4-10.2.5)")
    if not fn_off and delay > 0.008:
        print(f"  * the real swing lags more and more at higher frequencies: set SENSOR_DELAY = "
              f"{max(1, round(delay / 0.005))} in cartpole.py ({delay * 1000:.0f} ms / 5 ms), run "
              "test_frequency.py --sim again, and retrain")
    if not fn_off and np.any(np.abs(ratio[far] - 1) >= GAIN_TOL):
        print("  * the gains at high frequency differ: the belt (actuator kp, kv) or the cart's "
              "mass and armature (sections 10.2.3 and 10.2.7)")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(7, 5.5))
for h, lab, sty in [(real, "real", "o-"), (sim, "sim", "s--")]:
    a1.semilogy(freqs, np.abs(h), sty, label=lab)
    a2.plot(freqs, np.degrees(np.angle(h)), sty, label=lab)
for a in (a1, a2):
    a.axvline(fn_model, color="0.6", lw=0.8, ls=":")
    a.grid(alpha=0.3, which="both")
a1.set_ylabel("swing per cart motion (deg/mm)"); a1.legend()
a2.set_ylabel("phase (deg)"); a2.set_xlabel("frequency (Hz); dotted: fn of the model")
fig.tight_layout(); fig.savefig("frequency.png", dpi=120)
print("saved frequency.png")
