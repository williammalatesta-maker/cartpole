"""
fit_swing.py: work out the pendulum's inertia and pivot friction from a
swing log made by test_swing.py.

    python fit_swing.py logs/swing_real.csv --mass 0.040 --lcg 0.150
    python fit_swing.py logs/swing_real.csv logs/swing_sim.csv --mass 0.040 --lcg 0.150

--mass   pendulum mass in kg        (section 10.2.4 of the model verification guide)
--lcg    pivot to center of mass, m (section 10.2.5 of the model verification guide)

It prints:
  * the small-swing period T0 and the equivalent length l_e = g T0^2 / (4 pi^2)
  * the inertia about the pivot, I = m g l_cg T0^2 / (4 pi^2)
  * how much the swing shrinks each cycle, split into a part that scales
    with the swing (viscous: joint damping) and a constant part (dry
    friction: joint frictionloss)
and, with two files, plots them on top of each other (swing_compare.png).
"""
import argparse
import math
import numpy as np
from bench import load_csv

G = 9.81
MAX_DEG = 30          # largest swing used (degrees)


def analyze(path, mass, lcg, quiet=False):
    d = load_csv(path)
    t = np.array(d["t"])
    phi = np.array([(th % (2 * math.pi)) - math.pi for th in d["theta"]])  # 0 = hanging
    # Where does it hang? The last seconds of a long log are nearly at rest. A
    # pendulum zero that is off by a degree or two shifts every swing; take it out.
    rest = phi[t > t[-1] - 3.0]
    offset = float(rest.max() + rest.min()) / 2 if len(rest) else 0.0
    phi = phi - offset
    # peaks: local maxima of |phi| at each half swing, found between zero crossings
    zc = np.where(np.diff(np.sign(phi)) != 0)[0]
    peaks_t, peaks_a = [], []
    for a, b in zip(zc[:-1], zc[1:]):
        k = a + np.argmax(np.abs(phi[a:b + 1]))
        peaks_t.append(t[k]); peaks_a.append(abs(phi[k]))
    peaks_t, peaks_a = np.array(peaks_t), np.array(peaks_a)
    # Swings from 1.5 to 30 degrees. Bigger swings take a little longer, which is
    # corrected below swing by swing; small ones are lost in friction and encoder steps.
    use = (peaks_a < math.radians(MAX_DEG)) & (peaks_a > math.radians(1.5))
    if use.sum() < 6:
        dt = np.median(np.diff(t)) if len(t) > 1 else float("nan")
        big = math.degrees(np.max(np.abs(phi))) if len(phi) else 0.0
        print(f"{path}: not enough clean swings between 1.5 and {MAX_DEG} degrees")
        print(f"  log: {len(t)} rows over {t[-1] - t[0] if len(t) else 0:.1f} s "
              f"({1 / dt if dt > 0 else 0:.0f} rows/s); largest swing {big:.1f} deg; "
              f"{len(peaks_a)} half swings found, {int(use.sum())} of them between 1.5 and {MAX_DEG} deg")
        if len(peaks_a):
            print("  half-swing sizes (deg):", " ".join(f"{math.degrees(v):.1f}" for v in peaks_a[:30]))
        print("  Look for: a log that is nearly empty or slow (streaming, port), a largest swing "
              "under 15 deg\n  (lift it about 20 deg), swings that die out within a few cycles "
              "(pivot rubbing, encoder cable\n  dragging), or the cart moving (it must hold still).")
        raise SystemExit(1)
    # Period from the zero crossings, interpolated between samples (far more
    # precise than the peaks): a full swing lasts from crossing k to crossing
    # k + 2. Each is corrected for its size, T = T0 (1 + A^2/16 + 11 A^4/3072).
    # Swings under 3 degrees are left out: there friction and encoder steps
    # bend the timing.
    tc = t[zc] + (t[zc + 1] - t[zc]) * phi[zc] / (phi[zc] - phi[zc + 1])
    full = tc[2:] - tc[:-2]
    A = (peaks_a[:-1] + peaks_a[1:]) / 2
    ok = (A > math.radians(3)) & (A < math.radians(MAX_DEG))
    if ok.sum() < 3:
        ok = A > math.radians(1.5)
    halfs = full[ok]
    T0 = float(np.median(full[ok] / (1 + A[ok] ** 2 / 16 + 11 * A[ok] ** 4 / 3072)))
    l_e = G * T0 ** 2 / (4 * math.pi ** 2)
    w0 = 2 * math.pi / T0
    # decay: drop per FULL cycle vs amplitude:  dA = c1*A + c2
    a_full = peaks_a[use][::2]
    dA = a_full[:-1] - a_full[1:]
    c1, c2 = np.polyfit(a_full[:-1], dA, 1)
    c1, c2 = max(c1, 0.0), max(c2, 0.0)
    out = {"T0": T0, "l_e": l_e, "c1": c1, "c2": c2, "t": t, "phi": phi}
    if mass and lcg:
        I = mass * G * lcg * T0 ** 2 / (4 * math.pi ** 2)
        zeta = c1 / (2 * math.pi)
        out.update(I=I, damping=2 * zeta * w0 * I, frictionloss=c2 * mass * G * lcg / 4)
    if not quiet:
        print(f"\n{path}")
        print(f"  small-swing period T0      {T0:.4f} s   ({len(halfs)} full swings used)")
        print(f"  equivalent length l_e      {l_e * 1000:.1f} mm")
        print(f"  swing lost per cycle       {math.degrees(c2):.3f} deg + {100 * c1:.2f}% of the swing")
        if abs(offset) > math.radians(0.5):
            print(f"  note: it hangs at {math.degrees(offset):+.1f} deg, not 0: the pendulum zero is off."
                  "\n        Corrected here; send zero_pend with it hanging still before other tests.")
        if "I" in out:
            I_cg = out["I"] - mass * lcg ** 2
            print(f"  inertia about the pivot    {out['I']:.4e} kg m^2"
                  f"   (about the CG: {I_cg:.4e})")
            print(f"  -> cartpole.xml pend_hinge damping      = {out['damping']:.2e}")
            print(f"  -> cartpole.xml pend_hinge frictionloss = {out['frictionloss']:.2e}")
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("files", nargs="+")
    p.add_argument("--mass", type=float)
    p.add_argument("--lcg", type=float)
    a = p.parse_args()
    res = [analyze(f, a.mass, a.lcg) for f in a.files]
    if len(res) > 1:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 3.5))
        for f, r in zip(a.files, res):
            ax.plot(r["t"], np.degrees(r["phi"]), label=f, lw=1)
        ax.set_xlabel("time (s)"); ax.set_ylabel("swing angle (deg)")
        ax.grid(alpha=0.3); ax.legend(); fig.tight_layout()
        fig.savefig("swing_compare.png", dpi=120)
        r0, r1 = res[0], res[1]
        print(f"\nperiod difference {100 * (r1['T0'] / r0['T0'] - 1):+.2f}%  "
              f"(within 1% is good)")
        print("saved swing_compare.png")
