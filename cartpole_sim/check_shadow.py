"""
check_shadow.py: does the network on the ESP32 compute exactly what the
network in Python computes, on REAL sensor data?

Record a run with the network in shadow mode (it computes, but does not
drive), for example while the PID balances:

    python run_real_controller.py --port COM5 --mode pid --shadow
    python check_shadow.py logs/pid_real_<time>.csv

For every telemetry row it rebuilds the observation the firmware used
(x, v, theta, omega, and the network's own previous output), runs the
exported network (policy_weights.npz) in Python and compares with the "nn"
column the ESP32 sent. It also plots the network's suggested acceleration
next to the acceleration the PID actually used (shadow.png).

It also measures the encoder's upright zero error. While the PID holds the
cart still, the pendulum is truly upright on average, so the average theta it
reads IS the zero error. A network trained for less zero error than this leans
all the time and walks the cart into the soft limit; fix it with THETA_TRIM in
config.h.

The network's suggestion does not have to match the PID's acceleration: they
are different controllers. What matters is that both push the same way at the
same time, and that the network's suggestion has no steady offset.
"""
import sys
import numpy as np
from bench import load_csv
from cartpole_env import load_policy_fn, A_MAX, THETA_OFFSET

if len(sys.argv) < 2:
    raise SystemExit(__doc__)
d = load_csv(sys.argv[1])
n = np.array(d["n"])
nn = np.array(d.get("nn", [float("nan")] * len(n)), dtype=float)
ix = np.array([v if isinstance(v, float) else float("nan")
               for v in d.get("ix", [float("nan")] * len(n))], dtype=float)
try:
    policy = load_policy_fn()
except FileNotFoundError:
    policy = None
if policy is None:
    print("no policy_weights.npz here, so the network check is skipped (copy it from\n"
          "instructor/trained_example/, or run export_policy.py); the zero error follows")
elif not np.isfinite(nn).any():
    print("no network suggestions in this log (run with --shadow), so the network check is\n"
          "skipped; the zero error follows")
else:
    diffs, used = [], 0
    for k in range(1, len(n)):
        if n[k] != n[k - 1] + 1 or not np.isfinite(nn[k - 1]) or not np.isfinite(nn[k]):
            continue                   # a lost packet breaks the previous-action chain
        obs = [d["x"][k], d["v"][k], d["theta"][k], d["omega"][k], nn[k - 1]]
        if getattr(policy, "n_obs", 5) > 5:       # int_x, as the firmware reported it
            if not np.isfinite(ix[k]):
                continue
            obs.append(ix[k])
        diffs.append(abs(policy(obs) - nn[k]))
        used += 1
    diffs = np.array(diffs)
    print(f"{used} rows checked (telemetry must be streamed at 200 Hz)")
    print(f"largest difference {diffs.max():.2e}, typical {np.median(diffs):.2e}   "
          f"{'PASS' if diffs.max() < 1e-3 else 'FAIL: see section 13.7 of the RL deploy guide'}")
    if diffs.max() >= 1e-3 and np.median(diffs) < 0.05:
        from nn_inputs import weights_id
        print(f"  small but steady differences usually mean a different network is on the board:\n"
              f"  this policy_weights.npz is {weights_id('policy_weights.npz')}; the board reports its\n"
              f"  network at startup and as nn_id in cp.status()")

# ---- the upright zero error, and how the suggestion compares with the PID
t = np.array(d["t"]); th = np.array(d["theta"], dtype=float)
a_pid = np.array(d["a_cmd"], dtype=float)
armed = np.array([str(m).strip().lower() == "pid" for m in d["mode"]]) & \
        np.array([str(a).strip() in ("True", "1", "1.0") for a in d["armed"]])
idx = np.flatnonzero(armed)
if len(idx) > 400:
    use = idx[(t[idx] - t[idx[0]]) > 2.0]          # skip the first 2 s after arming
    zero = float(np.mean(th[use]))
    print(f"\nupright zero error: {np.degrees(zero):+.2f} deg ({zero:+.4f} rad), "
          f"from {len(use) / 200:.0f} s of PID balancing")
    if abs(zero) > THETA_OFFSET:
        print(f"  LARGER than the {np.degrees(THETA_OFFSET):.1f} deg the network is trained for: it "
              f"will lean and drift.\n  Add {zero:+.4f} to THETA_TRIM in config.h (with THETA_TRIM 0: "
              f"#define THETA_TRIM {zero:.4f}f),\n  upload, and run this again: it should read near 0.")
    else:
        print(f"  within the {np.degrees(THETA_OFFSET):.1f} deg the network is trained for")
    use = use[np.isfinite(nn[use])]
    if len(use) < 200:
        use = None
if len(idx) > 400 and use is not None:
    s_nn, s_pid = nn[use] * A_MAX, a_pid[use]
    corr = float(np.corrcoef(s_nn, s_pid)[0, 1])
    print(f"network vs PID: correlation {corr:.2f} (1 = same shape), steady offset "
          f"{np.mean(s_nn) - np.mean(s_pid):+.2f} m/s^2, network RMS {np.sqrt(np.mean(s_nn**2)):.2f} "
          f"vs PID RMS {np.sqrt(np.mean(s_pid**2)):.2f} m/s^2")
    if corr < 0.5:
        print("  low correlation: the network reacts differently to what the PID sees. If the\n"
              "  export check above passed, the network was trained on states unlike these: see\n"
              "  'Balances in the simulation, fails on the real one' in the RL troubleshooting handout.")
elif len(idx) <= 400:
    print("\nnot enough armed PID rows to measure the zero error (record at least 4 s)")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(8, 3.2))
ax.plot(t, np.array(d["a_cmd"], dtype=float), color="#2a78d6", lw=1.2, label="PID acceleration (driving)")
ax.plot(t, nn * A_MAX, color="#eb6834", lw=1.2, label="network's suggestion (shadow)")
ax.set_xlabel("time (s)"); ax.set_ylabel("acceleration (m/s²)")
ax.grid(alpha=0.3); ax.legend(); fig.tight_layout(); fig.savefig("shadow.png", dpi=120)
print("saved shadow.png")
