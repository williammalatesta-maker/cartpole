"""
compare_controllers.py: put the PID and the network through the same test and
compare them with the same numbers (section 13.9 of cartpole_rl_deploy_guide.pdf).

    python compare_controllers.py --sim                  both, in the simulation
    python compare_controllers.py --port COM5            both, on the real cart-pole
    python compare_controllers.py --port fake            both, on fake_cartpole.py --upright
                                                         (tests the script without hardware)
    python compare_controllers.py --sim --only pid       one of them
    python compare_controllers.py --report logs/compare_sim_*.json logs/compare_real_*.json

The test, the same for both controllers and for the simulation and the real one:
  1. Quiet hold: 1 s to settle, then 5 s of standing still.
  2. Kick ladder: every 3 s the firmware adds a kick to the cart's acceleration
     ({"cmd":"kick"}): 100 ms at 2, 4, 6, ... 14 m/s^2, three kicks per size
     (right, left, right). The ladder stops at the first kick it does not survive:
     the pendulum falls past 29 degrees, or the cart reaches the soft limit.

It prints, per controller:
  quiet hold   RMS lean (deg), RMS |x| (mm), RMS acceleration (m/s^2), RMS jerk
               (m/s^3: how busy the command is), and a score that adds them up
               (lean / 1 deg, x / 10 mm and acceleration / 1 m/s^2, squared and
               averaged; lower is better)
  kicks        kick margin: the largest kick it survived every time; and for each
               size how many it survived, the time to recover (lean back under
               0.5 deg) and the largest lean and cart excursion

Limits: how often the acceleration and the speed command were at their
maximum, how much of the track the run used, the quiet lean in encoder steps
(near 1-2 steps the sensor, not the controller, sets how still it stands),
and what ended the ladder. With --report on a sim and a real run, it also
prints real / sim for the main numbers: how well the model predicted each
controller (sim-to-real handout).

It saves logs/compare_<sim|real|fake>_<time>.json (the numbers, for --report),
one CSV log per controller, and compare_controllers.png.

--pid FILE     the pid_balance.py to use in --sim (default: yours, in this folder)
--policy FILE  the exported network for --sim (default: policy_weights.npz)
--gains        PID gains for this run, e.g. --gains kp=54 kd=6.5 (sim and real)
"""
import argparse
import glob
import importlib.util
import json
import math
import os
import time
import numpy as np

QUIET_S, SETTLE_S, GAP_S, KICK_MS = 5.0, 1.0, 3.0, 100
LADDER = [2, 4, 6, 8, 10, 12, 14]          # m/s^2
PER_SIZE = 3
SIGNS = [+1, -1, +1]
RECOVER_DEG, RECOVER_HOLD_S = 0.5, 0.3
ARM_ANGLE, FALL_ANGLE, V_MAX = 0.05, 0.50, 0.8   # as in the firmware
A_LIMIT = 15.0                             # m/s^2, the firmware's A_MAX and NN_A_MAX
ENCODER_STEP_DEG = 360 / 4096              # one AS5600 step


def soft_limit_mm():
    from cartpole import X_SOFT_LIMIT
    return X_SOFT_LIMIT * 1000


def schedule():
    """Kick times after arming (s), sizes (m/s^2, signed)."""
    out, t = [], SETTLE_S + QUIET_S + 1.0
    for size in LADDER:
        for i in range(PER_SIZE):
            out.append((t, SIGNS[i % len(SIGNS)] * size))
            t += GAP_S
    return out, t


# ------------------------------------------------------------ simulation
def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run_sim(ctrl, pid_file, policy_file, gains):
    """The firmware's pid/nn modes and its kick, in the simulation (faster than
    real time). Returns telemetry rows like the real one sends."""
    from cartpole import CartPole, X_SOFT_LIMIT
    from cartpole_env import A_MAX as NN_A_MAX, load_policy_fn
    cp = CartPole()
    cp.reset(theta=0.02)                 # the "hand" has lifted it close to upright
    dt = cp.dt
    pid = policy = None
    if ctrl == "pid":
        pid = load_module(pid_file, "pid_under_test").BalancePID(dt, **gains)
        pid.reset(0.0)
    else:
        policy = load_policy_fn(policy_file)
        from nn_inputs import NetInputs
        net_in = NetInputs(getattr(policy, "n_obs", 5))
    kicks, t_end = schedule()
    s, v_cmd, a_prev, rows = cp.state, 0.0, 0.0, []
    k_i, kick_a, kick_ticks, armed = 0, 0.0, 0, True
    n = 0
    while cp.time < t_end + GAP_S:
        if k_i < len(kicks) and cp.time >= kicks[k_i][0] - 1e-9:
            kick_a, kick_ticks = kicks[k_i][1], round(KICK_MS / 1000 / dt)
            k_i += 1
        if ctrl == "pid":
            v_cmd = pid.step(s); a = pid.a
        else:
            out = policy(net_in(s["x"], s["v"], s["theta"], s["omega"], a_prev)); a_prev = out
            a = out * NN_A_MAX
            v_cmd = float(np.clip(v_cmd + a * dt, -V_MAX, V_MAX))
        k_now = 0.0
        if kick_ticks > 0:
            kick_ticks -= 1
            k_now = kick_a
            v_cmd = float(np.clip(v_cmd + kick_a * dt, -V_MAX, V_MAX))
            if pid is not None:
                pid.v_cmd = v_cmd
        cp.set_velocity(v_cmd)
        s = cp.step()
        if abs(s["theta"]) > FALL_ANGLE or abs(s["x"]) > X_SOFT_LIMIT:
            armed = False
        row = {"n": n, "t": s["t"], "x": s["x"], "v": s["v"], "th": s["theta"], "w": s["omega"],
               "vc": v_cmd, "a": a, "m": ctrl, "arm": armed}
        if k_now:
            row["k"] = k_now
        rows.append(row); n += 1
        if not armed:
            for _ in range(20):          # the idle cart after a fault, like the real log
                rows.append(dict(row, n=n, t=row["t"] + 0.005 * (_ + 1), a=0.0, arm=False)); n += 1
            break
    return rows


# ------------------------------------------------------------ real cart-pole
def run_real(cp, ctrl):
    kicks, t_end = schedule()
    cp.mode(ctrl)
    print(f"\n[{ctrl}] Lift the pendulum SLOWLY toward upright. The controller takes over within 3 degrees.")
    while not cp.read().get("armed"):
        time.sleep(0.01)
    print(f"[{ctrl}] ARMED: let go gently. {SETTLE_S + QUIET_S:.0f} s of quiet hold, then the kicks"
          " (keep a hand ready: the last one makes it fall).")
    with cp._lock:
        cp.rows = []
        cp.recording = True
    t0, k_i, lost = time.time(), 0, None
    while time.time() - t0 < t_end + GAP_S:
        t = time.time() - t0
        if k_i < len(kicks) and t >= kicks[k_i][0]:
            cp.kick(kicks[k_i][1], KICK_MS)
            print(f"[{ctrl}]   kick {kicks[k_i][1]:+.0f} m/s^2")
            k_i += 1
        if not cp.read().get("armed"):
            lost = lost or time.time()
            if time.time() - lost > 0.3:
                break
        time.sleep(0.005)
    with cp._lock:
        cp.recording = False
        rows = list(cp.rows)
    cp.mode("idle")
    return rows


# ------------------------------------------------------------ the numbers
def analyze(rows, ctrl):
    rows = [r for r in rows if "th" in r]
    arm = [i for i, r in enumerate(rows) if r.get("arm")]
    if not arm:
        return {"controller": ctrl, "error": "never armed"}
    rows = rows[arm[0]:]
    t = np.array([r["t"] for r in rows]) - rows[0]["t"]
    th = np.degrees([r["th"] for r in rows])
    x = np.array([r["x"] for r in rows]) * 1000
    a = np.array([r.get("a", 0.0) for r in rows])
    k = np.array([r.get("k", 0.0) for r in rows])
    up = np.array([bool(r.get("arm")) for r in rows])
    res = {"controller": ctrl}

    q = (t >= SETTLE_S) & (t < SETTLE_S + QUIET_S) & up
    if t[up][-1] < SETTLE_S + QUIET_S - 0.05:
        res["quiet"] = None
        res["fell_at"] = float(t[up][-1])
    else:
        jerk = np.diff(a[q]) / np.diff(t[q])
        res["quiet"] = {
            "rms_lean_deg": float(np.sqrt(np.mean(th[q] ** 2))),
            "rms_x_mm": float(np.sqrt(np.mean(x[q] ** 2))),
            "rms_a": float(np.sqrt(np.mean(a[q] ** 2))),
            "rms_jerk": float(np.sqrt(np.mean(jerk ** 2))),
            "score": float(np.mean((th[q] / 1.0) ** 2 + (x[q] / 10.0) ** 2 + (a[q] / 1.0) ** 2)),
        }

    onsets = [i for i in range(len(k)) if k[i] != 0 and (i == 0 or k[i - 1] == 0)]
    kicks = []
    for j, i0 in enumerate(onsets):
        i1 = onsets[j + 1] if j + 1 < len(onsets) else len(t)
        seg = slice(i0, i1)
        ts, ths, ups = t[seg] - t[i0], th[seg], up[seg]
        survived = bool(ups.all() and (j + 1 < len(onsets) or ts[-1] > GAP_S - 0.3))
        rec = None
        if survived:
            ok = np.abs(ths) < RECOVER_DEG
            for m in range(len(ts)):
                if ts[m] < KICK_MS / 1000:
                    continue
                hold = (ts >= ts[m]) & (ts <= ts[m] + RECOVER_HOLD_S)
                if ok[hold].all() and ts[-1] >= ts[m] + RECOVER_HOLD_S:
                    rec = float(ts[m]); break
        fail = None
        if not survived:
            last = np.nonzero(ups)[0]
            xl = abs(x[seg][last[-1]]) if len(last) else abs(x[i0])
            fail = "rail" if xl > 0.9 * soft_limit_mm() else "fell"
        kicks.append({"size": float(abs(k[i0])), "sign": int(np.sign(k[i0])), "survived": survived,
                      "fail": fail,
                      "recover_s": rec, "peak_lean_deg": float(np.max(np.abs(ths))),
                      "peak_x_mm": float(np.max(np.abs(x[seg])))})
    res["kicks"] = kicks
    vc = np.array([r.get("vc", 0.0) for r in rows])
    kick_time = (t >= SETTLE_S + QUIET_S) & up
    res["limits"] = {
        "a_sat_pct": float(100 * np.mean(np.abs(a[up]) >= 0.95 * A_LIMIT)),
        "a_sat_kicks_pct": float(100 * np.mean(np.abs(a[kick_time]) >= 0.95 * A_LIMIT)) if kick_time.any() else 0.0,
        "v_sat_pct": float(100 * np.mean(np.abs(vc[up]) >= 0.95 * V_MAX)),
        "track_pct": float(100 * np.max(np.abs(x[up])) / soft_limit_mm()),
        "quiet_steps": (res["quiet"]["rms_lean_deg"] / ENCODER_STEP_DEG) if res.get("quiet") else None,
        "ended_by": next((kk["fail"] for kk in kicks if not kk["survived"]), None),
    }
    margin = 0.0
    for size in LADDER:
        ks = [kk for kk in kicks if kk["size"] == size]
        if len(ks) == PER_SIZE and all(kk["survived"] for kk in ks):
            margin = float(size)
        else:
            break
    res["kick_margin"] = margin
    res["t"], res["th"] = t.tolist(), th.tolist()     # for the plot
    return res


def what_limits(r):
    """One line: which practical limit this run ran into."""
    lim = r.get("limits")
    if not lim:
        return "no limits recorded (older log)"
    out = []
    if lim["ended_by"] == "rail" or lim["track_pct"] >= 90:
        out.append("the track (the largest kick reached the soft limit)")
    elif lim["ended_by"] == "fell":
        out.append("the pendulum fell first: acceleration or the controller itself")
    if lim["a_sat_kicks_pct"] >= 5:
        out.append(f"acceleration at its maximum {lim['a_sat_kicks_pct']:.0f}% of the kick time")
    if lim["v_sat_pct"] >= 1:
        out.append("speed command at V_MAX")
    if lim["quiet_steps"] is not None and lim["quiet_steps"] <= 2.0:
        out.append(f"standing still: within {lim['quiet_steps']:.1f} encoder steps, the sensor's limit")
    return "; ".join(out) if out else "no hardware limit reached"


def sim_to_real(results):
    """real / sim for each controller that has both."""
    pairs = {}
    for r in results:
        where = "sim" if "sim" in r["label"] else ("real" if "real" in r["label"] else None)
        if where:
            pairs.setdefault(r["controller"], {})[where] = r
    shown = False
    for ctrl, p in pairs.items():
        if "sim" not in p or "real" not in p:
            continue
        if not shown:
            print("\n=== sim-to-real: real / sim (1.0 = the model predicted it exactly) ===")
            shown = True
        s, r = p["sim"], p["real"]
        def ratio(get):
            try:
                a, b = get(r), get(s)
                return f"{a / b:.2f}" if b else "-"
            except (TypeError, KeyError):
                return "-"
        def rec4(x):
            ks = [k["recover_s"] for k in x["kicks"] if k["size"] == 4 and k["recover_s"] is not None]
            return float(np.mean(ks)) if ks else None
        items = [("quiet RMS lean", lambda x: x["quiet"]["rms_lean_deg"]),
                 ("quiet RMS accel", lambda x: x["quiet"]["rms_a"]),
                 ("quiet RMS jerk", lambda x: x["quiet"]["rms_jerk"]),
                 ("kick margin", lambda x: x["kick_margin"]),
                 ("recovery, 4 m/s^2 kick", rec4)]
        print(f"  {ctrl}: " + ", ".join(f"{n} {ratio(g)}" for n, g in items))
        km = (r.get("kick_margin", 0) or 0) / max(s.get("kick_margin", 1) or 1, 1e-9)
        if km >= 0.75:
            print(f"    -> the model predicts {ctrl} well enough: the real margin is "
                  f"{100 * km:.0f}% of the simulated one")
        else:
            print(f"    -> the real {ctrl} is clearly worse than the model predicts: work through "
                  "the sim-to-real handout before tuning further")


def print_table(results, title):
    print(f"\n=== {title} ===")
    names = [r["label"] for r in results]
    w = max(17, *[len(n) + 2 for n in names])
    print(" " * 28 + "".join(f"{n:>{w}}" for n in names))

    def row(label, vals):
        print(f"{label:<28}" + "".join(f"{v:>{w}}" for v in vals))
    def q(r, key, fmt):
        return fmt % r["quiet"][key] if r.get("quiet") else ("fell %.1f s" % r.get("fell_at", 0))
    row("quiet: RMS lean (deg)", [q(r, "rms_lean_deg", "%.2f") for r in results])
    row("quiet: RMS |x| (mm)", [q(r, "rms_x_mm", "%.1f") for r in results])
    row("quiet: RMS accel (m/s^2)", [q(r, "rms_a", "%.2f") for r in results])
    row("quiet: RMS jerk (m/s^3)", [q(r, "rms_jerk", "%.0f") for r in results])
    row("quiet: score (lower=better)", [q(r, "score", "%.2f") for r in results])
    row("kick margin (m/s^2)", ["%.0f" % r.get("kick_margin", 0) for r in results])
    for size in LADDER:
        cells, any_ = [], False
        for r in results:
            ks = [kk for kk in r.get("kicks", []) if kk["size"] == size]
            if not ks:
                cells.append("-"); continue
            any_ = True
            ok = sum(kk["survived"] for kk in ks)
            recs = [kk["recover_s"] for kk in ks if kk["recover_s"] is not None]
            slow = any(kk["survived"] and kk["recover_s"] is None for kk in ks)
            fails = [kk["fail"] for kk in ks if kk["fail"]]
            cell = f"{ok}/{len(ks)}"
            if slow:
                cell += f" >{GAP_S:.0f}s"
            elif recs:
                cell += f" {np.mean(recs):.2f}s"
            if fails:
                cell += f" {fails[0]}"
            cells.append(cell)
        if any_:
            row(f"kick {size:>2} m/s^2: up, recover", cells)
    print(f"  (up, recover: kicks survived, mean time until the lean stays under {RECOVER_DEG} deg;"
          f" >{GAP_S:.0f}s = not yet by the next kick; rail/fell = how the last one ended)")
    def lim(r, key, fmt):
        v = r.get("limits", {}).get(key)
        return "-" if v is None else fmt % v
    row("limit: accel at max (%)", [lim(r, "a_sat_pct", "%.1f") for r in results])
    row("  ...during the kicks (%)", [lim(r, "a_sat_kicks_pct", "%.1f") for r in results])
    row("limit: speed at max (%)", [lim(r, "v_sat_pct", "%.1f") for r in results])
    row("limit: track used (%)", [lim(r, "track_pct", "%.0f") for r in results])
    row("limit: quiet lean (enc steps)", [lim(r, "quiet_steps", "%.1f") for r in results])
    row("ladder ended by", [r.get("limits", {}).get("ended_by") or "-" for r in results])
    for r in results:
        print(f"  {r['label']}: {what_limits(r)}")
    for size in LADDER:
        cells, any_ = [], False
        for r in results:
            ks = [kk for kk in r.get("kicks", []) if kk["size"] == size and kk["survived"]]
            if ks:
                any_ = True
                cells.append(f"{max(kk['peak_lean_deg'] for kk in ks):.1f}/{max(kk['peak_x_mm'] for kk in ks):.0f}")
            else:
                cells.append("-")
        if any_:
            row(f"kick {size:>2}: max lean deg/x mm", cells)


def plot(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 3.8), gridspec_kw={"width_ratios": [2, 1]})
    for r in results:
        if "t" in r:
            a1.plot(r["t"], r["th"], lw=0.8, label=r["label"])
    a1.axvspan(SETTLE_S, SETTLE_S + QUIET_S, color="0.9", zorder=0)
    a1.text(SETTLE_S + 0.1, 0.95, "quiet hold", transform=a1.get_xaxis_transform(), fontsize=8, va="top")
    a1.set_xlabel("time since armed (s)"); a1.set_ylabel("lean (deg)")
    a1.set_title("Lean through the test (kicks after the gray band)", fontsize=10)
    a1.legend(fontsize=8); a1.grid(alpha=0.3)
    wbar = 0.8 / max(1, len(results))
    for j, r in enumerate(results):
        for i, size in enumerate(LADDER):
            ks = [kk for kk in r.get("kicks", []) if kk["size"] == size]
            if not ks:
                continue
            recs = [kk["recover_s"] for kk in ks if kk["recover_s"] is not None]
            xpos = i + (j - (len(results) - 1) / 2) * wbar
            lab = r["label"] if i == 0 else None
            if not all(kk["survived"] for kk in ks):
                a2.text(xpos, 0.02, "×", color=f"C{j}", ha="center", fontsize=13, fontweight="bold")
            elif len(recs) < len(ks):          # survived, but not settled by the next kick
                a2.bar(xpos, GAP_S, wbar, color="white", edgecolor=f"C{j}", hatch="///", label=lab)
            else:
                a2.bar(xpos, np.mean(recs), wbar, color=f"C{j}", label=lab)
    a2.set_xticks(range(len(LADDER)), [str(s) for s in LADDER])
    a2.set_xlabel(f"kick (m/s², {KICK_MS} ms)"); a2.set_ylabel("time to recover (s)")
    a2.set_title(f"Recovery after kicks (hatched: > {GAP_S:.0f} s, × = lost it)", fontsize=10)
    a2.legend(fontsize=8); a2.grid(alpha=0.3, axis="y")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(f"saved {path}")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--sim", action="store_true", help="run in the simulation")
    p.add_argument("--port", help="serial port of the real cart-pole, 'auto', or 'fake'")
    p.add_argument("--only", choices=["pid", "nn"], help="test just one controller")
    p.add_argument("--pid", default="pid_balance.py", help="--sim: the pid_balance.py to use")
    p.add_argument("--policy", default="policy_weights.npz", help="--sim: the exported network")
    p.add_argument("--gains", nargs="*", default=[], help="PID gains, e.g. kp=54 kd=6.5")
    p.add_argument("--report", nargs="+", help="print saved results side by side")
    a = p.parse_args()

    if a.report:
        results = []
        for pat in a.report:
            for f in sorted(glob.glob(pat)):
                d = json.load(open(f))
                for r in d["results"]:
                    r["label"] = f"{r['controller']} {d['where']}"
                    if any(q["label"] == r["label"] for q in results):
                        r["label"] += " " + d["stamp"][9:13]      # same kind twice: add the time
                    results.append(r)
        print_table(results, "side by side: " + ", ".join(a.report))
        sim_to_real(results)
        return
    if not a.sim and not a.port:
        p.error("choose --sim or --port (or --report)")

    gains = {k: float(v) for k, v in (s.split("=") for s in a.gains)}
    ctrls = [a.only] if a.only else ["pid", "nn"]
    where = "sim" if a.sim else ("fake" if a.port == "fake" else "real")
    os.makedirs("logs", exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    from real_cartpole import save_csv
    results, cp = [], None
    if not a.sim:
        from real_cartpole import RealCartPole
        cp = RealCartPole(None if a.port == "auto" else a.port)
        st = cp.status()
        if "nn" in ctrls and st.get("nn_trained") == 0:
            raise SystemExit("this firmware has the placeholder network: run export_policy.py and "
                             "re-flash, or use --only pid")
        cp.ensure_homed()
        if gains:
            cp.set_gains(**gains)
        cp.stream(200)
    for ctrl in ctrls:
        if a.sim:
            print(f"[{ctrl}] running the test in the simulation...")
            rows = run_sim(ctrl, a.pid, a.policy, gains)
        else:
            rows = run_real(cp, ctrl)
        save_csv(rows, f"logs/compare_{ctrl}_{where}_{stamp}.csv")
        r = analyze(rows, ctrl)
        r["label"] = f"{ctrl} {where}"
        results.append(r)
    if cp:
        cp.close()

    print_table(results, f"{where}: same test for {' and '.join(ctrls)}")
    path = f"logs/compare_{where}_{stamp}.json"
    slim = [{k: v for k, v in r.items() if k not in ("t", "th", "label")} for r in results]
    json.dump({"where": where, "stamp": stamp, "gains": gains, "results": slim}, open(path, "w"), indent=1)
    print(f"saved {path}  (python compare_controllers.py --report {path} ... to compare runs)")
    plot(results, "compare_controllers.png")


if __name__ == "__main__":
    main()
