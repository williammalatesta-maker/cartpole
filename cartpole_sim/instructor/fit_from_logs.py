"""
fit_from_logs.py: how well the model predicts real balancing runs, and which
pivot friction, pivot damping and delays make it predict them best.

    python instructor/fit_from_logs.py logs/nn_real_*.csv logs/pid_real_*.csv
    python instructor/fit_from_logs.py logs/nn_real_*.csv --test logs/pid_real_*.csv
    python instructor/fit_from_logs.py logs/*_real_*.csv --grid pivot_friction=2e-4,3e-4,4e-4 sensor_delay=0.5,0.7,0.9

Run it from cartpole_sim/. Input: logs from run_real_controller.py or
compare_controllers.py (pid or nn, armed rows only; every control step must be
streamed, i.e. 200 Hz telemetry, so the "n" column counts up by 1).

A balancing run cannot be replayed whole: an upright pendulum leaves the log
within a fraction of a second. So the logs are cut into short windows (0.15 s
by default). Each window starts the model at the real state, plays the logged
speed commands (kicks included: the firmware logs v_cmd after the kick), and
compares the model's angle reading with the logged one, step by step. The
error over a few thousand windows says how wrong the model is in exactly the
conditions the controller meets. Then every combination of the --grid values
is tried and ranked.

Starting a window at the real state:
  * theta and omega: a quadratic fitted to the logged angle over +-4 periods
    (the logged omega is filtered, so it lags). The reading lags the true angle
    by the sensor delay, so the fit is read off that much later.
  * Zero error: the logged angle minus the true one. A balanced pendulum
    averages upright, so each log's mean angle is taken as its zero error.
  * x, v and the step generator: from the log (they are the step count).
  * Commands still on their way (COMMAND_DELAY): the logged ones before the window.

Parameters (--grid name=v1,v2,...):
  pivot_friction   pend_hinge frictionloss, N m        cartpole.xml
  pivot_damping    pend_hinge damping, N m s           cartpole.xml
  friction_time    pend_hinge solreffriction, 1st, s   cartpole.xml
  sensor_delay     SENSOR_DELAY, 5 ms periods          cartpole.py
  command_delay    COMMAND_DELAY, whole periods        cartpole.py
  cart_armature    cart_slide armature, kg             cartpole.xml
  force_scale      stepper force, x holding force      (cartpole.xml forcerange)
Unlisted parameters stay as the model has them. Every combination is run, so
keep it to 2-3 parameters with 3-5 values each, then narrow around the best.

What it can and cannot pin down (tested on simulated logs with known values):
  * The delay, yes. Logs made with SENSOR_DELAY 0.4 and COMMAND_DELAY 2 were
    fitted back to exactly that, and 1.0 / 1 to a tie between 1.0 / 1 and
    0 / 2. The total is what matters in the closed loop; the split shows only in
    the "moving" column (kicks). When splits tie, keep the one compare_runs.py
    and fit_frequency.py measured and move only the total.
  * The zero error: estimated to within 0.06 deg on the same logs.
  * Pivot friction, no. Over 0.15 s its effect is smaller than the encoder's
    steps, and a slightly different start hides it. Measure it with
    test_pivot.py; then the closed-loop sway check decides.

The table also splits the error into "quiet" windows (slow pendulum, no kick:
where the pivot sticks) and "moving" ones (kicks, recoveries: where delay and
force show). Then check the winner in closed loop: put it in the model and see
whether each controller sways in the simulation as it did on the real cart.
"""
import argparse
import itertools
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import mujoco                     # noqa: E402
import cartpole                   # noqa: E402
from cartpole import CartPole, wrap_angle   # noqa: E402
from bench import load_csv        # noqa: E402

HALF = 4                  # periods each side for the quadratic fit of theta
QUIET_OMEGA = 0.3         # rad/s: windows slower than this, with no kick, are "quiet"
PARAMS = ["pivot_friction", "pivot_damping", "friction_time", "sensor_delay",
          "command_delay", "cart_armature", "force_scale"]
WHERE = {"pivot_friction": "cartpole.xml, pend_hinge frictionloss",
         "pivot_damping": "cartpole.xml, pend_hinge damping",
         "friction_time": "cartpole.xml, pend_hinge solreffriction (first number)",
         "sensor_delay": "cartpole.py, SENSOR_DELAY",
         "command_delay": "cartpole.py, COMMAND_DELAY",
         "cart_armature": "cartpole.xml, cart_slide armature",
         "force_scale": "cartpole.xml, cart_motor forcerange (multiply by this)"}


# ------------------------------------------------------------------ the logs
def load_log(path, all_modes=False):
    """The armed pid/nn rows of one log, as arrays, cut where steps are missing."""
    d = load_csv(path)
    n_rows = len(d["t"])

    def col(name, default=0.0):
        if name not in d:
            return np.full(n_rows, default)
        return np.array([v if isinstance(v, float) else default for v in d[name]])

    if all_modes:
        use = np.ones(n_rows, bool)
    else:
        # real logs write armed as True/False, simulated ones as 1/0
        armed = np.array([str(v).strip().lower() in ("true", "1", "1.0")
                          for v in d.get("armed", [""] * n_rows)])
        modes = d.get("mode", [""] * n_rows)
        use = armed & np.array([m in ("pid", "nn") for m in modes])
    # consecutive control steps: "n" counts them (real logs); else by the clock
    if "n" in d and isinstance(d["n"][0], float):
        step_ok = np.diff(col("n")) == 1
    else:
        step_ok = np.abs(np.diff(col("t")) - 0.005) < 0.0015
    log = {"path": path, "t": col("t"), "x": col("x"), "v": col("v"),
           "theta": np.unwrap(col("theta")), "v_cmd": col("v_cmd"),
           "kick": col("kick") if "kick" in d else np.zeros(n_rows)}
    log["kick"] = np.nan_to_num(log["kick"])
    # good[i]: rows i and i+1 are consecutive and both usable
    log["good"] = np.append(step_ok & use[:-1] & use[1:], False)
    log["use"] = use
    log["zero"] = float(np.mean(log["theta"][use])) if use.any() else 0.0
    return log


def windows(log, length, stride, history):
    """Start rows k: rows k-history .. k+length+HALF all consecutive and usable."""
    good = log["good"]
    # run[i] = how many consecutive good links end at i
    starts = []
    span_back, span_fwd = max(history, HALF), length + HALF
    run = np.zeros(len(good) + 1, int)
    for i, g in enumerate(good):
        run[i + 1] = run[i] + 1 if g else 0
    # window ok if links k-span_back .. k+span_fwd-1 are all good
    k = span_back
    while k + span_fwd < len(good):
        if run[k + span_fwd] >= span_back + span_fwd:
            starts.append(k)
            k += stride
        else:
            k += 1
    return starts


# ------------------------------------------------------------- the replay
def make_cp(scene, p):
    """A CartPole with parameter set p applied (missing keys: the model's own)."""
    if "command_delay" in p:
        cartpole.COMMAND_DELAY = int(round(p["command_delay"]))
    cp = CartPole(scene, quantize=False)
    m = cp.model
    pend = m.joint("pend_hinge").dofadr[0]
    cart = m.joint("cart_slide").dofadr[0]
    if "pivot_friction" in p:
        m.dof_frictionloss[pend] = p["pivot_friction"]
    if "pivot_damping" in p:
        m.dof_damping[pend] = p["pivot_damping"]
    if "friction_time" in p:
        m.dof_solref[pend][0] = p["friction_time"]
    if "cart_armature" in p:
        m.dof_armature[cart] = p["cart_armature"]
    if "force_scale" in p:
        cp.f_scale = p["force_scale"]
    if "sensor_delay" in p:
        cp.sensor_delay = p["sensor_delay"]
    return cp


def model_values(scene):
    """The parameters as the model files have them now."""
    cp = make_cp(scene, {})
    m = cp.model
    pend = m.joint("pend_hinge").dofadr[0]
    cart = m.joint("cart_slide").dofadr[0]
    return {"pivot_friction": float(m.dof_frictionloss[pend]),
            "pivot_damping": float(m.dof_damping[pend]),
            "friction_time": float(m.dof_solref[pend][0]),
            "sensor_delay": float(cp.sensor_delay),
            "command_delay": int(cartpole.COMMAND_DELAY),
            "cart_armature": float(m.dof_armature[cart]),
            "force_scale": 1.0}


def true_start(log, k, delay, zero):
    """True theta and omega at row k, from a quadratic through the logged angle."""
    j = np.arange(-HALF, HALF + 1)
    c = np.polyfit(j, log["theta"][k - HALF:k + HALF + 1] - zero, 2)
    s = delay                                    # the reading lags by `delay` periods
    theta = np.polyval(c, s)
    omega = np.polyval(np.polyder(c), s) / 0.005
    past = [np.polyval(c, s - i) for i in (3, 2, 1, 0)]   # for the sensor-delay history
    return theta, omega, past


def run_window(cp, log, k, length, zero, theta0, omega0, past):
    """Errors (rad) of the model's angle reading over one window, from this start."""
    cdelay = cartpole.COMMAND_DELAY
    cp.reset(theta=theta0, x=log["x"][k])
    d = cp.data
    d.qvel[0] = log["v"][k]
    d.qvel[1] = omega0
    mujoco.mj_forward(cp.model, d)
    cp.v_gen = log["v"][k]
    cp.x_steps = log["x"][k]
    vc = log["v_cmd"]
    cp._v_queue = [vc[k - cdelay + i] for i in range(cdelay)]     # commands on their way
    cp._v_latest = cp.v_command = vc[k - 1]
    shift = theta0 - past[-1]
    cp._theta_hist = [a + shift for a in past]
    cp._theta_last = log["theta"][k] - zero
    err = np.empty(length)
    for j in range(length):
        cp.set_velocity(vc[k + j])
        s = cp.step()
        err[j] = wrap_angle(s["theta"] - (log["theta"][k + j + 1] - zero))
    return err


def replay_window(cp, log, k, length, zero, free_start=True):
    """Errors (rad) of the model's angle reading over one window starting at row k.

    The start from the logged angle is only good to about 0.01 rad/s in omega (the
    encoder's steps), and over 0.15 s an upright pendulum turns that into an error as
    big as the one being looked for. So by default the start (theta, omega) is
    corrected first by one Gauss-Newton step: the parameters are then judged by
    whether the model can follow the logged motion from SOME nearby start."""
    theta0, omega0, past = true_start(log, k, cp.sensor_delay, zero)
    e0 = run_window(cp, log, k, length, zero, theta0, omega0, past)
    if not free_start:
        return e0
    dt_, dw_ = 1e-3, 0.02
    e1 = run_window(cp, log, k, length, zero, theta0 + dt_, omega0, past)
    e2 = run_window(cp, log, k, length, zero, theta0, omega0 + dw_, past)
    J = np.column_stack([(e1 - e0) / dt_, (e2 - e0) / dw_])
    step, *_ = np.linalg.lstsq(J, -e0, rcond=None)
    step = np.clip(step, [-0.01, -0.3], [0.01, 0.3])
    e = run_window(cp, log, k, length, zero, theta0 + step[0], omega0 + step[1], past)
    return e if np.mean(e ** 2) < np.mean(e0 ** 2) else e0


def score(job):
    """RMS error (deg) of one parameter set over the given windows: all, quiet, moving."""
    scene, p, logs, wins, length, free = job
    cp = make_cp(scene, p)
    sq = {"all": [], "quiet": [], "moving": []}
    for li, k, quiet in wins:
        log = logs[li]
        e = replay_window(cp, log, k, length, log["zero"], free)
        ms = float(np.mean(e ** 2))
        sq["all"].append(ms)
        sq["quiet" if quiet else "moving"].append(ms)
    return {key: (math.degrees(math.sqrt(np.mean(v))) if v else float("nan"))
            for key, v in sq.items()}


def pick_windows(logs, length, stride, max_windows, rng, history):
    wins = []
    for li, log in enumerate(logs):
        for k in windows(log, length, stride, history):
            w = np.diff(log["theta"][k:k + length + 1]) / 0.005
            quiet = (np.max(np.abs(w)) < QUIET_OMEGA * 3 and
                     not np.any(log["kick"][k:k + length]) and
                     abs(np.mean(w)) < QUIET_OMEGA)
            wins.append((li, k, bool(quiet)))
    if len(wins) > max_windows:
        idx = rng.choice(len(wins), max_windows, replace=False)
        wins = [wins[i] for i in sorted(idx)]
    return wins


# ------------------------------------------------------------------- main
def parse_grid(items):
    grid = {}
    for it in items:
        name, _, vals = it.partition("=")
        if name not in PARAMS or not vals:
            raise SystemExit(f"--grid {it}: use name=v1,v2,... with name one of {', '.join(PARAMS)}")
        grid[name] = [float(v) for v in vals.split(",")]
    return grid


def fmt(v):
    return f"{v:.3g}" if isinstance(v, float) else str(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("logs", nargs="+", help="real balancing logs to fit on")
    ap.add_argument("--test", nargs="*", default=[], help="logs held out to check the winner on")
    ap.add_argument("--scene", default="scene.xml", help="MuJoCo scene (default scene.xml)")
    ap.add_argument("--grid", nargs="*", default=None,
                    help="name=v1,v2,... (default: sensor_delay x command_delay around the model)")
    ap.add_argument("--window", type=float, default=0.15, help="window length, s (default 0.15)")
    ap.add_argument("--stride", type=int, default=10, help="periods between window starts (default 10)")
    ap.add_argument("--max-windows", type=int, default=800, help="windows per parameter set (default 800)")
    ap.add_argument("--fixed-start", action="store_true",
                    help="start each window exactly at the logged state (no start correction)")
    ap.add_argument("--no-zero", action="store_true", help="do not estimate each log's zero error")
    ap.add_argument("--all-modes", action="store_true",
                    help="use every row, not only armed pid/nn ones (e.g. simulated test logs)")
    ap.add_argument("--jobs", type=int, default=os.cpu_count(), help="processes (default: all cores)")
    a = ap.parse_args()

    length = round(a.window / 0.005)
    base = model_values(a.scene)
    if a.grid is None:
        s0 = base["sensor_delay"]
        grid = {"sensor_delay": sorted(set(round(max(0.0, s0 + d), 2)
                                           for d in (-0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8))),
                "command_delay": [0, 1, 2]}
    else:
        grid = parse_grid(a.grid)
    history = int(max(grid.get("command_delay", [base["command_delay"]]))) + 2

    def load(paths):
        logs = [load_log(p, a.all_modes) for p in paths]
        if a.no_zero:
            for log in logs:
                log["zero"] = 0.0
        return logs

    rng = np.random.default_rng(0)
    logs = load(a.logs)
    print(f"{'log':48s} {'rows used':>9s} {'windows':>8s} {'zero error':>11s}")
    for log in logs:
        nw = len(windows(log, length, a.stride, history))
        print(f"{os.path.basename(log['path'])[:48]:48s} {int(log['use'].sum()):9d} {nw:8d} "
              f"{math.degrees(log['zero']):+10.2f}°")
    wins = pick_windows(logs, length, a.stride, a.max_windows, rng, history)
    if not wins:
        raise SystemExit("no usable windows: are these armed pid/nn runs streamed at 200 Hz? "
                         "(--all-modes for other logs)")
    nq = sum(w[2] for w in wins)
    print(f"\n{len(wins)} windows of {a.window:.2f} s ({nq} quiet, {len(wins) - nq} moving)")
    print("model now: " + ", ".join(f"{k} {fmt(base[k])}" for k in PARAMS if k in grid or k == "sensor_delay"))

    names = list(grid)
    combos = [dict(zip(names, vals)) for vals in itertools.product(*(grid[n] for n in names))]
    free = not a.fixed_start
    jobs = [(a.scene, {}, logs, wins, length, free)] + [(a.scene, c, logs, wins, length, free) for c in combos]
    print(f"trying {len(combos)} parameter sets on {a.jobs} processes ...")
    t0 = time.time()
    with Pool(a.jobs) as pool:
        res = pool.map(score, jobs)
    print(f"done in {time.time() - t0:.0f} s\n")
    base_res, res = res[0], res[1:]

    head = " ".join(f"{n:>14s}" for n in names)
    print(f"{head} | {'error (deg RMS)':>15s} {'quiet':>7s} {'moving':>7s}")
    print(f"{'model now':>{len(head)}s} | {base_res['all']:15.3f} {base_res['quiet']:7.3f} {base_res['moving']:7.3f}")
    order = sorted(range(len(combos)), key=lambda i: res[i]["all"])
    for i in order[:12]:
        c, r = combos[i], res[i]
        print(" ".join(f"{fmt(c[n]):>14s}" for n in names) +
              f" | {r['all']:15.3f} {r['quiet']:7.3f} {r['moving']:7.3f}")

    best, br = combos[order[0]], res[order[0]]
    gain = 100 * (1 - br["all"] / base_res["all"])
    print(f"\nbest: error {br['all']:.3f} deg, {gain:+.0f}% better than the model now")
    for n in names:
        edge = best[n] in (min(grid[n]), max(grid[n])) and len(grid[n]) > 2
        print(f"  {n:15s} {fmt(best[n]):>10s}   -> {WHERE[n]}" +
              ("   (at the edge of the grid: widen it)" if edge else ""))
    flat = [n for n in names if len(grid[n]) > 1 and
            max(res[i]["all"] for i in range(len(combos)) if all(
                combos[i][m] == best[m] for m in names if m != n)) < br["all"] * 1.02]
    if flat:
        print("  barely matters (within 2% across its grid): " + ", ".join(flat) +
              ". These logs cannot pin it down; keep the measured value.")

    if a.test:
        tlogs = load(a.test)
        twins = pick_windows(tlogs, length, a.stride, a.max_windows, rng, history)
        if twins:
            tb = score((a.scene, {}, tlogs, twins, length, free))
            tw = score((a.scene, best, tlogs, twins, length, free))
            print(f"\nheld-out logs ({len(twins)} windows): model now {tb['all']:.3f} deg, "
                  f"best {tw['all']:.3f} deg ({100 * (1 - tw['all'] / tb['all']):+.0f}%)")
            print("  better here too: the fit is real. Worse: it fitted these logs' quirks.")
        else:
            print("\nheld-out logs: no usable windows")

    print("\nNext: put the best values in the model, then check in closed loop that each "
          "controller sways in the simulation as it did on the real cart.")


if __name__ == "__main__":
    main()
