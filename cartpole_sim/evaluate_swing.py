"""
evaluate_swing.py: test the exported swing-up network in the simulation, with
the PID catching it near the top, exactly as the firmware's "nnswing" mode
does (section 14.9 of cartpole_swingup_challenge.pdf).

    python evaluate_swing.py                 50 randomized runs: how many succeed?
    python evaluate_swing.py --plot          one run, saved as swing_nn_run.png
    python evaluate_swing.py --watch         watch runs in the MuJoCo viewer
    python evaluate_swing.py --nominal       the model exactly as measured (no randomization)

--weights FILE   the exported network (default swing_weights.npz)
--pid FILE       the pid_balance.py that catches it (default: yours, in this folder)
--catch nn       the balancing network catches it instead of the PID, as with
                 "nnswing nn" on the ESP32 (--policy FILE, default policy_weights.npz)

A run succeeds when the pendulum is caught and still balanced after 15 s.
It uses the exported weights (the same numbers the ESP32 gets), and the same
randomized physics as training, so expect a few failures.
"""
import argparse
import importlib.util
import math
import sys
import time
import numpy as np
from cartpole import X_SOFT_LIMIT
from cartpole_env import load_policy_fn, V_MAX, A_MAX
from cartpole_swing_env import CartPoleSwingEnv, SW_A_MAX, catchable

SECONDS = 15.0


def load_pid(path):
    spec = importlib.util.spec_from_file_location("pid_for_swing", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.BalancePID


def run(net, BalancePID, seed, randomize=True, on_step=None, env=None, catcher=None):
    """One swing-up. Returns (result, catch time or None, log rows)."""
    env = env or CartPoleSwingEnv(randomize=randomize)
    env.reset(seed=seed)
    cp, s = env.cp, env.cp.state
    pid, caught, t_catch, a_prev, log = BalancePID(cp.dt), False, None, 0.0, []
    for k in range(round(SECONDS / cp.dt)):
        if not caught and catchable(s):
            caught, t_catch = True, k * cp.dt
            pid.reset(env.v_cmd)                    # keep the current speed command
            a_prev = 0.0
        if caught and catcher:                      # the balancing network catches
            th = s["theta"] + env.theta_offset
            out = catcher([s["x"], s["v"], th, s["omega"], a_prev])
            a_prev, a = out, out * A_MAX
            env.v_cmd = float(np.clip(env.v_cmd + a * cp.dt, -V_MAX, V_MAX))
        elif caught:
            env.v_cmd = pid.step(s)
            a = pid.a
        else:                                       # the network, as in the firmware
            th = s["theta"] + env.theta_offset
            out = net([s["x"], s["v"], math.sin(th), math.cos(th), s["omega"], a_prev])
            a_prev, a = out, out * SW_A_MAX
            env.v_cmd = float(np.clip(env.v_cmd + a * cp.dt, -V_MAX, V_MAX))
        env.queue.append(env.v_cmd)
        cp.set_velocity(env.queue.pop(0))
        s = cp.step()
        log.append((s["t"], s["x"], s["theta"], a, float(caught)))
        if on_step:
            on_step()
        if abs(s["x"]) > X_SOFT_LIMIT:
            return ("rail after catch" if caught else "rail"), t_catch, np.array(log)
        if caught and abs(s["theta"]) > 0.5:
            return "fell after catch", t_catch, np.array(log)
    return ("ok" if caught else "never caught"), t_catch, np.array(log)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--weights", default="swing_weights.npz")
    p.add_argument("--pid", default="pid_balance.py")
    p.add_argument("--runs", type=int, default=50)
    p.add_argument("--catch", choices=["pid", "nn"], default="pid")
    p.add_argument("--policy", default="policy_weights.npz")
    p.add_argument("--plot", action="store_true")
    p.add_argument("--watch", action="store_true")
    p.add_argument("--nominal", action="store_true")
    a = p.parse_args()
    net = load_policy_fn(a.weights)
    BalancePID = load_pid(a.pid)
    catcher = load_policy_fn(a.policy) if a.catch == "nn" else None
    rand = not a.nominal

    if a.plot:
        res, tc, L = run(net, BalancePID, 0, rand, catcher=catcher)
        print(f"{res}" + (f", caught at {tc:.2f} s" if tc is not None else "") +
              f", largest |x| {np.max(np.abs(L[:, 1])) * 1000:.0f} mm")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 6))
        th = np.degrees(L[:, 2])
        th[1:][np.abs(np.diff(th)) > 180] = np.nan     # no line across the +-180 jump
        ax[0].plot(L[:, 0], th); ax[0].set_ylabel("theta (deg)")
        ax[0].set_yticks([-180, -90, 0, 90, 180])
        ax[1].plot(L[:, 0], L[:, 1] * 1000); ax[1].set_ylabel("x (mm)")
        ax[2].plot(L[:, 0], L[:, 3]); ax[2].set_ylabel("a (m/s²)"); ax[2].set_xlabel("time (s)")
        for ax_ in ax:
            ax_.grid(alpha=0.3)
            if tc is not None:
                ax_.axvline(tc, color="0.5", ls="--", lw=1)
        ax[0].set_title(f"Swing-up network, then the {'network' if catcher else 'PID'} "
                        "(dashed: the catch)", fontsize=10)
        fig.tight_layout(); fig.savefig("swing_nn_run.png", dpi=120)
        print("saved swing_nn_run.png")
        return

    if a.watch:
        import mujoco.viewer
        env = CartPoleSwingEnv(randomize=rand)
        with mujoco.viewer.launch_passive(env.cp.model, env.cp.data) as v:
            v.cam.azimuth, v.cam.elevation = 105, -18
            v.cam.distance, v.cam.lookat[:] = 1.1, [0, 0, 0.38]

            def draw():
                v.sync()
                time.sleep(env.cp.dt)
            seed = 0
            while v.is_running():
                res, tc, _ = run(net, BalancePID, seed, rand, on_step=draw, env=env, catcher=catcher)
                print(f"run {seed}: {res}" + (f", caught at {tc:.2f} s" if tc is not None else ""))
                seed += 1
        return

    results, catches, xmax = {}, [], []
    for i in range(a.runs):
        res, tc, L = run(net, BalancePID, 1000 + i, rand, catcher=catcher)
        results[res] = results.get(res, 0) + 1
        xmax.append(np.max(np.abs(L[:, 1])))
        if res == "ok":
            catches.append(tc)
    ok = results.get("ok", 0)
    print(f"{ok}/{a.runs} swung up, were caught and balanced for {SECONDS:.0f} s")
    if catches:
        print(f"caught after {np.mean(catches):.2f} s on average (slowest {np.max(catches):.2f} s)")
    print(f"largest |x| {np.max(xmax) * 1000:.0f} mm (soft limit {X_SOFT_LIMIT * 1000:.0f})")
    fails = {k: v for k, v in results.items() if k != "ok"}
    if fails:
        print("failures:", ", ".join(f"{k} {v}" for k, v in fails.items()))


if __name__ == "__main__":
    main()
