"""
evaluate_policy.py: is the trained network good enough to try on hardware?

    python evaluate_policy.py                  test models/best_model.zip
    python evaluate_policy.py models/final_model.zip

It runs four checks, all with domain randomization ON, and prints PASS or
FAIL for each (the targets are in section 12.9 of cartpole_rl_guide.pdf):

  1. Survival:  100 episodes of 10 s. How many stay up the whole time?
  2. Quality:   how far it leans and wanders while balancing.
  3. Pushes:    a flick of the pendulum every 2 s. Does it recover?
  4. Export:    the exported weights (policy_weights.npz, if present) give
                the same actions as the PyTorch network.

It also saves eval_episode.png: one episode, network vs. PID.
"""
import sys
import math
import numpy as np
from stable_baselines3 import PPO
from cartpole_env import CartPoleBalanceEnv, A_MAX, OBS_SCALE, ARM_ANGLE
from cartpole import X_SOFT_LIMIT

N_EPISODES = 100
SECONDS = 10.0


def run_episode(env, act, seed, seconds=SECONDS, push_every=None):
    obs, _ = env.reset(seed=seed)
    env.max_steps = round(seconds / env.cp.dt)
    log = []
    for k in range(env.max_steps):
        a = act(obs)
        if push_every and k > 0 and k % round(push_every / env.cp.dt) == 0:
            env.cp.data.qvel[1] += 0.6 * (1 if (k // 400) % 2 else -1)
        obs, r, fell, trunc, _ = env.step(np.array([a], dtype=np.float32))
        s = env.cp.state
        log.append((s["t"], s["x"], s["theta"], a * A_MAX))
        if fell or trunc:
            break
    return np.array(log), not fell


def main(path="models/best_model.zip"):
    model = PPO.load(path, device="cpu")
    act = lambda o: float(model.predict(o, deterministic=True)[0][0])
    # starts like a real run; no random pushes (this script pushes on its own)
    env = CartPoleBalanceEnv(randomize=True, pushes=False, start_angle=ARM_ANGLE)

    # 1 + 2: survival and quality
    ok, lean, wander, effort = 0, [], [], []
    for i in range(N_EPISODES):
        log, survived = run_episode(env, act, seed=1000 + i)
        ok += survived
        lean.append(np.degrees(np.sqrt(np.mean(log[:, 2] ** 2))))
        wander.append(np.max(np.abs(log[:, 1])) * 1000)
        effort.append(np.sqrt(np.mean(log[:, 3] ** 2)))
    X_MAX_MM = 800 * X_SOFT_LIMIT              # 80% of the soft limit (80 mm on 0.10 m)
    print(f"1. survival: {ok}/{N_EPISODES} episodes of {SECONDS:.0f} s   "
          f"{'PASS' if ok >= 98 else 'FAIL'} (target 98+)")
    print(f"2. quality:  RMS lean {np.mean(lean):.2f} deg   "
          f"max |x| {np.mean(wander):.0f} mm (worst {np.max(wander):.0f})   "
          f"RMS accel {np.mean(effort):.2f} m/s^2   "
          f"{'PASS' if np.mean(lean) < 1.0 and np.max(wander) < X_MAX_MM else 'FAIL'}"
          f" (target lean < 1 deg, |x| < {X_MAX_MM:.0f} mm)")

    # 3: pushes
    rec = sum(run_episode(env, act, seed=2000 + i, push_every=2.0)[1] for i in range(20))
    print(f"3. pushes:   recovered in {rec}/20 episodes   "
          f"{'PASS' if rec >= 18 else 'FAIL'} (target 18+)")

    # 4: exported weights match
    try:
        from cartpole_env import load_policy_fn
        exported = load_policy_fn()
        obs = np.random.default_rng(0).uniform(-1, 1, size=(500, len(OBS_SCALE))).astype(np.float32)
        diff = max(abs(act(o) - exported(o / OBS_SCALE)) for o in obs)
        print(f"4. export:   largest difference {diff:.2e}   "
              f"{'PASS' if diff < 1e-4 else 'FAIL'}")
    except FileNotFoundError:
        print("4. export:   no policy_weights.npz yet (run export_policy.py)")

    # picture: network vs PID, same start, no randomization
    plot(act)


def plot(act):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    env = CartPoleBalanceEnv(randomize=False, start_angle=ARM_ANGLE)
    nn_log, _ = run_episode(env, act, seed=7, push_every=2.0)
    pid_log = None
    try:
        from pid_balance import BalancePID
        pid = BalancePID(env.cp.dt)
        env.reset(seed=7); pid.reset()
        rows = []
        for k in range(nn_log.shape[0]):
            if k > 0 and k % 400 == 0:
                env.cp.data.qvel[1] += 0.6 * (1 if (k // 400) % 2 else -1)
            env.cp.set_velocity(pid.step(env.cp.state))
            s = env.cp.step()
            rows.append((s["t"], s["x"], s["theta"], pid.a))
            if env.cp.out_of_bounds():
                raise RuntimeError("your PID did not balance")
        pid_log = np.array(rows)
    except Exception as e:                     # PID not finished yet: skip it
        print(f"(no PID comparison in the plot: {e}. Finish pid_balance.py to see it.)")
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(7, 6))
    for log, name in ((nn_log, "network"), (pid_log, "PID")):
        if log is None:
            continue
        ax[0].plot(log[:, 0], np.degrees(log[:, 2]), label=name)
        ax[1].plot(log[:, 0], log[:, 1] * 1000, label=name)
        ax[2].plot(log[:, 0], log[:, 3], label=name)
    ax[0].set_ylabel("theta (deg)"); ax[1].set_ylabel("x (mm)")
    ax[2].set_ylabel("accel (m/s²)"); ax[2].set_xlabel("time (s)")
    ax[0].legend()
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig("eval_episode.png", dpi=120)
    print("saved eval_episode.png")


if __name__ == "__main__":
    main(*sys.argv[1:])
