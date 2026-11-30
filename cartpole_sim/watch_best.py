"""
watch_best.py: watch the best network found so far, in its own viewer window.

Run it in a second terminal while train_policy.py is running:

    python watch_best.py                        models/best_model.zip, reloaded when it changes
    python watch_best.py models/final_model.zip any saved network
    python watch_best.py --push                 flick the pendulum every 3 s
    python watch_best.py --randomize            new random physics each episode
    python watch_best.py --swing                the SWING-UP network (train_policy.py --swing):
                                                models/swing/best_model.zip, hanging start
    python watch_best.py --swing --catch        ...and your PID catches it near the top,
                                                as on the ESP32 (mode nnswing)

It plays 10-second episodes in real time, without exploration noise (the
network exactly as export_policy.py would put it on the ESP32). Whenever
train_policy.py saves a better model, it switches to the new one at the start
of the next episode. The text in the corner shows which model is playing.
"""
import os
import sys
import time
import numpy as np
import mujoco
import mujoco.viewer
from stable_baselines3 import PPO
from cartpole import X_SOFT_LIMIT
from cartpole_env import CartPoleBalanceEnv, ARM_ANGLE

SWING = "--swing" in sys.argv
CATCH = SWING and "--catch" in sys.argv
args = [a for a in sys.argv[1:] if not a.startswith("--")]
FOLDER = "models/swing" if SWING else "models"
PATH = args[0] if args else f"{FOLDER}/best_model.zip"
PUSH = "--push" in sys.argv and not SWING
EPISODE_S = 15.0 if SWING else 10.0


def best_eval_info():
    """Step and score of the best evaluation so far (from EvalCallback's log)."""
    try:
        e = np.load(f"{FOLDER}/evaluations.npz")
        means = e["results"].mean(axis=1)
        i = int(np.argmax(means))
        return int(e["timesteps"][i]), float(means[i])
    except Exception:
        return None, None


def load(path):
    """Load a model; retry if training is writing the file right now."""
    for _ in range(20):
        try:
            return PPO.load(path, device="cpu")
        except Exception:
            time.sleep(0.5)
    raise RuntimeError(f"could not load {path}")


print(f"waiting for {PATH} ...")
while not os.path.exists(PATH):
    time.sleep(1.0)

if SWING:
    from cartpole_swing_env import CartPoleSwingEnv, catchable
    env = CartPoleSwingEnv(randomize="--randomize" in sys.argv)
    if CATCH:
        from pid_balance import BalancePID
        pid = BalancePID(env.cp.dt)
else:
    env = CartPoleBalanceEnv(randomize="--randomize" in sys.argv, pushes=False,
                              start_angle=ARM_ANGLE)
env.max_steps = round(EPISODE_S / env.cp.dt)
model, loaded_mtime, label = None, None, ""

with mujoco.viewer.launch_passive(env.cp.model, env.cp.data) as viewer:
    viewer.cam.azimuth, viewer.cam.elevation = 105, -18
    viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]
    episode = 0
    while viewer.is_running():
        # ---- new episode: reload the model if a better one was saved
        mtime = os.path.getmtime(PATH)
        if mtime != loaded_mtime:
            model, loaded_mtime = load(PATH), mtime
            step, score = best_eval_info() if PATH.endswith("best_model.zip") else (None, None)
            label = (f"from step {step:,}, test score {score:.0f}" if step is not None
                     else os.path.basename(PATH))
            print(f"loaded {PATH}: {label}")
        obs, _ = env.reset(seed=episode)
        episode += 1
        t0 = time.time()
        caught = False
        for k in range(env.max_steps):
            if not viewer.is_running():
                break
            if PUSH and k > 0 and k % 600 == 0:                      # every 3 s
                env.cp.data.qvel[1] += 0.6 * (1 if (k // 600) % 2 else -1)
            if CATCH and not caught and catchable(env.cp.state):
                caught = True                                         # the PID takes over
                pid.reset(env.v_cmd)
            if caught:
                env.v_cmd = pid.step(env.cp.state)
                env.queue.append(env.v_cmd)
                env.cp.set_velocity(env.queue.pop(0))
                s = env.cp.step()
                fell = abs(s["theta"]) > 0.5 or abs(s["x"]) > X_SOFT_LIMIT
            else:
                action, _ = model.predict(obs, deterministic=True)
                obs, r, fell, trunc, _ = env.step(action)
            if k % 3 == 0:                                            # ~67 frames/s
                who = ("PID (caught)" if caught else "network") if SWING else "network"
                try:
                    viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      ("SWING-UP" if SWING else "BEST SO FAR") +
                                      "\nmodel\nepisode\ntime\ndriving",
                                      f"\n{label}\n{episode}\n{(k + 1) * env.cp.dt:.2f} s\n{who}"))
                except Exception:
                    pass
                viewer.sync()
            ahead = (k + 1) * env.cp.dt - (time.time() - t0)          # real time
            if ahead > 0:
                time.sleep(ahead)
            if fell:
                time.sleep(0.7)                                       # let you see the fall
                break
