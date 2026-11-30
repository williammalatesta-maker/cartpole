"""
watch_policy.py: watch a trained network balance in the MuJoCo viewer.

    python watch_policy.py                          plays models/best_model.zip
    python watch_policy.py models/final_model.zip   plays another saved network
    python watch_policy.py --follow                 watch WHILE training runs

--follow   Run it in a second terminal while train_policy.py trains. Every
           40 000 steps training saves a new models/best_model.zip when the
           network has improved; this script notices and switches to it at the
           start of the next episode. You see the network get better, from
           falling at once to balancing for the whole episode.
--push     Flick the pendulum every 2 s (the push test of evaluate_policy.py).
--random   Use the training's randomized physics (different every episode).

It plays in real time, one episode after another (10 s each, or until it falls),
and prints each episode's length and return in the terminal. Close the viewer
window to stop. It never changes the saved network.
"""
import argparse
import os
import time
import numpy as np
import mujoco.viewer
from stable_baselines3 import PPO
from cartpole_env import CartPoleBalanceEnv, ARM_ANGLE

p = argparse.ArgumentParser()
p.add_argument("model", nargs="?", default="models/best_model.zip")
p.add_argument("--follow", action="store_true")
p.add_argument("--push", action="store_true")
p.add_argument("--random", action="store_true")
p.add_argument("--seconds", type=float, default=10.0)
a = p.parse_args()


def load(path):
    """Load the network; None if it is not there yet or is half written."""
    try:
        return PPO.load(path, device="cpu"), os.path.getmtime(path)
    except Exception:
        return None, None


env = CartPoleBalanceEnv(randomize=a.random, pushes=False, start_angle=ARM_ANGLE)
model, stamp = load(a.model)
while model is None:
    if not a.follow:
        raise SystemExit(f"no network at {a.model}: train one first (train_policy.py)")
    print(f"waiting for {a.model} (training saves the first one after 40 000 steps)...")
    time.sleep(5)
    model, stamp = load(a.model)

with mujoco.viewer.launch_passive(env.cp.model, env.cp.data) as viewer:
    viewer.cam.azimuth, viewer.cam.elevation = 105, -18
    viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]
    episode = 0
    while viewer.is_running():
        # --follow: switch to a newer network between episodes
        if a.follow and os.path.exists(a.model) and os.path.getmtime(a.model) != stamp:
            new, new_stamp = load(a.model)
            if new is not None:
                model, stamp = new, new_stamp
                print(f"--- loaded the newer network saved at {time.strftime('%H:%M:%S', time.localtime(stamp))}")
        obs, _ = env.reset()
        env.max_steps = round(a.seconds / env.cp.dt)
        total, steps, fell = 0.0, 0, False
        while viewer.is_running():
            start = time.time()
            action = model.predict(obs, deterministic=True)[0]
            if a.push and steps > 0 and steps % 400 == 0:
                env.cp.data.qvel[1] += 0.6 * (1 if (steps // 400) % 2 else -1)
            obs, reward, fell, truncated, _ = env.step(action)
            total += reward
            steps += 1
            viewer.sync()
            left = env.cp.dt - (time.time() - start)      # real time: 5 ms per step
            if left > 0:
                time.sleep(left)
            if fell or truncated:
                break
        episode += 1
        print(f"episode {episode}: {steps * env.cp.dt:5.2f} s "
              f"{'FELL' if fell else 'held   '}  return {total:7.1f}")
        time.sleep(0.5)                                    # a moment to see the end
