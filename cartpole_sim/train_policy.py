"""
train_policy.py: train a balancing network with PPO (Stable-Baselines3).

    python train_policy.py                 train (about 10-20 minutes on a laptop)
    python train_policy.py --watch         ...and watch one of the training cart-poles
    python train_policy.py --watch --realtime   ...slowed to real time
    python train_policy.py --swing         train the SWING-UP network instead
                                           (section 14.9 of the swing-up challenge)
    python train_policy.py --swing --watch --realtime   ...and watch it learn to swing
    tensorboard --logdir runs              watch the learning curves while it trains
    python watch_best.py                   (second terminal) the best network so far
    python watch_best.py --swing --catch   ...the best swing-up so far, PID catching

--watch is for building intuition: it shows training cart-pole number 0 as it
learns, exploration noise, falls and resets included. Leave it off for "real"
training runs; it costs little speed but needs a screen.

Writes:
    runs/              TensorBoard curves
    models/best_model.zip      the best network found by the regular check-ups
    models/final_model.zip     the network at the end of training
    (with --swing: models/swing/best_model.zip and models/swing/final_model.zip)

Then run evaluate_policy.py, and export_policy.py to put it on the ESP32.
"""
import os
import sys
import time
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.callbacks import EvalCallback, BaseCallback, CallbackList
from cartpole_env import CartPoleBalanceEnv, ARM_ANGLE
from mirror_policy import MirrorPolicy   # the balancing actor: pi(-s) = -pi(s)

TOTAL_STEPS = 1_500_000      # env steps = 5 ms control periods (~2 hours of balancing)
N_ENVS = 8                   # cart-poles simulated side by side
SEED = 1

class WatchTraining(BaseCallback):
    """Show training cart-pole 0 in the MuJoCo viewer while PPO trains it.

    PPO steps all 8 cart-poles in this process, so the viewer can simply look at
    env 0's MuJoCo data. The screen is redrawn about 60 times a second. With
    realtime=True, training is held back so env 0 runs at real speed (all 8
    envs advance together, so training slows to about 8 x 200 = 1600 steps/s).
    Closing the window stops the watching, not the training.
    """

    def __init__(self, realtime=False):
        super().__init__()
        self.realtime = realtime
        self.viewer = None

    def _on_training_start(self):
        import mujoco.viewer
        self.cp = self.training_env.envs[0].unwrapped.cp
        self.viewer = mujoco.viewer.launch_passive(self.cp.model, self.cp.data)
        self.viewer.cam.azimuth, self.viewer.cam.elevation = 105, -18
        self.viewer.cam.distance, self.viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]
        self.last_draw = 0.0
        self.wall0, self.steps0 = time.time(), 0
        self.episode, self.ep_steps = 0, 0

    def _on_step(self):
        if self.viewer is None:
            return True
        if not self.viewer.is_running():           # window closed: keep training
            self.viewer = None
            print("viewer closed; training continues")
            return True
        self.ep_steps += 1
        if self.locals["dones"][0]:
            self.episode += 1
            self.ep_steps = 0
        now = time.time()
        if now - self.last_draw > 1 / 60:
            try:
                import mujoco
                self.viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                       "TRAINING (env 0)\nstep\nepisode\nepisode time",
                                       f"\n{self.num_timesteps:,}\n{self.episode}"
                                       f"\n{self.ep_steps * self.cp.dt:.2f} s"))
            except Exception:
                pass                                # older MuJoCo: no text overlay
            self.viewer.sync()
            self.last_draw = now
        if self.realtime:                            # env 0 advances 5 ms per call
            self.steps0 += 1
            ahead = self.steps0 * self.cp.dt - (now - self.wall0)
            if ahead > 0:
                time.sleep(ahead)
        return True

    def _on_training_end(self):
        if self.viewer is not None:
            self.viewer.close()


# The swing-up network (--swing) needs longer training and looks further ahead:
# a swing takes about a second, and swinging up takes several.
SWING = dict(total=3_000_000, gamma=0.995, n_steps=2048, batch_size=1024, log_std_init=-0.5)

if __name__ == "__main__":
    swing = "--swing" in sys.argv
    if swing:
        from cartpole_swing_env import CartPoleSwingEnv as Env
        out, total = "models/swing", SWING["total"]
    else:
        Env, out, total = CartPoleBalanceEnv, "models", TOTAL_STEPS
    os.makedirs(out, exist_ok=True)
    env = make_vec_env(Env, n_envs=N_ENVS, seed=SEED)
    # The test episodes start like a real run and have no pushes, so "test length
    # reaches the maximum" means it balances the full episode. Training episodes
    # start wider and have pushes (cartpole_env.py).
    eval_env = make_vec_env(Env, n_envs=1, seed=SEED + 100, env_kwargs=None if swing else
                            {"pushes": False, "start_angle": ARM_ANGLE})

    # Balancing uses the mirror-symmetric actor (mirror_policy.py): left and right
    # are the same problem, so the network is built to treat them the same.
    # Swing-up does not: its observation (sin and cos of theta) does not simply
    # flip sign in the mirror image.
    model = PPO(
        "MlpPolicy" if swing else MirrorPolicy, env,
        policy_kwargs=dict(
            net_arch=dict(pi=[32, 32], vf=[64, 64]),   # pi = the network that goes on the ESP32
            activation_fn=torch.nn.Tanh,
            log_std_init=SWING["log_std_init"] if swing else -1.0,
        ),
        n_steps=SWING["n_steps"] if swing else 1024,   # steps per env before each update
        batch_size=SWING["batch_size"] if swing else 512,
        n_epochs=10,
        gamma=SWING["gamma"] if swing else 0.99,       # 0.99 looks ~100 steps (0.5 s) ahead
        gae_lambda=0.95,
        learning_rate=3e-4,
        clip_range=0.2,
        ent_coef=0.0,
        verbose=1,
        seed=SEED,
        tensorboard_log="runs",
    )

    # Every 40 000 steps (swing-up: 50 000): run 10 test episodes (swing-up: 20)
    # without exploration noise and keep the best network so far.
    check = EvalCallback(eval_env, best_model_save_path=out,
                         log_path=out, eval_freq=(50_000 if swing else 40_000) // N_ENVS,
                         n_eval_episodes=20 if swing else 10, deterministic=True)
    callbacks = [check]
    if "--watch" in sys.argv:
        callbacks.append(WatchTraining(realtime="--realtime" in sys.argv))
    model.learn(total_timesteps=total, callback=CallbackList(callbacks),
                tb_log_name="ppo_swing" if swing else "ppo")
    model.save(f"{out}/final_model")
    print(f"done: {out}/best_model.zip and {out}/final_model.zip")
    if swing:
        print("next: python export_policy.py --swing   then   python evaluate_swing.py")
