import sys, os
sys.path.insert(0, os.getcwd())
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.callbacks import EvalCallback
from cartpole_swing_env import CartPoleSwingEnv as Env
out = "models/swing_ft"; os.makedirs(out, exist_ok=True)
env = make_vec_env(Env, n_envs=8, seed=11)
model = PPO.load(sys.argv[1], env=env, learning_rate=1.5e-4)
ev = EvalCallback(make_vec_env(Env, n_envs=1, seed=111), best_model_save_path=out, log_path=out,
                  eval_freq=50_000 // 8, n_eval_episodes=20, deterministic=True)
model.learn(total_timesteps=int(sys.argv[2]), callback=ev, reset_num_timesteps=True)
model.save(f"{out}/final_model"); print("done")
