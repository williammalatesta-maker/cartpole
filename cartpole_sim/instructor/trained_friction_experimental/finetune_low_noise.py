"""Fine-tune trained_integral on stiff pivot friction with small, fixed exploration noise."""
import os, sys, math, torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.callbacks import EvalCallback
from cartpole_env import CartPoleBalanceEnv, ARM_ANGLE
from mirror_policy import MirrorPolicy
STD = float(sys.argv[1])
os.makedirs("models", exist_ok=True)
env = make_vec_env(CartPoleBalanceEnv, n_envs=8, seed=5)
ev = make_vec_env(CartPoleBalanceEnv, n_envs=1, seed=105, env_kwargs={"pushes": False, "start_angle": ARM_ANGLE})
m = PPO.load("/home/claude/cartpole/cartpole_sim/instructor/trained_integral/best_model.zip", env=env,
             device="cpu", custom_objects={"learning_rate": 1e-4, "policy_class": MirrorPolicy})
with torch.no_grad():
    m.policy.log_std.fill_(math.log(STD))
m.policy.log_std.requires_grad_(False)          # keep the noise small all the way
m.learn(total_timesteps=600_000, callback=EvalCallback(ev, best_model_save_path="models",
        eval_freq=5000, n_eval_episodes=10, deterministic=True), reset_num_timesteps=True)
m.save("models/final_model"); print("done")
