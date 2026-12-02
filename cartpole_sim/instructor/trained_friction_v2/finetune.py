"""Fine-tune a network on this folder's settings with small fixed exploration noise; checkpoint every 40k."""
import os, sys, math, torch
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.callbacks import CheckpointCallback
from cartpole_env import CartPoleBalanceEnv
from mirror_policy import MirrorPolicy
START, STD, LR, STEPS = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
env = make_vec_env(CartPoleBalanceEnv, n_envs=8, seed=11)
m = PPO.load(START, env=env, device="cpu", custom_objects={"learning_rate": LR, "policy_class": MirrorPolicy})
with torch.no_grad():
    m.policy.log_std.fill_(math.log(STD))
m.policy.log_std.requires_grad_(False)
m.learn(total_timesteps=STEPS, callback=CheckpointCallback(save_freq=5000, save_path="ckpt", name_prefix="ft"))
print("done")
