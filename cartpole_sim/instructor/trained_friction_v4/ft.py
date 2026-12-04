"""Fine-tune from v3 with VARIANT's settings; small fixed noise, checkpoints every 40k steps."""
import os, sys, math, torch
torch.set_num_threads(1)
import cfg
from stable_baselines3 import PPO
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.callbacks import CheckpointCallback
from cartpole_env import CartPoleBalanceEnv
from mirror_policy import MirrorPolicy
STEPS = int(sys.argv[1]); out = "runs/" + cfg.V
env = make_vec_env(CartPoleBalanceEnv, n_envs=8, seed=11)
m = PPO.load("v3/best_model.zip", env=env, device="cpu", custom_objects={"learning_rate": 1e-4, "policy_class": MirrorPolicy})
with torch.no_grad():
    m.policy.log_std.fill_(math.log(0.05))
m.policy.log_std.requires_grad_(False)
m.tensorboard_log = None
m.learn(total_timesteps=STEPS, callback=CheckpointCallback(save_freq=5000, save_path=out, name_prefix="ft"))
print("done", cfg.V)
