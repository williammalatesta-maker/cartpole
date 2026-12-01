"""
nn_balance.py: watch the trained network balance the simulated pendulum, and
push it to see it recover. The network's version of pid_balance.py.

    python nn_balance.py                          models/best_model.zip
    python nn_balance.py models/final_model.zip   any saved network
    python nn_balance.py --exported               policy_weights.npz: the exact
                                                  numbers export_policy.py put on the ESP32
    python nn_balance.py --push                   also flick it every 3 s
    python nn_balance.py --live                   also show a live plot
    python nn_balance.py --randomize              a random cart-pole (as in training)

In the viewer: Right / Left arrow flicks the pendulum (see viewer_tools.py).

The network drives the cart exactly as the firmware's "nn" mode does: every
5 ms it gets [x, v, theta, omega, previous action] times OBS_SCALE, outputs an
action in -1..1, and action * A_MAX is added up into the speed command. No
exploration noise: this is the network as it would run on the ESP32.
"""
import sys
import numpy as np
from cartpole import CartPole
from cartpole_env import CartPoleBalanceEnv, OBS_SCALE, A_MAX, V_MAX, load_policy_fn
from viewer_tools import balance_viewer


class NetworkController:
    def __init__(self, path, exported, dt):
        self.dt = dt
        from nn_inputs import NetInputs
        if exported:
            f = load_policy_fn()                       # numpy copy of mlp.h
            self.act = lambda raw: f(raw)
            self.inputs = NetInputs(getattr(f, "n_obs", 5), self.dt)
        else:
            from stable_baselines3 import PPO
            model = PPO.load(path, device="cpu")
            self.inputs = NetInputs(model.observation_space.shape[0], self.dt)
            self.act = lambda raw: float(np.clip(model.predict(
                np.asarray(raw, dtype=np.float32) * OBS_SCALE, deterministic=True)[0][0], -1, 1))
        self.reset()

    def reset(self):
        self.v_cmd, self.a_prev = 0.0, 0.0
        self.inputs.reset()

    def step(self, s):
        a = self.act(self.inputs(s["x"], s["v"], s["theta"], s["omega"], self.a_prev))
        self.a_prev = a
        self.v_cmd = float(np.clip(self.v_cmd + a * A_MAX * self.dt, -V_MAX, V_MAX))
        return self.v_cmd


def check_observation():
    """The network was trained on YOUR _get_obs(); here (and on the ESP32) it gets
    [x, v, theta, omega, a_prev] * OBS_SCALE. If those differ, it fails here
    even though it balanced during training."""
    env = CartPoleBalanceEnv(randomize=False)
    env.reset(seed=0)
    env.theta_offset = 0.0
    rng, worst = np.random.default_rng(1), 0.0
    for _ in range(100):
        x, v, th, w = rng.uniform([-0.09, -0.6, -0.4, -4], [0.09, 0.6, 0.4, 4])
        env.a_prev = float(rng.uniform(-1, 1))
        mine = np.asarray(env._get_obs({"t": 0, "x": x, "v": v, "theta": th, "omega": w}))
        worst = max(worst, float(np.max(np.abs(mine - np.array([x, v, th, w, env.a_prev]) * OBS_SCALE))))
    if worst > 1e-4:
        print("WARNING: your _get_obs() in cartpole_env.py does not build the observation the "
              "way\n  the firmware does ([x, v, theta, omega, a_prev] * OBS_SCALE), so the network "
              "gets\n  different numbers here than in training and will fail. Run python "
              "check_env.py.")


if __name__ == "__main__":
    check_observation()
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    path = args[0] if args else "models/best_model.zip"
    exported = "--exported" in sys.argv
    if "--randomize" in sys.argv:
        env = CartPoleBalanceEnv(randomize=True)
        env.reset(seed=int(np.random.default_rng().integers(1e6)))
        cp = env.cp                                    # a randomized cart-pole
    else:
        cp = CartPole()
    net = NetworkController(path, exported, cp.dt)
    title = "NETWORK (" + ("policy_weights.npz" if exported else path) + ")"
    balance_viewer(cp, net, title, push="--push" in sys.argv, live="--live" in sys.argv,
                   start_deg=2.5)                 # like a real start (training starts within 5.7 deg)
