"""
quantize_policy.py: INSTRUCTOR SOLUTION to "quantize it yourself"
(RL deployment guide).

Each weight matrix is replaced by its n-bit version: scale = largest |weight|
/ (2^(n-1) - 1), round weight / scale to an integer, multiply back by scale.
Biases and obs_scale stay as they are (they are few, and the exercise is
about the weights).

Copy it to the main folder (next to policy_weights.npz) and run:
    python quantize_policy.py                 8 bits, all layers: writes
                                              policy_weights_int8.npz and tests it
    python quantize_policy.py 4               4 bits
    python quantize_policy.py 4 W1            4 bits, first layer only
    python quantize_policy.py --sweep         8, 6, 5, 4, 3, 2 bits, all layers
                                              and each layer alone (a few minutes)

The test: 50 randomized episodes of 10 s with a flick every 2 s (as in
evaluate_policy.py), the same seeds for every version. It prints survival and
RMS lean next to the full-precision network.

To watch one in the viewer, nn_balance.py --exported reads policy_weights.npz,
so put the original aside first:
    copy policy_weights.npz policy_weights_float.npz     (cp on Mac/Linux)
    copy policy_weights_int4.npz policy_weights.npz
    python nn_balance.py --exported --push
(and copy the original back afterwards, before export_policy.py or the ESP32).

Results with instructor/trained_example (python quantize_policy.py --sweep,
about 3 minutes), RMS lean with flicks; the float network: 50/50, 1.06 deg:
    8 bits  50/50  1.07 deg     largest output change 0.006
    6 bits  50/50  1.13         0.039
    5 bits  50/50  1.03         0.070
    4 bits  46/50  0.93         0.12    mostly survives
    3 bits  35/50  1.40         0.30
    2 bits   0/50               0.89
Each layer alone at 3 bits (an earlier example network): W1 46/50, W2 50/50,
W3 48/50. The first layer is the most sensitive: its errors pass through both
later layers (at 2 bits alone: W1 0/50, W2 and W3 still 50/50).
So 8 bits, as in the guide, has a wide margin.

"""
import os as _os, sys as _sys   # lets "python instructor/<file>.py" run from the main folder
_sys.path.insert(1, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import sys
import numpy as np
from cartpole_env import CartPoleBalanceEnv, OBS_SCALE, ARM_ANGLE

LAYERS = ("W1", "W2", "W3")
N_EPISODES, SECONDS = 50, 10.0


def quantize(w, bits):
    """Round a weight array to `bits` bits (signed, one scale per matrix)."""
    levels = 2 ** (bits - 1) - 1            # 8 bits: -127..127
    scale = np.max(np.abs(w)) / levels
    return (np.round(w / scale) * scale).astype(w.dtype)


def quantized_weights(src, bits, layers=LAYERS):
    w = {k: src[k].copy() for k in src.files}
    for k in layers:
        w[k] = quantize(w[k], bits)
    return w


def make_policy(w):
    """Same arithmetic as load_policy_fn() in cartpole_env.py and mlp.h."""
    def policy(raw_obs):
        h = np.asarray(raw_obs, dtype=np.float32) * w["obs_scale"]
        h = np.tanh(w["W1"] @ h + w["b1"])
        h = np.tanh(w["W2"] @ h + w["b2"])
        return float(np.clip(w["W3"] @ h + w["b3"], -1.0, 1.0))
    return policy


def test(policy, env):
    """Survival and RMS lean (deg) over the same randomized, flicked episodes."""
    ok, lean = 0, []
    steps = round(SECONDS / env.cp.dt)
    push = round(2.0 / env.cp.dt)
    for i in range(N_EPISODES):
        obs, _ = env.reset(seed=3000 + i)
        env.max_steps = steps
        th = []
        fell = False
        for k in range(steps):
            a = policy(obs / OBS_SCALE)              # env obs are already scaled
            if k > 0 and k % push == 0:
                env.cp.data.qvel[1] += 0.6 * (1 if (k // push) % 2 else -1)
            obs, r, fell, trunc, _ = env.step(np.array([a], dtype=np.float32))
            th.append(env.cp.state["theta"])
            if fell or trunc:
                break
        ok += not fell
        lean.append(np.degrees(np.sqrt(np.mean(np.square(th)))))
    return ok, float(np.mean(lean))


def report(name, policy, env, ref=None):
    ok, lean = test(policy, env)
    line = f"{name:<22} survived {ok:2d}/{N_EPISODES}   RMS lean {lean:5.2f} deg"
    if ref is not None:
        obs = np.random.default_rng(0).uniform(-1, 1, (500, len(OBS_SCALE))) / OBS_SCALE
        diff = max(abs(policy(o) - ref(o)) for o in obs)
        line += f"   largest output change {diff:.3f}"
    print(line, flush=True)


def main():
    src = np.load("policy_weights.npz")
    env = CartPoleBalanceEnv(randomize=True, pushes=False, start_angle=ARM_ANGLE)
    ref = make_policy({k: src[k] for k in src.files})
    report("float (original)", ref, env)

    if "--sweep" in sys.argv:
        for bits in (8, 6, 5, 4, 3, 2):
            report(f"{bits} bits, all layers", make_policy(quantized_weights(src, bits)), env, ref)
        for bits in (4, 3, 2):
            for layer in LAYERS:
                report(f"{bits} bits, {layer} only",
                       make_policy(quantized_weights(src, bits, (layer,))), env, ref)
        return

    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    bits = int(args[0]) if args else 8
    layers = tuple(args[1:]) or LAYERS
    w = quantized_weights(src, bits, layers)
    out = f"policy_weights_int{bits}.npz" if layers == LAYERS else \
          f"policy_weights_int{bits}_{'_'.join(layers)}.npz"
    np.savez(out, **w)
    print(f"saved {out}")
    report(f"{bits} bits, {'+'.join(layers)}", make_policy(w), env, ref)


if __name__ == "__main__":
    main()
