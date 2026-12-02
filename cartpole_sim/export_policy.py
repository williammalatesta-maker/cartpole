"""
export_policy.py: turn the trained network into C code for the ESP32.

    python export_policy.py                         uses models/best_model.zip
    python export_policy.py models/final_model.zip
    python export_policy.py --swing                 the swing-up network instead
                                                    (models/swing/final_model.zip)

Writes:
    firmware/cartpole_fw/nn_policy.h   weights as C arrays (replaces the placeholder)
    policy_weights.npz                         the same weights for Python
    firmware/test_policy/policy_test_vectors.h   inputs + expected outputs,
                                               for checking the C code gives the same answers
With --swing: firmware/cartpole_fw/nn_swing.h, swing_weights.npz and
firmware/test_policy/swing_test_vectors.h instead.
Then rebuild and upload the firmware.
"""
import sys
import numpy as np
from stable_baselines3 import PPO
from cartpole_env import OBS_SCALE, OBS_NAMES, A_MAX, load_policy_fn

HEADER = "firmware/cartpole_fw/nn_policy.h"
TESTS = "firmware/test_policy/policy_test_vectors.h"


def c_array(a):
    if a.ndim == 1:
        return "{" + ", ".join(f"{v:.8e}f" for v in a) + "}"
    return "{\n  " + ",\n  ".join(c_array(r) for r in a) + "}"


def main(path="models/best_model.zip"):
    if "--swing" in sys.argv:
        return export_swing(path if path != "models/best_model.zip" else "models/swing/final_model.zip")
    model = PPO.load(path, device="cpu")
    pol = model.policy
    # SB3 MlpPolicy: mlp_extractor.policy_net = [Linear, Tanh, Linear, Tanh],
    # action_net = Linear. The action is the MEAN of the Gaussian (no noise).
    layers = [m for m in pol.mlp_extractor.policy_net if hasattr(m, "weight")]
    W1, b1 = (t.detach().numpy().astype(np.float32) for t in (layers[0].weight, layers[0].bias))
    W2, b2 = (t.detach().numpy().astype(np.float32) for t in (layers[1].weight, layers[1].bias))
    W3 = pol.action_net.weight.detach().numpy().astype(np.float32)[0]
    b3 = np.float32(pol.action_net.bias.detach().numpy()[0])
    np.savez("policy_weights.npz", W1=W1, b1=b1, W2=W2, b2=b2, W3=W3, b3=b3,
             obs_scale=OBS_SCALE.astype(np.float32))

    n_obs, h1, h2 = W1.shape[1], W1.shape[0], W2.shape[0]
    with open(HEADER, "w") as f:
        f.write(f"// nn_policy.h: written by export_policy.py from {path}. Do not edit.\n")
        f.write(f"// Observation order: {', '.join(OBS_NAMES)} (raw units, scaled below)\n")
        f.write("#pragma once\n")
        f.write(f"#define NN_OBS {n_obs}\n#define NN_H1 {h1}\n#define NN_H2 {h2}\n")
        from nn_inputs import weights_id
        nn_id = weights_id("policy_weights.npz")
        f.write(f"#define NN_A_MAX {A_MAX:.1f}f\n#define NN_TRAINED 1\n")
        f.write(f'#define NN_ID "{nn_id}"   // fingerprint of the weights (status: nn_id)\n')
        if n_obs > 5:                       # 6th input: the integral of x (nn_inputs.py)
            from nn_inputs import I_MAX_X
            f.write(f"#define NN_I_MAX {I_MAX_X}f   // m*s, clamp of the int_x input\n")
        f.write(f"static const float NN_OBS_SCALE[NN_OBS] = {c_array(OBS_SCALE)};\n")
        f.write(f"static const float NN_W1[NN_H1][NN_OBS] = {c_array(W1)};\n")
        f.write(f"static const float NN_B1[NN_H1] = {c_array(b1)};\n")
        f.write(f"static const float NN_W2[NN_H2][NN_H1] = {c_array(W2)};\n")
        f.write(f"static const float NN_B2[NN_H2] = {c_array(b2)};\n")
        f.write(f"static const float NN_W3[NN_H2] = {c_array(W3)};\n")
        f.write(f"static const float NN_B3 = {b3:.8e}f;\n")
    print(f"network fingerprint (NN_ID) {nn_id}: the firmware reports it at startup and as nn_id")
    print(f"wrote {HEADER}  ({n_obs} -> {h1} -> {h2} -> 1, "
          f"{W1.size + b1.size + W2.size + b2.size + W3.size + 1} numbers)")

    # Test vectors: raw observations a real run could produce, and the answers.
    rng = np.random.default_rng(0)
    raw = rng.uniform(-0.3, 0.3, size=(20, n_obs)).astype(np.float32) / OBS_SCALE
    f_np = load_policy_fn()
    expect = np.array([f_np(o) for o in raw], dtype=np.float32)
    import os
    os.makedirs(os.path.dirname(TESTS), exist_ok=True)
    with open(TESTS, "w") as f:
        f.write("// policy_test_vectors.h: written by export_policy.py\n#pragma once\n")
        f.write(f"#define NN_N_TESTS {len(raw)}\n")
        f.write(f"static const float NN_TEST_OBS[NN_N_TESTS][NN_OBS] = {c_array(raw)};\n")
        f.write(f"static const float NN_TEST_OUT[NN_N_TESTS] = {c_array(expect)};\n")
    print(f"wrote {TESTS}")


def weights(path):
    pol = PPO.load(path, device="cpu").policy
    layers = [m for m in pol.mlp_extractor.policy_net if hasattr(m, "weight")]
    W1, b1 = (t.detach().numpy().astype(np.float32) for t in (layers[0].weight, layers[0].bias))
    W2, b2 = (t.detach().numpy().astype(np.float32) for t in (layers[1].weight, layers[1].bias))
    W3 = pol.action_net.weight.detach().numpy().astype(np.float32)[0]
    b3 = np.float32(pol.action_net.bias.detach().numpy()[0])
    return W1, b1, W2, b2, W3, b3


def export_swing(path):
    """The swing-up network: the same layout, its own names (SW_...) and files."""
    from cartpole_swing_env import SW_OBS_SCALE, SW_OBS_NAMES, SW_A_MAX
    W1, b1, W2, b2, W3, b3 = weights(path)
    np.savez("swing_weights.npz", W1=W1, b1=b1, W2=W2, b2=b2, W3=W3, b3=b3,
             obs_scale=SW_OBS_SCALE.astype(np.float32))
    n_obs, h1, h2 = W1.shape[1], W1.shape[0], W2.shape[0]
    head = "firmware/cartpole_fw/nn_swing.h"
    with open(head, "w") as f:
        f.write(f"// nn_swing.h: written by export_policy.py --swing from {path}. Do not edit.\n")
        f.write(f"// Observation order: {', '.join(SW_OBS_NAMES)} (raw units, scaled below)\n")
        f.write("#pragma once\n")
        f.write(f"#define SW_OBS {n_obs}\n#define SW_H1 {h1}\n#define SW_H2 {h2}\n")
        f.write(f"#define SW_A_MAX {SW_A_MAX:.1f}f\n#define SW_TRAINED 1\n")
        f.write(f"static const float SW_OBS_SCALE[SW_OBS] = {c_array(SW_OBS_SCALE)};\n")
        f.write(f"static const float SW_W1[SW_H1][SW_OBS] = {c_array(W1)};\n")
        f.write(f"static const float SW_B1[SW_H1] = {c_array(b1)};\n")
        f.write(f"static const float SW_W2[SW_H2][SW_H1] = {c_array(W2)};\n")
        f.write(f"static const float SW_B2[SW_H2] = {c_array(b2)};\n")
        f.write(f"static const float SW_W3[SW_H2] = {c_array(W3)};\n")
        f.write(f"static const float SW_B3 = {b3:.8e}f;\n")
    print(f"wrote {head}  ({n_obs} -> {h1} -> {h2} -> 1)")
    rng = np.random.default_rng(0)
    raw = rng.uniform(-0.8, 0.8, size=(20, n_obs)).astype(np.float32) / SW_OBS_SCALE
    f_np = load_policy_fn("swing_weights.npz")
    expect = np.array([f_np(o) for o in raw], dtype=np.float32)
    tests = "firmware/test_policy/swing_test_vectors.h"
    with open(tests, "w") as f:
        f.write("// swing_test_vectors.h: written by export_policy.py --swing\n#pragma once\n")
        f.write(f"#define SW_N_TESTS {len(raw)}\n")
        f.write(f"static const float SW_TEST_OBS[SW_N_TESTS][SW_OBS] = {c_array(raw)};\n")
        f.write(f"static const float SW_TEST_OUT[SW_N_TESTS] = {c_array(expect)};\n")
    print(f"wrote swing_weights.npz and {tests}")


if __name__ == "__main__":
    main(*[a for a in sys.argv[1:] if not a.startswith("--")])
