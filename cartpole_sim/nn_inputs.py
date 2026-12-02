"""
nn_inputs.py: the balancing network's inputs, built the same way in training
(cartpole_env.py), on the ESP32 (runNetwork() in the firmware) and in the PC tools.

    [x, v, theta, omega, a_prev]            5 inputs (the course's network)
    [x, v, theta, omega, a_prev, int_x]     6 inputs: plus the integral of x,
                                            as the PID's kix uses it

int_x adds x * dt every 5 ms control step, clamped to +-I_MAX_X (the PID's
I_MAX), and starts at 0 when the network starts (arming, or shadow switched on).
"""
import numpy as np

I_MAX_X = 0.5       # m*s, the same clamp as the PID's integrator
DT = 0.005          # s, one control step


class NetInputs:
    """Keeps int_x between steps. n_obs: 5 or 6 (the network's input count)."""

    def __init__(self, n_obs=5, dt=DT):
        self.n_obs, self.dt = n_obs, dt
        self.int_x = 0.0

    def reset(self):
        self.int_x = 0.0

    def __call__(self, x, v, theta, omega, a_prev):
        """The raw (unscaled) inputs for this step; adds x to the integral first."""
        if self.n_obs <= 5:
            return [x, v, theta, omega, a_prev]
        self.int_x = float(np.clip(self.int_x + x * self.dt, -I_MAX_X, I_MAX_X))
        return [x, v, theta, omega, a_prev, self.int_x]


def weights_id(w):
    """A short fingerprint of a network's weights (policy_weights.npz or its arrays).
    export_policy.py writes it into nn_policy.h as NN_ID; the firmware reports it as
    nn_id, so you can check which network is on the board."""
    import hashlib
    if isinstance(w, str):
        w = np.load(w)
    h = hashlib.sha1()
    for k in ("W1", "b1", "W2", "b2", "W3", "b3", "obs_scale"):
        h.update(np.asarray(w[k], dtype=np.float32).tobytes())
    return h.hexdigest()[:8]
