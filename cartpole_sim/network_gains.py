"""
network_gains.py: the PID gains a trained balancing network acts like, near upright.

    python network_gains.py                       (policy_weights.npz in this folder)
    python network_gains.py path/to/policy_weights.npz

Small changes of each input, one at a time, give the network's slope for each;
read as a PID (accel = kp*(theta - theta_ref) + kd*omega,
theta_ref = -(kpx*x + kdx*v + kix*int_x)). For slow motion, the previous-action
input is folded in. On the reference cart-pole, the PID's kdx/kpx of 1.0 held still,
and the networks' 0.3 swayed (so did the PID set to the networks' kpx and kdx).
"""
import sys
import numpy as np

A_MAX = 15.0
PID = dict(kp=54, kd=6.5, kpx=0.22, kdx=0.22, kix=0.15)


def network_gains(path="policy_weights.npz"):
    w = np.load(path)

    def f(raw):
        h = np.tanh(w["W1"] @ (raw * w["obs_scale"]) + w["b1"])
        h = np.tanh(w["W2"] @ h + w["b2"])
        return float(w["W3"] @ h + w["b3"])

    n = len(w["obs_scale"])
    eps = np.array([1e-3, 1e-2, 1e-3, 1e-2, 1e-3, 1e-3][:n])
    J = np.array([(f(np.eye(n)[i] * eps[i]) - f(-np.eye(n)[i] * eps[i])) / (2 * eps[i])
                  for i in range(n)])
    g = 1.0 / (1.0 - J[4])                      # the previous-action loop, for slow motion
    kp, kd = J[2] * A_MAX * g, J[3] * A_MAX * g
    out = dict(kp=kp, kd=kd, kpx=J[0] * A_MAX * g / kp, kdx=J[1] * A_MAX * g / kp,
               kix=(J[5] * A_MAX * g / kp) if n > 5 else 0.0)
    return out


if __name__ == "__main__":
    r = network_gains(sys.argv[1] if len(sys.argv) > 1 else "policy_weights.npz")
    print("            kp     kd     kpx    kdx    kix")
    print("network   " + "  ".join(f"{r[k]:5.2f}" if k != "kp" else f"{r[k]:5.1f}" for k in PID))
    print("PID       " + "  ".join(f"{PID[k]:5.2f}" if k != "kp" else f"{PID[k]:5.1f}" for k in PID))
    ratio = r["kdx"] / r["kpx"]
    print(f"kdx / kpx = {ratio:.2f}  (working PID 1.0; the networks that swayed on the "
          "reference cart-pole: 0.3)")
