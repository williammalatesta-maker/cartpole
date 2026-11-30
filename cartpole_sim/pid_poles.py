"""
pid_poles.py: check a set of balance gains before you try them.

It builds the closed-loop characteristic polynomial from
cartpole_pid_guide.pdf, 11.4, and prints its roots (the poles).
Every pole needs a negative real part. The real part tells you how fast a
mode dies out; the imaginary part tells you how fast it wobbles.

Edit the numbers below, then run:   python pid_poles.py
"""
import numpy as np

G = 9.81
L_E = 0.20        # m, equivalent pendulum length I_pivot / (m * l_cg). PLACEHOLDER

kp, kd = 0.0, 0.0          # angle loop
kpx, kdx = 0.0, 0.0        # position loop (leave kix out of this check)

kx, kv = kp * kpx, kp * kdx
coeffs = [L_E, kd - L_E * kv, kp - G - L_E * kx, G * kv, G * kx]
print("polynomial coefficients (s^4 ... s^0):", np.round(coeffs, 4))
if any(c <= 0 for c in coeffs):
    print("  A coefficient is zero or negative, so at least one pole is NOT stable.")
for p in np.roots(coeffs):
    tag = "stable" if p.real < 0 else "UNSTABLE"
    wn = abs(p)
    zeta = -p.real / wn if wn > 0 else float("nan")
    print(f"  pole {p.real:8.2f} {p.imag:+8.2f}j   |p| = {wn:6.2f} rad/s"
          f"   damping = {zeta:5.2f}   {tag}")
