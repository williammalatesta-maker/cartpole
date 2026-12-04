LOW-JITTER CANDIDATE (v4), 3 Dec 2026   NN_ID 4567f7f8, needs firmware 1.3.9

From trained_friction_v3 (5f492800), fine-tuned 480k more steps (ft.py: noise fixed
at 0.05, learning rate 1e-4) with v3's settings and W_JERK = 50 (v3: 2.0).
To reproduce: v3's instructor cartpole_env.py settings, cfg.py next to ft.py, then
    VARIANT=jerk50 python ft.py 480000      (checkpoint ft_480000_steps.zip)

Why the jerk term: in simulation the 5-20 Hz jitter comes almost entirely from the
network reacting to the AS5600's 1-step flicker. With quantization off, v3's jitter
drops from 0.26 to 0.01 m/s^2. Delay has little effect: v3 at twice the sensor delay
still has 0.26. W_JERK 2 is too small to matter at that level, but 50 is not.

Simulation (6 seeds, stiff pivot friction 3e-4 / 4e-4; 20 pushed episodes):
                      sway (mm)    jitter 5-20 Hz   pushes   evaluate_policy
  v3                  1.9 / 3.2    0.25             17/20    17/20 pushes (FAIL)
  this (v4)           6.7 / 9.2    0.09             20/20    all four PASS
Gains (network_gains.py): kp 55, kd 8.7, kpx 0.56, kdx 0.22, kix 0.02 (kdx/kpx 0.39).
RMS lean 0.55 deg (v3 0.34), RMS accel 0.31 (v3 0.51).

The trade-off: every run that cut the jitter below ~0.12 in simulation (stronger jerk
penalty, a heavier omega filter, or more steps) let the slow sway come back, and
kdx/kpx fell toward the networks that swayed. A cart-speed penalty did not help.
v2 vs v3 showed that sim sway does not predict real sway well, so the real cart has
to decide.
