BALANCING NETWORK FOR THE STIFF PIVOT, v2 (2 Dec 2026)   NN_ID 0d5031b5, needs firmware 1.3.9

From trained_friction_experimental (ee61b01a), fine-tuned 400k more steps
(finetune.py, exploration noise fixed at 0.05, learning rate 1e-4) with, in the
instructor cartpole_env.py:
  INTEGRAL_INPUT = True, PIVOT_FRICTION = (1.5e-4, 4e-4) (stiff, reference model),
  W_JERK = 2.0 (was 0.5), SENSOR_DELAY_SPREAD = (-0.4, 1.0) (was (-0.4, 0.6)).
Picked from checkpoints every 80k by score.py (stiff friction 3e-4):

                                 sway     jitter 5-20 Hz   pushes (score.py)
  trained_example                6.7 mm   0.21 m/s^2       10/10
  trained_friction_experimental  1.9 mm   0.29             2/10
  this (v2)                      1.7 mm   0.25             9/10
evaluate_policy: 100/100, lean 0.43 deg, |x| 42 mm, pushes 18/20, export PASS.
Gains (network_gains.py): kp 74, kd 11.2, kpx 0.40, kdx 0.21, kix 0.06 (kdx/kpx 0.52).
Simulation shows the jitter at about 2/3 of the real level, so expect it on the
cart a little below the experimental network's 0.46 m/s^2, not gone.
