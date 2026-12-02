BALANCING NETWORK FOR THE STIFF PIVOT, v3 (2 Dec 2026)   NN_ID 5f492800, needs firmware 1.3.9

From trained_friction_v2 (0d5031b5), fine-tuned 160k more steps (finetune.py, noise
0.05, learning rate 1e-4) with v2's settings plus gentler, rarer training pushes:
  KICK_A = (2.0, 6.0) (was 2-10), FLICK_OMEGA = (0.3, 1.0) (was 0.3-1.5),
  PUSH_EVERY = (3.0, 7.0) (was 1.5-3.5);
  INTEGRAL_INPUT True, PIVOT_FRICTION (1.5e-4, 4e-4) stiff, W_JERK 2.0,
  SENSOR_DELAY_SPREAD (-0.4, 1.0), W_EFFORT 0.05.
Idea: the training pushes set how stiff RL keeps the angle loop; the PID never
had to survive pushes that hard.

Gains (network_gains.py) vs v2 vs PID:
            kp    kd     kpx   kdx   kdx/kpx
  v3        60    11.5   0.33  0.26  0.79
  v2        74    11.2   0.40  0.21  0.52
  PID       54     6.5   0.22  0.22  1.0
Simulation at stiff friction 3e-4 (score.py): sway 1.7 mm, jitter 5-20 Hz 0.25
(v2 0.25), pushes 7/10. evaluate_policy: 100/100, lean 0.34 deg, accel 0.52 m/s^2
(v2 0.96), pushes 17/20 (target 18: just under).
Jitter follows kd, which stayed ~11.5; the effort-penalty runs that reached kd ~9.5
had less jitter (0.19-0.20) but swayed and failed pushes.
