REFERENCE CART-POLE MODEL (instructor)

cartpole.xml + scene.xml: the placeholder model with the reference cart-pole's
measurements (30 Nov 2026): pendulum hub 7 g, rod 26 g (-12.5..293.5 mm), ball
21 g at 303 mm; pivot damping from fit_swing.py, pivot dry friction
1.92e-4 N m from test_pivot.py (1 Dec 2026, made stiff with solreffriction); rail +-156 mm; carriage
134.5 g. Swing period 1.0325 s (measured 1.0294 s).

Measured on the real cart-pole, firmware 1.3.7 with STEP_PLANNING_MS 4,
STEP_TASK_MS 1, ENC_SLOW_FILTER 0:
  command delay   5 ms more than the model    (compare_runs.py)  COMMAND_DELAY = 1
  sensor delay    3 ms                        (fit_frequency.py) SENSOR_DELAY = 0.6-0.8
  encoder noise   none                        (test_noise.py)    ENCODER_NOISE = 0
  upright zero    THETA_TRIM 0.0470 in the solved config.h (check_shadow.py)
  frequency test  5/7 match; all above fn. Below fn the real swing is smaller
                  and later (pivot friction at ~1 deg swings, probably)
With 5 ms + 3-4 ms the model reproduces both real controllers: the old network's
5.4 Hz shaking and the PID's 0.24 m/s^2.

To train the trained_example network for this cart-pole:
  copy cartpole.xml and scene.xml from here into cartpole_sim/, and the
  instructor cartpole_env.py and pid_balance.py; in cartpole.py set
      X_SOFT_LIMIT = 0.135   COMMAND_DELAY = 1   SENSOR_DELAY = 0.7
  then  python check_env.py ; python train_policy.py ; python export_policy.py
Training randomizes the sensor delay from 2 ms below to 3 ms above SENSOR_DELAY.
For the pivot friction set PIVOT_FRICTION = (1e-4, 4e-4) in cartpole_env.py.

Pivot friction (1 Dec 2026): the trained_example network sways +-9 mm at 0.4 Hz
on the real cart-pole, a steady limit cycle caused by pivot dry friction. The
model only shows it with stiff friction (solreffriction): 1.92e-4 N m gives
~1 mm, 3e-4 gives 5-7 mm (matches the real cart, which acts like ~3e-4 near
upright), 4e-4 gives 11 mm. trained_example was trained before this, with soft
friction of 7.23e-5.

Result (instructor/trained_example, 30 Nov 2026), on this model with these delays:
  evaluate_policy.py: 100/100, lean 0.36 deg, |x| 38 mm (worst 86), 20/20 pushes
  compare_controllers.py --sim: quiet lean 0.09 deg (PID 0.06), accel 0.35 m/s^2
  (PID 0.26), jerk 53 (PID 43), kick margin 8 (PID 8)
  Stays calm (accel ~0.3 m/s^2) up to 10 ms command + 4 ms sensor delay; the
  previous network shook at 5 ms + 4 ms and fell apart from 5 ms + 6 ms.
The swing-up network (nn_swing.h) is still the placeholder model's.

Training against the pivot friction (1 Dec 2026) did NOT remove the sway; it made it
worse. All on this model with stiff friction, sway tested at 3e-4 N m:
  PIVOT_FRICTION = (1e-4, 4e-4), from scratch          70 mm at 0.25 Hz (real cart: 10.5 mm)
  stronger centering reward (x and v penalties), from scratch: falls in 2-3 s
  the same, fine-tuned from trained_example (500k)     37-52 mm at 0.3-0.4 Hz
  trained_example as it is                             5-7 mm at 0.5 Hz
The PID handles it (0.1-0.2 mm at 3e-4; sways from 4e-4), with or without kix,
so a memoryless controller can; PPO just does not find one. Fix the pivot
instead: below ~1e-4 N m trained_example sways < 0.5 mm. Leave PIVOT_FRICTION = None.
