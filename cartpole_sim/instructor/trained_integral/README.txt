BALANCING NETWORK WITH AN INTEGRAL INPUT (instructor, 1 Dec 2026)

6 inputs: x, v, theta, omega, previous action, int_x (the integral of x, clamped
to +-0.5 m*s, exactly as the PID's kix term uses it; nn_inputs.py). Needs
firmware 1.3.8 or later, which adds int_x when nn_policy.h says NN_OBS 6.

Why: on the reference cart-pole the PID's slow sway shrinks as kix grows (kix
0.05 / 0.10 / 0.15: 9.3 / 3.4 / 0.6 mm RMS standing still), and the 5-input
trained_example network sways like the PID with too little integral. The model
does not show this effect, so only the real cart-pole can say whether this helps.

Trained like trained_example (reference model with the original soft pivot
friction 7.23e-05, X_SOFT_LIMIT 0.135, COMMAND_DELAY 1, SENSOR_DELAY 0.7), with
INTEGRAL_INPUT = True in the instructor cartpole_env.py; 1.5M steps.
(The same training on the stiff 1.92e-4 friction failed the push test.)

Simulation results:
  evaluate_policy.py   100/100, lean 0.38 deg, |x| 43 mm (worst 101), 19/20 pushes
  compare_controllers  quiet lean 0.12 deg, |x| 2.9 mm, accel 0.34; kick margin 8
  zero error 1 deg     back to center in ~15 s (trained_example: parks 30 mm off)
  stiff pivot friction 3e-4: sways 12 mm at 0.46 Hz (trained_example 5-7 mm); the
                       model misses the real integral effect, so this is not decisive.

To run it: copy nn_policy.h into the firmware folder, upload (1.3.8), and copy
policy_weights.npz next to check_shadow.py for the shadow test.
