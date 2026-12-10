COURSE NETWORK (since 10 Dec 2026)   NN_ID 5f492800, 6 inputs, needs firmware 1.3.9

The balancing network: a copy of trained_friction_v3 (recipe and finetune.py there).
It has the 6th input int_x (nn_inputs.py), so evaluate or watch best_model.zip with
the instructor cartpole_env.py settings from trained_friction_v3/README.txt
(INTEGRAL_INPUT = True). The firmware and check_shadow.py need nothing extra.
The previous 5-input network is in trained_example_original/.

Real cart-pole, 3 Dec 2026 (firmware 1.3.9, shadow check PASS), same-day PID beside it:
                      sway        jitter 5-20 Hz   kick margin
  this (v3)           0.97 mm     0.31 m/s^2       6 m/s^2 (rail on the second 8)
  PID, kix 0.15       0.6-0.85    0.10             8
  original (cf3e7600) 7.6         0.25-0.29        8
It removes the 0.4 Hz pivot-friction sway. Its jitter, about 3x the PID's, was left
as it is: in simulation it comes from the network reacting to the AS5600's 1-step
flicker, and the networks that cut it (trained_friction_v4, branch add-trained-friction-v4, W_JERK 50: real
jitter 0.10) let the sway come back (6.3 mm).

SWING-UP NETWORK: swing net E (swing_model.zip, swing_weights.npz, nn_swing.h,
swing_test_vectors.h). Its recipe and env copy are in trained_swing_E/ (branch
swing-nets-cde). Trained on
the reference model with big-swing damping x3.5-7, then fine-tuned with a
rail-margin penalty past 90 mm. Real cart-pole, 9 Dec 2026 (nnswing, this
balancing network catching): 1 of 1, caught at 2.57 s at 1.48 rad/s, largest |x|
112 mm during the swing, then balanced 27 s (x 4.0 mm RMS). Sim at damping x5:
24/30. One real run only: run it a few more times before relying on it.
