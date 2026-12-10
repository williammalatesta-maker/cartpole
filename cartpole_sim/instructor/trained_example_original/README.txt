THE ORIGINAL COURSE NETWORK (until 10 Dec 2026)   NN_ID cf3e7600, 5 inputs

The balancing network that was trained_example/ and in the solved firmware until
trained_friction_v3 replaced it. Trained with the instructor cartpole_env.py defaults
(soft pivot friction, W_JERK 0.5); reference_model/README.txt has its results.
On the real cart-pole it sways 7.6 mm at 0.4 Hz (pivot friction), with 5-20 Hz
jitter 0.25-0.29 m/s^2. Kept for comparison and for the 5-input student path.

Its swing-up network (swing_model.zip, swing_weights.npz, nn_swing.h,
swing_test_vectors.h) is here too: trained on the PLACEHOLDER pendulum, it spins
over the top on the real cart-pole (9 Dec 2026).
