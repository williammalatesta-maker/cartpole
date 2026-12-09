SWING NET C: swing-up network for the reference cart-pole (9 Dec 2026)
In the solved firmware (firmware/cartpole_fw_solved/nn_swing.h).
First weight of SW_W1: 1.28030822e-01f (trained_example: a different value).

WHY
trained_example's swing-up network was trained on the PLACEHOLDER pendulum. On
the real one it over-pumps: over the top at ~5 rad/s, the catch (< 1.5 rad/s)
never takes over. Retrained on the measured model it fell ~20 deg short on the
real cart instead: big swings lose energy like ~5x the free-swing pivot damping
(7.03e-5 N m s), probably air drag on the end mass.

RECIPE (train_policy.py --swing, 5M steps, models/swing/best_model.zip)
  reference_model/cartpole.xml + scene.xml copied into cartpole_sim/,
  the instructor cartpole_env.py and pid_balance.py, and this folder's
  cartpole_swing_env.py; in cartpole.py X_SOFT_LIMIT 0.135, COMMAND_DELAY 1,
  SENSOR_DELAY 0.7; in cartpole_env.py PIVOT_FRICTION = (1e-4, 4e-4);
  in train_policy.py SWING total=5_000_000.
  cartpole_swing_env.py differs from the instructor one in two places:
  pivot damping x uniform(3.5, 7) at each reset, and energy target E_TARGET 1.03.
  (A 1-8x damping range did worse: 12/20 at x5.)

SIM, 20 randomized swing-ups each, PID catching:
  damping x3.5: 3/20   x5: 11/20   x7: 14/20   (catch at ~3 s, 1.1-1.4 rad/s)
  v3 balancer catching, x5, 30 runs: 17/30. Swing max |x| 126-130 mm.

REAL CART-POLE (nnswing_real_20261209_164603.csv): success, 1 of 1.
  nnswing + trained_friction_v3 catching ("nnswing nn"). Caught at 2.84 s at
  1.43 rad/s. Largest |x| during the swing 129 mm (soft limit 135).
  v3 then balanced 27 s: max |x| 24 mm, lean 0.26 deg RMS, x 4.4 mm RMS.
  The first all-RL swing-up and balance on the real cart.
  For comparison, the hand-written swingup.h with E_AIM 1.15 (1.04 falls short
  on this cart) + v3 catching: caught at 8.1 s, largest |x| 74 mm.
