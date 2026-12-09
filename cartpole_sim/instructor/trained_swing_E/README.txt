Swing net E: swing net C fine-tuned with ONLY a rail-margin penalty (9 Dec 2026)

Why: D (C + rail margin + still-cart-near-top + catch bonus) used 112 mm on the
real cart as planned, but in 1 of 2 real runs it entered the catch window nearly
stalled (8.5 deg, 0.2 rad/s) and v3 dropped it. E keeps only the rail term:
  rail margin: 0.5 * ((|x| - 90 mm) / 45 mm)^2 past 90 mm
Fine-tune: ft_swing.py from trained_swing_C/swing_model.zip, 2M steps, PPO lr 1.5e-4, final_model.zip.
Env copy included (damping x3.5-7, PIVOT_FRICTION 1e-4..4e-4, E_TARGET 1.03).

Sim at damping x5, v3 balancer catching, 30 randomized 15 s runs:
          success  swing max |x|   catch t / |omega|   arrivals < 0.5 rad/s
  C       17/30    126-130 mm      2.9 s / 1.39        3/25
  D       19/30    112-113 mm      3.4 s / 1.32        1/22
  E       24/30    111-113 mm      3.6 s / 1.31        3/30
Caveat: the sim did not flag D's stalled arrival either, so the real cart decides.

Real: C 1/1 (129 mm). D 1/2 (112 mm; miss = stalled arrival, v3 let go).
REAL E (nnswing_real_20261209_174527.csv): success, 1 of 1. Board outputs match
  these weights (median diff 6e-7). Caught at 2.57 s at 1.48 rad/s. Largest |x|
  during the swing 112 mm (C 129). v3 then balanced 27 s: max |x| 20 mm,
  x 4.0 mm RMS (0.2-0.7 Hz sway 2.6 mm; C's run 2.2, D's 6.2), lean 0.26 deg RMS.
First weight of SW_W1: 9.38794389e-02f  (C 1.28030822e-01f, D 8.06212574e-02f)
