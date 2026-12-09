Swing net D: swing net C fine-tuned to use less rail (9 Dec 2026)

C (trained_swing_C) worked on the real cart (nnswing + v3 catch) but reached
129 mm of the 135 mm soft limit, all in the first second of pumping.
D = C fine-tuned 2M steps (ft_swing.py, PPO lr 1.5e-4, final_model.zip) with three
reward terms added in cartpole_swing_env.py (copy included):
  rail margin: 0.5 * ((|x| - 90 mm) / 45 mm)^2 past 90 mm
  still cart near the top: 0.3 * cos(theta)^4 * min((v/0.15)^2, 4)/4
  +0.5 bonus while catchable()
Everything else as C (damping x3.5-7, PIVOT_FRICTION 1e-4..4e-4, E_TARGET 1.03).

Sim, v3 balancer catching, 15 s runs, 30 randomized swing-ups each:
                     damping x4    x5.5     swing max |x|
  C                  8/30          21/30    126-130 mm (real: 129)
  D                  11/30         21/30    112-113 mm
Catch reach rate at x5 (20 runs): C 15/20, D 12/20 (noisy); D arrives a bit
slower (1.24 vs 1.39 rad/s at x5.5). Most failures are the balancer reaching
the rail after the catch, not the swing-up.

First weight of SW_W1: 8.06212574e-02f  (C: 1.28030822e-01f)
