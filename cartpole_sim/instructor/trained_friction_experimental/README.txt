EXPERIMENTAL: balancing network fine-tuned on stiff pivot friction (2 Dec 2026)

What: trained_integral (6 inputs, needs firmware 1.3.8), fine-tuned 600k steps on
the reference model with stiff pivot friction (solreffriction 0.002 1), friction
randomized 1.5e-4..4e-4 N m (PIVOT_FRICTION), and the exploration noise held at a
small fixed spread (std 0.05) by finetune_low_noise.py:  python finetune_low_noise.py 0.05

Why: stiff pivot friction of ~3e-4 N m reproduces the real cart's sway in the model
(PID with the networks' gains: 10 mm at 0.48 Hz, real 8 mm at 0.48 Hz). Normal
training's exploration noise (std ~0.37) keeps the pivot from sticking, so training
never meets the friction. Small noise lets it.

Simulation, stiff friction 3e-4: sway 1.6-2.1 mm (trained_example 4.5-7.5 mm);
kdx/kpx 0.53 (trained_example 0.3). evaluate_policy: 100/100, lean 0.36 deg,
accel 0.70 m/s^2, but pushes only 3/20 (trained_example 20/20 on the same test).
Use it to test the friction explanation on the real cart-pole, not as the course network.
