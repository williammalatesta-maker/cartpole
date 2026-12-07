RESIDUAL RL ON THE REAL CART-POLE (instructor extension, Dec 2026)

Step 2 of the sim-to-real plan: keep the balancing network (v3) frozen and train a
small second network, the residual, on data from the real cart-pole. The residual
adds a correction of at most RES_A_MAX = 2 m/s^2 to the network's command. It starts
at exactly zero, so round 1 runs v3 unchanged.

Files
  res_common.py      reward, inputs, residual shape: what PC and firmware share
  res_sim.py         the simulated cart running nn mode + residual, as firmware 1.4.1
  res_logs.py        a real log -> training transitions
  train_residual.py  TD3+BC: init (simulation warm-up), round (train on real logs), eval
  cart_residual.py   upload a residual, collect runs with it (or --sim, for testing)
Firmware 1.4.1: firmware/cartpole_fw/ (student sketch) and
instructor/firmware/cartpole_fw_solved/ (ready to flash), both with residual.h.

Before the first round
  1. In instructor/firmware/cartpole_fw_solved/, replace nn_policy.h with v3's
     (instructor/trained_friction_v3/nn_policy.h, NN_ID 5f492800) and config.h with your
     own, then flash it. It behaves as 1.3.9 until a residual is switched on.
  2. From cartpole_sim/instructor/residual_rl/:
       python train_residual.py init --base ../trained_friction_v3/policy_weights.npz --dir runs/v3res
     About 4 minutes. It warms the critic up in the simulation and saves a zero residual.

Each round (about 2-3 minutes on the cart, then a minute of training)
  3. python cart_residual.py collect --port COM5 --weights runs/v3res/residual.json --seconds 120
     Uploads the residual (checks res_id), turns it on with 0.5 m/s^2 exploration noise,
     switches to nn. Lift the pendulum to arm it. Kicks of 2-5 m/s^2 come every 3-6 s.
     If it falls, catch it and lift it again: the log keeps every armed stretch.
  4. python train_residual.py round --dir runs/v3res logs/res_<time>.csv --eval
     Prints how big the residual has become on the real states, and with --eval how
     base + residual does in the simulation.
  5. Score the new residual without noise (quiet hold + kick ladder, as compare_controllers.py):
       python cart_residual.py score --port COM5 --weights runs/v3res/residual.json
     Once, for the baseline: the same with --weights none (v3 alone).
     Compare the two: python ../../compare_controllers.py --report logs/compare_real_v3_*.json
     logs/compare_real_res*.json (sway, 5-20 Hz jitter, kick margin; v3 earlier: 0.97 mm,
     0.31, 6 m/s^2).
  Repeat 3-5 for 5-10 rounds (the test above used 5 x 2 min). Keep every round_N.json; go back to the best one.

Stop a round when
  * it falls more than v3 alone did in round 1, or kick margin drops: go back one round,
    and lower --alpha (more cautious) when you start the next run;
  * the residual's RMS on the real states passes about 1 m/s^2: it is no longer a
    correction.
"cmd":"res","on":0 (or cart_residual.py off) returns to v3 alone at any time.

Tested without hardware (simulation standing in for the cart, 7 Dec 2026)
  * residual.h in C matches res_common.res_forward to 4e-7, and res_id matches.
  * Transitions built from a log equal the simulation's own to 1e-8.
  * A pretend "real" cart with pivot friction 5e-4 (v3 sways 7.5 mm on it), 5 rounds
    of 2 minutes each, scored in the simulation without noise:
        alpha 2.5:  7.5 -> 7.1 mm   safe, barely moves
        alpha 10:   7.5 -> 5.4 mm   no falls, 10/10 kick runs survived   <- default
        alpha 30:   7.5 -> 14 mm    falls rose every round (1, 2, 10): unstable
    Plain TD3 (no BC term) went unstable the same way. So watch the falls per round:
    rising falls mean go back a round and lower alpha.
  * Jitter did not improve (0.20 -> 0.23 m/s^2): the reward still weights it lightly.

Sources: Fujimoto and Gu 2021, A Minimalist Approach to Offline RL (TD3+BC);
Ankile et al. 2025, Residual Off-Policy RL for Finetuning Behavior Cloning Policies.
