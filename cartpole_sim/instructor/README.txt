INSTRUCTOR NOTES (remove this folder before handing out)
========================================================

FILES
  Files students finish (copy over the student file of the same name):
  cartpole_template.xml     The template filled in with the student guide's
                            snippets (sections 4.4-4.7); simulates identically to
                            cartpole.xml (checked: zero difference)
  pid_balance.py            Complete BalancePID (replaces the student TODO version)
  cartpole_env.py           Complete _get_obs() and _reward()
  swingup.py                A working SwingUp (energy pumping)
  cartpole_swing_env.py     Complete _reward() for the RL swing-up track (14.9)
  firmware/balance_pid.h    Complete firmware controller with the worked gains below
  firmware/swingup.h        C version of swingup.py

  Exercise solutions (new files; run them from the main folder, see below):
  pump.py                   Student guide "pump it up" (--no-viewer: text only)
  move_cart.py              Student guide "a gentler move": go_to with an
                            acceleration limit (--a-max, --no-viewer)
  quantize_policy.py        Deployment guide "quantize it yourself" (--sweep)

  A ready-to-flash firmware:
  firmware/cartpole_fw_solved/   The full sketch with the solved balance_pid.h,
                            swingup.h, the trained_example balancing network
                            and the trained_swing_C swing-up network. Open
                            cartpole_fw_solved.ino in the Arduino IDE. Good for
                            checking the hardware before students' code exists.
                            Retrain and re-export once the model is verified.

  trained_example/          A network trained on the PLACEHOLDER model:
      best_model.zip, policy_weights.npz, nn_policy.h, policy_test_vectors.h,
      eval_episode.png
    and a swing-up network (train_policy.py --swing, 3M steps, seed 1):
      swing_model.zip, swing_weights.npz, nn_swing.h, swing_test_vectors.h
      Superseded on the real cart-pole by trained_swing_C (trained on the
      measured pendulum), which the solved firmware now uses; see also
      trained_swing_D and trained_swing_E (less rail).
      In the simulation with the PID of section 11.4 catching it:
      python evaluate_swing.py --weights instructor/trained_example/swing_weights.npz
          --pid instructor/pid_balance.py  -> 49/50 caught and balanced,
          caught after 3.6 s on average. With --catch nn (the balancing
          network catches it): 48/50; both failures reached the rail after the catch.
    Good for checking the export/shadow/deploy pipeline. Retrain after the
    model verification guide before trusting it on the real cart-pole.

Run a solution from the main folder without copying it, e.g.
    python instructor/pid_balance.py --plot      (or --push, --gains ..., ...)
    python instructor/swingup.py   python instructor/pump.py   python instructor/move_cart.py
To hand a student file back working, copy the solution over the student file.

HARDWARE VERSION
  PC link: USB serial only (921600 baud, JSON lines). The firmware's WiFi/UDP
  code is still there behind USE_WIFI 0 and is not used in the course.
  NEMA 17 stepper + TMC2209 (STEP/DIR from the ESP32 via FastAccelStepper,
  UART for setup, StallGuard on DIAG for homing). Cart position = counted steps;
  only the pendulum has an encoder. The earlier BLDC/SimpleFOC version is in
  archive/bldc_simplefoc/ (not maintained).

THE STEPPER MODEL (cartpole.xml + cartpole.py)
  A <general> actuator with an affine bias is a spring-damper pulling the cart
  toward the commanded step position: kp = 60000 N/m, kv = 230 N s/m (about
  60 Hz, zeta 0.7 with the 0.43 kg moving mass). Softer than a real stepper,
  so 1 ms physics steps stay stable; tracking error is a few tenths of a mm.
  Force limit: F_hold = 50 N below 0.15 m/s, F_hold * 0.15 / v above (PLACEHOLDER).
  If the force needed exceeds the limit and the error passes 2 full steps,
  steps are lost; above PULL_IN_SPEED (0.06 m/s) the motor drops out of step
  completely and the cart coasts until the step rate falls below it. The ESP32
  never knows: x and v are what the steps say. CartPole.lost_m keeps score.
  Step generator: ramps to each speed at STEP_ACCEL = 15 m/s^2 (= A_MAX).

WHAT WAS VERIFIED (and what was not)
  * Model, scene, CartPole class, move script, viewer scripts: run in MuJoCo 3.x.
    The XML snippets in the student guide, typed into cartpole_template.xml, give
    a model identical in behavior to cartpole.xml (checked numerically).
  * Pendulum period in sim 0.899 s vs theory 2*pi*sqrt(2L/3g) = 0.901 s.
  * Model verification: a stand-in cart-pole (pivot friction x3, stepper 45 N /
    0.14 m/s) was tested with every script. fit_swing.py recovered the pivot
    friction; fit_stall.py found 76 N / 0.09 m/s: the high-speed force
    (F_hold x v_c, 6.8 vs 6.3 N m/s) is right; the holding force itself is only
    loosely pinned down because nothing skipped at 0.2 m/s. After the fits, the
    speed-step test matched to 0.14 deg RMS swing.
    fit_stall.py takes about 1-3 minutes (it replays every move per candidate).
  * PID (worked gains): balances on the stepper model with a 1 rad/s flick,
    one extra 5 ms delay, a 15% heavier pendulum, a 1 deg zero error and all
    of these together; never skips steps. 20/20 in the RL push test.
  * RL: trained with train_policy.py (mirror-symmetric actor, mirror_policy.py;
    log_std_init -1.0, 1.5M steps, pushes on), about 9 minutes on 2 CPU cores.
    evaluate_policy.py: 100/100 survival, RMS lean 0.35 deg, max |x| 33 mm
    (worst 66), RMS accel 0.56 m/s^2, 20/20 pushes, export 1.8e-7.
    C test (gcc, test_policy.c) matches to 1.2e-7.
    compare_controllers.py --sim against the PID (kp=54 kd=6.5): kick margin
    12 vs 8 m/s^2, recovery 0.3-2.1 s (PID 0.7-0.9 s up to 8), quiet RMS lean
    0.12 vs 0.09 deg, but about twice the PID's acceleration and jerk.
    Encoder zero error in the simulation, 20 s from a cold start: holds 1 deg,
    1.5 deg on one side, falls at 2 deg (the PID also falls between 1.5 and 1.75).
    Above ~1 deg it parks off center; set THETA_TRIM (check_shadow.py measures it).
    Tried and not adopted:
      - plain actor (with biases), same training: kick margin 10, recovery
        3.6-3.9 s, quiet 0.35 deg; held 2 deg zero error, parked 45 mm off.
      - x integral or a 1 s average of theta as a 6th input: lopsided without
        the mirror actor; with it, held 1.5 deg both ways but kick margin 8.
      - reward with |theta| and omega^2 terms: quieter, less zero-error margin.
    Before the pushes (600k steps, 5 s episodes, starts within 3 deg) the same
    reward gave kick margin 6 and fell at about 1.5 deg zero error.
    NOTE: with the earlier log_std_init -0.5 the stepper version trained badly
    (11/20 pushes, actions never above 0.37): the stepper carries out every
    exploration jolt at once, unlike the old BLDC speed loop, which smoothed it.
  * Quantization (same network, 100 randomized episodes with flicks):
    float 100/100 1.08 deg; int8 100/100 1.08; int6 100/100 1.06; int4 100/100 1.59.
  * fake_cartpole.py (--port fake, real time): StallGuard-style homing from 30 mm off
    center in about 6-7 s; lost-step check via home "err" detected a 78 mm loss;
    run_real_controller.py pid --shadow: 20 s balanced, check_shadow PASS (0 diff);
    nn mode: 15 s balanced, RMS lean 0.20 deg; swing mode with homing: caught
    after 7.3 s, balanced to the end.
  * Firmware: written for FastAccelStepper 0.33 and TMCStepper 0.7.3; every
    library call was checked against those libraries' headers, and cartpole_fw.ino
    compiles for syntax against stand-in Arduino/ESP32 headers. It has NOT been
    built with the ESP32 toolchain or run on hardware. StallGuard needs tuning
    (STALL_THRESHOLD) and the TMC2209 board's UART wiring varies by vendor.
  * Encoder diagnostics (enc, enc watch, status "enc"/"magnet", refusal of
    pid/nn/swing/zero_pend and the "encoder" fault) were run against a stand-in
    AS5600 on the PC: missing chip, no magnet, weak magnet, and unplugging it
    while pid ran (fault within 20 ms, recovers when plugged back in).

WORKED NUMBERS (placeholder model, l_e = I/(m l_cg) = 0.2018 m)
  Fall rate p = sqrt(g/l_e) = 6.97 1/s.
  Pole placement: w1 = 12 rad/s (1.7 p), z1 = 0.7; w2 = 2 rad/s, z2 = 0.9
    Kp = 54.3   Kd = 6.55   Kpx = 0.218   Kdx = 0.222   (rounded: 54, 6.5, 0.22, 0.22)
    Kix = 0.10, Ki = 0. pid_poles.py gives -8.53 +/- 8.46j and -1.78 +/- 0.93j.
  1 deg zero error with Kix = 0 parks the cart about 76 mm off center.
  Angle loop alone: stands up, then runs into the soft limit after about 1 s.
  Force budget at 0.8 m/s (placeholder): 50 * 0.15 / 0.8 = 9.4 N; moving mass
  0.43 kg -> about 20 m/s^2 minus friction. The stall test skips at 30 m/s^2.

  RL reward used:  1 - 0.5 (th/0.2)^2 - 0.3 (x/0.1)^2 - 0.05 a^2 - 0.5 (a - a_prev)^2,
  -10 on a fall. Without the last term the network's commands chatter more
  (RMS 0.70 vs 0.65 m/s^2 in the same flick test); both passed every check.
  Training: starts within 6 deg, 10 s episodes, a kick (2-10 m/s^2, 100 ms) or a
  flick (0.3-1.5 rad/s) every 1.5-3.5 s; test episodes start within 3 deg, no pushes.
  Test-episode length: 160k ~2 s, 200k ~4 s, full 10 s first at 240k, dip at
  320k (~8 s), full 10 s from 360k (a single fall in 10 at 560k and 1,160k).

SIMULATION-FIRST ROUTE (WIDE_RANDOMIZATION = True)
  Tested with pushes, 1.5M steps: evaluate_policy.py with wide ranges 97/100,
  RMS lean 0.60 deg, max |x| 45 mm (worst 94), 15/20 pushes: weaker; train longer.
  The trained_example network was trained with the NORMAL ranges.

HOMING
  Firmware: StealthChop at HOME_CURRENT_MA (300 mA), 30 mm/s toward the HOME_DIR end
  (-1 motor end, the default; +1 idler end);
  SG_RESULT is read every 20 ms and a stall is STALL_CONFIRM (3) readings in a
  row at or below 2 x STALL_THRESHOLD (DIAG pulses are only reported, unless
  DIAG_STOPS_HOMING is 1). Tune with "sg" and "home <mm/s> <mA>" in the Serial
  Monitor; a stiff spot on the rail near the homing end can trip it early (try HOME_DIR +1). The reply's "err" = step-count error at the stop (0 on the
  first homing after power-up). Simulation (fake_cartpole.py): the stepper's
  force is scaled to 30% and the first skipped step counts as the stall; it
  reports err about -0.8 mm when nothing was lost (the spring compresses before
  slipping), so test_stall.py treats > 2 mm as lost steps.

SWING-UP CHALLENGE (instructor/swingup.py, instructor/firmware/swingup.h)
  Energy pumping, |a| = 1.4 m/s^2 shrinking near an energy aim of 1.08 x the
  upright energy, centering spring/damper kx = 10, kv = 4, push-then-pull start
  pulse, handover at 0.15 rad. Stepper model: caught at 7.3 s, max |x| 56 mm,
  balanced to the end. The C version matched the Python version exactly
  (checked on the earlier model; the code is unchanged).

EXERCISE ANSWERS (short)
  Student guide, "check your model":
    1. Toward +x: the nudge is +0.02 rad, and positive theta leans toward +x.
    2. T = 2 pi sqrt(2 * 0.30 / (3 * 9.81)) = 0.90 s, matching the viewer.
    3. The stepper holds the cart (its spring force, up to 50 N, far more than
       the pendulum's push). With forcerange="-0.001 0.001" the cart moves about
       13 mm as the pendulum falls. forcerange="0 0" does NOT switch it off:
       with autolimits, a zero range means "no limit" (forcelimited is false).
  Student guide, "pump it up" (pump.py): v_cmd = c * wrap_angle(theta - pi), so
    the cart acceleration is c * omega: in step with the swing. c < 0 damps the
    swing instead. The cart moves about c * phi / w (w = 7 rad/s), so the 40 mm
    limit at 30 deg means c <= 0.54. c = +0.5 plus a centering term -2 * x:
    30 deg at 2.2 s, cart within 32 mm, 33 deg after stopping. Needs a small
    start kick (from exactly hanging, phi = 0). c = +2 pumps hard but swings the
    cart about 150 mm.
  Student guide, "a gentler move" (move_cart.py): limiting the command to
    1 m/s^2 barely helps (swing left 7.8 -> 7.5 deg, 20.1 -> 19.7 deg): a
    0.15 s ramp is short next to the 0.9 s swing period. A ramp lasting one
    period (0.167 m/s^2 at 0.15 m/s) leaves 1.3 / 0.4 deg. Good discussion point.
  RL deployment guide, "quantize it yourself" (quantize_policy.py --sweep, same
    network, 50 flicked episodes): 8/6/5/4 bits all 50/50 (lean 1.08 / 1.06 /
    1.17 / 1.59 deg, float 1.08); 3 bits 0/50 (balances undisturbed, but the cart
    hits the rail after the first flick). One layer alone at 3 bits: W1 3/50,
    W2 and W3 50/50: the first layer is the most sensitive.
  Model verification guide, "why the period": equally hard. The falling rate depends only
    on l_e, and the same period means the same l_e.
  RL guide, "write _reward()": with the weights above, theta 0.05, x 0.03, a 0.1
    steady: 1 - 0.5*0.0625 - 0.3*0.09 - 0.05*0.01 - 0 = 0.94. Comfortably above 0.
  Swing-up challenge, "before you code":
    1. Hanging: -m g l = -0.0589 J; upright: +0.0589 J; through the bottom at
       5 rad/s: 0.5 * 1.211e-3 * 25 - 0.0589 = -0.044 J.
    2. Toward -x. Hanging, cos(theta) = -1, and the bob moving toward +x means
       omega < 0, so omega*cos(theta) > 0 and a must be negative.
    3. Energy is added a little on every swing (resonance), like pumping a swing.

Sim-to-real tools (cartpole_sim_to_real.pdf), checked in the simulation only:
  * test_frequency.py / fit_frequency.py recover an injected 15 ms angle delay
    exactly (SENSOR_DELAY = 3 then matches 7/7), and flag a 20% longer rod as a
    natural-frequency mismatch (and then refuse to estimate delay).
  * compare_runs.py recovers an injected 10 ms command delay (COMMAND_DELAY = 2).
  * test_noise.py reads back ENCODER_NOISE = 0.8 as 0.85 steps.
  None of them has been run on the real cart-pole yet.

Longer rails (simulation; network retrained per track; PID 54/6.5):
  soft limit   PID kick / zero error    network kick / zero error
  +-100 mm      8 / 1 deg                12 / 1 deg
  +-200 mm     12 / 2.5 deg              (8 / 1 deg, reward scaled to the track)
  +-300 mm     12 / 4 deg                12 / 6 deg (off_center scale kept at
                                          0.10 m, THETA_OFFSET 0.035); with the
                                          reward scaled to the track: 10 / 1 deg
  Every run ended at the rail. Kicks above 12 m/s^2 exceed V_MAX (0.8 m/s).
  The swing-up already reaches the +-100 mm limit (evaluate_swing: 101 mm).
