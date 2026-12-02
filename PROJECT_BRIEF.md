# Cart-pole module: project brief

The state of the cart-pole course material as of 30 November 2026, for starting new
conversations without the full history.

Everything lives in the private GitHub repository `williammalatesta-maker/cartpole`:
`cartpole_sim/` (what students get, plus `instructor/`), `docs_build/` (the PDF build and
edit scripts) and this brief. A coding session can attach the repository and work on it
directly. For a chat project, upload this brief and the PDFs in
`cartpole_sim/documents/` as project knowledge.

## What it is

The cart-pole module of a high-school/university robotics course, sim-to-real. A cart on
a rail balances an inverted pendulum. Students:
- build it in MuJoCo and for real;
- check the model against the hardware;
- balance it with a PID controller, then with a neural network trained by reinforcement
  learning (PPO, Stable-Baselines3);
- deploy the network to the ESP32;
- try swing-up as a challenge.

**Hardware:**
- ESP32-WROOM.
- NEMA 17 stepper with a TMC2209 driver: STEP 4, DIR 5, EN 2, DIAG 15, UART 16/17.
- AS5600 magnetic encoder on I2C: SDA 21, SCL 22, 400 kHz.
- GT2 belt; 12.5 µm per microstep (`STEP_M`).
- USB serial at 921600 baud.
- Control loop at 200 Hz (5 ms).
- Soft limit ±100 mm.
- `V_MAX` 0.8 m/s; `A_MAX` and `STEP_ACCEL` 15 m/s².

The user's real pendulum has l_e = 0.2637 m (pivot to ball center 0.303 m).

## Conventions (always follow)

- US English spellings.
- **Numbering:**
  - Only the student guide's major sections are called "Steps" (Steps 1-14).
  - Everything else uses the numerical hierarchy ("Step 2, section 2.1" or just "section
    2.1"). Never other words such as "stage" or "stop".
  - The supporting guides carry their Step number: build 8, model verification 10, PID
    11, RL 12, RL deploy 13, swing-up challenge 14.
  - Companion documents have unnumbered headings: the PID step walkthrough, the firmware
    reference, the RL troubleshooting handout and the sim-to-real handout.
- Figures are numbered after their section (Figure 12.8.1-1).
- **House style:** reportlab PDFs, DejaVu fonts. Not wordy. Let students think for
  themselves: hints and questions, not answers.
- Deliver code as one zip with the full folder structure (top folder `cartpole_sim/`),
  not piecemeal.
- Student files have TODOs. Solutions are under `instructor/`: `cartpole_env.py`,
  `pid_balance.py`, `cartpole_swing_env.py`, `quantize_policy.py`, the solved firmware and
  `trained_example/`.

## Documents (`documents/`)

| Document | Contents |
|---|---|
| `cartpole_student_guide.pdf` | Steps 1-14 |
| `cartpole_build_guide.pdf` | Step 8 |
| `cartpole_model_verification.pdf` | Step 10: static measurements, free swing, stall test, speed steps |
| `cartpole_pid_guide.pdf` | Step 11: cascade PID, 4th-order pole placement |
| `cartpole_pid_step_walkthrough.pdf` | Companion to Step 11 |
| `cartpole_rl_guide.pdf` | Step 12 |
| `cartpole_rl_deploy_guide.pdf` | Step 13: export, quantization, shadow test, controller comparison |
| `cartpole_swingup_challenge.pdf` | Step 14 |
| `cartpole_firmware_reference.pdf` | Firmware 1.3.7 (companion) |
| `cartpole_rl_troubleshooting.pdf` | Companion |
| `cartpole_sim_to_real.pdf` | Companion: the ladder of tests, what goes where, delay, practical limits, longer rails |

**Editing PDFs.** Only some PDFs have a full build source in `cartpole_docs_build.zip`:
the firmware reference (`doc8`), the troubleshooting handout (`doc9`) and the sim-to-real
handout (`doc10`). The rest are edited in place with PyMuPDF (`pdfedit.py`: line
replacement, region splicing; `splice_*.py` are examples). One lesson from that: give
inserted fonts unique names (the `pe` prefix), or the text comes out garbled.

## Key design decisions and numbers

**PID (cascade).**
- Structure: θ_ref = −(Kpx·x + Kix·∫x + Kdx·v); a = Kp·e + Ki·∫e + Kd·ω; v_cmd += a·dt.
- Gains come from 4th-order pole placement: ω1 = 1.7·√(g/l_e) with ζ 0.7, and ω2 = ω1/6
  with ζ 0.9.
- For the user's pendulum: Kp 53.1, Kd 7.33, Kpx 0.162, Kdx 0.191. 54 / 6.5 is used in
  the tests.

**Network observation.**
- [x, v, θ + offset, ω, a_prev] × `OBS_SCALE`.
- Students' `_get_obs()` must match this exactly: the firmware, `nn_balance.py`, the fake
  cart-pole and the export all build it this way. `check_env.py` checks it.

**RL training (instructor solution).**
- Reward: 1 − 0.5(θ/0.2)² − 0.3(x/X_SOFT_LIMIT)² − 0.05a² − 0.5(a−a_prev)². −10 for a fall.
- **Mirror-symmetric actor** (`mirror_policy.py`: a tanh network with no biases, so
  π(−s) = −π(s)).
- Pushes during training: a kick (2-10 m/s², 100 ms) or a flick (0.3-1.5 rad/s) every
  1.5-3.5 s.
- Starts within 6°; 10 s episodes; zero error ±0.9° (`THETA_OFFSET`); 1.5M steps, about
  9 minutes.
- Test episodes start within 3° and have no pushes.
- Delay randomized by 0-1 extra 5 ms period.

**Example network against the PID (simulation).**

| | Network | PID |
|---|---|---|
| Kick margin | 12 m/s² | 8 m/s² |
| Recovery after kicks | 0.3-2.1 s | 0.7-0.9 s |
| Quiet lean | 0.12° | 0.09° |
| Zero error held | 1° (falls at 2°) | about 1.5° |

The network uses about twice the PID's acceleration and jerk. Swing-up caught by the
network: 48/50 (PID 49/50).

**Tried and not adopted:**
- an x integral or a θ average as an extra input (lopsided, or weaker kicks);
- a reward with |θ| and ω² terms;
- 0-20 ms delay randomization: no oscillation up to 15 ms, but kick margin 8, quiet lean
  0.25°, survival 97/100.

**Longer rails (simulation):**
- PID zero-error tolerance: 1° → 2.5° → 4° at ±100, ±200 and ±300 mm.
- The network reached 6° at ±300 mm, but only when the off-center reward was kept at a
  fixed 0.10 m scale. Dividing by `X_SOFT_LIMIT` made it worse.
- Kicks gain little beyond ±200 mm.

**Firmware 1.3.7:**
- version banner;
- kick command;
- `nnswing` mode with a PID or network catch;
- `THETA_TRIM` (upright zero error);
- delay settings `STEP_PLANNING_MS` (20, the library default), `STEP_TASK_MS` (4) and
  `ENC_SLOW_FILTER` (0). Both FastAccelStepper calls compile only when changed.

**Model settings in `cartpole.py`** (all 0 by default):
- `ENCODER_NOISE` (steps), measured by `test_noise.py`;
- `COMMAND_DELAY` (5 ms periods), measured by `compare_runs.py`;
- `SENSOR_DELAY` (5 ms periods), measured by `test_frequency.py` + `fit_frequency.py`.

The fake cart-pole has `--zero-error DEG` and `--view`.

## Open threads

- **30 Nov, delay measured on the real cart-pole** (velocity-step test against
  `instructor/reference_model/`): with the library defaults the steps followed a
  command 14 ms later than in the model; with `STEP_PLANNING_MS 4` and
  `STEP_TASK_MS 1` (now in the solved config.h) only 5 ms, no steps lost at 0.8 m/s.
  The swing matched within 5% with no extra lag, so the reference model is good.
  Upright zero: the AS5600 reads hanging and upright 2.69 deg away from 180 apart, so
  after zero_pend (hanging exact) the PID ran into the rail; THETA_TRIM 0.0470 in the
  solved config.h (0.0215 left +1.46 deg); check_shadow then read +0.05 deg, network vs
  PID correlation 0.96. Noise: none (0 steps RMS). Firmware 1.3.7: telemetry is sent
  per control step (n = step number); 1.3.6 timed it by the clock, so jitter skipped
  rows without a gap in n, which broke check_shadow's previous-action chain (8 of 3976
  rows "failed" the arithmetic check).
  Network on the real cart-pole: balanced but shook at 5.4 Hz (accel 1.39 m/s^2, 6x the
  PID). Frequency test: 3 ms sensor delay (5/7 match, all above fn). With 5 ms command +
  3-4 ms sensor delay the reference model reproduces it. cartpole.py SENSOR_DELAY now
  takes fractions; training randomizes it (-2..+3 ms around SENSOR_DELAY); instructor
  reward's off-center scale fixed at 0.10 m. New trained_example, trained on
  instructor/reference_model with COMMAND_DELAY 1, SENSOR_DELAY 0.7: calm (accel ~0.3)
  up to 10 + 4 ms in simulation; see instructor/reference_model/README.txt.
  Next: run the new network on the real cart-pole. Swing-up network not retrained.
  (Earlier note:) try the existing network on the real cart-pole (its training covers 0-5 ms);
  measure noise; then retrain on the reference model with COMMAND_DELAY = 1.

- **30 Nov: swing-up ran out of track and the PID got jerkier on the real cart-pole
  (firmware 1.3.3).**
  - Swing-up: the solved firmware's `swingup.h` used the placeholder pendulum, so it
    misjudged the swing's energy, arrived too fast and ran out of track. 1.3.7 uses the
    measured pendulum (m 54 g, L_CG 183.5 mm, I_pivot 2.609e-3 kg m^2, l_e 263 mm) and
    `E_AIM = 1.04`. Simulated with that pendulum, 90/90 swing-ups were caught and
    balanced; the placeholder numbers gave 0/90.
  - PID gains: designed gains for l_e 0.263 (53.1 / 7.32 / 0.163 / 0.075 / 0.191) were
    no better than 54 / 6.5 / 0.22 / 0.10 / 0.22 in simulation, so they are unchanged.
  - Jerkiness: likely causes are encoder noise (1 step RMS gives 3.4x the jerk in
    simulation; check `ENC_SLOW_FILTER` and `test_noise.py`), changed delay settings
    (`status`: plan_ms, task_ms, enc_filter), or per-cart `config.h` values
    (`HOME_END_X`, directions, `THETA_TRIM`) reset by a new `config.h`.
- Measured pendulum (student tester's notes): hub 7 g, rod 26 g (306 mm, 293.5 mm
  from the pivot axis to the rod's end), end ball 21 g (25 mm across, center 303 mm
  from the pivot), carriage 134.5 g. Reference cart HOME_END_X = 0.156 m (the default
  0.12 would home 36 mm off center; the swing-up's 71-78 mm excursion then passes the
  100 mm soft limit on the motor side). Reference cart PEND_DIR = -1; everything else
  in config.h at the defaults. Its travel is 156 mm to each end stop, so the solved
  config.h uses X_SOFT_LIMIT 0.135 (21 mm to stop from V_MAX). Simulated with the
  measured pendulum: swing-up 90/90 at both 0.10 and 0.135 (it uses up to 78 mm), PID
  kick margin 8 -> 10 m/s^2. The simulation files (cartpole.py, cartpole.xml) keep the
  placeholder 0.10 / 0.12. The solved firmware's config.h now has these values;
  1.3.7 prints the per-cart settings at startup and in `status`. Free swing: T0 1.0294 s, l_e 263.3 mm, damping
  7.03e-5, frictionloss 7.23e-5.

- **The real cart-pole shakes rapidly (about 4-6 Hz) with the network; the PID is
  fine.** Simulation shows that 10 ms of delay the model lacks causes exactly this,
  while a zero error only parks the cart off center. The suspect is FastAccelStepper's
  20 ms look-ahead. Next steps:
  1. measure the command delay (`test_velocity_step.py` + `compare_runs.py`);
  2. try `STEP_PLANNING_MS 4` and `STEP_TASK_MS 1`;
  3. measure again, and put what's left in `COMMAND_DELAY` / `SENSOR_DELAY`;
  4. retrain.

  Also run `check_shadow.py` for the zero error.
- None of the new sim-to-real tests (noise, frequency, delays) or firmware 1.3.7 has run
  on real hardware yet. They were checked in simulation and through `fake_cartpole.py`.
- Possible guide change: tell students to keep the off-center reward scale fixed
  (0.10 m) if the track changes.
- Offers not yet taken up: retrain the swing-up network for longer rails or a shorter
  pendulum.

- 2026-12-01: added `test_pivot.py` (pivot static/moving friction from hanging swings), checked on an ideal dry-friction pendulum (moving friction within 1%, holding band reads ~80% of true) and MuJoCo (moving friction exact; MuJoCo's soft friction creeps so its band reads low).
- 2026-12-01: real PID sway depends on kix (0.05: 9.3 mm, 0.10: 3.4 mm, 0.15: 0.6 mm RMS after settling); the model shows none of this even with stiff pivot friction. Added `test_rail.py` to look for a position-dependent angle error (rail tilt/bow), the leading suspect. kix 0.15 pending a kick-margin check on the real cart.
- 2026-12-01: `test_rail.py` on the real cart: flat (slope −0.015°/100 mm, bow 0.03°), so rail tilt is ruled out. Real kick ladder with kix 0.15: margin 8 m/s² (failed at 10 by the rail), same as before; sim margin 8 at both kix. Solved PID now kix 0.15 (`instructor/pid_balance.py`, solved `balance_pid.h`); the guides still quote 0.10 as the worked example.
- 2026-12-01: optional 6th network input `int_x` (integral of x, clamp ±0.5 m·s like the PID's I_MAX), `INTEGRAL_INPUT` in the instructor `cartpole_env.py` (default False). Shared builder `nn_inputs.py` used by fake_cartpole, compare_controllers, nn_balance; check_shadow reads the firmware's `ix` telemetry. Firmware 1.3.8 computes int_x when nn_policy.h has NN_OBS 6 (reset on entering nn, arming, handover, shadow on). Not compiled here (no ESP32 toolchain reachable). PID guide 11.6.4 table: row on raising Kix for a slow real-only sway.
- 2026-12-01: `instructor/trained_integral/`: 6-input network (int_x), trained on the soft-friction reference model; sim passes evaluate (100/100, 19/20 pushes), kick margin 8, removes zero-error offset; in stiff-friction sim it sways more than trained_example (12 vs 5-7 mm) but the sim misses the real kix effect. Awaiting a real-cart test.
- 2026-12-02: real PID with the networks' position gains (kpx 0.5, kdx 0.16, kix 0.08) sways like the networks (8.0 mm at 0.48 Hz): the cause is the network's position loop (kdx/kpx 0.3 vs the PID's 1.0). Added `network_gains.py` (network's equivalent PID gains), `instructor/lqr_reward.py` (LQR from reward weights: predicts the networks' kpx 0.53), and `W_SPEED` (capped cart-speed penalty, default 0) in the instructor env; LQR says W_SPEED 0.3 gives kpx 0.21, kdx 0.27. Raising gamma stiffens kpx (wrong direction).
- 2026-12-02: stiff pivot friction 3e-4 reproduces the real sway (PID with network gains 10 mm @0.48 Hz vs real 8 @0.48; network 7.6 mm; PID kix .15 calm). Backlash (fast chatter) and slow disturbances (wrong trend) do not. Training's exploration noise (std ~0.37) unsticks the pivot, so friction training failed; low fixed noise (0.05) fine-tune cuts sim sway to ~2 mm and kdx/kpx to 0.53 but loses pushes (3/20): `instructor/trained_friction_experimental/` for a real-cart test.
- 2026-12-02: real test of trained_friction_experimental (ee61b01a): slow sway 0.5 mm (was 7.1; PID 0.6) — friction explanation confirmed on hardware. Jitter at 5–6 Hz up (accel 0.46 m/s² in 5–20 Hz vs 0.25–0.29 before, PID 0.10). Next: fine-tune for less jitter and keep pushes.
- 2026-12-02: instructor env settings W_JERK, SENSOR_DELAY_SPREAD. `instructor/trained_friction_v2/` (0d5031b5): fine-tune of the experimental net with W_JERK 2.0, wider sensor-delay spread; sim: sway 1.7 mm, jitter 0.25 (exp. 0.29, trained_example 0.21), evaluate 100/100, pushes 18/20. Awaiting real test.
- 2026-12-02: W_EFFORT setting. Effort 0.2/0.5 fine-tunes soften kp to 60-65 (jitter 0.19-0.22) but sway returns and pushes fail. Gentler, rarer training pushes (KICK_A 2-6, FLICK 0.3-1.0, PUSH_EVERY 3-7): `instructor/trained_friction_v3/` (5f492800): kp 60, kd 11.5, kdx/kpx 0.79, sim sway 1.7 mm, accel 0.52, pushes 17/20. Jitter tracks kd. Awaiting real test (v2 and v3).
