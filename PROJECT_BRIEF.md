# Cart-pole module: project brief

The state of the cart-pole course material as of 3 December 2026, for starting new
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

Estimated student time: about 40-60 hours (not yet timed with a student).

**Hardware:**
- ESP32-WROOM.
- NEMA 17 stepper with a TMC2209 driver: STEP 4, DIR 5, EN 2, DIAG 15, UART 16/17.
- AS5600 magnetic encoder on I2C: SDA 21, SCL 22, 400 kHz.
- GT2 belt; 12.5 µm per microstep (`STEP_M`).
- USB serial at 921600 baud.
- Control loop at 200 Hz (5 ms).
- `V_MAX` 0.8 m/s; `A_MAX` and `STEP_ACCEL` 15 m/s².
- Student defaults: soft limit ±100 mm, `HOME_END_X` 0.12 m.

**Reference cart (the user's; solved `config.h`, `instructor/reference_model/`):**
- Pendulum: hub 7 g, rod 26 g, end ball 21 g at 303 mm; m 54 g, L_CG 183.5 mm,
  I_pivot 2.609e-3 kg m², l_e 263 mm. Cart (carriage) 134.5 g.
- `HOME_END_X` 0.156 m (156 mm to each end stop), `X_SOFT_LIMIT` 0.135, `PEND_DIR` −1.
- `STEP_PLANNING_MS` 4, `STEP_TASK_MS` 1 (command delay 14 → 5 ms), `ENC_SLOW_FILTER` 0.
- `THETA_TRIM`: the AS5600 reads hanging and upright about 2.7° from 180° apart, so a
  trim is needed after `zero_pend`. It was 0.0470 rad; the user re-trimmed after fitting
  a pivot spacer (the value is in their local `config.h`).
- Model delays: `COMMAND_DELAY` 1, `SENSOR_DELAY` 0.7 (5 ms periods).
- Pivot friction (`test_pivot.py`): about 1.8-1.9e-4 N·m moving friction, no stiction at
  the bottom. It acts like about 3e-4 N·m near upright. The reference model has
  frictionloss 1.92e-4 with `solreffriction="0.002 1"` (stiff); MuJoCo's default friction
  is soft and creeps, and misses the effects below.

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
- **House style:** reportlab PDFs, DejaVu fonts. Not wordy; overviews hit the high points.
  Let students think for themselves: hints and questions, not answers.
- **Explanations to the user:** short, main point and structure first.
- **Delivery:** commit and push every change to the repo with a description. Zips on
  request: `cartpole_sim_complete.zip` (top folder `cartpole_sim/`) and
  `cartpole_docs_build.zip`.
- Student files have TODOs. Solutions are under `instructor/`. Keep `instructor/` out of
  anything given to students.

## Documents (`documents/`)

| Document | Contents |
|---|---|
| `cartpole_student_guide.pdf` | Steps 1-14 |
| `cartpole_build_guide.pdf` | Step 8 |
| `cartpole_model_verification.pdf` | Step 10 |
| `cartpole_pid_guide.pdf` | Step 11: cascade PID, pole placement; 11.6.4 table has a row on raising Kix for a slow real-only sway |
| `cartpole_pid_step_walkthrough.pdf` | Companion to Step 11 |
| `cartpole_rl_guide.pdf` | Step 12 (13 pages): 12.1.1 process overview, 12.4 "Choosing the weights", 12.8 gamma horizon |
| `cartpole_rl_deploy_guide.pdf` | Step 13: 13.7 zero check, with "After any reassembly" steps |
| `cartpole_swingup_challenge.pdf` | Step 14 |
| `cartpole_firmware_reference.pdf` | Firmware 1.3.9 (companion) |
| `cartpole_rl_troubleshooting.pdf` | Companion |
| `cartpole_sim_to_real.pdf` | Companion: test ladder, delay, practical limits, longer rails |

**Editing PDFs.** Full build sources exist only for the firmware reference (`doc8`), the
troubleshooting handout (`doc9`) and the sim-to-real handout (`doc10`); the others have
had later edits spliced in, so edit them in place with PyMuPDF (`pdfedit.py`: line
replacement, region splicing; `splice_*.py` are the record of each edit). Give inserted
fonts unique names (the `pe` prefix), or the text comes out garbled.

## Controllers and training

**PID (cascade):** θ_ref = −(Kpx·x + Kix·∫x + Kdx·v); a = Kp·e + Kd·ω; v_cmd += a·dt.
Solved gains kp 54, kd 6.5, kpx 0.22, **kix 0.15** (was 0.10), kdx 0.22. On the real cart,
standing-still sway vs kix: 0.05 → 9.3 mm, 0.10 → 3.4 mm, 0.15 → 0.6 mm RMS; kick margin
8 m/s² unchanged. Swing-up uses the measured pendulum (`E_AIM` 1.04).

**Network inputs:** [x, v, θ + offset, ω, a_prev], optionally a 6th, `int_x` (integral of
x, clamped ±0.5 m·s like the PID's), all × `OBS_SCALE`. Built one way everywhere by
`nn_inputs.py`; firmware ≥ 1.3.8 adds `int_x` when `nn_policy.h` has `NN_OBS 6`.

**Instructor `cartpole_env.py` settings** (defaults reproduce the original 5-input network, now `trained_example_original`):
`INTEGRAL_INPUT` False, `PIVOT_FRICTION` None, `W_CENTER` 0.3, `W_SPEED` 0, `W_EFFORT`
0.05, `W_JERK` 0.5, `SENSOR_DELAY_SPREAD` (−0.4, 0.6), `KICK_A` (2, 10), `FLICK_OMEGA`
(0.3, 1.5), `PUSH_EVERY` (1.5, 3.5). Reward: 1 − 0.5(θ/0.2)² − W_CENTER(x/0.1)² −
W_SPEED·min((v/0.2)², 1) − W_EFFORT·a² − W_JERK(a − a_prev)²; −10 for a fall.
Mirror-symmetric actor (`mirror_policy.py`). 1.5M steps, gamma 0.99 (≈0.5 s horizon).

**Tools:** `network_gains.py` (a network's equivalent PID gains; kdx/kpx is the key
ratio), `instructor/lqr_reward.py` (LQR gains from reward weights; it predicted the
networks' kpx but not what PPO learns from weight changes), `test_pivot.py` (pivot
friction), `test_rail.py` (rail tilt/bow; the reference cart's is flat).

**Network fingerprint:** `export_policy.py` writes `NN_ID` into `nn_policy.h`; firmware
1.3.9 prints it at startup and reports `nn_id`; `run_real_controller.py` warns when the
board's network differs from the local `policy_weights.npz`.

## The slow-sway investigation (1-2 Dec): what was found

1. The real cart's networks swayed ±8-10 mm at about 0.4 Hz; the PID did not.
2. The network's position loop is the cause: the real PID set to the networks'
   equivalent gains (kpx 0.5, kdx 0.16) sways the same way (8 mm at 0.48 Hz).
3. **Stiff pivot friction (~3e-4 N·m) reproduces it in the model**, including the
   frequency. Ruled out: belt slop (fast chatter instead), slow disturbances (wrong
   trend), rail tilt (measured flat).
4. Normal training can't learn it: PPO's exploration noise (std ≈ 0.37) keeps the pivot
   from sticking. Fine-tuning with small fixed noise (0.05) on stiff, randomized friction
   does: `trained_friction_experimental` swayed 0.5 mm on the real cart (confirmed), but
   with more 5-6 Hz jitter (0.46 m/s² in 5-20 Hz; PID 0.10).
5. Reward-weight changes alone did not give PID-like gains; gentler, rarer training
   pushes moved them closest (v3). The jitter tracks kd, which stays near 11.

**Networks in `instructor/`:**

| Folder | NN_ID | Inputs | Notes |
|---|---|---|---|
| `trained_example` | 5f492800 | 6 | course network since 10 Dec: copy of v3, in the solved firmware with swing net E |
| `trained_example_original` | cf3e7600 | 5 | the previous course network; sways 7.6 mm on the real cart |
| `trained_integral` | 5ba75e4c | 6 | sways like trained_example (7.1 mm real) |
| `trained_friction_experimental` | ee61b01a | 6 | real: sway 0.5 mm, jitter high; sim pushes 3/20 |
| `trained_friction_v2` | 0d5031b5 | 6 | W_JERK 2.0, wider delay spread; sim sway 1.7 mm, pushes 18/20; kp 74, kd 11.2 |
| `trained_friction_v3` | 5f492800 | 6 | v2 + gentler, rarer pushes; kp 60, kd 11.5, kdx/kpx 0.79; real: sway 0.97 mm, jitter 0.31, kick margin 6 |

Each folder's README has its recipe; `finetune.py` and `score.py` are in v2 and v3.

## Open threads

- **Done (3-10 Dec):** v2 and v3 tested on the real cart. v2 swayed 7.6 mm; v3 0.97 mm
  (jitter 0.31, kick margin 6). Cutting jitter (W_JERK 50, `trained_friction_v4`, PR #1)
  gave PID-level jitter (0.10) but 6.3 mm sway. v3 became `trained_example` with its
  jitter left as is, and swing net E its swing-up network.
- Still open: whether the friction fine-tune (small exploration noise on stiff friction)
  belongs in the RL guide.
- Firmware 1.3.8/1.3.9 builds were checked on the real board by the user; no ESP32
  toolchain is reachable from the cloud workspace.
- Guides still quote kix 0.10 as the PID worked example (the solved code uses 0.15).
- Not taken up: make `zero_pend` average and refuse while the pendulum moves; a
  user-pendulum student model;
  the guide feedback in the user's notes (sections 4.7, 6, 7.2, 8.6, 10.2-10.3, 11.5,
  12.6).
