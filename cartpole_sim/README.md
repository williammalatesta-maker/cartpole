# Cart-Pole: Simulation, Model Verification, PID and Reinforcement Learning

A cart slides left and right on a rail to balance an inverted pendulum. You build
it twice: once in MuJoCo (simulation) and once for real, from custom-made rail parts,
a NEMA 17 stepper driven by a TMC2209 and an ESP32, a GT2 belt and an AS5600
encoder on the pendulum. Every experiment is tried in simulation first, then run on the real
one, using the same Python code.

## Getting started

1. Open this folder in VS Code (File > Open Folder, or `code .` in a terminal).
2. Open a terminal in VS Code: **Ctrl + Shift + `** (backtick).
3. Create and activate a virtual environment, then install the packages:

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

4. Check it works: `python view_scene.py`

Step 3 of the student guide walks through this in more detail.

## Documents (`documents/`), in order

The student guide is the core of the course. Its major sections are **Steps** 1-14,
in this order:

| Step | What you do | Document |
|---|---|---|
| 1-7 | Set up, and build a first, rough model in MuJoCo from estimates | `cartpole_student_guide.pdf` |
| 8 | Build, wire and flash the real cart-pole (alongside Steps 3-7) | `cartpole_build_guide.pdf` |
| 9 | Compare the rough model with the real cart-pole | `cartpole_student_guide.pdf` |
| 10 | Tune the model: measure the real cart-pole until model and reality match | `cartpole_model_verification.pdf` |
| 10, 13 | Is the simulation right? The ladder of tests, what goes where, delay, and when the hardware is the limit | `cartpole_sim_to_real.pdf` |
| 11 | Control with PID: tune it on the model, then deploy it on the real one | `cartpole_pid_guide.pdf` |
| 11 | A walkthrough of the three TODOs in `pid_balance.py`, with a numeric check | `cartpole_pid_step_walkthrough.pdf` |
| 12 | Control with RL: train a network on the model | `cartpole_rl_guide.pdf` |
| 12 | When training fails: checking the environment and reading the training numbers | `cartpole_rl_troubleshooting.pdf` |
| 13 | Control with RL: deploy the network on the real one | `cartpole_rl_deploy_guide.pdf` |
| 14 | Challenge: swing it up from hanging | `cartpole_swingup_challenge.pdf` |
| 8-14 | Reference: how the firmware is organized and what its main functions do | `cartpole_firmware_reference.pdf` |

Each controller balances the real cart-pole before the next one starts. Steps 8 and
10-14 each have their own guide, whose sections are numbered under the step (Step 8 is
sections 8.1, 8.2, ...); everything below a step is called "section 8.6" and so on.
Figures are numbered after their section (Figure 10.3.1-2 is the second figure in
section 10.3.1).

In every guide, a green **RUN** box gives the exact command for something supplied and
where to type it; an orange **YOU WRITE** box names the file you write or change; a blue
**OPEN** box says when to switch to another guide, and a **NEXT** box at the end of each
guide says where to go after it.

## Files

**Model and simulation**

- `cartpole.xml`: the cart-pole model. Numbers marked PLACEHOLDER are updated in model verification.
- `cartpole_template.xml`: your own copy to fill in (sections 4.4-4.7 of the student guide).
- `scene.xml`: floor, light, camera; includes the cart-pole model.
- `cartpole.py`: `CartPole` class: 200 Hz control, step generator and stepper model (including skipped steps), 12-bit pendulum encoder.
- `view_scene.py`: open the scene in the viewer (`--model cartpole_template.xml` for yours).
- `move_cart.py`: move the cart with code, with a live plot.
- `viewer_tools.py`: shared viewer loop (arrow keys flick the pendulum) and live plot.

**Real hardware**

- `firmware/cartpole_fw/`: Arduino sketch for the ESP32 (open `cartpole_fw.ino` in the Arduino IDE). `config.h` holds pins and shared constants.
- `firmware/test_policy/`: a PC-only C test that the exported network matches Python.
- `real_cartpole.py`: `RealCartPole`, the same calls as `CartPole`, over the USB cable (JSON lines, 921600 baud). Close the Arduino Serial Monitor first.
- `fake_cartpole.py`: a pretend cart-pole on your PC, for testing scripts without hardware (`--view` to watch it in the MuJoCo viewer).
- `sim_vs_real.py`: the same moves on the model and the real cart-pole, plotted together (Step 9).
- `bench.py`: run one test on either the simulation (`--sim`) or the real one (`--port COM5`, `--port auto`, or `--port fake` for `fake_cartpole.py`).

**Model verification**

- `test_swing.py`, `fit_swing.py`: 10.3.1, free swing.
- `test_stall.py`, `fit_stall.py`: 10.3.2, how hard the stepper can push before it skips steps.
- `test_velocity_step.py`, `compare_runs.py`: 10.3.3, whole-system speed steps (`compare_runs.py` also measures the command delay).
- `test_noise.py`: sensor jitter and the hanging zero; sets `ENCODER_NOISE` in `cartpole.py`.
- `test_frequency.py`, `fit_frequency.py`: swing size and timing at 7 frequencies, real against simulated; measures the sensor delay (`SENSOR_DELAY`). See `cartpole_sim_to_real.pdf`.
- `test_pivot.py`: pivot friction from 8 small hanging swings: static (where it stops), moving (how fast swings die) and their ratio. Run after each change to the pivot; `--analyse CSV` re-reads a saved run.
- `test_rail.py`: hanging rest angle at 5 positions along the rail: whether the rail tilts or bows, so "upright" reads differently with cart position, and how much that changes the PID's centering (kpx). `--analyse CSV` re-reads a saved run.

**PID**

- `pid_balance.py`: you finish `BalancePID.step()`. `--push` flicks it, `--live` plots it.
- `pid_poles.py`: closed-loop poles of a set of gains.
- `run_real_controller.py`: arm, balance, record and score the real one (`--mode pid|nn|swing`).
- `compare_controllers.py`: the same test (quiet hold, then a ladder of kicks) for the PID and the network, in the simulation (`--sim`) or on the real one (`--port`); `--report` puts saved runs side by side, with real / sim ratios. It also prints which practical limit each run reached (track, acceleration, speed, sensor).

**Reinforcement learning**

- `cartpole_env.py`: you finish `_get_obs()` and `_reward()`.
- `train_policy.py`: PPO training (`--watch` to see it learn). `mirror_policy.py`: the mirror-symmetric network it trains for balancing (section 12.5).
- `check_env.py`: check your `_get_obs()` and `_reward()` before training. `read_training.py`: the training numbers in plain words.
- `watch_best.py`, `nn_balance.py`, `evaluate_policy.py`: watch, push and test the network (`watch_best.py --swing --catch` for the swing-up network).
- `export_policy.py`, `check_shadow.py`: put the network on the ESP32 and check it (`check_shadow.py` also measures the encoder's upright zero error; set it as `THETA_TRIM` in `config.h`).

**Swing-up challenge**

- `swingup.py`: you write `SwingUp.step()`.
- RL track (section 14.9): `cartpole_swing_env.py` (you write `_reward()`), `train_policy.py --swing`, `export_policy.py --swing`, `evaluate_swing.py`; on the ESP32, mode `nnswing` (`--catch nn`: the balancing network catches it instead of the PID).

**Firmware files you edit**

- `balance_pid.h`, `swingup.h` (in the sketch folder): your controllers, in C++.
- `nn_policy.h`, `nn_swing.h`: written by `export_policy.py` (and `--swing`).

## Homing

After power-up the real cart's position is unknown. The firmware refuses every mode
except idle and off until the cart is homed (`{"cmd":"home"}`, StallGuard sensorless
homing) or zeroed by hand (`{"cmd":"zero_x"}`). The cart position comes from counting
steps, so it must be homed again after the driver has been off. The simulation needs
neither. See section 8.7 of the build guide.

`archive/bldc_simplefoc/` keeps the earlier BLDC version (2804 motor, SimpleFOC) for a
future BLDC build; nothing else uses it.

`logs/` holds test and run logs. `instructor/` holds solutions: remove it before
giving the folder to students.
