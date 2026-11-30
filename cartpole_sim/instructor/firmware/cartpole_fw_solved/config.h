// config.h: every number the cart-pole firmware needs, in one place.
// Values marked "= cartpole.py" must match the simulation, or the
// simulation stops predicting what the real cart-pole will do.
// INSTRUCTOR COPY: set up for the reference cart-pole (HOME_END_X 0.156,
// X_SOFT_LIMIT 0.135, PEND_DIR -1, STEP_PLANNING_MS 4, STEP_TASK_MS 1,
// THETA_TRIM 0.0470). On any
// other cart-pole, use its own values. Measured 30 Nov 2026 with
// test_velocity_step.py + compare_runs.py: library defaults (20, 4) put the
// steps 14 ms behind the model; 4 and 1 brought that to 5 ms, with no steps
// lost at 0.8 m/s.
#pragma once

// ---------------- USB serial (the PC link) ----------------
// The PC talks to the cart-pole over the USB cable: real_cartpole.py, or you in
// the Serial Monitor (set it to 921600 baud, line ending "Newline"; type "help").
#define SERIAL_BAUD    921600        // = BAUD in real_cartpole.py
#define SERIAL_STREAM_MAX_HZ 200     // telemetry rate limit over serial
#define MOVE_MAX_MM    60.0f         // "move" refuses anything bigger, homed or not
#define MOVE_SPEED_MMS 20.0f         // default "move" speed, mm/s

// ---------------- WiFi (optional, not used in the course) ----------------
// Set USE_WIFI to 1 to ALSO accept the same commands as UDP packets.
#define USE_WIFI       0
#define WIFI_WAIT_MS   10000         // give up on WiFi after this, carry on serial only
#define WIFI_SSID      "your-ssid"
#define WIFI_PASSWORD  "your-password"
#define STATIC_IP      192, 168, 50, 180
#define GATEWAY_IP     192, 168, 50, 1
#define SUBNET_MASK    255, 255, 255, 0
#define CMD_PORT       9000          // PC -> cart-pole commands
#define REPLY_PORT     9001          // cart-pole -> PC replies and telemetry

// ---------------- Pins: set these to YOUR wiring ----------------
// TMC2209 stepper driver (ESP32 DevKit V1 wiring)
#define PIN_STEP       4
#define PIN_DIR        5
#define PIN_EN         2             // TMC2209 ENN, LOW = driver on. GPIO 2 also drives
                                     // the board's blue LED: lit = driver OFF
#define PIN_DIAG       15            // goes HIGH when StallGuard sees a stall
#define PIN_TMC_RX     16            // ESP32 Serial2 RX  <- TMC2209 PDN_UART (direct)
#define PIN_TMC_TX     17            // ESP32 Serial2 TX  -> 1 kOhm -> PDN_UART
#define TMC_ADDRESS    0             // MS1 = MS2 = GND
#define TMC_R_SENSE    0.11f         // ohm, the sense resistors on your TMC2209 board
// AS5600 on the PENDULUM shaft (I2C)
#define PIN_SDA        21
#define PIN_SCL        22
#define ENC_I2C_TIMEOUT_MS 2         // give up on one I2C read after this (no stalls)
#define ENC_FAIL_COUNT 4             // this many failed reads in a row = encoder fault
#define ENC_CHECK_HZ   10            // how often the magnet status and AGC are read

// ---------------- Stepper ----------------
#define FULL_STEPS     200           // 1.8 degree motor     = cartpole.py FULL_STEPS
#define MICROSTEPS     16            //                      = cartpole.py MICROSTEPS
#define MOTOR_RMS_MA   1000          // mA RMS while running. PLACEHOLDER: about 70%
                                     // of your motor's rated current
#define STEP_ACCEL     15.0f         // m/s^2, step generator ramp  = cartpole.py STEP_ACCEL

// ---- Delay (firmware 1.3.3; sim-to-real handout, "Delay"). The defaults are the
//      library's and the chip's own, so nothing changes until you change them.
//      After a change, measure again (test_velocity_step.py + compare_runs.py, and
//      test_frequency.py) and put what is left in COMMAND_DELAY / SENSOR_DELAY.
#define STEP_PLANNING_MS 4           // ms the step generator plans ahead. A new speed waits
                                     // behind this much planned motion. 4-6 answers much
                                     // faster; too small and the queue runs empty at high
                                     // speed (the stepper stutters): then raise it. Library: 20
#define STEP_TASK_MS   1             // ms between refills of that plan (ESP32). 1 = sooner.
                                     // Library: 4
#define ENC_SLOW_FILTER 0            // AS5600 smoothing: 0 = 16 samples (~2.2 ms, chip default),
                                     // 1 = 8 (~1.1 ms), 2 = 4 (~0.55 ms), 3 = 2 (~0.29 ms).
                                     // Faster = more jitter: check with test_noise.py
#define SUPPLY_VOLTS   24.0f         // more volts = more force at speed (TMC2209 max 28 V)

// ---------------- Mechanics ----------------
#define PULLEY_RADIUS  0.00637f      // m        = cartpole.py PULLEY_RADIUS
#define CART_DIR       (+1)          // flip to -1 if +v moves the cart toward the MOTOR
#define PEND_DIR       (-1)          // flip if tipping toward +x reads negative.
                                     // -1: the reference cart-pole (30 Nov 2026)
#define THETA_TRIM     0.0470f       // rad, subtracted from theta: the upright zero error that
                                     // check_shadow.py measures from a PID run. Reference
                                     // cart-pole: 2.69 deg. Its AS5600 reads hanging and upright
                                     // 2.69 deg away from 180 apart (magnet nonlinearity), so a
                                     // zero_pend that makes hanging exact leaves upright this far
                                     // off. Measured 30 Nov 2026: 0.0215 left +1.46 deg (0.0255).
#define X_SOFT_LIMIT   0.135f        // m        = cartpole.py X_SOFT_LIMIT. Reference cart-pole:
                                     // 156 mm to each end stop, minus 21 mm to ramp
                                     // to a stop from V_MAX at STEP_ACCEL
#define STEP_M (2.0f * PI * PULLEY_RADIUS / (FULL_STEPS * MICROSTEPS))  // m per microstep

// ---------------- Outer control loop ----------------
#define CONTROL_HZ     200           //          = cartpole.py CONTROL_HZ
#define SPEED_FILTER   0.3f          //          = cartpole.py SPEED_FILTER (omega only)
#define V_MAX          0.8f          // m/s      = cartpole.py V_MAX
#define CMD_TIMEOUT_MS 2000          // stop if no "v" command for this long

// Homing ({"cmd":"home"}): creep into one end stop with a low current until
// StallGuard reports a stall.
#define HOME_DIR         -1          // which end to home to: -1 = motor end (-x),
                                     // +1 = idler end (+x)
#if HOME_DIR != -1 && HOME_DIR != 1
#error "HOME_DIR must be -1 (motor end) or +1 (idler end)"
#endif
#define HOME_SPEED       0.03f       // m/s toward that end (StallGuard needs some speed).
                                     // 30 mm/s and 300 mA repeated to 0.1 mm on the first build
#define HOME_CURRENT_MA  300         // mA RMS while homing: a gentle push
#define STALL_THRESHOLD  80          // SGTHRS 0..255: HIGHER = trips more easily.
                                     // PLACEHOLDER: tune it (section 8.7 of the build guide)
#define HOME_GRACE_MS    300         // ignore DIAG while it starts moving
#define SG_POLL_MS       10          // read SG_RESULT this often while homing (ms)
#define STALL_CONFIRM    3           // stall = this many low SG_RESULT readings in a row
                                     // (3 x 10 ms: the cart pushes into the stop for
                                     // about 30 ms before homing notices)
#define DIAG_STOPS_HOMING 0          // 1 = a single DIAG pulse ends homing (fast, but
                                     // trips on brief dips); 0 = report it only
#define HOME_TIMEOUT_MS  20000       // give up (fault) if no stop is found (room for a
                                     // full rail length at HOME_SPEED)
#define HOME_END_X       0.156f      // m the cart travels from the rail's center until it
                                     // touches the homing end stop (positive for either end).
                                     // With the cart centered: the gap between cart and stop.
                                     // Wrong, and home stops off center: the cart then runs
                                     // into a soft limit early on one side. 0.156: the
                                     // reference cart-pole. Section 10.2.2 of the model
                                     // verification guide

// Swing-up challenge (mode "swing")
#define CATCH_ANGLE    0.15f         // rad: swing-up hands over to the PID inside this
// The swing-up NETWORK (mode nnswing) hands over only when the PID can also cope
// with the speeds. These must match cartpole_swing_env.py.
#define SW_CATCH_OMEGA 1.5f          // rad/s
#define SW_CATCH_X     0.04f         // m
#define SW_CATCH_V     0.15f         // m/s

// Balance safety
#define ARM_ANGLE      0.05f         // rad (~3 deg): controller takes over inside this
#define FALL_ANGLE     0.50f         // rad (~29 deg): give up and stop beyond this
