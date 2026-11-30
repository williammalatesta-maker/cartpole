"""cartpole_firmware_reference.pdf: how cartpole_fw is organized and what its main functions do."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *

FG = "/home/claude/docs_build/figs/"
kicker = ParagraphStyle("kicker", fontName="Sans-Bold", fontSize=8.5, leading=11,
                        textColor=ACCENT, spaceAfter=6)
h1 = ParagraphStyle("h1i", parent=h1, leftIndent=6)
h2 = ParagraphStyle("h2i", parent=h2, leftIndent=6)
fn = lambda s: m(s)

s = [P("STEPS 8 TO 14 &nbsp;·&nbsp; A REFERENCE FOR THE FIRMWARE", kicker),
     P("Inside the Firmware", title),
     P("How cartpole_fw is organized and what its main functions do (version 1.3.7)", subtitle),
     P("You can run the whole course without reading the firmware: the guides say which "
       "lines to change. This reference is for when you want to know what happens between "
       "a command from the PC and a step pulse to the motor, to debug something odd, or to "
       "change the firmware yourself. Function names are as in " + fn("cartpole_fw.ino") + "."),

     P("The big picture", h1),
     P("The ESP32 does four jobs (Figure 1). It <b>listens</b> for commands from the PC, "
       "<b>runs a 200 Hz control loop</b> that reads the sensors and decides a cart speed, "
       "<b>makes step pulses</b> in hardware, and <b>reports</b> what it measured. The PC "
       "never drives the motor directly: it only sends commands such as \"balance with the "
       "PID\", and every fast decision is made on the ESP32."),
     fig(FG + "fw_arch.png", W,
         "Figure 1. The firmware's parts. Orange: talking to the PC. Blue: the 5 ms control "
         "step and the controllers it can run. Green: the libraries that drive the hardware."),
     P("Two things run at the same time. The <b>control loop</b> runs in " + fn("loop()") +
       " and decides a speed every 5 ms. The <b>step generator</b> (the FastAccelStepper "
       "library) runs on a hardware timer in the background, making STEP pulses at that "
       "speed and ramping between speeds. The control loop never makes a pulse itself; it "
       "only hands over a new speed."),

     P("The files", h1),
     table([["File", "What it holds", "Who changes it"],
            [fn("cartpole_fw.ino"), "Everything else: setup, the loop, commands, modes, "
             "homing, encoder, telemetry.", "Nobody, normally."],
            [fn("config.h"), "Every number: pins, motor current, directions, limits, "
             "homing settings.", "You: sections 8.4, 8.6 and 8.7 of the build guide, and "
             "section 10.2 of the model verification guide."],
            [fn("balance_pid.h"), "The PID, a line-for-line copy of " + fn("pid_balance.py") +
             ".", "You: section 11.6.1 of the PID guide."],
            [fn("mlp.h"), "Runs the networks: two hidden layers of 32 tanh neurons.", "Nobody."],
            [fn("nn_policy.h"), "The balancing network's weights. Ships as an all-zero "
             "placeholder.", fn("export_policy.py") + " (section 13.4 of the RL deploy guide)."],
            [fn("nn_swing.h"), "The swing-up network's weights. Also a placeholder.",
             fn("export_policy.py --swing") + " (section 14.9 of the swing-up challenge)."],
            [fn("swingup.h"), "The swing-up controller. Returns 0 as supplied.",
             "You, in the swing-up challenge (Step 14)."],
            [fn("../test_policy/"), "A PC program that checks " + fn("mlp.h") + " against "
             "Python.", "Nobody (section 13.5 of the RL deploy guide)."]],
           [1.45 * inch, 2.65 * inch, W - 4.1 * inch]),

     P("Startup: setup()", h1),
     P("At power-up or reset, " + fn("setup()") + " runs once, in this order:"),
     *N(["<b>Driver off.</b> EN high (driver disabled), STEP and DIR low, before anything "
         "else, so the motor cannot twitch while the ESP32 boots.",
         "<b>Serial port</b> at 921600 baud, then the version line "
         "(" + fn("cartpole_fw 1.3.7 (built ...)") + ").",
         "<b>I2C</b> for the encoder, at 400 kHz with a 2 ms timeout, so a missing encoder "
         "cannot stall the loop.",
         "<b>TMC2209 over its UART:</b> current from " + fn("MOTOR_RMS_MA") + " only (the "
         "board's VREF potentiometer is ignored), microsteps, SpreadCycle, StallGuard "
         "threshold. It reads the settings back and prints them, so a wiring fault shows.",
         "<b>Step generator:</b> FastAccelStepper on the STEP, DIR and EN pins, with the "
         "ramp " + fn("STEP_ACCEL") + " and the planning settings " + fn("STEP_PLANNING_MS") +
         " and " + fn("STEP_TASK_MS") + " (see 4 below). Outputs stay disabled.",
         "<b>Encoder check:</b> is the AS5600 there, and is the magnet ok? It also sets the "
         "chip's smoothing (" + fn("ENC_SLOW_FILTER") + "), and " + fn("encCheck()") +
         " sets it again if the chip ever loses power.",
         "<b>Pendulum zero</b> (" + fn("pendDown") + ") loaded from flash, where " +
         fn("zero_pend") + " saved it. It survives resets.",
         "Optional WiFi (off in the course), then " + fn("cart-pole ready, firmware 1.3.7") +
         "."]),
     P("It starts in mode <b>off</b>, not homed: the cart is free and its position is "
       "unknown until you run " + fn("home") + " or " + fn("zero") + "."),

     P("The 200 Hz loop: loop()", h1),
     P(fn("loop()") + " checks the clock with " + fn("micros()") + ". Every 5 ms it runs, "
       "in order:"),
     table([["Call", "What it does"],
            [fn("controlStep(0.005)"), "Reads the sensors, checks safety, runs the active "
             "mode, sets the speed (next section)."],
            [fn("sendTelemetry()"), "If streaming is on: one JSON line with the state, every "
             "control step at 200 Hz, every 4th at 50 Hz (counted in steps, not by the clock)."],
            [fn("pollSerial()"), "Collects characters into lines and runs each complete "
             "command."],
            [fn("encCheck()"), "10 times a second: the encoder's magnet status and gain."]],
           [1.6 * inch, W - 1.6 * inch]),
     P("The next run is scheduled as " + fn("lastCtrlUs += period") + ", not \"now plus "
       "5 ms\", so the average rate stays exactly 200 Hz even when one pass runs late. "
       "Nothing in the loop waits: no " + fn("delay()") + ", no waiting for the PC. The "
       "serial port has a 2 kB send buffer, so telemetry is queued rather than waited for."),

     P("One control step: controlStep()", h1),
     P("This is the heart of the firmware. Each call does four things."),
     P("1. Work out the state", h2),
     P("The same arithmetic as " + fn("CartPole.read()") + " in " + fn("cartpole.py") +
       ", so the simulation sees what the ESP32 sees:"),
     code("""x     = CART_DIR * (step count - posZero) * STEP_M     stepX(): counted, not measured
v     = CART_DIR * (ramp generator's step rate) * STEP_M   stepV()
theta = wrap(PEND_DIR * (encoder angle - pendDown) + pi - THETA_TRIM)   0 = upright
omega = 0.3 * wrap(theta - theta_prev) / dt + 0.7 * omega   difference, low-pass filtered"""),
     P(fn("STEP_M") + " is the cart travel per microstep, about 12.5 µm (section 11.1 of the "
       "PID guide). <i>x</i> and <i>v</i> are right only while the motor takes every step. "
       "ω is filtered (" + fn("SPEED_FILTER") + " = 0.3) because one encoder count in 5 ms "
       "already reads as 0.31 rad/s."),
     P("2. Shadow network", h2),
     P("With " + fn("shadow") + " on, the network runs on the real sensors and its output is "
       "reported, but not used (section 13.7 of the RL deploy guide)."),
     KeepTogether([P("3. Safety checks", h2)] + table([["Check", "Applies in", "Then"],
            ["Encoder not ok", "pid, nn, swing, nnswing", "fault " + fn("encoder")],
            ["|<i>x</i>| > " + fn("X_SOFT_LIMIT") + " (0.10 m)", "every driven mode except "
             "home", "fault " + fn("rail")],
            ["|θ| > " + fn("FALL_ANGLE") + " (0.50 rad)", "pid, nn once armed", "fault " +
             fn("fell")],
            ["No " + fn("v") + " command for 2 s", "vel", "speed 0 (watchdog)"]],
           [1.9 * inch, 1.9 * inch, W - 3.8 * inch]).__dict__["_content"]),
     P("A <b>fault</b> (" + fn("fault()") + ") switches to idle, which ramps the cart to a "
       "stop and holds it, and sends " + fn('{"fault":"rail","x":...,"theta":...}') + ". "
       + fn("status") + " shows the last fault until the next mode command."),
     P("4. Run the mode, set the speed", h2),
     P("The active mode sets " + fn("vCmd") + ", the cart speed (next section), and " +
       fn("driveSpeed(vCmd)") + " hands it to the step generator: step rate = |" +
       fn("vCmd") + "| / " + fn("STEP_M") + ", direction from the sign and " +
       fn("CART_DIR") + ". Below 20 steps/s (0.25 mm/s) it stops instead. The step "
       "generator then ramps to the new rate at no more than " + fn("STEP_ACCEL") + "."),
     P("The step generator does not start the new rate at once. FastAccelStepper plans the "
       "steps ahead, " + fn("STEP_PLANNING_MS") + " (20 ms, the library's default), and "
       "refills that plan every " + fn("STEP_TASK_MS") + " (4 ms), so a new speed waits behind "
       "motion that is already planned. The simulation does not have that wait. For "
       "balancing it matters: 10 ms of delay the model lacks is enough to make a network "
       "shake. 4 to 6 ms and 1 ms answer much sooner; if the stepper then stutters at high "
       "speed, the plan ran empty, so raise " + fn("STEP_PLANNING_MS") + ". The two calls are "
       "only compiled when a value differs from the library's default. Measure the delay "
       "before and after (sim-to-real handout, 'Delay')."),

     P("Modes", h1),
     P("The firmware is always in exactly one mode (Figure 2). " + fn("setMode()") +
       " changes it and resets the speed command, the timers and the motor current, so "
       "every mode starts from a known state."),
     fig(FG + "fw_modes.png", W,
         "Figure 2. The modes and how you move between them. " + fn("home") + " and " +
         fn("move") + " can also be started from other modes; " + fn("zero") + " is the "
         "by-hand alternative to homing."),
     table([["Mode", "Needs", "Every 5 ms it..."],
            ["off", "", "Nothing. Driver disabled, cart free; the zero is forgotten."],
            ["idle", "", "Holds the cart still (speed 0, motor on)."],
            ["home", "", "Runs " + fn("homeStep()") + " (see Homing)."],
            ["move", "", "A relative move from the Serial Monitor; back to idle when done. "
             "Works before homing, up to 60 mm."],
            ["vel", "homed", "Runs at the speed from " + fn("v") + " commands, optionally "
             "for exactly " + fn("ms") + " milliseconds (timed here, not by the PC)."],
            ["pid", "homed, encoder ok", "Holds still until |θ| < " + fn("ARM_ANGLE") +
             " (3°), then <b>arms</b> and runs " + fn("pid.step()") + "."],
            ["nn", "homed, encoder ok", "The same, with the network."],
            ["swing", "homed, encoder ok", "Runs " + fn("swing.step()") + "; inside " +
             fn("CATCH_ANGLE") + " (0.15 rad) it switches to pid, already armed."],
            ["nnswing", "homed, encoder ok, trained " + fn("nn_swing.h"), "Runs the swing-up "
             "network; when " + fn("catchable()") + " (near the top, slow, cart centered and "
             "slow) it switches to pid, already armed. With " + fn('"catch":"nn"') + " (" +
             fn("nnswing nn") + ", also " + fn("swing nn") + ") the balancing network "
             "catches instead (" + fn("handOver()") + ")."]],
           [0.78 * inch, 1.3 * inch, W - 2.08 * inch]),

     P("The controllers", h1),
     P("All the controllers are given the same state and produce a cart "
       "<b>acceleration</b>; the firmware turns it into a speed by adding <i>a</i>·Δ<i>t</i> "
       "to " + fn("vCmd") + " each period, limited to " + fn("V_MAX") + " (0.8 m/s)."),
     table([["Controller", "Inputs", "How"],
            [fn("BalancePID") + "<br/>" + fn("balance_pid.h"), "<i>x</i>, <i>v</i>, θ, ω",
             "The cascade of section 11.2. Its " + fn("step()") + " integrates the speed "
             "itself and returns " + fn("v_cmd") + ". Gains from the " + fn("PidGains") +
             " defaults, or the " + fn("gains") + " command until the next reset."],
            [fn("mlp_policy()") + "<br/>" + fn("mlp.h"), "<i>x</i>, <i>v</i>, θ, ω, previous "
             "action", "Scales the inputs by " + fn("NN_OBS_SCALE") + ", two layers of 32 tanh "
             "neurons, output limited to ±1 and multiplied by " + fn("NN_A_MAX") + ". The "
             "inputs are built exactly as " + fn("cartpole_env.py") + " builds them. "
             + fn("status") + " reports the run time (" + fn("nn_us") + ")."],
            [fn("SwingUp") + "<br/>" + fn("swingup.h"), "<i>x</i>, <i>v</i>, θ, ω", "Your "
             "swing-up; returns an acceleration."],
            [fn("mlp_swing()") + "<br/>" + fn("mlp.h"), "<i>x</i>, <i>v</i>, sin θ, cos θ, ω, "
             "previous action", "The swing-up network, the same arithmetic with its own "
             "weights, times " + fn("SW_A_MAX") + " (5 m/s²). Built as in " +
             fn("cartpole_swing_env.py") + "."]],
           [1.3 * inch, 1.35 * inch, W - 2.65 * inch]),
     P("On arming, " + fn("pid.reset(0)") + " clears the integrals and the speed command, "
       "and the network's previous action is set to 0. A <b>kick</b> (" + fn("kick") + ", "
       "section 13.9 of the RL deploy guide) adds an extra acceleration to the speed "
       "command for a set time, after whichever controller is running."),

     P("Running the networks: mlp.h", h2),
     P("Both networks have the same shape, so one function does the arithmetic: " +
       fn("mlp_run()") + " scales the inputs, runs the two tanh layers and the output, and "
       "limits the result to ±1. " + fn("mlp_policy()") + " and " + fn("mlp_swing()") +
       " only call it with their own weights, from " + fn("nn_policy.h") + " and " +
       fn("nn_swing.h") + ". Building the inputs is the sketch's job, and it must match "
       "Python exactly:"),
     table([["Function", "Builds", "Must match"],
            [fn("runNetwork()"), "<i>x</i>, <i>v</i>, θ, ω, previous action",
             fn("_get_obs()") + " in " + fn("cartpole_env.py")],
            [fn("runSwingNetwork()"), "<i>x</i>, <i>v</i>, sin θ, cos θ, ω, previous action",
             fn("_get_obs()") + " in " + fn("cartpole_swing_env.py")]],
           [1.45 * inch, 2.45 * inch, W - 3.9 * inch]),
     P("Both time themselves; " + fn("status") + " reports the last run time as " +
       fn("nn_us") + ". " + fn("test_policy.c") + " checks " + fn("mlp.h") + " against "
       "Python for both networks."),

     P("Swing-up and the handover", h1),
     P("Both swing modes run a swing-up until the pendulum is near the top, then hand it "
       "to a balancer. Each control period:"),
     code("""case SWING:                                   your swing-up (swingup.h)
  if (|theta| < CATCH_ANGLE)   handOver();      angle only: it arrives gently
  else  a = swing.step(...);   vCmd += a * dt;
case NNSWING:                                 the swing-up network (nn_swing.h)
  if (catchable())             handOver();
  else  a = runSwingNetwork() * SW_A_MAX;   vCmd += a * dt;"""),
     table([["Function", "What it does"],
            [fn("catchable()"), "True when a balancer can take over from the network: "
             "|θ| < " + fn("CATCH_ANGLE") + " (0.15 rad), |ω| < " + fn("SW_CATCH_OMEGA") +
             " (1.5 rad/s), |<i>x</i>| < " + fn("SW_CATCH_X") + " (40 mm) and |<i>v</i>| < " +
             fn("SW_CATCH_V") + " (0.15 m/s). The network arrives faster than your "
             "swing-up, so it needs the stricter test. The same test as " +
             fn("catchable()") + " in " + fn("cartpole_swing_env.py") + "."],
            [fn("handOver()"), "Switches to pid, or to nn if the mode command said " +
             fn('"catch":"nn"') + ", already armed. It keeps the cart's current speed "
             "command (" + fn("pid.reset(vCmd)") + ") so the cart does not jerk, and "
             "clears the network's previous action."]],
           [1.25 * inch, W - 1.25 * inch]),
     P("The catcher is chosen with the mode: " + fn("nnswing") + " or " + fn("swing") +
       " for the PID, " + fn("nnswing nn") + " or " + fn("swing nn") + " for the balancing "
       "network (" + fn("catchWithNN") + "; " + fn("status") + " shows " + fn("catch") +
       "). " + fn("setMode()") + " refuses " + fn("nnswing") + " while " + fn("nn_swing.h") +
       " is the placeholder, and " + fn("catch nn") + " while " + fn("nn_policy.h") +
       " is. After the handover, the logs show the catcher's mode (" + fn("pid") + " or " +
       fn("nn") + ") and the usual fall and rail faults apply."),

     P("Homing: homeStep()", h1),
     P(fn("home") + " lowers the motor current to " + fn("HOME_CURRENT_MA") + " (300 mA) and "
       "switches the driver to StealthChop, which StallGuard needs. Then two phases:"),
     *N(["<b>Seek.</b> Drive toward the " + fn("HOME_DIR") + " end at " +
         fn("HOME_SPEED") + " (30 mm/s). Every 10 ms, read StallGuard's load value " +
         fn("SG_RESULT") + " over the UART (lower = more load). Three readings in a row at "
         "or below twice " + fn("STALL_THRESHOLD") + " mean the cart is against the stop. "
         "The first 300 ms are ignored while the motor starts. A DIAG pulse is only "
         "reported, because single pulses also come from brief dips.",
         "<b>At the stop:</b> stop, and choose " + fn("posZero") + " so that this position "
         "reads " + fn("x = HOME_DIR * HOME_END_X") + ". If it was homed before, the "
         "difference is reported as " + fn("err") + ": the steps lost since the last "
         "homing.",
         "<b>Center.</b> Full current, still in StealthChop (quiet at low speed), drive to "
         + fn("x = 0") + " with a simple proportional move. Then idle and "
         + fn('{"homed":true,"x":...,"err":...}') + "."]),
     P("If no stop is found within 20 s, it reports " + fn("home timeout") + " with the "
       "StallGuard readings it saw, to help set the threshold, and switches off. "
       "Wrong " + fn("HOME_END_X") + " means homing ends off center."),

     P("The pendulum encoder", h1),
     P("The AS5600 is read over I2C every period (" + fn("readPendulum()") + ", 12 bits, "
       "0.088°). Each read is checked; a failed read reuses the last good angle and is "
       "counted. Four failures in a row, or no magnet, make the encoder \"not ok\": pid, nn "
       "and both swing modes refuse to start, and a running controller stops with an encoder fault. "
       + fn("zero_pend") + " stores the hanging reading in flash as θ = π. " + fn("enc") +
       " (or " + fn("enc watch") + ") prints the encoder's state, magnet, raw angle and "
       "gain."),

     P("Talking to it", h1),
     P("Every command ends up in " + fn("handleCommand()") + " as JSON: that function is "
       "the one place that decides what a command does. Short text commands typed in the "
       "Serial Monitor (" + fn("home") + ", " + fn("pid") + ", " + fn("move 10") + ") are "
       "translated into the same JSON by " + fn("handleTextCommand()") + ". Replies are "
       "one JSON line each: " + fn('{"ok":"mode","mode":"pid"}') + ", " +
       fn('{"error":"not homed: ..."}') + ", or a fault. Type " + fn("help") + " for the "
       "text commands; the JSON commands are listed at the top of " +
       fn("cartpole_fw.ino") + "."),
     P("With streaming on (" + fn('{"cmd":"stream","hz":200}') + "), each control period "
       "can send one telemetry line:"),
     table([["Field", "Meaning", "Field", "Meaning"],
            [fn("n"), "control step number (gaps = steps not logged)", fn("vc"), "speed command, m/s"],
            [fn("t"), "ESP32 time, s", fn("a"), "controller acceleration, m/s²"],
            [fn("x") + ", " + fn("v"), "cart position, speed (m, m/s)", fn("k"),
             "kick acceleration, while one acts"],
            [fn("th") + ", " + fn("w"), "θ, ω (rad, rad/s)", fn("nn"), "network output "
             "(nn, nnswing or shadow)"],
            [fn("m"), "mode", fn("arm"), "armed?"]],
           [0.75 * inch, 1.95 * inch, 0.75 * inch, W - 3.45 * inch]),

     P("config.h", h1),
     P("Values marked " + fn("= cartpole.py") + " in " + fn("config.h") + " must be the same "
       "in the simulation, or the simulation stops predicting the real cart-pole: "
       + fn("FULL_STEPS") + ", " + fn("MICROSTEPS") + ", " + fn("STEP_ACCEL") + ", " +
       fn("PULLEY_RADIUS") + ", " + fn("X_SOFT_LIMIT") + ", " + fn("CONTROL_HZ") + ", " +
       fn("SPEED_FILTER") + " and " + fn("V_MAX") + ". The limits inside " +
       fn("balance_pid.h") + " match " + fn("pid_balance.py") + ", and " + fn("NN_A_MAX") +
       " matches " + fn("A_MAX") + " in " + fn("cartpole_env.py") + ". The values marked "
       "PLACEHOLDER belong to your cart-pole (motor current, StallGuard threshold, "
       + fn("HOME_END_X") + "), as do " + fn("CART_DIR") + ", " + fn("PEND_DIR") + " and " + fn("THETA_TRIM") + " (the upright zero error that " + fn("check_shadow.py") + " measures). "
       "The delay settings " + fn("STEP_PLANNING_MS") + ", " + fn("STEP_TASK_MS") + " and " +
       fn("ENC_SLOW_FILTER") + " start at the library's and the chip's defaults; the startup "
       "messages and " + fn("status") + " (" + fn("plan_ms") + ", " + fn("task_ms") + ", " +
       fn("enc_filter") + ") show what is in use. The " + fn("SW_CATCH_...") + " values "
       "must match " + fn("cartpole_swing_env.py") + ". "
       "Keep a copy of your values: a new firmware download replaces the file. After "
       "uploading one, check the startup line 'cart settings: ...' or " + fn("status") +
       " (" + fn("home_end_x") + ", " + fn("x_soft_limit") + ", " + fn("cart_dir") + ", " +
       fn("pend_dir") + ", " + fn("theta_trim") + "): a wrong " + fn("PEND_DIR") + " shows at "
       "once, but a wrong " + fn("HOME_END_X") + " only shows as a cart that homes off center "
       "and runs into a soft limit early on one side."),

     P("If you change the firmware", h1),
     *B(["<b>Never wait inside the loop.</b> No " + fn("delay()") + " and no loops that wait "
         "for something: every millisecond spent there is a millisecond the pendulum is "
         "not being balanced.",
         "<b>Add a command in " + fn("handleCommand()") + "</b>, then a text form in " +
         fn("handleTextCommand()") + " and a line in " + fn("HELP") + " if you want it in "
         "the Serial Monitor.",
         "<b>Keep the simulation in step.</b> If you change how the state is worked out or "
         "how the speed is applied, change " + fn("cartpole.py") + " and " +
         fn("fake_cartpole.py") + " the same way.",
         "<b>Change " + fn("FW_VERSION") + "</b> at the top of " + fn("cartpole_fw.ino") +
         ", so the startup line and " + fn("status") + " tell you which build is running."]),
     P("Function index", h1),
     P("The main functions of " + fn("cartpole_fw.ino") + ", in the order they appear."),
     table([["Function", "What it does", "Called from"],
            [fn("wrapAngle()"), "Keeps an angle between −π and π.", "state, ω"],
            [fn("encRead()") + ", " + fn("encNoteRead()"), "One I2C read of the AS5600; counts "
             "failures.", fn("readPendulum()")],
            [fn("encCheck()") + ", " + fn("encState()") + ", " + fn("encOk()"),
             "Magnet and gain checks; is the encoder usable?", fn("loop()") + ", modes"],
            [fn("readPendulum()"), "The raw angle, or the last good one.", fn("controlStep()")],
            [fn("setCurrent()") + ", " + fn("setStepAccel()"), "Motor current; the step "
             "ramp.", "modes, homing, commands"],
            [fn("driveSpeed()"), "Speed → step rate and direction.", fn("controlStep()")],
            [fn("stepX()") + ", " + fn("stepV()"), "Cart position and speed from the step "
             "generator.", fn("controlStep()")],
            [fn("sendJson()") + ", " + fn("reply()"), "One JSON line to the PC.",
             "everywhere"],
            [fn("setMode()"), "Changes mode and resets its state.", "commands, faults"],
            [fn("fault()"), "Stops (idle) and reports why.", fn("controlStep()")],
            [fn("handleCommand()"), "Runs one JSON command.", fn("pollSerial()")],
            [fn("pollNetwork()"), "UDP commands (WiFi builds only).", fn("loop()")],
            [fn("runNetwork()"), "The balancing network on the current state.",
             "nn, shadow"],
            [fn("runSwingNetwork()"), "The swing-up network on the current state.",
             "nnswing"],
            [fn("handOver()"), "Swing-up → pid or nn, armed.", "swing, nnswing"],
            [fn("catchable()"), "Can the network's swing-up be caught?", "nnswing"],
            [fn("homeStep()"), "One period of homing.", fn("controlStep()")],
            [fn("controlStep()"), "One 5 ms period: state, safety, mode, speed.",
             fn("loop()")],
            [fn("sendTelemetry()"), "One telemetry line when streaming.", fn("loop()")],
            [fn("serialMove()"), "Starts a relative move.", "text command " + fn("move")],
            [fn("handleTextCommand()"), "Text command → JSON.", fn("pollSerial()")],
            [fn("pollSerial()"), "Collects serial characters into lines.", fn("loop()")],
            [fn("setup()") + ", " + fn("loop()"), "Startup; the 200 Hz scheduler.",
             "Arduino"]],
           [2.05 * inch, 2.85 * inch, W - 4.9 * inch]),
     callout([P("<b>Summary.</b> The PC sends commands; the ESP32 does everything fast. "
                "Every 5 ms " + fn("controlStep()") + " works out <i>x</i>, <i>v</i>, θ, ω, "
                "checks the safety limits, lets the active mode choose a speed, and hands "
                "that speed to the step generator, which makes the pulses in the background. "
                "Faults stop the cart and report why; " + fn("status") + " shows the rest.",
                boxtext)])]

build("/home/claude/docs_build/cartpole_firmware_reference.pdf",
      "Inside the Firmware · cartpole_fw 1.3.7", s)
print("built")
