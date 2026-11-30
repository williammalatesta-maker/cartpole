"""cartpole_sim_to_real.pdf: is the simulation right, and when are the limits reached?
(companion to Step 10, model verification, and Step 13, RL deploy)."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate, Table, TableStyle, KeepTogether
from doc9_parts import box, run, output, kicker, H1, head

RAILS = {
    "intro": "The cart's model was given longer rails, the network was trained again for each, and "
             "both controllers went through the kick ladder (extended to 30 m/s²) and a zero-error "
             "test: the largest encoder zero error held for 20 s from a cold start, either way. "
             "PID gains unchanged (54 / 6.5).",
    "rows": [["±100 mm", "PID", "8 m/s²", "1°", "rail"],
             ["±100 mm", "Network", "12 m/s²", "1°", "rail"],
             ["±200 mm", "PID", "12 m/s²", "2.5°", "rail"],
             ["±300 mm", "PID", "12 m/s²", "4°", "rail"],
             ["±300 mm", "Network", "12 m/s²", "6°", "rail"]],
    "after": ["Longer rails pay off mostly in tolerance to zero error, and in room for the "
              "swing-up, which already reaches the ±100 mm limit in the simulation. For kicks they "
              "help only up to about ±200 mm: the cart's excursion grows much faster than the kick "
              "(for the PID, 80 mm at 8 m/s², 219 mm at 14 m/s²), and a 14 m/s² kick already "
              "asks for more than the 0.8 m/s speed limit.",
              "One trap: the reward's off-center term divides by " + m("X_SOFT_LIMIT") + ". "
              "On longer rails that pays the network to care less about the center, and it "
              "drifted into the rail anyway (kick margin 8 and 10 m/s² for ±200 and ±300 mm, "
              "zero error 1°). The network in the table kept the 0.10 m scale and was trained "
              "with zero errors up to ±2° (" + m("THETA_OFFSET = 0.035") + ")."],
}


def rails_section():
    if RAILS is None:
        return []
    rows = [["Soft limit", "Controller", "Kick margin", "Largest zero error held", "Ladder ended by"]]
    rows += RAILS["rows"]
    return [KeepTogether([P("Longer rails: what the simulation says", H1),
                          P(RAILS["intro"]),
                          table(rows, [0.95 * inch, 0.95 * inch, 1.0 * inch, 1.75 * inch,
                                       W - 4.65 * inch])]),
            *[P(t) for t in RAILS["after"]]]


def story():
    return [
        P("STEPS 10 AND 13 &nbsp;·&nbsp; A COMPANION TO THE MODEL VERIFICATION AND RL DEPLOY GUIDES",
          kicker),
        P("Is the Simulation Right?", title),
        P("What to measure, where it goes, and how to tell when the hardware is the limit",
          subtitle),
        P("Every controller in this course is designed or trained in the simulation, so it is only "
          "as good as the numbers in " + m("cartpole.xml") + " and " + m("cartpole.py") + ". "
          "Test in order, from simple to hard: first with no controller at all, where any "
          "difference can only be the model, then with the controller in the loop. Fix a "
          "mismatch where it first shows up; later tests inherit it."),

        P("The ladder of tests", H1),
        table([["", "Test", "What it checks", "Passes when"],
               ["1", "Static measurements (section 10.2)", "Masses, lengths, pulley, travel",
                "Every PLACEHOLDER replaced"],
               ["2", m("test_swing.py") + ", " + m("fit_swing.py") + " (10.3.1)",
                "Natural frequency, pivot friction", "Period within 1%"],
               ["3", m("test_noise.py"), "Encoder jitter, hanging zero",
                "Jitter under 1/3 step, or " + m("ENCODER_NOISE") + " set"],
               ["4", m("test_stall.py") + ", " + m("fit_stall.py") + " (10.3.2)",
                "When the stepper skips", "Safe acceleration known"],
               ["5", m("test_velocity_step.py") + ", " + m("compare_runs.py") + " (10.3.3)",
                "Cart and swing together; command delay",
                "Swing within 10% of its largest value; no extra delay"],
               ["6", m("test_frequency.py") + ", " + m("fit_frequency.py"),
                "Swing size and timing at 7 frequencies; sensor delay", "7 of 7 match"],
               ["7", m("compare_controllers.py") + " " + m("--sim") + " and " + m("--port"),
                "Each controller, real against simulated",
                "Real kick margin at least 75% of simulated"],
               ["8", m("check_shadow.py") + " (13.7)", "Upright zero error", "Under 0.9°, or "
                + m("THETA_TRIM") + " set"]],
              [0.25 * inch, 1.85 * inch, 1.95 * inch, W - 4.05 * inch]),
        P("Tests 1 to 6 need no controller. Run each on both: " + m("--sim") + " and " +
          m("--port COM5") + "."),

        P("What goes where", H1),
        table([["Quantity", "Measured by", "Goes in"],
               ["Pulley radius", "'move 100' and a ruler (10.2.1)", m("PULLEY_RADIUS") + ", " +
                m("cartpole.py")],
               ["Rail travel", "10.2.2", m("cart_slide") + " range, " + m("cartpole.xml") + "; " +
                m("X_SOFT_LIMIT") + " in " + m("cartpole.py") + " and " + m("config.h")],
               ["Cart mass", "Scale (10.2.3)", "cart " + m("inertial") + ", " + m("cartpole.xml")],
               ["Pendulum masses, positions, lengths", "10.2.4 to 10.2.6",
                m("pole") + " and " + m("end_mass") + " geoms, " + m("cartpole.xml")],
               ["Pivot friction, inertia check", m("fit_swing.py"),
                m("pend_hinge") + " damping, frictionloss, " + m("cartpole.xml")],
               ["Stepper force", m("fit_stall.py"), "actuator forcerange, " + m("cartpole.xml") +
                "; " + m("STEP_ACCEL")],
               ["Encoder jitter", m("test_noise.py"), m("ENCODER_NOISE") + ", " + m("cartpole.py")],
               ["Command delay", m("compare_runs.py"), m("COMMAND_DELAY") + ", " +
                m("cartpole.py")],
               ["Sensor delay", m("fit_frequency.py"), m("SENSOR_DELAY") + ", " + m("cartpole.py")],
               ["Hanging angle", m("test_noise.py"), "Nothing: for information (see " +
                m("THETA_TRIM") + ")"],
               ["Upright zero error", m("check_shadow.py"), m("THETA_TRIM") + ", " +
                m("config.h") + " (firmware)"]],
              [1.75 * inch, 1.7 * inch, W - 3.45 * inch]),
        P("After every change: run the same test with " + m("--sim") + " and check that it now "
          "matches the real log. Then check the PID again in the simulation, and retrain the "
          "network: it learned the old model."),

        P("Sensor noise", H1),
        run("python test_noise.py --port COM5\npython test_noise.py --sim",
            note="10 s with the cart holding still and the pendulum hanging still. Nothing "
            "moves, so every change in the readings is noise."),
        P("The model's encoder is perfectly steady. If the real angle jitters by more than about "
          "a third of a step (RMS), put the printed number into " + m("ENCODER_NOISE") + " so "
          "training sees the same jitter. More than about 1.5 steps usually means a magnet off "
          "center or too far from the AS5600: fix the sensor rather than the model. The same "
          "run prints how far 'hanging' reads from ±180°. That is for information only: "
          "the AS5600 is not perfectly linear, so hanging and upright need not read exactly "
          "180° apart, and redoing " + m("zero_pend") + " moves both by the same amount. On "
          "the reference cart-pole, making hanging exact left upright 1.23° off, enough to "
          "make the PID run into the rail. Correct upright with " + m("THETA_TRIM") + " ("
          + m("check_shadow.py") + ")."),

        P("Delay", H1),
        P("A controller acts on what it measured a moment ago. Every millisecond between the "
          "pendulum moving and the cart answering costs stability, and the model only has the "
          "delays you give it. There are two, measured separately:"),
        B(["<b>Command to steps.</b> From the speed command to the step generator producing "
           "it. " + m("compare_runs.py") + " measures it inside each velocity-step log, from " +
           m("v_cmd") + " to " + m("v") + "; both are logged by the firmware, so USB timing "
           "does not enter. If the real one is slower, set " + m("COMMAND_DELAY") + " (in 5 ms "
           "periods).",
           "<b>Steps to reading.</b> From the cart moving to the angle reading changing: belt "
           "stretch, the encoder's filter, when it is read. Shaking the cart at higher and "
           "higher frequencies shows it as a phase lag that grows with frequency. " +
           m("fit_frequency.py") + " turns that into milliseconds; set " + m("SENSOR_DELAY") +
           "."]),
        P("In the closed loop the two add up the same way, but putting each where it was "
          "measured means rerunning that test with " + m("--sim") + " confirms the fix. "
          "Training still randomizes up to one extra period on top."),
        P("<b>Reducing it.</b> Before modeling a delay, see whether the firmware can lose it. "
          "Firmware 1.3.3 has three settings in " + m("config.h") + ", all at the library's "
          "and the chip's defaults until you change them:"),
        B([m("STEP_PLANNING_MS") + " (20): how far ahead the step generator plans. A new speed "
           "waits behind that much planned motion, and the model has no such wait: the most "
           "likely source of extra command delay. Try 4 to 6; if the stepper stutters at "
           "high speed, raise it.",
           m("STEP_TASK_MS") + " (4): how often that plan is refilled. Try 1.",
           m("ENC_SLOW_FILTER") + " (0 = 16 samples, about 2.2 ms): the AS5600's own "
           "smoothing. 3 = 2 samples, about 0.3 ms, but more jitter: run " +
           m("test_noise.py") + " again."]),
        P("Measure again after each change, and model only what is left. In simulation, 10 ms "
          "of delay the model lacked made the example network shake at about 5 Hz while the "
          "PID did not notice. The ω filter (" + m("SPEED_FILTER") + ") also delays, by about "
          "12 ms, but it is in the model; changing it means changing " + m("config.h") + " and "
          + m("cartpole.py") + " together, then retraining."),

        P("Frequency test", H1),
        run("python test_frequency.py --port COM5\npython test_frequency.py --sim\n"
            "python fit_frequency.py logs/freq_real.csv logs/freq_sim.csv",
            note="About 90 s with the pendulum hanging. The cart moves back and forth smoothly, "
            "up to 30 mm, at 7 frequencies set from the model's natural frequency fn. Those "
            "close to fn are left out: there the swing builds up too far."),
        output("What it prints when the real cart-pole has 15 ms of delay the model lacks",
               """ f (Hz)  f/fn | gain real    sim  ratio | phase real    sim   diff | match
   0.44  0.40 |     0.053  0.053   1.00 |        168    170   -2.4 | yes
   ...
   2.22  2.00 |     0.371  0.371   1.00 |        -12      0  -12.1 | NO
   3.33  3.00 |     0.318  0.314   1.01 |        -21     -3  -17.8 | NO

5 of 7 frequencies match (gain within 15%, phase within 10 deg)
delay the model lacks, from the phase at 2 fn and above: +15 ms
what to look at, in this order:
  * the real swing lags more and more at higher frequencies: set SENSOR_DELAY = 3 ..."""),
        KeepTogether([P("Reading the misses", head), table([["Pattern of the misses", "Look at"],
               ["Every gain off by about the same factor", "Pulley radius: does 'move 100' really "
                "move the cart 100 mm?"],
               ["Phase off just above fn", "The natural frequency: pendulum length, masses, "
                "inertia; the free swing test. Fix this first: until it matches, delay cannot be "
                "measured"],
               ["Gains below fn off", "The pendulum's mass and where it sits"],
               ["Phase lag growing with frequency", m("SENSOR_DELAY")],
               ["Gains at high frequency off", "The belt (actuator kp, kv), the cart's mass and "
                "armature"]],
              [2.3 * inch, W - 2.3 * inch])]),

        P("The closed loop", H1),
        run("python compare_controllers.py --sim\npython compare_controllers.py --port COM5\n"
            "python compare_controllers.py --report logs/compare_sim_*.json "
            "logs/compare_real_*.json",
            note="The same quiet hold and kick ladder as in section 13.9, for both "
            "controllers."),
        P("With a simulated and a real run, " + m("--report") + " prints real / sim for the "
          "quiet lean, acceleration, jerk, kick margin and recovery time. 1.0 means the model "
          "predicted the controller exactly. Expect the quiet numbers to come out higher on the "
          "real one: belt slack and vibration are not in the model. What matters is the kick "
          "margin: if the real one reaches less than 75% of the simulated one, the model is "
          "missing something that matters for control. Go back up the ladder; do not tune the "
          "controller around it."),

        KeepTogether([P("When are the practical limits reached?", H1),
        P("The same test also prints what each run ran into:"),
        table([["Indicator", "It means", "What would raise the limit"],
               ["Ladder ended by 'rail', track used 90% or more", "The track: the cart ran out of "
                "room before the pendulum fell", "Longer rails"],
               ["Acceleration at its maximum 5% or more of the kick time", "The motor: the "
                "controller asked for more than A_MAX", "More motor force or a lighter cart, "
                "then a higher A_MAX within the stall test's safe limit"],
               ["Speed command at V_MAX", "The step rate", "A higher V_MAX, within the stall "
                "test"],
               ["Quiet lean within 2 encoder steps", "The sensor: standing still cannot get "
                "much better", "A finer encoder, less jitter"],
               ["Ladder ended by 'fell', nothing at a limit", "The controller itself", "Better "
                "tuning or training"]],
              [1.85 * inch, 2.0 * inch, W - 3.85 * inch])]),
        P("You have reached the hardware's practical limit when two things hold at once: the "
          "real / sim ratios are close to 1, so the model can be trusted, and every run ends at "
          "one of the hardware limits above. From there, controller work brings little; only "
          "changing the hardware moves the limit. In the simulation, with the example "
          "controllers, both the PID and the network end at the track."),
        *rails_section(),
        callout([P("<b>In short.</b> Test without a controller first, and fix each mismatch "
                   "where it first appears, in the place the table above gives. Then compare "
                   "the controllers real against simulated. When the ratios are close to 1 and "
                   "every run ends at a hardware limit, the controller is done; the next "
                   "improvement is hardware.", boxtext)])]


def build_doc(path):
    title_ = "Steps 10 and 13 · Is the Simulation Right?"

    def footer(canvas, doc):
        canvas.saveState()
        canvas.setFont("Sans", 8)
        canvas.setFillColor(MUTED)
        canvas.drawString(0.9 * inch, 0.55 * inch, title_)
        canvas.drawRightString(letter[0] - 0.9 * inch, 0.55 * inch, f"{doc.page}")
        canvas.restoreState()
    doc = SimpleDocTemplate(path, pagesize=letter, leftMargin=0.9 * inch, rightMargin=0.9 * inch,
                            topMargin=0.85 * inch, bottomMargin=0.85 * inch, title=title_, author="")
    flat = []
    for x in story():
        flat.extend(x if isinstance(x, list) else [x])
    doc.build(flat, onFirstPage=footer, onLaterPages=footer)


if __name__ == "__main__":
    build_doc("/home/claude/docs_build/cartpole_sim_to_real.pdf")
    print("built")
