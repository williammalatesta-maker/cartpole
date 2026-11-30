"""cartpole_rl_troubleshooting.pdf: when the network will not learn (Step 12 companion)."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate, Table, TableStyle, KeepTogether

kicker = ParagraphStyle("kicker", fontName="Sans-Bold", fontSize=8.5, leading=11,
                        textColor=ACCENT, spaceAfter=6)
H1 = ParagraphStyle("h1i", parent=h1, leftIndent=6)
head = ParagraphStyle("boxhead", fontName="Sans-Bold", fontSize=9.5, leading=12, textColor=INK,
                      spaceAfter=4)
GREEN_BG, GREEN = colors.HexColor("#eaf5ee"), colors.HexColor("#2e8b57")
BLUE_BG, BLUEC = colors.HexColor("#e8f0fb"), colors.HexColor("#2a78d6")


def box(rows, bg, edge):
    t = Table([[r] for r in rows], colWidths=[W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), bg),
                           ("LINEBEFORE", (0, 0), (0, -1), 3, edge),
                           ("LEFTPADDING", (0, 0), (-1, -1), 12), ("RIGHTPADDING", (0, 0), (-1, -1), 12),
                           ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
                           ("TOPPADDING", (0, 0), (-1, 0), 8), ("BOTTOMPADDING", (0, -1), (-1, -1), 8)]))
    return KeepTogether([t, Spacer(1, 8)])


def run(cmds, note=None, where="in the VS Code terminal"):
    inner = Table([[Paragraph(cmds.replace("&", "&amp;").replace("<", "&lt;").replace("\n", "<br/>"),
                              codestyle)]], colWidths=[W - 24])
    inner.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.white),
                               ("LEFTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 5),
                               ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    rows = [Paragraph("<font name='Sans'>▶</font>&nbsp; RUN &nbsp;·&nbsp; " + where, head), inner]
    if note:
        rows.append(Paragraph(note, boxtext))
    return box(rows, GREEN_BG, GREEN)


def output(title, text):
    """What a script prints, for reading."""
    inner = Table([[Paragraph(text.replace("&", "&amp;").replace("<", "&lt;").replace(" ", "&nbsp;")
                              .replace("\n", "<br/>"), ParagraphStyle("o", parent=codestyle, fontSize=7.4,
                                                                       leading=9.2))]], colWidths=[W - 24])
    inner.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.white),
                               ("LEFTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 5),
                               ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    return box([Paragraph(title.upper() + " &nbsp;·&nbsp; for reading, nothing to type", head), inner],
               colors.HexColor("#f3f2ee"), colors.HexColor("#9a9a9a"))


s = [P("STEP 12 &nbsp;·&nbsp; A COMPANION TO THE RL GUIDE", kicker),
     P("When the Network Won't Learn", title),
     P("Check the environment first, then read the training numbers", subtitle),
     P("When PPO fails on this problem, the cause is almost always in the two functions you "
       "wrote, " + m("_get_obs()") + " and " + m("_reward()") + ", not in PPO's settings. "
       "Training cannot fix a wrong sign or a reward that pays for falling, and halving the "
       "learning rate will not either. So work in this order:"),
     *N(["<b>Check the environment</b> with " + m("check_env.py") + ", before training. A few "
         "seconds.",
         "<b>Train</b>, and let " + m("read_training.py") + " put the numbers into words.",
         "<b>Change one thing</b> from the table at the end, and train again."]),

     P("Check the environment before training", H1),
     run("python check_env.py",
         note="It tests your " + m("cartpole_env.py") + " three ways: each observation "
         "against a known state, the reward for typical single steps, and the total reward "
         "of whole episodes for three behaviors."),
     table([["Check", "What it asks", "Typical mistake it catches"],
            ["Observations", "Upright and still gives zeros? A cart to the right gives a "
             "positive <i>x</i>, in slot 0 only? And so on for each slot.",
             "Two slots swapped; a minus sign; a value 100 times too big; theta_offset "
             "forgotten"],
            ["One step", "Does a perfect step score about +1, and each fault (lean, off "
             "center, effort, jerk) cost something?", "A missing term; a sign error; an "
             "angle in degrees"],
            ["Whole episodes", "Does a good controller (a PID built into the script) earn far "
             "more than doing nothing or pushing at random?", "A reward that makes falling "
             "pay, so PPO learns to fall"]],
           [1.05 * inch, 2.9 * inch, W - 3.95 * inch]),
     KeepTogether([P("An example: a reward without the +1, so every step scores a little below 0:"),
     output("What it prints", """2. Reward for one step (_reward)
        upright, centered, still      +0.000
        leaning 0.05 rad (3 deg)      -0.031
        ...
  [FIX ] a good-but-not-perfect step (-0.06) scores below 0. Then every step costs,
         falling ENDS the cost, and the network learns to fall at once.

3. Whole episodes: does good balancing earn the most?
        a good controller (PID)    return    -10.2   up 10.00 s of 10   fell 0/5
        doing nothing              return    -57.5   up 0.48 s of 10   fell 5/5
  [FIX ] balancing earns only 0.02 more per step than falling: too little to learn from.""")]),
     P("Fix every <b>[FIX]</b> line before training. A <b>[look]</b> line is a warning: "
       "read it and decide."),

     P("Reward mistakes, and why they fail", H1),
     P("PPO does exactly one thing: it finds the actions that collect the most reward over an "
       "episode. It does not know what you meant. Every shortcut your reward leaves open, it "
       "will find:"),
     table([["Mistake", "What PPO learns", "Fix"],
            ["Normal steps score below 0 (penalties only, no +1)", "To fall at once: falling "
             "ends the episode, and with it the losses", "Start from +1 per step; keep a "
             "good step above about +0.8"],
            ["Penalties far bigger than +1", "The same: a slightly wobbly step already loses",
             "Divide by the edge of what is acceptable (0.2 rad, 0.1 m), so each penalty is "
             "about 1 there"],
            ["Angle in degrees", "Nothing useful: penalties in the hundreds drown everything",
             "Radians, as in the state dictionary"],
            ["No position term", "To balance while drifting into the end of the rail",
             "Add (<i>x</i> / 0.1)²"],
            ["No smoothness term", "Chattering commands; fine in the simulation, jolts on "
             "the real cart", "Add (<i>a</i> − <i>a</i><sub>prev</sub>)²"],
            ["Rewarding something it cannot see", "Little: it cannot tell when it earned it",
             "Reward only what follows from the observation"],
            ["Effort penalty too heavy", "To do too little, too late", "Keep it small "
             "(0.05)"]],
           [1.75 * inch, 2.35 * inch, W - 4.1 * inch]),
     P("The swing-up network (section 14.9.2 of the swing-up challenge) adds two more: height "
       "alone gives nothing to learn from early on, so reward the pendulum's energy too; and "
       "do not end its episodes at the top."),

     P("Read the training numbers", H1),
     P("TensorBoard shows a dozen curves, and few of them help. " + m("read_training.py") +
       " picks out the ones that do, prints them every tenth of the run, and says what they "
       "mean. Run it in a second terminal while training runs, or afterwards:"),
     run("python read_training.py --explain",
         note="Without " + m("--explain") + " it leaves out what each column means. It reads "
         "the latest run in " + m("runs/") + "; give a folder to read another one."),
     output("What it prints for a healthy run", """    steps  ep len  avg r  test len  noise  critic     kl  clip
    8,192      90  +0.25         -   0.36   -0.00  0.002  0.01
   62,259     134  +0.37       194   0.36    0.77  0.005  0.04
  116,326     275  +0.79       297   0.34    0.92  0.003  0.02
  170,393     463  +0.83       552   0.30    0.91  0.002  0.01
  224,460     659  +0.86       935   0.27    0.91  0.003  0.01
  278,528     893  +0.89       983   0.21    0.83  0.004  0.03

What it means
  * Nothing looks wrong. Still learning: keep going, and watch the test length
    climb toward the full episode."""),
     table([["Column", "What it is", "Healthy", "Trouble"],
            ["ep len", "How long training episodes last (2000 = 10 s)", "Climbs", "Stuck "
             "below 100: the environment, not PPO"],
            ["avg r", "Reward per step in training", "Rises toward +1", "Below 0: falling "
             "pays"],
            ["test len", "The check-up without noise", "Reaches 2000 and stays", "Rose, then "
             "collapsed (see kl)"],
            ["noise", "Randomness PPO adds (std)", "Falls slowly", "Grows: the reward "
             "favors nothing"],
            ["critic", "How well the return is predicted (0 to 1)", "Climbs toward 1",
             "Near 0 late: reward too big or erratic"],
            ["kl, clip", "How big each update is", "kl under 0.03, clip under 0.3", "Above: "
             "updates too big"]],
           [0.75 * inch, 2.15 * inch, 1.45 * inch, W - 4.35 * inch]),
     P("The same training with the penalties-only reward from the first example, for comparison: the "
       "episodes never get longer, and the reward per step stays below 0."),
     output("What it prints for a broken reward", """    steps  ep len  avg r  test len  noise  critic     kl  clip
    8,192      83  -0.80         -   0.36   -0.00  0.002  0.00
   86,016      70  -0.64        66   0.31    0.14  0.003  0.03
  163,840      46  -0.71        45   0.25    0.57  0.002  0.01

What it means
  * Training episodes average -0.71 reward per step: below 0, so every extra step
    loses reward and falling early pays. The reward needs fixing, not PPO:
    run python check_env.py."""),

     P("What to change", H1),
     P("Change one thing at a time, and keep a copy of what worked. The learning rate is the "
       "answer to exactly one symptom:"),
     table([["Symptom", "Likely cause", "Change"],
            ["ep len stuck below 100 after 150,000 steps", "Observation or reward mistake",
             m("check_env.py") + ", then fix " + m("_get_obs()") + " or " + m("_reward()")],
            ["avg r below 0", "Normal steps score below 0", "Add the +1; shrink the penalties"],
            ["Learned, then test len collapsed, and kl or clip high", "Updates too big",
             "Halve " + m("learning_rate")],
            ["Learned, then dipped, kl and clip normal", "Normal PPO wandering", "Keep going; " +
             m("best_model.zip") + " keeps the best"],
            ["Climbs, but too slowly", "Too much noise, or randomization too wide",
             "Lower " + m("log_std_init") + "; narrow the randomization, widen it later"],
            ["Noise growing", "The reward favors nothing clearly", m("check_env.py") +
             ": its whole-episode check"],
            ["Critic near 0 late in training", "Reward far too large or erratic",
             m("check_env.py") + ": its one-step check"],
            ["Passes in training, fails " + m("evaluate_policy.py"), "Too little "
             "randomization", "Widen it toward your measurement uncertainty"],
            ["Everything checks out, still stuck", "An unlucky start", "Change " + m("SEED") +
             " in " + m("train_policy.py") + " and train again"]],
           [2.1 * inch, 1.85 * inch, W - 3.95 * inch]),
     KeepTogether([P("When it trains, but fails later", H1),
     P("A network that looked fine in training can still fail in " + m("nn_balance.py") + ", in "
       "the kick test or on the real cart-pole. Each of these has one usual cause:"),
     table([["Symptom", "Likely cause", "Check / change"],
            ["Balanced in training and " + m("watch_best.py") + ", falls in " +
             m("nn_balance.py"), m("_get_obs()") + " differs from the observation the "
             "firmware builds", m("check_env.py") + " check 1. Restore " + m("_get_obs()") +
             "; put other scales in " + m("OBS_SCALE") + "; retrain"],
            ["Falls only with " + m("--exported"), m("policy_weights.npz") + " is from an "
             "older network", m("python export_policy.py")],
            ["Stands still, but falls after a flick or takes seconds to settle",
             "Too few pushes in training, or trained too briefly", "Keep " + m("PUSHES = True") +
             "; train until the test length sits at 2000"],
            ["Shadow test: the arithmetic passes, but the suggestion has a steady offset",
             "The real upright zero is off by more than training covered (±0.9°)",
             m("check_shadow.py") + " measures it; set " + m("THETA_TRIM") + " in " +
             m("config.h")],
            ["On the real cart-pole it leans and walks into the soft limit within seconds",
             "The same zero error. The PID's integrator hides it; the network has none",
             "The same: " + m("THETA_TRIM") + ", then the shadow test again"]],
           [2.1 * inch, 1.85 * inch, W - 3.95 * inch])]),
     callout([P("<b>In short.</b> Run " + m("check_env.py") + " before every training run "
                "after you change the environment. When a run fails, read it with " +
                m("read_training.py") + " before changing anything, and change the "
                "environment before you change PPO.", boxtext)])]


def build_doc(path):
    title_ = "Step 12 · When the Network Won't Learn"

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
    for x in s:
        flat.extend(x if isinstance(x, list) else [x])
    doc.build(flat, onFirstPage=footer, onLaterPages=footer)


build_doc("/home/claude/docs_build/cartpole_rl_troubleshooting.pdf")
print("built")
