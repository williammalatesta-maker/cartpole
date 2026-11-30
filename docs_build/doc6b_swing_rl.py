"""Section 14.9 of the swing-up challenge: the RL track. Built as extra pages
(7 on) and spliced onto the existing PDF by splice_swing.py."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate, Table, TableStyle, KeepTogether

FG = "/home/claude/docs_build/figs/"
SP = "&nbsp;&nbsp;&nbsp;"
H1 = ParagraphStyle("h1n", parent=h1, leftIndent=6)
H2 = ParagraphStyle("h2n", parent=h2, leftIndent=6)
head = ParagraphStyle("boxhead", fontName="Sans-Bold", fontSize=9.5, leading=12, textColor=INK,
                      spaceAfter=4)
GREEN_BG, GREEN = colors.HexColor("#eaf5ee"), colors.HexColor("#2e8b57")
ORANGE_BG, ORANGE = colors.HexColor("#fdf0e9"), colors.HexColor("#eb6834")
BLUE_BG, BLUEC = colors.HexColor("#e8f0fb"), colors.HexColor("#2a78d6")


def box(rows, bg, edge):
    t = Table([[r] for r in rows], colWidths=[W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), bg),
                           ("LINEBEFORE", (0, 0), (0, -1), 3, edge),
                           ("LEFTPADDING", (0, 0), (-1, -1), 12), ("RIGHTPADDING", (0, 0), (-1, -1), 12),
                           ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
                           ("TOPPADDING", (0, 0), (-1, 0), 8), ("BOTTOMPADDING", (0, -1), (-1, -1), 8)]))
    return KeepTogether([t, Spacer(1, 8)])


def run(cmds, where="in the VS Code terminal", note=None):
    inner = Table([[Paragraph(cmds.replace("&", "&amp;").replace("<", "&lt;").replace("\n", "<br/>"),
                              codestyle)]], colWidths=[W - 24])
    inner.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.white),
                               ("LEFTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 5),
                               ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    rows = [Paragraph("<font name='Sans'>▶</font>&nbsp; RUN &nbsp;·&nbsp; " + where, head), inner]
    if note:
        rows.append(Paragraph(note, boxtext))
    return box(rows, GREEN_BG, GREEN)


def write(target, text):
    return box([Paragraph("<font name='Sans'>✎</font>&nbsp; YOU WRITE &nbsp;·&nbsp; " + target, head),
                Paragraph(text, boxtext)], ORANGE_BG, ORANGE)


def next_box(text):
    return box([Paragraph("<font name='Sans'>→</font>&nbsp; NEXT", head), Paragraph(text, boxtext)],
               BLUE_BG, BLUEC)


s = [P("14.9" + SP + "The RL track: a network swings it up", H1),
     P("Instead of writing the swing-up yourself, or as well as, you can train a network "
       "to do it with the tools of Steps 12 and 13. The network swings the pendulum up "
       "and brings it slowly over the top; your PID catches it, as in section 14.4. One "
       "network learning only the swing is far easier to train than one that also has to "
       "catch and balance, and the PID already does those well."),
     P("14.9.1" + SP + "What is different from Step 12", H2),
     table([["", "Balancing network (Step 12)", "Swing-up network"],
            ["Angle input", "θ", "sin θ and cos θ: θ jumps from +π to −π every time the "
             "pendulum passes the bottom"],
            ["Episodes start", "within 3° of upright", "hanging (±9°)"],
            ["Episodes end", "past 29°, at the rail, after 5 s", "at the rail, after 10 s"],
            ["Full action", "15 m/s²", "5 m/s²: gentler on the rail and the motor"],
            ["Discount γ", "0.99 (looks 0.5 s ahead)", "0.995 (1 s: one swing takes about "
             "a second)"],
            ["Training", "600,000 steps", "3,000,000 steps"],
            ["On the ESP32", "mode " + m("nn"), "mode " + m("nnswing") + ", then the PID"]],
           [1.15 * inch, 1.85 * inch, W - 3.0 * inch]),
     P("The environment is " + m("cartpole_swing_env.py") + ". It reuses the domain "
       "randomization of Step 12 and is supplied except for the reward."),

     P("14.9.2" + SP + "Write the reward", H2),
     write(m("cartpole_swing_env.py") + ", " + m("_reward()"),
           "Return about 1 when the pendulum is upright, still and centered, and about 0 "
           "when it hangs still. The docstring lists the pieces: how low it is, its energy, "
           "how far off center, effort and jerk."),
     P("Height alone is not enough. A hanging pendulum has to swing back and forth, a "
       "little higher each time, and early swings hardly raise it: the network finds "
       "no reward for trying and learns to sit still. The fix is the pendulum's "
       "<b>energy</b>, in units of <i>m g l</i>:"),
     code("energy = 0.5 * omega**2 / self.w0_sq + cos(theta)     -1 hanging still, +1 upright and still"),
     P("Rewarding energy close to 1 pays for every swing that goes higher, long before the "
       "pendulum gets near the top. Two more traps:"),
     *B(["<b>Keep the reward positive.</b> If every step costs something, ending the "
         "episode is the cheapest way out, and the network learns to drive into the rail "
         "at once. With a positive reward, crashing loses all the reward still to come.",
         "<b>Do not end the episode at the top.</b> The PID catches it on the ESP32, not "
         "in training. A network rewarded for being up, slow and centered learns to come "
         "up to the top slowly, again and again, and each time gives the PID a chance."]),

     P("14.9.3" + SP + "Train it and check it in the simulation", H2),
     run('''python train_policy.py --swing
python export_policy.py --swing
python evaluate_swing.py
python evaluate_swing.py --plot''',
         note="Training takes 3 million steps, from about 15 minutes to an hour depending "
         "on your computer; watch it with TensorBoard as in Step 12. The export writes " +
         m("nn_swing.h") + " for the firmware and " + m("swing_weights.npz") + ". " +
         m("evaluate_swing.py") + " runs 50 randomized swing-ups with your PID catching, "
         "using the exported numbers; " + m("--watch") + " shows them in the viewer."),
     P("The PID takes over only when " + m("catchable()") + " says it can: within 0.15 rad "
       "of upright as before, but also turning slower than 1.5 rad/s, and the cart within "
       "40 mm of the center and slower than 0.15 m/s. Your energy swing-up only checked "
       "the angle, because it arrives gently; the network does not have to."),
     fig(FG + "swing_nn_run.png", W * 0.66,
         "Figure 14.9-1. The example network in the simulation: about two seconds of "
         "pumping, then slow approaches to the top until one is catchable and the PID "
         "takes over (dashed line)."),
     P("RESULT_PARAGRAPH"),

     P("14.9.4" + SP + "Run it on the real cart-pole", H2),
     P("Rebuild and upload the firmware (version 1.3.1 or later) so it has " +
       m("nn_swing.h") + ", then:"),
     run("python run_real_controller.py --port COM5 --mode nnswing --seconds 25",
         note="As in section 14.6: the pendulum must hang still, then it swings up, the "
         "PID catches, and the run is scored. The same safety rules apply."),
     P("Expect the same sim-to-real gaps as in section 14.6, larger: pivot friction eats "
       "energy on every swing, and the network has only ever seen the pivot friction you "
       "measured, give or take the randomization. If it never quite gets over the top, "
       "check the free-swing test (section 10.3.1 of the model verification guide) and "
       "retrain."),
     P("14.9.5" + SP + "Catch with the balancing network", H2),
     P("The PID does not have to do the catching: the balancing network from Step 13 can "
       "take over instead, so that the whole run is learned. Add " + m("nn") + " to the "
       "mode:"),
     run('''python evaluate_swing.py --catch nn
python run_real_controller.py --port COM5 --mode nnswing --catch nn --seconds 25''',
         note="In the Serial Monitor it is " + m("nnswing nn") + ". It works for your "
         "hand-written swing-up too (" + m("swing nn") + "). Both networks must be "
         "exported, and the firmware rebuilt."),
     P("With the example networks in the simulation, 45 of 50 swing-ups were caught and "
       "balanced, against 49 with the PID; all five failures reached the soft limit soon "
       "after the catch. The balancing network learned to balance from within 3° of "
       "upright, nearly still, and a swing-up arrives at up to 1.5 rad/s with the cart "
       "moving. Starting 30% of its training episodes in such states did not help (44 of "
       "50). Making the network a better catcher is open ground."),
     P("<b>Hand in</b> the same as section 14.7, for the network. If you did both tracks, "
       "compare them: time to the catch, largest |<i>x</i>|, and successes out of 5."),
     next_box("This is the last step of the course. Hand in what section 14.7 asks for.")]


def build_extra(path, first_page):
    title_ = "Step 14 · Challenge: Swing It Up"

    def footer(canvas, doc):
        canvas.saveState()
        canvas.setFont("Sans", 8)
        canvas.setFillColor(MUTED)
        canvas.drawString(0.9 * inch, 0.55 * inch, title_)
        canvas.drawRightString(letter[0] - 0.9 * inch, 0.55 * inch, f"{doc.page + first_page - 1}")
        canvas.restoreState()
    doc = SimpleDocTemplate(path, pagesize=letter, leftMargin=0.9 * inch, rightMargin=0.9 * inch,
                            topMargin=0.85 * inch, bottomMargin=0.85 * inch, title=title_, author="")
    flat = []
    for x in s:
        flat.extend(x if isinstance(x, list) else [x])
    doc.build(flat, onFirstPage=footer, onLaterPages=footer)


if __name__ == "__main__":
    res = open("/home/claude/docs_build/swing_result.txt").read().strip()
    s[s.index(next(x for x in s if isinstance(x, Paragraph) and x.text == "RESULT_PARAGRAPH"))] = P(res)
    build_extra("/home/claude/docs_build/swing_extra.pdf", 7)
    print("built")
