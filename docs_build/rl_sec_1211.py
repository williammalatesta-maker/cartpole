"""Section 12.11 of the RL guide, 'Why the network trains in the simulation',
spliced onto page 12 above 'Further reading' (which becomes 12.12)."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate

h1n = ParagraphStyle("h1n", fontName="Sans-Bold", fontSize=13.5, leading=17,
                     leftIndent=6, textColor=INK, spaceAfter=6)
bul = ParagraphStyle("bul", parent=bullet, leftIndent=20, bulletIndent=9)
SP = "&nbsp;&nbsp;&nbsp;"

s = [P("12.11" + SP + "Why the network trains in the simulation", h1n),
     P("The PID gains came from a few measured numbers (section 11.4); you could even "
       "have tuned them by hand on the real cart-pole. The network has no such shortcut: "
       "PPO learns by trial and error, and needs far more trials than the real "
       "cart-pole can give:"),
     *B(["<b>Volume.</b> 600,000 steps: thousands of short episodes.",
         "<b>Resets.</b> Early networks fall at once; each fall needs someone to stand "
         "the pendulum back up.",
         "<b>Safety.</b> Early networks act almost at random, driving the cart into the "
         "end stops.",
         "<b>Variety.</b> Randomizing masses, friction and delays (section 12.7) is easy "
         "in the simulation and impossible on one real cart-pole."]),
     P("So the network is only as good as its simulation, which is why Steps 9 and 10 "
       "matched the model to the real cart-pole. This holds for <i>model-free</i> methods "
       "like PPO; model-based methods such as PILCO have learned a real cart-pole from "
       "under a minute of data, by fitting a model to what they measure.")]
s[2:-1] = B([p.text for p in s[2:-1]], bul)

doc = SimpleDocTemplate("/home/claude/docs_build/sec1211.pdf", pagesize=letter,
                        leftMargin=58.8, rightMargin=58.8, topMargin=61.2, bottomMargin=40)
doc.build(s)
print("built")
