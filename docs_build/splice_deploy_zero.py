"""RL deploy guide: the zero check in 13.7 and the trained zero range in 13.8."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
import pymupdf as f
from pdfedit import replace_in_line, region, snippet
from hs import Paragraph, bullet, m

SRC = "/home/claude/cartpole_sim/documents/cartpole_rl_deploy_guide.pdf"
OUT = "/home/claude/docs_build/cartpole_rl_deploy_guide.pdf"
src = f.open(SRC)
replace_in_line(src[6], "does two things", "does three things")
replace_in_line(src[7], "only ±0.3°.", "up to ±0.9°; the zero check in section 13.7 measures yours.")

item = Paragraph(
    "<b>Zero check.</b> While the PID holds the cart still, the pendulum is upright on "
    "average, so the average θ it reads is the encoder's upright zero error. If that is more "
    "than the ±0.9° the network was trained for, the network leans all the time and walks the "
    "cart into the soft limit; the PID's integrator hides the same error. Set " +
    m("THETA_TRIM") + " in " + m("config.h") + " to the value it prints, upload, and run the "
    "shadow test again.", bullet, bulletText="3.")
sn, s_top, s_bot = snippet([item], "/tmp/dep_snip.pdf")
Y = 409.4 + 5.0                               # under item 2
delta = (s_bot - s_top) + 5.0
top = region(src, 6, 0, 411)
rest = region(src, 6, 412, 700)               # the figure and its caption
foot = region(src, 6, 740, 792)
out = f.open(); out.insert_pdf(src, to_page=5)
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, top, 0)
pg.show_pdf_page(f.Rect(0, Y - s_top, 612, Y - s_top + 792), sn, 0)
pg.show_pdf_page(f.Rect(0, delta, 612, 792 + delta), rest, 0)
pg.show_pdf_page(pg.rect, foot, 0)
print(f"caption now ends at {654.4 + delta:.0f} (footer 746)")
out.insert_pdf(src, from_page=7)
out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)

# section 13.11, question 4: training has pushes now
d = f.open(OUT)
replace_in_line(d[11], "The network never saw a kick during training, but survives them. Why might that",
                "Training kicks the network with up to 10 m/s². Did it survive bigger kicks? Why")
replace_in_line(d[11], "be? What would you add to the training to make it survive bigger ones?",
                "might it, or not? What would it learn if training never kicked it at all?")
# section 13.3: quantization measured on the new example network (quantize_policy.py --sweep)
q = d[3]
replace_in_line(q, "ran each version on 100 randomized", "ran each version on 50 randomized")
replace_in_line(q, "100 / 100", "50 / 50", count=4)
replace_in_line(q, "1.08°", "1.44°", count=2)
replace_in_line(q, "1.06°", "1.44°")
replace_in_line(q, "1.59°", "1.71°")
replace_in_line(q, "0.002", "0.006")
replace_in_line(q, "0.02", "0.03")
replace_in_line(q, "weights survive, with half again as much lean. The output changes by up to 0.07 on its",
                "weights survive, with a little more lean. The output changes by up to 0.15 on its")
replace_in_line(q, "0.07", "0.15")
d.save(OUT + ".tmp", garbage=3, deflate=True)
import os; os.replace(OUT + ".tmp", OUT)
