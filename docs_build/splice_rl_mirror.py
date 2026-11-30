"""RL guide: the mirror-symmetric actor, and numbers from its training run."""
import sys, os
sys.path.insert(0, "/home/claude/docs_build")
import pymupdf as f
from pdfedit import replace_in_line, region, snippet
from hs import P, m, body

SRC = "/home/claude/cartpole_sim/documents/cartpole_rl_guide.pdf"
OUT = "/home/claude/docs_build/cartpole_rl_guide.pdf"
src = f.open(SRC)
replace_in_line(src[7], "The policy network (Figure 12.5-1)", "The policy network (Figure 12.5-1), without biases")

# ---- page 5: the paragraph under Figure 12.5-1
txt = ("Each neuron multiplies its inputs by weights, adds them up and passes the sum through a "
       "smooth squashing function (tanh). The roughly 1,200 weights start out random; training "
       "adjusts them. Small enough to run on the ESP32 in well under a millisecond. One piece of "
       "physics is built in: left and right are the same problem, so flipping the sign of every "
       "input must flip the output. Leaving out the constant (<b>bias</b>) that neurons usually "
       "add guarantees it, because tanh(−z) = −tanh(z) (" + m("mirror_policy.py") + "). The "
       "network cannot learn one side better than the other, and it trains more steadily.")
sn, s_top, s_bot = snippet([P(txt, body)], "/tmp/rl_p5_snip.pdf")
O_TOP = 616.8
print(f"page 5: paragraph now ends at {O_TOP + s_bot - s_top:.0f} (footer 746)")
top = region(src, 4, 0, 612)
foot = region(src, 4, 740, 792)
out = f.open(); out.insert_pdf(src, to_page=3)
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, top, 0)
pg.show_pdf_page(f.Rect(0, O_TOP - s_top, 612, O_TOP - s_top + 792), sn, 0)
pg.show_pdf_page(pg.rect, foot, 0)
out.insert_pdf(src, from_page=5)

if "--part2" in sys.argv:
    import splice_rl_mirror2
    splice_rl_mirror2.apply(out)
out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)
