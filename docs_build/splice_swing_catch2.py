"""Swing-up challenge 14.9.5: catch numbers with the mirror-symmetric balancing network.
The paragraph is typeset again and placed on the old one's first baseline."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
import pymupdf as f
from pdfedit import region, snippet, lines_with
from hs import P, body

SRC = "/home/claude/cartpole_sim/documents/cartpole_swingup_challenge.pdf"
src = f.open(SRC); PN = 8
first = lines_with(src[PN], "With the example networks in the simulation")[0]
last = lines_with(src[PN], "catcher is open ground.")[0]
base0 = first["spans"][0]["origin"][1]
txt = ("With the example networks in the simulation, 48 of 50 swing-ups were caught and "
       "balanced, against 49 with the PID; both failures reached the soft limit after the catch. "
       "The balancing network trains from within 6° of upright and is pushed often, which helps: "
       "a swing-up arrives at up to 1.5 rad/s with the cart moving. Starting more of its training "
       "episodes in such states, to make it an even better catcher, is open ground.")
sn, s_top, s_bot = snippet([P(txt, body)], "/tmp/sw_snip.pdf")
sb0 = sn[0].get_text("dict")["blocks"][0]["lines"][0]["spans"][0]["origin"][1]
n_old = 6; n_new = len(sn[0].get_text("dict")["blocks"][0]["lines"])
delta = (n_new - n_old) * 15.2
print("lines", n_old, "->", n_new)
cut0, cut1 = first["bbox"][1] - 2, last["bbox"][3] + 2
top = region(src, PN, 0, cut0); rest = region(src, PN, cut1, 740); foot = region(src, PN, 740, 792)
out = f.open(); out.insert_pdf(src, to_page=PN - 1)
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, top, 0)
pg.show_pdf_page(f.Rect(0, base0 - sb0, 612, base0 - sb0 + 792), sn, 0)
pg.show_pdf_page(f.Rect(0, delta, 612, 792 + delta), rest, 0)
pg.show_pdf_page(pg.rect, foot, 0)
out.insert_pdf(src, from_page=PN + 1)
out.set_metadata(src.metadata)
out.save("/home/claude/docs_build/cartpole_swingup_challenge.pdf", garbage=3, deflate=True)
