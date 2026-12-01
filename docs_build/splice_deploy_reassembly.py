"""RL deploy guide, section 13.7: redo the pendulum zero and THETA_TRIM after any reassembly.
The paragraph goes under the 'Arithmetic check fails' table (top of page 8); 13.9 moves
to the top of page 9, which had room."""
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pymupdf as f
from pdfedit import region, snippet
from hs import Paragraph, body, m

SRC = os.path.join(HERE, "..", "cartpole_sim", "documents", "cartpole_rl_deploy_guide.pdf")
OUT = "/tmp/cartpole_rl_deploy_guide.pdf"
src = f.open(SRC)
P8, P9 = 7, 8                                 # page indexes

para = Paragraph(
    "<b>After any reassembly.</b> The cart-pole is made of 3D-printed parts, so taking the "
    "pendulum, pivot or encoder mount apart and putting it back can shift the magnet against "
    "the sensor by a fraction of a degree, even when nothing seems to have moved. Every time "
    "it has been taken apart: let the pendulum hang perfectly still and redo " + m("zero_pend") +
    ", then repeat the zero check above and add the value " + m("check_shadow.py") +
    " prints to " + m("THETA_TRIM") + " until it reads near 0. A new " + m("zero_pend") +
    " makes the old " + m("THETA_TRIM") + " wrong, because the trim is measured from the "
    "hanging zero. If the PID now walks into the rail, set " + m("THETA_TRIM") +
    " to 0, upload, and start the zero check again.", body)
sn, s_top, s_bot = snippet([para], "/tmp/reasm_snip.pdf")

TABLE_END, HEAD_8 = 221.5, 245.8              # table's last rule; the 13.8 heading
Y = TABLE_END + 12.0                          # paragraph top
delta = (Y + (s_bot - s_top) + (HEAD_8 - TABLE_END)) - HEAD_8
CUT = 540.0                                   # above the 13.9 heading (551.2)
print(f"13.8 moves down {delta:.1f}; 'Arming works' now ends at {524.8 + delta:.0f} (footer 746)")

out = f.open()
out.insert_pdf(src, to_page=P8 - 1)
pg = out.new_page(width=612, height=792)      # page 8
pg.show_pdf_page(pg.rect, region(src, P8, 0, 230), 0)
pg.show_pdf_page(f.Rect(0, Y - s_top, 612, Y - s_top + 792), sn, 0)
pg.show_pdf_page(f.Rect(0, delta, 612, 792 + delta), region(src, P8, 230, CUT), 0)
pg.show_pdf_page(pg.rect, region(src, P8, 740, 792), 0)

pg = out.new_page(width=612, height=792)      # page 9: 13.9 from page 8, then the old page 9
up = 73.8 - 551.2                             # the 13.9 heading to the top of the page
down = (705.1 + 15.2 + up) - 69.7             # the old page 9's first line follows item 2
print(f"old page 9 moves down {down:.1f}; it now ends at {509 + down:.0f}")
pg.show_pdf_page(f.Rect(0, up, 612, 792 + up), region(src, P8, CUT, 720), 0)
pg.show_pdf_page(f.Rect(0, down, 612, 792 + down), region(src, P9, 0, 740), 0)
pg.show_pdf_page(pg.rect, region(src, P9, 740, 792), 0)

out.insert_pdf(src, from_page=P9 + 1)
out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)
print("wrote", OUT)
