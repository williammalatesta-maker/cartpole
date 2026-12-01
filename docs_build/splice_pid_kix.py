"""PID guide 11.6.4, the 'only on the real cart-pole' table: a row for the slow sway
that more position integral (kix) holds down (reference cart-pole, 1 Dec 2026)."""
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pymupdf as f
from pdfedit import region, snippet
from hs import table

SRC = os.path.join(HERE, "..", "cartpole_sim", "documents", "cartpole_pid_guide.pdf")
OUT = "/tmp/cartpole_pid_guide.pdf"
src = f.open(SRC)
PG = 13                                   # page 14

row = table([[
    "Slow sway around the center, 0.2-0.4 Hz, a few mm, that the simulation does not show",
    "Something slow the model lacks, such as pivot friction near upright; the position "
    "integral works against it",
    "Raise <i>K</i><sub>ix</sub> by about half and redo the kick test (reference cart-pole: 0.10 to "
    "0.15 cut the sway from 3.4 to 0.6 mm RMS)"]], [151.2, 158.4, 172.8], header=False)
sn, s_top, s_bot = snippet([row], "/tmp/kix_snip.pdf")
RULE_Y, TEXT_Y = 350.0, 356.2             # the rule above 'Telemetry has gaps', its text
delta = (s_bot - s_top) + (TEXT_Y - RULE_Y)
print(f"rest of page 14 moves down {delta:.1f}; it now ends at {644.6 + delta:.0f} (footer 746)")

out = f.open()
out.insert_pdf(src, to_page=PG - 1)
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, region(src, PG, 0, RULE_Y + 0.6), 0)
pg.show_pdf_page(f.Rect(0, TEXT_Y - s_top, 612, TEXT_Y - s_top + 792), sn, 0)
pg.show_pdf_page(f.Rect(0, delta, 612, 792 + delta), region(src, PG, RULE_Y + 0.6, 740), 0)
pg.show_pdf_page(pg.rect, region(src, PG, 740, 792), 0)
if PG + 1 < len(src):
    out.insert_pdf(src, from_page=PG + 1)
out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)
print("wrote", OUT)
