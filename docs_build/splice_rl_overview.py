"""RL guide (Step 12): short additions for the big picture.
  12.1.1  The whole process at a glance: one line per part (end of 12.1, page 2).
          12.2 and the top of page 3 move down a page; 12.3 then ends page 4,
          and 12.4 still starts a page, so nothing after it moves.
  12.4    'Choosing the weights': three rules, under the shortcut list.
  12.8    gamma row: the horizon formula."""
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pymupdf as f
from reportlab.platypus import Paragraph, Spacer
from pdfedit import region, snippet, replace_in_line, font
from hs import h2, body, bullet, table, m

SRC = os.path.join(HERE, "..", "cartpole_sim", "documents", "cartpole_rl_guide.pdf")
OUT = "/tmp/cartpole_rl_guide.pdf"
src = f.open(SRC)
TOP, FOOT = 73.8, 740.0

# ---- 12.1.1 the map --------------------------------------------------------------
rows = [["<b>Part</b>", "<b>What it is</b>", "<b>Section</b>"],
        ["Environment", "The simulated cart-pole the agent practices on (" + m("cartpole_env.py") + ")", "12.6"],
        ["Observation", "What the network sees each step: x, v, θ, ω, previous action", "12.2"],
        ["Action", "What it does: one cart acceleration", "12.3"],
        ["Reward", "The score for each step: +1 for staying up, minus penalties", "12.4"],
        ["Policy", "The neural network that turns the observation into the action", "12.5"],
        ["Training", "PPO: try, score, nudge the network toward what scored better", "12.8"],
        ["Evaluation", "Tests training never ran: survival, quality, pushes, export", "12.9"],
        ["Deployment", "Export to the ESP32 and run it on the real cart-pole", "Step 13"]]
story = [Paragraph("12.1.1&nbsp;&nbsp;&nbsp;The whole process at a glance", h2),
         Paragraph("Each part has its own section; this is how they fit together.", body),
         table(rows, [92, 330, 60.4])]
mp, m_top, m_bot = snippet(story, "/tmp/map_snip.pdf")

# ---- 12.4 choosing the weights -----------------------------------------------------
rules = [Paragraph("<b>Choosing the weights:</b>", body),
         Paragraph("A weight is the share of the +1 given up at the edge size: 0.3 (x / 0.1 m)² "
                   "costs 30% of a step at 100 mm off center, but only 0.3% at 10 mm. A square "
                   "barely notices small errors.", bullet, bulletText="•"),
         Paragraph("Scaling every term by the same factor, the +1 and the fall included, changes "
                   "nothing. Changing one weight shifts the balance between the goals.",
                   bullet, bulletText="•"),
         Paragraph("Keep every upright step between 0 and +1, change one weight at a time, and "
                   "check the result against what the change was meant to fix.",
                   bullet, bulletText="•")]
rl, r_top, r_bot = snippet(rules, "/tmp/rules_snip.pdf")

out = f.open()
out.insert_pdf(src, to_page=0)                                  # page 1

# page 2: the end of 12.1, then the map
H2_GAP = 366.2 - 339.8                                          # last line -> next heading
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, region(src, 1, 0, 355), 0)
y = 339.8 + H2_GAP - 6                                          # an h2 sits a little closer
pg.show_pdf_page(f.Rect(0, y - m_top, 612, y - m_top + 792), mp, 0)
print(f"page 2: map ends at {y - m_top + m_bot:.0f} (footer {FOOT:.0f})")
pg.show_pdf_page(pg.rect, region(src, 1, FOOT, 792), 0)

# page 3: 12.2 (from page 2) and the observation rules and table (top of page 3)
pg = out.new_page(width=612, height=792)
up = TOP - 366.2
pg.show_pdf_page(f.Rect(0, up, 612, 792 + up), region(src, 1, 355, FOOT), 0)
down = (686.7 + 18.2 + up) - 66.9                               # list continues after a body line
pg.show_pdf_page(f.Rect(0, down, 612, 792 + down), region(src, 2, 0, 350), 0)
print(f"page 3: ends at {345 + down:.0f}")
pg.show_pdf_page(pg.rect, region(src, 2, FOOT, 792), 0)        # footer says 3

# page 4: 12.3
pg = out.new_page(width=612, height=792)
up = TOP - 364.8
pg.show_pdf_page(f.Rect(0, up, 612, 792 + up), region(src, 2, 350, FOOT), 0)
print(f"page 4: 12.3 ends at {600 + up:.0f}")
pg.show_pdf_page(pg.rect, region(src, 2, FOOT, 792), 0)        # footer: renumbered below

# page 5 (old 4): 12.4 plus the rules
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, src, 3)
y = 543.0 + 10.0
pg.show_pdf_page(f.Rect(0, y - r_top, 612, y - r_top + 792), rl, 0)
print(f"page 5: rules end at {y - r_top + r_bot:.0f}")

out.insert_pdf(src, from_page=4)                                # old 5..12 -> 6..13
out.set_metadata(src.metadata)
out.save(OUT + ".tmp", garbage=3, deflate=True)

# page numbers in the footers (from page 4 on, each is one more) and the gamma row
def page_number(page, new):
    """Rewrite the footer's page number (right-aligned), whatever it says now."""
    for b in page.get_text("dict")["blocks"]:
        for ln in b.get("lines", []):
            t = "".join(sp["text"] for sp in ln["spans"]).strip()
            if ln["bbox"][1] > 740 and t.isdigit():
                sp = ln["spans"][0]
                r = f.Rect(ln["bbox"])
                page.add_redact_annot(f.Rect(r.x0 - 0.5, r.y0 + 1.5, r.x1 + 0.5, r.y1 - 1.5), fill=False)
                page.apply_redactions(images=f.PDF_REDACT_IMAGE_NONE,
                                      graphics=f.PDF_REDACT_LINE_ART_NONE, text=f.PDF_REDACT_TEXT_REMOVE)
                base, path, fo = font(sp["font"])
                c = sp["color"]; col = ((c >> 16) / 255, ((c >> 8) & 255) / 255, (c & 255) / 255)
                x = r.x1 - fo.text_length(str(new), fontsize=sp["size"])
                kw = dict(fontname=base) if path is None else dict(
                    fontname="pe" + base.replace("-", ""), fontfile=path)
                page.insert_text((x, sp["origin"][1]), str(new), fontsize=sp["size"], color=col, **kw)
                return
    raise ValueError(f"no page number on page {page.number + 1}")


d = f.open(OUT + ".tmp")
for i in range(3, len(d)):
    page_number(d[i], i + 1)
replace_in_line(d[8], "How far ahead it cares: about 0.5 s",
                "How far ahead it cares: 5 ms ÷ (1 − γ) ≈ 0.5 s")
d.save(OUT, garbage=3, deflate=True)
print("wrote", OUT, len(d), "pages")
