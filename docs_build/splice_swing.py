"""Point section 14.8 of the swing-up challenge at the new 14.9, move its NEXT box
to the end, and append the pages of section 14.9 (swing_extra.pdf)."""
import pymupdf as f

SRC = "/tmp/cz/cartpole_sim/documents/cartpole_swingup_challenge.pdf"
OUT = "/home/claude/docs_build/cartpole_swingup_challenge.pdf"
SERIF = "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf"
INK = (0x2b / 255,) * 3

src = f.open(SRC)
extra = f.open("/home/claude/docs_build/swing_extra.pdf")
out = f.open()
out.insert_pdf(src)
pg = out[5]
# 1. the last "Going further" bullet: one line pointing to 14.9
pg.add_redact_annot(f.Rect(70, 500.5, 547.2, 531))
# 2. the NEXT box (it moves to the end of 14.9)
pg.add_redact_annot(f.Rect(60, 534, 548, 583))
pg.apply_redactions(images=f.PDF_REDACT_IMAGE_NONE,
                    graphics=f.PDF_REDACT_LINE_ART_REMOVE_IF_TOUCHED)
pg.insert_text((73.8, 512.1), "•", fontname="DVS", fontfile=SERIF, fontsize=10, color=INK)
pg.insert_text((84.8, 512.1), "Do the swing-up with reinforcement learning instead: section 14.9.",
               fontname="DVS", fontfile=SERIF, fontsize=10.5, color=INK)
out.insert_pdf(extra)
out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)
print("pages", len(out))
