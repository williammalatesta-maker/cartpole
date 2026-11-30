"""Add the 'Angle loop only' note to section 11.3 (page 7 of the PID guide)."""
import pymupdf as f
SRC = "/home/claude/cartpole_sim/documents/cartpole_pid_guide.pdf"
OUT = "/home/claude/docs_build/cartpole_pid_guide.pdf"
src = f.open(SRC); note = f.open("/home/claude/docs_build/pid_note.pdf")
PG = 6
BOX_T, BOX_B = 6.0, 67.6                  # the note's box in pid_note.pdf
Y_NOTE = 205.0                            # where it goes on the page
S = (Y_NOTE + (BOX_B - BOX_T) + 10) - 215.0   # how far the heading moves down
IMG = f.Rect(84.096, 295.4, 527.904, 541.712)
img_top = 293.5 + S + 2
scale = (541.5 - img_top) / IMG.height


def region(keep):
    t = f.open(); t.insert_pdf(src, from_page=PG, to_page=PG); pg = t[0]
    for r in (f.Rect(0, 0, 612, keep.y0), f.Rect(0, keep.y1, 612, 792)):
        if r.height > 0:
            pg.add_redact_annot(r)
    pg.apply_redactions(images=f.PDF_REDACT_IMAGE_REMOVE,
                        graphics=f.PDF_REDACT_LINE_ART_REMOVE_IF_TOUCHED)
    return t


top, mid, fig, rest = (region(f.Rect(0, 0, 612, 206)), region(f.Rect(0, 214, 612, 293.5)),
                       region(f.Rect(0, 294.5, 612, 542.5)), region(f.Rect(0, 543, 612, 792)))
out = f.open(); out.insert_pdf(src, to_page=PG - 1)
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, top, 0)
pg.show_pdf_page(f.Rect(0, Y_NOTE - BOX_T, 612, Y_NOTE - BOX_T + 792), note, 0)
pg.show_pdf_page(f.Rect(0, S, 612, 792 + S), mid, 0)
w, h = IMG.width * scale, IMG.height * scale
x0 = (612 - w) / 2
pg.show_pdf_page(f.Rect(x0, img_top, x0 + w, img_top + h), fig, 0, clip=IMG)
pg.show_pdf_page(pg.rect, rest, 0)
out.insert_pdf(src, from_page=PG + 1)
out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)
print("scale %.2f, pages %d" % (scale, len(out)))
