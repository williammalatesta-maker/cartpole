"""Small helpers to edit text in the built PDFs in place (PyMuPDF)."""
import pymupdf as f
D = "/usr/share/fonts/truetype/dejavu/"
FILES = {"DejaVuSerif": "DejaVuSerif.ttf", "DejaVuSerif-Bold": "DejaVuSerif-Bold.ttf",
         "DejaVuSerif-Italic": "DejaVuSerif-Italic.ttf", "DejaVuSans": "DejaVuSans.ttf",
         "DejaVuSans-Bold": "DejaVuSans-Bold.ttf", "DejaVuSansMono": "DejaVuSansMono.ttf",
         "DejaVuSansMono-Bold": "DejaVuSansMono-Bold.ttf",
         "DejaVuSerif-BoldItalic": "DejaVuSerif-BoldItalic.ttf"}
_fonts = {}


def font(name):
    base = name.split("+")[-1]
    if base == "Helvetica":
        if "helv" not in _fonts:
            _fonts["helv"] = f.Font("helv")
        return "helv", None, _fonts["helv"]
    if base not in FILES:
        raise KeyError(base)
    if base not in _fonts:
        _fonts[base] = f.Font(fontfile=D + FILES[base])
    return base, D + FILES[base], _fonts[base]


def lines_with(page, old, y=None):
    out = []
    for b in page.get_text("dict")["blocks"]:
        for ln in b.get("lines", []):
            if any(old in s["text"] for s in ln["spans"]):
                if y is None or abs(ln["bbox"][1] - y) < 3:
                    out.append(ln)
    return out


def replace_in_line(page, old, new, count=1, y=None):
    """Replace old by new inside one span; rewrite that whole line with the same fonts.
    y picks one line by its top, when the same text appears on several."""
    lns = lines_with(page, old, y)
    if len(lns) != count:
        raise ValueError(f"{old!r}: found in {len(lns)} lines on page {page.number + 1}")
    for ln in lns:
        r = f.Rect(ln["bbox"])
        page.add_redact_annot(f.Rect(r.x0 - 0.5, r.y0 + 1.5, r.x1 + 0.5, r.y1 - 1.5), fill=False)
        page.apply_redactions(images=f.PDF_REDACT_IMAGE_NONE,
                              graphics=f.PDF_REDACT_LINE_ART_NONE, text=f.PDF_REDACT_TEXT_REMOVE)
        x = ln["spans"][0]["origin"][0]
        for s in ln["spans"]:
            t = s["text"].replace(old, new)
            base, path, fo = font(s["font"])
            c = s["color"]; col = ((c >> 16) / 255, ((c >> 8) & 255) / 255, (c & 255) / 255)
            if path is None:
                page.insert_text((x, s["origin"][1]), t, fontname=base, fontsize=s["size"], color=col)
            else:
                page.insert_text((x, s["origin"][1]), t, fontname="pe" + base.replace("-", ""),
                                 fontfile=path, fontsize=s["size"], color=col)
            x += fo.text_length(t, fontsize=s["size"])
    return lns


def region(src, pno, y0, y1):
    """A one-page copy of page pno with everything outside y0..y1 removed."""
    t = f.open(); t.insert_pdf(src, from_page=pno, to_page=pno); pg = t[0]
    W, H = pg.rect.width, pg.rect.height
    for r in (f.Rect(0, 0, W, y0), f.Rect(0, y1, W, H)):
        if r.height > 0:
            pg.add_redact_annot(r)
    pg.apply_redactions(images=f.PDF_REDACT_IMAGE_REMOVE,
                        graphics=f.PDF_REDACT_LINE_ART_REMOVE_IF_TOUCHED)
    return t


def snippet(story, path):
    """Build flowables at the house margins; return (doc, y of the first text)."""
    import sys
    sys.path.insert(0, "/home/claude/docs_build")
    from hs import SimpleDocTemplate, letter
    SimpleDocTemplate(path, pagesize=letter, leftMargin=64.8, rightMargin=64.8,
                      topMargin=20, bottomMargin=0).build(story)
    d = f.open(path)
    blocks = [b for b in d[0].get_text("blocks") if b[4].strip()]
    ys = [dr["rect"].y0 for dr in d[0].get_drawings()]
    top = min([b[1] for b in blocks] + ys)
    bottom = max([b[3] for b in blocks] + [dr["rect"].y1 for dr in d[0].get_drawings()])
    return d, top, bottom
