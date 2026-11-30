"""House style shared by the cart-pole handouts (matches the rover series)."""
from reportlab.lib.pagesizes import letter
from reportlab.lib.units import inch
from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_CENTER
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase.pdfmetrics import registerFontFamily
from reportlab.platypus import (SimpleDocTemplate, Paragraph, Spacer, Image,
                                Table, TableStyle, KeepTogether, PageBreak,
                                XPreformatted, CondPageBreak)
from PIL import Image as PILImage

F = "/usr/share/fonts/truetype/dejavu/"
for name, f in (("Serif", "DejaVuSerif.ttf"), ("Serif-Bold", "DejaVuSerif-Bold.ttf"),
                ("Serif-Italic", "DejaVuSerif-Italic.ttf"),
                ("Serif-BoldItalic", "DejaVuSerif-BoldItalic.ttf"),
                ("Sans", "DejaVuSans.ttf"), ("Sans-Bold", "DejaVuSans-Bold.ttf"),
                ("Mono", "DejaVuSansMono.ttf"), ("Mono-Bold", "DejaVuSansMono-Bold.ttf")):
    pdfmetrics.registerFont(TTFont(name, F + f))
registerFontFamily("Serif", normal="Serif", bold="Serif-Bold",
                   italic="Serif-Italic", boldItalic="Serif-BoldItalic")
registerFontFamily("Mono", normal="Mono", bold="Mono-Bold", italic="Mono",
                   boldItalic="Mono-Bold")

INK = colors.HexColor("#2b2b2b"); MUTED = colors.HexColor("#6b6b6b")
ACCENT = colors.HexColor("#eb6834"); SOFT = colors.HexColor("#fdf0e9")
PALE = colors.HexColor("#f3f2ee"); RULE = colors.HexColor("#dcdcd6")
BLUE = colors.HexColor("#2a78d6"); BLUESOFT = colors.HexColor("#e8f0fb")

body = ParagraphStyle("body", fontName="Serif", fontSize=10.5, leading=15.2,
                      textColor=INK, spaceAfter=7)
h1 = ParagraphStyle("h1", fontName="Sans-Bold", fontSize=13.5, leading=17,
                    textColor=INK, spaceBefore=14, spaceAfter=6, keepWithNext=1)
h2 = ParagraphStyle("h2", fontName="Sans-Bold", fontSize=11.2, leading=14.5,
                    textColor=INK, spaceBefore=10, spaceAfter=4, keepWithNext=1)
part = ParagraphStyle("part", fontName="Sans-Bold", fontSize=16, leading=20,
                      textColor=ACCENT, spaceBefore=6, spaceAfter=8, keepWithNext=1)
title = ParagraphStyle("title", fontName="Sans-Bold", fontSize=22, leading=27,
                       textColor=INK, spaceAfter=4)
subtitle = ParagraphStyle("subtitle", fontName="Serif-Italic", fontSize=12,
                          leading=16, textColor=MUTED, spaceAfter=14)
caption = ParagraphStyle("caption", fontName="Serif-Italic", fontSize=9,
                         leading=12.5, textColor=MUTED, spaceBefore=3, spaceAfter=12)
eq = ParagraphStyle("eq", fontName="Serif", fontSize=12, leading=18,
                    alignment=TA_CENTER, textColor=INK, spaceBefore=4, spaceAfter=8)
boxtext = ParagraphStyle("boxtext", parent=body, spaceAfter=3)
boxhead = ParagraphStyle("boxhead", fontName="Sans-Bold", fontSize=9.5, leading=13,
                         textColor=INK, spaceAfter=3)
cell = ParagraphStyle("cell", fontName="Serif", fontSize=9.3, leading=12.6, textColor=INK)
cellb = ParagraphStyle("cellb", parent=cell, fontName="Serif-Bold")
codestyle = ParagraphStyle("code", fontName="Mono", fontSize=8.3, leading=11.2,
                           textColor=INK)
bullet = ParagraphStyle("bullet", parent=body, leftIndent=14, bulletIndent=3,
                        spaceAfter=3)

W = letter[0] - 2 * 0.9 * inch


def P(text, style=body):
    return Paragraph(text, style)


def B(items, style=None):
    """Bulleted list."""
    st = style or bullet
    return [Paragraph(t, st, bulletText="•") for t in items]


def N(items):
    """Numbered list."""
    return [Paragraph(t, bullet, bulletText=f"{i}.") for i, t in enumerate(items, 1)]


def fig(path, width, cap):
    pw, ph = PILImage.open(path).size
    img = Image(path, width=width, height=width * ph / pw)
    return KeepTogether([img, P(cap, caption)])


def callout(paras, bg=SOFT, edge=ACCENT):
    if not isinstance(paras, list):
        paras = [paras]
    t = Table([[paras]], colWidths=[W])
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), bg),
        ("LINEBEFORE", (0, 0), (0, -1), 3, edge),
        ("LEFTPADDING", (0, 0), (-1, -1), 12), ("RIGHTPADDING", (0, 0), (-1, -1), 12),
        ("TOPPADDING", (0, 0), (-1, -1), 8), ("BOTTOMPADDING", (0, 0), (-1, -1), 8)]))
    return KeepTogether([t, Spacer(1, 8)])


def note(head, text):
    """Grey side note."""
    return callout([P(f"<b>{head}</b> {text}", boxtext)], bg=PALE, edge=MUTED)


def you_need(items):
    """The 'You need' prerequisite box used at the top of every handout."""
    paras = [P("YOU NEED", boxhead)] + B(items, ParagraphStyle(
        "yn", parent=boxtext, leftIndent=12, bulletIndent=1, spaceAfter=2))
    return callout(paras, bg=BLUESOFT, edge=BLUE)


def exercise(head, text_paras):
    paras = [P(f"EXERCISE: {head}", boxhead)] + [
        p if not isinstance(p, str) else P(p, boxtext) for p in text_paras]
    return callout(paras, bg=SOFT, edge=ACCENT)


def code(text, width=None):
    """Monospaced code block on a pale background."""
    x = XPreformatted(text.strip("\n"), codestyle)
    t = Table([[x]], colWidths=[width or W])
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), PALE),
        ("LEFTPADDING", (0, 0), (-1, -1), 10), ("RIGHTPADDING", (0, 0), (-1, -1), 8),
        ("TOPPADDING", (0, 0), (-1, -1), 6), ("BOTTOMPADDING", (0, 0), (-1, -1), 6)]))
    return KeepTogether([t, Spacer(1, 8)])


def table(rows, widths, header=True):
    data = [[c if not isinstance(c, str) else P(c, cellb if (header and i == 0) else cell)
             for c in r] for i, r in enumerate(rows)]
    t = Table(data, colWidths=widths, repeatRows=1 if header else 0)
    st = [("VALIGN", (0, 0), (-1, -1), "TOP"),
          ("LINEBELOW", (0, 0), (-1, -1), 0.5, RULE),
          ("TOPPADDING", (0, 0), (-1, -1), 4), ("BOTTOMPADDING", (0, 0), (-1, -1), 4),
          ("LEFTPADDING", (0, 0), (-1, -1), 5), ("RIGHTPADDING", (0, 0), (-1, -1), 5)]
    if header:
        st += [("BACKGROUND", (0, 0), (-1, 0), PALE), ("LINEBELOW", (0, 0), (-1, 0), 1, INK)]
    t.setStyle(TableStyle(st))
    if len(rows) <= 9:
        return KeepTogether([t, Spacer(1, 8)])
    return [t, Spacer(1, 8)]


def m(s):
    """Inline monospace."""
    return f"<font face='Mono' size='9'>{s}</font>"


def build(path, doc_title, story):
    def footer(canvas, doc):
        canvas.saveState()
        canvas.setFont("Sans", 8)
        canvas.setFillColor(MUTED)
        canvas.drawString(0.9 * inch, 0.55 * inch, doc_title)
        canvas.drawRightString(letter[0] - 0.9 * inch, 0.55 * inch, f"{doc.page}")
        canvas.restoreState()
    flat = []
    for s in story:
        flat.extend(s if isinstance(s, list) else [s])
    doc = SimpleDocTemplate(path, pagesize=letter, leftMargin=0.9 * inch,
                            rightMargin=0.9 * inch, topMargin=0.85 * inch,
                            bottomMargin=0.85 * inch, title=doc_title, author="")
    doc.build(flat, onFirstPage=footer, onLaterPages=footer)
