"""Box helpers shared by the companion handouts (doc9, doc10)."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import Table, TableStyle, KeepTogether

kicker = ParagraphStyle("kicker", fontName="Sans-Bold", fontSize=8.5, leading=11,
                        textColor=ACCENT, spaceAfter=6)
H1 = ParagraphStyle("h1i", parent=h1, leftIndent=6)
head = ParagraphStyle("boxhead", fontName="Sans-Bold", fontSize=9.5, leading=12, textColor=INK,
                      spaceAfter=4)
GREEN_BG, GREEN = colors.HexColor("#eaf5ee"), colors.HexColor("#2e8b57")
BLUE_BG, BLUEC = colors.HexColor("#e8f0fb"), colors.HexColor("#2a78d6")


def box(rows, bg, edge):
    t = Table([[r] for r in rows], colWidths=[W])
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), bg),
                           ("LINEBEFORE", (0, 0), (0, -1), 3, edge),
                           ("LEFTPADDING", (0, 0), (-1, -1), 12), ("RIGHTPADDING", (0, 0), (-1, -1), 12),
                           ("TOPPADDING", (0, 0), (-1, -1), 2), ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
                           ("TOPPADDING", (0, 0), (-1, 0), 8), ("BOTTOMPADDING", (0, -1), (-1, -1), 8)]))
    return KeepTogether([t, Spacer(1, 8)])


def run(cmds, note=None, where="in the VS Code terminal"):
    inner = Table([[Paragraph(cmds.replace("&", "&amp;").replace("<", "&lt;").replace("\n", "<br/>"),
                              codestyle)]], colWidths=[W - 24])
    inner.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.white),
                               ("LEFTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 5),
                               ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    rows = [Paragraph("<font name='Sans'>▶</font>&nbsp; RUN &nbsp;·&nbsp; " + where, head), inner]
    if note:
        rows.append(Paragraph(note, boxtext))
    return box(rows, GREEN_BG, GREEN)


def output(title, text):
    """What a script prints, for reading."""
    inner = Table([[Paragraph(text.replace("&", "&amp;").replace("<", "&lt;").replace(" ", "&nbsp;")
                              .replace("\n", "<br/>"), ParagraphStyle("o", parent=codestyle, fontSize=7.4,
                                                                       leading=9.2))]], colWidths=[W - 24])
    inner.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), colors.white),
                               ("LEFTPADDING", (0, 0), (-1, -1), 8), ("TOPPADDING", (0, 0), (-1, -1), 5),
                               ("BOTTOMPADDING", (0, 0), (-1, -1), 5)]))
    return box([Paragraph(title.upper() + " &nbsp;·&nbsp; for reading, nothing to type", head), inner],
               colors.HexColor("#f3f2ee"), colors.HexColor("#9a9a9a"))


