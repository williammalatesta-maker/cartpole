import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate
s = [note("Angle loop only.",
          "These gains are for the angle loop alone. Once the position loop is added, section "
          "11.4 places all four poles together, and <i>K</i><sub>p</sub> and <i>K</i><sub>d</sub> "
          "come out larger: 53.9 and 6.47 for this example.")]
SimpleDocTemplate("/home/claude/docs_build/pid_note.pdf", pagesize=letter, leftMargin=58.8,
                  rightMargin=58.8, topMargin=0, bottomMargin=0).build(s)
