"""A 'Further reading' note for section 4.3 of the student guide (top of page 6)."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate

link = "<a href='https://mujoco.readthedocs.io/en/stable/{0}' color='#2a78d6'>{1}</a>"
s = [note("Further reading.",
          "This model uses only a few of MuJoCo's elements. MuJoCo's own documentation "
          "covers the rest: " + link.format("modeling.html", "Modeling") + " explains "
          "bodies, joints, geoms, defaults and inertia, and the " +
          link.format("XMLreference.html", "XML Reference") + " lists every element "
          "and attribute (both at mujoco.readthedocs.io).")]
SimpleDocTemplate("/home/claude/docs_build/sg_further.pdf", pagesize=letter,
                  leftMargin=58.8, rightMargin=58.8, topMargin=0, bottomMargin=0).build(s)
print("built")
