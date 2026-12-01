"""Build guide 8.6 and PID guide 11.6.2: the pendulum zero is redone after any reassembly
(the 3D-printed pivot and encoder mount can shift). Deploy guide: splice_deploy_reassembly.py."""
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pymupdf as f
from pdfedit import replace_in_line

DOCS = os.path.join(HERE, "..", "cartpole_sim", "documents")
d = f.open(os.path.join(DOCS, "cartpole_build_guide.pdf"))
replace_in_line(d[7], "; the pendulum does not.", "; the pendulum only after any reassembly.")
replace_in_line(d[7], "Pendulum zero (once).", "Pendulum zero.")
d.save("/tmp/cartpole_build_guide.pdf", garbage=3, deflate=True)

d = f.open(os.path.join(DOCS, "cartpole_pid_guide.pdf"))
replace_in_line(d[12], " only if it is off. A small error", " if off or rebuilt. A small error")
d.save("/tmp/cartpole_pid_guide.pdf", garbage=3, deflate=True)
print("wrote /tmp/cartpole_build_guide.pdf, /tmp/cartpole_pid_guide.pdf")
