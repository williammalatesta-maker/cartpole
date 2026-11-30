import sys
sys.path.insert(0, "/home/claude/docs_build")
from hs import *
from reportlab.platypus import SimpleDocTemplate
s = [note("Stuck?",
          "Before changing any PPO setting, run " + m("python check_env.py") + ": it checks "
          "your observations and reward in a few seconds, and most failed trainings start "
          "there. " + m("python read_training.py") + " puts the training numbers into words. "
          + m("cartpole_rl_troubleshooting.pdf") + " explains both, with a fuller version of "
          "this table.")]
SimpleDocTemplate("/home/claude/docs_build/rl_note.pdf", pagesize=letter, leftMargin=58.8,
                  rightMargin=58.8, topMargin=0, bottomMargin=0).build(s)
