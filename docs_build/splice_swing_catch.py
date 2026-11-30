"""Swing-up challenge 14.9.5: catch numbers with the new balancing network."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
import os
import pymupdf as f
from pdfedit import replace_in_line
P = "/home/claude/docs_build/cartpole_swingup_challenge.pdf"   # already has the 7-page fix
d = f.open(P); pg = d[8]
for old, new in [("simulation, 45 of 50 swing-ups", "simulation, 40 of 50 swing-ups"),
                 ("all five failures reached the soft limit soon after the", "nine of the ten failures fell soon after the"),
                 ("network learned to balance from within 3° of upright, nearly still,", "network trains from within 6° of upright, nearly still,"),
                 ("training episodes in such states did not help (44 of 50). Making the network a better",
                  "training episodes in such states is one thing to try. Making the network a better")]:
    replace_in_line(pg, old, new)
d.save(P + ".tmp", garbage=3, deflate=True); os.replace(P + ".tmp", P)
