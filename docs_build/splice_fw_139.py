"""Firmware reference: version 1.3.9 (status reports nn_id, the network's fingerprint)."""
import os
import sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pymupdf as f
from pdfedit import replace_in_line, lines_with

SRC = os.path.join(HERE, "..", "cartpole_sim", "documents", "cartpole_firmware_reference.pdf")
d = f.open(SRC)
for p in d:
    n = len(lines_with(p, "1.3.8"))
    if n:
        replace_in_line(p, "1.3.8", "1.3.9", count=n)
d.save("/tmp/cartpole_firmware_reference.pdf", garbage=3, deflate=True)
print("wrote /tmp/cartpole_firmware_reference.pdf")
