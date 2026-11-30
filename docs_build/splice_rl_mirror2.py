"""Pages 7, 9 and 10 of the RL guide: numbers and figures from the mirror run."""
import pymupdf as f
from pdfedit import replace_in_line

FIG_CURVES = "/tmp/pv/fig1281m.png"
FIG_EVAL = "/tmp/exp2/eval_episode.png"
WIDE = [("In a test run it balanced, but more weakly (97", "In a test run it still passed every check (100"),
        ("of 100, 15 of 20 pushes). Use it to learn;", "of 100, 20 of 20 pushes). Use it to learn;")]


def apply(doc):
    p9, p10 = doc[8], doc[9]
    for old, new in [("about 5.5 s", "about 4 s"), ("280,000", "240,000"),
                     ("dipped back to about 7.5 s", "dipped back to about 8 s")]:
        replace_in_line(p9, old, new)
    replace_in_line(p9, "about 9 s", "the full 10 s, the first time")
    replace_in_line(p10, "RMS lean 0.57 deg   max |x| 36 mm (worst 75)   RMS accel 0.49 m/s^2",
                    "RMS lean 0.35 deg   max |x| 33 mm (worst 66)   RMS accel 0.56 m/s^2")
    p9.replace_image(p9.get_images()[0][0], filename=FIG_CURVES)
    p10.replace_image(p10.get_images()[0][0], filename=FIG_EVAL)
    if WIDE:
        for old, new in WIDE:
            replace_in_line(doc[6], old, new)
    return doc
