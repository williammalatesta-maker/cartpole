"""Pages 9 and 10 of the RL guide: numbers and figures from the new training run."""
import pymupdf as f
from pdfedit import replace_in_line

FIG_CURVES = "/tmp/pv/fig1281.png"
FIG_EVAL = "/tmp/trF/eval_episode.png"


def apply(doc):
    p9, p10 = doc[8], doc[9]
    for old, new in [("(of 5 s)", "(of 10 s)"), ("60,000", "160,000"),
                     ("480,000 on", "360,000 on"), ("the full 5 s", "the full 10 s"),
                     ("420,000", "320,000"),
                     ("dipped back to about 2.8 s", "dipped back to about 7.5 s"),
                     ("240,000", "280,000"), ("about 4.6 s", "about 9 s"),
                     ("120,000", "200,000"), ("about 2 s", "about 5.5 s"),
                     ("about 1 s", "about 2 s"),
                     ("(about 7 minutes on two CPU cores)", "(about 9 minutes on two CPU cores)"),
                     ("length climbs toward its 1000-step maximum, with a dip mid-run; test return flattens near 1000;",
                      "length climbs, but pushes too big to survive keep it below 2000; test return flattens near 2000;"),
                     ("return has sat near 1000", "return has sat near 2000"),
                     ("script tries harder conditions than training did:", "script tests it in ways training does not:")]:
        replace_in_line(p9, old, new)
    for old, new in [("RMS lean 0.42 deg   max |x| 22 mm (worst 41)   RMS accel 0.30 m/s^2",
                      "RMS lean 0.57 deg   max |x| 36 mm (worst 75)   RMS accel 0.49 m/s^2"),
                     ("1.19e-07", "1.79e-07"),
                     ("100 episodes of 10 s (twice training), each with new random physics",
                      "100 episodes of 10 s, each with new random physics and no pushes"),
                     ("A flick every 2 s, which training never did", "A flick of 0.6 rad/s every 2 s, at fixed times")]:
        replace_in_line(p10, old, new)
    p9.replace_image(p9.get_images()[0][0], filename=FIG_CURVES)
    p10.replace_image(p10.get_images()[0][0], filename=FIG_EVAL)
    return doc
