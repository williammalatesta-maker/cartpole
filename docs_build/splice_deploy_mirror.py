"""RL deploy guide: section 13.3 table and Figure 13.9-1 for the mirror-symmetric example network,
and a softer 13.7 sentence on zero error."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
import pymupdf as f
from pdfedit import replace_in_line

SRC = "/home/claude/cartpole_sim/documents/cartpole_rl_deploy_guide.pdf"
OUT = "/home/claude/docs_build/cartpole_rl_deploy_guide.pdf"
d = f.open(SRC)
q = d[3]                                    # 13.3: quantize_policy.py --sweep
replace_in_line(q, "1.44°", "1.06°", y=361.9)
replace_in_line(q, "1.44°", "1.07°", y=395.1)
replace_in_line(q, "1.44°", "1.13°", y=415.7)
replace_in_line(q, "1.71°", "0.93°")
replace_in_line(q, "50 / 50", "46 / 50", y=436.3)
replace_in_line(q, "0.03", "0.04", y=415.7)
replace_in_line(q, "weights survive, with a little more lean. The output changes by up to 0.15 on its",
                "weights mostly survive (46 of 50). The output changes by up to 0.12 on its")
replace_in_line(q, "0.15", "0.12", y=436.3)
z = d[6]                                    # 13.7, zero check: what the simulation shows
replace_in_line(z, "the network leans all the time and walks the cart",
                "it parks the cart off center, leaving less track,")
replace_in_line(z, "into the soft limit; the PID's integrator hides the same error.",
                "and from about 1.5° it runs into the soft limit, as the PID does.")
p9 = d[8]                                   # Figure 13.9-1
p9.replace_image(p9.get_images()[0][0], filename="/tmp/exp2/compare_controllers.png")
d.save(OUT, garbage=3, deflate=True)
