"""RL guide: training now has pushes, 10 s episodes, wider starts, 1.5M steps."""
import sys
sys.path.insert(0, "/home/claude/docs_build")
import pymupdf as f
from pdfedit import replace_in_line, region, snippet
from hs import P, m, body

SRC = "/home/claude/cartpole_sim/documents/cartpole_rl_guide.pdf"
OUT = "/home/claude/docs_build/cartpole_rl_guide.pdf"
PART2 = "--part2" in sys.argv          # pages 9 and 10 need the new training run

src = f.open(SRC)
# ---- one-line replacements, in place
replace_in_line(src[0], "10-20 minutes", "15-40 minutes")
replace_in_line(src[5], "pendulum within 3° of", "pendulum within 6° of")
replace_in_line(src[5], "cart within 20 mm", "cart within 40 mm")
replace_in_line(src[6], "±0.3°", "±0.9°")
replace_in_line(src[6], "In a test run it still passed every check (19", "In a test run it balanced, but more weakly (97")
replace_in_line(src[6], "of 20 pushes). Use that network to learn;", "of 100, 15 of 20 pushes). Use it to learn;")
replace_in_line(src[7], "600,000", "1,500,000")
replace_in_line(src[7], "About 50 minutes of simulated balancing", "About 2 hours of simulated balancing")
replace_in_line(src[7], "about 7-20 minutes", "about 15-40 minutes")
replace_in_line(src[11], "600,000 steps", "1,500,000 steps")
replace_in_line(src[7], "Every 20,000 steps it runs 20 test episodes", "Every 40,000 steps it runs 10 test episodes")

# ---- page 6: the episode paragraph grows by the pushes
txt = ("Episodes start a little wider than real runs (within 6° of upright; the firmware arms "
       "within 3°) and stop where the real one stops: a lean past 0.5 rad or the soft rail "
       "limit ends it as a failure (" + m("terminated") + "); 10 s ends it on time (" +
       m("truncated") + "). The difference matters: after a fall no more reward is coming, "
       "while running out of time is not the agent's fault. Every 1.5 to 3.5 s, " +
       m("step()") + " also <b>pushes</b>: a kick (100 ms of 2 to 10 m/s² added to the cart, "
       "like the firmware's kick) or a flick of the pendulum (0.3 to 1.5 rad/s). Without "
       "pushes the network learns to stand still and little else; with them it learns to "
       "recover and to come back to the center.")
sn, s_top, s_bot = snippet([P(txt, body)], "/tmp/rl_p6_snip.pdf")
O_TOP, O_BOT = 364.5, 420.6
delta = (s_bot - s_top) - (O_BOT - O_TOP)
top = region(src, 5, 0, 358)
rest = region(src, 5, 425, 700)
foot = region(src, 5, 740, 792)
out = f.open(); out.insert_pdf(src, to_page=4)
pg = out.new_page(width=612, height=792)
pg.show_pdf_page(pg.rect, top, 0)
pg.show_pdf_page(f.Rect(0, O_TOP - s_top, 612, O_TOP - s_top + 792), sn, 0)
pg.show_pdf_page(f.Rect(0, delta, 612, 792 + delta), rest, 0)
pg.show_pdf_page(pg.rect, foot, 0)
print(f"page 6: paragraph grows {delta:.1f} pt; last box now ends at {648.2 + delta:.0f} (footer 746)")
out.insert_pdf(src, from_page=6)

if PART2:
    import splice_rl_push2
    out = splice_rl_push2.apply(out)

out.set_metadata(src.metadata)
out.save(OUT, garbage=3, deflate=True)
print("pages", len(out))
