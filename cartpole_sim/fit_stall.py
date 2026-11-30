"""
fit_stall.py: section 10.3.2 of the model verification guide. Turn the stall test into
the stepper's force numbers for cartpole.xml.

    python fit_stall.py logs/stall_real.csv

The stepper model in cartpole.xml has two numbers:

    force available = F_hold                  below the corner speed
                    = F_hold * v_corner / v   above it (falls as 1/speed)

This script tries many pairs (F_hold, v_corner). For each pair it replays every
move of your test in the simulation and checks whether the simulated stepper
skips steps where yours did, and holds where yours held. It keeps the pair that
gets the most of them right, prints the lines to paste into cartpole.xml, and
suggests a safe acceleration limit.
"""
import sys
import csv
import math
import numpy as np
from cartpole import CartPole, STEP_ACCEL

LOST_LIMIT = 0.002          # m, the same as test_stall.py

if len(sys.argv) < 2:
    raise SystemExit(__doc__)
with open(sys.argv[1]) as f:
    raw = list(csv.DictReader(f))
rows = [(float(r["speed"]), float(r["accel"]), int(r["ok"])) for r in raw]
lost = {(float(r["speed"]), float(r["accel"])): float(r.get("lost_mm") or 0) for r in raw}

cp = CartPole()


def holds(F, vc, v, a):
    """One fast move (-60 mm to +60 mm) in the simulation: True if no steps lost."""
    cp.f_hold, cp.v_corner = F, vc
    cp.reset(theta=math.pi, x=-0.06)
    cp.step_accel = a
    T = 0.12 / v
    for k in range(int((T + 0.3) / cp.dt)):
        cp.set_velocity(v if k * cp.dt < T else 0.0)
        cp.step()
    return abs(cp.lost_m) < LOST_LIMIT


def score(F, vc, need=0):
    """How many moves the model gets right. Gives up early once it cannot
    reach `need` any more (that makes the search much faster)."""
    good = 0
    for i, (v, a, ok) in enumerate(rows):
        good += holds(F, vc, v, a) == bool(ok)
        if good + len(rows) - i - 1 < need:
            return good
    return good


print(f"{len(rows)} moves in the log (accelerations in m/s^2; a * marks a move that "
      f"skipped steps, with how far off the step count was):")
for sp in sorted({v for v, a, ok in rows}):
    marks = "  ".join(f"{a:g}" + ("" if ok else f"*({lost[(v, a)]:+.1f} mm)")
                      for v, a, ok in sorted(rows) if v == sp)
    print(f"  {sp:.2f} m/s:  {marks}")

n_skip = sum(1 for v, a, ok in rows if not ok)
v0, a0, ok0 = min(rows)                      # the gentlest move: slowest, then gentlest push
print(f"\n{n_skip} of {len(rows)} moves skipped steps.")
if not ok0:
    skipped = [lost[(v, a)] for v, a, ok in rows if not ok]
    print(f"\nEven the gentlest move ({v0:g} m/s at {a0:g} m/s^2) skipped steps. That "
          "move needs only a few newtons, far below what any NEMA 17 on this driver "
          "pushes, so these skips are not the motor reaching its limit, and there is "
          "nothing to fit. Find the cause first, in this order:")
    print("  0. Room to move. After homing the cart must sit in the middle of the rail. "
          "If it does not, HOME_END_X does not match your rail, and the test's -60 mm and "
          "+60 mm moves run it into an end stop (it buzzes there). Measure it: section "
          "10.2.2 of the model verification guide.")
    print(f"  1. Homing. The test finds skipped steps by homing after every move. The "
          f"errors above range from {min(skipped):+.1f} to {max(skipped):+.1f} mm. Type "
          "home in the Serial Monitor five times in a row without moving anything: every "
          "err should stay within a few mm (test_stall.py measures this and allows for "
          "up to 5 mm). If the errors here are much bigger than that scatter, steps are "
          "really being lost; if they are about the same size, homing is the problem, not "
          "the motor (section 8.7 of the build guide).")
    print("  2. Current. The startup lines must say 'run current ... mA', 'VREF "
          "potentiometer ignored' and 'microsteps: 1/16 ... set by UART'.")
    print("  3. Distance. 'move 50' in the Serial Monitor must move the cart 50 mm "
          "(measure it).")
    print("  4. Binding. Type off and push the cart along the whole rail by hand: it "
          "should roll freely, with no tight spot. Type idle afterward.")
    raise SystemExit("Then run test_stall.py again.")
if n_skip == 0:
    print("No move skipped steps, so the fit can only say the stepper is at least this "
          "strong. That is enough to go on with.")
print("trying stepper models...")
best, top = [], 0
for F in np.arange(10.0, 121.0, 10.0):
    for vc in np.arange(0.05, 0.81, 0.05):
        sc = score(F, vc, need=top)
        top = max(top, sc)
        best.append((sc, F, vc))
# refine around the best pairs
cands = [(F, vc) for s, F, vc in best if s == top]
fine = []
for F0, vc0 in cands:
    for F in np.arange(F0 - 8, F0 + 8.1, 2.0):
        for vc in np.arange(max(0.02, vc0 - 0.04), vc0 + 0.041, 0.01):
            sc = score(F, vc, need=top)
            top = max(top, sc)
            fine.append((sc, F, vc))
winners = [(F, vc) for s, F, vc in fine if s == top]
F_hold = float(np.median([w[0] for w in winners]))
v_corner = float(np.median([w[1] for w in winners]))
print(f"best: {top} of {len(rows)} moves match "
      f"({len(winners)} pairs tie; taking the middle of them)")
print(f"fit: holding force {F_hold:.0f} N, corner speed {v_corner:.2f} m/s")
slow = min(v for v, a, ok in rows)
if all(ok for v, a, ok in rows if v == slow):
    print(f"note: at {slow} m/s it never skipped, so the holding force is only loosely "
          f"pinned down. What matters for balancing is the force at speed, "
          f"F_hold x v_corner / v, and that is measured well.")

print("\nPaste into cartpole.xml:")
print(f'  forcerange="-{F_hold:.0f} {F_hold:.0f}"        (in <general name="cart_motor">)')
print(f'  <numeric name="stepper_corner_speed" data="{v_corner:.2f}"/>')

# safe acceleration at top speed
F_LO, F_HI, VC_LO, VC_HI = 10.0, 120.0, 0.05, 0.80        # the search range above
at_edge = (F_hold <= F_LO + 2 or F_hold >= F_HI - 2 or
           v_corner <= VC_LO + 0.02 or v_corner >= VC_HI - 0.02)
if at_edge:
    weak = F_hold <= F_LO + 2 or v_corner <= VC_LO + 0.02
    print("\nWARNING: the fit ended at the edge of the range it searches "
          f"({F_LO:.0f}-{F_HI:.0f} N, {VC_LO}-{VC_HI} m/s), so the numbers above are "
          "only a bound, not a measurement.")
    if weak:
        print(f"  It wants an even weaker motor: {n_skip} of {len(rows)} moves skipped. "
              "Before trusting it, check: that homing leaves the cart in the middle of the "
              "rail (HOME_END_X, section 10.2.2; if not, the moves hit an end stop), homing (type home five times; "
              "every err within a few mm), the startup current lines, 'move 50' moving 50 mm, "
              "and the cart rolling freely with the driver off.")
    else:
        print(f"  It wants an even stronger motor: only {n_skip} of {len(rows)} moves "
              "skipped, so the test never found the limit. That is fine for balancing; "
              "the pasted numbers are on the safe side.")

cp.f_hold, cp.v_corner = F_hold, v_corner
m = cp.model
M = m.body("cart").mass[0] + m.body("pendulum").mass[0] + m.dof_armature[0]
b, f0 = m.dof_damping[0], m.dof_frictionloss[0]
V_TOP = 0.8                                        # V_MAX in cartpole.py and config.h


def force(v):
    return F_hold * min(1.0, v_corner / max(v, 1e-9))


f_top = force(V_TOP) - b * V_TOP - f0
if f_top > 0:
    a_top = f_top / M
    a_safe = 0.75 * a_top
    print(f"\nAt {V_TOP} m/s it can still accelerate the cart at about {a_top:.0f} m/s^2, "
          f"so the safe ceiling (25% margin) is about {a_safe:.1f} m/s^2.")
    if a_safe >= STEP_ACCEL:
        print(f"The course uses STEP_ACCEL = A_MAX = {STEP_ACCEL:g} m/s^2, below that "
              "ceiling: no change needed. Do not raise them to the ceiling; the PID gains "
              "and the RL network are built around the course value.")
    else:
        print(f"That is below the course's {STEP_ACCEL:g} m/s^2: lower STEP_ACCEL "
              f"(cartpole.py and config.h) and the controllers' A_MAX to {a_safe:.1f} m/s^2.")
else:
    # The highest speed it can hold at all: force(v) = b v + f0
    v_hold = (-f0 + math.sqrt(f0 ** 2 + 4 * b * F_hold * v_corner)) / (2 * b)
    print(f"\nThis fit says the stepper cannot reach {V_TOP} m/s at all: above about "
          f"{v_hold:.2f} m/s its force ({force(V_TOP):.2f} N at {V_TOP} m/s) is less "
          f"than the rail friction ({b * V_TOP + f0:.2f} N). So there is no safe "
          "acceleration at that speed (the number would be negative).")
    print("If the WARNING above appeared, fix that first. If not, the "
          "motor is too weak at speed: raise MOTOR_RMS_MA or the supply voltage and test "
          f"again, or lower V_MAX (cartpole.py, config.h, pid_balance.py) to about "
          f"{0.5 * v_hold:.2f} m/s.")
