"""
move_cart.py, INSTRUCTOR SOLUTION to "a gentler move" (Step 7 of the student guide).

go_to() now never changes the speed command faster than A_MAX (1 m/s^2:
at most 0.005 m/s per 5 ms step), and slows down early enough to stop on
target at that rate (v <= sqrt(2 A_MAX distance)). The swing left after each
move is printed, so the two versions can be compared:

    python move_cart.py --no-viewer --a-max 0      the original go_to (no limit)
    python move_cart.py --no-viewer                this one, A_MAX = 1 m/s^2
    python move_cart.py --no-viewer --a-max 0.167  ramp time = one swing period

Sim results (placeholder model), swing left after move 1 / move 2:
    original              7.8 / 20.1 deg
    A_MAX = 1 m/s^2       7.5 / 19.7 deg   (barely better: the ramp takes 0.15 s,
                                            short next to the 0.9 s swing period)
    A_MAX = 0.167 m/s^2   1.3 / 0.4 deg: the speed ramp (0.15 m/s at 0.167 m/s^2)
                          lasts one full swing period, 0.9 s, so the pushes it
                          gives the pendulum cancel out (input shaping)
The point for students: "gentle" has to be gentle compared with the
pendulum's own period, not just compared with the motor.

Original description:

The pendulum starts hanging down. The script commands cart speeds through
CartPole.set_velocity(), the same call the real cart-pole accepts, and you
watch the pendulum swing in response. A second window plots x, theta and
the speed command live (theta is shown as degrees away from hanging down).

Run with:   python move_cart.py
            python move_cart.py --no-plot      (viewer only)
            python move_cart.py --no-viewer    (no windows: print the swing only)
            python move_cart.py --a-max 0.167  (another acceleration limit; 0 = none)
"""
import os as _os, sys as _sys   # lets "python instructor/<file>.py" run from the main folder
_sys.path.insert(1, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import math
import sys
import time
import mujoco.viewer
from cartpole import CartPole, wrap_angle

A_MAX = 1.0                             # m/s^2: fastest change of the speed command
if "--a-max" in sys.argv:
    A_MAX = float(sys.argv[sys.argv.index("--a-max") + 1])
use_viewer = "--no-viewer" not in sys.argv

cp = CartPole()
cp.reset(theta=math.pi)                 # hanging down
plot = None
if use_viewer and "--no-plot" not in sys.argv:
    from viewer_tools import LivePlot
    plot = LivePlot(dt=cp.dt, hanging=True)
v_now = 0.0                             # last speed command, for the plot
viewer = None


def command(v):
    """Send a speed command (m/s) and remember it for the plot."""
    global v_now
    v_now = v
    cp.set_velocity(v)


def go_to(target_x, speed=0.15, tolerance=0.002):
    """A simple position move: drive toward target_x, slow down near it.

    Speed command = gain x distance left, capped at `speed`. This is a
    proportional (P) controller on cart position.
    """
    gain = 4.0                          # (m/s) per m of distance left
    while True:
        s = cp.state
        error = target_x - s["x"]
        if abs(error) < tolerance and abs(s["v"]) < 0.01:
            return
        v = max(-speed, min(speed, gain * error))
        if A_MAX > 0:
            # Slow down early enough to stop at A_MAX: v^2 = 2 a d
            v_stop = math.sqrt(2 * A_MAX * abs(error))
            v = max(-v_stop, min(v_stop, v))
            # Change the command by at most A_MAX * dt each step
            dv = A_MAX * cp.dt
            v = max(v_now - dv, min(v_now + dv, v))
        command(v)
        tick()


def hold(seconds):
    """Command zero speed for a while and let the pendulum swing.
    Returns the largest swing (deg away from hanging) while holding."""
    command(0.0)
    swing = 0.0
    for _ in range(round(seconds / cp.dt)):
        tick()
        swing = max(swing, abs(wrap_angle(cp.state["theta"] - math.pi)))
    return math.degrees(swing)


def tick():
    """One 5 ms control period: physics, sensors, screen, wall clock."""
    start = time.time()
    s = cp.step()
    if plot:
        plot.add(s, v_now)
    if viewer is None:
        return
    if round(cp.time / cp.dt) % 8 == 0:          # draw at about 25 Hz
        viewer.sync()
        print(f"t={s['t']:5.2f}  x={s['x']*1000:6.1f} mm  "
              f"theta={math.degrees(s['theta']):7.1f} deg")
    left = cp.dt - (time.time() - start)
    if left > 0:
        time.sleep(left)


def moves():
    print(f"A_MAX = {A_MAX} m/s^2" if A_MAX > 0 else "no acceleration limit (original go_to)")
    # 1. Constant speed: watch the pendulum lag at the start and swing at the stop
    t0 = cp.time
    go_to(-0.08)
    print(f"move 1 took {cp.time - t0:.2f} s, swing left {hold(2.0):.1f} deg")
    t0 = cp.time
    go_to(0.08, speed=0.3)
    print(f"move 2 took {cp.time - t0:.2f} s, swing left {hold(2.0):.1f} deg")


if not use_viewer:
    moves()
    sys.exit()

with mujoco.viewer.launch_passive(cp.model, cp.data) as viewer:
    viewer.cam.azimuth, viewer.cam.elevation = 105, -18
    viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]
    moves()

    # 2. A sine wave: x = A sin(2 pi f t), so the speed is v = 2 pi f A cos(2 pi f t).
    #    At the pendulum's own swing frequency the swing grows (resonance).
    A, f = 0.03, 1.0
    go_to(0.0)
    t0 = cp.time
    while cp.time - t0 < 6.0 and viewer.is_running():
        t = cp.time - t0
        command(2 * math.pi * f * A * math.cos(2 * math.pi * f * t))
        tick()
    hold(3.0)
