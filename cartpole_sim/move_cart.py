"""
move_cart.py: drive the simulated cart with code.

The pendulum starts hanging down. The script commands cart speeds through
CartPole.set_velocity(), the same call the real cart-pole accepts, and you
watch the pendulum swing in response. A second window plots x, theta and
the speed command live (theta is shown as degrees away from hanging down).

Run with:   python move_cart.py
            python move_cart.py --no-plot      (viewer only)
"""
import math
import sys
import time
import mujoco.viewer
from cartpole import CartPole
from viewer_tools import LivePlot

cp = CartPole()
cp.reset(theta=math.pi)                 # hanging down
plot = None if "--no-plot" in sys.argv else LivePlot(dt=cp.dt, hanging=True)
v_now = 0.0                             # last speed command, for the plot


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
        command(v)
        tick()


def hold(seconds):
    """Command zero speed for a while and let the pendulum swing."""
    command(0.0)
    for _ in range(round(seconds / cp.dt)):
        tick()


def tick():
    """One 5 ms control period: physics, sensors, screen, wall clock."""
    start = time.time()
    s = cp.step()
    if plot:
        plot.add(s, v_now)
    if round(cp.time / cp.dt) % 8 == 0:          # draw at about 25 Hz
        viewer.sync()
        print(f"t={s['t']:5.2f}  x={s['x']*1000:6.1f} mm  "
              f"theta={math.degrees(s['theta']):7.1f} deg")
    left = cp.dt - (time.time() - start)
    if left > 0:
        time.sleep(left)


with mujoco.viewer.launch_passive(cp.model, cp.data) as viewer:
    viewer.cam.azimuth, viewer.cam.elevation = 105, -18
    viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]

    # 1. Constant speed: watch the pendulum lag at the start and swing at the stop
    go_to(-0.08)
    hold(2.0)
    go_to(0.08, speed=0.3)
    hold(2.0)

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
