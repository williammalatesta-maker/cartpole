"""
pump.py: INSTRUCTOR SOLUTION to "pump it up" (Step 7 of the student guide).

Starting from hanging, swing the pendulum up to +/-30 deg using cart moves no
bigger than +/-40 mm, then stop the cart.

Copy it to the main folder and run:
    python pump.py                 with the viewer and live plot
    python pump.py --no-viewer     just print the result (a few seconds)

How it works: phi = wrap_angle(theta - pi) is the swing angle away from
hanging. The speed command is v = C * phi, so the cart's acceleration is
dv/dt = C * dphi/dt = C * omega: it pushes in step with the swing, like
pumping a playground swing, and each swing grows. With C > 0 the push adds
energy; with C < 0 the same law takes energy out (try it: it damps).

The cart's travel: x moves a quarter cycle behind v, so its amplitude is
about C * phi / w (w = 2 pi / 0.9 s = 7 rad/s). At 30 deg (0.52 rad) that is
0.074 * C m, so C = 0.5 keeps it near +/-37 mm. C = 2 pumps four times
faster but needs about +/-150 mm. A weak spring term (-KX * x) keeps the
cart centered, which brings the peak down to about 32 mm.

Sim result (placeholder model): 30 deg after about 2.2 s, cart within
+/-32 mm, largest swing 33 deg after the stop (the swing keeps going a bit
after the cart stops), no skipped steps.
"""
import os as _os, sys as _sys   # lets "python instructor/<file>.py" run from the main folder
_sys.path.insert(1, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import math
import sys
import time
from cartpole import CartPole, wrap_angle

C = 0.5                  # m/s of cart speed per rad of swing
KX = 2.0                 # (m/s) per m: weak pull back toward x = 0
V_LIMIT = 0.3            # m/s, a safe speed cap
TARGET = math.radians(30)
KICK_SPEED, KICK_TIME = 0.1, 0.15   # a short start move: from exactly hanging, phi = 0
                                    # and v = C * phi would never start anything

use_viewer = "--no-viewer" not in sys.argv
cp = CartPole()
cp.reset(theta=math.pi)
x_peak = swing_peak = 0.0
t_reached = None


def run(viewer=None, plot=None):
    global x_peak, swing_peak, t_reached
    while cp.time < 15.0:
        start = time.time()
        s = cp.state
        phi = wrap_angle(s["theta"] - math.pi)
        if t_reached is None and abs(phi) >= TARGET:
            t_reached = cp.time                      # big enough: stop the cart
        if t_reached is not None:
            v = 0.0
        elif cp.time < KICK_TIME:
            v = KICK_SPEED
        else:
            v = C * phi - KX * s["x"]
        v = max(-V_LIMIT, min(V_LIMIT, v))
        cp.set_velocity(v)
        s = cp.step()
        x_peak = max(x_peak, abs(s["x"]))
        swing_peak = max(swing_peak, abs(wrap_angle(s["theta"] - math.pi)))
        if t_reached is not None and cp.time > t_reached + 3.0:
            break
        if viewer is not None:
            if not viewer.is_running():
                break
            if plot:
                plot.add(s, v)
            if round(cp.time / cp.dt) % 8 == 0:
                viewer.sync()
            left = cp.dt - (time.time() - start)
            if left > 0:
                time.sleep(left)


if use_viewer:
    import mujoco.viewer
    from viewer_tools import LivePlot
    plot = LivePlot(dt=cp.dt, hanging=True)
    with mujoco.viewer.launch_passive(cp.model, cp.data) as viewer:
        viewer.cam.azimuth, viewer.cam.elevation = 105, -18
        viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]
        run(viewer, plot)
else:
    run()

if t_reached is None:
    print("never reached 30 deg")
else:
    print(f"reached 30 deg at t = {t_reached:.2f} s; largest swing {math.degrees(swing_peak):.0f} deg")
print(f"cart stayed within +/-{x_peak * 1000:.0f} mm "
      f"({'OK' if x_peak <= 0.040 else 'TOO FAR'}: limit 40 mm); "
      f"skipped steps: {cp.lost_m * 1000:.2f} mm")
