"""
viewer_tools.py: watch a balance controller in the MuJoCo viewer and push it.

Used by pid_balance.py and nn_balance.py, so both behave the same way:

  Right arrow   flick the pendulum's tip toward +x (the idler end)
  Left arrow    flick it toward -x (the motor end)
  --push        also flick it automatically every 3 s, alternating sides
  --live        also show a rolling plot of x, theta and the speed command

A flick suddenly adds FLICK rad/s to the pendulum's spin, like tapping it near
the top. If the pendulum falls or the cart reaches the soft limit, it starts
again from 3 degrees.

Why not the mouse? The viewer's Ctrl + right-drag pushes only the body you
double-clicked first, with a spring force scaled by that body's mass. The cart
is held by the stepper, which simply cancels a push of a few newtons
(the real cart resists your hand the same way), and the 8 mm pendulum rod is
hard to double-click. It works if you do select the pendulum, but the arrow
keys are easier and give the same flick every time, so runs can be compared.
"""
import math
import time
from collections import deque

FLICK = 0.8            # rad/s added to the pendulum's spin per flick
PUSH_EVERY = 3.0       # s, for --push

KEY_RIGHT, KEY_LEFT = 262, 263   # GLFW key codes (the viewer only uses the
                                 # arrows when paused, so they are free while running)


class LivePlot:
    """A rolling matplotlib plot of x, theta and the speed command, updated
    while the simulation runs. Call add(state, v_cmd) every step; it redraws
    about 10 times a second. Close the plot window any time; the run goes on.
    """

    def __init__(self, window_s=8.0, dt=0.005, hanging=False):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.hanging = hanging        # plot theta - 180 deg when it hangs down
        n = round(window_s / dt)
        self.t, self.x, self.th, self.vc = (deque(maxlen=n) for _ in range(4))
        plt.ion()
        self.fig, ax = plt.subplots(3, 1, sharex=True, figsize=(6, 5.5))
        self.fig.canvas.manager.set_window_title("live plot")
        names = ("cart x (mm)", "theta - 180 (deg)" if hanging else "theta (deg)",
                 "speed command (m/s)")
        self.lines = []
        for a, name in zip(ax, names):
            (ln,) = a.plot([], [], lw=1.5)
            a.set_ylabel(name)
            a.grid(alpha=0.3)
            self.lines.append(ln)
        ax[-1].set_xlabel("time (s)")
        self.ax = ax
        self.fig.tight_layout()
        self.last = 0.0

    def add(self, s, v_cmd):
        th = math.degrees(s["theta"])
        if self.hanging:
            th = (th % 360.0) - 180.0
        self.t.append(s["t"]); self.x.append(s["x"] * 1000)
        self.th.append(th); self.vc.append(v_cmd)
        if time.time() - self.last > 0.1:
            self.last = time.time()
            self.draw()

    def draw(self):
        if not self.plt.fignum_exists(self.fig.number):
            return                             # window closed: stop drawing
        for ln, y, a in zip(self.lines, (self.x, self.th, self.vc), self.ax):
            ln.set_data(self.t, y)
            a.relim(); a.autoscale_view()
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def balance_viewer(cp, controller, title, push=False, start_deg=3.0, live=False):
    """Run controller.step(state) -> speed command every 5 ms, in real time.

    controller needs reset() and step(state). Returns when the window closes.
    live=True also opens a rolling plot of x, theta and the speed command.
    """
    import mujoco
    import mujoco.viewer

    pending = []                                   # flicks waiting to be applied

    def on_key(key):
        if key == KEY_RIGHT:
            pending.append(+FLICK)
        elif key == KEY_LEFT:
            pending.append(-FLICK)

    def restart():
        controller.reset()
        return cp.reset(theta=math.radians(start_deg))

    plot = LivePlot(dt=cp.dt) if live else None
    s = restart()
    attempt, flicks, t_start = 1, 0, cp.time
    with mujoco.viewer.launch_passive(cp.model, cp.data, key_callback=on_key) as viewer:
        viewer.cam.azimuth, viewer.cam.elevation = 105, -18
        viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]
        k = 0
        while viewer.is_running():
            start = time.time()
            # flicks: from the keyboard, or every PUSH_EVERY seconds with --push
            if push and k > 0 and k % round(PUSH_EVERY / cp.dt) == 0:
                pending.append(FLICK if (k // round(PUSH_EVERY / cp.dt)) % 2 else -FLICK)
            while pending:
                cp.data.qvel[1] += pending.pop(0)
                flicks += 1
            v_cmd = controller.step(s)
            cp.set_velocity(v_cmd)
            s = cp.step()
            if plot:
                plot.add(s, v_cmd)
            k += 1
            if cp.out_of_bounds():                 # fell, or reached the soft limit
                why = "fell" if abs(s["x"]) <= 0.1 else "reached the rail limit"
                print(f"attempt {attempt}: {why} after {cp.time - t_start:.1f} s "
                      f"and {flicks} flicks")
                s = restart()
                attempt, flicks, t_start, k = attempt + 1, 0, cp.time, 0
            if k % 3 == 0:                         # about 67 frames per second
                try:
                    viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      f"{title}\nbalancing\nflicks\nattempt\n\n"
                                      "Right / Left arrow: flick",
                                      f"\n{cp.time - t_start:.1f} s\n{flicks}\n{attempt}"))
                except Exception:
                    pass                           # older MuJoCo: no text overlay
                viewer.sync()
            left = cp.dt - (time.time() - start)
            if left > 0:
                time.sleep(left)
