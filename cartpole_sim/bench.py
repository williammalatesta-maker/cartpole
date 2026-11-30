"""
bench.py: run the same test on the simulation or on the real cart-pole.

Every test script in the model verification guide uses this, so a test is written
once and both versions log the same CSV columns:

    t, x, v, theta, omega, v_cmd, a_cmd, lost, mode

    bench = make_bench(args)          # --sim, or --port COM5 (or --port fake)
    bench.mode("vel")
    rows = bench.run(2.0, every=lambda t: bench.set_velocity(0.1))
    save_csv(rows, "logs/my_test_sim.csv")
"""
import argparse
import csv
import math
import os
import time


def add_args(parser):
    g = parser.add_mutually_exclusive_group(required=True)
    g.add_argument("--sim", action="store_true", help="run on the simulation")
    g.add_argument("--port", help="run on the real cart-pole on this serial port "
                   "(COM5, /dev/ttyUSB0, ...; 'auto' finds it; 'fake' = fake_cartpole.py)")
    parser.add_argument("--scene", default="scene.xml",
                        help="MuJoCo scene for --sim (default scene.xml)")
    return parser


def make_bench(args):
    if args.sim:
        return SimBench(args.scene)
    return RealBench(None if args.port == "auto" else args.port)


class SimBench:
    """The simulation, run as fast as the computer can."""
    name = "sim"

    def __init__(self, scene="scene.xml"):
        from cartpole import CartPole
        self.cp = CartPole(scene)
        self._mode = "idle"
        self._ticks = 0                   # timed speed: control periods left

    def start(self, theta=math.pi, x=0.0):
        """Put the pendulum and cart where a real test would start."""
        self.cp.reset(theta=theta, x=x)

    def mode(self, name):
        self._mode = name
        if name == "idle":
            self.cp.set_idle()
        elif name == "vel":
            self.cp.set_velocity(0.0)
        elif name == "off":
            self.cp.set_off()

    def set_velocity(self, v, ms=None):
        """Like the firmware: with ms, hold the speed exactly that long, then 0."""
        self.cp.set_velocity(v)
        self._ticks = max(1, round(ms / 1000 / self.cp.dt)) if ms else 0

    def set_accel(self, a):
        """Step generator's acceleration limit, m/s^2 (firmware "accel")."""
        self.cp.step_accel = a

    def lost_steps(self):
        """Steps skipped so far, as cart travel in m. The simulation knows this
        exactly; the real cart-pole finds out by homing (see RealBench)."""
        return self.cp.lost_m

    def recenter(self):
        go_to(self, 0.0)

    def push_pendulum(self, omega):
        """Simulated hand: give the pendulum a sudden spin (rad/s)."""
        self.cp.data.qvel[1] += omega

    def state(self):
        return dict(self.cp.state)

    def run(self, seconds, every=None):
        rows, t0 = [], self.cp.time
        for _ in range(round(seconds / self.cp.dt)):
            if every:
                every(self.cp.time - t0)
            s = self.cp.step()
            rows.append({"t": s["t"], "x": s["x"], "v": s["v"], "theta": s["theta"],
                         "omega": s["omega"], "v_cmd": self.cp.v_command, "a_cmd": 0.0,
                         "lost": self.cp.lost_m, "mode": self._mode})
            if self._ticks > 0:
                self._ticks -= 1
                if self._ticks == 0:
                    self.cp.set_velocity(0.0)
        return rows


class RealBench:
    """The real cart-pole, through real_cartpole.py."""
    name = "real"

    def __init__(self, port):
        from real_cartpole import RealCartPole
        self.cp = RealCartPole(port)
        self.cp.ping()
        self.cp.ensure_homed()            # asks first; nothing drives until x = 0 is known
        self.cp.stream(200)
        time.sleep(0.2)

    def start(self, theta=None, x=None):
        input("Get the cart-pole ready as the guide says, then press Enter...")

    def mode(self, name):
        self.cp.mode(name)

    def set_velocity(self, v, ms=None):
        self.cp.set_velocity(v, ms)

    def set_accel(self, a):
        self.cp.set_accel(a)

    def lost_steps(self):
        """Home and read how far the step count was off when the cart hit the
        end stop: that is the steps skipped since the last homing."""
        reply = self.cp.home()
        return reply.get("err", 0.0)

    def recenter(self):
        pass                              # homing already ends at x = 0

    def push_pendulum(self, omega):
        print("  >>> give the pendulum a flick now <<<")

    def state(self):
        return self.cp.read()

    def run(self, seconds, every=None):
        raw = self.cp.record(seconds, every)
        return [{"t": r["t"], "x": r["x"], "v": r["v"], "theta": r["th"],
                 "omega": r["w"], "v_cmd": r.get("vc", 0), "a_cmd": r.get("a", 0),
                 "lost": 0.0, "mode": r.get("m", "")} for r in raw]


def go_to(bench, target=0.0, speed=0.1, timeout=5.0):
    """Drive the cart to `target` (m) in velocity mode and stop there."""
    bench.mode("vel")
    t_end = time.time() + timeout
    rows = []
    while time.time() < t_end:
        s = bench.state()
        err = target - s["x"]
        if abs(err) < 0.002 and abs(s["v"]) < 0.01:
            break
        rows += bench.run(0.02, every=lambda t: bench.set_velocity(
            max(-speed, min(speed, 4.0 * (target - bench.state()["x"])))))
    bench.set_velocity(0.0)
    bench.run(0.3, every=lambda t: bench.set_velocity(0.0))


COLUMNS = ["t", "x", "v", "theta", "omega", "v_cmd", "a_cmd", "lost", "mode"]


def save_csv(rows, path):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    if not rows:
        print("nothing recorded")
        return
    t0 = rows[0]["t"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            w.writerow([round(r["t"] - t0, 5)] +
                       [round(r[k], 6) if isinstance(r[k], float) else r[k]
                        for k in COLUMNS[1:]])
    print(f"saved {len(rows)} rows to {path}")


def load_csv(path):
    """Columns as lists (numbers as floats, mode as text)."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    out = {k: [] for k in rows[0]}
    for r in rows:
        for k, val in r.items():
            try:
                out[k].append(float(val))
            except ValueError:
                out[k].append(val)
    return out
