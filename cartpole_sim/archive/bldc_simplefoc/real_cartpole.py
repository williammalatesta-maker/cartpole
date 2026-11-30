"""
real_cartpole.py: talk to the real cart-pole over WiFi.

RealCartPole has the same main methods as CartPole in cartpole.py
(set_velocity, read, state), so test scripts can run against either one.
It also has the extra commands only the real hardware needs: modes,
zeroing, gains and telemetry recording.

The firmware listens for JSON on UDP port 9000 and answers on port 9001.

Quick check from a Python prompt:
    >>> from real_cartpole import RealCartPole
    >>> cp = RealCartPole("192.168.50.180")
    >>> cp.ping()
    >>> cp.status()

No hardware yet? Run  python fake_cartpole.py  in a second terminal and use
RealCartPole("127.0.0.1"): the simulation answers instead.
"""
import csv
import json
import socket
import threading
import time

CMD_PORT = 9000
REPLY_PORT = 9001


class RealCartPole:
    def __init__(self, ip="192.168.50.180", reply_port=REPLY_PORT):
        self.addr = (ip, CMD_PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", reply_port))
        self.sock.settimeout(0.2)
        self.state = {"t": 0.0, "x": 0.0, "v": 0.0, "theta": 0.0, "omega": 0.0}
        self.replies = []             # non-telemetry messages (ok, pong, fault...)
        self.rows = []                # telemetry rows while recording
        self.recording = False
        self.dt = 0.005
        self._v_last = 0.0
        self._lock = threading.Lock()
        self._running = True
        threading.Thread(target=self._listen, daemon=True).start()

    # ------------------------------------------------------------ low level
    def send(self, **msg):
        self.sock.sendto(json.dumps(msg).encode(), self.addr)

    def _listen(self):
        while self._running:
            try:
                data, _ = self.sock.recvfrom(1024)
            except (socket.timeout, OSError):
                continue
            try:
                msg = json.loads(data)
            except json.JSONDecodeError:
                continue
            if "n" in msg:                       # telemetry row
                with self._lock:
                    self.state = {"t": msg["t"], "x": msg["x"], "v": msg["v"],
                                  "theta": msg["th"], "omega": msg["w"],
                                  "mode": msg.get("m"), "armed": msg.get("arm", False)}
                    if self.recording:
                        self.rows.append(msg)
            else:
                if "fault" in msg:
                    print(f"[cart-pole] FAULT: {msg['fault']}")
                with self._lock:
                    self.replies.append(msg)

    def _wait_reply(self, key, timeout=1.0):
        end = time.time() + timeout
        while time.time() < end:
            with self._lock:
                for i, m in enumerate(self.replies):
                    if key in m:
                        return self.replies.pop(i)
            time.sleep(0.005)
        raise TimeoutError(f"no '{key}' reply from {self.addr[0]}")

    def close(self):
        self._running = False
        self.sock.close()

    # ------------------------------------------------------------ commands
    def ping(self):
        self.send(cmd="ping")
        return self._wait_reply("pong")

    def status(self):
        self.send(cmd="status")
        return self._wait_reply("foc_hz")

    def mode(self, name):
        """'idle', 'vel', 'volt', 'pid' or 'nn'."""
        self.send(cmd="mode", mode=name)
        return self._wait_reply("ok")

    def set_velocity(self, v):
        """Cart speed in m/s (mode 'vel'). Resend within 2 s or it stops."""
        self._v_last = v
        self.send(cmd="v", v=round(float(v), 4))

    def set_voltage(self, u):
        """Motor voltage Uq in volts (mode 'volt'). Resend within 2 s."""
        self.send(cmd="u", u=round(float(u), 3))

    def set_idle(self):
        """Motor off: the cart rolls freely (same as mode('idle'))."""
        return self.mode("idle")

    def zero_x(self):
        """The cart is at the rail center (by hand): call this x = 0."""
        self.send(cmd="zero_x")
        return self._wait_reply("ok")

    def home(self, timeout=25.0):
        """Find the motor-end stop, set x, and drive to x = 0 (build guide, Step 7)."""
        with self._lock:
            self.replies = [r for r in self.replies if "homed" not in r and "fault" not in r]
        self.send(cmd="home")
        end = time.time() + timeout
        while time.time() < end:
            with self._lock:
                for i, r in enumerate(self.replies):
                    if "homed" in r:
                        return self.replies.pop(i)
                    if "fault" in r:
                        raise RuntimeError(f"homing failed: {self.replies.pop(i)['fault']}")
            time.sleep(0.01)
        raise TimeoutError("homing did not finish")

    def ensure_homed(self):
        """Home now if x = 0 has not been set since the ESP32 powered up."""
        if not self.status().get("homed"):
            print("Not homed: homing now (the cart creeps to the motor end, then to the center)...")
            self.home()
            print("homed.")

    def zero_pend(self):
        """Call with the pendulum hanging perfectly still."""
        self.send(cmd="zero_pend")
        return self._wait_reply("ok")

    def set_gains(self, **gains):
        """Any of kp ki kd kpx kix kdx, e.g. set_gains(kp=54, kd=6.5)."""
        self.send(cmd="gains", **gains)
        return self._wait_reply("ok")

    def stream(self, hz=100):
        self.send(cmd="stream", hz=int(hz))
        return self._wait_reply("ok")

    def shadow(self, on=True):
        self.send(cmd="shadow", on=int(on))
        return self._wait_reply("ok")

    # ------------------------------------------------------------ data
    def read(self):
        """Latest telemetry: t, x, v, theta, omega (needs stream() on)."""
        with self._lock:
            return dict(self.state)

    def record(self, seconds, every=None):
        """Collect telemetry for `seconds`. `every(t)` is called about every
        5 ms, so a test can change commands while it records."""
        with self._lock:
            self.rows = []
            self.recording = True
        t0 = time.time()
        while time.time() - t0 < seconds:
            if every:
                every(time.time() - t0)
            time.sleep(0.005)
        with self._lock:
            self.recording = False
            return list(self.rows)


def save_csv(rows, path):
    """Write telemetry rows to CSV with columns t, x, v, theta, omega, ..."""
    if not rows:
        print("nothing recorded: is the telemetry stream on?")
        return
    t0 = rows[0]["t"]
    keys = ["t", "x", "v", "th", "w", "vc", "a", "u", "nn", "m", "arm", "n"]
    names = ["t", "x", "v", "theta", "omega", "v_cmd", "a_cmd", "u", "nn", "mode",
             "armed", "n"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(names)
        for r in rows:
            w.writerow([round(r["t"] - t0, 5)] + [r.get(k, "") for k in keys[1:]])
    print(f"saved {len(rows)} rows to {path}")
