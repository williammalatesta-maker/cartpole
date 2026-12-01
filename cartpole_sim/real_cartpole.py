"""
real_cartpole.py: talk to the real cart-pole over the USB cable.

RealCartPole has the same main methods as CartPole in cartpole.py
(set_velocity, read, state), so test scripts can run against either one.
It also has the extra commands only the real hardware needs: modes,
zeroing, gains and telemetry recording.

The firmware reads one JSON command per line on its USB serial port and
answers with JSON lines (921600 baud). Lines that are not JSON, such as the
"sg ..." readings printed while homing, are passed to on_text (printed by
default).

Quick check from a Python prompt:
    >>> from real_cartpole import RealCartPole
    >>> cp = RealCartPole("COM5")              # Windows; /dev/ttyUSB0 on Linux,
    >>> cp.ping()                              # /dev/cu.usbserial-... on a Mac
    >>> cp.status()
    RealCartPole() with no port picks the first USB serial port it finds.
    python -m serial.tools.list_ports           lists the ports

The Serial Monitor in the Arduino IDE uses the same port: close it first.

No hardware yet? Run  python fake_cartpole.py  in a second terminal and use
RealCartPole("fake"): the simulation answers instead.
"""
import atexit
import csv
import json
import socket
import threading
import time

BAUD = 921600                  # = SERIAL_BAUD in the firmware's config.h
FAKE_PORT = 9000               # fake_cartpole.py listens here on 127.0.0.1
FAKE_REPLY_PORT = 9001


def find_port():
    """The first port that looks like an ESP32 board's USB-serial chip."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        text = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if any(k in text for k in ("cp210", "ch340", "ch910", "usb serial", "uart",
                                   "ftdi", "10c4:", "1a86:", "303a:")):
            return p.device
    if ports:
        return ports[0].device
    raise RuntimeError("no serial port found: is the ESP32 plugged in?")


class SerialLink:
    """USB serial: one JSON message per line."""

    def __init__(self, port):
        import serial
        self.name = port
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, BAUD, 0.1
        s.dtr = False                  # do not reset the ESP32 when the port opens
        s.rts = False                  # (some boards reset anyway; see below)
        s.open()
        self.ser = s
        self._buf = b""

    def send(self, text):
        self.ser.write((text + "\n").encode())

    def lines(self):
        """Complete lines received so far (blocks up to 0.1 s)."""
        data = self.ser.read(self.ser.in_waiting or 1)
        self._buf += data
        *done, self._buf = self._buf.split(b"\n")
        return [d.decode(errors="replace").strip() for d in done]

    def close(self):
        self.ser.close()


class FakeLink:
    """fake_cartpole.py on this computer (UDP on 127.0.0.1)."""

    def __init__(self):
        self.name = "fake"
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", FAKE_REPLY_PORT))
        self.sock.settimeout(0.1)

    def send(self, text):
        self.sock.sendto(text.encode(), ("127.0.0.1", FAKE_PORT))

    def lines(self):
        try:
            data, _ = self.sock.recvfrom(2048)
        except (socket.timeout, OSError):
            return []
        return [data.decode(errors="replace")]

    def close(self):
        self.sock.close()


class RealCartPole:
    def __init__(self, port=None, on_text=print):
        """port: "COM5", "/dev/ttyUSB0", ... ; None = find it; "fake" = fake_cartpole.py."""
        if port == "fake":
            self.link = FakeLink()
        else:
            self.link = SerialLink(port or find_port())
        self.on_text = on_text
        self.state = {"t": 0.0, "x": 0.0, "v": 0.0, "theta": 0.0, "omega": 0.0}
        self.replies = []             # non-telemetry messages (ok, pong, fault...)
        self.rows = []                # telemetry rows while recording
        self.recording = False
        self.dt = 0.005
        self._v_last = 0.0
        self._lock = threading.Lock()
        self._running = True
        self._closed = False
        threading.Thread(target=self._listen, daemon=True).start()
        self._wait_alive()
        atexit.register(self.close)   # however the script ends: stop streaming, hold still

    def _wait_alive(self, timeout=4.0):
        """Opening a serial port resets some ESP32 boards. Wait until it answers."""
        end = time.time() + timeout
        while time.time() < end:
            self.send(cmd="ping")
            try:
                r = self._wait_reply("pong", timeout=0.3)
                self.fw_version = str(r.get("pong", "?"))   # e.g. "cartpole 1.1.0"
                print(f"Connected: {self.fw_version} on {self.link.name}")
                return
            except TimeoutError:
                pass
        raise TimeoutError(f"no answer from the cart-pole on {self.link.name}. Is the "
                           "Serial Monitor still open, or the wrong port chosen?")

    # ------------------------------------------------------------ low level
    def send(self, **msg):
        self.link.send(json.dumps(msg, separators=(",", ":")))

    def _listen(self):
        while self._running:
            try:
                lines = self.link.lines()
            except Exception:
                if not self._running:
                    return
                time.sleep(0.05)
                continue
            for line in lines:
                if not line:
                    continue
                if not line.startswith("{"):
                    if self.on_text:
                        self.on_text(f"[cart-pole] {line}")
                    continue
                try:
                    msg = json.loads(line)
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
                    # A fault message is {"fault": why, "x", "theta"}. The status reply
                    # also has a "fault" field (the last one, often empty): not news.
                    if msg.get("fault") and "version" not in msg:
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
        raise TimeoutError(f"no '{key}' reply from the cart-pole on {self.link.name}")

    def close(self):
        """Stop the telemetry stream, hold the cart still, and free the port. Runs by
        itself when the script ends, even after an error or Ctrl+C, so the ESP32
        does not keep streaming into the Serial Monitor."""
        if self._closed:
            return
        self._closed = True
        try:
            self.send(cmd="stream", hz=0)
            if self.state.get("mode") not in ("off", "idle", None):
                self.send(cmd="mode", mode="idle")
            time.sleep(0.05)
        except Exception:
            pass
        self._running = False
        time.sleep(0.15)
        try:
            self.link.close()
        except Exception:
            pass

    # ------------------------------------------------------------ commands
    def ping(self):
        self.send(cmd="ping")
        return self._wait_reply("pong")

    def status(self):
        self.send(cmd="status")
        return self._wait_reply("nn_trained")

    def mode(self, name, catch=None):
        """'idle' (hold still), 'off' (motor free), 'vel', 'pid', 'nn', 'swing' or
        'nnswing'. catch='nn': a swing-up hands over to the balancing network."""
        if catch:
            self.send(cmd="mode", mode=name, catch=catch)
        else:
            self.send(cmd="mode", mode=name)
        return self._wait_reply("ok")

    def set_velocity(self, v, ms=None):
        """Cart speed in m/s (mode 'vel'). Resend within 2 s or it stops.
        With ms, the ESP32 holds the speed for exactly that long, then stops: use
        it for short, precisely timed moves (the PC's own timing jitters)."""
        self._v_last = v
        if ms:
            self.send(cmd="v", v=round(float(v), 4), ms=int(round(ms)))
        else:
            self.send(cmd="v", v=round(float(v), 4))

    def set_idle(self):
        """Stop and hold the cart, motor on (same as mode('idle'))."""
        return self.mode("idle")

    def set_off(self):
        """Driver off: the cart rolls freely, and must be homed again after."""
        return self.mode("off")

    def set_accel(self, a):
        """Step generator's acceleration limit in m/s^2 (default STEP_ACCEL)."""
        self.send(cmd="accel", a=round(float(a), 3))
        return self._wait_reply("ok")

    def zero_x(self):
        """The cart is at the rail center (by hand): call this x = 0."""
        self.send(cmd="zero_x")
        return self._wait_reply("ok")

    def home(self, timeout=25.0):
        """Find the homing end stop (HOME_DIR in config.h), set x, and drive to x = 0 (section 8.7 of the build guide).

        Returns the reply, e.g. {"homed": True, "x": 0.0, "err": 0.0004}: err is
        how far the step count was off at the stop (m), i.e. steps skipped since
        the last homing. It is 0 on the first homing after power-up."""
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
        """If x = 0 has not been set since the ESP32 powered up, ask before homing.
        Nothing moves unless you answer y."""
        if self.status().get("homed"):
            return
        ans = input("Not homed. Home now? The cart creeps to one end of the rail, then to "
                    "the center. [y/N] ").strip().lower()
        if ans != "y":
            raise SystemExit("Not homed: send home (or zero_x) first, then run again.")
        self.home()
        print("homed.")

    def enc(self):
        """Pendulum encoder check: {"enc": "ok" | "not found" | "no magnet",
        "magnet": ..., "raw": 0..4095, "agc": ..., "i2c_errors": ...}."""
        self.send(cmd="enc")
        return self._wait_reply("i2c_errors")

    def zero_pend(self):
        """Call with the pendulum hanging perfectly still."""
        self.send(cmd="zero_pend")
        return self._wait_reply("ok")

    def set_gains(self, **gains):
        """Any of kp ki kd kpx kix kdx, e.g. set_gains(kp=54, kd=6.5)."""
        self.send(cmd="gains", **gains)
        return self._wait_reply("ok")

    def kick(self, a, ms=50):
        """A repeatable push while pid or nn balances: the firmware adds `a` m/s^2
        to the cart's acceleration for `ms` ms. Telemetry rows carry "k" while it acts.
        Does not wait for the reply, so the kick goes out at once."""
        self.send(cmd="kick", a=float(a), ms=int(ms))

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
    keys = ["t", "x", "v", "th", "w", "vc", "a", "nn", "m", "arm", "n", "k"]
    names = ["t", "x", "v", "theta", "omega", "v_cmd", "a_cmd", "nn", "mode",
             "armed", "n", "kick"]
    if any("ix" in r for r in rows):      # a 6-input network's int_x (firmware 1.3.8+)
        keys.append("ix"); names.append("ix")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(names)
        for r in rows:
            w.writerow([round(r["t"] - t0, 5)] + [r.get(k, "") for k in keys[1:]])
    print(f"saved {len(rows)} rows to {path}")
