"""
fake_cartpole.py: a pretend cart-pole that speaks the firmware's UDP protocol.

It runs the MuJoCo simulation in real time and answers the same JSON
commands as the ESP32 firmware. Use it to test your PC-side scripts before
the hardware is ready:

    terminal 1:   python fake_cartpole.py
    terminal 2:   python test_swing.py --ip 127.0.0.1     (or any real-side script)

    python fake_cartpole.py --upright    a pretend hand holds the pendulum nearly
                                         upright until "pid" or "nn" mode takes over
                                         (and has put the cart in the middle: homed)

Without --upright it powers up like the real one: cart 30 mm off center,
not homed, and every mode except idle refused until you home it.

It is a stand-in, not a copy: it has no WiFi delay and no real encoder
mounting errors. "pid" mode uses BalancePID from YOUR pid_balance.py.
"""
import json
import math
import socket
import time
import numpy as np
from cartpole import CartPole, X_SOFT_LIMIT

ARM_ANGLE, FALL_ANGLE, V_MAX, TIMEOUT = 0.05, 0.50, 0.8, 2.0
CATCH_ANGLE = 0.15
HOME_SPEED, HOME_VOLT, HOME_END_X = 0.03, 1.5, 0.12   # same as config.h
HOME_STALL_SPEED, HOME_STALL_S, HOME_GRACE_S = 0.005, 0.2, 0.4


def main(port=9000, reply_port=9001, start_theta=math.pi):
    """start_theta: math.pi = hanging (default). Run with --upright to start
    the pendulum at 0.02 rad, so "pid" and "nn" modes arm at once (in real
    life your hand lifts it there)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.setblocking(False)
    pc = None
    cp = CartPole()
    hand = start_theta < 1.0          # --upright: a "hand" holds it up until armed
    # Like the real one, it powers up with the cart somewhere off center and
    # calls that x = 0, until it is homed (with --upright the hand has already
    # put it in the middle, so it counts as homed).
    x_power_on = 0.0 if hand else 0.03
    s = cp.reset(theta=start_theta, x=x_power_on)
    homed = hand
    u_normal = cp.u_max
    home_phase, home_t0, stall_t0 = None, 0.0, None
    swing = None
    mode, armed, v_t, u_t, v_cmd, a_cmd = "idle", False, 0.0, 0.0, 0.0, 0.0
    last_cmd, stream_dt, last_stream, seq, shadow = time.time(), 0.0, 0.0, 0, False
    x_zero, nn_out, a_prev = x_power_on, 0.0, 0.0
    pid = policy = None
    print(f"fake cart-pole listening on 127.0.0.1:{port}")

    def send(msg):
        if pc:
            sock.sendto(json.dumps(msg).encode(), (pc[0], reply_port))

    def set_mode(m):
        nonlocal mode, armed, v_t, u_t, v_cmd, a_cmd, a_prev
        cp.u_max = u_normal
        mode, armed, v_t, u_t, v_cmd, a_cmd = m, False, 0.0, 0.0, 0.0, 0.0
        if m == "nn":
            a_prev = 0.0
        cp._foc_reset()

    def run_policy(st):
        nonlocal policy
        if policy is None:
            from cartpole_env import load_policy_fn
            policy = load_policy_fn()
        return policy([st["x"], st["v"], st["theta"], st["omega"], a_prev])

    t_wall = time.time()
    while True:
        # ---- network
        while True:
            try:
                data, pc = sock.recvfrom(1024)
            except BlockingIOError:
                break
            try:
                m = json.loads(data)
            except json.JSONDecodeError:
                send({"error": "bad json"}); continue
            c = m.get("cmd", "")
            if c == "ping":
                send({"pong": "fake cartpole", "mode": mode})
            elif c == "status":
                send({"mode": mode, "armed": armed, "foc_hz": 1000, "x": s["x"], "nn_trained": 1, "nn_us": 0,
                      "gains": dict(pid.g) if pid else {},
                      "theta": s["theta"], "homed": homed})
            elif c == "mode":
                want = m.get("mode", "idle")
                if want != "idle" and not homed:
                    set_mode("idle"); send({"error": "not homed: send home or zero_x first"})
                else:
                    set_mode(want); send({"ok": "mode", "mode": mode})
                    if want == "swing":
                        if swing is None:
                            from swingup import SwingUp
                            swing = SwingUp(cp.dt)
                        swing.reset()
            elif c == "home":
                set_mode("home"); cp.u_max = HOME_VOLT
                home_phase, home_t0, stall_t0 = "seek", cp.time, None
                send({"ok": "home"})
            elif c == "v":
                v_t = float(np.clip(m.get("v", 0), -V_MAX, V_MAX)); last_cmd = time.time()
            elif c == "u":
                u_t = float(np.clip(m.get("u", 0), -cp.u_max, cp.u_max)); last_cmd = time.time()
            elif c == "zero_x":
                x_zero = cp.state["x"]; homed = True; send({"ok": "zero_x"})
            elif c == "zero_pend":
                send({"ok": "zero_pend"})
            elif c == "gains":
                if pid is None:
                    from pid_balance import BalancePID
                    pid = BalancePID(cp.dt)
                pid.g.update({k: v for k, v in m.items() if k != "cmd"}); send({"ok": "gains"})
            elif c == "stream":
                hz = m.get("hz", 0); stream_dt = 1.0 / hz if hz else 0.0; send({"ok": "stream"})
            elif c == "shadow":
                shadow = bool(m.get("on", 0)); send({"ok": "shadow"})
            else:
                send({"error": "unknown cmd"})

        # ---- one 5 ms control period
        if hand and not armed:            # the hand holds the pendulum near upright
            cp.data.qpos[1], cp.data.qvel[1] = 0.02, 0.0
        if time.time() - last_cmd > TIMEOUT:
            v_t = u_t = 0.0
        if mode == "idle":
            cp.set_idle()
        elif mode == "volt":
            cp.set_voltage(u_t)
        else:
            if mode == "vel":
                v_cmd = v_t
            elif mode == "home":
                if home_phase == "seek":
                    v_cmd = -HOME_SPEED
                    if cp.time - home_t0 > HOME_GRACE_S and abs(s["v"]) < HOME_STALL_SPEED:
                        stall_t0 = cp.time if stall_t0 is None else stall_t0
                        if cp.time - stall_t0 >= HOME_STALL_S:     # at the end stop
                            x_zero = cp.state["x"] + HOME_END_X
                            homed, home_phase, cp.u_max = True, "center", u_normal
                    else:
                        stall_t0 = None
                else:
                    v_cmd = float(np.clip(4.0 * (0.0 - s["x"]), -0.1, 0.1))
                    if abs(s["x"]) < 0.002 and abs(s["v"]) < 0.01:
                        set_mode("idle"); send({"homed": True, "x": s["x"]})
                        v_cmd = 0.0
            elif mode == "swing":
                if abs(s["theta"]) < CATCH_ANGLE:          # hand over to the PID
                    if pid is None:
                        from pid_balance import BalancePID
                        pid = BalancePID(cp.dt)
                    mode, armed = "pid", True
                    pid.reset(v_cmd)
                else:
                    a_cmd = swing.step(s)
                    v_cmd = float(np.clip(v_cmd + a_cmd * cp.dt, -V_MAX, V_MAX))
            elif mode in ("pid", "nn"):
                if not armed:
                    v_cmd = 0.0
                    if abs(s["theta"]) < ARM_ANGLE:
                        armed = True
                        if pid is None:
                            from pid_balance import BalancePID
                            pid = BalancePID(cp.dt)
                        pid.reset(0.0)
                        if mode == "nn":
                            a_prev = 0.0
                elif mode == "pid":
                    v_cmd = pid.step(s); a_cmd = pid.a
                else:
                    nn_out = run_policy(s); a_prev = nn_out
                    a_cmd = nn_out * 15.0
                    v_cmd = float(np.clip(v_cmd + a_cmd * cp.dt, -V_MAX, V_MAX))
            cp.set_velocity(v_cmd)
        s = cp.step()
        s = dict(s, x=s["x"] - x_zero)
        if shadow and mode != "nn":
            nn_out = run_policy(s); a_prev = nn_out
        if mode not in ("idle", "home") and abs(s["x"]) > X_SOFT_LIMIT:
            send({"fault": "rail"}); set_mode("idle")
        if mode in ("pid", "nn") and armed and abs(s["theta"]) > FALL_ANGLE:
            send({"fault": "fell"}); set_mode("idle")
        if hand and not armed and mode == "idle":
            cp.data.qpos[0] = 0.0         # the hand also puts the cart back in the middle
        if stream_dt and cp.time - last_stream >= stream_dt - 1e-9:
            last_stream = cp.time
            row = {"n": seq, "t": cp.time, "x": s["x"], "v": s["v"], "th": s["theta"],
                   "w": s["omega"], "vc": v_cmd, "a": a_cmd,
                   "u": float(cp.data.ctrl[0]), "m": mode, "arm": armed}
            if shadow or mode == "nn":
                row["nn"] = nn_out
            send(row); seq += 1

        # ---- real time
        t_wall += cp.dt
        left = t_wall - time.time()
        if left > 0:
            time.sleep(left)


if __name__ == "__main__":
    import sys
    main(start_theta=0.02 if "--upright" in sys.argv else math.pi)
