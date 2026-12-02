"""
fake_cartpole.py: a pretend cart-pole that answers the firmware's commands.

It runs the MuJoCo simulation in real time and answers the same JSON
commands as the ESP32 firmware. Use it to test your PC-side scripts before
the hardware is ready:

    terminal 1:   python fake_cartpole.py
    terminal 2:   python test_swing.py --port fake        (or any real-side script)

The scripts reach it with --port fake (UDP on 127.0.0.1, ports 9000/9001),
so no serial port is needed.

    python fake_cartpole.py --upright    a pretend hand holds the pendulum nearly
                                         upright until "pid" or "nn" mode takes over
                                         (and has put the cart in the middle: homed)
    python fake_cartpole.py --view       ...and show it in the MuJoCo viewer, with the
                                         mode and angle in the corner (macOS: run it
                                         with mjpython instead of python)
    python fake_cartpole.py --zero-error 1.5
                                         the angle reads 1.5 deg off, like an encoder
                                         whose THETA_TRIM is wrong (any of the above)

Without --upright it powers up like the real one: driver off, cart 30 mm off
center, not homed, and every mode except idle and off refused until you home it.

It is a stand-in, not a copy: it has no USB delay and no real mounting
errors, and its "StallGuard" is the simulated stepper skipping steps.
"pid" mode uses BalancePID from YOUR pid_balance.py.
"""
import json
import math
import os
import socket
import time
import numpy as np
from cartpole import CartPole, X_SOFT_LIMIT, STEP_ACCEL
from cartpole_env import A_MAX as NN_A_MAX      # the network's full command, m/s^2
from cartpole_swing_env import SW_A_MAX, catchable   # the swing-up network (nnswing)

ARM_ANGLE, FALL_ANGLE, V_MAX, TIMEOUT = 0.05, 0.50, 0.8, 2.0
CATCH_ANGLE = 0.15
HOME_SPEED, HOME_CURRENT, HOME_END_X = 0.03, 0.3, 0.12   # same as config.h
HOME_DIR = -1  # = config.h HOME_DIR: -1 motor end, +1 idler end
HOME_GRACE_S, HOME_TIMEOUT_S = 0.3, 20.0


ZERO_ERROR = 0.0   # rad, --zero-error DEG: the angle reads this much off, like an untrimmed encoder


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main(port=9000, reply_port=9001, start_theta=math.pi, view=False):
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
    # counts steps from there, until it is homed (with --upright the hand has
    # already put it in the middle, so it counts as homed).
    x_power_on = 0.0 if hand else 0.03
    cp.reset(theta=start_theta, x=x_power_on)
    x_zero = x_power_on                # step count that means x = 0
    s = dict(cp.state, x=cp.state["x"] - x_zero, theta=wrap(cp.state["theta"] + ZERO_ERROR))
    homed = hand
    home_phase, home_t0, lost_before, home_err = None, 0.0, 0.0, 0.0
    swing = None
    mode, armed, v_t, v_cmd, a_cmd = "idle", False, 0.0, 0.0, 0.0
    v_ticks = 0
    kick_a, kick_ticks = 0.0, 0        # {"cmd":"kick"}: as in the firmware
    last_cmd, stream_dt, last_stream, seq, shadow = time.time(), 0.0, 0.0, 0, False
    nn_out, a_prev = 0.0, 0.0
    from nn_inputs import NetInputs
    try:                                  # the fake "board" runs policy_weights.npz from here
        from nn_inputs import weights_id
        FAKE_NN_ID = weights_id("policy_weights.npz")
    except (OSError, KeyError):
        FAKE_NN_ID = "none"
    net_in = NetInputs(5)                 # becomes 6 inputs if the network has int_x
    pid = policy = swing_net = None
    sw_prev = 0.0                      # the swing-up network's previous action
    catch_nn = False                   # swing/nnswing: the balancing network catches
    if not hand:                      # like the firmware: driver off at power-up
        mode = "off"
        cp.set_off()
    print(f"fake cart-pole listening on 127.0.0.1:{port}")

    def send(msg):
        if pc:
            sock.sendto(json.dumps(msg).encode(), (pc[0], reply_port))

    def set_mode(m):
        nonlocal mode, armed, v_t, v_cmd, a_cmd, a_prev, homed, v_ticks, kick_ticks, sw_prev
        cp.f_scale = 1.0
        mode, armed, v_t, v_cmd, a_cmd = m, False, 0.0, 0.0, 0.0
        v_ticks = kick_ticks = 0
        if m == "nn":
            a_prev = 0.0
            net_in.reset()
        if m == "nnswing":
            sw_prev = 0.0
        if m == "off":
            cp.set_off()
            homed = False                 # nobody counts steps while it is free
        else:
            cp.set_velocity(0.0)

    def run_policy(st):
        nonlocal policy
        if policy is None:
            from cartpole_env import load_policy_fn
            policy = load_policy_fn()
            net_in.n_obs = getattr(policy, "n_obs", 5)
        return policy(net_in(st["x"], st["v"], st["theta"], st["omega"], a_prev))

    def hand_over(pid):
        """As the firmware's handOver(): the PID, or the network with catch nn."""
        nonlocal mode, armed, a_prev
        if pid is None:
            from pid_balance import BalancePID
            pid = BalancePID(cp.dt)
        mode, armed, a_prev = ("nn" if catch_nn else "pid"), True, 0.0
        net_in.reset()
        pid.reset(v_cmd)
        return pid

    viewer, frame = None, 0
    if view:
        import mujoco
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(cp.model, cp.data)
        viewer.cam.azimuth, viewer.cam.elevation = 105, -18
        viewer.cam.distance, viewer.cam.lookat[:] = 1.1, [0, 0, 0.38]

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
                send({"pong": "fake cartpole 1.3.1", "mode": mode})
            elif c == "status":
                send({"mode": mode, "armed": armed, "x": s["x"], "nn_trained": 1, "nn_us": 0,
                      "nn_id": FAKE_NN_ID,
                      "sw_trained": int(os.path.exists("swing_weights.npz")),
                      "gains": dict(pid.g) if pid else {}, "accel": cp.step_accel,
                      "theta": s["theta"], "homed": homed, "enc": "ok", "magnet": "ok"})
            elif c == "mode":
                want = m.get("mode", "idle")
                if want not in ("idle", "off") and not homed:
                    set_mode("idle"); send({"error": "not homed: send home or zero_x first"})
                elif want == "nnswing" and not os.path.exists("swing_weights.npz"):
                    set_mode("idle"); send({"error": "no swing_weights.npz: run export_policy.py --swing"})
                else:
                    catch_nn = m.get("catch", "pid") == "nn"
                    set_mode(want); send({"ok": "mode", "mode": mode})
                    if want == "swing":
                        if swing is None:
                            from swingup import SwingUp
                            swing = SwingUp(cp.dt)
                        swing.reset()
            elif c == "home":
                was_homed = homed
                set_mode("home"); homed = was_homed
                cp.f_scale = HOME_CURRENT        # lower current: a gentle push
                home_phase, home_t0, lost_before = "seek", cp.time, cp.lost_m
                send({"ok": "home"})
            elif c == "v":
                v_t = float(np.clip(m.get("v", 0), -V_MAX, V_MAX)); last_cmd = time.time()
                ms = m.get("ms", 0)
                v_ticks = max(1, round(ms / 1000 / cp.dt)) if ms else 0
            elif c == "kick":
                if mode in ("pid", "nn") and armed:
                    kick_a = float(np.clip(m.get("a", 0), -STEP_ACCEL, STEP_ACCEL))
                    kick_ticks = max(1, round(min(max(m.get("ms", 50), 5), 500) / 1000 / cp.dt))
                    send({"ok": "kick"})
                else:
                    send({"error": "kick needs pid or nn, armed"})
            elif c == "accel":
                cp.step_accel = float(m.get("a", STEP_ACCEL)); send({"ok": "accel"})
            elif c == "zero_x":
                x_zero = cp.state["x"]; homed = True; send({"ok": "zero_x"})
            elif c == "enc":
                raw = int(((s["theta"] + math.pi) % (2 * math.pi)) / (2 * math.pi) * 4096) % 4096
                send({"enc": "ok", "magnet": "ok", "raw": raw, "theta": s["theta"], "agc": 64,
                      "magnitude": 2000, "i2c_errors": 0})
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
                shadow = bool(m.get("on", 0)); net_in.reset(); send({"ok": "shadow"})
            else:
                send({"error": "unknown cmd"})

        # ---- one 5 ms control period
        if hand and not armed:            # the hand holds the pendulum near upright
            cp.data.qpos[1], cp.data.qvel[1] = 0.02, 0.0
        if time.time() - last_cmd > TIMEOUT:
            v_t = 0.0
        if mode in ("idle", "off"):
            v_cmd = 0.0
        elif mode == "vel":
            v_cmd = v_t
            if v_ticks > 0:
                v_ticks -= 1
                if v_ticks == 0:
                    v_t = 0.0
        elif mode == "home":
            if home_phase == "seek":
                v_cmd = HOME_DIR * HOME_SPEED
                stalled = cp.time - home_t0 > HOME_GRACE_S and abs(cp.lost_m - lost_before) > 0.0005
                if stalled:                                   # "StallGuard": at the end stop
                    err = s["x"] - HOME_DIR * HOME_END_X if homed else 0.0
                    x_zero = cp.state["x"] - HOME_DIR * HOME_END_X
                    homed, home_phase, cp.f_scale = True, "center", 1.0
                    cp.v_gen = 0.0
                    home_err = err
                elif cp.time - home_t0 > HOME_TIMEOUT_S:
                    set_mode("idle"); send({"fault": "home timeout"})
            else:
                v_cmd = float(np.clip(4.0 * (0.0 - s["x"]), -0.1, 0.1))
                if abs(s["x"]) < 0.0002 and abs(s["v"]) < 0.005:
                    set_mode("idle"); send({"homed": True, "x": s["x"], "err": round(home_err, 5)})
                    v_cmd = 0.0
        elif mode == "swing":
            if abs(s["theta"]) < CATCH_ANGLE:          # hand over to a balancer
                pid = hand_over(pid)
            else:
                a_cmd = swing.step(s)
                v_cmd = float(np.clip(v_cmd + a_cmd * cp.dt, -V_MAX, V_MAX))
        elif mode == "nnswing":
            if catchable(s):                           # hand over to a balancer
                pid = hand_over(pid)
            else:
                if swing_net is None:
                    from cartpole_env import load_policy_fn
                    swing_net = load_policy_fn("swing_weights.npz")
                nn_out = swing_net([s["x"], s["v"], math.sin(s["theta"]), math.cos(s["theta"]),
                                    s["omega"], sw_prev])
                sw_prev = nn_out
                a_cmd = nn_out * SW_A_MAX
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
                    net_in.reset()            # the integral starts at arming
                    if mode == "nn":
                        a_prev = 0.0
            elif mode == "pid":
                v_cmd = pid.step(s); a_cmd = pid.a
            else:
                nn_out = run_policy(s); a_prev = nn_out
                a_cmd = nn_out * NN_A_MAX
                v_cmd = float(np.clip(v_cmd + a_cmd * cp.dt, -V_MAX, V_MAX))
            if armed and kick_ticks > 0:      # a kick: push the speed command further
                kick_ticks -= 1
                v_cmd = float(np.clip(v_cmd + kick_a * cp.dt, -V_MAX, V_MAX))
                if mode == "pid":
                    pid.v_cmd = v_cmd
        if mode != "off":
            cp.set_velocity(v_cmd)
        s = cp.step()
        s = dict(s, x=s["x"] - x_zero, theta=wrap(s["theta"] + ZERO_ERROR))
        if shadow and mode != "nn":
            nn_out = run_policy(s); a_prev = nn_out
        if mode not in ("idle", "off", "home") and abs(s["x"]) > X_SOFT_LIMIT:
            send({"fault": "rail"}); set_mode("idle")
        if mode in ("pid", "nn") and armed and abs(s["theta"]) > FALL_ANGLE:
            send({"fault": "fell"}); set_mode("idle")
        if stream_dt and cp.time - last_stream >= stream_dt - 1e-9:
            last_stream = cp.time
            row = {"n": seq, "t": cp.time, "x": s["x"], "v": s["v"], "th": s["theta"],
                   "w": s["omega"], "vc": v_cmd, "a": a_cmd, "m": mode, "arm": armed}
            if shadow or mode in ("nn", "nnswing"):
                row["nn"] = nn_out
            if (shadow or mode == "nn") and net_in.n_obs > 5:
                row["ix"] = net_in.int_x
            if kick_ticks > 0:
                row["k"] = kick_a
            send(row); seq += 1

        # ---- the viewer, about 60 frames a second (closing it keeps the fake running)
        if viewer is not None:
            frame += 1
            if not viewer.is_running():
                viewer = None
                print("viewer closed; the fake cart-pole keeps running")
            elif frame % 3 == 0:
                try:
                    viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                      "FAKE CART-POLE\nmode\narmed\ntheta\nx",
                                      f"\n{mode}\n{'yes' if armed else 'no'}\n"
                                      f"{math.degrees(s['theta']):+.1f} deg\n{s['x'] * 1000:+.1f} mm"))
                except Exception:
                    pass
                viewer.sync()

        # ---- real time
        t_wall += cp.dt
        left = t_wall - time.time()
        if left > 0:
            time.sleep(left)


if __name__ == "__main__":
    import sys
    if "--zero-error" in sys.argv:
        ZERO_ERROR = math.radians(float(sys.argv[sys.argv.index("--zero-error") + 1]))
        print(f"angle reads {math.degrees(ZERO_ERROR):+.2f} deg off (--zero-error)")
    main(start_theta=0.02 if "--upright" in sys.argv else math.pi, view="--view" in sys.argv)
