"""
run_real_controller.py: balance the REAL cart-pole with the controller in
the firmware ("pid" or "nn"), record it, and print how well it did.

    python run_real_controller.py --port COM5 --mode pid
    python run_real_controller.py --port COM5 --mode pid --gains kp=54 kd=6.5
    python run_real_controller.py --port COM5 --mode nn --seconds 30
    python run_real_controller.py --port COM5 --mode pid --shadow
    python run_real_controller.py --port COM5 --mode swing   (swing-up challenge)
    python run_real_controller.py --port COM5 --mode nnswing (the swing-up network)
    ... --mode nnswing --catch nn     the balancing network catches it, not the PID

--gains   change gains on the ESP32 without re-flashing (pid mode)
--shadow  also run the network without letting it drive (section 13.7 of the RL deploy guide)

It homes the cart first if that has not been done since power-up.

What happens (pid, nn):
  1. The cart holds still. You lift the pendulum slowly toward upright.
  2. Within 3 degrees of upright the controller takes over. Let go gently.
  3. It records for --seconds (if it falls or reaches the rail, the firmware
     stops the motor and the rest of the recording is just the idle cart),
     switches the motor off, and saves logs/<mode>_real_<time>.csv.
What happens (swing, nnswing): the pendulum must hang still. The swing-up starts at
once, hands over to the PID near upright, and the run is recorded the same way.
"""
import argparse
import math
import time
import numpy as np
from real_cartpole import RealCartPole, save_csv

p = argparse.ArgumentParser()
p.add_argument("--port", default="auto", help="serial port, e.g. COM5; auto = find it; fake = fake_cartpole.py")
p.add_argument("--mode", choices=["pid", "nn", "swing", "nnswing"], required=True)
p.add_argument("--catch", choices=["pid", "nn"], default="pid",
               help="swing/nnswing: which balancer catches it near the top")
p.add_argument("--seconds", type=float, default=20.0)
p.add_argument("--gains", nargs="*", default=[], help="e.g. kp=54 kd=6.5")
p.add_argument("--shadow", action="store_true")
a = p.parse_args()

cp = RealCartPole(None if a.port == "auto" else a.port)
st = cp.status()
print(f"connected: mode {st['mode']}, homed {st['homed']}, step ramp {st.get('accel')} m/s^2")
import os
if a.mode == "nn" or a.shadow or a.catch == "nn":
    board = st.get("nn_id", "?")                 # "?": firmware before 1.3.9
    here = None
    if os.path.exists("policy_weights.npz"):
        from nn_inputs import weights_id
        here = weights_id("policy_weights.npz")
    print(f"network on the board: {board}; policy_weights.npz here: {here or 'none'}")
    if here and board not in ("?", here):
        print("  WARNING: they differ, so check_shadow.py will FAIL its arithmetic check.\n"
              "  Upload the nn_policy.h that goes with this policy_weights.npz, or copy the right npz here.")
if st.get("enc", "ok") != "ok":
    raise SystemExit(f"pendulum encoder: {st['enc']} (magnet {st.get('magnet')}). "
                     "Type enc in the Serial Monitor to check it (section 8.4 of the build guide).")
if st.get("magnet", "ok") != "ok":
    print(f"warning: magnet {st['magnet']}")
cp.ensure_homed()
if a.mode == "nn" and st.get("nn_trained") == 0:
    raise SystemExit("this firmware has the placeholder network: run export_policy.py and re-flash")
if a.mode == "nnswing" and not st.get("sw_trained"):
    raise SystemExit("this firmware has the placeholder swing network: "
                     "run export_policy.py --swing and re-flash")
swinging = a.mode in ("swing", "nnswing")
if swinging and a.catch == "nn" and st.get("nn_trained") == 0:
    raise SystemExit("--catch nn: this firmware has the placeholder balancing network")
if a.gains:
    g = {k: float(v) for k, v in (s.split("=") for s in a.gains)}
    cp.set_gains(**g)
    print("gains now:", cp.status()["gains"])
cp.stream(200)
cp.shadow(a.shadow)
if swinging:
    input("Let the pendulum hang completely still, stand clear, then press Enter...")
cp.mode(a.mode, catch=a.catch if swinging else None)
if swinging:
    print("Swinging up...")
else:
    print("Lift the pendulum SLOWLY toward upright. The controller takes over within 3 degrees.")
    while not cp.read().get("armed"):
        time.sleep(0.01)
    print("ARMED: let go gently.")
rows = cp.record(a.seconds)
cp.mode("idle")
cp.shadow(False)
if a.mode == "nn" or a.shadow:
    print(f"network run time on the ESP32: {cp.status().get('nn_us', '?')} us per step")
stamp = time.strftime("%Y%m%d_%H%M%S")
path = f"logs/{a.mode}_real_{stamp}.csv"
import os
os.makedirs("logs", exist_ok=True)
save_csv(rows, path)

# ---- how did it do? (only the rows while it was balancing)
if swinging:
    caught = [r for r in rows if r.get("arm")]
    print(f"caught after {caught[0]['t'] - rows[0]['t']:.1f} s" if caught else
          "never reached the catch angle")
bal = [r for r in rows if r.get("arm") and r.get("m") == (a.catch if swinging else a.mode)]
if not bal:
    raise SystemExit("no balancing rows recorded")
th = np.degrees([r["th"] for r in bal])
x = np.array([r["x"] for r in bal]) * 1000
acc = np.array([r.get("a", 0) for r in bal])
dur = bal[-1]["t"] - bal[0]["t"]
fell = not rows[-1].get("arm")          # the controller let go before the end
print(f"balanced for {dur:.1f} s{'  (then FELL or hit the rail)' if fell else ''}")
print(f"RMS lean {np.sqrt(np.mean(th ** 2)):.2f} deg   largest {np.max(np.abs(th)):.2f} deg")
print(f"cart: mean {np.mean(x):+.1f} mm   largest |x| {np.max(np.abs(x)):.1f} mm")
print(f"RMS acceleration command {np.sqrt(np.mean(acc ** 2)):.2f} m/s^2")
