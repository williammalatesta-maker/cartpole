"""
cart_residual.py: send a residual to the cart-pole and collect training runs with it
(firmware 1.4.1 or later, residual.h). Instructor tool.

    python cart_residual.py upload  --port COM5 --weights runs/v3res/residual.json
    python cart_residual.py collect --port COM5 --weights runs/v3res/residual.json --seconds 60
    python cart_residual.py collect --sim --weights runs/v3res/residual.json --seconds 60
    python cart_residual.py score   --port COM5 --weights runs/v3res/residual.json
    python cart_residual.py off     --port COM5          (residual off, noise 0)

score: uploads the residual, turns it on WITHOUT noise, and runs compare_controllers.py's
nn test (quiet hold, then the kick ladder) in the same connection, so the weights cannot
be lost to a board reset in between. Saves logs/compare_nn_real_res_<time>.csv and .json;
compare with v3 alone: python compare_controllers.py --report <v3 json> <this json>.
--weights none scores v3 alone (residual off) the same way.

collect: uploads the residual, turns it on with exploration noise (--noise, m/s^2),
switches to nn mode and waits for you to lift the pendulum to upright (it arms
within 3 deg). Then it records --seconds at 200 Hz, with a kick of 2-5 m/s^2 every
3-6 s, so the data covers recoveries as well as quiet holding. If it falls, lift it
again: every armed stretch is a separate run in the same log. Catch it before it
hits the stops. Saves logs/res_<time>.csv for train_residual.py round.

--sim runs the same thing on res_sim.py instead of the cart (to test the loop).
"""
import argparse
import csv
import json
import os
import time

import numpy as np

import res_common as C

COLUMNS = ["t", "x", "v", "theta", "omega", "v_cmd", "a_cmd", "nn", "r", "mode",
           "armed", "n", "kick", "ix"]
KEYS = {"t": "t", "x": "x", "v": "v", "theta": "th", "omega": "w", "v_cmd": "vc",
        "a_cmd": "a", "nn": "nn", "r": "r", "mode": "m", "armed": "arm", "n": "n",
        "kick": "k", "ix": "ix"}
CHUNK = 12            # weights per res_w line (the firmware reads lines of up to 255 chars)


def load_weights(path):
    with open(path) as f:
        doc = json.load(f)
    return doc, np.asarray(doc["weights"], np.float32)


def upload(cp, doc, flat):
    st = cp.status()
    ver = tuple(int(p) for p in str(st.get("version", "0")).split(".")[:2] if p.isdigit())
    if ver < (1, 4) or str(st.get("version")) == "1.4.0":
        raise SystemExit(f"firmware {st.get('version')} cannot take this upload: flash 1.4.1 or later")
    if st.get("nn_id") != doc.get("nn_id"):
        raise SystemExit(f"the board's network is {st.get('nn_id')}, but this residual was "
                         f"trained on {doc.get('nn_id')}: flash the right nn_policy.h first")
    cp.send(cmd="res", on=0, noise=0, clear=1)
    r = cp._wait_reply("res")
    if r.get("count") != len(flat):
        raise SystemExit(f"the firmware expects {r.get('count')} weights, this file has {len(flat)} "
                         "(RES_H or the network's input count differ)")
    for o in range(0, len(flat), CHUNK):
        cp.send(cmd="res_w", o=o, u=[int(b) for b in flat[o:o + CHUNK].view(np.uint32)])
        cp._wait_reply("ok")
    cp.send(cmd="res")
    r = cp._wait_reply("res")
    want = C.res_id(flat)
    if r.get("res_id") != want:
        raise SystemExit(f"upload check failed: board res_id {r.get('res_id'):08x}, file {want:08x}")
    print(f"residual uploaded: res_id {want:08x}, {len(flat)} weights, off")


def save(rows, path):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    t0 = rows[0]["t"] if rows else 0.0
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            out = []
            for c in COLUMNS:
                v = r.get(KEYS[c], "")
                out.append(round(v - t0, 5) if c == "t" else v)
            w.writerow(out)
    print(f"saved {len(rows)} rows to {path}")


def collect_real(a, doc, flat):
    from real_cartpole import RealCartPole
    cp = RealCartPole(a.port)
    upload(cp, doc, flat)
    cp.ensure_homed()
    cp.stream(200)
    cp.send(cmd="res", on=1, noise=a.noise); cp._wait_reply("res")
    cp.mode("nn")
    print(f"nn + residual, noise {a.noise} m/s^2. Lift the pendulum to upright; recording "
          f"{a.seconds:.0f} s once it arms. Keep a hand ready.")
    while not cp.read().get("armed"):
        time.sleep(0.02)
    rng = np.random.default_rng()
    nxt = {"t": rng.uniform(3, 6)}

    def every(t):
        if t >= nxt["t"]:
            if cp.read().get("armed"):
                cp.kick(rng.choice([-1, 1]) * rng.uniform(2, 5), 50)
            nxt["t"] = t + rng.uniform(3, 6)
    rows = cp.record(a.seconds, every=every)
    cp.send(cmd="res", on=0, noise=0); cp._wait_reply("res")
    cp.mode("idle")
    cp.close()
    return rows


def collect_sim(a, doc, flat):
    """The same log from res_sim.py: firmware arithmetic, a fall ends a run, then the
    'person' lifts it again after a second."""
    from res_sim import ResSimCart
    base = C.Base(doc.get("base_path") or doc["base"])
    env = ResSimCart(base, seed=a.seed, randomize=True, kicks=True)
    if a.true_friction:                        # a "real" cart the model gets wrong (tests)
        import res_sim
        res_sim.FRICTION = (a.true_friction, a.true_friction)
    rng = np.random.default_rng(a.seed)
    o, rows, n, t = env.reset(), [], 0, 0.0
    while t < a.seconds:
        r = C.res_forward(flat, o, base.scale) + rng.normal(0, a.noise / C.RES_A_MAX)
        r = float(np.clip(r, -1, 1))
        o, rew, fell, row = env.step(r)
        rows.append({"t": t, "x": row["x"], "v": row["v"], "th": row["theta"], "w": row["omega"],
                     "vc": row["v_cmd"], "a": row["a_cmd"], "nn": row["nn"], "r": r, "m": "nn",
                     "arm": True, "n": n, "k": row["kick"] or "", "ix": row["ix"]})
        n += 1; t += C.DT
        if fell:                               # the fault row, then a pause, then re-arm
            s = env.s
            rows.append({"t": t, "x": s["x"], "v": s["v"], "th": s["theta"] + env.zero,
                         "w": s["omega"], "vc": 0.0, "a": 0.0, "m": "idle", "arm": False, "n": n})
            n += 200; t += 1.0
            o = env.reset()
    return rows


def score(a, doc, flat):
    import compare_controllers as cc
    from real_cartpole import RealCartPole, save_csv as save_real
    cp = RealCartPole(a.port)
    if doc is None:
        cp.send(cmd="res", on=0, noise=0); cp._wait_reply("res")
        tag = "v3"
        print("residual OFF: scoring the base network alone")
    else:
        upload(cp, doc, flat)
        cp.send(cmd="res", on=1, noise=0)
        r = cp._wait_reply("res")
        tag = f"res{r['res_id']:08x}"
        print(f"residual ON, no noise (res_id {r['res_id']:08x})")
    cp.ensure_homed()
    cp.stream(200)
    rows = cc.run_real(cp, "nn")
    cp.send(cmd="res", on=0, noise=0); cp._wait_reply("res")
    cp.close()
    stamp = time.strftime("%Y%m%d_%H%M%S")
    save_real(rows, f"logs/compare_nn_real_{tag}_{stamp}.csv")
    res = cc.analyze(rows, "nn")
    res["label"] = f"nn {tag}"
    cc.print_table([res], f"real: nn with {tag}")
    path = f"logs/compare_real_{tag}_{stamp}.json"
    slim = {k: v for k, v in res.items() if k not in ("t", "th", "label")}
    with open(path, "w") as f:
        json.dump({"where": "real", "stamp": stamp, "gains": {}, "results": [slim]}, f, indent=1)
    print(f"saved {path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("what", choices=["upload", "collect", "score", "off"])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--port", help="COM5, /dev/ttyUSB0, ... ('auto' finds it)")
    g.add_argument("--sim", action="store_true", help="collect on res_sim.py instead")
    ap.add_argument("--weights", help="residual.json from train_residual.py")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--noise", type=float, default=0.5, help="exploration noise, m/s^2 std (default 0.5)")
    ap.add_argument("--out", help="log path (default logs/res_<time>.csv)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--true-friction", type=float, help="--sim only: pivot friction of the "
                    "pretend real cart, to test that rounds correct a model error")
    a = ap.parse_args()
    port = None if a.port == "auto" else a.port
    if a.what == "off":
        from real_cartpole import RealCartPole
        cp = RealCartPole(port)
        cp.send(cmd="res", on=0, noise=0)
        print(cp._wait_reply("res"))
        return
    if not a.weights:
        raise SystemExit("--weights residual.json is needed (score: or --weights none)")
    if a.what == "score":
        a.port = port
        if a.weights == "none":
            return score(a, None, None)
        return score(a, *load_weights(a.weights))
    doc, flat = load_weights(a.weights)
    if a.what == "upload":
        from real_cartpole import RealCartPole
        upload(RealCartPole(port), doc, flat)
        return
    a.port = port
    rows = collect_sim(a, doc, flat) if a.sim else collect_real(a, doc, flat)
    out = a.out or time.strftime("logs/res_%Y%m%d_%H%M%S.csv")
    save(rows, out)


if __name__ == "__main__":
    main()
