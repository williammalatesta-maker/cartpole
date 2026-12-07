"""
res_logs.py: real (or --sim) logs of nn mode with the residual on, turned into
training transitions (obs, action, reward, next_obs, done), the same way res_sim.py
makes them in the simulation.

A log row is one control step: the inputs the networks saw, the residual's action r
(noise included) and the applied a_cmd. So for consecutive armed nn rows i, i+1:
    obs      = [x, v, theta, omega, a_prev, (ix)]   at row i, a_prev = a_cmd[i-1] / A_MAX
    action   = r[i]
    reward   = reward(row i+1, a_cmd[i] / A_MAX, a_prev)
    next_obs = the inputs at row i+1
A run that ends in a fall (the row after the last armed one is past FALL_ANGLE or the
soft limit) ends with FALL_REWARD and done. A run stopped by the clock has no last
transition (nothing says what came next).
"""
import csv

import numpy as np

import res_common as C


def _f(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _armed(v):
    return str(v).strip().lower() in ("true", "1", "1.0")


def load_rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def transitions(path, n_obs, x_soft_limit=0.135):
    rows = load_rows(path)
    out = {"obs": [], "act": [], "rew": [], "next": [], "done": []}
    stats = {"episodes": 0, "falls": 0, "steps": 0, "skipped": 0}

    def good(i):
        r = rows[i]
        return (r.get("mode") == "nn" and _armed(r.get("armed")) and
                _f(r.get("r")) is not None and _f(r.get("a_cmd")) is not None)

    def consecutive(i, j):
        ni, nj = _f(rows[i].get("n")), _f(rows[j].get("n"))
        return ni is not None and nj is not None and nj - ni == 1

    def obs(i, a_prev):
        r = rows[i]
        return C.obs_raw(_f(r["x"]), _f(r["v"]), _f(r["theta"]), _f(r["omega"]), a_prev,
                         _f(r.get("ix"), 0.0), n_obs)

    a_prev = 0.0
    for i in range(len(rows)):
        if not good(i):
            continue
        if i == 0 or not (good(i - 1) and consecutive(i - 1, i)):
            a_prev = 0.0                         # the firmware zeroes it at arming
            stats["episodes"] += 1
        a = _f(rows[i]["a_cmd"]) / C.A_MAX
        o = obs(i, a_prev)
        if i + 1 < len(rows) and consecutive(i, i + 1):
            nxt = rows[i + 1]
            x1, th1 = _f(nxt["x"]), _f(nxt["theta"])
            if good(i + 1):
                out["obs"].append(o); out["act"].append(_f(rows[i]["r"]))
                out["rew"].append(C.reward(x1, _f(nxt["v"]), th1, a, a_prev))
                out["next"].append(obs(i + 1, a)); out["done"].append(0.0)
            elif abs(th1) > C.FALL_ANGLE or abs(x1) > x_soft_limit:
                out["obs"].append(o); out["act"].append(_f(rows[i]["r"]))
                out["rew"].append(C.FALL_REWARD)
                out["next"].append(o); out["done"].append(1.0)
                stats["falls"] += 1
        else:
            stats["skipped"] += 1
        a_prev = a
    stats["steps"] = len(out["act"])
    arr = {k: np.array(v, np.float32) for k, v in out.items()}
    return arr, stats
