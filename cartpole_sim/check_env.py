"""
check_env.py: check your _get_obs() and _reward() BEFORE training
(cartpole_rl_troubleshooting.pdf, and section 12.10 of the RL guide).

    python check_env.py

Most failed trainings are not PPO's fault: an observation with the wrong sign
or in the wrong order, or a reward that pays more for falling than for
balancing. Training cannot fix those, and halving the learning rate will
not help. This script finds them in a few seconds:

  1. Observations: does each number move the right way, in the right slot,
     and roughly in -1..1?
  2. Reward, step by step: what does one step score upright, leaning,
     off center, pushing hard, chattering?
  3. Reward, whole episodes: does a good controller (a PID, built in here)
     earn far more than doing nothing or pushing at random?
     If not, PPO will happily learn to do nothing.
"""
import math
import numpy as np
from cartpole import X_SOFT_LIMIT
import cartpole_env as ce

OK, BAD, WARN = "ok  ", "FIX ", "look"
problems = 0


def say(flag, text):
    global problems
    if flag == BAD:
        problems += 1
    print(f"  [{flag}] {text}")


env = ce.CartPoleBalanceEnv(randomize=False)
env.reset(seed=0)
env.theta_offset, env.a_prev = 0.0, 0.0
names = getattr(ce, "OBS_NAMES", ["x", "v", "theta", "omega", "a_prev"])


def state(x=0.0, v=0.0, theta=0.0, omega=0.0):
    return {"t": 0.0, "x": x, "v": v, "theta": theta, "omega": omega}


# ------------------------------------------------------------ 1. observations
print("\n1. Observations (_get_obs)")
try:
    base = np.asarray(env._get_obs(state()), dtype=float)
except Exception as e:
    raise SystemExit(f"  [FIX ] _get_obs() crashed: {e!r}")
if base.shape != (len(names),):
    say(BAD, f"it returns {base.shape} numbers; it should return {len(names)}: {', '.join(names)}")
elif not np.all(np.isfinite(base)):
    say(BAD, "it returns NaN or infinity")
elif np.any(np.abs(base) > 1e-6):
    say(BAD, f"upright, centered and still should give all zeros; it gives {np.round(base, 3)}")
else:
    say(OK, "upright, centered and still gives all zeros")

tests = [("x", state(x=0.05), "cart 50 mm right of center"),
         ("v", state(v=0.3), "cart moving right at 0.3 m/s"),
         ("theta", state(theta=0.1), "pendulum leaning right 0.1 rad"),
         ("omega", state(omega=2.0), "pendulum falling right at 2 rad/s")]
if base.shape == (len(names),):
    for i, (name, s, words) in enumerate(tests):
        o = np.asarray(env._get_obs(s), dtype=float) - base
        moved = [j for j in range(5) if abs(o[j]) > 1e-6]
        if moved != [i]:
            where = ", ".join(f"slot {j} ({names[j]})" for j in moved) or "nothing"
            say(BAD, f"{words}: should change slot {i} ({name}) only; it changed {where}")
        elif o[i] < 0:
            say(BAD, f"{words}: slot {i} ({name}) went NEGATIVE: wrong sign")
        elif not 0.1 <= o[i] <= 3.0:
            say(WARN, f"{words}: slot {i} ({name}) = {o[i]:.3f}; aim for roughly 0.2 to 1 "
                      "(check OBS_SCALE)")
        else:
            say(OK, f"{words}: slot {i} ({name}) = {o[i]:+.2f}")
    env.a_prev = 0.5
    o = np.asarray(env._get_obs(state()), dtype=float) - base
    env.a_prev = 0.0
    if not (abs(o[4] - 0.5 * ce.OBS_SCALE[4]) < 1e-6 and np.all(np.abs(o[:4]) < 1e-6)):
        say(BAD, "previous action 0.5: should appear in slot 4 (a_prev) only, as self.a_prev")
    else:
        say(OK, "previous action appears in slot 4 (a_prev)")
    env.theta_offset = 0.01
    o = np.asarray(env._get_obs(state()), dtype=float) - base
    env.theta_offset = 0.0
    if abs(o[2]) < 1e-6:
        say(BAD, "self.theta_offset is not added to theta (section 12.7)")
    else:
        say(OK, "self.theta_offset is added to theta")
    # The firmware, nn_balance.py, fake_cartpole.py and the export all build the
    # observation as [x, v, theta, omega, a_prev] * OBS_SCALE. Yours must be the same,
    # number for number, or a network that trains well fails everywhere else.
    rng = np.random.default_rng(1)
    worst = 0.0
    for _ in range(200):
        st = state(*rng.uniform([-0.09, -0.6, -0.4, -4], [0.09, 0.6, 0.4, 4]))
        env.a_prev = float(rng.uniform(-1, 1))
        mine = np.asarray(env._get_obs(st), dtype=float)
        fw = [st["x"], st["v"], st["theta"], st["omega"], env.a_prev]
        if len(ce.OBS_SCALE) > 5:                 # INTEGRAL_INPUT: int_x as the 6th input
            fw.append(getattr(env, "int_x", 0.0))
        fw = np.array(fw) * ce.OBS_SCALE
        worst = max(worst, float(np.max(np.abs(mine - fw))))
    env.a_prev = 0.0
    if worst > 1e-4:
        say(BAD, f"_get_obs() differs from what the firmware feeds the network (by up to "
                 f"{worst:.3f}): it must be exactly [x, v, theta + theta_offset, omega, a_prev] "
                 "times OBS_SCALE. Change OBS_SCALE if you want other scales, not _get_obs().")
    else:
        say(OK, "matches the observation the firmware builds, number for number")

# ------------------------------------------------------------ 2. reward per step
print("\n2. Reward for one step (_reward)")
rows = [("upright, centered, still", state(), 0.0, 0.0),
        ("leaning 0.05 rad (3 deg)", state(theta=0.05), 0.0, 0.0),
        ("leaning 0.2 rad (11 deg)", state(theta=0.2), 0.0, 0.0),
        ("30 mm off center", state(x=0.03), 0.0, 0.0),
        ("90 mm off center", state(x=0.09), 0.0, 0.0),
        ("steady action 0.3", state(), 0.3, 0.3),
        ("action jumps 0 -> 1", state(), 1.0, 0.0),
        ("the section 12.6 exercise", state(theta=0.05, x=0.03), 0.1, 0.1)]
r = {}
for name, s, a, a_prev in rows:
    env.a_prev = a_prev
    try:
        r[name] = float(env._reward(s, a))
    except Exception as e:
        raise SystemExit(f"  [FIX ] _reward() crashed: {e!r}")
    print(f"        {name:<28} {r[name]:+7.3f}")
env.a_prev = 0.0
best = r["upright, centered, still"]
if abs(best) < 1e-9 and all(abs(v) < 1e-9 for v in r.values()):
    say(BAD, "every step scores 0: _reward() is still the TODO")
else:
    if best < 0.5:
        say(BAD, f"a perfect step scores {best:+.2f}; it should be the best possible, about +1")
    if r["leaning 0.05 rad (3 deg)"] >= best or r["30 mm off center"] >= best:
        say(BAD, "leaning or being off center scores as well as being perfect: "
                 "a missing term or a wrong sign")
    if r["leaning 0.2 rad (11 deg)"] >= r["leaning 0.05 rad (3 deg)"]:
        say(BAD, "leaning more does not score worse")
    if r["action jumps 0 -> 1"] >= r["steady action 0.3"]:
        say(WARN, "a sudden jump in the action costs nothing: expect chatter")
    if r["the section 12.6 exercise"] <= 0:
        say(BAD, f"a good-but-not-perfect step ({r['the section 12.6 exercise']:+.2f}) scores "
                 "below 0. Then every step costs, falling ENDS the cost, and the network "
                 "learns to fall at once. Keep normal steps comfortably above 0.")
    elif r["the section 12.6 exercise"] < 0.5:
        say(WARN, "a good-but-not-perfect step scores under 0.5: penalties may be too heavy")
    if problems == 0:
        say(OK, "a good step scores near +1, and each fault costs something")

# ------------------------------------------------------------ 3. whole episodes
print("\n3. Whole episodes: does good balancing earn the most?")
G = 9.81
b = env.cp.model.body("pendulum")
m, lcg = b.mass[0], float(np.linalg.norm(b.ipos))
l_e = (b.inertia[0] + m * lcg * lcg) / (m * lcg)
w1 = 1.7 * math.sqrt(G / l_e); w2 = w1 / 6          # section 11.4's design
a1, a2, b1, b2 = 1.4 * w1, 1.8 * w2, w1 ** 2, w2 ** 2
kx, kv = l_e * b1 * b2 / G, l_e * (a1 * b2 + a2 * b1) / G
KP = G + l_e * kx + l_e * (b1 + b2 + a1 * a2)
KD = l_e * kv + l_e * (a1 + a2)


def good(s):                       # the cascade PID of section 11.2, without integrals
    theta_ref = float(np.clip(-(kx * s["x"] + kv * s["v"]) / KP, -0.1, 0.1))
    return (KP * (s["theta"] - theta_ref) + KD * s["omega"]) / ce.A_MAX


def episode(policy, seed):
    env.reset(seed=seed)
    s, total, n = env.cp.state, 0.0, 0
    rng = np.random.default_rng(seed)
    while True:
        a = float(np.clip(policy(s, rng), -1, 1))
        _, rew, fell, trunc, _ = env.step([a])
        s, total, n = env.cp.state, total + rew, n + 1
        if fell or trunc:
            return total, n * env.cp.dt, fell


behaviours = [("a good controller (PID)", lambda s, rng: good(s)),
              ("doing nothing", lambda s, rng: 0.0),
              ("random pushes", lambda s, rng: rng.uniform(-1, 1))]
res = {}
for name, pol in behaviours:
    out = [episode(pol, k) for k in range(5)]
    res[name] = (np.mean([o[0] for o in out]), np.mean([o[1] for o in out]),
                 sum(o[2] for o in out))
    print(f"        {name:<26} return {res[name][0]:+8.1f}   up {res[name][1]:4.2f} s "
          f"of {ce.EPISODE_SECONDS:.0f}   fell {res[name][2]}/5")
g, nothing, rnd = res["a good controller (PID)"][0], res["doing nothing"][0], res["random pushes"][0]
steps = res["a good controller (PID)"][1] / env.cp.dt
gain = (g - max(nothing, rnd)) / steps          # how much more each balanced step earns
if res["a good controller (PID)"][2] > 0:
    say(WARN, "the built-in PID fell, so this test says little: check the model and "
              "the observation signs first")
elif gain <= 0:
    say(BAD, "balancing earns LESS than falling over. PPO maximizes the return, so it will "
             "learn to fall. Make normal steps score above 0 and the fall cost more.")
elif gain < 0.2:
    say(BAD, f"balancing earns only {gain:.2f} more per step than falling: too little to "
             "learn from. A balanced step should score about +1.")
else:
    say(OK, f"balancing earns far more ({g:.0f}, about {g / steps:+.2f} per step) than falling "
            f"({max(nothing, rnd):.0f})")

print("\n" + ("All checks passed: train with  python train_policy.py" if problems == 0 else
              f"{problems} thing(s) to fix before training. Training cannot fix these."))
