"""
train_residual.py: TD3 for the residual network, first in the simulation, then on
real cart-pole data in short rounds (sim-to-real write-up, step 2). Instructor tool.

    # once: warm the critic up in the simulation, residual reset to zero
    python train_residual.py init --base ../trained_friction_v3/policy_weights.npz --dir runs/v3res

    # each round: logs from cart_residual.py collect -> train -> new residual.json
    python train_residual.py round --dir runs/v3res logs/res_r1_*.csv

    # how base + residual does in the simulation (sway, jitter, kicks)
    python train_residual.py eval --dir runs/v3res

Run it from cartpole_sim/instructor/residual_rl/. Everything for one run lives in
--dir: the networks and optimizers (state.pt), the replay data (sim.npz, real.npz),
which logs were used, and the residual to upload (residual.json, plus round_N.json).

Training mixes simulated and real transitions in every batch. The real share starts
at --real-frac (default 0.5) and grows by 0.1 each round to 0.9: the simulation
keeps the critic sane while real data is still scarce. The actor is trained as in
TD3+BC: it follows the critic, but is held near the actions in the data (--alpha),
so each round moves the residual only a little past what was tried on the cart.
"""
import argparse
import glob
import json
import os
import time

import numpy as np
import torch
import torch.nn as nn

import res_common as C
from res_logs import transitions
from res_sim import ResSimCart

torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", os.cpu_count() or 1)))
GAMMA, TAU = 0.99, 0.005
POLICY_NOISE, NOISE_CLIP, POLICY_DELAY = 0.2, 0.5, 2
EXPLORE = 0.25            # exploration noise in residual units (x RES_A_MAX = 0.5 m/s^2)


class Actor(nn.Module):
    """The residual: same shape and arithmetic as res_run() in residual.h."""

    def __init__(self, scale):
        super().__init__()
        n = len(scale)
        self.register_buffer("scale", torch.tensor(scale, dtype=torch.float32))
        self.l1, self.l2, self.l3 = nn.Linear(n, C.RES_H), nn.Linear(C.RES_H, C.RES_H), nn.Linear(C.RES_H, 1)
        self.zero_output()

    def zero_output(self):
        """Last layer to zero: the residual outputs exactly 0, so base + residual = base."""
        with torch.no_grad():
            self.l3.weight.zero_(); self.l3.bias.zero_()

    def forward(self, raw):
        h = torch.tanh(self.l1(raw * self.scale))
        h = torch.tanh(self.l2(h))
        return torch.tanh(self.l3(h))

    def flat(self):
        """The weights in residual.h's order: W1, b1, W2, b2, W3, b3."""
        parts = [self.l1.weight, self.l1.bias, self.l2.weight, self.l2.bias,
                 self.l3.weight.view(-1), self.l3.bias]
        return np.concatenate([p.detach().cpu().numpy().ravel() for p in parts]).astype(np.float32)


class Critic(nn.Module):
    def __init__(self, scale):
        super().__init__()
        n = len(scale)
        self.register_buffer("scale", torch.tensor(scale, dtype=torch.float32))
        self.q = nn.ModuleList([nn.Sequential(nn.Linear(n + 1, 64), nn.ReLU(), nn.Linear(64, 64),
                                              nn.ReLU(), nn.Linear(64, 1)) for _ in range(2)])

    def forward(self, raw, a):
        x = torch.cat([raw * self.scale, a], 1)
        return self.q[0](x), self.q[1](x)


class Buffer:
    KEYS = ("obs", "act", "rew", "next", "done")

    def __init__(self, path):
        self.path = path
        self.d = dict(np.load(path)) if os.path.exists(path) else {}

    def __len__(self):
        return len(self.d.get("act", []))

    def add(self, tr):
        for k in self.KEYS:
            v = np.asarray(tr[k], np.float32)
            self.d[k] = np.concatenate([self.d[k], v]) if k in self.d else v

    def save(self):
        np.savez_compressed(self.path, **self.d)

    def sample(self, n, rng):
        i = rng.integers(0, len(self), n)
        return [torch.tensor(self.d[k][i]).view(n, -1) if k != "obs" and k != "next"
                else torch.tensor(self.d[k][i]) for k in self.KEYS]


class TD3:
    def __init__(self, scale, lr_actor=1e-4, lr_critic=3e-4, gamma=GAMMA):
        self.gamma = gamma
        self.actor, self.actor_t = Actor(scale), Actor(scale)
        self.critic, self.critic_t = Critic(scale), Critic(scale)
        self.actor_t.load_state_dict(self.actor.state_dict())
        self.critic_t.load_state_dict(self.critic.state_dict())
        self.opt_a = torch.optim.Adam(self.actor.parameters(), lr=lr_actor)
        self.opt_c = torch.optim.Adam(self.critic.parameters(), lr=lr_critic)
        self.it = 0

    def act(self, raw):
        with torch.no_grad():
            return float(self.actor(torch.tensor(raw, dtype=torch.float32)[None])[0, 0])

    def update(self, batch, res_penalty, train_actor=True):
        o, a, r, o2, d = batch
        with torch.no_grad():
            noise = (torch.randn_like(a) * POLICY_NOISE).clamp(-NOISE_CLIP, NOISE_CLIP)
            a2 = (self.actor_t(o2) + noise).clamp(-1, 1)
            q1t, q2t = self.critic_t(o2, a2)
            y = r + self.gamma * (1 - d) * torch.min(q1t, q2t)
        q1, q2 = self.critic(o, a)
        lc = ((q1 - y) ** 2).mean() + ((q2 - y) ** 2).mean()
        self.opt_c.zero_grad(); lc.backward(); self.opt_c.step()
        self.it += 1
        if train_actor and self.it % POLICY_DELAY == 0:
            # TD3+BC (Fujimoto and Gu 2021): follow the critic, but stay near the actions
            # in the data, with Q normalized so alpha means the same at any reward scale.
            # Without it the actor chases the critic's errors off the data and the cart falls.
            pa = self.actor(o)
            q = self.critic(o, pa)[0]
            la = -res_penalty * q.mean() / q.abs().mean().detach() + ((pa - a) ** 2).mean()
            self.opt_a.zero_grad(); la.backward(); self.opt_a.step()
            for net, tgt in ((self.actor, self.actor_t), (self.critic, self.critic_t)):
                with torch.no_grad():
                    for p, pt in zip(net.parameters(), tgt.parameters()):
                        pt.mul_(1 - TAU).add_(TAU * p)
        return float(lc.detach())

    def state(self):
        return {k: getattr(self, k).state_dict() for k in
                ("actor", "actor_t", "critic", "critic_t", "opt_a", "opt_c")} | {"it": self.it}

    def load(self, st):
        for k in ("actor", "actor_t", "critic", "critic_t", "opt_a", "opt_c"):
            getattr(self, k).load_state_dict(st[k])
        self.it = st["it"]


# ------------------------------------------------------------------ helpers
def mixed_batch(sim, real, n, real_frac, rng):
    nr = int(round(n * real_frac)) if len(real) else 0
    parts = []
    if nr:
        parts.append(real.sample(nr, rng))
    if n - nr:
        parts.append(sim.sample(n - nr, rng))
    return [torch.cat([p[k] for p in parts]) for k in range(5)]


def export(td3, run_dir, meta, name):
    flat = td3.actor.flat()
    doc = dict(meta, res_id=C.res_id(flat), res_h=C.RES_H, res_a_max=C.RES_A_MAX,
               n_obs=int(len(td3.actor.scale)), weights=[float(v) for v in flat])
    for fn in (name, "residual.json"):
        with open(os.path.join(run_dir, fn), "w") as f:
            json.dump(doc, f)
    return doc


def save_all(run_dir, td3, meta, sim, real):
    torch.save({"td3": td3.state(), "meta": meta}, os.path.join(run_dir, "state.pt"))
    with open(os.path.join(run_dir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=1)
    sim.save(); real.save()


def load_all(run_dir):
    st = torch.load(os.path.join(run_dir, "state.pt"), weights_only=False)
    meta = st["meta"]
    C.W_CENTER = meta.get("w_center", C.W_CENTER)    # the reward the run was started with
    base = C.Base(meta["base"])
    td3 = TD3(base.scale, gamma=meta.get("gamma", GAMMA))
    td3.load(st["td3"])
    sim = Buffer(os.path.join(run_dir, "sim.npz"))
    real = Buffer(os.path.join(run_dir, "real.npz"))
    return td3, meta, base, sim, real


def collect_sim(env, td3, steps, buf, explore, rng, train=None):
    o, ep_ret, rets = env.reset(), 0.0, []
    tr = {k: [] for k in Buffer.KEYS}
    for k in range(steps):
        r = float(np.clip(td3.act(o) + rng.normal(0, explore), -1, 1))
        o2, rew, fell, _ = env.step(r)
        for key, v in zip(Buffer.KEYS, (o, r, rew, o2, float(fell))):
            tr[key].append(v)
        ep_ret += rew
        o = o2
        if fell or env.steps >= 2000:          # 10 s episodes
            rets.append(ep_ret); ep_ret = 0.0
            o = env.reset()
        if train and len(tr["act"]) >= 1000:
            buf.add(tr); tr = {k: [] for k in Buffer.KEYS}
            train()
    if tr["act"]:
        buf.add(tr)
    return rets


def evaluate(base, flat, episodes=6, seconds=20, friction=None):
    """Base + residual in the simulation: sway, 5-20 Hz jitter, falls, residual size."""
    sw, jit, falls, rsz = [], [], 0, []
    for ep in range(episodes):
        env = ResSimCart(base, seed=1000 + ep, randomize=True, kicks=False)
        o = env.reset(); xs, acc = [], []
        if friction:
            env.cp.model.dof_frictionloss[env.pend] = friction
        for k in range(int(seconds / C.DT)):
            r = C.res_forward(flat, o, base.scale) if flat is not None else 0.0
            o, rew, fell, row = env.step(r)
            xs.append(row["x"]); acc.append(row["a_cmd"]); rsz.append(r)
            if fell:
                falls += 1; break
        if len(xs) > 1200:
            x = np.array(xs[1200:]); sw.append(1000 * x.std())
            A = np.fft.rfft(np.array(acc[1200:]) - np.mean(acc[1200:]))
            f = np.fft.rfftfreq(len(x), C.DT)
            jit.append(np.sqrt(2 * np.sum(np.abs(A[(f >= 5) & (f < 20)]) ** 2)) / len(x))
    kicked = 0
    for ep in range(10):                       # kicks: 10 episodes of 10 s
        env = ResSimCart(base, seed=2000 + ep, randomize=True, kicks=True)
        o = env.reset(); ok = True
        for k in range(2000):
            r = C.res_forward(flat, o, base.scale) if flat is not None else 0.0
            o, rew, fell, _ = env.step(r)
            if fell:
                ok = False; break
        kicked += ok
    return {"sway_mm": float(np.mean(sw)) if sw else float("nan"),
            "jitter": float(np.mean(jit)) if jit else float("nan"),
            "falls_quiet": falls, "kick_episodes_ok": f"{kicked}/10",
            "res_rms_ms2": float(np.sqrt(np.mean(np.square(rsz))) * C.RES_A_MAX)}


# ------------------------------------------------------------------ commands
def cmd_init(a):
    os.makedirs(a.dir, exist_ok=True)
    if os.path.exists(os.path.join(a.dir, "state.pt")) and not a.force:
        raise SystemExit(f"{a.dir} already has a run (state.pt). --force to start over.")
    C.W_CENTER = a.w_center
    base = C.Base(a.base)
    td3 = TD3(base.scale, gamma=a.gamma)
    sim = Buffer(os.path.join(a.dir, "sim.npz")); sim.d = {}
    real = Buffer(os.path.join(a.dir, "real.npz")); real.d = {}
    rng = np.random.default_rng(a.seed)
    torch.manual_seed(a.seed)
    env = ResSimCart(base, seed=a.seed)
    print(f"base network {base.nn_id} ({base.n_obs} inputs); warming up in the simulation, "
          f"{a.sim_steps} steps ...")
    t0 = time.time()

    def train():
        for _ in range(1000 if len(sim) >= 5000 else 0):
            td3.update(mixed_batch(sim, real, 256, 0.0, rng), a.res_penalty)
    rets = collect_sim(env, td3, a.sim_steps, sim, EXPLORE, rng, train=train)
    print(f"  {len(sim)} transitions, {len(rets)} episodes, last 10 returns "
          f"{np.mean(rets[-10:]):.0f}, {time.time() - t0:.0f} s")
    if not a.keep_actor:
        td3.actor.zero_output(); td3.actor_t.zero_output()
        print("  residual reset to zero: round 1 on the cart runs the base network exactly")
    meta = {"base": os.path.abspath(a.base), "nn_id": base.nn_id, "round": 0,
            "logs": [], "res_penalty": a.res_penalty, "real_frac": a.real_frac,
            "w_center": a.w_center, "gamma": a.gamma}
    doc = export(td3, a.dir, meta, "round_0.json")
    save_all(a.dir, td3, meta, sim, real)
    print(f"saved {a.dir}/residual.json (res_id {doc['res_id']:08x}). Next: upload it and collect.")


def cmd_round(a):
    td3, meta, base, sim, real = load_all(a.dir)
    rng = np.random.default_rng(a.seed + meta["round"])
    paths = [p for g in a.logs for p in sorted(glob.glob(g))]
    new = [p for p in paths if os.path.abspath(p) not in meta["logs"]]
    if not new:
        raise SystemExit("no new logs (each log is used once; they stay in real.npz)")
    falls = 0
    for p in new:
        tr, st = transitions(p, base.n_obs, a.x_soft_limit)
        if st["steps"] == 0:
            print(f"  {p}: no usable rows (nn mode, armed, with the residual on?)"); continue
        real.add(tr); meta["logs"].append(os.path.abspath(p)); falls += st["falls"]
        print(f"  {os.path.basename(p)}: {st['steps']} steps, {st['episodes']} runs, "
              f"{st['falls']} falls, mean reward {tr['rew'].mean():.3f}")
    meta["round"] += 1
    frac = min(0.9, meta["real_frac"] + 0.1 * (meta["round"] - 1)) if a.real_frac is None else a.real_frac
    print(f"round {meta['round']}: {len(real)} real + {len(sim)} sim transitions, real share {frac:.1f}, "
          f"{a.updates} updates ...")
    t0, lc = time.time(), []
    for k in range(a.updates):
        lc.append(td3.update(mixed_batch(sim, real, 256, frac, rng), meta["res_penalty"],
                             train_actor=k >= a.critic_first))
    print(f"  critic loss {np.mean(lc[-200:]):.3f}, {time.time() - t0:.0f} s")
    doc = export(td3, a.dir, meta, f"round_{meta['round']}.json")
    save_all(a.dir, td3, meta, sim, real)
    o = real.d["obs"][rng.integers(0, len(real), min(len(real), 2000))]
    rs = np.array([C.res_forward(doc["weights"], x, base.scale) for x in o])
    print(f"saved {a.dir}/residual.json (res_id {doc['res_id']:08x}); on the real states the "
          f"residual is {np.sqrt(np.mean(rs ** 2)) * C.RES_A_MAX:.2f} m/s^2 RMS, "
          f"largest {np.max(np.abs(rs)) * C.RES_A_MAX:.2f}")
    if a.eval:
        print("  simulation check:", evaluate(base, doc["weights"]))


def cmd_eval(a):
    td3, meta, base, sim, real = load_all(a.dir)
    with open(os.path.join(a.dir, a.weights or "residual.json")) as f:
        doc = json.load(f)
    print("base only:      ", evaluate(base, None, friction=a.friction))
    print("base + residual:", evaluate(base, doc["weights"], friction=a.friction))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("init", help="new run: warm up in the simulation")
    p.add_argument("--base", required=True, help="the balancing network's policy_weights.npz")
    p.add_argument("--dir", required=True)
    p.add_argument("--sim-steps", type=int, default=100_000)
    p.add_argument("--alpha", dest="res_penalty", type=float, default=10.0,
                   help="TD3+BC alpha: how far the residual may follow the critic away from "
                        "the actions in the data (default 10; 2.5 barely moved, 30 went unstable)")
    p.add_argument("--w-center", type=float, default=1.0,
                   help=f"reward weight on (x / 0.1 m)^2 (default 1.0; v3 trained with {C.W_CENTER}). "
                        "Higher makes slow sway cost more")
    p.add_argument("--real-frac", type=float, default=0.5, help="real share of each batch in round 1")
    p.add_argument("--gamma", type=float, default=GAMMA,
                   help=f"discount (default {GAMMA}: a {0.005 / (1 - GAMMA):.1f} s horizon). The slow "
                        "sway takes 1.5-2.5 s a cycle, longer than that; 0.997 was no better in the "
                        "simulated test)")
    p.add_argument("--keep-actor", action="store_true", help="keep the sim-trained residual (default: zero)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--force", action="store_true")
    p = sub.add_parser("round", help="add real logs, train, export")
    p.add_argument("--dir", required=True)
    p.add_argument("logs", nargs="+")
    p.add_argument("--updates", type=int, default=5000)
    p.add_argument("--critic-first", type=int, default=1000,
                   help="updates of the critic alone before the actor moves (default 1000)")
    p.add_argument("--real-frac", type=float, default=None, help="override the real share")
    p.add_argument("--x-soft-limit", type=float, default=0.135)
    p.add_argument("--eval", action="store_true", help="also check base + residual in the simulation")
    p.add_argument("--seed", type=int, default=0)
    p = sub.add_parser("eval", help="base vs base + residual in the simulation")
    p.add_argument("--dir", required=True)
    p.add_argument("--weights", help="a round_N.json in --dir (default residual.json)")
    p.add_argument("--friction", type=float, help="fixed pivot friction for the quiet runs")
    a = ap.parse_args()
    {"init": cmd_init, "round": cmd_round, "eval": cmd_eval}[a.cmd](a)


if __name__ == "__main__":
    main()
