"""
read_training.py: turn the training numbers into plain words
(cartpole_rl_troubleshooting.pdf).

    python read_training.py               the latest run in runs/
    python read_training.py runs/ppo_3    a particular run
    python read_training.py --explain     ...and what each number means

Run it during training (in a second terminal) or after. It reads the same
numbers TensorBoard shows, prints them every tenth of the run, and says what
they mean: still learning, done, stuck, collapsing, and what to change.
"""
import glob
import os
import sys
import numpy as np

EXPLAIN = """
What the columns mean
  steps      how many 5 ms steps of experience so far (all eight cart-poles together)
  ep len     training episodes: how long they last, in steps (2000 = the full 10 s).
             Includes the exploration noise, so it lags behind the test.
  avg r      average reward per step in training episodes. With the Step 12 reward,
             about +1 when balancing well. Below 0 means it pays to fall.
  test len   the regular check-up without noise (EvalCallback): the honest measure.
  noise      std: how much randomness PPO adds to the actions. It should fall slowly
             as the network becomes sure of itself.
  critic     explained variance: how well the critic predicts the return, 0 = no idea,
             1 = perfectly. It should climb toward 1. Stuck near 0: the reward is
             noisy or far too big.
  kl, clip   how much each update changed the network. kl above about 0.03, or more
             than 30% of samples clipped, means the updates are too big.
"""


def latest_run():
    runs = sorted(glob.glob("runs/*"), key=os.path.getmtime)
    if not runs:
        raise SystemExit("no runs/ folder yet: start python train_policy.py first")
    return runs[-1]


def scalars(run):
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
    ea = EventAccumulator(run, size_guidance={"scalars": 0})
    ea.Reload()
    out = {}
    for tag in ea.Tags()["scalars"]:
        ev = ea.Scalars(tag)
        out[tag] = (np.array([e.step for e in ev]), np.array([e.value for e in ev]))
    return out


def at(sc, tag, step):
    """The value of tag at (or just before) step, or None."""
    if tag not in sc or len(sc[tag][0]) == 0:
        return None
    s, v = sc[tag]
    i = np.searchsorted(s, step, side="right") - 1
    return float(v[max(i, 0)])


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    run = args[0] if args else latest_run()
    swing = "swing" in os.path.basename(run)
    sc = scalars(run)
    if "rollout/ep_len_mean" not in sc:
        raise SystemExit(f"{run}: no numbers yet, wait a minute")
    steps = sc["rollout/ep_len_mean"][0]
    last = int(steps[-1])
    full_len = 2000                 # 10 s of 5 ms steps, balancing and swing-up alike
    ev_file = os.path.join("models/swing" if swing else "models", "evaluations.npz")
    ev = np.load(ev_file) if os.path.exists(ev_file) else None
    ev_steps = ev["timesteps"] if ev is not None else np.array([])
    ev_len = ev["ep_lengths"].mean(axis=1) if ev is not None else np.array([])

    print(f"\n{run}: {last:,} steps so far ({'swing-up' if swing else 'balancing'}; "
          f"a full episode is {full_len} steps)\n")
    print(f"{'steps':>9} {'ep len':>7} {'avg r':>6} {'test len':>9} {'noise':>6} "
          f"{'critic':>7} {'kl':>6} {'clip':>5}")
    marks = np.unique(np.linspace(steps[0], last, 11).astype(int))
    for m in marks:
        L = at(sc, "rollout/ep_len_mean", m)
        R = at(sc, "rollout/ep_rew_mean", m)
        k = np.searchsorted(ev_steps, m, side="right") - 1
        T = f"{ev_len[k]:9.0f}" if k >= 0 and len(ev_len) else f"{'-':>9}"
        f = lambda tag, fmt: (fmt % at(sc, tag, m)) if at(sc, tag, m) is not None else "-"
        print(f"{m:>9,} {L:7.0f} {R / max(L, 1):+6.2f} {T} {f('train/std', '%.2f'):>6} "
              f"{f('train/explained_variance', '%.2f'):>7} {f('train/approx_kl', '%.3f'):>6} "
              f"{f('train/clip_fraction', '%.2f'):>5}")
    if "--explain" in sys.argv:
        print(EXPLAIN)

    # ------------------------------------------------------------ what it means
    print("\nWhat it means")
    L = at(sc, "rollout/ep_len_mean", last)
    R = at(sc, "rollout/ep_rew_mean", last)
    std = sc.get("train/std", (None, None))[1]
    ev_var = at(sc, "train/explained_variance", last)
    kl = sc.get("train/approx_kl", (None, np.array([])))[1]
    clip = sc.get("train/clip_fraction", (None, np.array([])))[1]
    said = False

    def say(text):
        nonlocal said
        said = True
        print("  * " + text)

    if not swing and R is not None and L and R / L < 0:
        say(f"Training episodes average {R / L:+.2f} reward per step: below 0, so every extra "
            "step loses reward and falling early pays. The reward needs fixing, not PPO: "
            "run python check_env.py.")
    if not swing and last > 150_000 and L < 100:
        say(f"After {last:,} steps the episodes still last only {L:.0f} steps (half a second). "
            "It is not learning at all. That is almost always an observation or reward "
            "mistake: run python check_env.py. Halving the learning rate will not help.")
    if len(ev_len):
        best, best_at, now = ev_len.max(), int(ev_steps[ev_len.argmax()]), ev_len[-1]
        recent = ev_len[-3:]
        if not swing and recent.min() >= 0.95 * full_len:
            say(f"The test episodes have lasted the full {full_len} steps for the last "
                f"{len(recent)} check-ups. Probably done: run python evaluate_policy.py.")
        elif best >= 0.8 * full_len and now < 0.5 * best:
            big = (len(kl) and kl[-5:].max() > 0.03) or (len(clip) and clip[-5:].max() > 0.3)
            if big:
                say(f"It reached {best:.0f} steps at {best_at:,}, then fell to {now:.0f}, and "
                    "the recent updates were large (kl or clip high). Updates too big: halve "
                    "learning_rate in train_policy.py and train again.")
            else:
                say(f"It reached {best:.0f} steps at {best_at:,} and is now at {now:.0f}. "
                    "Dips like this are normal in PPO and usually recover; "
                    "models/best_model.zip keeps the best one. Let it run.")
        elif not swing and last > 300_000 and best < 0.5 * full_len:
            say(f"After {last:,} steps the best test lasted {best:.0f} of {full_len}: slow. "
                "If the noise is still high, lower log_std_init; if the randomization is "
                "wide, narrow it until it learns, then widen it again.")
    if std is not None and len(std) > 10 and std[-1] > 1.1 * std[: max(3, len(std) // 10)].mean():
        say("The exploration noise is GROWING. PPO is not finding anything better to do, "
            "which usually means the reward does not favor balancing clearly: run "
            "python check_env.py.")
    if ev_var is not None and last > 200_000 and ev_var < 0.2:
        say(f"The critic still cannot predict the return (explained variance {ev_var:.2f}). "
            "The reward is probably far too large or erratic, for example an angle in "
            "degrees: run python check_env.py.")
    if not said:
        say("Nothing looks wrong. Still learning: keep going, and watch the test length "
            "climb toward the full episode.")
    print()


if __name__ == "__main__":
    main()
