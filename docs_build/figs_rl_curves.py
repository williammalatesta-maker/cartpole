"""Figure 12.8.1-1 from a training run's TensorBoard log."""
import sys
sys.path.insert(0, "/home/claude/cartpole_sim")
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from read_training import scalars

run = sys.argv[1]; out = sys.argv[2]
sc = scalars(run)
BLUE = "#2a78d6"
plt.rcParams.update({"font.family": "DejaVu Sans", "axes.edgecolor": "#cccccc",
                     "axes.labelcolor": "#333333", "xtick.color": "#666666",
                     "ytick.color": "#666666", "font.size": 9})
fig, axs = plt.subplots(2, 2, figsize=(6.7, 4.0), sharex=True)
panels = [("rollout/ep_len_mean", "episode length (steps)"), ("eval/mean_reward", "test-episode return"),
          ("train/std", "exploration noise"), ("train/explained_variance", "critic quality")]
for ax, (tag, lab) in zip(axs.flat, panels):
    st, v = sc[tag]
    ax.plot(st / 1000, v, color=BLUE, lw=1.3)
    ax.set_ylabel(lab + "\n" + tag, fontsize=7.5)
    ax.grid(color="#dddddd", lw=0.6)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
axs[0, 0].axhline(2000, color="#555555", ls=":", lw=0.9)
axs[0, 0].text(0.05, 0.9, "max: 2000 steps = 10 s", transform=axs[0, 0].transAxes, fontsize=7, color="#555555")
axs[0, 1].axhline(2000, color="#555555", ls=":", lw=0.9)
for ax in axs[1]:
    ax.set_xlabel("training steps (thousands)")
fig.tight_layout(h_pad=0.6, w_pad=1.5)
fig.savefig(out, dpi=265)
print("saved", out)
