"""Figures for cartpole_firmware_reference.pdf."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

INK, MUTED = "#2b2b2b", "#6b6b6b"
ORANGE, ORC = "#eb6834", "#fdf0e9"
BLUE, BLUEC = "#2a78d6", "#e8f0fb"
GREEN, GREENC = "#2e8b57", "#e6f4ec"
PALE = "#f3f2ee"
OUT = "/home/claude/docs_build/figs/"
os.makedirs(OUT, exist_ok=True)
plt.rcParams["font.family"] = "DejaVu Sans"


def box(ax, x, y, w, h, title, sub="", fc="white", ec=INK, fs=8.4, sfs=7.4, bold=True, lw=1.1):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12",
                                fc=fc, ec=ec, lw=lw))
    if sub:
        ax.text(x + w / 2, y + h - 0.2, title, ha="center", va="top", fontsize=fs,
                fontweight="bold" if bold else "normal", color=INK)
        ax.text(x + w / 2, y + h - 0.52, sub, ha="center", va="top", fontsize=sfs, color=INK,
                linespacing=1.3)
    else:
        ax.text(x + w / 2, y + h / 2, title, ha="center", va="center", fontsize=fs,
                fontweight="bold" if bold else "normal", color=INK, linespacing=1.3)


def arrow(ax, x0, y0, x1, y1, color=INK, both=False, lw=1.1):
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="<|-|>" if both else "-|>",
                                 mutation_scale=10, color=color, lw=lw, shrinkA=0, shrinkB=0))


# ---------------------------------------------------------------- Figure 1
fig, ax = plt.subplots(figsize=(9.6, 6.0))
ax.set_xlim(0, 19.2); ax.set_ylim(0, 12); ax.axis("off")
box(ax, 0.2, 7.4, 3.5, 2.9, "PC", "real_cartpole.py\nrun_real_controller.py\ncompare_controllers.py\nor the Serial Monitor", fc=PALE)
ax.add_patch(FancyBboxPatch((4.5, 0.3), 9.9, 11.4, boxstyle="round,pad=0.02,rounding_size=0.2",
                            fc="white", ec=INK, lw=1.4))
ax.text(4.75, 11.5, "ESP32  (cartpole_fw.ino)", fontsize=9.5, fontweight="bold", va="top", color=INK)
# left column: what the sketch does
box(ax, 4.9, 9.2, 5.7, 1.65, "Commands", "pollSerial() → handleTextCommand()\n→ handleCommand(): mode, gains, home,\nkick ...; replies as JSON",
    fc=ORC, ec=ORANGE, sfs=7.0)
box(ax, 4.9, 3.0, 5.7, 5.75, "", fc=BLUEC, ec=BLUE)
ax.text(7.75, 8.55, "controlStep(): every 5 ms", ha="center", va="top", fontsize=8.6, fontweight="bold")
for i, t in enumerate(["1  state: x, v from the step count;", "    θ from the encoder; ω filtered",
                       "2  safety: encoder, soft limit, fall", "3  the mode sets the speed vCmd:"]):
    ax.text(5.15, 7.95 - i * 0.45, t, fontsize=7.6, va="top")
for i, (n, sub) in enumerate([("BalancePID", "balance_pid.h"), ("mlp_policy", "mlp.h"),
                              ("SwingUp", "swingup.h"), ("homeStep()", "homing")]):
    box(ax, 5.15 + (i % 2) * 2.7, 5.1 - (i // 2) * 1.15, 2.5, 0.98, n, sub, fc="white", ec=BLUE, fs=7.6, sfs=6.8)
ax.text(5.15, 3.75, "4  driveSpeed(vCmd)", fontsize=7.6, va="top")
box(ax, 4.9, 0.6, 5.7, 1.75, "sendTelemetry()", "one JSON line per period, when streaming",
    fc=ORC, ec=ORANGE, sfs=7.0)
# right column: the peripherals it drives
box(ax, 11.0, 9.5, 3.1, 1.35, "Serial2 (UART)", "TMC2209 setup,\nStallGuard", fc=GREENC, ec=GREEN, fs=7.6, sfs=6.8)
box(ax, 11.0, 7.6, 3.1, 1.5, "FastAccelStepper", "hardware timer: ramp,\nSTEP/DIR, step count", fc=GREENC, ec=GREEN, fs=7.6, sfs=6.8)
box(ax, 11.0, 2.45, 3.1, 1.35, "Wire (I2C)", "AS5600 angle,\nmagnet checks", fc=GREENC, ec=GREEN, fs=7.6, sfs=6.8)
box(ax, 11.0, 0.6, 3.1, 1.35, "Preferences", "flash: pendulum zero", fc=PALE, fs=7.6, sfs=6.8)
# hardware
box(ax, 15.3, 7.5, 3.7, 3.4, "TMC2209", "stepper driver:\ncurrent, microsteps,\nStallGuard; DIAG pin", fc=PALE)
box(ax, 15.3, 4.6, 3.7, 1.8, "NEMA 17 + belt", "moves the cart", fc=PALE)
box(ax, 15.3, 2.2, 3.7, 1.8, "AS5600", "pendulum shaft,\n12-bit angle", fc=PALE)
arrow(ax, 17.15, 7.5, 17.15, 6.4)
# links
arrow(ax, 3.7, 9.9, 4.9, 9.9, both=True)
ax.text(1.95, 11.0, "USB serial, 921600 baud:\nJSON lines both ways", fontsize=7.2, color=MUTED, ha="center")
arrow(ax, 7.75, 9.2, 7.75, 8.75)
arrow(ax, 7.75, 3.0, 7.75, 2.35)
arrow(ax, 10.6, 8.3, 11.0, 8.3)
arrow(ax, 11.0, 3.1, 10.6, 3.1)
arrow(ax, 14.1, 10.15, 15.3, 10.15, color=GREEN, both=True)
ax.text(14.7, 10.3, "UART", fontsize=6.8, color=GREEN, ha="center")
arrow(ax, 14.1, 8.35, 15.3, 8.35, color=GREEN)
ax.text(14.7, 8.5, "STEP, DIR", fontsize=6.8, color=GREEN, ha="center")
arrow(ax, 15.3, 3.1, 14.1, 3.1, color=GREEN, both=True)
ax.text(14.7, 3.25, "I2C", fontsize=6.8, color=GREEN, ha="center")
ax.plot([4.9, 1.95, 1.95], [1.45, 1.45, 6.9], color=ORANGE, lw=1.1)
arrow(ax, 1.95, 6.8, 1.95, 7.4, color=ORANGE)
ax.text(2.1, 4.2, "replies and\ntelemetry", fontsize=7.2, color=ORANGE, ha="left")
fig.tight_layout()
fig.savefig(OUT + "fw_arch.png", dpi=200)
plt.close(fig)

# ---------------------------------------------------------------- Figure 2: modes
fig, ax = plt.subplots(figsize=(9.6, 4.6))
ax.set_xlim(0, 19.2); ax.set_ylim(0, 9.2); ax.axis("off")
B = {}
def mode(name, x, y, sub, fc="white", ec=INK, w=3.1, h=1.45):
    box(ax, x, y, w, h, name, sub, fc=fc, ec=ec, fs=8.6, sfs=7.0)
    B[name] = (x, y, w, h)
mode("off", 0.4, 6.9, "power-up; driver off,\ncart free, not homed", fc=PALE)
mode("home", 5.2, 6.9, "StallGuard search,\nthen drive to x = 0", fc=GREENC, ec=GREEN)
mode("idle", 10.0, 6.9, "motor on, holds\nthe cart still", fc=PALE)
mode("vel", 15.0, 6.9, "runs at the commanded\nspeed (tests)", fc=GREENC, ec=GREEN)
mode("move", 15.0, 4.2, "relative move from\nthe Serial Monitor", fc=GREENC, ec=GREEN)
mode("pid", 5.2, 1.0, "waits, arms within 3°,\nthen balances", fc=BLUEC, ec=BLUE)
mode("nn", 10.0, 1.0, "same, with\nthe network", fc=BLUEC, ec=BLUE)
mode("swing", 0.4, 1.0, "swing or nnswing: swings\nup, hands over to pid", fc=ORC, ec=ORANGE)

def c(n, side):
    x, y, w, h = B[n]
    return {"l": (x, y + h / 2), "r": (x + w, y + h / 2), "t": (x + w / 2, y + h), "b": (x + w / 2, y)}[side]
def link(a, sa, b, sb, label="", color=INK, dx=0, dy=0.12, both=False):
    p, q = c(a, sa), c(b, sb)
    arrow(ax, *p, *q, color=color, both=both)
    if label:
        ax.text((p[0] + q[0]) / 2 + dx, (p[1] + q[1]) / 2 + dy, label, ha="center", fontsize=7.0, color=color)

link("off", "r", "home", "l", "home")
link("home", "r", "idle", "l", "at x = 0")
link("idle", "r", "vel", "l", "mode vel", both=True)
ax.annotate("", xy=c("move", "l"), xytext=(c("idle", "b")[0] + 0.8, c("idle", "b")[1]),
            arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=1.1, connectionstyle="arc3,rad=0.25"))
ax.text(13.2, 4.45, "move / done", fontsize=7.0, color=INK, ha="center")
link("idle", "b", "nn", "t", "", color=BLUE, both=True)
ax.annotate("", xy=c("pid", "t"), xytext=(c("idle", "b")[0] - 0.6, c("idle", "b")[1]),
            arrowprops=dict(arrowstyle="<|-|>", color=BLUE, lw=1.1))
ax.text(10.0, 4.0, "mode pid / nn\n(needs homed + encoder ok)", fontsize=7.0, color=BLUE, ha="center")
ax.text(10.0, 2.95 + 0.25, "", fontsize=6.8)
link("swing", "r", "pid", "l", "near the top", color=ORANGE)
ax.annotate("", xy=c("swing", "t"), xytext=(c("idle", "l")[0], c("idle", "l")[1] - 0.45),
            arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=1.1, connectionstyle="arc3,rad=0.2"))
ax.text(3.3, 5.3, "mode swing / nnswing", fontsize=7.0, color=ORANGE, ha="center")
ax.text(9.6, 0.25, "faults (fell, rail, encoder) and \"stop\" go back to idle;  "
        "\"off\" from any mode goes to off and forgets the zero", ha="center", fontsize=7.4, color=MUTED,
        style="italic")
fig.tight_layout()
fig.savefig(OUT + "fw_modes.png", dpi=200)
plt.close(fig)
print("figs done")
