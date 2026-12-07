"""Draw docs/metrics/jitter_load.png from the rt_probe table in docs/metrics/README.md.

Run: python docs/design/jitter_chart.py  (needs matplotlib and the Google Sans
font installed; falls back to the default sans-serif font without it).
"""
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "metrics", "jitter_load.png")

for d in (r"C:\Windows\Fonts", os.path.expandvars(r"%LOCALAPPDATA%\Microsoft\Windows\Fonts")):
    for f in glob.glob(os.path.join(d, "GoogleSans*.ttf")):
        font_manager.fontManager.addfont(f)
FONT = "Google Sans" if any(f.name == "Google Sans" for f in font_manager.fontManager.ttflist) else "sans-serif"
plt.rcParams["font.family"] = FONT

# docs/metrics/README.md section 1: rt_probe, 100 Hz TIMER_PRECISE loop at
# SCHED_FIFO 50, 3000 periods per case, PRUDENCE stopped. p99 period error in us.
CASES = [
    ("idle", 820),
    ("2 hogs · priority 10 RR (the AI's level)", 415),
    ("2 hogs · priority 30 FIFO", 1052),
    ("2 hogs · priority 49 FIFO (just below)", 863),
    ("4 hogs · priority 49 FIFO", 964),
]

BG, INK, MUTED, TEAL, GRID = "#f4f3ee", "#1f1f1f", "#5b5b5b", "#1e6b5c", "#dcd6c9"

fig = plt.figure(figsize=(16, 9), dpi=200, facecolor=BG)
ax = fig.add_axes((0.30, 0.16, 0.62, 0.58), facecolor=BG)

labels = [c[0] for c in CASES][::-1]
vals = [c[1] for c in CASES][::-1]
y = range(len(vals))
ax.barh(y, vals, height=0.56, color=TEAL, edgecolor=BG, linewidth=2)
for yi, v in zip(y, vals):
    ax.text(v + 25, yi, f"{v:,} µs", va="center", ha="left", fontsize=19, color=INK)

ax.set_yticks(list(y))
ax.set_yticklabels(labels, fontsize=19, color=INK)
ax.set_xlim(0, 1300)
ax.set_xticks([0, 250, 500, 750, 1000, 1250])
ax.set_xticklabels(["0", "0.25 ms", "0.5 ms", "0.75 ms", "1 ms", "1.25 ms"], fontsize=16, color=MUTED)
ax.grid(axis="x", color=GRID, lw=1)
ax.set_axisbelow(True)
for s in ("top", "right", "left"):
    ax.spines[s].set_visible(False)
ax.spines["bottom"].set_color(GRID)
ax.tick_params(axis="y", length=0, pad=14)
ax.tick_params(axis="x", length=0, pad=8)

fig.text(0.045, 0.885, "The control loop keeps its timing under full CPU load",
         fontsize=38, fontweight="bold", color=INK)
fig.text(0.045, 0.825,
         "p99 period error of a 100 Hz loop at priority 50 on QNX 8.0, while busy threads below it fill both CPUs",
         fontsize=20, color=MUTED)
fig.text(0.045, 0.055,
         "Tool: qnx/tools/rt_probe (TIMER_PRECISE pulse, SCHED_FIFO) with qnx/tools/cpuhog; 3,000 periods per case; "
         "QEMU/KVM VM inside WSL2. The period is 10 ms.",
         fontsize=14.5, color=MUTED)
fig.savefig(OUT, facecolor=BG)
print("wrote", os.path.normpath(OUT), "font:", FONT)
