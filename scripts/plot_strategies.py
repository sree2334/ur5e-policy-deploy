"""Plot the output of chunk_core's strategy_demo: ./build/strategy_demo > demo.csv"""
import csv
import sys

import matplotlib.pyplot as plt

rows = list(csv.DictReader(open(sys.argv[1])))
t = [float(r["t_s"]) for r in rows]
series = {
    "switch_on_arrival": ("Switch on arrival", "#d1495b"),
    "latency_skip": ("Latency skip", "#edae49"),
    "cross_fade": ("Cross-fade", "#00798c"),
    "temporal_ensemble": ("Temporal ensemble (ACT)", "#6a4c93"),
}
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(figsize=(9, 3.6), dpi=160)
ax.plot(t, [float(r["reference"]) for r in rows], "k--", lw=1.2, label="True trajectory")
for key, (label, color) in series.items():
    ax.plot(t, [float(r[key]) for r in rows], color=color, lw=1.6, label=label)
for k in range(13):
    ax.axvline(0.15 + 0.3 * k, color="0.85", lw=0.6, zorder=0)
ax.set_xlim(1.0, 3.2)
ax.set_xlabel("time [s]   (grey lines: a new chunk arrives, planned from a 150 ms old observation)")
ax.set_ylabel("joint command [rad]")
ax.legend(ncol=2, frameon=False, fontsize=8.5, loc="upper center", bbox_to_anchor=(0.45, 1.0))
ax.set_title("Same chunk stream, four execution strategies, 1 kHz command", loc="left")
fig.tight_layout()
fig.savefig(sys.argv[2])
