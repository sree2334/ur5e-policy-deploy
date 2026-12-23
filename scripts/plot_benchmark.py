"""Plot sim/ur5e_bench results: python3 scripts/plot_benchmark.py results/ur5e_bench.csv out.png"""
import csv
import sys
from collections import defaultdict

import matplotlib.pyplot as plt

rows = list(csv.DictReader(open(sys.argv[1])))
series = {
    "switch_on_arrival": ("Switch on arrival", "#d1495b"),
    "latency_skip": ("Latency skip", "#edae49"),
    "cross_fade": ("Cross-fade", "#00798c"),
    "temporal_ensemble": ("Temporal ensemble (ACT)", "#6a4c93"),
}
succ, err = defaultdict(list), defaultdict(list)
for r in rows:
    key = (r["strategy"], int(r["latency_ms"]))
    succ[key].append(int(r["success"]))
    err[key].append(float(r["rms_hold_error_mm"]))
lat = sorted({int(r["latency_ms"]) for r in rows})
seeds = len(succ[(rows[0]["strategy"], lat[0])])

plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6), dpi=160)
for key, (label, color) in series.items():
    a1.plot(lat, [100 * sum(succ[(key, l)]) / seeds for l in lat], "o-", color=color, lw=1.8, ms=4,
            label=label)
    a2.plot(lat, [sum(err[(key, l)]) / seeds for l in lat], "o-", color=color, lw=1.8, ms=4)
a1.set_ylabel(f"task success [%]  ({seeds} seeds)")
a2.set_ylabel("gripper error during holds [mm]")
a2.set_yscale("log")
for a in (a1, a2):
    a.set_xlabel("inference latency [ms]")
a1.legend(frameon=False, fontsize=8.5)
a1.set_title("Timed reach, UR5e in MuJoCo, 1 kHz", loc="left")
fig.tight_layout()
fig.savefig(sys.argv[2])
