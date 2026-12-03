import sys, csv
sys.path.insert(0, "/Users/alxchunlin/code-stuff/alex-style-guide/matplotlib")
import alex_style as ax
import matplotlib.pyplot as plt
ax.use("dark")
data = {
 "RAMMP-mib-fw": [("Before, median of 30 runs", 18.6), ("Before, worst of 30", 29.7),
                  ("After, cold cache", 8.6), ("After, warm cache", 4.5)],
 "pace-racer-fw": [("Before, median of 29 runs", 6.1), ("Before, worst of 29", 7.6),
                   ("After, cold cache", 4.0), ("After, warm cache", 2.6)],
}
with open("assets/ci_wall_minutes.csv", "w") as f:
    w = csv.writer(f); w.writerow(["repo", "case", "wall_min"])
    for r, rows in data.items():
        for c, v in rows: w.writerow([r, c, v])
for repo, rows in data.items():
    fig, a = plt.subplots(figsize=(7.2, 2.6))
    ax.bars(a, [c for c, _ in rows], [v for _, v in rows], highlight=rows[-1][0], unit=" min",
            xlabel="Build workflow wall time, first job start to last job end, min", ylabel="Case")
    a.set_xlim(0, max(v for _, v in rows) * 1.15)
    ax.title(a, f"{repo} build workflow", "Red: warm cache, the case most PR pushes hit after the first")
    fig.tight_layout()
    ax.save(fig, f"assets/{repo}_ci_wall.png", dpi=160)
