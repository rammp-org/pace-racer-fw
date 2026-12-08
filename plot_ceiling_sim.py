"""Figure for the D59 PR: the model's twist with the 22 A drive ceiling.

Reads ceiling_sim_twist.csv written by test_stuck_wheel (STUCK_SIM_CSV=<dir>).
A model, not a measurement.
"""

import csv
import os
import sys

sys.path.insert(0, os.environ["ALEX_STYLE_MPL"])
import alex_style as ax  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

src, out = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(src)))
col = {k: [float(r[k]) for r in rows] for k in rows[0]}
t = col["t_s"]

ax.use("dark")
p = ax.colors()
c = {"cmd": p["muted"], "v26": p["series"][1], "v27": p["series"][0]}
fig, axs = plt.subplots(2, 2, figsize=(13, 8), sharex=True)

for j, (key, name, need) in enumerate(
    [("ts45", "Static friction 45 N.m", 28.8), ("ts30", "Static friction 30 N.m", 19.2)]
):
    a = axs[0][j]
    a.plot(t, col["cmd_rad_s"], color=c["cmd"], linestyle="--", label="command")
    a.plot(t, col[f"{key}_v26_w"], color=c["v26"], label="0.4.26")
    a.plot(t, col[f"{key}_v27_w"], color=c["v27"], label="0.4.27")
    a.set_xlabel("Time from the command, s")
    a.set_ylabel("Wheel speed, rad/s")
    ax.label_lines(a)
    sub = (
        "0.4.27 cannot break it away: the stall guard trips at 3.94 s"
        if key == "ts45"
        else "Breaks away at 0.65 s in both"
    )
    ax.title(a, f"{name}: wheel speed", sub)

    a = axs[1][j]
    a.plot(t, col[f"{key}_v26_iq"], color=c["v26"], label="0.4.26")
    a.plot(t, col[f"{key}_v27_iq"], color=c["v27"], label="0.4.27")
    ax.ref_line(a, 22.0, "drive ceiling 22 A", status="warning")
    ax.ref_line(a, need, f"breakaway needs {need} A", status="off")
    a.set_xlabel("Time from the command, s")
    a.set_ylabel("Torque current iq, A")
    ax.label_lines(a)
    ax.title(a, f"{name}: torque current", "0.4.26: 30 A ceiling, 25 A stuck clamp. 0.4.27: 22 A, 20 A")

fig.tight_layout()
ax.save(fig, out)
