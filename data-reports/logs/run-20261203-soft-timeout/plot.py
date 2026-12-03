#!/usr/bin/env python3
"""Draws gaps_and_latches.png from wheels_2s.csv.

    plot.py <path to alex-style-guide/matplotlib> [this directory]

Needs matplotlib and alex_style.py from the style guide.
"""
import csv
import os
import sys
from datetime import datetime

sys.path.insert(0, sys.argv[1])
import alex_style as ax  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

D = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
p = ax.use("dark")
col = {"drive_left": p["series"][0], "drive_right": p["series"][1]}
T0 = datetime.fromisoformat("2026-12-03T12:30:00")
h = lambda s: 12.5 + (datetime.fromisoformat(s) - T0).total_seconds() / 3600  # noqa: E731

rows = [r for r in csv.DictReader(open(os.path.join(D, "wheels_2s.csv"))) if r["version"] == "v0.1.0-44-g5aa460d"]
fig, a = plt.subplots(figsize=(10.5, 4.6))
for w in ("drive_left", "drive_right"):
    rs = [r for r in rows if r["wheel"] == w and r["gap_recent_ms"]]
    a.plot([h(r["est"]) for r in rs], [min(int(r["gap_recent_ms"]), 800) for r in rs], color=col[w], linewidth=1.2, label=w)
    prev = None
    for r in rs:
        st = (r["state"], r["fault"])
        if st == ("4", "1") and prev != st:
            a.plot([h(r["est"])], [760], linestyle="none", marker="v", markersize=8, color=col[w], clip_on=False)
        prev = st
armed = sorted({h(r["est"]) for r in rows if r["state"] == "1"})
for x in armed:
    a.axvspan(x - 0.0003, x + 0.0003, color=p["grid"], alpha=0.5, linewidth=0)
ax.ref_line(a, 200, "watchdog 200 ms", status="critical")
a.set_ylim(0, 800)
a.set_xlabel("Time of day, EST, h")
a.set_ylabel("Longest command gap, last 10-20 s, ms")
a.legend(handles=[Line2D([], [], color=col["drive_left"], linewidth=2, label="drive_left"),
                  Line2D([], [], color=col["drive_right"], linewidth=2, label="drive_right"),
                  Line2D([], [], linestyle="none", marker="v", markersize=7, color=p["muted"], label="FAULT(WATCHDOG) latched"),
                  Line2D([], [], linestyle="none", marker="s", markersize=7, color=p["grid"], label="armed (owner driving)")],
         loc="lower left", bbox_to_anchor=(0, 1.01), ncol=4, borderaxespad=0)
ax.title(a, "Command gaps against the 200 ms watchdog, fw 0.4.22")
a.set_title(a.get_title(loc="left"), loc="left", pad=30)
ax.save(fig, os.path.join(D, "gaps_and_latches.png"), dpi=170, bbox_inches="tight")
print("ok")
