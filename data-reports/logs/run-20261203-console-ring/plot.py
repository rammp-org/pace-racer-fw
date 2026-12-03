#!/usr/bin/env python3
"""Draws t5_console_sessions.png from test_events.csv and test_summary.csv.

    plot.py <path to alex-style-guide/matplotlib> [this directory]

Needs matplotlib and alex_style.py from the style guide.
"""
import csv
import os
import sys

sys.path.insert(0, sys.argv[1])
import alex_style as ax  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

D = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
p = ax.use("dark")
blue, red = p["series"][0], p["series"][1]

summ = [r for r in csv.DictReader(open(os.path.join(D, "test_summary.csv"))) if r["test"] == "T5"]
ev = [r for r in csv.DictReader(open(os.path.join(D, "test_events.csv"))) if r["test"] == "T5"]

fig, a = plt.subplots(figsize=(10.5, 4.6))
labels = []
for i, s in enumerate(summ):
    start = s["t0_est"][11:16]
    labels.append(f"{start}  {s['wheel']}  fw {s['fw']}")
    mine = [e for e in ev if e["run"] == s["run"] and e["wheel"] == s["wheel"]]
    xs = [float(e["t_s"]) for e in mine if e["event"] == "console session"]
    xr = [float(e["t_s"]) for e in mine if e["event"] == "reset"]
    a.plot(xs, [i] * len(xs), linestyle="none", marker="s", markersize=7, color=blue, clip_on=False)
    a.plot(xr, [i] * len(xr), linestyle="none", marker="x", markersize=9, markeredgewidth=2.2, color=red, clip_on=False)
    if s["console_sampler"] == "off":
        note = "no console client: 0 resets"
    else:
        note = f"{s['console_sessions']} sessions, {s['resets']} resets"
    a.annotate(note, xy=(300, i), xytext=(10, 0), textcoords="offset points", va="center",
               color=p["muted"], fontsize=8.5, fontfamily="Roboto Mono", annotation_clip=False)

a.set_yticks(range(len(labels)), labels)
a.tick_params(axis="y", colors=p["ink"], length=0)
a.set_ylim(len(labels) - 0.4, -0.6)
a.set_xlim(0, 300)
a.set_xticks(range(0, 301, 60))
for y in (1.5, 3.5, 5.5):  # between the four runs
    a.axhline(y, color=p["grid"], linewidth=1)
a.set_xlabel("Time since the test started, s")
a.set_ylabel("Run start (EST), wheel and firmware")
a.legend(handles=[Line2D([], [], linestyle="none", marker="s", markersize=7, color=blue, label="Console session opened on tcp :5555"),
                  Line2D([], [], linestyle="none", marker="x", markersize=9, markeredgewidth=2.2, color=red, label="Wheel reset (PANIC)")],
         loc="lower left", bbox_to_anchor=(0, 1.01), ncol=2, borderaxespad=0, handletextpad=0.4, columnspacing=1.6)
ax.title(a, "Malformed-discovery test (T5): console sessions and wheel resets")
a.set_title(a.get_title(loc="left"), loc="left", pad=46)
a.text(0, 1.105, "Four 300 s runs on the chair, 2026-12-02 and 12-03. On fw 0.4.15 all 12 console sessions end in a reset; "
       "on fw 0.4.19, 0 of 3.", transform=a.transAxes, color=p["muted"], fontsize=8.5, va="bottom")
fig.tight_layout()
ax.save(fig, os.path.join(D, "t5_console_sessions.png"), dpi=170)
print("ok")
