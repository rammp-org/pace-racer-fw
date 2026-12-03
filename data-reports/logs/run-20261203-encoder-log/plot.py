#!/usr/bin/env python3
"""Draws boot_loop.png from boot_attempts.csv and drive_right_1s.csv.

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
blue, red, green = p["series"][0], p["series"][1], p["series"][2]


def rows(name):
    return list(csv.DictReader(open(os.path.join(D, name))))


fig, (a, b) = plt.subplots(2, 1, figsize=(10.5, 7.6), gridspec_kw={"height_ratios": [1.25, 1], "hspace": 0.72})

att = rows("boot_attempts.csv")
labels = {
    ("power-on 11:47", "drive_right"): "drive_right, fw 0.4.20\nchair power-on",
    ("power-on 11:47", "drive_left"): "drive_left, fw 0.4.20\nchair power-on",
    ("forced test 12:37", "drive_right"): "drive_right, fw 0.4.21\nevery frame forced bad",
    ("forced test 12:40", "drive_right"): "drive_right, fw 0.4.22\nevery frame forced bad",
    ("flash 12:46", "drive_right"): "drive_right, fw 0.4.22",
    ("flash 12:47", "drive_left"): "drive_left, fw 0.4.22",
}
order = list(labels)
by = {(r["case"], r["wheel"]): r for r in att}
names = [labels[k] for k in order]
vals = [int(by[k]["boots_failed_task_wdt"]) for k in order]
ax.bars(a, names, vals, xlabel="Boots ended by the task watchdog before the wheel answered, count", ylabel="Wheel, firmware and case")
a.set_xlim(0, 150)
ax.title(a, "Boots lost to the encoder warning")
a.set_title(a.get_title(loc="left"), loc="left", pad=34)
a.text(0, 1.03, "After the 11:47 power-on the two wheels needed 34 and 135 boots to come up. With the log limit a wheel boots first time,\n"
       "also when every encoder frame is bad. The fw 0.4.21 test image was allowed one boot, then the bootloader went back.",
       transform=a.transAxes, color=p["muted"], fontsize=8.5, va="bottom", linespacing=1.5)

poll = rows("drive_right_1s.csv")
t = lambda s: (datetime.fromisoformat(s) - datetime.fromisoformat("2026-12-03T12:37:00")).total_seconds()  # noqa: E731
X0, X1 = 0, 660
xs = [t(r["est"]) for r in poll if r["answered"] == "1" and X0 <= t(r["est"]) <= X1]
b.vlines(xs, -0.22, 0.22, color=green, linewidth=0.9)
events = [(24, "0.4.21 + bad frames:\nwatchdog at 10.07 s,\nrolled back to 0.4.20", red),
          (232, "0.4.22 + bad frames:\nanswers after 9 s,\nruns 5.8 min", blue),
          (592, "0.4.22:\nanswers\nafter 9 s", blue)]
for x, lab, col in events:
    b.axvline(x, color=p["grid"], linewidth=1, linestyle=(0, (2, 4)))
    b.text(x + 5, -0.92, lab, color=p["muted"], fontsize=7.5, fontfamily="Roboto Mono", va="top")
b.plot([35.5], [0.42], linestyle="none", marker="x", markersize=9, markeredgewidth=2.2, color=red, clip_on=False)
b.plot([24, 232, 592], [0.42] * 3, linestyle="none", marker="s", markersize=6, color=blue, clip_on=False)
b.text(206, 0, "not\npolled", color=p["muted"], fontsize=7.5, fontfamily="Roboto Mono", ha="center", va="center")
b.set_yticks([0], ["drive_right"])
b.tick_params(axis="y", colors=p["ink"], length=0)
b.set_ylim(0.75, -1.0)
b.set_xlim(X0, X1)
b.set_xticks(range(0, X1 + 1, 60))
b.grid(False)
b.set_xlabel("Time since 12:37:00 EST, s")
b.set_ylabel("Wheel")
b.legend(handles=[Line2D([], [], linestyle="none", marker="|", markersize=9, markeredgewidth=1.2, color=green, label="PACE? answered (1 a second)"),
                  Line2D([], [], linestyle="none", marker="s", markersize=6, color=blue, label="Restart into a new image"),
                  Line2D([], [], linestyle="none", marker="x", markersize=8, markeredgewidth=2.2, color=red, label="Task watchdog reset")],
         loc="lower left", bbox_to_anchor=(0, 1.01), ncol=3, borderaxespad=0, handletextpad=0.4, columnspacing=1.6)
ax.title(b, "The reproduction on drive_right: three images in ten minutes")
b.set_title(b.get_title(loc="left"), loc="left", pad=30)
fig.align_ylabels((a, b))
ax.save(fig, os.path.join(D, "boot_loop.png"), dpi=170, bbox_inches="tight")
print("ok")
