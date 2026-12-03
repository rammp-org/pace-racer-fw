#!/usr/bin/env python3
"""Draws flood_resets.png from flood_stages.csv, ping_1s.csv, wheel_resets.csv,
console_sessions.csv and drive_left_health.csv.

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
blue, red, green = p["series"][0], p["series"][1], p["series"][2]


def rows(name):
    return list(csv.DictReader(open(os.path.join(D, name))))


stages = [r for r in rows("flood_stages.csv") if r["wheel"] == "drive_left"]
ping, resets, sess, health = rows("ping_1s.csv"), rows("wheel_resets.csv"), rows("console_sessions.csv"), rows("drive_left_health.csv")
t0 = {(r["test"], r["stage"]): float(next(x["t_s"] for x in ping if x["est"][:19] >= r["t0_est"][:19])) for r in stages}
X0, X1 = -45, 725
ROWS = [("drive_left", "drive_left\nfw 0.4.20, new"), ("drive_right", "drive_right\nfw 0.4.15, old")]

fig, (a, b) = plt.subplots(2, 1, figsize=(10.5, 7.4), sharex=True, gridspec_kw={"height_ratios": [1.15, 1], "hspace": 0.62})

for i, (w, _) in enumerate(ROWS):
    xs = [float(r["t_s"]) for r in ping if r["wheel"] == w and r["answered"] == "1" and X0 <= float(r["t_s"]) <= X1]
    a.vlines(xs, i - 0.2, i + 0.2, color=green, linewidth=0.9)
    xc = [float(r["t_s"]) for r in sess if r["wheel"] == w and X0 <= float(r["t_s"]) <= X1]
    a.plot(xc, [i - 0.36] * len(xc), linestyle="none", marker="s", markersize=6, color=blue, clip_on=False)
    xr = [float(r["t_s"]) for r in resets if r["wheel"] == w and r["reset_reason"] != "SW" and X0 <= float(r["t_s"]) <= X1]
    a.plot(xr, [i + 0.36] * len(xr), linestyle="none", marker="x", markersize=9, markeredgewidth=2.2, color=red, clip_on=False)
    n = len(xr)
    a.annotate(f"{n} resets", xy=(X1, i), xytext=(10, 0), textcoords="offset points", va="center",
               color=p["muted"], fontsize=8.5, fontfamily="Roboto Mono", annotation_clip=False)
a.set_yticks(range(len(ROWS)), [lab for _, lab in ROWS])
a.tick_params(axis="y", colors=p["ink"], length=0)
a.set_ylim(1.6, -0.75)
a.grid(False)
a.set_ylabel("Wheel and firmware")
a.tick_params(axis="x", labelbottom=True)
a.set_xlabel("Time since the first flood started, s")

for s in stages:
    x = t0[(s["test"], s["stage"])]
    for axx in (a, b):
        axx.axvline(x, color=p["grid"], linewidth=1, linestyle=(0, (2, 4)))
    if s["test"] == "T5":
        lab = "T5: malformed discovery,\n160/s, console sessions"
    else:
        lab = f"{s['datagrams_per_s']}/s" + ("\n1400 B" if s["payload_B"] == "1400" else "") + ("\njunk" if s["sent"] == "junk" else "")
    a.text(x + 4, -0.7, lab, color=p["muted"], fontsize=7.5, fontfamily="Roboto Mono", va="top")

a.legend(handles=[Line2D([], [], linestyle="none", marker="|", markersize=9, markeredgewidth=1.2, color=green, label="Ping answered (1 a second)"),
                  Line2D([], [], linestyle="none", marker="s", markersize=6, color=blue, label="Console session opened"),
                  Line2D([], [], linestyle="none", marker="x", markersize=8, markeredgewidth=2.2, color=red, label="Wheel reset (watchdog or panic)")],
         loc="lower left", bbox_to_anchor=(0, 1.01), ncol=3, borderaxespad=0, handletextpad=0.4, columnspacing=1.6)
ax.title(a, "Datagram floods at both wheels: resets and answered pings")
a.set_title(a.get_title(loc="left"), loc="left", pad=60)
a.text(0, 1.14, "The same 791,639 datagrams went to each wheel, then 302 s of malformed discovery. "
       "The new image answers few pings in a flood\nbut never resets; the old one resets 7 times.",
       transform=a.transAxes, color=p["muted"], fontsize=8.5, va="bottom", linespacing=1.5)

hx = [float(r["t_s"]) for r in health if X0 <= float(r["t_s"]) <= X1]
hy = [int(r["cmd_gaps_wd"]) for r in health if X0 <= float(r["t_s"]) <= X1]
b.plot(hx, hy, color=blue, marker="o", markersize=2.6, drawstyle="steps-post")
b.set_xlim(X0, X1)
b.set_xticks(range(0, X1, 60))
b.set_ylim(0, 180)
b.set_xlabel("Time since the first flood started, s")
b.set_ylabel("Command gaps of 200 ms or more, count")
b.annotate(f"{hy[-1]} gaps, longest 978 ms", xy=(hx[-1], hy[-1]), xytext=(-6, 8), textcoords="offset points", ha="right",
           color=p["ink"], fontsize=8.5, fontfamily="Roboto Mono")
ax.title(b, "What the fix does not cover: the MIB's commands arrive with gaps")
b.set_title(b.get_title(loc="left"), loc="left", pad=34)
b.text(0, 1.03, "drive_left on the new image, DISARMED, counted since boot. Each dot is one health reply; few got through in the floods.\n"
       "200 ms is the command watchdog, so an ARMED wheel would have stopped and latched a fault.",
       transform=b.transAxes, color=p["muted"], fontsize=8.5, va="bottom", linespacing=1.5)
fig.align_ylabels((a, b))
ax.save(fig, os.path.join(D, "flood_resets.png"), dpi=170, bbox_inches="tight")
print("ok")
