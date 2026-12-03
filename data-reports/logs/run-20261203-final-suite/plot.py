#!/usr/bin/env python3
"""Draws suite_resets.png from resets_before_final.csv.

    plot.py <path to alex-style-guide/matplotlib> [this directory]

Needs matplotlib and alex_style.py from the style guide.
"""
import csv
import os
import sys

sys.path.insert(0, sys.argv[1])
import alex_style as ax  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

D = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
p = ax.use("dark")
rows = list(csv.DictReader(open(os.path.join(D, "resets_before_final.csv"))))

NAMES = {"T5 malformed disc": "T5 malformed discovery,\nconsole sessions",
         "T4a info_ts sweep": "T4a RTPS flood,\n200 to 5000/s",
         "T4b junk sweep": "T4b junk flood,\n1000 and 5000/s",
         "T1b churn aggressive": "T1b participant churn"}
tests = [t for t in NAMES]
other = sorted({r["test"] for r in rows} - set(tests))
labels = [NAMES[t] for t in tests] + [f"The other {len(other)} tests"]


def total(col, names):
    return sum(int(r[col]) for r in rows if r["test"] in names)


before = [total("before_resets", [t]) for t in tests] + [total("before_resets", other)]
final = [total("final_resets", [t]) for t in tests] + [total("final_resets", other)]

fig, (a, b) = plt.subplots(1, 2, figsize=(10.5, 3.9), sharey=True, gridspec_kw={"wspace": 0.12})
ax.bars(a, labels, before, xlabel="Wheel resets in the test, count (both wheels)", ylabel="Test")
ax.bars(b, labels, final, highlight=NAMES["T4a info_ts sweep"], xlabel="Wheel resets in the test, count (both wheels)", ylabel="Test")
b.set_ylabel("Test", color=p["muted"])
a.set_ylim(len(labels) - 0.5, -0.5)  # shared axis: bars() inverted it twice
for axx in (a, b):
    axx.set_xlim(0, 6)
    axx.set_xticks(range(0, 7))
ax.title(a, "fw 0.4.15, 2026-12-02", f"{sum(before)} resets: 6 panics, 2 others.")
ax.title(b, "fw 0.4.20, 2026-12-03", f"{sum(final)} reset, in red: task watchdog, drive_right, the 1000/s x 1400 B stage.")
fig.suptitle("WHEEL RESETS ACROSS THE STRESS SUITE, BEFORE AND AFTER", x=0.012, y=1.06, ha="left", color=p["ink"],
             fontsize=12, fontweight="bold", fontfamily="Roboto Condensed")
ax.save(fig, os.path.join(D, "suite_resets.png"), dpi=170, bbox_inches="tight")
print("ok", before, final)
