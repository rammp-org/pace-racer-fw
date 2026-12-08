"""Figure for the D58 PR: the model's 15:36:29-like twist, before and after.

Reads stuck_sim_twist.csv written by test_stuck_wheel (STUCK_SIM_CSV=<dir>).
A model, not a measurement.
"""

import csv
import sys

import os

sys.path.insert(0, os.environ["ALEX_STYLE_MPL"])  # the style guide's matplotlib dir
import alex_style as ax  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

src, out = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(src)))
col = {k: [float(r[k]) for r in rows] for k in rows[0]}
t = col["t_s"]

ax.use("dark")
p = ax.colors()
c = {"cmd": p["muted"], "before": p["series"][1], "after": p["series"][0]}
fig, axs = plt.subplots(3, 1, figsize=(10, 10), sharex=True)

a = axs[0]
a.plot(t, col["cmd_rad_s"], color=c["cmd"], linestyle="--", label="command")
a.plot(t, col["before_w_rad_s"], color=c["before"], label="before D58")
a.plot(t, col["after_w_rad_s"], color=c["after"], label="with D58")
a.set_xlabel("Time from the command, s")
a.set_ylabel("Wheel speed, rad/s")
ax.label_lines(a)
ax.title(a, "Wheel speed", "Model: J 3.4 kg m^2, static 45 N.m, kinetic 30 N.m, 3 deg hall steps")

a = axs[1]
a.plot(t, col["before_iq_a"], color=c["before"], label="before D58")
a.plot(t, col["after_iq_a"], color=c["after"], label="with D58")
a.set_xlabel("Time from the command, s")
a.set_ylabel("Torque current iq, A")
ax.label_lines(a)
ax.title(a, "Torque current", "Breakaway needs 28.8 A in this plant; what is left after it drives the lurch")

a = axs[2]
a.plot(t, col["before_integ_a"], color=c["before"], label="before D58")
a.plot(t, col["after_integ_a"], color=c["after"], label="with D58")
ax.ref_line(a, 20.0, "stuck clamp 20 A", status="warning")
a.set_xlabel("Time from the command, s")
a.set_ylabel("Speed-loop integrator, A")
a.set_xlabel("Time from the command, s")
ax.label_lines(a)
ax.title(a, "Integrator", "Ramped at 25 A/s to 20 A while stuck, scaled by 0.7 at the breakaway (3 net hall steps)")

fig.tight_layout()
ax.save(fig, out)
