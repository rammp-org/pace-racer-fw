"""Figures for hfi_reports/hub20-hfi.md section 'Fixes 1-4'. Data: /tmp/hfi/fix/d (bench, 2026-10-30).

usage: make_figs_hub20_fixes.py <out_dir>
"""
import glob
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, "/Users/alxchunlin/code-stuff/alex-style-guide/matplotlib")
import alex_style as ax  # noqa: E402

OUT = sys.argv[1]
P = ax.use("light")
S = P["series"]
D = "/tmp/hfi/fix/d"
EDGES = np.array([151.9, 91.3, 211.8, 270.9, 331.9, 30.4])   # hall_edges_fit.py, encoder frame
CEN = np.array([118.4, 179.6, 241.7, 302.7, 3.3, 62.7])      # hcal table
w = lambda d: (d + 180) % 360 - 180  # noqa: E731


def binned(files):
    eh, hl, dist = [], [], []
    for f in files:
        d = np.load(f)
        a = d["a"]
        t = np.arange(len(a)) * float(d["every"]) / 20000
        m = t > 1.0
        true = (a[:, 0] + d["E"]) % 360
        e = (a[:, 2] - true + 90) % 180 - 90
        dd = np.min(abs(w(true[:, None] - EDGES[None, :])), axis=1)
        h = w(CEN[np.argmin(abs(w(true[:, None] - CEN[None, :])), axis=1)] - true)
        eh += list(e[m]); hl += list(h[m]); dist += list(dd[m])
    eh, hl, dist = map(np.array, (eh, hl, dist))
    eh = eh - eh.mean()
    xs = np.arange(2.5, 30, 5)
    rms = lambda v, b: np.sqrt(np.mean(v[b] ** 2))  # noqa: E731
    return xs, [rms(eh, (dist >= x - 2.5) & (dist < x + 2.5)) for x in xs], [rms(hl, (dist >= x - 2.5) & (dist < x + 2.5)) for x in xs]


# ---- 1: angle error vs distance to the nearest hall edge ----
xs, h_obs, hall = binned(sorted(glob.glob(f"{D}/hobs_if_*.npz")))
_, h_drv, _ = binned(sorted(glob.glob(f"{D}/x_after_sg0.08_0.5_*.npz")))
fig, a = plt.subplots(figsize=(7.2, 4.0))
a.plot(xs, hall, color=S[1], label="hall sector centre")
a.plot(xs, h_obs, color=S[0], label="HFI, observing (I/f 0.5 rpm)")
a.plot(xs, h_drv, color=S[2], label="HFI, driving (xrun +/-5 rpm)")
a.set_xlim(0, 30)
a.set_ylim(0, 32)
a.set_xlabel("Distance from the nearest hall edge, deg elec")
a.set_ylabel("Angle error vs encoder (rms), deg elec")
a.grid(axis="y", linestyle=(0, (2, 4)))
ax.label_lines(a)
ax.title(a, "HFI vs halls near edges", "hub20, fs/8 5 V, rejector + encoder fix on; halls hcal'd (2.1 deg sd vs encoder edges)")
ax.save(fig, f"{OUT}/hub20_hall_vs_hfi.png")

# ---- 2: wheel speed ripple at +/-5 rpm per configuration ----
def ripple(pat):
    out, held = [], 0
    fs = sorted(sum((glob.glob(f"{D}/{q}") for q in pat.split("|")), []))
    for f in fs:
        d = np.load(f)
        a = d["a"]
        ev = float(d["every"])
        t = np.arange(len(a)) * ev / 20000
        true = (a[:, 0] + d["E"]) % 360
        eh = (a[:, 2] - true + 180) % 360 - 180
        k = int(np.ceil(200 / ev))
        run = np.convolve(abs(eh) > 60, np.ones(k), "valid") >= k
        hold = t[np.where(run)[0][0]] if run.any() else t[-1]
        held += hold > 10
        n = int(round(0.05 * 20000 / ev))
        rpm = -(d["mech"][n:] - d["mech"][:-n]) / (n * ev / 20000) / 6
        sel = (t[:-n] > 3) & (t[:-n] < hold - 0.1)
        if sel.sum() > 20:
            out.append(rpm[sel].std())
    return np.mean(out), held, len(fs)

cfgs = [("before: sg 0.08 0.5, no fixes", "x_before*.npz"), ("sg 0.25 0.5 (boot default)", "x_after_sg0.25*.npz"),
        ("sg 0.04 0.3", "x_after_sg0.04*.npz"), ("sg 0.08 0.5", "x_after_sg0.08*.npz|x_base_*.npz"),
        ("fs/16 2.5 V, sg 0.08 0.5", "x16_*.npz")]
vals, labs = [], []
for lab, pat in cfgs:
    r, h, n = ripple(pat)
    vals.append(round(float(r), 1))
    labs.append(f"{lab}  [{h}/{n} held 10 s]")
fig, a = plt.subplots(figsize=(7.2, 3.6))
ax.bars(a, labs, vals, highlight=labs[1], unit=" rpm", xlabel="Wheel speed ripple at a 5 rpm setpoint (sd, 50 ms), rpm", ylabel="Configuration")
ax.title(a, "Low-speed xrun", "hguard 60, plain PLL 150/7500; red = boot-default speed gains (twice the ripple)")
ax.save(fig, f"{OUT}/hub20_xrun_fixes.png")
print("ok")
