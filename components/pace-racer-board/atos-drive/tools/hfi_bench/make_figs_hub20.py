"""Figures for hfi_reports/hub20-hfi.md. Data: /tmp/hfi/hub (bench captures, 2026-10-30).

usage: make_figs_hub20.py <out_dir>
"""
import json
import sys

import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, "/Users/alxchunlin/.claude/skills/alex-style/matplotlib")
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
import alex_style as ax  # noqa: E402

OUT = sys.argv[1]
P = ax.use("light")
S = P["series"]
D = "/tmp/hfi/hub"
w180 = lambda d: (d + 90) % 180 - 90  # noqa: E731
w360 = lambda d: (d + 180) % 360 - 180  # noqa: E731


# ---- encoder eccentricity model (rotor - encoder, deg elec, vs encoder mech angle) ----
def enc_profile(f):
    d = np.load(f)
    out, cc = {}, []
    for k in ("fwd", "rev"):
        a = d[k]
        th, raw, m = np.radians(a[:, 0]), np.radians(a[:, 1]), np.radians(a[:, 3])
        z = np.exp(1j * (th + np.pi / 2 - raw))  # I/f current is on q: rotor = th + 90 -/+ lag
        o = np.angle(z.mean())
        e = np.angle(z * np.exp(-1j * o))
        M = np.c_[np.ones_like(m), np.cos(m), np.sin(m), np.cos(2 * m), np.sin(2 * m), np.cos(3 * m), np.sin(3 * m)]
        c, *_ = np.linalg.lstsq(M, e, rcond=None)
        out[k] = (np.degrees(m) % 360, np.degrees(e - c[0]))
        cc.append(c[1:])
    return out, np.degrees((cc[0] + cc[1]) / 2)


def E_of(cc, phi):
    p = np.radians(phi)
    return cc[0] * np.cos(p) + cc[1] * np.sin(p) + cc[2] * np.cos(2 * p) + cc[3] * np.sin(2 * p) + cc[4] * np.cos(3 * p) + cc[5] * np.sin(3 * p)


prof6, CC = enc_profile(f"{D}/enc_profile_6a.npz")

# 1. Encoder eccentricity: same at 3 A and 6 A -> encoder error, not rotor lag
d3 = np.load(f"{D}/ecal_if_3a10.npz")
fig, a = plt.subplots(figsize=(7.2, 3.8))
for k, col in (("fwd", S[0]), ("rev", S[2])):
    m, e = prof6[k]
    o = np.argsort(m)
    b = np.round(m[o] / 3) * 3
    xs = np.unique(b)
    a.plot(xs, [e[o][b == x].mean() for x in xs], color=col, lw=1.2, label=f"6 A I/f, {'forward' if k == 'fwd' else 'reverse'}")
phi = np.linspace(0, 360, 361)
a.plot(phi, E_of(CC, phi), color=S[1], lw=2.2, label="harmonic model (k = 1..3)")
a.set_xlim(0, 360)
a.set_xticks(range(0, 361, 60))
a.set_xlabel("Wheel angle from encoder, deg mech")
a.set_ylabel("Rotor minus encoder, deg elec")
ax.label_lines(a)
ax.title(a, "The encoder, not the rotor, wobbles around the wheel",
         "I/f 10 rpm, lag removed; both directions agree and 3 A gave the same harmonics as 6 A: magnet error, up to 20 deg elec (1 deg mech)")
fig.tight_layout()
ax.save(fig, f"{OUT}/hub20_encoder_eccentricity.png", dpi=160)


# 2. Saliency scans in three wheel regions: one calibration, with and without the eccentricity fix
def scan_err(files, cal_files, fix):
    def load(fs):
        r = [x for f in fs for x in json.load(open(f))]
        e = np.degrees(np.angle(np.exp(1j * np.radians([x["e0"] for x in r])) + np.exp(1j * np.radians([x["e1"] for x in r]))))
        acc = np.array([(x["acc0"] + x["acc1"]) / 2 for x in r])
        th = np.radians(e + (E_of(CC, acc % 360) if fix else 0))
        N = np.array([complex(*x["N"]) for x in r])
        Pp = np.array([complex(*x["P"]) for x in r])
        return th, N, Pp
    th, N, Pp = load(cal_files)
    c, *_ = np.linalg.lstsq(np.c_[np.ones_like(th), np.exp(2j * th)], N, rcond=None)
    est2 = np.angle((N - c[0]) * Pp / abs(Pp)) + np.pi
    off = np.angle(np.mean(np.exp(1j * (est2 - 2 * th))))
    res = []
    for f in files:
        th, N, Pp = load([f])
        est2 = np.angle((N - c[0]) * Pp / abs(Pp)) + np.pi
        res.append((np.degrees(th) % 360, np.degrees(np.angle(np.exp(1j * (est2 - off - 2 * th)))) / 2))
    return res


files = [f"{D}/scan{r}_5v.json" for r in "ABC"]
fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.8), sharey=True)
for a, fix, ttl in ((axs[0], False, "Raw encoder as truth"), (axs[1], True, "Encoder + eccentricity model")):
    for (th, err), col, lab in zip(scan_err(files, files[:1], fix), S, ("A, wheel 124-140 deg (cal)", "B, wheel 339-353 deg", "C, wheel 195-210 deg")):
        a.scatter(th, err, s=16, color=col, label=f"{lab}: mean {err.mean():+.0f}, rms {np.sqrt(np.mean(err**2)):.0f}")
    a.axhline(0, color=P["muted"], lw=0.8)
    a.set_xlim(0, 360)
    a.set_xticks(range(0, 361, 90))
    a.set_ylim(-45, 20)
    a.set_xlabel("Rotor angle, deg elec")
    a.set_ylabel("HFI minus truth, deg elec")
    a.legend(loc="lower left", fontsize=7.5, frameon=False)
    ax.title(a, ttl, "region-A calibration applied to all three regions")
fig.tight_layout()
ax.save(fig, f"{OUT}/hub20_calibration_transfer.png", dpi=160)

# 3. ADC glitches: per-tick residual of the injected current, and what rejecting them buys (offline replay)
a1 = np.load(f"{D}/tick_v5.npy")
i = a1[:, 0] + 1j * a1[:, 1]
k = np.arange(len(i))
pat = np.array([i[(k % 8) == m].mean() for m in range(8)])
res = abs(i - pat[k % 8])
fig, axs = plt.subplots(1, 2, figsize=(9.6, 3.6), gridspec_kw={"width_ratios": [2.2, 1]})
a = axs[0]
a.plot(k * 0.05, res, color=S[0], lw=0.7)
a.set_xlabel("Time, ms")
a.set_ylabel("Current minus injection pattern, A")
a.set_xlim(0, 150)
ax.ref_line(a, 1.0, "rejection threshold 1 A", status="warning")
ax.title(a, "1 kHz ADC glitches under injection", "Vh 5 V, hrt running, per-tick alpha-beta current; 2.5-4.9 A single samples every 2 ms")
sys.argv = ["x"]
from glitch_replay import demod, reject  # noqa: E402

vals = []
for thr in (None, 1.0):
    x = i if thr is None else reject(i, thr)[0]
    Pq, Nq = demod(x, 0.025)
    Pq, Nq = Pq[400:], Nq[400:]
    th2 = np.angle(Nq * Pq)
    dd = np.degrees(np.angle(np.exp(1j * (th2 - np.angle(np.mean(np.exp(1j * th2))))))) / 2
    vals.append(round(float(dd.std()), 1))
ax.bars(axs[1], ["as sampled", "glitches rejected"], vals, highlight="as sampled", unit=" deg",
        xlabel="Angle noise sd, deg elec", ylabel="Demod input")
ax.title(axs[1], "Offline replay", "same capture, fs/8 demod, matched P/N filters")
fig.tight_layout()
ax.save(fig, f"{OUT}/hub20_adc_glitches.png", dpi=160)


# 4. Tracking error: standstill, observing under encoder drive, HFI-driven; hall quantization model for scale
def hat_err(f):
    d = np.load(f)
    a = d["a"]
    t = (a[:, 0] + d["E"]) % 360
    eh = w360(a[:, 2] - t)
    return np.arange(len(a)) * float(d["every"]) / 20000, eh


cases = [("standstill (lpfP = lpfN = 0.2)", f"{D}/hrt_still_smed1.npz"),
         ("observing, erun 15 rpm", f"{D}/hrtB_erun_15.npz"),
         ("HFI-driven, xrun 15 rpm", f"{D}/x_B_15.npz"),
         ("HFI-driven, xrun -15 rpm", f"{D}/x_B_-15.npz")]
fig, a = plt.subplots(figsize=(7.2, 3.8))
labs, vals = [], []
for lab, f in cases:
    _, eh = hat_err(f)
    e = w180(eh)
    labs.append(lab)
    vals.append(round(float(np.sqrt(np.mean((e - e.mean()) ** 2))), 1))
labs.append("hall sector centre at standstill (model)")
vals.append(round(60 / np.sqrt(12), 1))
ax.bars(a, labs, vals, highlight="hall sector centre at standstill (model)", unit=" deg",
        xlabel="Angle error sd about the mean, deg elec (mod 180)", ylabel="Condition")
ax.title(a, "HFI angle error vs encoder truth", "Vh 5 V fs/8, plain PLL; halls not connected, so the hall bar is the uniform +/-30 deg sector model")
fig.tight_layout()
ax.save(fig, f"{OUT}/hub20_tracking_error.png", dpi=160)

# 5. Why xrun at 5 rpm loses lock: omega_hat noise -> speed loop -> +/-2 A -> measurement shift
from m8_analyze import E as E2  # noqa: E402

z = np.load(f"{D}/m9_xrun_-5.npz")
a9 = z["a"]
a9 = a9[: len(a9) // 2 * 2].reshape(-1, 2, 3)
enc = a9[:, 0, 0]
mech = float(z["acc0"]) - (np.degrees(np.unwrap(np.radians(enc))) - enc[0]) / 20
th = np.radians((enc + E2(mech % 360)) % 360)
ir = (a9[:, 1, 0] + 1j * a9[:, 1, 1]) * np.exp(-1j * th)
tm = np.arange(len(a9)) * 1.0
eh = w360(a9[:, 0, 2] - np.degrees(th))
em = w180(a9[:, 0, 1] - np.degrees(th))
kk = int(np.argmax(abs(eh) > 60)) + 40
fig, axs = plt.subplots(2, 1, figsize=(7.2, 4.8), sharex=True)
axs[0].plot(tm[:kk], ir.imag[:kk], color=S[0], lw=1.0, label="true iq")
axs[0].plot(tm[:kk], ir.real[:kk], color=S[2], lw=1.0, label="true id")
axs[0].set_ylabel("Rotor-frame current, A"); axs[0].set_xlabel("Time from xrun, ms")
ax.label_lines(axs[0])
ax.title(axs[0], "xrun 3 -5: the speed loop amplifies HFI speed noise",
         f"omega_hat sd {a9[:kk, 1, 2].std():.0f} rad/s elec x kp 0.25 A/rpm -> +/-2 A at a standstill wheel ({mech[kk] - mech[0]:+.1f} deg mech moved)")
axs[1].plot(tm[:kk], em[:kk], color=P["muted"], lw=0.7, label="measurement")
axs[1].plot(tm[:kk], eh[:kk], color=S[1], lw=1.6, label="theta_hat")
ax.ref_line(axs[1], 60, "guard 60 deg", status="critical")
axs[1].set_ylabel("Minus truth, deg elec")
axs[1].set_xlabel("Time from xrun, ms")
ax.label_lines(axs[1])
fig.tight_layout()
ax.save(fig, f"{OUT}/hub20_xrun_loss.png", dpi=160)
print("ok")
