# ninebot-hfi: report (2026-10-24)

Task: (1) verify the MT6701 encoder and (2) calibrate its offset on the NineBot S motor on the PACE dyno.
Then (3) carry the drone-motor HFI work (hrot / enc_scan / hrt / xrun) over to this motor.
Firmware: the unchanged NineBot 48 V build `v0.1.0-56-g4672270-dirty` (build-ninebot48). **No firmware changes.**
Data and scripts: `/tmp/hfi/nb/`.

## Session 1: blocked (motor phases unplugged)

The first attempt found no current at any angle. The bridge was live (COAST clear, no fault), and the current loop sat
saturated at vlim 8 V with 0.049 A of bus current. `rl 1.0 15` was flat. Alex confirmed the phase leads were unplugged
and connected them. Evidence: `phase_chk.py` and `rl1.txt`.

## Session 2 (motor connected): results

### Sanity check
- `rl 1.0 15`: 3.37 A steady state. R_eff 0.296 ohm (includes dead-time), tau 2.5 ms, so L ~0.74 mH on the
  alpha axis (rough single-step fit).
- **Halls still read 0b111 / sector -1** (all lines high: the hall connector is unplugged or unpowered). Everything
  below uses the encoder and the d-axis field only; `hrun` is unusable until the halls are fixed.
- The dynopace controller (brake/torque sensor) is not connected to this Mac, so there is no brake and no torque
  reading. Its interface is documented (`t <nm>`, `r`).

### Step 1: encoder moves with the wheel: PASS
Stepped d-axis field at 3 A, th 0 -> 720 -> 0 deg elec in 30 deg steps (`step_scan.py`, `step3A_b.json`):
- 720 deg elec forward moved the encoder +123.2 deg. Slope 0.1651 deg enc per deg elec, so **elec/enc = 6.06**
  (expected 6.00 = 15 pp / 2.5). The sign is positive and matches `kEncGear` +2.5.
- `erun 3 +/-30 1`: about +2410 / -2420 deg of encoder travel per run, matching 2.5 x 30 rpm. Field NORMAL, track OK.
- Hysteresis between forward and reverse steps is ~8.5 deg enc (~50 deg elec at 3 A): friction/drag with a free wheel.

### Step 2: encoder offset = 95.0 deg (stored, cal=1)
| method | offset |
|---|---|
| stepped field, forward / reverse / circular mean | 105.7 / 76.2 / **91.1** |
| `ecal 5` (firmware, 4 angles x 2 directions) | **99.2** (consistency 0.995) |
| minimum-iq fit, `erun 3 +/-30 1` at offsets 45..145 (iq = I0/cos(ofs-ofs0)) | **94.8** (fwd 98.0, rev 91.8), I0 1.25 A |

Stored `eofs 95.0`. It survived a VM power cycle (`enc`: ofs=95.0 cal=1). At ofs+/-20 the run needs 1.21-1.36 A
against 1.18-1.27 A at 95, which matches cos(20) = 0.94. The old notes' 352.5 deg no longer applies: the encoder
mount and zero have changed.

### Step 3a: Vh sweep (`hsweep.py - 3 8 1 ...`, fs/8, one position)
| Vh | \|P\| fresh (A) | repeat | N/P | 2th (deg) |
|---|---|---|---|---|
| 0.5 | 0.054 | 2 % | 0.15-0.19 | 106-114 |
| 1 | 0.123 | 0.4 % | 0.18 | 84-86 |
| 2 | 0.252 | 1.3 % | 0.22-0.23 | 62-64 |
| 3 | 0.361 | 0.3 % | 0.20 | 76-79 |
| 4 | 0.479 | 1.2 % | 0.16-0.18 | 81-82 |
| **5** | **0.613** | **0.3 %** | 0.150-0.154 | 79-81 |
| 6 | 0.73 | 3 % | 0.13-0.18 | 85-131 (unstable) |

The admittance is about 0.12 A/V (|Z| ~8.2 ohm at 2.5 kHz, so ~0.52 mH). No `rej`/`esc` at any level.
**Chosen Vh = 5 V (|P| 0.61 A).** 6 V scatters by about 50 deg in 2th.

### Step 3b: saliency vs encoder truth (`enc_scan.py 5 4 800 15`, 24 positions x 2 regions)
| scan | \|P\| | \|Nr\| (rotor 2th) | saliency \|Nr\|/\|P\| | \|Ns\| | residual rms | HFI-enc rms / max (self-cal) |
|---|---|---|---|---|---|---|
| region A (scan5.json) | 0.589 | 0.108 | **18.3 %** | 0.017 | 0.023 | **4.1 / 10.4 deg** |
| region B, wheel +223 deg (scan5b.json) | 0.590 | 0.103 | 17.4 % | 0.017 | 0.033 | 7.7 / 17.6 deg |
| joint calibration (48 pts, 261 deg of wheel) | | | | | | **9.0 / 24.4 deg** |

The rotor term is 3-5x the residual: this motor has strong, usable saliency, about twice the drone's 10-12 %. But
the offset term moves by ~13 deg elec between wheel regions: region-A cal on region-B data gives 15.2 rms. Because of
the 6x elec/enc multiplier, encoder or gear runout (about 2 deg of encoder error) could cause this just as well as
the rotor. It is not resolved. Calibration used: **`hrt 5 0.0098 0.0133 -177.0`**.

### Step 3c: continuous tracker (plain PLL: hrtm/hrtk/hrtn/cff/xsl all 0, `hrtg 300 30000 0.01 0 0.2 20`, `hguard 60`)
hat-enc in deg elec (`hrt_log.py`, mode 5):

| condition | mean | sd | p95 | max |
|---|---|---|---|---|
| standstill, zero current | +5.3 | **5.3** | 11.4 | 28 |
| HFI observing, `erun 3 10 1` | -3.1 | 10.0 | 19.6 | 35 |
| `erun 3 30 1` | +3.1 | 14.8 | 31.3 | 61 |
| `erun 3 -10 1` | -3.1 | 13.2 | 26.7 | 57 |
| `erun 3 -30 1` | -5.5 | 16.2 | 30.1 | 66 |

While spinning, 30-40 % of the hat error variance is a function of electrical angle. The dominant part is a
**2θ term of 7-12 deg** (a mis-fitted Ns or a second saliency harmonic, which a better calibration can correct).
The rest is noise correlated over 13-19 ms.

HFI-driven (`xrun`, theta from hrt, guard 60, governor 4x the speed setpoint, 6 s windows):

| run | result | hat-enc mean / sd / max | wheel travel |
|---|---|---|---|
| xrun 3 10 1 | **held 6 s** (errmax 58) | +3.9 / 13.1 / 55 | +313 deg |
| xrun 3 -10 1 | **held 6 s** (errmax 59) | -6.4 / 15.0 / 57 | -324 deg |
| xrun 3 30 1 | guard trip at 0.49 s (breakaway, 2θ flip) | -1.6 / 11.1 before | +11 deg |
| xrun 3 -30 1 | guard trip at 0.35 s (breakaway) | +6.3 / 24.4 before | -5 deg |
| xrun 3 30 3 (3 s ramp) | ran 5.2 s, then guard trip | +3.1 / 15.4 before | +616 deg |
| xrun 3 -30 3 (3 s ramp) | **held 6 s**, no guard trip (errmax 75) | -3.2 / 15.5 / 69 | -773 deg |

As on the drone, the failures happen at breakaway or acceleration: hat jumps 60-95 deg within ~25 ms. The 10 rpm
runs keep errmax at 55-59, just under the 60 deg guard.

### Step 3d: drive-current effect (no brake, so d-axis only)
`erun 3 0` holds position while `hid` adds d current and HFI observes:

| id | 0 | +1 | +2 | -1 | -2 | 0 |
|---|---|---|---|---|---|---|
| meas-enc mean (deg) | -16.0 | -15.1 | -12.6 | -15.0 | -13.0 | -16.1 |
| hat-enc sd (deg) | 8.5 | 12.2 | 13.8 | 15.5 | 13.0 | 9.2 |

d current shifts the measurement by at most 3.5 deg at ±2 A: d-axis saturation is small on this motor. The -12..-16
deg mean at this position is the position-dependent calibration error described in 3b. The q-current/load test
needs the brake or a locked rotor.

## Anomalies / safety

- **DRV fault 0x060a (FAULT + VDS_OCP, VDS_HB + VDS_HC)** after the first HFI-driven run. That run was malformed by
  my own error: a zsh loop did not split the arguments and sent `xrun 3 10 40 1`, a 40 s ramp with a 1 rpm
  governor. The rotor rocked, hat locked ~26 deg ahead (meas followed it), then the guard tripped at -94 deg. The
  fault was found by the 5 s fault poll, so its exact time is unknown. The same `s` window showed **FOC cmax 11.2 ms
  and ISR gap 12.6 ms**, against <=185 us in every other run. Frozen duties for ~12 ms at 48 V into 0.3 ohm reach the
  ~15-20 A VDS level, so a stall is the likeliest mechanism. Whether the stall caused the fault or followed from
  the fault-disarm path is open. Recovered by the VM cycle: POWERON boot, no core dump, offset preserved. No other
  fault in 9 more driven runs.
- **Seeding picks the wrong 2θ branch sometimes**: one run started with hat ~170 deg off. The guard caught it. The
  seed (`hrt_ticks == 201`) uses one estimate taken soon after start. Workaround used: `xseed.sh` checks
  |hat-enc| < 30 before `xrun`.
- `s` max|A| rises to 5-6 A per phase during driven runs, with imp/rej 0.
- Halls dead (0b111). The stored hall table is unverified.

## Bench state left
Motor stopped (coast), hrt off, en=1, DRV fault1=0x0000, image v0.1.0-56-g4672270-dirty (no core dump). Encoder
offset 95.0 deg stored (cal=1). Rigol SERIES 24+24 V, 3 A, CH1+CH2 ON, untouched apart from the one recovery cycle.
Lock released. The MISO pull was left at `enc pu` from session 1 (harmless; cleared by the VM-cycle reboot).

## Next
1. Fix the 2θ error term: a joint Ns + e^{-j2θ}/e^{j4θ} calibration over a full wheel revolution. Also check whether
   the region-dependent offset is encoder/gear runout (repeat the step scan over a full wheel turn).
2. Breakaway: the drone's `hrtm`/`cff`/`xsl` set and `hrtn` refitted for this motor. Fit Kt/J from an erun capture
   first. A slower PLL ramp start (3 s ramps already help).
3. Investigate the 11 ms FOC stall (add a timestamped stall log) before longer or loaded HFI runs.
4. Re-seed: delay or average the seed, or re-check the branch once the P/N filters settle.
5. Load tests need the dynopace Plink on USB (brake `t <nm>`). Also reconnect the halls.
