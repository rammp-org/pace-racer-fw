# hub20-hfi: HFI on the ZLTech hub motor, PACE racer board (2026-10-30)

Task: calibrate the MT6701 (magnet stuck on the outside of the hub, 1:1) and the halls on the 20-pole-pair wheelchair hub
motor, then characterize rotating-injection HFI against the encoder. Bench: racer board on USB (`/dev/cu.usbmodem2101`;
the `usbmodemmm_racer1` name in the brief did not exist), Rigol DP2031 SERIES 24+24 = 48 V / 3 A at 169.254.146.149,
MHO984 clamp on phase A. Free wheel, no brake.

Firmware: no source change. Rebuilt HEAD (91b5d50) with `-DATOS_MOTOR=hub20 -DATOS_VBUS=48 -DATOS_ENC_GEAR=-1`
(`build-hub48n`), running `v0.1.0-60-g91b5d50` on ota_0 (verified with `usb_reset.py --info`).
Raw data: `/tmp/hfi/hub/`. Scripts: `tools/hfi_bench/` (new ones listed at the end).

## TL;DR

- **Encoder** reads opposite to the drive: `ATOS_ENC_GEAR=-1`. **Offset 273.6 deg** (stored, cal=1). The magnet is not
  concentric: a fixed encoder-vs-rotor error of **up to 20 deg elec (1 deg mech)** around the wheel, fitted as a 3-harmonic
  model. It explains the "region-dependent HFI offset" seen on the NineBot too.
- **Halls are dead on this bench**: constant `0b011` (A=0, B=1, C=1) while the wheel turned 20+ electrical revolutions.
  No hall table was measured (connector or wiring; needs Alex).
- **Saliency is usable**: Vh 5 V fs/8, |P| 0.34 A, **|Nr|/|P| 12.8-13.1 %** in three wheel regions, residual 0.008-0.012 A
  (4-5x below Nr). With the eccentricity model, one calibration (`hrt 5 -0.0062 -0.0091 173.4`) gives **4.9 deg rms /
  13 deg max** over 72 positions in three regions. Without it, the cross-region error is 25-28 deg.
- **Continuous tracking is noise-limited by 1 kHz ADC glitches** (single samples of 2.5-4.9 A every 2 ms, passed straight
  through because the median filter is bypassed during injection). Standstill hat-enc sd: 14.9 deg with the
  default filters, **7.5-9.3 deg** with matched P/N filters. An offline replay with a pattern-synchronous glitch
  rejector gives 22 -> **5.7 deg** on the same capture.
- **HFI-driven** (guard 60, plain PLL): `xrun 3 +/-15 2 45` ran **6 s each, no trip, hat-enc sd 13.7 / 10.6 deg**
  with `hrtg 150 7500 0.2 0 0.2 20` + `sg 0.08 0.5`. At +/-5 rpm it trips after 0.1-6 s. Cause: omega_hat noise x speed-loop kp
  -> +/-2 A bangs -> the measurement shifts -> branch flip.
- No DRV faults, no trips other than the guard, no core dumps.

## 1. Sanity

**R/L step** (`rl 1.0 15`). The free wheel moves during a step unless it is pre-aligned. The current then peaks at ~1.7 A
and sags (back-EMF from a ~3 rad/s swing at only 1 V of drive). Clean step: `th 0`, `id 2`, release by `stop` (Hi-Z
leaves the rotor where it is), then step:

| | final current | time constant | L (alpha axis, rotor aligned) |
|---|---|---|---|
| board | 2.37 A | 2.53 ms | 1.07 mH (R_eff 0.42 ohm incl. dead-time) |
| scope clamp, phase A | 2.50-2.57 A | 2.31 ms | |

Unaligned positions gave 1.7 ms / 1.1 mH. The HF admittance (below) implies ~0.95 mH at 2.5 kHz. The profile's 804 uH
is on the low side for this motor/board. **The phase-A clamp reads inverted** on this bench (board +I = scope -I):
trigger on the falling edge. The clamp DC offset also drifts (-0.04 to -1.3 A between captures), so measure it first.

**Halls**: `hs` = `0b011`, sector 4, steps 0 throughout every spin (I/f, erun, epos: more than 10 wheel revolutions).
Dead. `fb` is `hall` (NVS), so **`epos` ran away at its maxrpm** (pos stays 0, the error never closes). It turned
~10 wheel revolutions at the 20 rpm cap until stopped. There is no hall-liveness check in the position loop.
Left `fb hall` untouched (it is persisted).

## 2. Encoder calibration

**Sense**: `run 2 10 2` (+10 rpm) made `acc` fall: the encoder reads opposite to the drive. Rebuilt with
`-DATOS_ENC_GEAR=-1`. After that, enc/th slope is +1.000 in both directions.

**Offset**: three methods, all consistent once two traps are handled:

| method | result |
|---|---|
| I/f 10 rpm, cap mode 2, full wheel turn each way, 3 A and 6 A (`enc_profile.py`) | **273.6 deg** (fwd 276.6 / rev 270.5) |
| `ecal 4` (firmware, d-axis at 4 angles x 2 directions, one ~18 deg mech patch) | 265.4 (consistency 0.996) |
| eccentricity model evaluated at the ecal patch (mech ~342 deg) | predicts 266.3 locally (ecal 265.4) |

Trap 1: **`run` puts the I/f current on the q axis** (`iqref = amps`, `idref = 0`), so an unloaded rotor sits at th + 90.
Cap-mode-2 "th - enc" needs +90 deg (184.0 -> 274). `ecal_if.py` prints the uncorrected value; use `enc_profile.py`.
Trap 2: **eccentricity** (fig `hub20_encoder_eccentricity.png`). "rotor - encoder" vs wheel angle has a 1st harmonic of
5.6 deg and a 2nd of 14.6 deg elec, the same at 3 A and 6 A and in both directions. So it is encoder error, not torque or
lag. Model (deg elec, rotor = encoder + E(phi), phi = `acc` mod 360):
`E = -5.56 cos phi +1.20 sin phi -8.58 cos 2phi -11.91 sin 2phi -0.40 cos 3phi -0.72 sin 3phi` (peak 20 deg).
**Stored `eofs 273.6`** (the global mean). Any single-patch calibration is off by up to +/-20 deg elsewhere on the wheel.

Validation: `erun 3 20 2` / `erun 3 -20 2`: 20.0 rpm, rpm sd 0.65 / 0.94, **iq 0.21 / 0.20 A** (drag), p95 |iq| 0.33-0.41 A.

**Hall table**: not possible (halls dead). The stored table (`hs` centers 301.8 0.5 56.1 109.7 170.3 233.9) is from another
motor and unverified.

### Side finding: "0 A" in HOLD is not 0 A
With id = iq = 0 in HOLD, the free wheel swung to the same electrical angle (~227 deg) from anywhere. With `stop` (Hi-Z)
it stayed put. The clamp shows **-0.175 A DC on phase A** at a commanded zero. That is a ~0.26 A error vector from the
current-sense zero, which is enough to drag a free hub wheel (friction ~0.3 A). `z` (re-zero, bridge braked) halved it to
-0.10 A. The rest was cancelled by commanding `th 0, id 0.10, iq 0.107` (drift during 6 injection bursts: 87/46 deg ->
11/10 deg). All HOLD-mode HFI work below uses that compensated zero. During injection the dither removes stiction, so
the uncompensated error moves the rotor even faster.

## 3. HFI

### 3a. Vh sweep (fs/8, one position, `hsweep.py 120 3 8 1 1 2 3 4 5 6`)

| Vh | \|P\| fresh (A) | repeat | N/P | rej |
|---|---|---|---|---|
| 1 | 0.058 | 0.3 % | 0.17 | 0 |
| 2 | 0.121 | 1.2 % | 0.10-0.12 | 0 |
| 3 | 0.186 | 0.4 % | 0.11-0.12 | 0 |
| 4 | 0.264 | 1.1 % | 0.10-0.11 | 0 |
| **5** | **0.339** | **0.4 %** | 0.10-0.11 | 0 |
| 6 | 0.402 | 1.1 % | 0.12-0.13 | 0 |

Admittance 0.067 A/V (|Z| 15 ohm at 2.5 kHz). **Chosen Vh = 5 V** (6 V is the firmware cap `kHfiMaxVolts`). The rotor
drifted 127 -> 194 deg during this sweep (residual sense offset; see above), so 2th moved with it. **Audible tone: not
assessed by me**; Alex was at the bench. **fs/16: not supported**: `hrot` accepts div 4 or 8 only (`g_hrot_div`), and
`hrt` is hard-wired to fs/8. Adding 16 to `hrot` is a 2-line change (the fresh-phase solve works for any div >= 8). Not
made, per the explain-before-editing rule.

### 3b. Saliency vs encoder truth (`enc_scan2.py 5 3 800 15`, 24 positions x 3 wheel regions)

| region (wheel deg) | \|P\| | \|Nr\| | \|Nr\|/\|P\| | \|Ns\| | residual rms | self-cal rms / max |
|---|---|---|---|---|---|---|
| A 124-140 | 0.340 | 0.0434 | **12.8 %** | 0.0105 | 0.0084 | 4.8 / 13.0 deg |
| B 339-353 | 0.342 | 0.0449 | 13.1 % | 0.0108 | 0.0099 | 5.2 / 13.0 |
| C 195-210 | 0.342 | 0.0440 | 12.9 % | 0.0132 | 0.0121 | 4.1 / 10.1 |

Other harmonics are all <= 0.01 A. Calibration transfer (fig `hub20_calibration_transfer.png`):

| truth | A-cal on B | A-cal on C | joint A+B+C (72 pts) |
|---|---|---|---|
| raw encoder | 24.9 rms (mean -24) | 28.0 rms (mean -28) | 13.2 rms / 30 max |
| encoder + eccentricity model | **5.0 rms** | **4.9 rms** | **4.9 rms / 13.4 max** |

So the hub rotor's saliency is uniform around the wheel. The position-dependent offset was the encoder. Calibration
in the true-rotor frame: **`hrt 5 -0.0062 -0.0091 173.4`**. Saliency is ~0.7x the NineBot's (18 %), but |Nr| is
only 0.044 A against the NineBot's 0.108 A, because |P| is half as big at the same Vh.

### 3c. Continuous tracker (`hrt`), plain PLL (hrtm/hrtk/hrtn/cff/xsl/hrtc/hrtb/hrtz = 0), `hguard 60`, `hseed enc`

Error = hat - (encoder + E), deg elec, sd about the mean, mod 180 (`hrt_run.py`, `hrt_stats.py`):

| condition | settings | mean | sd | max | 180-deg flips |
|---|---|---|---|---|---|
| standstill | `hrtg 300 30000 0.01 0 0.2 20` (brief's default) | -8.4 | **14.9** | 53 | 0 |
| standstill | lpfN 0.05 / 0.02 (lpfP 0.01) | | wrong branch from the seed | | |
| standstill | **lpfP = lpfN = 0.2** | -7.0 / -6.1 | **9.3 / 7.5** | 46 / 31 | 0 |
| standstill | Vh 6, lpfP 0.01 lpfN 0.2 | -3.2 | 11.9 | 49 | 0 |
| observing, `erun 3 +/-5 2` (ran at 8.9 rpm) | 300/30000, 0.01/0.2 | +2.5 / +3.5 | 17.1 / 19.6 | 88-90 | 4 / 2 per 6 s |
| observing, `erun 3 +/-15 2` | 300/30000, 0.01/0.2 | 0.0 / -2.9 | 16.7 / 22.0 | 89-90 | 2 / 6 |
| observing, erun 5 / 15 / -15 | 150/7500, 0.2/0.2 | ~0 | 20.5 / 15.9 / 25.4 | 89-90 | 3 / 1 / 8 |

Why matched filters help: arg P jumps by ~40 deg (one fs/8 tick of write latency) many times a second. A latency slip
rotates P and N oppositely and cancels in arg(N P) only if both have the same filter.

**Root cause of the noise: 1 kHz ADC glitches** (fig `hub20_adc_glitches.png`, `tickcap.py`). Per-tick alpha-beta current
under injection has single-sample spikes of 2.5-4.9 A (a 4.3 A step in 50 us would need 69 V across 0.8 mH: not real
current), recurring every 40 ticks (2 ms) in bursts, phase-locked to the PWM. They show up as +/-500 Hz / 1 kHz lines in
raw per-cycle N (0.28 A rms in 400-1250 Hz, against |Nr| 0.044 A). While injecting, the sampler bypasses the median (`smed 1`)
and widens the slew gate to 10 A, so they pass. **Prior art tried**: `smed 2` (force the median on) breaks the fs/8
response (|P| halves, arg P moves ~90 deg, N/P inconsistent 0.07 vs 0.35). Not usable. **Offline replay** (`glitch_replay.py`) of a
sliding fs/8 demod with matched filters: 22.0 deg -> **5.7 deg** sd with "reject a sample if |i[k] - i[k-8]| > 1 A, use
i[k-8]". This also restores |N| from 0.074 to 0.042 A. The likeliest source is a 1 kHz task on the ADC/SPI side (encoder
SSI task, or the ethernet SPI). Not identified.

**HFI-driven** (`xrun`, guard 60, vmax set explicitly because the default governor is max(4|rpm|, 200) = 200 rpm, seed
check |hat-enc| < 30 with re-seed retries):

| run | settings | result | hat-true mean / sd | wheel |
|---|---|---|---|---|
| xrun 3 5 2 30 | 300/30000, 0.2/0.2, sg 0.25 0.5 | tracked 1.7 s, then guard | +3.6 / 12.8 | +3 deg |
| xrun 3 -5 2 30 | same | guard at 0.09 s | +8.5 / 19.2 | 0 |
| xrun 3 +/-5 2 30 | 300/30000, sg 0.08 0.5 | 1.1 / 2.1 s | +4.4 / 14.0, -3.1 / 12.4 | +5 / -17 deg |
| xrun 3 5 2 30 | **150/7500, sg 0.08 0.5** | 6 s tracked, guard near the end | +7.9 / 18.5 | +124 deg |
| xrun 3 -5 2 30 | same | 1.15 s | +5.9 / 9.6 | -12 deg |
| **xrun 3 15 2 45** | **150/7500, sg 0.08 0.5** | **6 s, no trip** (errmax 67 raw enc) | +1.3 / **13.7** | +428 deg |
| **xrun 3 -15 2 45** | same | **6 s, no trip** (errmax 50) | +0.9 / **10.6** | -446 deg |

Failure mechanism (fig `hub20_xrun_loss.png`, cap mode 9): at 5 rpm the wheel sits still while omega_hat
swings +/-20-36 rad/s elec (glitch noise). The speed loop (kp 0.25 A/rpm) turns that into +/-2 A iq bangs, with ~400 Hz
bursts. The current shifts the measurement and theta_hat walks off (under 3 deg mech moved before the loss in the -5 run).
Seeding from one early sample picks the wrong 2theta branch about 1 in 3 starts; a re-seed fixed it every time.

### 3d. Drive-current effect (`m8_analyze.py`, true rotor-frame current from encoder + E)

| | bins | measurement shift |
|---|---|---|
| id steps 0 -> 3 A along the rotor (standstill) | 0 / 1 / 2 / 3 A | +2.4 / +1.4 / +0.3 / +9.4 deg (+/-2) |
| inertial iq from erun +/-20 rpm reversals (0.15 s ramps) | \|iq\| < 0.5 / 0.5-1 / 1-2 A | -3..+6 / +3 / +11..+19 deg (+/-10) |

d current up to 3 A shifts the angle by less than ~7 deg (small d-axis saturation, as on the NineBot). With no brake
the q-axis data stop at ~1-2 A and are noise-limited (per-sample sd 25-35 deg from the glitches). At <= 1 A there is no
shift beyond +/-5 deg; at 1-2 A it is +10..+20 deg. A loaded (brake or locked-rotor) map is still needed before `hrtn`/`hrtc` can be fitted.

### HFI vs halls near edges
Not measurable (halls dead). For scale (fig `hub20_tracking_error.png`): a hall drive at standstill knows the angle only
to its 60 deg sector, a uniform +/-30 deg error (17.3 deg sd, 30 deg at an edge). HFI at standstill is 7.5-9 deg sd
(4.9 rms with 800 ms averaging) and the same at any angle: there is no edge-specific behaviour in the 72-point scan.
Once halls work, `hrt` + halls would let the start and the first sector run on HFI and hand over to halls at speed.

## Anomalies / safety
- No DRV faults, no VM cycles, no core dump. Max |A| 9 per phase (6 A I/f calibration). Guard trips only in xrun tests.
- `epos` runaway with `fb hall` and dead halls (above): the position loop needs a hall-liveness check.
- `hrt_run.py` died on two runs before sending `xrun` (encoder anchor parse raced the reply). It left `hrt` injecting in
  HOLD until the next script stopped it. Fixed (waits for the reply).
- The `erun 3 5 2` speed loop settled at 8.9 rpm instead of 5 (twice). 15 and 20 rpm were exact. Not investigated.

## Bench state left
Motor stopped (coast), hrt off, en=1, no fault, image `v0.1.0-60-g91b5d50` (gear -1). NVS: **`eofs 273.6`** (cal=1;
was 95.0 from the NineBot), `fb hall` and the old hall table unchanged. Runtime only (reset by reboot): sense re-zero (`z`),
`sg 0.25 0.5` restored, `smed 1`, `hrtg 300 30000 0.01 0 0.2 20`. Rigol SERIES 24+24 V, 3 A, CH1+CH2 ON (`:APPL?`
checked), untouched. Lock released.

## Next steps
1. **Glitch rejector in `hrt`/`hrot`** (pattern-synchronous, |i[k]-i[k-8]| > 1 A -> hold i[k-8]). The replay predicts ~4x
   less angle noise. Then find the 1 kHz source (encoder SSI task vs ethernet SPI) and fix it at the root.
2. Encoder eccentricity: put E(phi) (6 coefficients) into the firmware encoder angle, so `erun`, `ecal`, the hrt guard
   and every logged "truth" are right everywhere on the wheel, not only near one patch.
3. Halls: check the connector/supply (A=0 B=1 C=1 constant), then `hcal` and the HFI-vs-hall edge comparison. Add a
   hall-liveness gate to `epos`/`fb hall`.
4. xrun at low speed: lower `sg` kp or filter omega_hat into the speed loop; seed from an average, not one sample.
5. HOLD "0 A" sense offset: re-zero after warm-up, or estimate it online. A free wheel aligns to 0.15-0.26 A of error.
6. fs/16 in `hrot` (2 lines) for the quieter-injection comparison; then a loaded q-axis saliency map with a brake.

## Scripts added (`tools/hfi_bench/`; all take `PORT` or auto-detect `/dev/cu.usbmodem*`)
`rl_hub.py` R/L step + scope (inverted clamp, falling trigger) | `spin_watch.py` poll enc/halls during a command |
`enc_profile.py` + `enc_profile_fit.py` offset + eccentricity from I/f both ways (q-axis +90 handled) | `ecal_if.py`
(superseded; prints the offset without +90) | `erun_check.py` erun smoothness/iq | `dc_offset.py` clamp DC at Hi-Z vs
HOLD 0 A | `drift_test.py` rotor drift under injection with/without zero compensation | `enc_scan2.py` saliency scan for
a free wheel (compensated zero, enc before/after, acc logged) | `hrt_cal2.py` Ns/off with the eccentricity fix and
cross-region checks | `hrt_run.py` hrt logging with an absolute encoder anchor, CHECKSEED, CAPMODE 5/8/9, stops before dumping |
`hrt_stats.py` mod-180 stats + branch flips | `ncap.py` raw per-cycle N/P spectra | `tickcap.py` per-tick current under
injection | `glitch_replay.py` offline demod with glitch rejection | `m8_analyze.py` error vs true id/iq |
`make_figs_hub20.py` the five figures.
