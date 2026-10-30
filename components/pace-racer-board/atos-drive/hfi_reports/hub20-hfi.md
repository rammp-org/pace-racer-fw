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

## Fixes 1-4 (2026-10-30)

Commits bb71213 (rejector), 3d605d9 (encoder correction), 9e5951b (fs/16), 5b2a39b (xrun config + scripts). Image on the
board: `v0.1.0-64-g3d605d9-dirty` on ota_1 (built from the 9e5951b tree before that commit; `usb_reset.py --info`
checked after flash and after the VM cycle). Build dir `build-hub48c`. Raw data `/tmp/hfi/fix/d/`. Halls are now
connected. All HFI-driven tests ran with `hguard 60`.

### Fix 1: glitch rejector (`hrej`)
In the FOC task, before Clarke, per measured phase, only while hrot/hrt inject in raw mode. The prediction is the last
accepted sample plus the same phase's increment one injection cycle earlier, so the injection steps cancel. A sample
more than the threshold off is replaced by the prediction, at most 2 times in a row; then the raw value is taken.
Rejected samples and escapes store the predicted increment, so a glitch or a real level jump never echoes a cycle later.
(A first version that learned increments from held values diverged in the replay at 0.6 A.) Default `hrej -1` = auto
`max(0.6 A, 4 Vh Ts / L)` = 1.24 A at 5 V on hub20; `hrej 0` = off; `hrej` prints the threshold and counters. It feeds
the current loop too, so a glitch no longer kicks the PI. The sampler's trip and plausibility gates are untouched.

| check | off | on |
|---|---|---|
| offline replay of `tick_v5` (firmware-exact demod, `hrej_replay.py`), theta sd, lpf 0.025 / 0.05 / 0.2 | 25.0 / 21.8 / 17.8 deg | **5.8** / 8.5 / 13.3 deg |
| same, \|N\| (true \|Nr\| 0.044 A) | 0.078 A | 0.044 A |
| synthetic fs/8 and fs/16, 2 A steps (tau 1 ms), 0.15 A/tick ramp, noise, no glitches | | 0 rejects, P and N identical |
| bench per-tick captures, pattern outliers > 1 A per 150 ms (3 each) | 12 / 47 / 0 | 1 / 1 / 0 |
| bench per-tick \|N\| | 0.050-0.073 A | 0.049 A |
| bench standstill hat-true sd, lpf 0.01/0.2 (`hrt_run.py`, 3 s) | 5.8 | 4.9 / 5.4 |
| bench standstill hat-true sd, lpf 0.2/0.2 | 4.1 | 3.6 / 4.6 |

Today's glitch rate was lower and burstier than in the morning capture (0-47 outliers per 150 ms vs 22), so the bench
standstill gain is smaller than the replay predicts. About 50 rejects/s at 5 V; escapes 0-6 per run, except 36 in one run.

### Fix 2: encoder eccentricity in firmware (`ecc`, NVS `enc_ecc`)
`ecc c1 s1 c2 s2 c3 s3` (deg elec, rotor = encoder + E(single-turn count angle)) is applied to the control-loop encoder
angle (recomputed only when the count changes), the `enc`/`hrt`/`hpol` prints and `ecal`. Capture mode 2 (the fit's input)
stays raw. Stored on this board: **`ecc -5.56 1.20 -8.58 -11.91 -0.40 -0.72`** (peak 20 deg). `hrt_run.py` skips its
offline E when `ecc` reports on=1.
- Truth check via the halls: hall edges against the corrected encoder have **2-4 deg sd per edge, 0.4-2.3 deg
  direction hysteresis and sector widths 58.4-61.1 deg**. The I/f `hcal` table matches these centres to **2.1 deg sd**
  (mean +0.1). That is two independent sensors agreeing everywhere on the wheel, against the 20 deg error before.
- xrun ±5 rpm, error seen by the guard: raw-encoder sd 15.3-16.2 deg before, 9.4-13.6 deg after (the same as
  the true error). One of the four "before" runs tripped the guard at 6.8 s with errmax 65.9 vs the raw encoder.

### Fix 3: fs/16 (`hrot <Vh> <ms> 16`, `hrt <Vh> <ns_re> <ns_im> <off> 16`)
hrt's per-phase boxcar now holds div/2 fresh samples (8 at fs/16), the fundamental boxcar spans div ticks, and the phasor
comes from a 22.5 deg table. The solve is unchanged and exact on synthetic fresh-phase data at both divs. Div changes
only between runs. The rejector follows the active div.

| | fs/8, 5 V | fs/16, 2.5 V | fs/16, 5 V |
|---|---|---|---|
| \|P\| (hrot, one position) | 0.33 A | 0.33 A | 0.66 A |
| encoder-truth scan, \|Nr\|/\|P\| | 12.8-13.1 % | **13.9 %** (\|Nr\| 0.047 A, resid 0.009) | |
| calibration fit | 4.8 rms / 13 max | 4.2 rms / 11.6 max | |
| standstill hrt, meas-true / hat-true sd (2 runs) | 14.5 / 5.2-5.4 deg | **11.2 / 5.2-6.5 deg** | |
| xrun ±5 rpm, 10.5 s | 7/7 held, sd 9.4-13.6, max 32-50 | **2/2 held, sd 8.1 / 10.6, max 30 / 31** | |

fs/16 calibration: **`hrt 2.5 -0.0000 -0.0031 169.9 16`** (one scan, wheel 163-180 deg; a repeat scan failed to
align and was discarded). Half the injection voltage gives the same tracking. Audible tone not assessed (Alex was not
asked). One fs/16 start seeded on the wrong 180 deg branch (encoder seed, then a flip before the capture armed);
CHECKSEED re-seeds xrun starts.

### Fix 4: low-speed xrun (config, no code)
With fixes 1 and 2 the existing speed PI holds ±5 rpm. Gains compared (fig `hub20_xrun_fixes.png`, `xrun_summary.py`,
held = no guard condition, i.e. >60 deg for 10 ms, within 10.5 s):

| config (hrtg 150 7500 0.2 0 0.2 20) | held 10 s | hat-true sd | wheel speed ripple (sd, 50 ms) |
|---|---|---|---|
| before: sg 0.08 0.5, `hrej 0`, `ecc 0` | 3/4 | 9.8-14.3 | 3.6-4.9 rpm |
| **sg 0.08 0.5** | **7/7** | 9.4-13.6 | **4.0-4.8 rpm** |
| sg 0.25 0.5 (boot default) | 3/4 (loss at 0.37 s) | 12.4-13.3 | 8.5-8.8 rpm |
| sg 0.04 0.3 | 5/6 (loss at 0.40 s) | 10.9-13.1 | 5.0-5.3 rpm |
| xsl 1.0 0.02 1.0 / 0.5 0.01 0.5 (+ sg 0.08) | 2/4 (both reverse lost) | 9.3-11.8 | 3.5-4.3 rpm |

Every loss was at breakaway (first 0.4 s) or a reverse start. Preset: `tools/hfi_bench/xrun_hub.sh <rpm>`. The wheel
still moves stick-slip at 5 rpm (ripple ~4 rpm sd): that is friction against a free wheel's low load, not the estimator.

### Halls
`hs` sector steps cleanly in both directions (0 illegal, 0 glitch). **`hcal`** (I/f 3 A, ±30 rpm, 6 s each way):
**`118.4 179.6 241.7 302.7 3.3 62.7`** (saved). Against the old hint `127.4 186.9 241.3 295.3 354.7 63.2`: -9.0 -7.3
+0.4 +7.4 +8.6 -0.5 deg; the hint sits 4.9 deg sd off the encoder-derived centres, hcal 2.1. Edges in the encoder frame
(direction-averaged, `hall_edges_fit.py`, I/f ±0.5 rpm, 6-7 crossings per edge per direction): 0|1 151.9,
1|2 211.8, 2|3 270.9, 3|4 331.9, 4|5 30.4, 5|0 91.3 deg elec.

**HFI vs halls near edges** (fig `hub20_hall_vs_hfi.png`, `hall_vs_hfi.py`): error vs the corrected encoder, binned by
distance to the nearest hall edge. "Hall" = the sector centre a hall drive uses at standstill.

| distance to edge | 0-5 | 5-10 | 10-15 | 15-20 | 20-25 | 25-30 deg |
|---|---|---|---|---|---|---|
| hall sector centre, rms | 27.4 | 22.6 | 18.0 | 12.8 | 7.7 | 3.3 |
| HFI observing (I/f 0.5 rpm, 1.2 A), rms | 13.6 | 13.3 | 13.3 | 10.9 | 9.4 | 9.0 |
| HFI driving (xrun ±5 rpm), rms | 12.3 | 11.3 | 10.5 | 10.1 | 11.6 | 13.8 |

Within ~18 deg of an edge, HFI is 1.5-2x better than the hall sector; mid-sector, the sector centre wins. Each hall edge
is itself a 2-4 deg absolute angle event. So: run HFI for the start and between edges, re-anchor theta_hat at every
hall edge, and take the 180 deg branch from the hall sector (one observing run flipped branch and spent 81 % of it on
the wrong one; halls make that impossible).

### Anomalies and faults
- **DRV8353 fault 0x0602** once, at an `hrt 5` start during `erun -1` right after a polling run. Recovered with the VM
  cycle (CH2/CH1 off, 4 s, on; `:APPL?` 24.000 V both). The board rebooted (power-on), NVS intact.
- **12.5-13 ms sampler-ISR gaps with 11-13 A on one phase** (max|A| in `s`), three times. All three happened with the
  console busy while injecting at 5 V: twice when a crashed script left `hrt` on and the next script opened the port,
  and once while polling `hrt`+`enc` at 18 Hz for 25 s (the run just before the DRV fault). A frozen 5 V vector into
  0.5 ohm reaches ~10 A in a few ms. Every other `s` window today showed ISR gaps of 89-154 us. No NVS write was reachable
  in those sequences. Root cause NOT found. Mitigation in the scripts: `hrt_run.py` waits for slow replies and always
  sends `stop` + `hrt 0` on exit, and `hall_edges.py` has `POLL=enc` for no-injection polling. Rule for now: no console
  polling while injecting on this motor.
- `erun` overspeeds at low setpoints: `erun 3 1` ran at 10.7 rpm (and earlier 5 -> 8.9). The likely cause is the BSP
  encoder rpm reading 0 below a few counts per 1 ms update (`MIN_DIFF`), so the integrator winds up. Not fixed.
- cavg reads ~47 us whenever HFI is on. That is the `defer_past_tez` busy-wait in `set_duties`, counted as compute
  time, not a load regression (16-18 us otherwise).

### Bench state left
Motor stopped (coast), hrt off, en=1, no DRV fault. NVS: `eofs 273.6`, **`ecc` set (above)**, **hall table = hcal
above**, `fb hall` unchanged. Runtime only: `hrej` auto (the default), `sg 0.08 0.5`, `hrt` div 16 with the fs/16 cal.
Rigol SERIES 24+24 V, 3 A, CH1+CH2 ON (`:APPL?` checked). Lock released.

### Next steps
1. Find the 13 ms ISR gap (console traffic during injection) before any longer HFI drive session. Check with
   `pcprobe` armed during a polling run at low Vh.
2. Hall-anchored HFI: re-anchor theta_hat (and the 180 deg branch) on each hall edge, HFI between edges.
3. fs/16 at 2.5 V as the default operating point once Alex has judged the tone; add a second-region fs/16 scan.
4. Start (breakaway) robustness: all remaining xrun losses happen in the first 0.4 s.
5. Fix the low-speed `erun` overspeed (encoder rpm below MIN_DIFF).
