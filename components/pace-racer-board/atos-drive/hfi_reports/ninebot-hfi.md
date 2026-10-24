# ninebot-hfi: report (2026-10-24)

Task: (1) verify the MT6701 encoder and (2) calibrate its offset on the NineBot S motor on the PACE dyno,
then (3) move the drone-motor HFI work (hrot / enc_scan / hrt / xrun) over to this motor.

## Outcome: BLOCKED at step 1. The motor is not electrically connected to the board.

No step could run. The drive cannot push current into the motor: there is no conduction on any phase pair
with the bridge confirmed live. So the wheel cannot be moved, the encoder cannot be checked against motion,
the offset cannot be calibrated, and there is no HFI response to measure. No firmware was changed or flashed.

## Bench state found (and left)

- Board on `/dev/cu.usbmodem2101`. Running image `v0.1.0-56-g4672270-dirty`, partition ota_1, no core dump,
  not pending verify. `mi`: name=ninebot pp=15 gear=2.50 r=0.323 l_uh=336 vbus=48 vlim=8 maxamps=8,
  enc_cal=1, hall_cal=1.
- Rigol DP2031: SERIES, SOUR1/SOUR2 24.000 V, 3 A, CH1+CH2 ON, idle draw 0.03-0.05 A. Never changed.
- DRV8353: boot checks all fault1=0x0000/vgs2=0x0000. No fault at any point in the session.
- Dyno controller (dynopace Plink: brake `t <nm>`/`r`, torque over RS485): its interface is documented and clear
  (README: console `t`, `r`, `s`, `c` CSV). But no Plink is enumerated on this Mac: the only `/dev/cu.usbmodem*`
  is the PACE board. So the brake and torque sensor were unreachable. They were not needed, since no step could
  move the motor anyway.

## Evidence

| Test | Expected (motor connected, R 0.323 ohm) | Measured |
|---|---|---|
| `hs` halls | a valid sector 0..5 | **0b111, sector -1** (all lines high = unpowered / unplugged) |
| `enc` | cnt changes as the wheel moves | cnt=9878 constant to the LSB for the whole session; field=NORMAL track=OK |
| `enc pu` / `enc pd` (MISO pull test) | floating line follows the pull | cnt stays 9878, so the line is driven (an encoder is attached and answering) |
| Stepped field `th 0..720..0` step 30 deg, `id 3`, 0.6 s settle (`/tmp/hfi/nb/step_scan.py`, `step3A.json`) | encoder moves 1/6 deg per elec deg (120 deg enc over 720 elec) | **0 counts** of motion in either direction |
| Hold `id 2` at th 0/60/.../300 (`/tmp/hfi/nb/phase_chk.py`) | ~2 A, vd ~0.7 V | **vd pinned at +8.00 V (vlim)**, vq at +/-8 V or partly saturated; "current" is a fixed ~0.45 A alpha-beta vector that only rotates with `th` (ADC offset, not current); bus current 0.049 A at every angle (idle 0.049) |
| `rl 1.0 15` (1 V open-loop d step at theta 0) | ~3 A after ~3 ms | flat 0.18-0.22 A (offset) for all 300 samples |
| `r` (DRV registers) while holding `id 2` | COAST bit clear | drv_ctl=0x0000 (COAST clear; 0x0004 when stopped), gate_hs 0x03ff, gate_ls 0x07ff, ocp 0x0120, csa 0x02a0, nFAULT inactive |

Conclusion: the bridge is enabled and applies a saturated 8 V vector at every angle, but no phase pair draws
current. The NineBot phase leads do not reach this board's U/V/W outputs. Possible causes: phase connector unplugged,
leads on another board, or an open in the harness/connector. Hall lines all-high fits the same unplugged
harness. The encoder is wired and answering but static, which fits a wheel that never moved (we cannot tell yet
whether it would follow the wheel; that is the step-1 check still to do).

Minor: `s` showed max|A| 5/4/0 per phase during the saturated holds, against 1/1/0 idle, with imp/rej 0 and
filtered currents ~0.4 A. These are probably single-sample switching spikes with an open load. Not a concern, but
worth a look if they persist once the motor is connected.

## What was NOT done

Encoder-vs-motion check, offset calibration (stored offset is still the drone's 316.35 deg, cal=1: **erun/eiq/xrun
on this motor will commutate at the wrong angle until it is recalibrated**), hrot Vh sweep, enc_scan saliency
fit, hrt standstill/slow-spin/HFI-driven tests. No firmware changes.

## To resume (once the phase leads and hall connector are on this board)

1. Quick sanity check: `rl 1.0 15` + `capdump` should show ~3 A with tau ~1 ms (L/R). `hs` should show a valid sector.
2. Step 1: `python /tmp/hfi/nb/step_scan.py 3 30 720 0.6 out.json`. The fit slope should be +/-0.1667 deg enc per deg
   elec; the sign gives direction. If the brake drag holds the rotor at 3 A, raise to 5 A (<= 8 A rule).
3. Step 2: in the same data, offset = circmean(th - 6*enc) over the forward and reverse passes. The difference is
   friction hysteresis. Cross-check with `ecal 5` and with the old known-good ~352.5 deg. Validate with `erun 3 30 1`
   at ofs and ofs+/-20 (compare the stream iq). Store with `eofs`.
4. Step 3: L 336-395 uH at fs/8 gives |Z| ~5.3 ohm. Start `hsweep.py - 3 8 1 0.5 1 2 3` and expect |P| ~0.1/0.19/0.38/0.57 A.
   Then `enc_scan.py <Vh> 4 800 15 scan.json` (align with 4 A; the hub has heavy drag) and `hrt_cal.py`.
   Note: at 48 V the dead-time voltage error is ~0.26 V, small against a 2-3 V Vh.
