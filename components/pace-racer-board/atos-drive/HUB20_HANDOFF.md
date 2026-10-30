# Hub20 HFI: handoff for the next agent (2026-10-30)

You are continuing HFI (high-frequency injection) work on the **ZLTech wheelchair hub motor (`hub20` profile) driven by
the PACE racer board**. HFI works on this motor. The product goal is **smoother starts and cleaner commutation near
hall edges**: halls stay the primary sensor, and HFI fills in the angle at standstill and near the edges.

Read this file, then `hfi_reports/hub20-hfi.md` (the full measurement record, 340 lines), then the "START HERE" section
of `HFI_HANDOFF.md` (the drone-motor history and the measurement-chain lessons). Do not re-learn what those files record.

## Where things stand

| Item | State |
|---|---|
| Branch | `alexchunlin/high-frequency-injection` (worktree `~/orca/workspaces/pace-racer-fw/high-frequency-injection`), HEAD `42d88ed` plus this file. Not pushed past draft PR #20 (base `feat/atos-drive`). |
| Board firmware | `build-hub48c`: `-DATOS_MOTOR=hub20 -DATOS_VBUS=48 -DATOS_ENC_GEAR=-1`. Check with `mi`: name=hub20 pp=20 gear=-1.00 vbus=48. |
| Saliency | 12.8-13.9 % (\|Nr\|/\|P\|), residual 4-5x below the rotor term, same in all wheel regions |
| Standstill HFI angle | 4.9 deg rms (800 ms averaging), about 5-7 deg sd live with the glitch rejector |
| HFI-driven `xrun ±5 rpm` | held 10 s in 7/7 runs with `sg 0.08 0.5` (`tools/hfi_bench/xrun_hub.sh <rpm>`) |
| Halls | calibrated: `hcal` = `118.4 179.6 241.7 302.7 3.3 62.7` (in NVS). Edges in the encoder frame: 0\|1 151.9, 1\|2 211.8, 2\|3 270.9, 3\|4 331.9, 4\|5 30.4, 5\|0 91.3 deg elec |
| HFI vs halls | Within about 18 deg of a hall edge, HFI is 1.5-2x better than the hall sector centre (11-14 vs 18-27 deg rms). Mid-sector, the sector centre wins. |
| Encoder truth | MT6701 on the outside of the hub, 1:1, reversed (gear -1). Offset `eofs 273.6`, eccentricity model `ecc` (6 coefficients, NVS). Agrees with the halls to 2.1 deg. |
| Open safety issue | **13 ms sampler stalls with 11-13 A** during console traffic while injecting, and one DRV fault 0x0602. See Task 1. |

## Hardware and bring-up

| Thing | How |
|---|---|
| Racer board | USB, `/dev/cu.usbmodemmm_racer1` (not `usbmodem2101`). Powered from the motor bus: no bus means no USB. Alex has an isolation circuit that stops USB-C back-powering; a few volts and 0 A on the supply means it is back-powered. |
| Motor bus | Rigol DP2031 at **169.254.146.149**, raw SCPI on TCP 5555 (`tools/hfi_bench/scpi.py HOST 'CMD'...`, binds to en7). **Series mode, 24 + 24 V = 48 V, 3 A.** |
| Rigol quirk | `:SOUR1:VOLT?` can read 24 while the real setpoint is 0. **Trust `:APPL? CH1` / `:APPL? CH2`.** Set with `:INST:NSEL 1` `:VOLT 24` `:CURR 3` `:INST:NSEL 2` `:VOLT 24` `:CURR 3`. |
| Scope | Rigol MHO984 at 192.168.1.101:5555. The Mac needs the alias `sudo ifconfig en7 alias 192.168.1.50 255.255.255.0` (macOS password dialog via `osascript ... with administrator privileges`; it is lost on reboot). CH1 = current clamp on **phase A**, 0.01 V/A, probe ratio 1, multiply by 100 for amps. Readout recipe in `tools/hfi_bench/faultcap.py`. `:TIM:MODE MAIN` before single shots, `:STOP` before RAW reads. |
| No brake | The wheel turns freely. Friction is about 0.3 A, so small current errors move it. |
| Python | `/tmp/hfi/venv/bin/python` (pyserial, pyusb, numpy, matplotlib). **`/tmp` is wiped on reboot**: recreate with `python3 -m venv /tmp/hfi/venv && /tmp/hfi/venv/bin/python -m pip install pyserial pyusb numpy matplotlib`, and copy `hfi_reports/bench_lock.sh` to `/tmp/hfi/` and `tools/hfi_bench/con.py` to `/tmp/hfi/con.py`. |
| Console | `/tmp/hfi/venv/bin/python /tmp/hfi/con.py 'sq 1@0.3' 's@0.5' 'enc@0.4' 'hs@0.4'` (`cmd@wait_s`; auto-detects the port, or set `PORT`). Several older scripts hardcode `/dev/cu.usbmodem2101`; the hub scripts take `PORT` or auto-detect. |
| Build | `bash -c "export IDF_PYTHON_ENV_PATH=$HOME/.espressif/python_env/idf6.0_py3.11_env; source ~/esp/esp-idf/export.sh >/dev/null; cd components/pace-racer-board/atos-drive && idf.py -B <fresh dir> -DATOS_MOTOR=hub20 -DATOS_VBUS=48 -DATOS_ENC_GEAR=-1 build"`. Always a fresh `-B` dir: `COMPONENTS` is a CMake cache variable, and a stale `atos-drive/sdkconfig` fails a static_assert (main stack must be 16 KB). |
| Flash | `cd components/pace-racer-board/atos-drive && PYTHONPATH=managed_components/espp__ota/python /tmp/hfi/venv/bin/python -m espp_ota flash --pid 0x0d41 -q <dir>/pace_racer_atos_drive.bin`. **Then verify the running image** with `tools/usb_reset.py --info` (version, core_dump) and `mi`: OTA can roll back silently. |

## Rules (each one cost a session)

- **Bench lock:** `/tmp/hfi/bench_lock.sh acquire <name>` before any board, supply or scope command, and `release` at the end. Chain hardware commands with `&&`, never `;`, so nothing runs if the lock wasn't taken.
- **Supply:** never change the voltage setpoints or the series mode. DRV-fault recovery is the only reason to switch outputs: `:OUTP CH2,OFF` `:OUTP CH1,OFF`, wait 4 s, `:OUTP CH1,ON` `:OUTP CH2,ON`, wait for USB, verify `mi`, `s` (en=1) and no `! DRV8353 fault`.
- **No console polling while injecting on this motor** until Task 1 is solved. Never `capdump` while driving: `stop` first.
- **Limits:** motor current ≤ 8 A; speed ≤ 60 rpm; no `eiq`/`xiq` torque modes on the free wheel without a speed governor; `hguard 60` on for every HFI-driven test (`xrun`/`xiq`).
- **Don't change** DRV OCP/VDS settings or dead time.
- **"0 A" in HOLD is not 0 A:** about 0.26 A of sense-offset error drags the free wheel. `z` (re-zero) halves it; the scripts compensate the rest with a small `id`/`iq` (see the report, "Side finding").
- **Explain before editing:** Alex wants each firmware change explained (diagnosis + proposed change) before it is made. Diagnostic scripts are fine. Commit messages end with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Do not push without being asked.
- **End state:** motor stopped, HFI off, no fault, supply on as found, lock released.

## Key commands and settings

| Command | Meaning |
|---|---|
| `hrt <Vh> <ns_re> <ns_im> <off> [div]` | Continuous HFI tracker. `hrt 0` stops it. Calibrations: fs/8 at 5 V `hrt 5 -0.0062 -0.0091 173.4`; fs/16 at 2.5 V is in the report (Fix 3). |
| `hrtg kp ki lpfP drive lpfN emax` | Tracker PLL. Hub settings: `hrtg 150 7500 0.2 0 0.2 20`. |
| `hrej [A]` | Glitch rejector on the injection path; auto = 1.24 A at 5 V. |
| `ecc ...` | Encoder eccentricity coefficients (NVS). |
| `hseed enc\|pol\|none` | How the 180 deg branch is seeded. Use `enc` for tests. Halls should replace this (Task 2). |
| `xrun <A> <rpm> [ramp] [vmax]` / `xiq` | Drive on the HFI angle (theta source 2). Hub: `sg 0.08 0.5`, `tools/hfi_bench/xrun_hub.sh <rpm>`. |
| `hguard <deg>` | Stop if theta_hat leaves the encoder by more than this for 10 ms. |
| `hcal` / `hset` / `hs` | Hall calibration / table / status. |
| `s` | Sampler stats: late %, `gap isr=` (max ISR entry gap), `foc=` (max FOC wake gap), max\|A\| per phase. |
| `pcprobe 1\|0\|report` | PC sampler from a 50 kHz timer on the other core: shows where CPU0 is during a stall. |
| `cores`, `cmir <mask>` | Where the ISR/tasks run; stdout sink mask (A/B the console path). |

Useful scripts (`tools/hfi_bench/`): `hrt_run.py` (tracker logging with an encoder anchor, always sends `stop` + `hrt 0` on exit), `hall_edges.py` (`POLL=enc` for no-injection polling), `hall_vs_hfi.py`, `xrun_summary.py`, `glitch_replay.py`, `enc_scan2.py`, `hrt_cal2.py`, `make_figs_hub20.py`. The full list is at the end of `hfi_reports/hub20-hfi.md`.

## Tasks, in priority order

### Task 1: the 13 ms sampler stall (safety, do first)

**What happened:** three times, the sampler ISR stopped for 12.5-13 ms while injecting at 5 V, with 11-13 A on one phase (max\|A\| in `s`). A frozen 5 V vector into 0.5 Ω reaches about 10 A in a few ms. One run ended in DRV fault 0x0602. All three had the console busy during injection:
1. two when a crashed script left `hrt` running and the next script opened the port;
2. one while polling `hrt` + `enc` at 18 Hz for 25 s.

Every other `s` window showed ISR gaps of 89-154 µs.

**Background:** the earlier console-stall fix (merged, `hfi_reports/console-stall.md`) moved stdout to a task on TinyUSB's core and put the ISR in IRAM. That fixed the ~220 µs freezes on the drone. This is a different, 60x longer stall.

**Candidates to test:**
- USB CDC re-enumeration or port open/close handling;
- NVS/flash access, which disables the cache: check whether any console command in those sequences writes NVS;
- a TinyUSB or espp USB path that still runs inline (WebUSB vendor writes are known to);
- the encoder SSI task.

**Method:** reproduce at **low injection (`hrt 1` or less, so a stall can't build big currents)** with the scope armed on the phase-A clamp. Arm `pcprobe` to see where CPU0 is during the gap. A/B with `cmir` and with the encoder task. Then fix at the root.

**Defence in depth:** the ISR's injection fallback (`hwd`, `apply_fallback`) only helps if the ISR runs. A 13 ms gap means the ISR itself didn't run. Consider a hardware-side bound, e.g. an MCPWM fault/brake path or a watchdog that coasts the bridge.

**Acceptance:**
- root cause named with evidence;
- a 60 s console-polling run at 18 Hz during `hrt 5` shows a max ISR gap under 200 µs and max\|A\| under 3 A;
- no DRV faults.

### Task 2: hall-anchored HFI (the product goal)

**Design:**
- **Branch from halls:** the hall sector fixes HFI's 180 deg ambiguity. One observing run today flipped branch and spent 81 % of it on the wrong one.
- **Re-anchor at edges:** each hall edge is a 2-4 deg absolute angle event. Re-anchor theta_hat (and correct its offset) there.
- **Blend:** use HFI between edges and near edges, and fall back to the sector when HFI's confidence is low. Clamp theta_hat to the current sector ±30 deg, so a bad estimate can never commutate more than one sector wrong.
- **Hand-off:** go to halls/observer at speed. The observer already works from about 15 rpm on this motor.

**Measure against the encoder (with `ecc`):**
- angle error vs distance to the nearest edge;
- iq ripple and speed ripple during starts from rest, under 1-3 A, both directions, hall-only vs hall+HFI;
- start smoothness: time to first edge, overshoot, current spikes.

**Acceptance:** starts from rest with hall+HFI show measurably less iq/speed ripple through the first two sectors than hall-only, at equal current limit, over at least 10 starts per direction. Error near edges stays at or below today's 11-14 deg rms.

### Task 3: `erun` overspeed at low setpoints

`erun 3 1` ran at 10.7 rpm, and `erun 3 5` settled at 8.9 rpm. Likely cause: the BSP's MT6701 velocity reads 0 below `MIN_DIFF` counts per 1 ms update, so the speed integrator winds up. Fix the speed measurement for slow motion, e.g. a position-difference speed over a longer window, or a tracking observer on the encoder count. Acceptance: `erun 3 1/2/5` hold within ±10 % with no integrator windup.

### Later

- fs/16 at 2.5 V as the default operating point, once Alex has judged the tone.
- Breakaway robustness: every remaining `xrun` loss is in the first 0.4 s.
- Loaded q-axis saliency map: needs a brake on this motor. `hrtn` holds the drone's version.
- A hall-liveness gate for `epos`/`fb hall`: with dead halls, `epos` ran away at its speed cap.

## Deliverables

- Commits on the branch, with each firmware change explained to Alex first.
- Append results to `hfi_reports/hub20-hfi.md` under a dated heading: before/after numbers, figures in `hfi_reports/img/hub20_*.png`. Figures use the alex-style light theme: `/Users/alxchunlin/.claude/skills/alex-style/matplotlib/alex_style.py`, every axis labelled.
- Keep this file's "Where things stand" table current.
