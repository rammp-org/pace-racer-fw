# Receive budget on the chair, 2026-12-03

Datagram floods against both hub20 drive wheels of the Gen 1.5 chair, 03:04 to 03:15 EST. New firmware: fw 0.4.20, `v0.1.0-65-g59a8236`, on drive_left from 03:03:11. drive_right stayed on fw 0.4.15, `v0.1.0-44-g462b152`, as the control, and was flashed to 0.4.20 at 03:15:48 after the tests. Nothing moved: both wheels were DISARMED throughout and no motor command asked for motion.

**Read with `../run-20261203-final-suite/`.** This run flooded the two wheels only, with one wheel on the new firmware, and that wheel took no reset. Five hours later, with both wheels on 0.4.20 and the MIB and HMI flooded at the same time, drive_right took a task-watchdog reset in the 1000 a second, 1400 B stage. The budget stops the reset for floods of 200 B frames; it has not been shown to stop it for large frames.

All times are the chair Jetson's clock, EST. The Jetson sent the floods and ran the logger of `../run-20261203-console-ring/`: `PACE?` to each wheel on udp :5556 every 10 s, a ping every second, one console session per wheel every 120 s. A second poll asked drive_left for `PACE?health` and `PACE?net` every 5 s.

![Floods, resets and command gaps](flood_resets.png)

| File | What |
|---|---|
| `flood_stages.csv` | One row per flood stage and wheel: pings sent and lost, resets, console sessions. |
| `ping_1s.csv` | Every ping to either wheel from 03:03:30 to 03:16:30, answered or not. |
| `wheel_resets.csv` | Every reset of either wheel in that span. The two `SW` rows are the OTA restarts into 0.4.20. |
| `console_sessions.csv` | The logger's console sessions in that span, with or without a reply. |
| `drive_left_health.csv` | `PACE?health` and `PACE?net` from drive_left on 0.4.20, 03:03:25 to 03:16:06: heap, boot counters, supervisor tick gap, command gaps, sampler counts, `rx_shed`. 96 of 153 polls were answered; most of the missing ones fall inside the floods. |
| `after_floods.csv` | Both wheels on 0.4.20 from 03:16:49 to 08:00:29, the last log sample copied off the chair: resets, ping loss, console sessions, heap and stack marks, discovery intervals. |
| `flood_resets.png` | The figure above. |
| `extract.py` | Cuts the logger's `pace.csv`, `atos.csv`, `ping.csv`, `spdp.csv` and the 5 s poll into the CSVs. The raw files are not in the repo. |
| `plot.py` | Draws the PNG: `plot.py <alex-style-guide>/matplotlib`. Needs matplotlib and `alex_style.py` from the style guide. |

## Tests

- **T4a:** `--mode info_ts --stages 200:200,1000:200,5000:200,1000:1400 --stage-seconds 60`: well-formed RTPS datagrams (an INFO_TS submessage) by unicast to each wheel's :7410, four 60 s stages back to back. 863,592 datagrams sent, half to each wheel.
- **T4b:** `--mode junk --stages 1000:200,5000:200 --stage-seconds 60`: random bytes to the same port. 719,686 sent, half to each wheel. T4a and T4b together are 791,639 datagrams a wheel.
- **T5:** `--rate 20 --duration 300`: 192,000 malformed and oversize discovery datagrams, about 160 a second to each wheel, with the console sampler on. This is the test of `../run-20261203-console-ring/`.

## What the files show

| Stage | drive_left, fw 0.4.20: pings lost | resets | drive_right, fw 0.4.15: pings lost | resets |
|---|---|---|---|---|
| T4a 200/s, 200 B | 0 of 60 | 0 | 0 of 60 | 0 |
| T4a 1000/s, 200 B | 47 of 59 | 0 | 5 of 59 | 1 TASK_WDT |
| T4a 5000/s, 200 B | 57 of 60 | 0 | 57 of 60 | 0 |
| T4a 1000/s, 1400 B | 46 of 60 | 0 | 9 of 60 | 2 TASK_WDT |
| T4b junk 1000/s | 44 of 59 | 0 | 11 of 59 | 0 |
| T4b junk 5000/s | 56 of 60 | 0 | 47 of 60 | 1 TASK_WDT |
| T5, console sampler on | 0 of 302 | 0 | 14 of 302 | 3 PANIC |

- **Resets:** drive_left 0. Its uptime ran unbroken from 14 s to 774 s in `drive_left_health.csv`, and its own watchdog-reset counter (`boots_wdt`) read 7 before and after. drive_right 4 by task watchdog in the floods and 3 by panic in T5, each panic within about 2 s of a console session opening.
- **Pings in a flood:** from 1000 datagrams a second the new firmware answers fewer of the Jetson's pings than the old one did between its resets. The Jetson's pings share the 250 frames a second budget with the flood, and the receive task now sleeps a tick for every frame it drops. The ping came back in the same second each flood ended (03:08:17 and 03:10:19).
- **Frames:** `net_rx_shed` reached 188,673 by the end of T4b and stayed there through T5. It was 0 before the 1000 a second stage.
- **Commands from the MIB, the limit that remains:** `cmd_gaps_wd` counts gaps of 200 ms or more between two MotorCommands, 200 ms being the command watchdog. It was 0 through the 200 a second stage, 7 by 03:06:00, 60 by 03:07:35, 70 by 03:08:55 and 164 at the end of T4b; `cmd_gap_max_ms` 978. T5 added none. `cmd_wd_trips` stayed 0 only because the wheel was DISARMED: an ARMED wheel would have stopped and latched FAULT(WATCHDOG).
- **Supervisor:** `tick_gap_max_ms` 25 in every row.
- **Sampler:** `sampler_late` grew by 0.55 % of samples (110 a second) idle before the floods, 1.45 % in the 200 a second stage, 0.97 % over the rest of T4a and T4b, 1.36 % in T5 and 0.58 % after. `sampler_isr_max_us` 7 in every row. The wheel was DISARMED, so this says nothing yet about current control under load.
- **Heap:** minimum since boot 30,252 B before the floods, 26,136 B after, and no lower in T5.
- **Console in a flood:** one session to drive_left opened inside the 1000 a second stage got no reply and no reset followed. The five others, T5's two among them, replied.

After the floods (`after_floods.csv`), both wheels on 0.4.20, 03:16:49 to 08:00:29, 4 h 44 min:

| Wheel | Resets | `PACE?` answered | Pings lost | Console sessions with a reply | Heap minimum since boot, first and last | Stack marks that changed | Longest gap between discovery announcements |
|---|---|---|---|---|---|---|---|
| drive_left | 0 | 1,703 of 1,703 | 0 of 17,037 | 142 of 142 | 26,136 B, 26,136 B | 0 of 6 | 2.03 s |
| drive_right | 0 | 1,703 of 1,703 | 0 of 17,037 | 142 of 142 | 30,200 B, 30,200 B | 0 of 6 | 2.01 s |

The chair stood still in that time and nothing but its own traffic and the logger reached the wheels. The copy of the log this was cut from ends at 08:00:29. At 08:07:50 drive_left reset with a PANIC, within 2 s of its first `PACE?stacks` query (D53 in `docs/ATOS_MOTOR_API.md`).

## How the numbers are derived

- **Reset, console session:** as in `../run-20261203-console-ring/README.md`.
- **Stage window:** the runner's start time for the test plus 60 s per earlier stage. The runner does not log stage starts, so a window is good to about 1 s and a ping at a boundary can fall either side.
- **Ping:** one echo a second to each wheel with a 1 s timeout. When one wheel does not answer, the next round starts a second late for both; the thin gaps in drive_left's row of the figure during T5 are those late rounds, not lost pings.
- **Health rows in a flood:** the poll's own UDP requests are frames from a host that is not the MIB, so most are dropped with the flood. The counters are cumulative since boot, so the rows that did get through still bound what happened between them.
- **Discovery interval:** the time between two SPDP announcements of a wheel heard on the Jetson. Both wheels announce every 2 s when idle.
