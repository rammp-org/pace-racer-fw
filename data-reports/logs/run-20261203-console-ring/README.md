# Ethernet console ring on the chair, 2026-12-02 and 12-03

Discovery stress against both hub20 drive wheels of the Gen 1.5 chair, with and without a console client on a wheel's tcp :5555. Old firmware: fw 0.4.15, `v0.1.0-44-g462b152`. New firmware: fw 0.4.19, `v0.1.0-64-gee1963e`, on drive_left from 02:10:14 on 12-03; drive_right stayed on 0.4.15 as the control. Nothing moved: both wheels were DISARMED throughout and no motor command was sent.

All times are the chair Jetson's clock, EST. The Jetson ran the tests and a logger that asked each wheel `PACE?` on udp :5556 every 10 s, pinged it every second, and opened one console session per wheel every 120 s to read an `atos` line (the "console sampler"; the two wheels are offset by 60 s).

![T5 console sessions and resets](t5_console_sessions.png)

| File | What |
|---|---|
| `test_summary.csv` | One row per test run and wheel: resets, console sessions, sessions that ended in a reset, heap read in the sessions, ping loss. |
| `test_events.csv` | Every console session and every reset inside those test windows, with seconds since the test started. |
| `wheel_resets.csv` | Every reset of either wheel the logger saw from 22:38 on 12-02 to 02:59 on 12-03. The `SW` row at 02:10:14 is the OTA restart of drive_left into 0.4.19. |
| `drive_left_health.csv` | `PACE?health` from drive_left on 0.4.19 every 15 s, 02:14 to 02:53: heap, boot counters, supervisor tick gap, command gaps, sampler counts, console ring counters. |
| `t5_console_sessions.png` | The figure above, from `test_events.csv` and `test_summary.csv`. |
| `extract.py` | Cuts the logger's `pace.csv`, `atos.csv`, `ping.csv` and the health poll into the four CSVs. The logger's raw files are not in the repo. |
| `plot.py` | Draws the PNG: `plot.py <alex-style-guide>/matplotlib`. Needs matplotlib and `alex_style.py` from the style guide. |

## Tests

- **T5, malformed discovery:** `--rate 20 --duration 300`: 192,000 malformed and oversize discovery datagrams by unicast to the nodes' :7410, about 160 a second to each.
- **T1b, aggressive churn:** `--count 12 --announce-seconds 10 --idle-seconds 8 --rate 1 --duration 600`: 12 spoofed participants announce for 10 s and go silent for 8 s, over and over for 600 s.
- **Runs:** "before-run" is the first stress suite on 12-02. "Phase B" and "phase C" are the same two tests with the console sampler off, then on again. "After-run" is the suite again on 12-03 with drive_left on 0.4.19.
- Between phase C and the after-run the MIB was also reflashed (a soak image on espp 1.5.0) and the Jetson's address changed, so the after-run's control is drive_right in the same run, not the earlier runs.

## What the files show

T5, 300 s per run:

| Run (start) | Console sampler | Wheel | fw | Console sessions | Sessions that ended in a reset | Resets |
|---|---|---|---|---|---|---|
| before-run (23:33:04) | on | drive_left | 0.4.15 | 3 | 3 | 3 PANIC |
| before-run (23:33:04) | on | drive_right | 0.4.15 | 2 | 2 | 2 PANIC |
| phase B (00:26:42) | off | drive_left | 0.4.15 | 0 | | 0 |
| phase B (00:26:42) | off | drive_right | 0.4.15 | 0 | | 0 |
| phase C (00:43:44) | on | drive_left | 0.4.15 | 2 | 2 | 2 PANIC |
| phase C (00:43:44) | on | drive_right | 0.4.15 | 3 | 3 | 3 PANIC |
| after-run (02:23:33) | on | **drive_left** | **0.4.19** | 3 | **0** | **0** |
| after-run (02:23:33) | on | drive_right | 0.4.15 | 2 | 2 | 2 PANIC |

T1b, 600 s per run:

| Run (start) | Console sampler | Wheel | fw | Console sessions | Sessions that ended in a reset | Resets | Heap minimum since boot, first and last session |
|---|---|---|---|---|---|---|---|
| before-run (23:44:21) | on | drive_left | 0.4.15 | 5 | 1 | 1 PANIC | 14,912 B, then 8,188 B before the reset |
| before-run (23:44:21) | on | drive_right | 0.4.15 | 5 | 0 | 0 | 44,420 B, 15,984 B at the first session after the test |
| phase B (00:31:43) | off | both | 0.4.15 | 0 | | 0 | not read (no session) |
| phase C (00:48:51) | on | drive_left | 0.4.15 | 5 | 0 | 0 | 44,124 B, 44,124 B |
| phase C (00:48:51) | on | drive_right | 0.4.15 | 5 | 1 | 1 PANIC | 46,756 B, 34,404 B |
| after-run (02:42:31) | on | drive_left | 0.4.19 | 5 | 0 | 0 | 35,656 B, 35,656 B |
| after-run (02:42:31) | on | drive_right | 0.4.15 | 5 | 0 | 0 | 45,788 B, 44,664 B |

T1b did not tell the two firmwares apart in the after-run: the old one did not reset either.

drive_left on 0.4.19 during the after-run's T5 (`drive_left_health.csv`, 20 rows): heap free 37,928 to 41,496 B, heap minimum since boot 30,208 B in every row, `console.log_dropped` 0, `console.log_peak` 538 of 4,096 B.

The junk-datagram floods that followed (T4a and T4b, 02:28:34 to 02:34:50, 1000 and 5000 datagrams a second) reset both wheels by watchdog, the new firmware included: see the `TASK_WDT` and `WDT` rows of `wheel_resets.csv` from 02:29:55 to 02:34:31. drive_left's own counter read 7 watchdog resets afterwards (`boots_wdt`).

## How the numbers are derived

- **Reset:** a `PACE?` reply whose `uptime_s` is lower than the previous one. The boot time is the reply time minus the uptime, good to 1 s. The reason is the wheel's own `reset_reason`. Two resets between two 10 s polls count as one.
- **Console session:** an `atos.csv` row where the TCP connect succeeded. A row with a reply is stamped when the session closes; a row with none is stamped when the 2 s read gives up, so its session opened 2 s earlier. Refused or timed-out connects and skipped samples are not sessions.
- **Ended in a reset:** the wheel booted between 1 s before and 6 s after the session opened.
- **Heap on 0.4.15** exists only inside a console session's `atos` line, so it is missing for the sessions that crashed and for the runs with the sampler off. On 0.4.19 it comes from `PACE?health` over UDP.
- **`sampler_late`** in `drive_left_health.csv` counts current samples the interrupt took late, of `sampler_n`, since boot. Idle and DISARMED it grew by 0.54 to 0.59 % of samples; during T5 by 1.26 %. There is no 0.4.15 reading to compare it with.
