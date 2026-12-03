# The stress suite on fw 0.4.20, both wheels, 2026-12-03

The whole discovery stress suite again, 08:10 to 09:12 EST, with both hub20 drive wheels of the Gen 1.5 chair on fw 0.4.20 (`v0.1.0-65-g59a8236`), then a 15 minute worst case, an OTA onto a wheel that is running 0.4.20, and five wheel restarts. Nothing moved: both wheels were DISARMED throughout. fw 0.4.21 has not run on a board and is not in this data.

All times are the chair Jetson's clock, EST. The Jetson ran the tests and the logger of `../run-20261203-console-ring/`. A second poll asked each wheel `PACE?`, `PACE?health` and `PACE?net` every 10 s.

![Wheel resets across the suite, fw 0.4.15 and fw 0.4.20](suite_resets.png)

| File | What |
|---|---|
| `suite_wheels.csv` | One row per test and wheel in the final run: resets, ping loss, unanswered polls, heap, `rx_shed`, console ring counters, sampler late share, command gaps, RTPS restarts. Empty cells are tests in which no health poll was answered. |
| `resets_before_final.csv` | Resets and ping loss per test and wheel, the first run of 12-02 on fw 0.4.15 beside the final run on fw 0.4.20. |
| `worst_case.csv` | The 15 minute worst case, one row per wheel. |
| `worst_case_poll.csv` | The same 15 minutes, every answered 10 s poll of each wheel. |
| `restart_recovery.csv` | Five commanded restarts: seconds from the reset acknowledgement to each stage of recovery. |
| `ota_net_poll.csv` | `PACE?net` of drive_left every 0.5 s across an OTA onto fw 0.4.20. |
| `suite_resets.png` | The figure above, from `resets_before_final.csv`. |
| `extract.py` | Cuts the runner's two record files and the 10 s poll into the CSVs. The raw files are not in the repo. |
| `plot.py` | Draws the PNG: `plot.py <alex-style-guide>/matplotlib`. Needs matplotlib and `alex_style.py` from the style guide. |

## What the files show

**Resets across the suite** (`resets_before_final.csv`):

| | drive_left | drive_right |
|---|---|---|
| fw 0.4.15, 12-02 | 5: T5 3 PANIC, T4a 1 SW, T1b 1 PANIC | 3: T5 2 PANIC, T4b 1 WDT |
| fw 0.4.20, 12-03 | 0 | 1: T4a, TASK_WDT |

- The two runs are not the same length test for test. The final run shortened the five mild tests (T1a to 61 s, T2a, T2b, T3 and T7 to about 52 s, from 300 s) and ran every aggressive one at full length. T4a ran 242 s in the final run and 120 s on 12-02; T4b 107 s against 83 s.
- **The one reset on 0.4.20:** drive_right, task watchdog, booted 08:23:27, 17 s into T4a's last stage (1000 datagrams a second of 1400 B). The receive budget was active. drive_left took the same stage with no reset, as it had at 03:04 (`../run-20261203-rx-budget/`).
- **The floods of 200 B frames,** up to 5000 a second, reset neither wheel: T4a's first three stages and T4b.
- T4a and T4b here flooded the MIB and the HMI at the same time as the wheels. The 03:04 run flooded the wheels only.

**Worst case, 15 minutes** (`worst_case.csv`, 08:45:25 to 09:00:32): participant churn, malformed discovery, a 500 a second flood of 200 B frames at each wheel, and one listen-only console client held open on each wheel, all at once.

| | drive_left | drive_right |
|---|---|---|
| Resets | 1, reason SW, booted about 08:53:13, source not identified | 0 |
| Pings from the Jetson lost | 639 of 907 | 653 of 907 |
| `PACE?` unanswered | 39 of 89 | 32 of 89 |
| Heap minimum since boot, lowest | 14,208 B | 13,624 B |
| Console ring: most held, of 4,096 B | 2,374 B | 3,132 B |
| Console bytes dropped (`log_dropped`) | 457 B | 284 B |
| Console client closed by the wheel | 2 times | 4 times |
| `rx_shed` | +363,671 (179,811 to 363,081, then 0 to 180,401 after the reset) | +377,950 (90,108 to 468,058) |

- After its reset drive_left had no command stream from the MIB until the load stopped (`rtps_matched_cmd` 0 from 08:53:23 to 09:00:24 in `worst_case_poll.csv`). It matched again 2 s after the load ended.
- In the 60 s after the load every ping and every `PACE?` was answered on both wheels.

**Restart recovery** (`restart_recovery.csv`): five restarts by the service port's reset command, three on drive_left and two on drive_right. Ping answered again after 4.4 s, `PACE?` after 4.5 to 4.6 s, matched with the MIB after 5.9 s, online in the MIB's status after 13.9 s (left) and 12.4 s (right). The other wheel missed no poll and the MIB missed none.

**OTA onto fw 0.4.20** (`ota_net_poll.csv`): the same image onto drive_left at 09:01:45, complete in 6.8 s by the tool's own figure. `net_rx_shed` read 180,401 in every poll from before the transfer to the restart: the budget dropped none of it. `net_rx` rose by about 200 frames a second during the transfer, against the budget of 250.

## How the numbers are derived

- **Reset:** as in `../run-20261203-console-ring/README.md`, from the logger's 10 s `PACE?`.
- **Before and final:** the 12-02 figures are the runner's own for the first run of each test.
- **`rx_shed` in the worst case:** the counter restarts at 0 on a reset, so drive_left's total is the two boots added.
- **Recovery stages:** probes every 0.2 s (ping, `PACE?`), 0.5 s (the MIB's match) and 1.5 s (the MIB's status), timed from the wheel's acknowledgement of the reset command.
