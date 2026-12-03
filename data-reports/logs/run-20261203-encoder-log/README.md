# Encoder warning boot loop on the chair, 2026-12-03

Both hub20 drive wheels of the Gen 1.5 chair, 11:47 to 13:30 EST. The wheels were on fw 0.4.20 (`v0.1.0-65-g59a8236`). After a chair power-on at about 11:47 drive_left needed 34 boots and drive_right 135 to come up; every failed boot ended in a task-watchdog reset about 10.3 s after reset. The fix is fw 0.4.22 (`v0.1.0-44-g5aa460d`), D54 in `docs/ATOS_MOTOR_API.md`.

All times are the chair Jetson's clock, EST. The Jetson polled the wheels with `PACE?`, `PACE?health` and `PACE?net` on udp :5556 and did the flashes over tcp :5555. No motor command was sent by this work. The chair was driven by its owner from 12:50:26 to about 13:05; the poll was stopped at 12:52:13 and a passive logger (2 s) covers the rest.

![Boots lost to the encoder warning, and the reproduction on drive_right](boot_loop.png)

| File | What |
|---|---|
| `boot_attempts.csv` | One row per case and wheel: boots tried, boots ended by the task watchdog, and where each number comes from. |
| `drive_right_1s.csv` | drive_right once a second, 12:37:12 to 12:47:22, through the three flashes: answered or not, version, uptime, boot counters, drive state, command gaps, heap, sampler counts. Not polled 12:40:12 to 12:40:42. |
| `both_wheels_2s.csv` | Both wheels every 2 s, 12:46:41 to 12:52:13: the two flashes to fw 0.4.22 and the first 108 s of the chair being driven on it. |
| `stress_2s.csv` | Both wheels every 2 s, 13:10:52 to 13:18:06, through the stress stages on fw 0.4.22: command-stream counters, boot counters, heap, sampler counts; `rx_shed` and the RTPS counts every 10 s. |
| `console_warnings.csv` | The warning lines a listen-only console session (nothing sent) read from drive_right while every encoder frame was forced bad on the fixed image. |
| `boot_loop.png` | The figure above. |
| `extract.py` | Cuts the poll logs into the CSVs. The raw logs are not in the repo. |
| `plot.py` | Draws the PNG: `plot.py <alex-style-guide>/matplotlib`. Needs matplotlib and `alex_style.py` from the style guide. |

## The two core dumps from the power-on

Pulled read-only at 12:24 and decoded against the ELF of `59a8236` (the dumps carry its app hash, `aa67ad1a8`).

| | drive_left | drive_right |
|---|---|---|
| Tasks in the dump | 8: `esp_timer`, `main`, `IDLE0`, `IDLE1`, `foc`, `ipc0`, `ipc1`, the BSP's interrupt task | the same 8 |
| Network, RTPS, supervisor tasks | none yet | none yet |
| Watchdog | `IDLE0` (CPU 0) not run for 10 s | the same |
| On CPU 0 | `esp_timer`: `HighResolutionTimer` callback -> `MagneticEncoderBase::update` (`magnetic_encoder_base.hpp:232`) | `esp_timer`: the same callback -> `Mt6701::read` (`mt6701.hpp:221`) -> `Logger::warn_rate_limited` -> `fwrite` 67 B -> `uart_write` -> `uart_tx_char` |
| Encoder frame on the stack | optimised out | `FF FF FF`; CRC got `0x3f`, expected `0x08` |
| Time since reset | about 10.3 s (FOC task's wake tick 10,364) | 10,348,951 us |
| `main` | `app_main` -> `FocSampler::zero_calibrate`, printing; not blocked since tick 294 | `app_main` -> `drv_check("after set_edge")`, printing; not blocked since tick 294 |

## The reproduction, on drive_right

The test images add one hook to `PaceRacerBoard::read_encoder`: after the real SPI read the three bytes are set to `FF`, only on the first boot after an OTA (reset reason SW and the image still unconfirmed). They are local test branches and are not in this repo.

| Time | Image | Result |
|---|---|---|
| 12:37:24 | fw 0.4.21 (`main` at `1b8f29f`) + hook, `v0.1.0-44-g4895e04` | No answer for 11 s. Task-watchdog reset 10.07 s after reset; the dump shows the same frames as drive_right's above, with `main` still inside `init_motor`. The bootloader went back to fw 0.4.20, which answered at 12:37:40. `boot.wdt` 134 to 135. |
| 12:40:52 | fw 0.4.22 + hook, `v0.1.0-45-g03886e3` | Answered 9 s after the restart and ran 5.8 min with every frame bad: 0 resets, warnings at uptime 300.383, 310.383, 320.383 and 330.384 s, supervisor tick gap 25 ms at most, commands arriving with no gap of 200 ms or more. |
| 12:46:52 | fw 0.4.22, `v0.1.0-44-g5aa460d` | Answered 9 s after the restart. |
| 12:47:53 | fw 0.4.22 on drive_left | Answered 9 s after the restart. The MIB's commands reached it 65 s later, after the wheel had rebuilt its RTPS participant twice (D47); on drive_right they arrived within 9 s each time. |

`PACE?stacks`, the query that panicked fw 0.4.20 on a first boot after an OTA (D53), was asked six times on drive_right 15 to 41 s after its restart into 0.4.22 and four times on drive_left: answered each time, `eth_link` 2,128 B unused on drive_right. That is the first run of the D53 fix on a board.

## fw 0.4.22 afterwards: driven, part of the stress run, a second OTA

**Driven, 12:50:26 to about 13:05, both wheels ARMED** (the passive logger; the first 108 s are in `both_wheels_2s.csv`): 0 resets, fault 0, `wd_trips` 0, no command gap of 200 ms or more, longest gap 164 ms (left) and 166 ms (right), tick gap 32 / 29 ms, heap minimum 30,808 / 30,012 B. Six and eight gaps of 100 ms or more, all before 12:56:10, when a dashboard that started a new ROS 2 participant every 33 s was stopped; none in the 9 armed minutes after it.

**Stress, DISARMED, wheel targets only, 13:10:53 to 13:17:33** (`stress_2s.csv`). Baseline in the 4 minutes before: no gap of 100 ms or more, 19.0 to 20.0 commands a second.

| Stage | drive_left | drive_right |
|---|---|---|
| Malformed discovery at both wheels, 160 datagrams a second each, 300 s (96,000 sent) | 0 resets. One silence of 1,040 ms at 13:11:56: `streams` 1 to 2, `gaps_wd` 0 to 1, `seq_lost` 1 to 16; a ping took 841 ms in the same second | 0 resets. One silence of 1,044 ms at 13:14:42, the same counter steps; a ping timed out in that second |
| Datagram flood at drive_left, 200 pps x 200 B, 60 s | 0 resets, no gap of 200 ms or more | not targeted |
| The same at 1000 pps x 200 B, 40 s, then stopped | 0 resets. `gaps_wd` 1 to 5, longest gap 259 ms, `rx_shed` 209 to 23,783, `PACE?` unanswered for 32 s | not targeted |

Boot counters, heap minimum, tick gap and RTPS restarts did not move. The 5000 pps and 1400 B stages, the junk flood, the flood at drive_right and the participant churn were not run: the LAN was needed for other work.

The two 1 s silences are not explained. Commands and ping stopped together, at different times on the two wheels, and no counter in `PACE?net` moved. The one run of the same test on fw 0.4.20 (2026-12-03 03:10, drive_left) had no gap of 200 ms or more. Armed, a silence over 200 ms trips the command watchdog.

**Second OTA of the same image, 13:27 and 13:29**, so that both slots of both wheels hold fw 0.4.22: 6.5 and 7.2 s, each wheel answered 9 s after its restart from `ota_1` and was confirmed. Before those restarts the wheels had run 40 and 41 minutes on 0.4.22 without a reset. drive_left had the MIB's commands 6 s after it answered; drive_right needed 90 s and three rebuilds of its RTPS participant (D47). While drive_left restarted, drive_right logged a command gap of 489 ms.

## What the files do not show

- A power-on on fw 0.4.22. The failure came from one, and the fix was tested with OTA restarts only.
- The rest of the stress run on fw 0.4.22, and a rollback to 0.4.22. The reset under a flood of 1400 B frames (D52) has a different dump and is not addressed here: the wheels' consoles dropped 100 to 250 B/s in that run, not the 55 kB/s of this warning.
- Why the data line reads bad at some times and not others. drive_left printed the warning at run time for part of its 31 minutes on fw 0.4.20 (21.8 MB dropped by its console) and then stopped.
- Anything ARMED done by this work. The 15 minutes of driving above are an observation, not a test: nobody loaded the LAN or restarted a node while the wheels were armed.
