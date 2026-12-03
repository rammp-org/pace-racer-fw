# Encoder warning boot loop on the chair, 2026-12-03

Both hub20 drive wheels of the Gen 1.5 chair, 11:47 to 12:52 EST. The wheels were on fw 0.4.20 (`v0.1.0-65-g59a8236`). After a chair power-on at about 11:47 drive_left needed 34 boots and drive_right 135 to come up; every failed boot ended in a task-watchdog reset about 10.3 s after reset. The fix is fw 0.4.22 (`v0.1.0-44-g5aa460d`), D54 in `docs/ATOS_MOTOR_API.md`.

All times are the chair Jetson's clock, EST. The Jetson polled the wheels with `PACE?`, `PACE?health` and `PACE?net` on udp :5556 and did the flashes over tcp :5555. No motor command was sent by this work. From 12:50:25 other people drove the chair, and the poll was stopped at 12:52:13.

![Boots lost to the encoder warning, and the reproduction on drive_right](boot_loop.png)

| File | What |
|---|---|
| `boot_attempts.csv` | One row per case and wheel: boots tried, boots ended by the task watchdog, and where each number comes from. |
| `drive_right_1s.csv` | drive_right once a second, 12:37:12 to 12:47:22, through the three flashes: answered or not, version, uptime, boot counters, drive state, command gaps, heap, sampler counts. Not polled 12:40:12 to 12:40:42. |
| `both_wheels_2s.csv` | Both wheels every 2 s, 12:46:41 to 12:52:13: the two flashes to fw 0.4.22 and the first 108 s of the chair being driven on it. |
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

`PACE?stacks`, the query that panicked fw 0.4.20 on a first boot after an OTA (D53), was asked six times on drive_right 15 to 41 s after its restart into 0.4.22 and three times on drive_left: answered each time, `eth_link` 2,128 B unused on drive_right. That is the first run of the D53 fix on a board.

## What the files do not show

- A power-on on fw 0.4.22. The failure came from one, and the fix was tested with OTA restarts only.
- A quiet run. The wheels were DISARMED for 2 min 23 s after the second flash, then other people drove the chair.
- The stress suite on fw 0.4.22. The reset under a flood of 1400 B frames (D52) has a different dump and is not addressed here: the wheels' consoles dropped 100 to 250 B/s in that run, not the 55 kB/s of this warning.
- Why the data line reads bad at some times and not others. drive_left printed the warning at run time for part of its 31 minutes on fw 0.4.20 (21.8 MB dropped by its console) and then stopped.
- Anything ARMED done by this work. `both_wheels_2s.csv` has 108 s of the wheels armed under someone else's driving: fault 0, `wd_trips` 0, command age at most 102 ms against the 200 ms watchdog.
