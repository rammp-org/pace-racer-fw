# 2026-12-03: command gaps and watchdog latches on fw 0.4.22, and the move to fw 0.4.23 (D55)

Source: the chair observer's `PACE?health` replies, every 2 s per wheel, 12:30 to 16:09 EST (`extract.py` -> `wheels_2s.csv`;
`plot.py` -> `gaps_and_latches.png`). The observer was not running 15:16:56 to 15:31:27, so that stretch is a straight line in the
chart and misses one latch (drive_right, some time 15:16 to 15:26, command age 206 ms, cleared 15:29:40).

Latches of FAULT(WATCHDOG) in the data, each cleared by an operator's CLEAR_FAULT:

| Time (EST) | Wheel | Oldest command seen while ARMED |
|---|---|---|
| 15:31:31 | drive_right, drive_left | 207 ms, 200 ms |
| 16:00:05 | drive_left, drive_right | 204 ms, 207 ms |

Gaps of 200 ms or more while DISARMED were common (the spikes in the chart): they line up with ROS 2 nodes starting and stopping
on the chair's computer (RAMMP-mib-fw#108). Both wheels see the same gaps at the same time.

fw 0.4.23 went onto drive_right at 16:08:32 and drive_left at 16:08:55 (`v0.1.0-45-g629a5da`); rows after that carry the
new `soft`, `recovered`, `hard` and `soft_max_ms` counters.
