# atos-drive

The PACE RACER board as an ATOS motor controller: `MotorCommand` in,
`MotorState` out, over RTPS, per `rammp-rtps` `motor_message.hpp`. The contract
and the reasoning behind it are in `docs/ATOS_MOTOR_API.md` at the repo root.

Fork of `halls-sensorless` (2026-09-16). The FOC sampler, current loop, hall and
encoder commutation, guards and console are the parent's. Added:

| file | role |
| --- | --- |
| `main/motor_params.hpp` | pole pairs, Kt, speed/current/accel ceilings, hold current; three profiles, selected at build time |
| `main/axis_config.hpp` | NVS: `axis_id`, feedback source, encoder offset, hall table |
| `main/atos_link.hpp` | DHCP ethernet, RTPS participant, the two endpoints, 50 Hz publish |
| `main/link_watch.hpp` | when to rebuild the participant because MotorCommands stopped (D47) |
| `main/net_watch.hpp` | when the board's own network is dead: receive silence, a stalled tcpip thread or link task (D48) |
| `main/net_monitor.hpp` | the network watchdog's task: counts received frames, probes, restarts the driver or reboots, leaves a breadcrumb (D48) |
| `main/drive_supervisor.hpp` | the state machine, watchdog, limits, and the MotorCommand -> FOC mapping |
| `main/hall_drive.hpp` | hall commutation; the speed for the loop comes from a 5 Hz tracking loop on the step count |
| `main/atos_drive.cpp` | the parent app plus hooks, the supervisor task, feedback guards, and the ATOS console commands |
| `tests/host_mib/` | host-side MIB stand-in: a native RTPS participant that streams commands and prints state |
| `tests/host_supervisor/` | host tests of the supervisor's accel ceiling, the iq slew, the soft-trip rule, the rest hold, the rebuild-on-silence rule and the network watchdog (`cmake -S . -B build && cmake --build build && ctest --test-dir build`) |
| `tools/provision.py` | plug in a board over USB: flash, set axis and feedback, hall-calibrate, report |

## Build

```
git submodule update --init                       # external/rammp-rtps
idf.py build                                      # NineBot on the dyno, encoder rig
idf.py -B build-flatbot -DATOS_MOTOR=flatbot build # NineBot with office ceilings (60 rpm, 10 A, ramped)
idf.py -B build-hub20 -DATOS_MOTOR=hub20 build    # wheelchair hub motor (measured R/L/lambda/gains, 2026-09-24)
idf.py -p PORT flash monitor
```

`ATOS_MOTOR` is a CMake cache variable: use a separate `-B` directory per
profile or delete `build/` when switching. The profile is compile-time on
purpose. A `MotorCommand` can lower the limits, never raise them.

## Provision a board

With the board on USB and `build-flatbot` built:

```
tools/provision.py            # finds the board by MAC, flashes, sets axis + fb hall, hcal if needed
tools/provision.py --list     # what is plugged in
```

The axis comes from the `ROSTER` table at the top of the script (MAC -> wheel);
`--axis N` overrides it. Boards in `BLOCKLIST` are never touched. The hall
calibration step asks for the wheel to be free and the supply on, then spins
it 30 rpm each way for ~15 s and checks the table saved.

By hand, once per board, on the console:

```
axis 2          # 0 front_caster_left, 1 front_caster_right, 2 drive_left, 3 drive_right
fb hall         # what the drive commutates on: hall (default, the chair) or enc (the dyno)
hcal 6          # hall table: ho 9999 45 1, then run 3 30 5 / stop / run 3 -30 5 / stop; saved
ecal 4          # encoder offset, only for fb enc; saved
```

Reboot. The board takes a DHCP lease from the MIB, joins
`rammp/mib/motor_command/<axis>` and `rammp/<axis>/motor_state`, and publishes
`MotorState` at 50 Hz. `axis` shows what is saved, `fb` shows the source and
its gains, `atos` shows the link and the state machine. Arming is refused
(`FAULT(ENCODER)`) until the selected source is calibrated. An unprovisioned
board (`axis_id` 255) brings ethernet up but joins no topic.

## Ethernet service stream (2026-10-15)

A board inside a wheel has no reachable USB port, so everything the WebUSB
vendor stream carries for commissioning is also served over TCP
(`main/eth_link.hpp`): OTA (module 0, a second `espp::OtaService` on the same
engine), the console (0x10, lines in, stdout out), reset and info (0x20), the
flash core dump (module 4, D48) and discovery (0xFF), same frames as USB. Ports: **tcp :5555** service stream, one
client at a time (a newcomer replaces a stale session); **udp :5556**
discovery, `PACE?` in (broadcast is fine), one JSON line back by unicast with
axis, feedback, calibration state, motor profile, firmware, partition, base
MAC and the service port. Ethernet comes up whether or not the axis is
assigned.

```
tools/eth_bridge.py                         # provisioning dashboard at http://localhost:8765/ (also WebUSB: open tools/dashboard.html)
tools/eth_link.py list                      # who answers on the LAN
tools/eth_link.py drive_left info           # by axis name, number, IP or 'auto'
tools/eth_link.py auto flash                # OTA build-hub20, wait for it back, mark valid
tools/eth_link.py auto cmd "axis"           # one console line
tools/eth_link.py auto console              # interactive
tools/eth_link.py auto reset | status | mark-valid | rollback
tools/provision.py --host auto --motor hub20   # the whole provisioning flow over ethernet
```

Rollback is gated on the network, not on uptime. A new image boots
PENDING_VERIFY; the USB link no longer self-confirms after 30 s. It confirms
itself only once it holds a lease and the service stream is accepting, 20 s
later, and the host tool confirms explicitly as soon as it reconnects. An
image that never gets that far stays pending and the bootloader boots the
previous one at the next power cycle, which is the only recovery a sealed
board has. First flash of a board still has to go over USB: the firmware on
it has to have this server before ethernet can carry the next one.

Known shape of the LAN: the bench switch drops board-originated multicast,
which is why discovery is a host question with a unicast answer rather than
mDNS. On this Mac bind to the dock interface for 169.254 targets (the tool
does) or Tailscale swallows the traffic.

## Health reports (2026-12-02)

Three more questions on the discovery port, each answered like `PACE?` with one
JSON line by unicast (`main/health.hpp`). Read-only, no TCP session, so a soak
logger can poll them while the MIB drives and a console client is connected:

```
tools/eth_link.py drive_left health         # all three, merged
echo -n 'PACE?health' | nc -u -w1 <ip> 5556  # or by hand
```

| question | what comes back |
| --- | --- |
| `PACE?health` | `heap` free / min / largest block; `boot` reset reason and resets since power-on (sw, panic, wdt, brownout; RTC memory); `drive` state, mode, fault, command age, longest time between two supervisor ticks (10 ms nominal); `sampler` samples and late samples since boot, longest ISR, FOC-task runs, longest FOC computation, and `foc_period_max_us`, which reads 0 on fw 0.4.19 (the measurement inside the FOC task was taken out before the image went on the chair); `cmd` MotorCommands received, streams, longest gap inside a stream ever and in the last 10 to 20 s, gaps over half the watchdog and over the watchdog, oldest command the drive ran on while ARMED, sequence numbers lost and reordered, watchdog trips; `console` CSV stream off, prints wait for the UART, bytes its FIFO refused |
| `PACE?net` | `net` link, lease, frames received, of those unicast to this board, frames sent, send errors, silence, probes, driver restarts, reboot streak, cause; `w5500` the latest register snapshot and its age; `last_net_reset_w5500` the one the last watchdog reboot left; `rtps` up, restarts, rebuilds, samples in and out, refused sends, matched endpoints, remote participants in the table and its size, writers matched to the command and tuning readers, readers matched to the state writer, the proxy pool size, espp's `sfr_unexpected_sn` and `history_overwrite_drops` |
| `PACE?stuck` | the stuck-wheel settings (D58), `count` stuck episodes, breakaways, released (the command dropped or reversed while stuck) and stall trips since power-on (RTC memory), stall faults, ones that cleared themselves and ones latched since boot; `trip` and `brk` the last stall trip and the last breakaway: boot number, uptime, commanded and set rpm, integrator, iq, ceiling, how long the wheel was stuck, hall steps of progress; `max_a` the drive ceiling and `supply_w` the peak estimated supply power per wheel, W, since boot and since the last `PACE?stuck` (D59). `PACE?health` carries the counters as `stuck` |
| `PACE?stacks` | bytes never used of every long-lived task's stack and of the five RTPS tasks (-1: no such task now, or not read yet); `age_s` is how old the reading is: the stacks are read at most every 5 s and only while the bridge is Hi-Z, -1 = never |

Each reply starts with `reply`, `version`, `axis`, `axis_name`, `mac`,
`uptime_s`, and fits one Ethernet frame (the host test checks 1400 B with every
counter at its largest). Firmware older than this answers all three with the
plain `PACE?` reply, which has no `reply` key.

Cost on the board. The sampler ISR and the FOC task have no source change
against fw 0.4.15;
the supervisor a few integer operations per received MotorCommand, inside the
lock it already takes; the ethernet input and output paths one counter each
and a 6-byte compare per received frame. Everything else runs when a host asks, on the
discovery task (priority 4), and reads atomics. Two things mask interrupts and
are kept away from a driven motor: task-name lookups (done once at the end of
boot, and by the link task when it brings a participant up) and the walk for
the largest free block (only while the bridge is Hi-Z and at most every 10 s;
`largest_age_s` says how old the figure is, and it stays 0 until the first
walk). Stack marks are re-read at most every 5 s, RTPS occupancy is sampled by
the link task every 5 s.

The network watchdog reads 20 W5500 registers (about 1 ms of SPI, on its own
task, under the driver's lock) at start, at the first probe of a silence,
before a driver restart and before a reboot. The last one goes into the RTC
breadcrumb and the next boot logs it. As the driver leaves a healthy chip:
`ver` 04, `shar` the ethernet MAC, `s0_sr` 42, both buffers 16 KB, `phycfgr`
bit 0 set. A chip that reset itself reads `shar` 000000000000, `s0_sr` 00 and
2 KB buffers; one that is configured and still silent points at the cable,
the switch or the receive task instead.

A sealed wheel keeps its console quiet (hub20 only, `motor::kQuietConsole`):
the 10 Hz CSV stream starts off (`sq 0` turns it on; the host tools already
send `sq 1` when they connect), and once boot is over no task waits for the
115200 baud UART. A print puts what fits into the UART's 128-byte FIFO and
drops the rest there, counted in `console.uart_dropped`; `uq 0` goes back to
waiting for every byte, for a bench session on the UART tap. The boot log is
complete on the UART either way, and the USB console always gets everything.

The ethernet console (tcp :5555) mirrors stdout through a fixed 4 KB ring that
is part of the link object from boot (`log_ring.hpp`): 5.1 KB with the frame
buffer, whatever is printed and whether or not a client is connected, and no
allocation on the printing task. A client that reads keeps up and gets
everything; when the ring fills the oldest bytes go, counted in
`console.log_dropped` (`PACE?health`), and `console.log_peak` is the most that
ever waited. A client whose socket takes nothing for 2 s is disconnected.
stdout is line-buffered (256 B), so a `printf` or `ESP_LOGx` line reaches the
sinks as one write and not one per character.

## Driving it

The MIB, or `tests/host_mib/mib_stub`, streams `MotorCommand` at 10..50 Hz.
200 ms without a command: safe stop, then hold, then `FAULT(WATCHDOG)`.

3 s without a command, with the drive already stopped (DISARMED, HOLDING or
FAULT, and no console command driving), the board rebuilds its RTPS
participant: down for 15 s, so the MIB forgets it too, then back on the same
lease (D47, `main/link_watch.hpp`). That recovers a board that kept a rebooted
MIB's old proxies and dropped its new commands. The wait doubles per rebuild
(10 s after the first, since a fresh participant gets 10 s to discover the
MIB, then 12, 24, 48, 60 s) and drops back to 3 s once commands arrive, so a
MIB that is simply off costs one rebuild a minute or so. Each rebuild logs one
`atos: no MotorCommand for ...; RTPS rebuild #n` line; the count is
`rebuilds=` in `atos` and `rtps_rebuilds` in the ethernet info and the PACE?
reply. It holds off while free internal heap is under 16 KB, and a bring-up
waits until the heap has a block for the 28.7 KB `rtps::Domain` and 16 KB
free over what the last participant took (checked once a second while it
waits).

espp/rtps receives into a 1472 B buffer, the most one Ethernet frame can
carry, since lwIP here does not reassemble fragments
(`CONFIG_RTPS_RECEIVE_BUFFER_SIZE`). Since espp 1.5.0 (fw 0.4.19) the socket
reactor keeps one such buffer per receive worker; before that espp allocated
one for every datagram, 8 KB until D50 patched it to 1472 B, and a failed
allocation aborted the firmware: pace-racer-fw#31, and the stress run of
2026-12-02. The participant's reactor task runs on a 4096 B stack instead of
espp's 8192 B (D50).
`atos` prints how much of each RTPS task's stack, and `netwd`'s, was never
used (`stack unused ...`).

Below RTPS, a network watchdog (D48, `main/net_watch.hpp`, its own `netwd`
task) watches the board's own network. With link up and a lease, 4 s without
a received frame starts an ARP request to the DHCP server every 2 s; 15 s
without one restarts the ethernet driver; 15 s more reboots the chip. lwIP's
tcpip thread not running a posted callback for 5 s, or AtosLink's tick
stopping for 20 s, reboots at once. Only with the drive stopped, as for D47.
Silence reboots stop after 3 in a row (a MIB that is off must not keep the
wheel rebooting) until the network has been healthy for a minute; after that
it only restarts the driver once a minute. Before a reboot it writes a
breadcrumb to RTC memory (cause, frame and heartbeat counts, heap, RTPS
counters); the next boot logs it and reports it as `last_net_reset` in the
ethernet info and PACE? reply, next to `net` (frames received, current
silence, probes, driver restarts, streak) and `core_dump`. `atos` ends with a
`netwd` field. The task watchdog now resets the chip instead of only printing
(`CONFIG_ESP_TASK_WDT_PANIC`, 10 s), so a starved core leaves a core dump that
module 4 reads over ethernet.

Received frames have a budget (`netwatch::RxBudget`, in the same input hook):
250 a second with a burst of 250 go on to lwIP, and a frame over that is
dropped in the W5500 driver's receive task, which then sleeps one tick. The
MIB's frames (the DHCP server's address) are never dropped there. `rx_shed` in
`PACE?net` counts the drops; it stays 0 on a chair with nothing flooding it.
While it climbs, anything else that talks to the wheel loses frames too:
`PACE?`, ping, the console and an OTA from a host.

Limits: a `torque_limit` / `vel_limit` of 0 is the ceiling in `motor_params.hpp`.
`accel_limit` 0 is a step, unless the profile has an acceleration ceiling
(hub20: 150 rpm/s, 15.7 rad/s^2), in which case 0 and anything larger mean the ceiling.
`vel_limit` holds in every mode: in TORQUE a governor rolls torque off across
the top 20 % of the limit. The board reports the values in force in
`MotorState.*_limit_eff`.

The software overcurrent trip is per profile (D41, `main/trip_gate.hpp`).
Hub20 trips when any phase's filtered current is over 35 A for a net 1 ms
(+1 per 50 us sample over, -1 per clean one), or at once when a measured
phase reads the ADC railed (~40 A) on 10 consecutive conversions (D43).
Flatbot and ninebot keep 3 consecutive samples. The trip report names the
rule that fired.

Faults the drive raises on its own while commutating on halls: `HALL` (an
illegal 000/111 input for 50 ms) and `STALL` (speed or position mode, speed
integrator past half the torque cap, no net hall steps for 0.5 s). Both unload
and coast before the supervisor names them. Verified 2026-09-25 on the bench:
a pulled hall line faulted within one sample; a hand-held wheel faulted about
2 s after the grab at 5.6 A peak; a hall line left out gave a legal-but-wrong
pattern that the STALL guard caught in 3 s.

Hub20 since D58 (fw 0.4.26, `main/stuck_wheel.hpp`): a wheel asked to move
(target and setpoint over 10 rpm) that takes no hall step for 0.20 s is
*stuck*. While stuck the speed setpoint holds at 15 rpm instead of ramping to
the command, the integrator ramps at 25 A/s toward a 20 A clamp (never above
the ceiling in force; the ramp pauses, and the error integrates as usual,
while the wheel is faster than the hold), and the third net hall step past
where it stuck (more than the stall guard's 2-step "no motion", so a blocked
wheel bouncing on a spring stays stuck) restarts the ramp from there with the
integrator scaled once by 0.7 (also when the command drops under 10 rpm or
reverses while stuck). The stall guard judges "pushing" against the clamp in
force and its window is 3 s. FAULT(STALL) then clears itself to DISARMED after
1 s of a fresh DISARMED or ESTOP request; an ARMED stop does not count, so the
wheel never re-arms itself while the MIB is still in a driving state, and the
operator enables the drive again. The third stall within 60 s latches as
before. The stuck clamp was 25 A in 0.4.26 and is 20 A again since 0.4.27
(D59, below). An overshoot limiter
(`kOvershootBandRpm`, driving torque rolls off past the wheel's own setpoint)
is in the code but off on hub20: it did not help in the model. The stall
guard also counts a stuck wheel as asked to move, so the stuck threshold may
later go below 10 rpm. Every constant is in `motor_params.hpp` with its off value; the
other profiles use the off values. Driven on the chair on 2026-12-08: a
handful of twists on one floor, not a tuning study.

Hub20 since D59 (fw 0.4.27): a drive ceiling, `kDriveMaxAmps` 22 A (34 N.m,
the datasheet peak; other profiles `kMaxAmps`). It is the current in force
with `torque_limit` 0 and the most any `torque_limit` can ask for, in every
mode and in safe stop, applied in the supervisor's `cap_amps_locked()`;
`torque_limit_eff` reports it. The I^2t budget still works from 30 A: at a
steady 22 A the ceiling holds 3.9 s, falls under 22 A at 4.6 s, then settles
toward 15 A. On 2026-12-08 the 48 V supply's 15 A limit tripped twice in
ordinary turns and both wheels latched DRV_FAULT 0x80 (UVLO), with breakaways
taking up to 29.5 A per wheel; 22 A is an estimate of what the supply can
carry, not a measurement. A wheel that needs more than 22 A to break away now
stall-trips instead. `PACE?stuck` also reports `max_a` and `supply_w`, the
peak of 1.5 x (vd.id + vq.iq) per wheel since boot and since the last read
(W, motor side, sampled at 100 Hz): the nearest the board has to supply
power, which nothing measures.

Hub20 also slews the iq reference (D40, `kIqSlewAPerMs`, 2 A/ms): a rising
|iq| grows at most that fast in every hall sub-mode, torque included; a
decrease toward zero is never delayed, and the stop paths (trip unload,
ESTOP, thermal) bypass it. While the slew holds iq back, the speed
integrator does not wind up. `isl <A/ms>` changes it live, up to 10 A/ms;
`isl 0` turns it off only on profiles without one. Flatbot and ninebot have
no slew and no accel ceiling.

`vel_limit` is a hard cap in every mode, not just a setpoint clamp: above it
the drive rolls torque off and then brakes, so a wound-up integrator released
from a stall cannot launch the wheel (measured 18.5 rad/s against a 6.3 limit
before this, 4.1 after).

## Tuning over ATOS (2026-10-09, API v2)

A third topic per axis, `rammp/mib/motor_tuning/<axis>` (`MotorTuning`:
`tuning_req_id`, `speed_kp` A per rad/s, `speed_ki` A per rad, `hall_pll_hz`,
`persist`). The supervisor acts on a new req_id, clamps into the
`kTune*` bounds in `motor_params.hpp`, and applies on its next tick in any
state, without resetting the integrator. `MotorState` echoes `tuning_ack` and
the three values in force (SI; the console's `sg`/`hpll` are A/rpm and Hz).
API v3 (2026-10-19, D38): a negative `speed_kp`/`speed_ki` sets that gain to
exactly 0 (0 still means unchanged), and with ki = 0 both speed loops hold
the integrator at 0, so it empties instead of freezing (`sg <kp> 0` too).
`persist` = the stream task writes the live values to NVS (`spd_kp`,
`spd_ki`, `pll_hz`), restored at boot over the per-source defaults. Console:

| command | meaning |
| --- | --- |
| `tune` | live tune in both unit systems, last ack, and what NVS holds |
| `tune save` | keep the live values across reboots |
| `tune clear` | compiled defaults at the next boot |

`mib_stub` sends one with `tune <kp> <ki> <pll_hz> [save]`. Not yet run on a
board: built clean (flatbot), host stand-in built; bench next.

## Native USB (WebUSB) link (2026-09-28)

The USB-C port is now a composite native USB device (`main/demo_link.hpp`,
shared with the test-bench repo): a **WebUSB vendor** stream carrying OTA
(module 0), telemetry (3), the flash core dump (4), a console bridge (0x10:
text commands in, stdout out) and a system module (0x20: reset, info), plus a
**CDC** console. USB-Serial/JTAG shares the PHY and is gone while the app runs:
flash with `test-bench/tools/ota.py racer` (espp OTA, auto-confirm), reset
over the system module, and hold BOOT while plugging in only if an image
cannot bring USB up. Primary console is UART0 (the tx/rx header). The
partition table has two 3 MB OTA slots, rollback and a core dump partition
(16 MB flash). Before an OTA the drive is unloaded and the sampler disabled:
flash writes disable the cache and the sampling ISR is not IRAM-resident.
Telemetry (20 Hz: `rpm_set rpm_hall iq iqref id vd vq t0..t3 mode`) and the
stdout mirror on the vendor stream are quiet until a host sends SET_STREAM.

## Characterization hooks (2026-09-28)

`test-bench/web/characterize.html` runs the motor-identification sequence
(R/L, pole pairs, hcal, ecal, λ, K<sub>t</sub> against the stand's torque
sensor, J, speed-loop pole placement, current-loop gains) from the browser
using this app's existing primitives. Two things were added for it:

- vendor-stream module **0x30, capture readout**: `0x01 META → 0x81 [n u32][every u32][mode u8][want u32][fs_hz f32]`,
  `0x02 READ [off u32][count u16] → 0x82 [off u32][3 × f32 per row]` (≤ 340 rows per reply). Same ring as
  `cap`/`capdump`, but binary and request/reply, because the stdout mirror on the vendor stream is
  best-effort and would drop rows of a 3000-row dump.
- console `mi`: one `#mi name= pp= gear= kt= r= l_uh= lambda= vbus= kp= ki= vlim= maxrpm= maxamps= spd_kp= spd_ki= enc_cal= hall_cal=`
  line with the compiled-in and live constants.

`hv` now commutates on the encoder when its offset is known (the `erun` path,
with the encoder speed gains), falling back to halls otherwise; `hv` with no
argument reports which.

## Driving it from a browser or script (2026-09-28)

For a host that streams small setpoint steps over the USB console (the dyno
demo page in `test-bench/web/demo.html`):

| command | meaning |
| --- | --- |
| `hv <rpm> [A]` | hall speed setpoint; starts the speed loop if it is not running, otherwise only the target moves (50 rpm/s ramp, 100 rpm cap, default 10 A ceiling) |
| `wd <ms>` | console heartbeat watchdog, 0 = off. No console line for `ms` while the drive is live: unload, Hi-Z coast, one `! watchdog` line. One-shot; the next command re-arms nothing, send `wd` again |
| `hb` | heartbeat, prints nothing |

The stream gained a 17th column, `rpm_set`: the ramped reference the speed
loop is tracking, 0 outside a speed loop. Verified on drive_left: `hv 20` at
0.65 A, watchdog fired 1591 ms after the last `hb`.

## Bench notes (2026-09-25)

- The bench switch does not forward the board's multicast to the Mac, so
  discovery needs the forged SPDP trick in the memory notes. The stand-in
  works once the board's participant is injected.
- Halls only, NineBot, free wheel: velocity within 2 % at 3 rad/s and above
  (spread 0.17 rad/s); at 1.5 rad/s the motion itself is cogging-jerky
  (0.8 rad/s spread, confirmed on the encoder). Position hold sits at 0.05 A.
- Speed gains follow the feedback source: 0.05/0.2 on the encoder, 0.025/0.1
  on halls (`fb` prints them, `sg` overrides, `hpll` sets the tracking loop).

## Not yet done

- A hall line shorted high (legal-but-wrong pattern at speed) was not tried;
  accepted risk (Alex, 2026-09-25): halls are assumed not to fail high. The
  STALL guard is the backstop if one does.
- Two boards on one network; induced VDS/thermal/sampler faults; any load.
- The hub motor: quadrature encoder source (PCNT) with hall-edge sync, R/L
  measurement, current-loop retune. `ATOS_MOTOR=hub20` only swaps constants.
- `fw_version` is a constant in `motor_params.hpp` (0.2.0 with the tuning topic, 0.3.0 with true-zero gains, 0.3.2 with the hub20 15 A boot cap and halved speed Kp, 0.4.0 with the hub20 30 A peak budget, VDS 0.20 V and 50 Hz MotorState, 0.4.1 with the hub20 150 rpm/s accel ceiling and 2 A/ms iq slew, 0.4.2 with the hub20 1 ms soft trip, 0.4.3 with hub20 VDS 0.30 V, 0.4.4 with the rest-hold settle/pull-back fix and the railed fast trip, 0.4.5 with the hub20 per-wheel speed gains, 2 Hz hall tracking and 22 V current loop (D44, 0.4.6 with the sampler ISR at interrupt priority 2 and in IRAM, atomic duty writes and the USB stdout drain), 0.4.7 with the flatbot hall PLL at 3 Hz, 0.4.8 with espp/rtps 1.4 and RTPS peers limited to espp boards, 0.4.9 with one hub20 hall speed tune for both drive wheels, Kp 0.7 / Ki 0.6 (D45), 0.4.10 with every espp component on 1.4.3, RTPS sized back into the wheel's heap, the reset reason in the ethernet info and an ethernet OTA that frees the RTPS heap first (D46), 0.4.11 with the hall stall guard at 2 s and 0.8x the current cap, 0.4.12 with the RTPS rebuild when MotorCommands stop (D47), 0.4.13 with the network watchdog, the reboot-on-task-watchdog and the core dump over ethernet (D48), 0.4.14 with the rtps_protocol stack at 6144 B (D49), 0.4.15 with a 1472 B RTPS receive buffer, a 4096 B rtps_reactor stack and every RTPS task's and netwd's unused stack in `atos` (D50), 0.4.16 with the health reports on the discovery port and the W5500 register snapshot, 0.4.19 with the ethernet console on a fixed 4 KB ring, line-buffered stdout, espp rtps/socket/thread_pool/task 1.5.0, the rtps_protocol stack at 8192 B and no pool-limit print, 0.4.20 with the receive budget in the W5500 input hook, 0.4.21 with `PACE?stacks` keeping no task handle (0.4.19 and 0.4.20 panic on it after an OTA), the self-confirm threads under their own names and the service task's receive buffer out of its logging path, 0.4.22 with a 10 s rate limit on the encoder's log lines (a hub wheel has no encoder, and the warning for every bad frame held CPU 0 through boot until the task watchdog reset the board, D54), 0.4.23 with the soft command timeout: a 200 ms gap stops and holds the wheel, which recovers by itself on a healthy stream and latches FAULT(WATCHDOG) only after 60 s or a sixth gap in a minute (D55), 0.4.24 with the flight recorder: a record of each of the last 16 boots in NVS (reset reason, furthest boot stage, last checkpoint), read with `PACE?boots` and summarised in `PACE?health` `rec` (D56), 0.4.25 with the self-restart guards: the task watchdog on the supervisor and netwd, netwd on unicast and MIB-command evidence with a lease rule, the RTC watchdog as the last line, a restart only while DISARMED or latched FAULT and at rest, and the reason in `PACE?restart` (D57), 0.4.26 with the stuck-wheel rules: a hold speed, an integrator ramp and clamp while a commanded wheel takes no hall step, a bleed at breakaway, the stall guard against the clamp in force over 3 s, a FAULT(STALL) that clears itself after 1 s of a DISARMED request and latches on the third in a minute, and `PACE?stuck` (D58), 0.4.27 with the hub20 22 A drive ceiling, the 20 A stuck clamp and the supply power peaks in `PACE?stuck` (D59); 0.4.17 and 0.4.18 were hardening branches that did not ship); no git stamp yet.
- espp on the board keeps reader proxies of dead host participants (one extra
  copy of every sample per MIB restart). Needs a fix in espp itself.
- espp gives an ESP32 participant the same GUID on every boot (from the MAC),
  so a peer that outlives a reboot keeps the old proxies and drops the new
  samples as old. D47 is the board's backstop; the fix belongs in espp (a
  fresh GUID per participant start, or a dispose announced on stop).
