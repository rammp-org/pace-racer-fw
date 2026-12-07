#pragma once

// The wheel's self-restart guards on the chip (D57). Decisions are in
// self_restart.hpp (pure, host-tested); this is the part that touches the
// hardware, implemented in last_line.cpp:
//
//  - The RTC watchdog. Left running from the bootloader into app_main
//    (CONFIG_BOOTLOADER_WDT_DISABLE_IN_USER_CODE=y), re-armed by begin() with a
//    30 s first stage (system reset, keeps RTC memory) and a second stage 5 s
//    later (RTC reset), as IDF's own esp_restart does. app_main checks in at
//    each boot stage (boot_beat); after that the supervisor task feeds it only
//    while selfrst::should_feed() holds. It runs on the RTC slow clock,
//    independent of the CPUs, the scheduler and the other watchdogs.
//  - Task-watchdog entries: the supervisor task (espp::Task::start_watchdog,
//    fed on every loop) and a user entry for netwd, fed by netwd's tick and,
//    while a restart is not allowed, by the supervisor task (hold_netwd), so a
//    stuck netwd cannot restart a wheel that is being driven.
//  - The task watchdog's interrupt hook (esp_task_wdt_isr_user_handler) notes
//    which of the two had stopped, before IDF's panic.
//  - A wrap of esp_panic_handler (-Wl,--wrap): the DRV8353 ENABLE line goes low
//    first, so the gates are off while the core dump is written (audit F5: up
//    to now the PWM stayed at its last vector for the whole dump).
//  - A wrap of esp_restart: every caller leaves a note with its return
//    address, so a restart nobody claims (#41, 21:36) still says where from.
//
// Restarts are recorded in RTC memory (selfrst::Note) and the network
// watchdog's view of the network is copied there every tick (selfrst::NetSnap).

#include <cstdint>

#include "self_restart.hpp"

namespace lastline {

/// RTC watchdog first stage (system reset). Second stage (RTC reset): 5 s more.
inline constexpr uint32_t kRtcWdtMs = 30000;

/// First thing in app_main: read what the last boot left (note, network
/// snapshot), classify it, clear the note, and re-arm the RTC watchdog.
void begin();
/// What ended the last boot, as begin() found it.
selfrst::End last_end();
/// The report for PACE?restart (identity filled by the caller).
void fill(selfrst::Report &r);
/// The last boot's network snapshot, if it checked out (for netwd's MIB address).
bool last_snap(selfrst::NetSnap &out);

/// app_main: a boot stage reached (feeds the RTC watchdog directly).
void boot_beat();
/// app_main: boot is over, the console loop starts.
void boot_done();
/// app_main is about to return (a boot step failed): the RTC watchdog is
/// disarmed, so the board stays as mute as it always has there (F4), rather
/// than braking a possibly rolling wheel on a retry every 30 s.
void give_up();

/// Supervisor task, every tick: its own heartbeat, the board state for the
/// notes, and (every few ticks) the restart gate and the feeding decision.
void supervisor_tick(uint8_t board_state, bool restart_ok);
/// The gate as the supervisor last decided it, false if older than 1 s.
bool restart_ok();
/// The supervisor task was put on the task watchdog.
void set_supervisor_watched(bool on);

/// netwd: create its task-watchdog user entry (from its own task's start).
bool netwd_watch();
/// netwd, every tick: heartbeat and task-watchdog feed.
void netwd_tick();
/// netwd, every tick: the network as it stands.
void netwd_snapshot(const selfrst::NetSnap &snap);

/// Whoever restarts the chip on purpose: note why, then call esp_restart()
/// (or abort, for a core dump) yourself. Overwrites any earlier note.
void note(selfrst::End end);

} // namespace lastline
