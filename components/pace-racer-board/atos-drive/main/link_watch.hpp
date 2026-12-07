#pragma once

// When to rebuild the RTPS participant because the MIB has gone quiet (D47).
//
// On the ESP32s espp derives the participant GUID prefix from the Ethernet MAC,
// so a MIB that reboots comes back with the SAME GUID and its sequence numbers
// restart at 1. If it is back before this board's lease on it has run out, the
// board keeps the old writer proxy and its best-effort reader drops every new
// MotorCommand as older than one it already has (espp StatelessReader: sn <
// expectedSN). Nothing on the board ever clears that: the MIB's announcements
// keep the stale proxy alive. A fresh participant has no proxies, so the board
// rebuilds its own when commands stop. It stays down for Policy::down_ms first,
// so the MIB's lease on THIS board runs out too (the board's GUID does not
// change either) and both sides discover each other from scratch.
//
// Pure: time and observations in, a decision out. Atoslink::Link calls step()
// on its publish tick (50 Hz) and does the teardown; nothing here touches the
// drive. Host-tested in tests/host_supervisor/test_link_watch.cpp.
//
// Rules:
//  - The silence clock runs only while the participant is up. It restarts on
//    every MotorCommand, every time the participant comes up, and at each
//    rebuild.
//  - First rebuild after first_ms of silence following a command. A
//    participant that has heard nothing since it came up gets grace_ms, so a
//    discovery in progress is never cut short.
//  - Each rebuild doubles the wait, up to max_ms; a MotorCommand resets it.
//  - Never while the drive could be under command: only in DISARMED, HOLDING
//    or FAULT (the 200 ms watchdog has long since stopped an ARMED drive by
//    the time first_ms has passed), and not while a console command is
//    driving a disarmed board on the bench.
//  - Never when the caller says the heap is short (heap_ok false).

#include <algorithm>
#include <cstdint>

#include "rtps_interface.hpp"

namespace linkwatch {

struct Policy {
  /// Silence after the last MotorCommand before the first rebuild.
  uint32_t first_ms{3000};
  /// Least silence when nothing has been heard since the participant came up.
  uint32_t grace_ms{10000};
  /// Backoff ceiling.
  uint32_t max_ms{60000};
  /// Participant held down per rebuild: longer than the MIB's lease on this
  /// board (5 s) plus its liveliness sweep (every 6 s), so it forgets us too
  /// (11 s worst case; held 6 s, the MIB kept dropping our MotorState).
  uint32_t down_ms{15000};
};

enum class Decision : uint8_t {
  WAIT,       ///< nothing to do
  REBUILD,    ///< tear the participant down now; bring it back once holding_down() is false
  HELD_DRIVE, ///< due, but the drive is not stopped
  HELD_HEAP,  ///< due, but the heap is short
};

struct Input {
  uint32_t now_ms{0}; ///< monotonic, wraps
  uint32_t rx{0};     ///< MotorCommands received so far (Link Counters::rx)
  bool up{false};     ///< a lease is held and the participant is running
  rammp::BoardState state{rammp::BoardState::ARMED}; ///< the supervisor's state
  bool console_drive{false}; ///< a console command is driving the bridge (bench)
  bool heap_ok{false};       ///< enough heap to rebuild (the caller's rule)
};

/// The watchdog has stopped the drive, or nothing commanded it: safe to take
/// the link away for a while.
inline bool drive_stopped(rammp::BoardState s, bool console_drive) {
  switch (s) {
  case rammp::BoardState::DISARMED:
  case rammp::BoardState::HOLDING:
  case rammp::BoardState::FAULT:
    return !console_drive;
  case rammp::BoardState::ARMED:
  case rammp::BoardState::SAFE_STOPPING:
    return false;
  }
  return false;
}

/// Below this shaft speed the wheel counts as at rest for a chip restart
/// (0.5 rad/s, about 5 rpm). A boot runs the bridge at centred duty for the
/// zero-current calibration, which brakes a rolling wheel and can fail the
/// calibration (audit F4), so a restart waits for the wheel to stand still.
inline constexpr float kRestartMaxRadS = 0.5f;

/// A chip restart (D57) may happen now: stricter than drive_stopped(), because
/// a restart also releases a hold. `state` is the supervisor's own state
/// (Supervisor::board_state(), where a soft timeout reads HOLDING, not the
/// FAULT it reports to the MIB after 1 s).
///  - DISARMED: the bridge is already Hi-Z; a restart changes nothing at the wheel.
///  - FAULT: latched. After a command loss that is the 60 s hard timeout
///    (kWatchdogHardMs), by which time the MIB has long seen the wheel silent
///    or faulted, stopped the other wheel and gone to IDLE.
///  - HOLDING, SAFE_STOPPING, ARMED: never. The soft hold is what keeps the
///    wheel from rolling while the MIB may still come back.
/// Never with a console command driving, and never while the wheel turns.
inline bool restart_allowed(rammp::BoardState s, bool console_drive, float velocity_rad_s) {
  if (console_drive)
    return false;
  if (s != rammp::BoardState::DISARMED && s != rammp::BoardState::FAULT)
    return false;
  return velocity_rad_s < kRestartMaxRadS && velocity_rad_s > -kRestartMaxRadS;
}

class Watch {
public:
  explicit Watch(Policy p = {})
      : p_(p)
      , wait_ms_(p.first_ms) {}

  Decision step(const Input &in) {
    if (!seeded_) {
      seeded_ = true;
      last_rx_ = in.rx;
      since_ms_ = in.now_ms;
    }
    if (down_ && in.now_ms - down_at_ms_ >= p_.down_ms)
      down_ = false;
    if (in.rx != last_rx_) {
      last_rx_ = in.rx;
      since_ms_ = in.now_ms;
      heard_ = true;
      wait_ms_ = p_.first_ms;
      return Decision::WAIT;
    }
    if (!in.up) {
      was_up_ = false;
      since_ms_ = in.now_ms;
      return Decision::WAIT;
    }
    if (!was_up_) {
      was_up_ = true;
      since_ms_ = in.now_ms;
      heard_ = false;
    }
    if (in.now_ms - since_ms_ < threshold_ms())
      return Decision::WAIT;
    if (!drive_stopped(in.state, in.console_drive))
      return Decision::HELD_DRIVE;
    if (!in.heap_ok)
      return Decision::HELD_HEAP;
    rebuilds_++;
    wait_ms_ = wait_ms_ >= p_.max_ms / 2 ? p_.max_ms : wait_ms_ * 2;
    since_ms_ = in.now_ms;
    down_at_ms_ = in.now_ms;
    down_ = true;
    return Decision::REBUILD;
  }

  /// After a REBUILD: true until down_ms has passed. The caller keeps the
  /// participant down meanwhile.
  bool holding_down(uint32_t now_ms) const { return down_ && now_ms - down_at_ms_ < p_.down_ms; }

  /// Silence that makes the next rebuild due (backoff, or the discovery grace).
  uint32_t threshold_ms() const { return heard_ ? wait_ms_ : std::max(wait_ms_, p_.grace_ms); }
  /// How long the participant has been up without a MotorCommand.
  uint32_t silence_ms(uint32_t now_ms) const { return was_up_ ? now_ms - since_ms_ : 0; }
  uint32_t rebuilds() const { return rebuilds_; }
  const Policy &policy() const { return p_; }

private:
  Policy p_;
  uint32_t wait_ms_;
  uint32_t last_rx_{0};
  uint32_t since_ms_{0};
  uint32_t down_at_ms_{0};
  uint32_t rebuilds_{0};
  bool seeded_{false};
  bool down_{false}; ///< inside a rebuild's hold-down
  bool was_up_{false};
  bool heard_{false}; ///< a MotorCommand since the participant came up
};

} // namespace linkwatch
