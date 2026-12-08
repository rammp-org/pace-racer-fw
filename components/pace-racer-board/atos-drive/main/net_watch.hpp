#pragma once

// When a wheel's own network has died and what to do about it (D48).
//
// On 2026-12-02 drive_left went dark on the chair 4.5 min after a MIB reboot
// and stayed dark until a power cycle: no MotorState, no ARP reply, no answer
// on its service port or to PACE?, while its RJ45 kept link (solid green) and
// activity (blinking yellow). The board had not reset (no new DHCP request
// reached the MIB). So something between the W5500 and the application had
// stopped: the W5500 or its RX task, lwIP's tcpip thread, or a task starving
// them. The RTPS rebuild backstop (D47, link_watch.hpp) cannot help there: it
// rebuilds the participant on a stack that no longer receives anything.
//
// Pure: time and observations in, a decision out. netmon::Monitor (in
// net_monitor.hpp) samples on its own task every 250 ms and acts. Host-tested
// in tests/host_supervisor/test_net_watch.cpp.
//
// Signals, each for one layer:
//  - addressed: frames the W5500 driver handed to the stack that were sent to
//    this board's own MAC (rx_unicast, counted in the esp_eth input hook), and
//    MotorCommands (cmd_rx). Stops when the W5500, its SPI, its RX task, the
//    unicast filter or this board's transmit path dies: an ARP probe that never
//    leaves gets no reply. Broadcast and multicast are NOT counted (D57): on the
//    chair LAN they never stop (every participant announces itself every 2 s),
//    so up to fw 0.4.24 they hid a dead transmit or unicast path (audit F2).
//  - mib_heard: a frame from the DHCP server (the MIB) in the last few
//    seconds, whatever it was. Says the MIB is up, so a missing lease is ours.
//  - tcpip_beats: a callback posted to lwIP's tcpip thread every tick and run
//    there. Stops when that thread is blocked or starved.
//  - link_ticks: AtosLink's 50 Hz tick. Stops when the link task is stuck,
//    for example inside a participant teardown.
//
// Rules:
//  - A stalled tcpip thread or link task: restart the chip (nothing short of
//    it helps). The board side aborts, so the core dump shows the stuck task.
//  - Quiet (nothing addressed to this board) is only judged with link up and a
//    lease. From probe_after_ms of quiet the monitor sends an ARP request every
//    probe_every_ms, alternately to the DHCP server and to another host it has
//    heard on the LAN; either one's reply is unicast to this board. So a live
//    path is never quiet for more than a few seconds while anyone at all is on
//    the LAN, the MIB included or not (the chair's other wheel always is).
//  - rx_dead_ms of quiet: stop and start the ethernet driver once.
//    restart_grace_ms more without a frame addressed to it: restart the chip.
//  - Link up, the DHCP server heard, but no lease for lease_dead_ms: the same
//    driver restart, then the chip. Without the server heard nothing is judged:
//    a MIB that is off or rebooting leaves a wheel without a lease legitimately.
//  - Chip restarts for quiet or no lease stop after max_streak in a row (the
//    streak survives the restart in RTC memory and clears once the network is
//    healthy): a MIB that is off or unplugged must not keep the wheel
//    restarting. After that, only a driver restart every restart_backoff_ms.
//  - A driver restart only while the drive is stopped (drive_stopped, see
//    linkwatch::drive_stopped): it costs the commands, never the hold.
//  - A chip restart only when restart_ok (linkwatch::restart_allowed): the
//    supervisor DISARMED or latched in FAULT, no console drive, the wheel at
//    rest. A restart releases the hold, so a soft-timeout HOLDING waits until
//    the supervisor latches FAULT (60 s after the last command).

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace netwatch {

struct Policy {
  /// Quiet (nothing addressed to this board) before the first ARP probe.
  uint32_t probe_after_ms{4000};
  /// Probe interval while quiet. Probes alternate between the DHCP server and
  /// another host heard on the LAN, so each is asked every 2 * probe_every_ms.
  uint32_t probe_every_ms{2000};
  /// Quiet (with probes going out) before the driver is restarted.
  uint32_t rx_dead_ms{15000};
  /// After a driver restart, this long with nothing addressed to this board:
  /// restart the chip. 30 s: a MIB reflash is silent for about 30 s, and on a
  /// LAN with nobody else to answer a probe this is what rides it out.
  uint32_t restart_grace_ms{30000};
  /// Link up, the DHCP server heard, no lease for this long: driver restart.
  /// A lease takes 1 to 5 s after link up or a driver restart.
  uint32_t lease_dead_ms{60000};
  /// A posted tcpip heartbeat not run for this long: restart the chip.
  uint32_t tcpip_dead_ms{5000};
  /// No AtosLink tick for this long: restart the chip. Generous: a participant
  /// teardown joins the engine's tasks on the link task, and is the slowest
  /// thing it does.
  uint32_t task_dead_ms{20000};
  /// Consecutive quiet or no-lease restarts before they stop.
  uint32_t max_streak{3};
  /// With the restarts spent, a driver restart at most this often.
  uint32_t restart_backoff_ms{60000};
};

enum class Cause : uint8_t {
  NONE = 0,
  RX_SILENT = 1,         ///< nothing addressed to this board despite ARP probes
  TCPIP_STALLED = 2,     ///< lwIP's tcpip thread stopped running callbacks
  LINK_TASK_STALLED = 3, ///< AtosLink's tick stopped
  NO_LEASE = 4,          ///< link up, the DHCP server heard, no lease
};

inline const char *cause_name(Cause c) {
  switch (c) {
  case Cause::NONE:
    return "none";
  case Cause::RX_SILENT:
    return "rx_silent";
  case Cause::TCPIP_STALLED:
    return "tcpip_stalled";
  case Cause::LINK_TASK_STALLED:
    return "link_task_stalled";
  case Cause::NO_LEASE:
    return "no_lease";
  }
  return "?";
}

enum class Action : uint8_t {
  NONE,
  PROBE,       ///< send one ARP request (the monitor picks the host)
  RESTART_ETH, ///< stop and start the ethernet driver
  REBOOT,      ///< record the breadcrumb and restart the chip
  HELD_DRIVE,  ///< due, but the drive is not stopped / a restart is not allowed
};

struct Input {
  uint32_t now_ms{0};      ///< monotonic, wraps
  bool link_up{false};     ///< PHY link
  bool has_ip{false};      ///< a DHCP lease is held
  uint32_t rx_unicast{0};  ///< frames addressed to this board's MAC so far
  uint32_t cmd_rx{0};      ///< MotorCommands received so far
  bool mib_heard{false};   ///< a frame from the DHCP server lately
  uint32_t tcpip_beats{0}; ///< tcpip heartbeats run so far
  uint32_t link_ticks{0};  ///< AtosLink ticks so far
  bool drive_stopped{false}; ///< a driver restart may happen (linkwatch::drive_stopped)
  bool restart_ok{false};    ///< a chip restart may happen (linkwatch::restart_allowed)
  uint32_t streak{0};        ///< quiet/no-lease restarts in a row, including earlier boots
};

class Watch {
public:
  // cppcheck-suppress [passedByValueCallback,passedByValue] ; a small struct, copied once
  explicit Watch(Policy p = {})
      : p_(p) {}

  Action step(const Input &in) {
    if (!seeded_) {
      seeded_ = true;
      last_uni_ = in.rx_unicast;
      last_cmd_ = in.cmd_rx;
      last_beat_ = in.tcpip_beats;
      last_tick_ = in.link_ticks;
      quiet_since_ = beat_since_ = tick_since_ = nolease_since_ = in.now_ms;
    }
    if (in.tcpip_beats != last_beat_) {
      last_beat_ = in.tcpip_beats;
      beat_since_ = in.now_ms;
    }
    if (in.link_ticks != last_tick_) {
      last_tick_ = in.link_ticks;
      tick_since_ = in.now_ms;
    }
    if (in.rx_unicast != last_uni_ || in.cmd_rx != last_cmd_) {
      last_uni_ = in.rx_unicast;
      last_cmd_ = in.cmd_rx;
      quiet_since_ = in.now_ms;
      restarted_ = false;
      probed_ = false;
      if (cause_ == Cause::RX_SILENT || cause_ == Cause::NO_LEASE)
        cause_ = Cause::NONE;
    }

    if (in.now_ms - beat_since_ >= p_.tcpip_dead_ms)
      return act(Cause::TCPIP_STALLED, Action::REBOOT, in);
    if (in.now_ms - tick_since_ >= p_.task_dead_ms)
      return act(Cause::LINK_TASK_STALLED, Action::REBOOT, in);

    // After a driver restart the lease is gone until DHCP completes, and the
    // server's replies may be broadcast: keep judging until a frame addressed
    // to this board arrives (a probe reply once the lease is back).
    if (restarted_) {
      if (in.now_ms - restarted_at_ < p_.restart_grace_ms)
        return in.has_ip ? probe_if_due(in) : Action::NONE;
      if (in.streak < p_.max_streak)
        return act(silence_, Action::REBOOT, in);
      if (in.now_ms - restarted_at_ < p_.restart_backoff_ms)
        return Action::NONE;
      return act(silence_, Action::RESTART_ETH, in);
    }
    if (!in.link_up) {
      quiet_since_ = nolease_since_ = in.now_ms;
      probed_ = false;
      return Action::NONE;
    }
    if (!in.has_ip) {
      quiet_since_ = in.now_ms;
      probed_ = false;
      if (!in.mib_heard) {
        nolease_since_ = in.now_ms;
        return Action::NONE;
      }
      if (in.now_ms - nolease_since_ >= p_.lease_dead_ms)
        return act(Cause::NO_LEASE, Action::RESTART_ETH, in);
      return Action::NONE;
    }
    nolease_since_ = in.now_ms;
    if (in.now_ms - quiet_since_ >= p_.rx_dead_ms)
      return act(Cause::RX_SILENT, Action::RESTART_ETH, in);
    return probe_if_due(in);
  }

  /// Time with nothing addressed to this board (0 before the first step).
  uint32_t quiet_ms(uint32_t now_ms) const { return seeded_ ? now_ms - quiet_since_ : 0; }
  /// The cause of the last action or hold; NONE once frames flow again.
  Cause cause() const { return cause_; }
  uint32_t eth_restarts() const { return eth_restarts_; }
  uint32_t probes() const { return probes_; }
  const Policy &policy() const { return p_; }

private:
  Action act(Cause c, Action a, const Input &in) {
    cause_ = c;
    if (a == Action::REBOOT ? !in.restart_ok : !in.drive_stopped)
      return Action::HELD_DRIVE;
    if (a == Action::RESTART_ETH) {
      restarted_ = true;
      restarted_at_ = in.now_ms;
      silence_ = c;
      eth_restarts_++;
      probed_ = false;
    }
    return a;
  }

  Action probe_if_due(const Input &in) {
    if (in.now_ms - quiet_since_ < p_.probe_after_ms)
      return Action::NONE;
    if (probed_ && in.now_ms - last_probe_ < p_.probe_every_ms)
      return Action::NONE;
    probed_ = true;
    last_probe_ = in.now_ms;
    probes_++;
    return Action::PROBE;
  }

  Policy p_;
  bool seeded_{false};
  uint32_t last_uni_{0}, last_cmd_{0}, last_beat_{0}, last_tick_{0};
  uint32_t quiet_since_{0}, beat_since_{0}, tick_since_{0}, nolease_since_{0};
  bool restarted_{false};
  uint32_t restarted_at_{0};
  Cause silence_{Cause::RX_SILENT}; ///< what the running driver restart was for
  bool probed_{false};
  uint32_t last_probe_{0};
  uint32_t eth_restarts_{0};
  uint32_t probes_{0};
  Cause cause_{Cause::NONE};
};

/// One received Ethernet frame as the input hook sees it (D57).
struct FrameInfo {
  bool to_us{false};  ///< destination MAC is this board's: the only kind Watch counts
  uint32_t src_ip{0}; ///< IPv4 source, or ARP sender address, as on the wire; 0 = neither
};

inline FrameInfo inspect(const uint8_t *buf, uint32_t len, const uint8_t mac[6]) {
  FrameInfo f;
  f.to_us = len >= 6 && std::memcmp(buf, mac, 6) == 0;
  if (len >= 34) {
    const uint16_t type = (uint16_t)(buf[12] << 8 | buf[13]);
    // IPv4 by source address (offset 26), ARP by sender address (offset 28).
    const uint8_t *from = type == 0x0800 ? buf + 26 : type == 0x0806 ? buf + 28 : nullptr;
    if (from)
      std::memcpy(&f.src_ip, from, sizeof(f.src_ip));
  }
  return f;
}

/// A host worth an ARP probe while the MIB is quiet: heard by broadcast or
/// multicast, on this board's subnet, neither this board nor the MIB.
inline bool probe_candidate(const FrameInfo &f, uint32_t mib_ip, uint32_t our_ip, uint32_t mask) {
  return !f.to_us && f.src_ip != 0 && f.src_ip != mib_ip && our_ip != 0 && mask != 0 &&
         f.src_ip != our_ip && ((f.src_ip ^ our_ip) & mask) == 0;
}

/// How many received frames a second go on to the IP stack.
///
/// On 2026-12-02 a flood of 1000 junk datagrams a second at the RTPS port
/// reset drive_right through the task watchdog: for 10 s core 0 always had a
/// task above idle priority to run (wheel-coredumps.md, section 5). Every
/// frame costs the driver's SPI read, lwIP, the RTPS reactor, a worker and
/// the parser, and none of them ever waits for the others to finish. Lowering
/// a priority does not help: the idle task runs only when nothing else on its
/// core is ready, whatever the others' priorities, so the load itself has to
/// stop arriving.
///
/// A token bucket in the driver's receive task, before the stack sees the
/// frame: per_s frames a second with a burst of `burst`. A frame over that is
/// dropped there, where it has cost one SPI read and nothing else, and the
/// caller then sleeps one tick, so under a flood the receive task handles at
/// most one frame a tick and the W5500 drops what its own buffer cannot hold.
/// Frames from the MIB do not go through the bucket (the caller's choice):
/// they carry the drive's commands.
///
/// The wheels received 39 frames a second (median) and at most 95, MIB
/// included, over 153 soak samples on the chair before the stress run, so 250
/// a second is not reached by the chair's own traffic.
class RxBudget {
public:
  struct Policy {
    uint32_t per_s{250};
    uint32_t burst{250};
  };

  RxBudget() = default;
  explicit RxBudget(const Policy &p)
      : p_(p)
      , credit_(p.burst * kUnit) {}

  /// One frame at now_ms (any clock that counts ms and wraps). True = it may
  /// go on, false = over the budget.
  bool take(uint32_t now_ms) {
    // An idle minute fills any bucket; clamped so the product below fits.
    const uint32_t dt = std::min<uint32_t>(now_ms - last_ms_, 60000);
    last_ms_ = now_ms;
    credit_ = std::min<uint64_t>((uint64_t)credit_ + (uint64_t)dt * p_.per_s, p_.burst * kUnit);
    if (credit_ < kUnit)
      return false;
    credit_ -= kUnit;
    return true;
  }

private:
  static constexpr uint32_t kUnit = 1000; ///< credit is in 1/1000 frame: per_s credit per ms
  Policy p_{};
  uint32_t credit_{Policy{}.burst * kUnit};
  uint32_t last_ms_{0};
};

} // namespace netwatch
