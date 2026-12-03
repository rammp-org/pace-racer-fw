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
// Three signals, each for one layer:
//  - rx_frames: frames the W5500 driver handed to the stack (a counting hook on
//    the esp_eth input path). Stops when the W5500, its SPI or its RX task dies.
//  - tcpip_beats: a callback posted to lwIP's tcpip thread every tick and run
//    there. Stops when that thread is blocked or starved.
//  - link_ticks: AtosLink's 50 Hz tick. Stops when the link task is stuck,
//    for example inside a participant teardown.
//
// Rules:
//  - A stalled tcpip thread or link task: reboot (nothing short of it helps).
//  - Receive silence is only judged with link up and a lease, because an idle
//    LAN with nobody on it is legitimately silent. From probe_after_ms of
//    silence the monitor sends an ARP request to the DHCP server every
//    probe_every_ms, so a live network always answers within the window.
//  - rx_dead_ms of silence: stop and start the ethernet driver once.
//    restart_grace_ms more without a frame: reboot.
//  - Reboots for silence stop after max_streak in a row (the streak survives
//    the reboot in RTC memory and clears once the network is healthy): a
//    MIB that is off or unplugged must not keep the wheel rebooting. After
//    that, only a driver restart every restart_backoff_ms.
//  - Never while the drive could be under command: only when the caller's
//    drive_stopped is true (linkwatch::drive_stopped). With the network dead
//    the 200 ms command watchdog has already stopped an ARMED drive.

#include <algorithm>
#include <cstdint>

namespace netwatch {

struct Policy {
  /// Receive silence before the first ARP probe of the DHCP server.
  uint32_t probe_after_ms{4000};
  /// Probe interval while silent.
  uint32_t probe_every_ms{2000};
  /// Receive silence (with probes going out) before the driver is restarted.
  uint32_t rx_dead_ms{15000};
  /// After a driver restart, this long without a frame: reboot.
  uint32_t restart_grace_ms{15000};
  /// A posted tcpip heartbeat not run for this long: reboot.
  uint32_t tcpip_dead_ms{5000};
  /// No AtosLink tick for this long: reboot. Generous: a participant teardown
  /// joins the engine's tasks on the link task, and is the slowest thing it does.
  uint32_t task_dead_ms{20000};
  /// Consecutive silence reboots before they stop.
  uint32_t max_streak{3};
  /// With the reboots spent, a driver restart at most this often.
  uint32_t restart_backoff_ms{60000};
};

enum class Cause : uint8_t {
  NONE = 0,
  RX_SILENT = 1,         ///< no frame from the W5500 driver despite ARP probes
  TCPIP_STALLED = 2,     ///< lwIP's tcpip thread stopped running callbacks
  LINK_TASK_STALLED = 3, ///< AtosLink's tick stopped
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
  }
  return "?";
}

enum class Action : uint8_t {
  NONE,
  PROBE,       ///< send one ARP request to the DHCP server
  RESTART_ETH, ///< stop and start the ethernet driver
  REBOOT,      ///< record the breadcrumb and restart the chip
  HELD_DRIVE,  ///< due, but the drive is not stopped
};

struct Input {
  uint32_t now_ms{0};      ///< monotonic, wraps
  bool link_up{false};     ///< PHY link
  bool has_ip{false};      ///< a DHCP lease is held
  uint32_t rx_frames{0};   ///< frames the driver handed to the stack so far
  uint32_t tcpip_beats{0}; ///< tcpip heartbeats run so far
  uint32_t link_ticks{0};  ///< AtosLink ticks so far
  bool drive_stopped{false};
  uint32_t streak{0}; ///< silence reboots in a row, including earlier boots
};

class Watch {
public:
  explicit Watch(Policy p = {})
      : p_(p) {}

  Action step(const Input &in) {
    if (!seeded_) {
      seeded_ = true;
      last_rx_ = in.rx_frames;
      last_beat_ = in.tcpip_beats;
      last_tick_ = in.link_ticks;
      rx_since_ = beat_since_ = tick_since_ = in.now_ms;
    }
    if (in.tcpip_beats != last_beat_) {
      last_beat_ = in.tcpip_beats;
      beat_since_ = in.now_ms;
    }
    if (in.link_ticks != last_tick_) {
      last_tick_ = in.link_ticks;
      tick_since_ = in.now_ms;
    }
    if (in.rx_frames != last_rx_) {
      last_rx_ = in.rx_frames;
      rx_since_ = in.now_ms;
      restarted_ = false;
      probed_ = false;
      if (cause_ == Cause::RX_SILENT)
        cause_ = Cause::NONE;
    }

    if (in.now_ms - beat_since_ >= p_.tcpip_dead_ms)
      return act(Cause::TCPIP_STALLED, Action::REBOOT, in);
    if (in.now_ms - tick_since_ >= p_.task_dead_ms)
      return act(Cause::LINK_TASK_STALLED, Action::REBOOT, in);

    // After a driver restart the lease is gone until DHCP completes, which
    // needs a working receive path: keep judging until a frame arrives.
    if (restarted_) {
      if (in.now_ms - restarted_at_ < p_.restart_grace_ms)
        return probe_if_due(in);
      if (in.streak < p_.max_streak)
        return act(Cause::RX_SILENT, Action::REBOOT, in);
      if (in.now_ms - restarted_at_ < p_.restart_backoff_ms)
        return Action::NONE;
      return act(Cause::RX_SILENT, Action::RESTART_ETH, in);
    }
    if (!in.link_up || !in.has_ip) {
      rx_since_ = in.now_ms;
      probed_ = false;
      return Action::NONE;
    }
    if (in.now_ms - rx_since_ >= p_.rx_dead_ms)
      return act(Cause::RX_SILENT, Action::RESTART_ETH, in);
    return probe_if_due(in);
  }

  /// Receive silence so far (0 while not judged).
  uint32_t rx_silent_ms(uint32_t now_ms) const { return seeded_ ? now_ms - rx_since_ : 0; }
  /// The cause of the last action or hold; NONE once frames flow again.
  Cause cause() const { return cause_; }
  uint32_t eth_restarts() const { return eth_restarts_; }
  uint32_t probes() const { return probes_; }
  const Policy &policy() const { return p_; }

private:
  Action act(Cause c, Action a, const Input &in) {
    cause_ = c;
    if (!in.drive_stopped)
      return Action::HELD_DRIVE;
    if (a == Action::RESTART_ETH) {
      restarted_ = true;
      restarted_at_ = in.now_ms;
      eth_restarts_++;
      probed_ = false;
    }
    return a;
  }

  Action probe_if_due(const Input &in) {
    if (in.now_ms - rx_since_ < p_.probe_after_ms)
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
  uint32_t last_rx_{0}, last_beat_{0}, last_tick_{0};
  uint32_t rx_since_{0}, beat_since_{0}, tick_since_{0};
  bool restarted_{false};
  uint32_t restarted_at_{0};
  bool probed_{false};
  uint32_t last_probe_{0};
  uint32_t eth_restarts_{0};
  uint32_t probes_{0};
  Cause cause_{Cause::NONE};
};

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
