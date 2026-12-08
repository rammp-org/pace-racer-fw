// Host test for the network liveness watchdog (net_watch.hpp, D48, D57):
// probes on quiet (nothing addressed to this board), a driver restart, then a
// chip restart; restarts capped by the streak; no lease with the MIB heard;
// stalled tcpip thread or link task; a driver restart only with the drive
// stopped and a chip restart only when restart_ok. Then the healthy silences
// the chair is known to have, none of which may restart anything, and the
// D57 proof that broadcast and multicast chatter no longer hides a dead path.

#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

#include "net_watch.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

using netwatch::Action;
using netwatch::Cause;
using netwatch::Input;
using netwatch::Watch;

namespace {

// The monitor's 250 ms tick. The tcpip thread and the link task are alive and
// traffic addressed to this board arrives unless told otherwise.
struct Sim {
  Watch w;
  uint32_t now{5000};
  Input in{.link_up = true, .has_ip = true, .drive_stopped = true, .restart_ok = true};
  bool uni_alive{true}, tcpip_alive{true}, task_alive{true};
  std::vector<std::pair<uint32_t, Action>> acts; // every non-NONE action

  Action tick() {
    in.now_ms = now;
    if (uni_alive)
      in.rx_unicast++;
    if (tcpip_alive)
      in.tcpip_beats++;
    if (task_alive)
      in.link_ticks += 12;
    const Action a = w.step(in);
    if (a != Action::NONE)
      acts.push_back({now, a});
    now += 250;
    return a;
  }
  void run_ms(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 250)
      tick();
  }
  // Time (from 'from') of the first action a, or -1.
  long first(Action a, uint32_t from = 0) const {
    for (const auto &[t, x] : acts)
      if (x == a && t >= from)
        return (long)t;
    return -1;
  }
  int count(Action a) const {
    int n = 0;
    for (const auto &e : acts)
      // cppcheck-suppress useStlAlgorithm
      n += e.second == a;
    return n;
  }
};

void healthy_does_nothing() {
  Sim s;
  s.run_ms(10 * 60 * 1000);
  CHECK(s.acts.empty());
}

void commands_alone_count_as_alive() {
  // MotorCommands arrive (even if they were not unicast): nothing to judge.
  Sim s;
  s.uni_alive = false;
  for (int i = 0; i < 10 * 60 * 4; i++) {
    s.in.cmd_rx += 5;
    s.tick();
  }
  CHECK(s.acts.empty());
}

void quiet_probes_then_restarts_then_reboots() {
  Sim s;
  s.run_ms(5000);
  const uint32_t dead = s.now;
  s.uni_alive = false;
  s.run_ms(60000);
  // Probes from 4 s of quiet, every 2 s.
  const long p1 = s.first(Action::PROBE);
  CHECK(p1 >= (long)dead + 3750 && p1 <= (long)dead + 4250);
  const long p2 = s.first(Action::PROBE, (uint32_t)p1 + 1);
  CHECK(p2 - p1 >= 2000 && p2 - p1 <= 2250);
  // One restart at 15 s, a chip restart 30 s after it.
  const long r = s.first(Action::RESTART_ETH);
  CHECK(r >= (long)dead + 14750 && r <= (long)dead + 15250);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  const long b = s.first(Action::REBOOT);
  CHECK(b - r >= 30000 && b - r <= 30250);
  CHECK(s.w.cause() == Cause::RX_SILENT);
  CHECK(s.w.eth_restarts() == 1);
}

void restart_that_works_ends_the_episode() {
  Sim s;
  s.uni_alive = false;
  s.run_ms(16000);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  // The driver restart drops the lease; DHCP completes, a probe is answered.
  s.in.has_ip = false;
  s.run_ms(2000);
  s.in.has_ip = true;
  s.run_ms(4000);
  s.uni_alive = true;
  s.run_ms(5 * 60 * 1000);
  CHECK(s.count(Action::REBOOT) == 0);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  CHECK(s.w.cause() == Cause::NONE);
}

void after_restart_quiet_is_judged_without_a_lease() {
  Sim s;
  s.uni_alive = false;
  s.run_ms(16000);
  s.in.has_ip = false; // the restart dropped the lease and DHCP never completes
  s.in.link_up = false;
  s.run_ms(31000);
  CHECK(s.count(Action::REBOOT) >= 1);
}

void no_lease_without_the_mib_or_no_link_is_never_judged() {
  Sim s;
  s.uni_alive = false;
  s.in.has_ip = false;
  s.in.mib_heard = false; // the MIB is off: no lease is the expected state
  s.run_ms(10 * 60 * 1000);
  CHECK(s.acts.empty());
  Sim t;
  t.uni_alive = false;
  t.in.link_up = false;
  t.in.mib_heard = true; // (cannot be, without link; and even so)
  t.run_ms(10 * 60 * 1000);
  CHECK(t.acts.empty());
}

void no_lease_with_the_mib_heard_restarts_at_60s() {
  Sim s;
  s.uni_alive = false;
  s.in.has_ip = false;
  s.in.mib_heard = true; // the MIB announces itself; our DHCP gets nowhere
  const uint32_t from = s.now;
  s.run_ms(59000);
  CHECK(s.acts.empty());
  s.run_ms(2000);
  const long r = s.first(Action::RESTART_ETH);
  CHECK(r >= (long)from + 59750 && r <= (long)from + 60250);
  CHECK(s.w.cause() == Cause::NO_LEASE);
  s.run_ms(31000);
  const long b = s.first(Action::REBOOT);
  CHECK(b - r >= 30000 && b - r <= 30250);
}

void no_lease_clock_needs_the_mib_heard_throughout() {
  // The MIB is heard for 40 s, not for 20, heard again: the clock restarts.
  Sim s;
  s.uni_alive = false;
  s.in.has_ip = false;
  s.in.mib_heard = true;
  s.run_ms(40000);
  s.in.mib_heard = false;
  s.run_ms(20000);
  s.in.mib_heard = true;
  s.run_ms(50000);
  CHECK(s.acts.empty());
  // A lease at 50 s of the new episode: nothing, ever.
  s.in.has_ip = true;
  s.uni_alive = true;
  s.run_ms(10 * 60 * 1000);
  CHECK(s.acts.empty());
}

void lease_arrival_starts_the_clock_fresh() {
  Sim s;
  s.uni_alive = false;
  s.in.has_ip = false;
  s.run_ms(60000); // a long wait for a lease, the MIB not heard
  s.in.has_ip = true;
  const uint32_t got = s.now;
  s.run_ms(3500);
  CHECK(s.acts.empty());
  s.run_ms(1000);
  const long p = s.first(Action::PROBE);
  CHECK(p >= (long)got + 3750);
}

void streak_caps_reboots() {
  Sim s;
  s.in.streak = 3;
  s.uni_alive = false;
  s.run_ms(10 * 60 * 1000);
  CHECK(s.count(Action::REBOOT) == 0);
  // First restart at 15 s, then one per 60 s backoff.
  const int n = s.count(Action::RESTART_ETH);
  CHECK(n >= 9 && n <= 11);
  long prev = -1;
  for (const auto &[t, a] : s.acts)
    if (a == Action::RESTART_ETH) {
      if (prev >= 0)
        CHECK(t - prev >= 60000 && t - prev <= 60250);
      prev = (long)t;
    }
  Sim u;
  u.in.streak = 2;
  u.uni_alive = false;
  u.run_ms(50000);
  CHECK(u.count(Action::REBOOT) >= 1);
}

void tcpip_stall_reboots_at_5s() {
  Sim s;
  s.run_ms(2000);
  const uint32_t at = s.now;
  s.tcpip_alive = false;
  s.run_ms(8000);
  const long b = s.first(Action::REBOOT);
  CHECK(b >= (long)at + 4750 && b <= (long)at + 5250);
  CHECK(s.w.cause() == Cause::TCPIP_STALLED);
  CHECK(s.count(Action::RESTART_ETH) == 0);
}

void link_task_stall_reboots_at_20s() {
  Sim s;
  s.run_ms(2000);
  const uint32_t at = s.now;
  s.task_alive = false;
  s.run_ms(19000);
  CHECK(s.count(Action::REBOOT) == 0);
  s.run_ms(6000);
  const long b = s.first(Action::REBOOT);
  CHECK(b >= (long)at + 19750 && b <= (long)at + 20250);
  CHECK(s.w.cause() == Cause::LINK_TASK_STALLED);
}

void task_stalls_are_judged_without_a_lease() {
  Sim s;
  s.in.has_ip = false;
  s.in.link_up = false;
  s.tcpip_alive = false;
  s.run_ms(6000);
  CHECK(s.count(Action::REBOOT) >= 1);
}

void never_while_the_drive_runs() {
  Sim s;
  s.in.drive_stopped = false;
  s.in.restart_ok = false;
  s.uni_alive = false;
  s.tcpip_alive = false;
  s.task_alive = false;
  s.run_ms(5 * 60 * 1000);
  CHECK(s.count(Action::REBOOT) == 0);
  CHECK(s.count(Action::RESTART_ETH) == 0);
  CHECK(s.count(Action::HELD_DRIVE) > 0);
  // Acts on the first tick once a restart is allowed.
  s.in.drive_stopped = true;
  s.in.restart_ok = true;
  CHECK(s.tick() == Action::REBOOT);
}

void holding_gets_the_driver_restart_but_not_the_chip_restart() {
  // A soft-timeout HOLDING: drive stopped (a driver restart costs nothing at
  // the wheel), but a chip restart would release the hold. The supervisor
  // latches FAULT 60 s after the last command; from then on restart_ok.
  Sim s;
  s.in.restart_ok = false;
  s.uni_alive = false;
  const uint32_t lost = s.now;
  s.run_ms(59000);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  CHECK(s.count(Action::REBOOT) == 0);
  CHECK(s.count(Action::HELD_DRIVE) > 0);
  s.in.restart_ok = true; // FAULT(WATCHDOG) latched at 60 s
  s.run_ms(2000);
  const long b = s.first(Action::REBOOT);
  CHECK(b >= (long)lost + 59000 && b <= (long)lost + 60250);
}

void probes_still_go_out_while_held() {
  // Probing is not an action on the drive: a quiet link with the drive held
  // still probes before the restart is due.
  Sim s;
  s.in.drive_stopped = false;
  s.in.restart_ok = false;
  s.uni_alive = false;
  s.run_ms(12000);
  CHECK(s.count(Action::PROBE) >= 3);
  CHECK(s.count(Action::HELD_DRIVE) == 0);
}

void clock_wrap() {
  Sim s;
  s.now = 0xFFFFFFFFu - 20000;
  s.run_ms(40000);
  CHECK(s.acts.empty());
  s.uni_alive = false;
  const uint32_t dead = s.now;
  s.run_ms(16000);
  const long r = s.first(Action::RESTART_ETH);
  CHECK(r >= 0 && (uint32_t)r - dead >= 14750 && (uint32_t)r - dead <= 15250);
}

// ---- frames on the wire (D57) ------------------------------------------------------

constexpr uint8_t kOurMac[6] = {0x8c, 0xfd, 0x49, 0xa2, 0xdd, 0xc7};
constexpr uint8_t kPeerMac[6] = {0x8c, 0xfd, 0x49, 0x11, 0x22, 0x33};
constexpr uint8_t kMibMac[6] = {0x8c, 0xfd, 0x49, 0x44, 0x55, 0x66};
constexpr uint8_t kBcast[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
constexpr uint8_t kSpdpMcast[6] = {0x01, 0x00, 0x5e,
                                   0x7f, 0x00, 0x01}; // the RTPS SPDP multicast group

uint32_t ip(uint8_t a, uint8_t b, uint8_t c, uint8_t d) { // as on the wire
  const uint8_t v[4] = {a, b, c, d};
  uint32_t x;
  std::memcpy(&x, v, 4);
  return x;
}
const uint32_t kOurIp = ip(192, 168, 4, 12), kMibIp = ip(192, 168, 4, 1),
               kPeerIp = ip(192, 168, 4, 11), kMask = ip(255, 255, 255, 0);

using Frame = std::array<uint8_t, 60>;
Frame eth(const uint8_t *dst, const uint8_t *src, uint16_t type) {
  Frame f{};
  std::memcpy(f.data(), dst, 6);
  std::memcpy(f.data() + 6, src, 6);
  f[12] = (uint8_t)(type >> 8);
  f[13] = (uint8_t)type;
  return f;
}
Frame ipv4(const uint8_t *dst, const uint8_t *src_mac, uint32_t src_ip) {
  Frame f = eth(dst, src_mac, 0x0800);
  std::memcpy(f.data() + 26, &src_ip, 4);
  return f;
}
Frame arp(const uint8_t *dst, const uint8_t *src_mac, uint32_t sender_ip) {
  Frame f = eth(dst, src_mac, 0x0806);
  std::memcpy(f.data() + 28, &sender_ip, 4);
  return f;
}

// The hook (net_monitor.hpp count_input) on a frame: what it counts and learns.
struct Hook {
  uint32_t rx{0}, rx_unicast{0};
  uint32_t peer{0};
  uint32_t mib_heard_at{0};
  bool mib_heard_any{false};
  void see(const Frame &f, uint32_t now) {
    rx++;
    const auto fi = netwatch::inspect(f.data(), (uint32_t)f.size(), kOurMac);
    if (fi.to_us)
      rx_unicast++;
    if (fi.src_ip != 0 && fi.src_ip == kMibIp) {
      mib_heard_at = now;
      mib_heard_any = true;
    } else if (netwatch::probe_candidate(fi, kMibIp, kOurIp, kMask)) {
      peer = fi.src_ip;
    }
  }
  bool mib_heard(uint32_t now) const { return mib_heard_any && now - mib_heard_at < 15000; }
};

void inspect_reads_the_frames() {
  const auto u = netwatch::inspect(arp(kOurMac, kMibMac, kMibIp).data(), 60, kOurMac);
  CHECK(u.to_us && u.src_ip == kMibIp);
  const auto b = netwatch::inspect(arp(kBcast, kPeerMac, kPeerIp).data(), 60, kOurMac);
  CHECK(!b.to_us && b.src_ip == kPeerIp);
  CHECK(netwatch::probe_candidate(b, kMibIp, kOurIp, kMask));
  const auto m = netwatch::inspect(ipv4(kSpdpMcast, kPeerMac, kPeerIp).data(), 60, kOurMac);
  CHECK(!m.to_us && m.src_ip == kPeerIp);
  // Not candidates: the MIB, ourselves, another subnet, a unicast frame, a short frame.
  CHECK(!netwatch::probe_candidate(
      netwatch::inspect(ipv4(kSpdpMcast, kMibMac, kMibIp).data(), 60, kOurMac), kMibIp, kOurIp,
      kMask));
  CHECK(!netwatch::probe_candidate(
      netwatch::inspect(ipv4(kSpdpMcast, kOurMac, kOurIp).data(), 60, kOurMac), kMibIp, kOurIp,
      kMask));
  CHECK(!netwatch::probe_candidate(
      netwatch::inspect(ipv4(kSpdpMcast, kPeerMac, ip(169, 254, 3, 7)).data(), 60, kOurMac), kMibIp,
      kOurIp, kMask));
  CHECK(!netwatch::probe_candidate(u, kMibIp, kOurIp, kMask));
  CHECK(netwatch::inspect(arp(kOurMac, kMibMac, kMibIp).data(), 20, kOurMac).src_ip == 0);
  CHECK(!netwatch::probe_candidate(b, kMibIp, 0, kMask)); // no lease: no subnet
}

// The chair LAN as the wheel's hook sees it, tick by tick (250 ms): the other
// wheel and the MIB each announce an RTPS participant by multicast every 2 s,
// someone ARPs by broadcast now and then, the MIB sends 20 MotorCommands a
// second by unicast, and a probe is answered by unicast from whichever host
// it was sent to, if that host is up and this board's path works.
struct Lan {
  Sim s;
  Hook h;
  bool mib_up{true}, peer_up{true}, path_ok{true}, commands{true};
  uint32_t probes_out{0}, chatter{0};
  uint32_t reboots{0};

  void tick() {
    const uint32_t t = s.now;
    // Multicast and broadcast chatter: arrives whatever this board's unicast
    // path and transmit path do (the dead path of audit F2).
    if (t % 2000 == 0) {
      if (peer_up)
        h.see(ipv4(kSpdpMcast, kPeerMac, kPeerIp), t), chatter++;
      if (mib_up)
        h.see(ipv4(kSpdpMcast, kMibMac, kMibIp), t), chatter++;
    }
    if (t % 3000 == 0 && peer_up)
      h.see(arp(kBcast, kPeerMac, kPeerIp), t), chatter++;
    // Unicast to us: commands (5 a tick at 20 Hz), if the MIB is up and the path works.
    if (path_ok && mib_up && commands) {
      for (int i = 0; i < 5; i++)
        h.see(ipv4(kOurMac, kMibMac, kMibIp), t);
      s.in.cmd_rx += 5;
    }
    s.uni_alive = false;
    s.in.rx_unicast = h.rx_unicast;
    s.in.mib_heard = h.mib_heard(t);
    const Action a = s.tick();
    if (a == Action::PROBE) {
      // The monitor alternates: first probe the MIB, then the peer (if known).
      const bool to_peer = h.peer != 0 && (s.w.probes() & 1u) == 0;
      probes_out++;
      const bool answered = path_ok && (to_peer ? peer_up : mib_up);
      if (answered)
        h.see(arp(kOurMac, to_peer ? kPeerMac : kMibMac, to_peer ? kPeerIp : kMibIp), t + 1);
    }
    if (a == Action::REBOOT) {
      // The chip restarts: a fresh Watch, the streak carried in RTC memory.
      reboots++;
      const uint32_t streak = s.in.streak + 1;
      const Input keep = s.in;
      s.w = Watch{};
      s.in = keep;
      s.in.streak = streak;
      s.in.has_ip = mib_up && path_ok; // a lease needs the MIB and a working path
    }
  }
  void run_ms(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 250)
      tick();
  }
};

void chatter_no_longer_hides_a_dead_path() {
  // Audit F2: the transmit path (or the unicast filter) dies; the LAN's
  // multicast and broadcast keep arriving. Up to fw 0.4.24 netwd counted
  // every frame, so the wheel stayed dark: count what it would have seen.
  Lan lan;
  lan.run_ms(60000);
  CHECK(lan.s.acts.empty());
  lan.path_ok = false;
  const uint32_t dead = lan.s.now, rx_before = lan.h.rx, chatter_before = lan.chatter;
  lan.run_ms(60000);
  // Chatter went on: under the old rule (any frame), no 15 s of silence ever.
  CHECK(lan.chatter - chatter_before >= 60);
  CHECK(lan.h.rx - rx_before >= 60);
  // The new rule: probes, the driver restart at 15 s, the chip at 45 s.
  CHECK(lan.s.count(Action::PROBE) >= 4);
  const long r = lan.s.first(Action::RESTART_ETH);
  CHECK(r >= (long)dead + 14750 && r <= (long)dead + 15250);
  const long b = lan.s.first(Action::REBOOT);
  CHECK(b >= (long)dead + 44750 && b <= (long)dead + 45500);
  std::printf("  dead path under chatter: %u multicast/broadcast frames in 60 s; driver restart "
              "at %ld ms, chip restart at %ld ms\n",
              lan.chatter - chatter_before, r - (long)dead, b - (long)dead);
}

void mib_off_for_minutes_with_the_other_wheel_on_restarts_nothing() {
  // The MIB is off (or reflashing) for 10 minutes; the other wheel is up.
  // The probes alternate, the other wheel answers every other one.
  Lan lan;
  lan.run_ms(30000);
  lan.mib_up = false;
  lan.run_ms(10 * 60 * 1000);
  CHECK(lan.h.peer == kPeerIp);
  CHECK(lan.s.count(Action::RESTART_ETH) == 0);
  CHECK(lan.s.count(Action::REBOOT) == 0);
  CHECK(lan.s.count(Action::PROBE) > 100);
  lan.mib_up = true;
  lan.run_ms(60000);
  CHECK(lan.s.count(Action::RESTART_ETH) == 0 && lan.s.count(Action::REBOOT) == 0);
  std::printf("  MIB off 10 min, other wheel up: %d probes, 0 restarts\n",
              lan.s.count(Action::PROBE));
}

void ros_nodes_joining_delay_commands_by_a_second() {
  // Commands stop for 1.2 s (ROS nodes joining on the Jetson), 20 times.
  Lan lan;
  for (int i = 0; i < 20; i++) {
    lan.run_ms(10000);
    lan.commands = false;
    lan.run_ms(1250);
    lan.commands = true;
  }
  CHECK(lan.s.acts.empty());
}

void mib_reflash_with_nobody_else_on_the_lan() {
  // The bench worst case: the MIB is the only other host and is silent for
  // 30 s (a reflash). The driver restart at 15 s is harmless; the chip
  // restart would come at 45 s, and the MIB is back at 30 s.
  Lan lan;
  lan.peer_up = false;
  lan.run_ms(20000);
  lan.mib_up = false;
  lan.run_ms(30000);
  CHECK(lan.s.count(Action::RESTART_ETH) == 1);
  lan.mib_up = true;
  // The driver restart dropped the lease: DHCP takes a few seconds.
  lan.s.in.has_ip = false;
  lan.run_ms(3000);
  lan.s.in.has_ip = true;
  lan.run_ms(5 * 60 * 1000);
  CHECK(lan.s.count(Action::REBOOT) == 0);
  CHECK(lan.s.count(Action::RESTART_ETH) == 1);
}

void no_mib_ever_backs_off() {
  // A wheel on a LAN with nobody at all (MIB off, other wheel off), lease
  // still held from before: the driver restart, one chip restart, and then
  // nothing, because without a lease and without the MIB heard nothing is
  // judged. An hour: one chip restart, not a loop.
  Lan lan;
  lan.peer_up = false;
  lan.run_ms(20000);
  lan.mib_up = false;
  lan.run_ms(16000);
  lan.s.in.has_ip = false; // the driver restart dropped the lease
  lan.run_ms(60 * 60 * 1000);
  CHECK(lan.reboots == 1);
  CHECK(lan.s.count(Action::RESTART_ETH) == 1);
  std::printf("  nobody on the LAN for 1 h: %u chip restart(s), %d driver restart(s)\n",
              lan.reboots, lan.s.count(Action::RESTART_ETH));
}

void mib_heard_but_path_dead_restarts_at_most_max_streak_times() {
  // The worst loop the rules allow: the MIB is heard (its multicast arrives)
  // but this board can never get a lease (transmit path dead for good). Three
  // chip restarts, then a driver restart a minute, for an hour.
  Lan lan;
  lan.peer_up = false;
  lan.path_ok = false;
  lan.s.in.has_ip = false;
  lan.run_ms(60 * 60 * 1000);
  CHECK(lan.reboots == 3);
  const int n = lan.s.count(Action::RESTART_ETH);
  CHECK(n >= 50 && n <= 60);
  std::printf("  MIB heard, no lease for 1 h: %u chip restarts, %d driver restarts\n", lan.reboots,
              n);
}

} // namespace

// ---- the receive budget -------------------------------------------------------

/// Frames at `pps` for `ms`, starting at `t`; how many the budget lets on.
static uint32_t offer(netwatch::RxBudget &b, uint32_t &t, uint32_t pps, uint32_t ms) {
  uint32_t passed = 0;
  uint64_t sent = 0;
  for (uint32_t i = 0; i < ms; i++, t++)
    for (; sent * 1000 < (uint64_t)(i + 1) * pps; sent++)
      passed += b.take(t) ? 1 : 0;
  return passed;
}

static void the_chairs_own_traffic_is_never_over_the_budget() {
  // The most a wheel received on the chair before the stress run: 95 frames a
  // second, MIB included. Ten minutes of it, then twice that.
  netwatch::RxBudget b;
  uint32_t t = 5000;
  CHECK(offer(b, t, 95, 10 * 60 * 1000) == 95 * 600);
  CHECK(offer(b, t, 190, 10 * 60 * 1000) == 190 * 600);
}

static void a_flood_gets_the_burst_and_then_the_rate() {
  // T4b: 1000 junk datagrams a second for 60 s.
  netwatch::RxBudget b;
  uint32_t t = 5000;
  const uint32_t first = offer(b, t, 1000, 1000);
  CHECK(first >= 250 + 250 - 2 && first <= 250 + 250 + 2); // the burst and one second's rate
  const uint32_t rest = offer(b, t, 1000, 59000);
  CHECK(rest >= 250 * 59 - 2 && rest <= 250 * 59 + 2);
  // 5000 a second, the suite's last stage: the same 250.
  const uint32_t more = offer(b, t, 5000, 10000);
  CHECK(more >= 2500 - 2 && more <= 2500 + 2);
}

static void quiet_refills_the_burst_and_no_more() {
  netwatch::RxBudget b;
  uint32_t t = 5000;
  offer(b, t, 5000, 2000);
  while (b.take(t)) // empty it
    ;
  t += 400; // 400 ms at 250 a second: 100 frames of credit
  uint32_t n = 0;
  while (b.take(t))
    n++;
  CHECK(n == 100);
  t += 24 * 3600 * 1000u; // a day: the burst, not a day's worth
  n = 0;
  while (b.take(t))
    n++;
  CHECK(n == 250);
}

static void the_budget_survives_the_clock_wrapping() {
  netwatch::RxBudget b;
  uint32_t t = 0xFFFFFFFFu - 1500; // wraps 1.5 s into the flood
  const uint32_t n = offer(b, t, 1000, 4000);
  CHECK(n >= 250 + 1000 - 2 && n <= 250 + 1000 + 2);
  CHECK(t < 5000);
}

static void a_budget_of_ones_own() {
  netwatch::RxBudget b(netwatch::RxBudget::Policy{.per_s = 10, .burst = 3});
  uint32_t t = 100;
  const uint32_t n = offer(b, t, 1000, 1000);
  CHECK(n == 3 + 9 || n == 3 + 10); // the burst and a second's rate, to the frame
}

int main() {
  the_chairs_own_traffic_is_never_over_the_budget();
  a_flood_gets_the_burst_and_then_the_rate();
  quiet_refills_the_burst_and_no_more();
  the_budget_survives_the_clock_wrapping();
  a_budget_of_ones_own();
  healthy_does_nothing();
  commands_alone_count_as_alive();
  quiet_probes_then_restarts_then_reboots();
  restart_that_works_ends_the_episode();
  after_restart_quiet_is_judged_without_a_lease();
  no_lease_without_the_mib_or_no_link_is_never_judged();
  no_lease_with_the_mib_heard_restarts_at_60s();
  no_lease_clock_needs_the_mib_heard_throughout();
  lease_arrival_starts_the_clock_fresh();
  streak_caps_reboots();
  tcpip_stall_reboots_at_5s();
  link_task_stall_reboots_at_20s();
  task_stalls_are_judged_without_a_lease();
  never_while_the_drive_runs();
  holding_gets_the_driver_restart_but_not_the_chip_restart();
  probes_still_go_out_while_held();
  clock_wrap();
  inspect_reads_the_frames();
  chatter_no_longer_hides_a_dead_path();
  mib_off_for_minutes_with_the_other_wheel_on_restarts_nothing();
  ros_nodes_joining_delay_commands_by_a_second();
  mib_reflash_with_nobody_else_on_the_lan();
  no_mib_ever_backs_off();
  mib_heard_but_path_dead_restarts_at_most_max_streak_times();
  if (g_fail) {
    std::printf("net_watch: %d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("net_watch: all checks passed\n");
  return 0;
}
