// Host test for the network liveness watchdog (net_watch.hpp, D48): probes on
// receive silence, a driver restart, then a reboot; reboots capped by the
// streak; stalled tcpip thread or link task; never while the drive runs.

#include <cstdio>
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
// frames arrive unless told otherwise.
struct Sim {
  Watch w;
  uint32_t now{5000};
  Input in{.link_up = true, .has_ip = true, .drive_stopped = true};
  bool rx_alive{true}, tcpip_alive{true}, task_alive{true};
  std::vector<std::pair<uint32_t, Action>> acts; // every non-NONE action

  Action tick() {
    in.now_ms = now;
    if (rx_alive)
      in.rx_frames++;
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
      n += e.second == a;
    return n;
  }
};

void healthy_does_nothing() {
  Sim s;
  s.run_ms(10 * 60 * 1000);
  CHECK(s.acts.empty());
}

void silence_probes_then_restarts_then_reboots() {
  Sim s;
  s.run_ms(5000);
  const uint32_t dead = s.now;
  s.rx_alive = false;
  s.run_ms(60000);
  // Probes from 4 s of silence, every 2 s.
  const long p1 = s.first(Action::PROBE);
  CHECK(p1 >= (long)dead + 3750 && p1 <= (long)dead + 4250);
  const long p2 = s.first(Action::PROBE, (uint32_t)p1 + 1);
  CHECK(p2 - p1 >= 2000 && p2 - p1 <= 2250);
  // One restart at 15 s, a reboot 15 s after it.
  const long r = s.first(Action::RESTART_ETH);
  CHECK(r >= (long)dead + 14750 && r <= (long)dead + 15250);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  const long b = s.first(Action::REBOOT);
  CHECK(b - r >= 15000 && b - r <= 15250);
  CHECK(s.w.cause() == Cause::RX_SILENT);
  CHECK(s.w.eth_restarts() == 1);
}

void restart_that_works_ends_the_episode() {
  Sim s;
  s.rx_alive = false;
  s.run_ms(16000);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  // The driver restart drops the lease; DHCP traffic flows again.
  s.in.has_ip = false;
  s.run_ms(2000);
  s.rx_alive = true;
  s.run_ms(1000);
  s.in.has_ip = true;
  s.run_ms(5 * 60 * 1000);
  CHECK(s.count(Action::REBOOT) == 0);
  CHECK(s.count(Action::RESTART_ETH) == 1);
  CHECK(s.w.cause() == Cause::NONE);
}

void after_restart_silence_is_judged_without_a_lease() {
  Sim s;
  s.rx_alive = false;
  s.run_ms(16000);
  s.in.has_ip = false; // the restart dropped the lease and DHCP never completes
  s.in.link_up = false;
  s.run_ms(20000);
  CHECK(s.count(Action::REBOOT) >= 1);
}

void no_lease_or_no_link_is_never_judged() {
  Sim s;
  s.rx_alive = false;
  s.in.has_ip = false;
  s.run_ms(10 * 60 * 1000);
  CHECK(s.acts.empty());
  Sim t;
  t.rx_alive = false;
  t.in.link_up = false;
  t.run_ms(10 * 60 * 1000);
  CHECK(t.acts.empty());
}

void lease_arrival_starts_the_clock_fresh() {
  Sim s;
  s.rx_alive = false;
  s.in.has_ip = false;
  s.run_ms(60000); // a long silent wait for a lease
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
  s.rx_alive = false;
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
  u.rx_alive = false;
  u.run_ms(40000);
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
  s.rx_alive = false;
  s.tcpip_alive = false;
  s.task_alive = false;
  s.run_ms(5 * 60 * 1000);
  CHECK(s.count(Action::REBOOT) == 0);
  CHECK(s.count(Action::RESTART_ETH) == 0);
  CHECK(s.count(Action::HELD_DRIVE) > 0);
  // Acts on the first tick once the drive has stopped.
  s.in.drive_stopped = true;
  CHECK(s.tick() == Action::REBOOT);
}

void probes_still_go_out_while_held() {
  // Probing is not an action on the drive: a silent link with the drive held
  // still probes before the restart is due.
  Sim s;
  s.in.drive_stopped = false;
  s.rx_alive = false;
  s.run_ms(12000);
  CHECK(s.count(Action::PROBE) >= 3);
  CHECK(s.count(Action::HELD_DRIVE) == 0);
}

void clock_wrap() {
  Sim s;
  s.now = 0xFFFFFFFFu - 20000;
  s.run_ms(40000);
  CHECK(s.acts.empty());
  s.rx_alive = false;
  const uint32_t dead = s.now;
  s.run_ms(16000);
  const long r = s.first(Action::RESTART_ETH);
  CHECK(r >= 0 && (uint32_t)r - dead >= 14750 && (uint32_t)r - dead <= 15250);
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
  silence_probes_then_restarts_then_reboots();
  restart_that_works_ends_the_episode();
  after_restart_silence_is_judged_without_a_lease();
  no_lease_or_no_link_is_never_judged();
  lease_arrival_starts_the_clock_fresh();
  streak_caps_reboots();
  tcpip_stall_reboots_at_5s();
  link_task_stall_reboots_at_20s();
  task_stalls_are_judged_without_a_lease();
  never_while_the_drive_runs();
  probes_still_go_out_while_held();
  clock_wrap();
  if (g_fail) {
    std::printf("net_watch: %d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("net_watch: all checks passed\n");
  return 0;
}
