// Host test for the PACE?health / PACE?net / PACE?stacks replies (health.hpp):
// each is one well-formed JSON object and stays inside one Ethernet frame with
// every counter at its largest value, because a longer UDP reply would be
// fragmented by the board and cut short by the host tools' 2048 B read.

#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

#include "health.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

// Enough of a JSON check for these replies: balanced braces outside strings,
// closed strings, no control characters, one object from first byte to last.
static bool well_formed(const std::string &s) {
  int depth = 0;
  bool in_string = false;
  for (size_t i = 0; i < s.size(); i++) {
    const char c = s[i];
    if ((unsigned char)c < 0x20)
      return false;
    if (in_string) {
      if (c == '\\')
        return false; // nothing here needs an escape; one would mean a bad name
      if (c == '"')
        in_string = false;
      continue;
    }
    if (c == '"')
      in_string = true;
    else if (c == '{')
      depth++;
    else if (c == '}') {
      if (--depth < 0)
        return false;
      if (depth == 0 && i + 1 != s.size())
        return false;
    }
  }
  return depth == 0 && !in_string && !s.empty() && s.front() == '{' && s.back() == '}';
}

static bool has(const std::string &s, const char *needle) {
  return s.find(needle) != std::string::npos;
}

static health::Identity worst_identity() {
  health::Identity id;
  id.version = "v0.1.0-4294967295-g0123456789ab-dirty"; // cut to 32 characters
  id.axis_name = "front_caster_right_x";                // 20, the longest allowed
  id.axis = 255;
  std::memset(id.mac, 0xff, sizeof(id.mac));
  id.uptime_s = std::numeric_limits<uint32_t>::max();
  return id;
}

static health::W5500Regs worst_regs() {
  health::W5500Regs r;
  std::memset(&r, 0xff, sizeof(r));
  r.when = health::kAtRestart; // the longest name
  return r;
}

static void test_health() {
  const uint32_t big = std::numeric_limits<uint32_t>::max();
  health::Health h;
  h.id = worst_identity();
  h.heap_free = h.heap_min = h.heap_largest = h.heap_largest_age_s = big;
  h.reset_reason = "TASK_WDT_LONGER";
  h.boots = h.resets_sw = h.resets_panic = h.resets_wdt = h.resets_brownout = big;
  h.last_end = "twdt_supervisor_and_more"; // cut to 16
  h.state = h.mode = h.fault = -2147483647 - 1;
  h.cmd_age_ms = h.tick_gap_max_ms = big;
  h.sampler_enabled = true;
  h.samples = h.late = h.isr_max_us = h.foc_runs = h.foc_notifications = big;
  h.foc_compute_max_us = h.foc_period_max_us = big;
  h.cmd_received = h.cmd_streams = h.gap_max_ms = h.gap_recent_ms = h.gaps_half = big;
  h.gaps_watchdog = h.age_max_armed_ms = h.seq_lost = h.seq_reorder = h.watchdog_trips = big;
  h.watchdog_ms = big;
  h.soft_timeouts = h.soft_recoveries = h.hard_faults = h.soft_max_ms = big;
  h.soft_now = true;
  h.csv_quiet = true;
  h.uart_dropped = h.log_dropped = h.log_peak = big;
  h.rec_on = true;
  h.rec_seq = h.rec_since_power_on = h.rec_incomplete = h.rec_last_incomplete_seq = big;
  h.rec_last_incomplete = "first_cmd_longer_than_any";
  h.stuck_n = h.stuck_brk = h.stuck_trip = h.stuck_clr = h.stuck_latch = big;
  const std::string s = health::health_json(h);
  std::printf("  health worst case %zu B\n", s.size());
  CHECK(well_formed(s));
  CHECK(s.size() <= health::kMaxReplyBytes);
  for (const char *key :
       {"\"reply\":\"health\"", "\"heap\":{", "\"boot\":{", "\"drive\":{", "\"sampler\":{",
        "\"cmd\":{", "\"largest_age_s\":", "\"late\":", "\"foc_period_max_us\":", "\"gap_max_ms\":",
        "\"seq_lost\":", "\"wd_trips\":", "\"console\":{",
        "\"uart_dropped\":", "\"log_dropped\":", "\"log_peak\":"})
    CHECK(has(s, key));
  // What ended the last boot (D57), cut to 16.
  CHECK(has(s, "\"brownout\":4294967295,\"end\":\"twdt_supervisor_\"}"));
  // The flight recorder's summary (boot_record.hpp), its stage name cut to 10.
  CHECK(has(s, "\"rec\":{\"on\":1,"));
  CHECK(has(s, "\"last_incomplete\":\"first_cmd_\""));
  // The stuck-wheel counters (D58), saturating at 65535 to keep the bound.
  CHECK(has(s, "\"stuck\":{\"n\":65535,\"brk\":65535,\"trip\":65535,\"clr\":65535,"
               "\"latch\":65535}"));
  // The soft command timeout's counters (D55), inside "cmd".
  for (const char *key :
       {"\"soft\":", "\"recovered\":", "\"hard\":", "\"soft_max_ms\":", "\"soft_now\":1}"})
    CHECK(has(s, key));

  // A fresh board: small numbers, same shape.
  const std::string z = health::health_json(health::Health{});
  CHECK(well_formed(z));
  CHECK(has(z, "\"wd_trips\":0"));
  CHECK(has(z, "\"brownout\":0,\"end\":\"none\"}"));
  CHECK(has(z, "\"rec\":{\"on\":0,\"seq\":0,\"since_power_on\":0,\"incomplete\":0,"
               "\"last_incomplete\":\"none\",\"last_incomplete_seq\":0}"));
  CHECK(has(z, "\"soft\":0,\"recovered\":0,\"hard\":0,\"soft_max_ms\":0,\"soft_now\":0}"));
  CHECK(has(z, "\"console\":{\"csv_quiet\":0,\"uart_waits\":1,\"uart_dropped\":0,"
               "\"log_dropped\":0,\"log_peak\":0}}"));
}

static void test_net() {
  const uint32_t big = std::numeric_limits<uint32_t>::max();
  health::Net n;
  n.id = worst_identity();
  n.link = n.lease = true;
  n.rx = n.rx_unicast = n.tx = n.tx_errors = n.silent_ms = n.probes = n.eth_restarts = big;
  n.rx_shed = big;
  n.streak = big;
  n.cause = "link_task_stalled_xx";
  n.w5500 = worst_regs();
  n.w5500_age_s = big;
  n.have_last_reset = true;
  n.last_reset_w5500 = worst_regs();
  n.rtps_up = true;
  n.restarts = n.rebuilds = n.rx_cmd = n.rx_tune = n.tx_ok = n.tx_fail = n.overrun = big;
  n.cmd_matched = n.state_matched = n.unexpected_sn = n.history_drops = big;
  n.participants = n.participants_max = n.cmd_writers = n.tune_writers = -2147483647 - 1;
  n.state_readers = n.proxies_max = -2147483647 - 1;
  const std::string s = health::net_json(n);
  std::printf("  net worst case %zu B\n", s.size());
  CHECK(well_formed(s));
  CHECK(s.size() <= health::kMaxReplyBytes);
  for (const char *key : {"\"reply\":\"net\"", "\"rx_uni\":", "\"rx_shed\":", "\"tx_err\":", "\"w5500\":{",
                          "\"last_net_reset_w5500\":{", "\"shar\":\"ffffffffffff\"", "\"rtps\":{",
                          "\"participants\":", "\"cmd_writers\":", "\"unexpected_sn\":"})
    CHECK(has(s, key));

  // The registers print as the driver leaves a healthy chip.
  health::W5500Regs ok;
  ok.when = health::kAtStart;
  ok.versionr = 0x04;
  ok.s0_sr = 0x42;
  ok.s0_rxbuf_kb = ok.s0_txbuf_kb = 16;
  ok.s0_tx_fsr = 16384;
  std::string w;
  health::append_w5500(w, ok);
  CHECK(well_formed(w));
  CHECK(has(w, "\"when\":\"start\"") && has(w, "\"ver\":\"04\"") && has(w, "\"s0_sr\":\"42\""));
  CHECK(has(w, "\"rxbuf_kb\":16") && has(w, "\"tx_fsr\":16384"));

  health::Net down;
  const std::string d = health::net_json(down);
  CHECK(well_formed(d));
  CHECK(!has(d, "last_net_reset_w5500") && has(d, "\"participants\":-1"));
}

static void test_stacks() {
  health::Stack st[health::kMaxStacks + 4];
  for (auto &e : st) {
    e.name = "a_task_name_that_is_too_long"; // cut to FreeRTOS's 15
    e.unused = -2147483647 - 1;
  }
  const std::string s =
      health::stacks_json(worst_identity(), st, health::kMaxStacks + 4, -2147483647 - 1);
  std::printf("  stacks worst case %zu B\n", s.size());
  CHECK(well_formed(s));
  CHECK(s.size() <= health::kMaxReplyBytes);
  CHECK(has(s, "\"a_task_name_tha\":"));

  const health::Stack two[] = {{"main", 7000}, {"rtps_protocol", -1}};
  const std::string t = health::stacks_json(health::Identity{}, two, 2, 3);
  CHECK(well_formed(t));
  CHECK(has(t, "\"age_s\":3,\"stack_unused\":{\"main\":7000,\"rtps_protocol\":-1}}"));

  // The list the application fills: every task it can hold, each with the
  // longest name FreeRTOS keeps and the longest number, then one task more.
  // The reply is the largest there can be and still one frame.
  health::StackList list;
  static const char *const kNames[] = {"fifteen_chars_0", "fifteen_chars_1", "fifteen_chars_2",
                                       "fifteen_chars_3"};
  size_t added = 0;
  for (size_t i = 0; i < health::kMaxStacks + 8; i++)
    added += list.add(kNames[i % 4], -2147483647 - 1) ? 1 : 0;
  CHECK(added == health::kMaxStacks);
  CHECK(list.count == health::kMaxStacks);
  CHECK(!list.add("one_too_many", 1));
  CHECK(list.count == health::kMaxStacks);
  const std::string full =
      health::stacks_json(worst_identity(), list.items, list.count, -2147483647 - 1);
  std::printf("  stacks, %zu tasks (the most a reply holds): %zu of %zu B\n", list.count,
              full.size(), health::kMaxReplyBytes);
  CHECK(well_formed(full));
  CHECK(full.size() <= health::kMaxReplyBytes);
  size_t entries = 0;
  for (size_t at = full.find("\"fifteen_chars_"); at != std::string::npos;
       at = full.find("\"fifteen_chars_", at + 1))
    entries++;
  CHECK(entries == health::kMaxStacks);
  CHECK(!has(full, "one_too_many"));
  // The same size whatever the count claims: the builder stops at kMaxStacks.
  CHECK(health::stacks_json(worst_identity(), st, 1000, -2147483647 - 1).size() == s.size());
}

int main() {
  test_health();
  test_net();
  test_stacks();
  std::printf("%s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
