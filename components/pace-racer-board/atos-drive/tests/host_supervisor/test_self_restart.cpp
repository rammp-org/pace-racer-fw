// Host test for the self-restart guards' decisions (self_restart.hpp,
// link_watch.hpp restart_allowed, D57): what ended the last boot, when the
// RTC watchdog is fed, when a chip restart is allowed, the RTC records, and
// the PACE?restart reply's size bound.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

#include "link_watch.hpp"
#include "self_restart.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

using selfrst::End;

namespace {

selfrst::Note note(End e, uint32_t pc = 0) {
  selfrst::Note n;
  n.end = (uint8_t)e;
  n.state = 0;
  n.up_ms = 123456;
  n.pc = pc;
  n.seal();
  return n;
}

void classify_by_reason_then_note() {
  using namespace selfrst;
  // No note: the reset reason alone.
  CHECK(classify(R_POWERON, nullptr) == End::POWER_ON);
  CHECK(classify(R_BROWNOUT, nullptr) == End::BROWNOUT);
  CHECK(classify(R_INT_WDT, nullptr) == End::INT_WDT);
  CHECK(classify(R_WDT, nullptr) == End::RTC_WDT);
  CHECK(classify(R_TASK_WDT, nullptr) == End::TWDT_OTHER);
  CHECK(classify(R_PANIC, nullptr) == End::PANIC);
  CHECK(classify(R_SW, nullptr) == End::SW_OTHER); // #41 21:36 would now say this, with a pc
  CHECK(classify(2 /*EXT*/, nullptr) == End::NONE);
  CHECK(classify(11 /*USB*/, nullptr) == End::NONE);
  // A note narrows its own class.
  for (End e : {End::NET_RX_SILENT, End::NET_NO_LEASE, End::NET_TCPIP, End::NET_LINK_TASK,
                End::OPERATOR_ETH, End::OPERATOR_USB, End::SW_OTHER}) {
    const Note n = note(e);
    CHECK(classify(R_SW, &n) == e);
  }
  {
    const Note n = note(End::TWDT_SUPERVISOR);
    CHECK(classify(R_TASK_WDT, &n) == End::TWDT_SUPERVISOR);
    const Note m = note(End::TWDT_NETWD);
    CHECK(classify(R_TASK_WDT, &m) == End::TWDT_NETWD);
  }
  {
    const Note n = note(End::NET_LINK_TASK); // netwd aborts on a stall
    CHECK(classify(R_PANIC, &n) == End::NET_LINK_TASK);
    const Note t = note(End::NET_TCPIP);
    CHECK(classify(R_PANIC, &t) == End::NET_TCPIP);
  }
  // ... but never crosses classes: a stale note cannot rename a reset.
  {
    const Note n = note(End::OPERATOR_ETH);
    CHECK(classify(R_PANIC, &n) == End::PANIC);
    CHECK(classify(R_TASK_WDT, &n) == End::TWDT_OTHER);
    CHECK(classify(R_WDT, &n) == End::RTC_WDT);
    CHECK(classify(R_POWERON, &n) == End::POWER_ON);
    const Note t = note(End::TWDT_SUPERVISOR);
    CHECK(classify(R_SW, &t) == End::SW_OTHER);
  }
  // A torn note counts as none.
  {
    Note n = note(End::NET_RX_SILENT);
    n.up_ms ^= 1;
    CHECK(!n.valid());
    CHECK(classify(R_SW, &n) == End::SW_OTHER);
  }
  CHECK(std::strcmp(end_name(End::RTC_WDT), "rtc_wdt") == 0);
  CHECK(std::strcmp(end_name(200), "?") == 0);
  for (uint8_t e = 0; e < kEndCount; e++)
    CHECK(std::strlen(end_name(e)) <= 16); // PACE?health prints at most 16
  CHECK(self_inflicted(End::RTC_WDT) && self_inflicted(End::NET_RX_SILENT));
  CHECK(!self_inflicted(End::OPERATOR_ETH) && !self_inflicted(End::POWER_ON));
}

void records_check_out() {
  selfrst::NetSnap s;
  s.rx = 5;
  s.mib_ip = 0x0104A8C0;
  s.seal();
  CHECK(s.valid());
  selfrst::NetSnap t = s;
  t.quiet_ms = 1;
  CHECK(!t.valid());
  selfrst::NetSnap z{};
  CHECK(!z.valid()); // RTC garbage after a power-on reads as invalid
  selfrst::Note n{};
  CHECK(!n.valid());
  n.seal();
  CHECK(n.valid() && n.end == 0);
}

// ---- the RTC watchdog's feeding rule ---------------------------------------------

/// The supervisor task's view, every 250 ms (kFeedEveryTicks), against a
/// 30 s RTC watchdog: when does it fire?
struct Rtc {
  selfrst::FeedInput in{};
  uint32_t last_feed{0};
  long fired_at{-1};
  void step(uint32_t now) {
    in.now_ms = now;
    if (selfrst::should_feed(in))
      last_feed = now;
    if (fired_at < 0 && now - last_feed >= 30000)
      fired_at = now;
  }
};

void feeding_follows_health() {
  using selfrst::FeedInput;
  using selfrst::should_feed;
  // Driving (restart not allowed): fed whatever else is stale.
  CHECK(should_feed(FeedInput{.now_ms = 900000,
                              .boot_done = false,
                              .boot_beat_ms = 0,
                              .netwd_on = true,
                              .netwd_beat_ms = 0,
                              .restart_ok = false}));
  // Healthy, booted, netwd ticking: fed.
  CHECK(should_feed(FeedInput{.now_ms = 900000,
                              .boot_done = true,
                              .boot_beat_ms = 0,
                              .netwd_on = true,
                              .netwd_beat_ms = 899750,
                              .restart_ok = true}));
  // netwd stale for 15 s: not fed.
  CHECK(!should_feed(FeedInput{.now_ms = 900000,
                               .boot_done = true,
                               .boot_beat_ms = 0,
                               .netwd_on = true,
                               .netwd_beat_ms = 885000,
                               .restart_ok = true}));
  // No netwd at all (ethernet never came up): the supervisor alone.
  CHECK(should_feed(FeedInput{.now_ms = 900000,
                              .boot_done = true,
                              .boot_beat_ms = 0,
                              .netwd_on = false,
                              .netwd_beat_ms = 0,
                              .restart_ok = true}));
  // Booting: app_main checked in 29 s ago, fed; 30 s ago, not.
  CHECK(should_feed(FeedInput{.now_ms = 40000,
                              .boot_done = false,
                              .boot_beat_ms = 11000,
                              .netwd_on = false,
                              .netwd_beat_ms = 0,
                              .restart_ok = true}));
  CHECK(!should_feed(FeedInput{.now_ms = 40000,
                               .boot_done = false,
                               .boot_beat_ms = 10000,
                               .netwd_on = false,
                               .netwd_beat_ms = 0,
                               .restart_ok = true}));
}

void rtc_timelines() {
  // A boot that hangs in app_main at 4 s (the supervisor runs from 3 s on):
  // the supervisor stops feeding 30 s after the last check-in, the RTC
  // watchdog fires 30 s after that.
  {
    Rtc r;
    r.in.restart_ok = true;
    r.in.boot_beat_ms = 4000;
    for (uint32_t t = 4000; t < 120000; t += 250)
      r.step(t);
    CHECK(r.fired_at >= 4000 + 30000 + 30000 - 250 && r.fired_at <= 4000 + 60000 + 250);
    std::printf("  boot hang at 4 s: RTC watchdog at %.1f s\n", r.fired_at / 1000.0);
  }
  // netwd stuck at 100 s on a DISARMED wheel: the task watchdog panics at
  // 110 s; were that to fail, the RTC watchdog at 145 s.
  {
    Rtc r;
    r.in = {.boot_done = true, .netwd_on = true, .restart_ok = true};
    for (uint32_t t = 10000; t < 300000; t += 250) {
      if (t < 100000)
        r.in.netwd_beat_ms = t;
      r.step(t);
    }
    CHECK(r.fired_at >= 144250 && r.fired_at <= 145250);
    std::printf(
        "  netwd stuck at 100 s, DISARMED: RTC watchdog at %.1f s (task watchdog at 110 s)\n",
        r.fired_at / 1000.0);
  }
  // netwd stuck while driving for 20 minutes: never, then from the stop on.
  {
    Rtc r;
    r.in = {.boot_done = true, .netwd_on = true, .restart_ok = false};
    for (uint32_t t = 10000; t < 1210000; t += 250)
      r.step(t);
    CHECK(r.fired_at < 0);
    r.in.restart_ok = true; // stopped, DISARMED
    for (uint32_t t = 1210000; t < 1300000; t += 250)
      r.step(t);
    CHECK(r.fired_at >= 1210000 + 30000 - 250 && r.fired_at <= 1210000 + 30250);
  }
  // A stopped scheduler: nobody calls step() at all; the RTC watchdog fires
  // 30 s after the last feed (here simply: last_feed stays).
}

// ---- when a chip restart is allowed ---------------------------------------------

void restart_gate() {
  using linkwatch::restart_allowed;
  using rammp::BoardState;
  CHECK(restart_allowed(BoardState::DISARMED, false, 0.0f));
  CHECK(restart_allowed(BoardState::FAULT, false, 0.0f));
  CHECK(!restart_allowed(BoardState::HOLDING, false, 0.0f)); // the soft hold: never
  CHECK(!restart_allowed(BoardState::ARMED, false, 0.0f));
  CHECK(!restart_allowed(BoardState::SAFE_STOPPING, false, 0.0f));
  CHECK(!restart_allowed(BoardState::DISARMED, true, 0.0f)); // console drive on the bench
  // Rolling (someone pushing a DISARMED chair): not until it stands.
  CHECK(!restart_allowed(BoardState::DISARMED, false, 0.6f));
  CHECK(!restart_allowed(BoardState::DISARMED, false, -0.6f));
  CHECK(restart_allowed(BoardState::DISARMED, false, 0.4f));
  CHECK(!restart_allowed(BoardState::DISARMED, false, std::nanf("")));
  // drive_stopped (the driver restart's gate) is looser: HOLDING passes.
  CHECK(linkwatch::drive_stopped(BoardState::HOLDING, false));
}

// ---- PACE?restart ------------------------------------------------------------------

int depth_ok(const std::string &s) {
  int d = 0;
  bool in_str = false;
  for (char c : s) {
    if (c == '"')
      in_str = !in_str;
    else if (!in_str && (c == '{' || c == '['))
      d++;
    else if (!in_str && (c == '}' || c == ']'))
      if (--d < 0)
        return -1;
  }
  return in_str ? -1 : d;
}

void restart_reply_size() {
  const uint32_t big = std::numeric_limits<uint32_t>::max();
  selfrst::Report r;
  r.id.version = "v0.1.0-4294967295-g0123456789ab-dirty";
  r.id.axis_name = "front_caster_right_x";
  r.id.axis = 255;
  std::memset(r.id.mac, 0xff, sizeof(r.id.mac));
  r.id.uptime_s = big;
  r.end = (uint8_t)End::TWDT_SUPERVISOR;
  r.reason = "TASK_WDT_LONGER";
  r.have_note = true;
  r.note.end = (uint8_t)End::TWDT_SUPERVISOR;
  r.note.state = 2; // SAFE_STOPPING, the longest name
  r.note.who = 255;
  r.note.up_ms = big;
  r.note.pc = big;
  r.have_snap = true;
  r.snap.up_ms = r.snap.rx = r.snap.rx_uni = r.snap.tx = r.snap.tx_err = r.snap.cmd = big;
  r.snap.quiet_ms = big;
  r.snap.mib_ip = big;
  r.snap.mib_heard_ms = 0x7FFFFFFF;
  r.snap.probes = r.snap.eth_restarts = 0xFFFF;
  r.snap.link = r.snap.lease = r.snap.cause = r.snap.peer = 255;
  r.twdt_supervisor = r.twdt_netwd = r.rtc_armed = r.restart_ok = true;
  r.rtc_feeds = r.rtc_withheld = r.netwd_holds = big;
  const std::string s = selfrst::restart_json(r);
  std::printf("  PACE?restart worst case %zu of %zu B\n", s.size(), health::kMaxReplyBytes);
  CHECK(s.size() <= health::kMaxReplyBytes);
  CHECK(depth_ok(s) == 0);
  for (const char *key : {"\"reply\":\"restart\"", "\"end\":\"twdt_supervisor\"", "\"note\":{",
                          "\"pc\":\"0xffffffff\"", "\"net\":{", "\"mib\":\"255.255.",
                          "\"cause\":255}", "\"guard\":{", "\"netwd_holds\":4294967295}}"})
    CHECK(s.find(key) != std::string::npos);
  // After a power-on: no note, no snapshot; "never heard" is -1.
  selfrst::Report z;
  z.end = (uint8_t)End::POWER_ON;
  z.reason = "POWERON";
  const std::string zs = selfrst::restart_json(z);
  CHECK(depth_ok(zs) == 0);
  CHECK(zs.find("\"note\"") == std::string::npos && zs.find("\"net\"") == std::string::npos);
  CHECK(zs.find("\"end\":\"power_on\"") != std::string::npos);
  selfrst::Report n = z;
  n.have_snap = true;
  n.snap.mib_heard_ms = 0xFFFFFFFFu;
  n.snap.mib_ip = 0x0104A8C0; // 192.168.4.1 as on the wire (little-endian host)
  const std::string ns = selfrst::restart_json(n);
  CHECK(ns.find("\"mib_heard_ms\":-1") != std::string::npos);
  CHECK(ns.find("\"mib\":\"192.168.4.1\"") != std::string::npos);
}

} // namespace

int main() {
  classify_by_reason_then_note();
  records_check_out();
  feeding_follows_health();
  rtc_timelines();
  restart_gate();
  restart_reply_size();
  if (g_fail) {
    std::printf("self_restart: %d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("self_restart: all checks passed\n");
  return 0;
}
