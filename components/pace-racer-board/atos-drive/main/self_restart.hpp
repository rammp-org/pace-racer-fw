#pragma once

// Why a wheel restarted itself, and the last line that restarts it (D57).
//
// On 2026-12-03 drive_right went dark while driving and stayed dark until the
// chair was power cycled; on 2026-12-07 drive_left did the same for over an
// hour. On 2026-12-03 21:36 drive_left went silent for 34 s and then restarted
// with reset reason SW and nothing on the board saying who called
// esp_restart(). Three things here answer that:
//
//  - Note: whoever restarts the chip (the network watchdog, the task
//    watchdog's interrupt, the panic handler, the operator's RESET, or any
//    other esp_restart() caller, caught by a link-time wrap with its return
//    address) writes one record to RTC memory first. RTC memory survives
//    every reset but a power-on or a brownout.
//  - NetSnap: the network watchdog copies what it sees (link, lease, frame
//    counters, how long nothing has been addressed to this wheel) to RTC
//    memory on every tick, so whatever ends the boot, the next one knows what
//    the network looked like and when the watchdog last ran.
//  - classify(): the next boot folds the reset reason and the note into one
//    End, reported by PACE?restart and PACE?health, and written into the
//    ended boot's flight-recorder record (boot_record.hpp), which survives a
//    power cycle.
//
// The last line itself is the chip's RTC watchdog (last_line.hpp): armed from
// the bootloader through boot, then fed by the supervisor task only while
// should_feed() says the wheel is healthy.
//
// Pure: no ESP-IDF. Host-tested in tests/host_supervisor/test_self_restart.cpp.

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <string>

#include "health.hpp"

namespace selfrst {

/// What ended a boot, as the next boot sees it.
enum class End : uint8_t {
  NONE = 0,            ///< nothing known (an external or USB reset, or no record)
  NET_RX_SILENT = 1,   ///< netwd: nothing addressed to this wheel despite probes
  NET_NO_LEASE = 2,    ///< netwd: link up, the DHCP server heard, no lease
  NET_TCPIP = 3,       ///< netwd: lwIP's tcpip thread stopped running callbacks
  NET_LINK_TASK = 4,   ///< netwd: the AtosLink task stopped ticking
  TWDT_SUPERVISOR = 5, ///< task watchdog: the supervisor task stopped
  TWDT_NETWD = 6,      ///< task watchdog: netwd stopped while a restart was allowed
  TWDT_OTHER = 7,      ///< task watchdog: an idle task starved (a task spinning)
  RTC_WDT = 8,         ///< the RTC watchdog: nobody fed it (boot hang, scheduler stopped)
  INT_WDT = 9,         ///< interrupt watchdog
  PANIC = 10,          ///< any other panic (the core dump says which)
  BROWNOUT = 11,       ///< supply dip
  OPERATOR_ETH = 12,   ///< RESET over tcp :5555 (eth_link.py reset, OTA)
  OPERATOR_USB = 13,   ///< RESET over USB
  SW_OTHER = 14,       ///< esp_restart() from a caller not listed here: see pc
  POWER_ON = 15,       ///< power cycle: RTC memory is gone, nothing more is known
};
inline constexpr uint8_t kEndCount = 16;

inline const char *end_name(uint8_t e) {
  static const char *const kNames[kEndCount] = {
      "none",          "net_rx_silent",   "net_no_lease", "net_tcpip",
      "net_link_task", "twdt_supervisor", "twdt_netwd",   "twdt_other",
      "rtc_wdt",       "int_wdt",         "panic",        "brownout",
      "operator_eth",  "operator_usb",    "sw_other",     "power_on"};
  return e < kEndCount ? kNames[e] : "?";
}
inline const char *end_name(End e) { return end_name((uint8_t)e); }

/// Task-watchdog culprits, as the timeout interrupt saw them (Note::who).
enum Who : uint8_t { WHO_SUPERVISOR = 1, WHO_NETWD = 2 };

/// Written just before a restart, read by the next boot. 20 B of RTC memory.
struct Note {
  uint32_t magic{0};
  uint8_t end{0};      ///< End
  uint8_t state{0xFF}; ///< rammp::BoardState at the time, 0xFF = unknown
  uint8_t who{0};      ///< Who bits (task watchdog only)
  uint8_t pad{0};
  uint32_t up_ms{0}; ///< uptime at the note
  uint32_t pc{0};    ///< esp_restart()'s caller, 0 = not known
  uint32_t check{0};

  static constexpr uint32_t kMagic = 0x52535431; // "RST1"
  uint32_t sum() const {
    return ((magic * 16777619u) ^ ((uint32_t)end | (uint32_t)state << 8 | (uint32_t)who << 16) ^
            (up_ms * 2654435761u) ^ (pc * 40503u)) +
           0x5bd1e995u;
  }
  bool valid() const { return magic == kMagic && check == sum(); }
  void seal() {
    magic = kMagic;
    check = sum();
  }
};
static_assert(sizeof(Note) == 20);

/// The network as netwd last saw it (one tick, 250 ms). 52 B of RTC memory.
struct NetSnap {
  uint32_t magic{0};
  uint32_t up_ms{0};  ///< when netwd last ran
  uint32_t rx{0};     ///< every frame from the W5500 driver, since boot
  uint32_t rx_uni{0}; ///< of those, addressed to this wheel's MAC
  uint32_t tx{0}, tx_err{0};
  uint32_t cmd{0};          ///< MotorCommands received
  uint32_t quiet_ms{0};     ///< since the last frame addressed to this wheel or MotorCommand
  uint32_t mib_ip{0};       ///< the DHCP server's address as on the wire; kept while no lease
  uint32_t mib_heard_ms{0}; ///< since a frame from it (0xFFFFFFFF = never)
  uint16_t probes{0}, eth_restarts{0};
  uint8_t link{0}, lease{0}, cause{0}; ///< cause: netwatch::Cause
  uint8_t peer{0};                     ///< another host known to answer a probe
  uint32_t check{0};

  static constexpr uint32_t kMagic = 0x4E534E31; // "NSN1"
  uint32_t sum() const {
    const auto *w = reinterpret_cast<const uint32_t *>(this);
    uint32_t s = 0x811C9DC5u;
    for (size_t i = 0; i < offsetof(NetSnap, check) / 4; i++)
      s = (s ^ w[i]) * 16777619u;
    return s;
  }
  bool valid() const { return magic == kMagic && check == sum(); }
  void seal() {
    magic = kMagic;
    check = sum();
  }
};
static_assert(sizeof(NetSnap) == 52);

/// esp_reset_reason_t by value (esp_system.h, IDF 5/6), the ones used here.
enum Reason : uint8_t {
  R_POWERON = 1,
  R_SW = 3,
  R_PANIC = 4,
  R_INT_WDT = 5,
  R_TASK_WDT = 6,
  R_WDT = 7,
  R_BROWNOUT = 9,
};

/// What ended the last boot, from this boot's reset reason and the note the
/// last one left (nullptr if none checked out). The reset reason decides the
/// class; the note only ever narrows it, so a stale note cannot invent one.
inline End classify(uint8_t reason, const Note *note) {
  const uint8_t e = note && note->valid() ? note->end : 0;
  switch (reason) {
  case R_POWERON:
    return End::POWER_ON;
  case R_BROWNOUT:
    return End::BROWNOUT;
  case R_INT_WDT:
    return End::INT_WDT;
  case R_WDT:
    // ESP_RST_WDT on the S3: the RTC watchdog, or a timer-group watchdog's
    // CPU reset stage, which nothing here configures.
    return End::RTC_WDT;
  case R_TASK_WDT:
    if (e == (uint8_t)End::TWDT_SUPERVISOR || e == (uint8_t)End::TWDT_NETWD)
      return (End)e;
    return End::TWDT_OTHER;
  case R_PANIC:
    // netwd aborts on a stalled task so that the core dump holds its stack.
    if (e == (uint8_t)End::NET_TCPIP || e == (uint8_t)End::NET_LINK_TASK)
      return (End)e;
    return End::PANIC;
  case R_SW:
    switch ((End)e) {
    case End::NET_RX_SILENT:
    case End::NET_NO_LEASE:
    case End::NET_TCPIP:
    case End::NET_LINK_TASK:
    case End::OPERATOR_ETH:
    case End::OPERATOR_USB:
    case End::SW_OTHER:
      return (End)e;
    default:
      return End::SW_OTHER; // the wrap writes a note on every esp_restart(); none: unknown
    }
  default:
    return End::NONE;
  }
}

/// A restart this end describes was decided by this firmware (not a power
/// cycle, an operator, or an external reset).
inline bool self_inflicted(End e) {
  switch (e) {
  case End::NET_RX_SILENT:
  case End::NET_NO_LEASE:
  case End::NET_TCPIP:
  case End::NET_LINK_TASK:
  case End::TWDT_SUPERVISOR:
  case End::TWDT_NETWD:
  case End::TWDT_OTHER:
  case End::RTC_WDT:
  case End::INT_WDT:
  case End::PANIC:
    return true;
  default:
    return false;
  }
}

// ---- the RTC watchdog's feeding rule ------------------------------------------

struct FeedPolicy {
  /// During boot, app_main checks in at each stage (boot_beat); longer than
  /// this between two and the boot is stuck. The slowest step measured is the
  /// zero-current calibration, well under a second; the DRV retry loop
  /// (no motor power) checks in every 2 s.
  uint32_t boot_gap_ms{30000};
  /// netwd ticks every 250 ms. Longer than the task watchdog's 10 s, so the
  /// task watchdog, which writes a core dump, acts first.
  uint32_t netwd_gap_ms{15000};
};

struct FeedInput {
  uint32_t now_ms{0};
  bool boot_done{false};     ///< app_main reached its console loop
  uint32_t boot_beat_ms{0};  ///< app_main's last check-in
  bool netwd_on{false};      ///< the network watchdog was started
  uint32_t netwd_beat_ms{0}; ///< its last tick
  bool restart_ok{false};    ///< linkwatch::restart_allowed, fresh from the supervisor
};

/// Feed the RTC watchdog now? Called from the supervisor task, so a stopped
/// scheduler or a dead supervisor never feeds it. While a restart is not
/// allowed (the wheel is under command or holding) it is always fed: the RTC
/// watchdog must never reset a wheel the supervisor is driving.
inline bool should_feed(const FeedInput &in, const FeedPolicy &p = {}) {
  if (!in.restart_ok)
    return true;
  if (!in.boot_done && in.now_ms - in.boot_beat_ms >= p.boot_gap_ms)
    return false;
  if (in.netwd_on && in.now_ms - in.netwd_beat_ms >= p.netwd_gap_ms)
    return false;
  return true;
}

// ---- PACE?restart ---------------------------------------------------------------

/// The last boot's end, as this boot found it, and the guards as they stand.
struct Report {
  health::Identity id;
  uint8_t end{0};         ///< End
  const char *reason{""}; ///< this boot's reset reason
  bool have_note{false};
  Note note{};
  bool have_snap{false};
  NetSnap snap{};
  // The guards now.
  bool twdt_supervisor{false}, twdt_netwd{false}, rtc_armed{false}, restart_ok{false};
  uint32_t rtc_feeds{0};    ///< RTC watchdog feeds this boot
  uint32_t rtc_withheld{0}; ///< supervisor ticks that did not feed it (unhealthy)
  uint32_t netwd_holds{0};  ///< netwd's task-watchdog entry fed by the supervisor (driving)
};

inline const char *state_name(uint8_t s) {
  static const char *const kNames[] = {"DISARMED", "ARMED", "SAFE_STOPPING", "HOLDING", "FAULT"};
  return s < 5 ? kNames[s] : "?";
}

inline std::string restart_json(const Report &r) {
  std::string s;
  s.reserve(900);
  health::append_identity(s, "restart", r.id);
  health::appendf(s, ",\"end\":\"%s\",\"reason\":\"%.12s\"", end_name(r.end), r.reason);
  if (r.have_note)
    health::appendf(s,
                    ",\"note\":{\"end\":\"%s\",\"up_s\":%" PRIu32 ",\"state\":\"%s\",\"who\":%u,"
                    "\"pc\":\"0x%08" PRIx32 "\"}",
                    end_name(r.note.end), r.note.up_ms / 1000, state_name(r.note.state),
                    (unsigned)r.note.who, r.note.pc);
  if (r.have_snap) {
    const NetSnap &n = r.snap;
    health::appendf(s,
                    ",\"net\":{\"up_s\":%" PRIu32 ",\"link\":%u,\"lease\":%u,\"rx\":%" PRIu32
                    ",\"rx_uni\":%" PRIu32 ",\"tx\":%" PRIu32 ",\"tx_err\":%" PRIu32,
                    n.up_ms / 1000, n.link, n.lease, n.rx, n.rx_uni, n.tx, n.tx_err);
    health::appendf(s,
                    ",\"cmd\":%" PRIu32 ",\"quiet_ms\":%" PRIu32 ",\"mib\":\"%u.%u.%u.%u\","
                    "\"mib_heard_ms\":%" PRId32 ",\"peer\":%u,\"probes\":%u,\"eth_restarts\":%u,"
                    "\"cause\":%u}",
                    n.cmd, n.quiet_ms, (unsigned)(n.mib_ip & 0xFF),
                    (unsigned)(n.mib_ip >> 8 & 0xFF), (unsigned)(n.mib_ip >> 16 & 0xFF),
                    (unsigned)(n.mib_ip >> 24),
                    n.mib_heard_ms == 0xFFFFFFFFu ? (int32_t)-1 : (int32_t)n.mib_heard_ms, n.peer,
                    n.probes, n.eth_restarts, n.cause);
  }
  health::appendf(s,
                  ",\"guard\":{\"twdt_supervisor\":%d,\"twdt_netwd\":%d,\"rtc_wdt\":%d,"
                  "\"restart_ok\":%d,\"rtc_feeds\":%" PRIu32 ",\"rtc_withheld\":%" PRIu32
                  ",\"netwd_holds\":%" PRIu32 "}}",
                  r.twdt_supervisor ? 1 : 0, r.twdt_netwd ? 1 : 0, r.rtc_armed ? 1 : 0,
                  r.restart_ok ? 1 : 0, r.rtc_feeds, r.rtc_withheld, r.netwd_holds);
  return s;
}

} // namespace selfrst
