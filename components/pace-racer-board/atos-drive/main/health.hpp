#pragma once

// What a soak logger reads from a wheel without opening a TCP session: three
// more questions on the UDP discovery port (:5556, eth_link.hpp), each answered
// with one JSON line by unicast, like "PACE?" itself.
//
//   PACE?         who this board is (unchanged; every older tool sends this)
//   PACE?health   heap, resets since power-on, drive state, sampler and FOC-task
//                 timing, MotorCommand stream statistics
//   PACE?net      network watchdog counters, the last W5500 register snapshot,
//                 RTPS counters and table occupancy
//   PACE?stacks   bytes of each task's stack never used, and how old that
//                 reading is
//   PACE?restart  what ended the last boot and the network as it was then,
//                 and the watchdogs as they stand (self_restart.hpp, D57)
//   PACE?stuck    the stuck-wheel settings, counters, and the last breakaway
//                 and stall trip (stuck_wheel.hpp, D58); the drive ceiling and
//                 the estimated supply power peaks, since boot and since the
//                 last read (D59)
//
// A firmware older than this answers all four with the "PACE?" reply (it
// matches on the first five bytes), so a logger can tell by the keys.
//
// Read-only: nothing here changes what the board does. Each reply fits one
// Ethernet frame (kMaxReplyBytes; lwIP here does not reassemble, and the host
// tools read 2048 B), which is why the questions are split.
//
// Pure: structs in, text out, no ESP-IDF. The app fills the structs
// (atos_drive.cpp); host-tested in tests/host_supervisor/test_health.cpp,
// which checks the size bound with every counter at its maximum.

#include <algorithm>
#include <cinttypes>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>

namespace health {

/// Largest reply the discovery responder sends: one frame's UDP payload is
/// 1472 B; the rest is margin.
inline constexpr size_t kMaxReplyBytes = 1400;

/// The W5500 registers that tell a chip that lost its configuration (ESD,
/// a dip on 3V3) from one that is merely not hearing anything. Plain bytes:
/// it also lives in the network watchdog's RTC breadcrumb.
///
/// Healthy, as the driver sets it up: ver 04, simr 01, shar = the ethernet
/// MAC, s0_mr 84 or a4 (MACRAW with the MAC filter), s0_sr 42 (SOCK_MACRAW),
/// rxbuf/txbuf 16 KB, phycfgr with bit 0 (link) set. After a chip reset:
/// shar all zero, s0_mr 00, s0_sr 00, buffers 2 KB, simr 00.
struct W5500Regs {
  uint8_t mr{0};       ///< common MR
  uint8_t phycfgr{0};  ///< PHYCFGR: bit 0 link, 1 speed, 2 duplex
  uint8_t versionr{0}; ///< VERSIONR, 0x04
  uint8_t simr{0};     ///< socket interrupt mask
  uint8_t shar[6]{};   ///< source hardware address
  uint8_t s0_mr{0};    ///< socket 0 mode
  uint8_t s0_sr{0};    ///< socket 0 status (datasheet offset 0x0003)
  uint8_t s0_ir{0};    ///< socket 0 interrupt flags, not cleared by reading
  uint8_t s0_imr{0};   ///< socket 0 interrupt mask
  uint8_t s0_rxbuf_kb{0};
  uint8_t s0_txbuf_kb{0};
  uint16_t s0_rx_rsr{0};  ///< bytes waiting in the receive buffer
  uint16_t s0_tx_fsr{0};  ///< bytes free in the transmit buffer
  uint8_t read_errors{0}; ///< register reads that failed (SPI)
  uint8_t when{0};        ///< W5500When; 0 = never taken
  uint16_t reserved{0};
};
static_assert(sizeof(W5500Regs) == 24);

enum W5500When : uint8_t { kNever = 0, kAtStart = 1, kAtProbe = 2, kAtRestart = 3, kAtReboot = 4 };

inline const char *w5500_when_name(uint8_t w) {
  switch (w) {
  case kAtStart:
    return "start";
  case kAtProbe:
    return "probe";
  case kAtRestart:
    return "restart";
  case kAtReboot:
    return "reboot";
  }
  return "never";
}

/// printf onto a std::string, one bounded piece at a time.
inline void appendf(std::string &out, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
inline void appendf(std::string &out, const char *fmt, ...) {
  char buf[192];
  va_list ap;
  va_start(ap, fmt);
  const int n = std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0)
    out.append(buf, std::min<size_t>((size_t)n, sizeof(buf) - 1));
}

/// {"when":"probe","mr":"00",...}: register bytes as hex, sizes as numbers.
inline void append_w5500(std::string &out, const W5500Regs &r) {
  appendf(
      out,
      "{\"when\":\"%s\",\"mr\":\"%02x\",\"phycfgr\":\"%02x\",\"ver\":\"%02x\",\"simr\":\"%02x\","
      "\"shar\":\"%02x%02x%02x%02x%02x%02x\",",
      w5500_when_name(r.when), r.mr, r.phycfgr, r.versionr, r.simr, r.shar[0], r.shar[1], r.shar[2],
      r.shar[3], r.shar[4], r.shar[5]);
  appendf(out,
          "\"s0_mr\":\"%02x\",\"s0_sr\":\"%02x\",\"s0_ir\":\"%02x\",\"s0_imr\":\"%02x\","
          "\"rxbuf_kb\":%u,\"txbuf_kb\":%u,\"rx_rsr\":%u,\"tx_fsr\":%u,\"errs\":%u}",
          r.s0_mr, r.s0_sr, r.s0_ir, r.s0_imr, r.s0_rxbuf_kb, r.s0_txbuf_kb, r.s0_rx_rsr,
          r.s0_tx_fsr, r.read_errors);
}

/// Who is answering: the start of every reply, so a line stands on its own.
struct Identity {
  const char *version{""};   ///< app description version (git describe)
  const char *axis_name{""}; ///< drive_left, ...
  int axis{255};
  uint8_t mac[6]{}; ///< base (eFuse) MAC, as in the PACE? reply
  uint32_t uptime_s{0};
};

inline void append_identity(std::string &out, const char *kind, const Identity &id) {
  appendf(out,
          "{\"reply\":\"%s\",\"version\":\"%.32s\",\"axis\":%d,\"axis_name\":\"%.20s\","
          "\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"uptime_s\":%" PRIu32,
          kind, id.version, id.axis, id.axis_name, id.mac[0], id.mac[1], id.mac[2], id.mac[3],
          id.mac[4], id.mac[5], id.uptime_s);
}

// ---- PACE?health -------------------------------------------------------------

struct Health {
  Identity id;
  // Internal heap. `largest` walks the heap with interrupts masked, so the
  // app refreshes it only while the bridge is Hi-Z; largest_age_s says how old
  // the figure is.
  uint32_t heap_free{0}, heap_min{0}, heap_largest{0}, heap_largest_age_s{0};
  // Resets since power-on (RTC memory; a power cycle starts again at 1).
  const char *reset_reason{""};
  uint32_t boots{0}, resets_sw{0}, resets_panic{0}, resets_wdt{0}, resets_brownout{0};
  // What ended the last boot (selfrst::End name, D57); PACE?restart has the detail.
  const char *last_end{"none"};
  // Supervisor.
  int state{0}, mode{0}, fault{0};
  uint32_t cmd_age_ms{0};
  uint32_t tick_gap_max_ms{0}; ///< longest time between two supervisor ticks (10 nominal)
  // Current sampler (ISR) and FOC task. Totals since boot.
  bool sampler_enabled{false};
  uint32_t samples{0}, late{0};
  uint32_t isr_max_us{0}; ///< longest sampler ISR since the last 's'
  uint32_t foc_runs{0}, foc_notifications{0};
  uint32_t foc_compute_max_us{0}; ///< longest FOC computation since the last 's'
  uint32_t foc_period_max_us{0};  ///< longest gap between FOC runs since boot (50 nominal)
  // MotorCommand stream (supervisor::CmdStats).
  uint32_t cmd_received{0}, cmd_streams{0}, gap_max_ms{0}, gap_recent_ms{0}, gaps_half{0},
      gaps_watchdog{0}, age_max_armed_ms{0}, seq_lost{0}, seq_reorder{0}, watchdog_trips{0};
  uint32_t watchdog_ms{0};
  // Soft command timeout (D55): begun, recovered without a clear, latched as
  // FAULT(WATCHDOG) (hard timeout or flapping), the longest, and whether one is
  // under way.
  uint32_t soft_timeouts{0}, soft_recoveries{0}, hard_faults{0}, soft_max_ms{0};
  bool soft_now{false};
  // Console (R7): CSV stream off, prints wait for the UART, bytes its FIFO refused.
  bool csv_quiet{false}, uart_waits{true};
  uint32_t uart_dropped{0};
  // The ethernet console's stdout ring (log_ring.hpp), since boot: bytes a
  // connected client did not get, and the most ever waiting (of 4096).
  uint32_t log_dropped{0}, log_peak{0};
  // Flight recorder (boot_record.hpp), from its open at boot: this boot's
  // sequence number, boots since the last power-on, earlier boots in the ring
  // that stopped before RTPS, and the newest of those.
  bool rec_on{false};
  uint32_t rec_seq{0}, rec_since_power_on{0}, rec_incomplete{0}, rec_last_incomplete_seq{0};
  const char *rec_last_incomplete{"none"};
  // Stuck wheel (stuck_wheel.hpp, D58): stuck episodes, breakaways and stall
  // trips since power-on (RTC memory); stalls that cleared themselves and
  // stalls latched since boot (supervisor). Printed saturating at 65535 to
  // keep the reply's bound; PACE?stuck has the full counters and the last
  // breakaway and stall trip.
  uint32_t stuck_n{0}, stuck_brk{0}, stuck_trip{0}, stuck_clr{0}, stuck_latch{0};
};

inline std::string health_json(const Health &h) {
  std::string s;
  s.reserve(900);
  append_identity(s, "health", h.id);
  appendf(s,
          ",\"heap\":{\"free\":%" PRIu32 ",\"min\":%" PRIu32 ",\"largest\":%" PRIu32
          ",\"largest_age_s\":%" PRIu32 "}",
          h.heap_free, h.heap_min, h.heap_largest, h.heap_largest_age_s);
  appendf(s,
          ",\"boot\":{\"reason\":\"%.12s\",\"boots\":%" PRIu32 ",\"sw\":%" PRIu32
          ",\"panic\":%" PRIu32 ",\"wdt\":%" PRIu32 ",\"brownout\":%" PRIu32 ",\"end\":\"%.16s\"}",
          h.reset_reason, h.boots, h.resets_sw, h.resets_panic, h.resets_wdt, h.resets_brownout,
          h.last_end);
  appendf(s,
          ",\"drive\":{\"state\":%d,\"mode\":%d,\"fault\":%d,\"cmd_age_ms\":%" PRIu32
          ",\"tick_gap_max_ms\":%" PRIu32 "}",
          h.state, h.mode, h.fault, h.cmd_age_ms, h.tick_gap_max_ms);
  appendf(s,
          ",\"sampler\":{\"en\":%d,\"n\":%" PRIu32 ",\"late\":%" PRIu32 ",\"isr_max_us\":%" PRIu32
          ",\"foc_runs\":%" PRIu32 ",\"foc_notes\":%" PRIu32,
          h.sampler_enabled ? 1 : 0, h.samples, h.late, h.isr_max_us, h.foc_runs,
          h.foc_notifications);
  appendf(s, ",\"foc_cmax_us\":%" PRIu32 ",\"foc_period_max_us\":%" PRIu32 "}",
          h.foc_compute_max_us, h.foc_period_max_us);
  appendf(s,
          ",\"cmd\":{\"n\":%" PRIu32 ",\"streams\":%" PRIu32 ",\"gap_max_ms\":%" PRIu32
          ",\"gap_recent_ms\":%" PRIu32 ",\"gaps_half\":%" PRIu32 ",\"gaps_wd\":%" PRIu32,
          h.cmd_received, h.cmd_streams, h.gap_max_ms, h.gap_recent_ms, h.gaps_half,
          h.gaps_watchdog);
  appendf(s,
          ",\"age_max_armed_ms\":%" PRIu32 ",\"seq_lost\":%" PRIu32 ",\"seq_reorder\":%" PRIu32
          ",\"wd_trips\":%" PRIu32 ",\"wd_ms\":%" PRIu32,
          h.age_max_armed_ms, h.seq_lost, h.seq_reorder, h.watchdog_trips, h.watchdog_ms);
  appendf(s,
          ",\"soft\":%" PRIu32 ",\"recovered\":%" PRIu32 ",\"hard\":%" PRIu32
          ",\"soft_max_ms\":%" PRIu32 ",\"soft_now\":%d}",
          h.soft_timeouts, h.soft_recoveries, h.hard_faults, h.soft_max_ms, h.soft_now ? 1 : 0);
  appendf(s,
          ",\"rec\":{\"on\":%d,\"seq\":%" PRIu32 ",\"since_power_on\":%" PRIu32
          ",\"incomplete\":%" PRIu32
          ",\"last_incomplete\":\"%.10s\",\"last_incomplete_seq\":%" PRIu32 "}",
          h.rec_on ? 1 : 0, h.rec_seq, h.rec_since_power_on, h.rec_incomplete,
          h.rec_last_incomplete, h.rec_last_incomplete_seq);
  const auto u16 = [](uint32_t v) { return (unsigned)std::min<uint32_t>(v, 65535u); };
  appendf(s, ",\"stuck\":{\"n\":%u,\"brk\":%u,\"trip\":%u,\"clr\":%u,\"latch\":%u}", u16(h.stuck_n),
          u16(h.stuck_brk), u16(h.stuck_trip), u16(h.stuck_clr), u16(h.stuck_latch));
  appendf(s,
          ",\"console\":{\"csv_quiet\":%d,\"uart_waits\":%d,\"uart_dropped\":%" PRIu32
          ",\"log_dropped\":%" PRIu32 ",\"log_peak\":%" PRIu32 "}}",
          h.csv_quiet ? 1 : 0, h.uart_waits ? 1 : 0, h.uart_dropped, h.log_dropped, h.log_peak);
  return s;
}

// ---- PACE?net ----------------------------------------------------------------

struct Net {
  Identity id;
  // Network watchdog (net_monitor.hpp). Frame counts are since boot.
  bool link{false}, lease{false};
  uint32_t rx{0};         ///< frames the W5500 driver handed to the stack
  uint32_t rx_unicast{0}; ///< of those, addressed to this board's MAC
  uint32_t rx_shed{0};    ///< of those, dropped before the stack: over the receive budget
  uint32_t tx{0};         ///< frames lwIP handed to the driver that it took
  uint32_t tx_errors{0};  ///< frames the driver refused or timed out on
  uint32_t silent_ms{0}, probes{0}, eth_restarts{0}, streak{0};
  const char *cause{"none"};
  W5500Regs w5500;         ///< latest snapshot
  uint32_t w5500_age_s{0}; ///< how long ago it was taken
  bool have_last_reset{false};
  W5500Regs last_reset_w5500; ///< the one the last watchdog reboot left
  // RTPS (atos_link.hpp). Counters since boot; occupancy sampled every few
  // seconds by the link task, -1 while the participant is down.
  bool rtps_up{false};
  uint32_t restarts{0}, rebuilds{0}, rx_cmd{0}, rx_tune{0}, tx_ok{0}, tx_fail{0}, overrun{0},
      cmd_matched{0}, state_matched{0};
  int participants{-1}, participants_max{0}; ///< remote participants in the table / its size
  int cmd_writers{-1}, tune_writers{-1}, state_readers{-1}, proxies_max{0};
  uint32_t unexpected_sn{0}, history_drops{0}; ///< espp rtps::Diagnostics
};

inline std::string net_json(const Net &n) {
  std::string s;
  s.reserve(1100);
  append_identity(s, "net", n.id);
  appendf(s,
          ",\"net\":{\"link\":%d,\"lease\":%d,\"rx\":%" PRIu32 ",\"rx_uni\":%" PRIu32
          ",\"rx_shed\":%" PRIu32 ",\"tx\":%" PRIu32 ",\"tx_err\":%" PRIu32,
          n.link ? 1 : 0, n.lease ? 1 : 0, n.rx, n.rx_unicast, n.rx_shed, n.tx, n.tx_errors);
  appendf(s,
          ",\"silent_ms\":%" PRIu32 ",\"probes\":%" PRIu32 ",\"eth_restarts\":%" PRIu32
          ",\"streak\":%" PRIu32 ",\"cause\":\"%.20s\"}",
          n.silent_ms, n.probes, n.eth_restarts, n.streak, n.cause);
  appendf(s, ",\"w5500_age_s\":%" PRIu32 ",\"w5500\":", n.w5500_age_s);
  append_w5500(s, n.w5500);
  if (n.have_last_reset) {
    s += ",\"last_net_reset_w5500\":";
    append_w5500(s, n.last_reset_w5500);
  }
  appendf(s,
          ",\"rtps\":{\"up\":%d,\"restarts\":%" PRIu32 ",\"rebuilds\":%" PRIu32 ",\"rx\":%" PRIu32
          ",\"rx_tune\":%" PRIu32 ",\"tx_ok\":%" PRIu32 ",\"tx_fail\":%" PRIu32,
          n.rtps_up ? 1 : 0, n.restarts, n.rebuilds, n.rx_cmd, n.rx_tune, n.tx_ok, n.tx_fail);
  appendf(s,
          ",\"overrun\":%" PRIu32 ",\"matched_cmd\":%" PRIu32 ",\"matched_state\":%" PRIu32
          ",\"participants\":%d,\"participants_max\":%d",
          n.overrun, n.cmd_matched, n.state_matched, n.participants, n.participants_max);
  appendf(s,
          ",\"cmd_writers\":%d,\"tune_writers\":%d,\"state_readers\":%d,\"proxies_max\":%d"
          ",\"unexpected_sn\":%" PRIu32 ",\"history_drops\":%" PRIu32 "}}",
          n.cmd_writers, n.tune_writers, n.state_readers, n.proxies_max, n.unexpected_sn,
          n.history_drops);
  return s;
}

// ---- PACE?stacks -------------------------------------------------------------

/// One task: bytes of its stack never touched; -1 = no such task right now.
struct Stack {
  const char *name{""};
  int32_t unused{-1};
};

inline constexpr size_t kMaxStacks = 32;

/// The tasks of one reply. It holds kMaxStacks and refuses the next, so the
/// reply has a largest size whatever the application's task table grows to
/// (test_health.cpp builds that largest reply and checks it against
/// kMaxReplyBytes).
struct StackList {
  Stack items[kMaxStacks];
  size_t count{0};
  bool add(const char *name, int32_t unused) {
    if (count >= kMaxStacks)
      return false;
    items[count++] = {name, unused};
    return true;
  }
};

/// age_s: seconds since the marks were read from the tasks, -1 = not read yet
/// (the application reads them only while the bridge is Hi-Z).
inline std::string stacks_json(const Identity &id, const Stack *stacks, size_t count,
                               int32_t age_s) {
  std::string s;
  s.reserve(1100);
  append_identity(s, "stacks", id);
  appendf(s, ",\"age_s\":%" PRId32, age_s);
  s += ",\"stack_unused\":{";
  for (size_t i = 0; i < count && i < kMaxStacks; i++)
    appendf(s, "%s\"%.15s\":%" PRId32, i ? "," : "", stacks[i].name, stacks[i].unused);
  s += "}}";
  return s;
}

} // namespace health
