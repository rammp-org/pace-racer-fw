#pragma once

// Flight recorder: what each of the last kSlots boots did, kept in flash (NVS)
// so it survives a power cycle, which the RTC boot counters (atos_drive.cpp
// BootCount) and the network watchdog's RTC breadcrumb do not.
//
// Motivation (2026-12-03 16:59:45 EST): drive_right went dark while armed and
// driving, stayed dark 15 min, and came back only after the chair was power
// cycled. No new core dump, and the RTC counters read 1 after the power-on, so
// nothing on the board said whether the processor had hung, reset into a boot
// that stuck, or boot-looped. One record per boot answers that:
//
//   seq       boot sequence number, counts across power cycles
//   reason    esp_reset_reason() of that boot
//   fw        motor::kFwVersion
//   stage     the furthest boot stage reached (Stage)
//   then the last checkpoint written before the next boot: uptime, drive
//   state, the last fault seen, heap minimum, the network watchdog's verdict,
//   soft command timeouts, how often the wheel was armed, what caused the write.
//
// Writes. A flash write stops the cache on both cores for its duration, and the
// sampling ISR is not IRAM-safe (sdkconfig.defaults MCPWM_ISR_IRAM_SAFE=n), so
// the application allows writes only while the supervisor is DISARMED and no
// console command is driving the bridge (may_write in poll()). While the wheel
// is armed the checkpoint is kept in RTC memory only (mirror()); the next boot
// copies it into flash if the RTC survived (any reset but a power-on).
//
// Bounded: a record is 32 B (one NVS blob, 3 entries of 32 B), one key per
// slot, written in place. Event checkpoints at most every kMinGapMs, otherwise
// one every kIntervalMs; boot stages once per boot each. See wear_per_day().
//
// Never in the way of a boot: every read failure, a bad CRC, a record in the
// wrong slot or a record from another layout is skipped (the slot is reused),
// and a store that cannot be opened turns the recorder off. Nothing here
// waits: the reader and the writer share one try-lock flag; whoever finds it
// taken returns at once.
//
// Pure: no ESP-IDF. The application supplies a Store (NVS) and the inputs;
// host-tested in tests/host_supervisor/test_boot_record.cpp.

#include <atomic>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

#include "health.hpp"
#include "self_restart.hpp"

namespace bootrec {

inline constexpr uint8_t kSlots = 16;
inline constexpr uint8_t kMagic = 0xB1; ///< layout 1
/// Records per PACE?boots reply page (test_boot_record.cpp checks the worst
/// case against health::kMaxReplyBytes).
inline constexpr uint8_t kPerPage = 4;
inline constexpr uint8_t kPages = (kSlots + kPerPage - 1) / kPerPage;
/// Event checkpoints (state, fault, network verdict, command timeouts) no
/// closer together than this; boot stages are exempt (each happens once).
inline constexpr uint32_t kMinGapMs = 10 * 1000;
/// A checkpoint at least this often while nothing happens.
inline constexpr uint32_t kIntervalMs = 10 * 60 * 1000;

/// Boot stages along app_main, in order. A record's stage only grows.
enum Stage : uint8_t {
  NONE = 0,
  START = 1,     ///< app_main began; storage mounted
  MOTOR = 2,     ///< board, temperature sensors, BSP motor init
  DRV = 3,       ///< DRV8353 configuration (retries forever without VM)
  ZERO_CAL = 4,  ///< sampler init, FOC task, zero-current calibration
  HALLS = 5,     ///< hall poller
  CONFIG = 6,    ///< axis config from NVS, supervisor
  ETHERNET = 7,  ///< W5500 and the link task starting
  LINK = 8,      ///< ethernet started (W5500 installed)
  LEASE = 9,     ///< a DHCP lease
  RTPS = 10,     ///< the RTPS participant up
  FIRST_CMD = 11 ///< the first MotorCommand
};

inline const char *stage_name(uint8_t s) {
  switch (s) {
  case START:
    return "start";
  case MOTOR:
    return "motor";
  case DRV:
    return "drv";
  case ZERO_CAL:
    return "zero_cal";
  case HALLS:
    return "halls";
  case CONFIG:
    return "config";
  case ETHERNET:
    return "ethernet";
  case LINK:
    return "link";
  case LEASE:
    return "lease";
  case RTPS:
    return "rtps";
  case FIRST_CMD:
    return "first_cmd";
  }
  return "none";
}

/// A boot that never reached RTPS is incomplete (FIRST_CMD needs a MIB).
inline bool incomplete(uint8_t stage) { return stage < RTPS; }

/// What caused a checkpoint (the newest one wins when several are pending).
enum Event : uint8_t {
  EV_NONE = 0,
  EV_BOOT = 1,     ///< the boot's first record
  EV_STAGE = 2,    ///< boot stage advanced
  EV_STATE = 3,    ///< drive state changed
  EV_FAULT = 4,    ///< a new fault
  EV_NET = 5,      ///< network watchdog verdict changed
  EV_CMD = 6,      ///< soft command timeout(s)
  EV_INTERVAL = 7, ///< nothing happened for kIntervalMs
  EV_FAILED = 8,   ///< app_main gave up (returned) at `stage`
  EV_RTC = 9,      ///< copied from RTC memory at the next boot
};

inline const char *event_name(uint8_t e) {
  switch (e) {
  case EV_BOOT:
    return "boot";
  case EV_STAGE:
    return "stage";
  case EV_STATE:
    return "state";
  case EV_FAULT:
    return "fault";
  case EV_NET:
    return "net";
  case EV_CMD:
    return "cmd_timeout";
  case EV_INTERVAL:
    return "interval";
  case EV_FAILED:
    return "failed";
  case EV_RTC:
    return "rtc";
  }
  return "none";
}

/// esp_reset_reason_t by value (esp_system.h, IDF 5/6).
inline const char *reason_name(uint8_t r) {
  static const char *const kNames[] = {
      "UNKNOWN",   "POWERON",  "EXT",  "SW",  "PANIC", "INT_WDT", "TASK_WDT",   "WDT",
      "DEEPSLEEP", "BROWNOUT", "SDIO", "USB", "JTAG",  "EFUSE",   "PWR_GLITCH", "CPU_LOCKUP"};
  return r < sizeof(kNames) / sizeof(kNames[0]) ? kNames[r] : "?";
}
inline constexpr uint8_t kReasonPowerOn = 1;

inline const char *state_name(uint8_t s) {
  static const char *const kNames[] = {"DISARMED", "ARMED", "SAFE_STOPPING", "HOLDING", "FAULT"};
  return s < 5 ? kNames[s] : "?";
}

inline const char *net_name(uint8_t c) {
  static const char *const kNames[] = {"none", "rx_silent", "tcpip_stalled", "link_task_stalled",
                                       "no_lease"};
  return c < 5 ? kNames[c] : "?";
}

enum Flags : uint8_t {
  F_FAILED = 1,   ///< app_main returned at `stage`: the board was mute after it
  F_FROM_RTC = 2, ///< the checkpoint was recovered from RTC memory at the next boot
};
/// Bits 2..6 of flags: what ended this boot (selfrst::End), written by the
/// next boot when it folds the RTC checkpoint in (D57). 0 = not known. The
/// layout is unchanged: older firmware ignores these bits.
inline constexpr uint8_t kEndShift = 2;
inline constexpr uint8_t kEndMask = 0x1F;
inline uint8_t end_of(uint8_t flags) { return (uint8_t)(flags >> kEndShift) & kEndMask; }
inline uint8_t with_end(uint8_t flags, uint8_t end) {
  return (uint8_t)((flags & ~(kEndMask << kEndShift)) | ((end & kEndMask) << kEndShift));
}

/// One boot. 32 B: one NVS blob of one data entry.
struct Record {
  uint8_t magic{0};
  uint8_t reason{0}; ///< esp_reset_reason_t
  uint8_t stage{NONE};
  uint8_t flags{0};
  uint32_t seq{0};
  uint32_t fw{0};       ///< motor::kFwVersion (major << 24 | minor << 16 | patch)
  uint32_t uptime_s{0}; ///< at the checkpoint
  uint32_t heap_min{0}; ///< internal heap low-water mark since boot, at the checkpoint
  uint8_t state{0};     ///< rammp::BoardState at the checkpoint
  uint8_t fault{0};     ///< the last fault other than NONE seen this boot (sticky)
  uint8_t net{0};       ///< netwatch::Cause at the checkpoint
  uint8_t event{EV_NONE};
  uint16_t writes{0}; ///< flash writes of this record this boot (saturates)
  uint8_t soft{0};    ///< soft command timeouts this boot (saturates at 255)
  uint8_t armed{0};   ///< times the drive entered ARMED this boot (saturates at 255)
  uint32_t crc{0};

  uint32_t calc_crc() const { return crc32(this, offsetof(Record, crc)); }
  void seal() {
    magic = kMagic;
    crc = calc_crc();
  }
  bool valid() const { return magic == kMagic && crc == calc_crc() && seq != 0; }

  static uint32_t crc32(const void *data, size_t n) {
    const auto *p = static_cast<const uint8_t *>(data);
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
      c ^= p[i];
      for (int k = 0; k < 8; k++)
        c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
  }
};
static_assert(sizeof(Record) == 32, "one NVS data entry");

/// Where records live. read/write return false on any failure; neither may
/// throw. The firmware's is NVS (atos_drive.cpp); the tests' is an array.
class Store {
public:
  virtual ~Store() = default;
  virtual bool read(uint8_t slot, Record &out) = 0;
  virtual bool write(uint8_t slot, const Record &r) = 0;
};

/// Seen at open, from the records of earlier boots, for PACE?health.
struct Summary {
  uint8_t valid{0};          ///< records that checked out (this boot's not counted)
  uint8_t bad{0};            ///< slots whose content failed a check (reused)
  uint8_t since_power_on{1}; ///< boots since the last power-on, this one included
  uint8_t incomplete{0};     ///< earlier boots in the ring that stopped before RTPS
  uint32_t last_incomplete_seq{0};
  uint8_t last_incomplete_stage{NONE};
  bool last_incomplete_failed{false};
};

/// What the application sees each poll (cheap reads only).
struct Live {
  uint32_t now_ms{0};
  uint32_t uptime_s{0};
  uint32_t heap_min{0};
  uint8_t state{0};
  uint8_t fault{0}; ///< current fault_code (0 = NONE)
  uint8_t net{0};
  uint32_t soft{0}; ///< soft command timeouts since boot
};

class Recorder {
public:
  /// Read the ring, then write this boot's first record. `rtc` is last boot's
  /// RTC mirror, or nullptr after a power-on or if it does not check out.
  /// Returns false if the store could not be used (the recorder is then off,
  /// and the boot goes on).
  bool begin(Store *store, uint8_t reason, uint32_t fw, const Record *rtc, uint32_t now_ms) {
    store_ = store;
    if (!store_)
      return false;
    Record newest{};
    uint32_t seqs[kSlots]{};
    uint8_t reasons[kSlots]{};
    uint8_t stages[kSlots]{};
    uint8_t flags[kSlots]{};
    for (uint8_t i = 0; i < kSlots; i++) {
      Record r;
      if (!store_->read(i, r))
        continue; // empty or unreadable: reused
      if (!r.valid() || r.seq % kSlots != i) {
        summary_.bad++;
        continue;
      }
      summary_.valid++;
      seqs[i] = r.seq;
      reasons[i] = r.reason;
      stages[i] = r.stage;
      flags[i] = r.flags;
      if (r.seq > newest.seq)
        newest = r;
    }
    // Last boot's RTC mirror is newer than its last flash checkpoint whenever
    // the RTC survived: put it in its slot before anything else.
    if (rtc && rtc->valid() && newest.seq != 0 && rtc->seq == newest.seq &&
        rtc->uptime_s >= newest.uptime_s) {
      Record r = *rtc;
      r.flags |= F_FROM_RTC;
      r.event = EV_RTC;
      r.seal();
      if (store_->write(r.seq % kSlots, r)) {
        newest = r;
        stages[r.seq % kSlots] = r.stage;
        flags[r.seq % kSlots] = r.flags;
      }
    }
    // Walk back from the newest earlier boot.
    uint8_t since = 1;
    bool power_on_seen = reason == kReasonPowerOn;
    for (uint32_t k = 0; k < kSlots && newest.seq > k; k++) {
      const uint32_t back = newest.seq - k;
      const uint8_t slot = back % kSlots;
      if (seqs[slot] != back)
        break; // a gap: older boots are not this sequence's
      if (!power_on_seen) {
        since++;
        if (reasons[slot] == kReasonPowerOn)
          power_on_seen = true;
      }
      if (incomplete(stages[slot])) {
        if (summary_.incomplete == 0) {
          summary_.last_incomplete_seq = back;
          summary_.last_incomplete_stage = stages[slot];
          summary_.last_incomplete_failed = (flags[slot] & F_FAILED) != 0;
        }
        summary_.incomplete++;
      }
    }
    summary_.since_power_on = since;

    cur_ = {};
    cur_.seq = newest.seq == UINT32_MAX ? 1 : newest.seq + 1; // 0 means empty
    cur_.reason = reason;
    cur_.fw = fw;
    cur_.stage = START;
    cur_.event = EV_BOOT;
    on_ = true;
    if (!write_now(now_ms)) {
      // One retry is all a boot pays: a store that cannot take a write is off.
      on_ = write_now(now_ms);
    }
    return on_;
  }
  // begin() runs before any other user exists, so it does not take busy_.

  bool on() const { return on_; }
  const Summary &summary() const { return summary_; }
  /// This boot's record as it stands, sealed, for the RTC mirror. Only from
  /// the task that calls poll() (it reads what poll() writes).
  Record mirror() const {
    Record r = cur_;
    r.seal();
    return r;
  }
  uint32_t seq() const { return cur_.seq; }
  uint8_t stage() const { return cur_.stage; }
  uint32_t flash_writes() const { return flash_writes_.load(std::memory_order_relaxed); }
  uint32_t deferred() const { return deferred_.load(std::memory_order_relaxed); }

  /// A boot stage reached, from app_main. Written now when `write` (stages
  /// before a step that can hang or return); otherwise with the next write.
  void stage(Stage s, bool write, uint32_t now_ms) {
    Lock lk(busy_);
    if (!lk || s <= cur_.stage)
      return; // taken: a reader; the stage is recorded by the next one
    cur_.stage = s;
    cur_.event = EV_STAGE;
    if (write && on_)
      write_now(now_ms);
    else
      pending_ = pending_ == EV_NONE ? (uint8_t)EV_STAGE : pending_;
  }

  /// app_main is about to return at the current stage: the board stays mute.
  void failed(uint32_t now_ms) {
    Lock lk(busy_);
    if (!lk)
      return;
    cur_.flags |= F_FAILED;
    cur_.event = EV_FAILED;
    if (on_)
      write_now(now_ms);
  }

  /// Fold the live inputs into this boot's record (RAM only) and write it if
  /// an event or the interval is due and `may_write`. Returns true if it wrote.
  /// Runs on one low-priority task; never blocks (try-lock, see busy_).
  bool poll(const Live &in, bool may_write) {
    if (!on_)
      return false;
    Lock lk(busy_);
    if (!lk)
      return false; // a reader is in; next poll
    uint8_t ev = EV_NONE;
    if (in.state != cur_.state) {
      if (in.state == 1 /*ARMED*/ && cur_.armed < 0xFF)
        cur_.armed++;
      ev = EV_STATE;
    }
    if (in.fault != 0 && in.fault != cur_.fault) {
      cur_.fault = in.fault;
      ev = EV_FAULT;
    }
    if (in.net != cur_.net)
      ev = EV_NET;
    const uint8_t soft = in.soft > 0xFF ? 0xFF : (uint8_t)in.soft;
    if (soft != cur_.soft)
      ev = EV_CMD;
    cur_.state = in.state;
    cur_.net = in.net;
    cur_.soft = soft;
    cur_.uptime_s = in.uptime_s;
    cur_.heap_min = in.heap_min;
    if (ev != EV_NONE)
      pending_ = ev;

    const uint32_t since = in.now_ms - last_write_ms_;
    bool due = false;
    if (pending_ == EV_STAGE && write_errors_ == 0)
      due = true; // boot stages: once each per boot (a failing store waits the gap)
    else if (pending_ != EV_NONE)
      due = since >= kMinGapMs;
    else if (since >= kIntervalMs) {
      due = true;
      pending_ = EV_INTERVAL;
    }
    if (!due)
      return false;
    if (!may_write) {
      deferred_++;
      return false;
    }
    cur_.event = pending_;
    return write_now(in.now_ms);
  }

  /// Record `i` counting back from this boot (0 = this boot, from RAM). False
  /// if there is none or it is busy/unreadable. Reads one record.
  bool get(uint8_t i, Record &out, bool *busy = nullptr) {
    if (busy)
      *busy = false;
    if (!on_ || i >= kSlots || cur_.seq <= i)
      return false;
    Lock lk(busy_);
    if (!lk) {
      if (busy)
        *busy = true;
      return false;
    }
    if (i == 0) {
      out = cur_;
      out.seal();
      return true;
    }
    const uint32_t want = cur_.seq - i;
    Record r;
    if (!store_->read(want % kSlots, r) || !r.valid() || r.seq != want)
      return false;
    out = r;
    return true;
  }

private:
  /// A try-lock on busy_: nothing in the recorder ever waits for another
  /// thread. The caller checks it and gives up if it is not held.
  class Lock {
  public:
    explicit Lock(std::atomic<bool> &f)
        : f_(f)
        , held_(!f.exchange(true, std::memory_order_acquire)) {}
    ~Lock() {
      if (held_)
        f_.store(false, std::memory_order_release);
    }
    Lock(const Lock &) = delete;
    Lock &operator=(const Lock &) = delete;
    explicit operator bool() const { return held_; }

  private:
    std::atomic<bool> &f_;
    bool held_;
  };

  /// The caller holds busy_ (or is begin(), before anyone else exists).
  bool write_now(uint32_t now_ms) {
    if (cur_.writes < 0xFFFF)
      cur_.writes++;
    Record r = cur_;
    r.seal();
    const bool ok = store_->write(cur_.seq % kSlots, r);
    last_write_ms_ = now_ms;
    if (ok) {
      flash_writes_++;
      pending_ = EV_NONE;
    } else {
      write_errors_++;
      pending_ = pending_ == EV_NONE ? cur_.event : pending_; // keep it pending
    }
    return ok;
  }

  Store *store_{nullptr};
  bool on_{false};
  Record cur_{};
  Summary summary_{};
  uint8_t pending_{EV_NONE};
  uint32_t last_write_ms_{0};
  // Read by the reply (another task): atomics.
  std::atomic<uint32_t> flash_writes_{0};
  uint32_t write_errors_{0};
  std::atomic<uint32_t> deferred_{0};
  std::atomic<bool> busy_{false};
};

// ---- replies --------------------------------------------------------------

inline void append_record(std::string &out, const Record &r) {
  health::appendf(out,
                  "{\"seq\":%" PRIu32 ",\"reason\":\"%s\",\"fw\":\"%u.%u.%u\",\"stage\":\"%s\","
                  "\"up_s\":%" PRIu32 ",\"state\":\"%s\",\"fault\":%u,",
                  r.seq, reason_name(r.reason), (unsigned)(r.fw >> 24),
                  (unsigned)((r.fw >> 16) & 0xFF), (unsigned)(r.fw & 0xFFFF), stage_name(r.stage),
                  r.uptime_s, state_name(r.state), r.fault);
  health::appendf(out,
                  "\"heap_min\":%" PRIu32 ",\"net\":\"%s\",\"ev\":\"%s\",\"n\":%u,\"soft\":%u,"
                  "\"armed\":%u%s%s",
                  r.heap_min, net_name(r.net), event_name(r.event), r.writes, r.soft, r.armed,
                  (r.flags & F_FAILED) ? ",\"failed\":1" : "",
                  (r.flags & F_FROM_RTC) ? ",\"rtc\":1" : "");
  if (const uint8_t e = end_of(r.flags))
    health::appendf(out, ",\"end\":\"%s\"", selfrst::end_name(e));
  out += '}';
}

/// Header of a PACE?boots reply; the caller appends records (append_record,
/// newest first, separated by commas) and then "]}".
inline void append_boots_head(std::string &out, const health::Identity &id, unsigned page,
                              const Summary &s, uint32_t flash_writes, uint32_t deferred) {
  health::append_identity(out, "boots", id);
  health::appendf(out,
                  ",\"page\":%u,\"pages\":%u,\"slots\":%u,\"valid\":%u,\"bad\":%u,"
                  "\"writes\":%" PRIu32 ",\"deferred\":%" PRIu32 ",\"boots\":[",
                  page, (unsigned)kPages, (unsigned)kSlots, s.valid, s.bad, flash_writes, deferred);
}

/// Page `page` of PACE?boots, reading one record at a time through `rec`.
/// With `flash_ok` false (the wheel is driving) only this boot's record, which
/// is in RAM, is given; "held" counts the ones left out.
inline std::string boots_json(Recorder &rec, const health::Identity &id, unsigned page,
                              bool flash_ok = true) {
  std::string s;
  s.reserve(health::kMaxReplyBytes);
  append_boots_head(s, id, page, rec.summary(), rec.flash_writes(), rec.deferred());
  bool first = true;
  unsigned busy_n = 0, held = 0;
  for (unsigned k = 0; k < kPerPage; k++) {
    const unsigned i = page * kPerPage + k;
    if (i >= kSlots)
      break;
    if (i > 0 && !flash_ok) {
      held++;
      continue;
    }
    Record r;
    bool busy = false;
    if (!rec.get((uint8_t)i, r, &busy)) {
      busy_n += busy ? 1 : 0;
      continue;
    }
    if (!first)
      s += ',';
    first = false;
    append_record(s, r);
  }
  health::appendf(s, "],\"busy\":%u,\"held\":%u}", busy_n, held);
  return s;
}

/// Flash wear: NVS entries (32 B) written per day at `writes_per_day`, and
/// erase cycles per 4 KB sector per day, for a `pages`-page partition (one is
/// NVS's spare) holding `live_entries` of other data. Each record write is 3
/// entries (blob index, data header, one data entry). NVS fills pages in
/// turn and erases one per page's worth of entries once all are used, so
/// every sector is erased once per (usable entries / entries per write) writes.
struct Wear {
  double entries_per_day;
  double erases_per_sector_per_day;
  double years_to_100k;
};
inline Wear wear_per_day(double writes_per_day, unsigned pages = 6, unsigned live_entries = 80) {
  constexpr double kEntriesPerPage = 126, kEntriesPerWrite = 3, kEndurance = 100000;
  const double entries = writes_per_day * kEntriesPerWrite;
  // Fresh entries per full cycle through all pages: every page's worth, less
  // what GC copies forward (the live data).
  const double per_cycle = pages * kEntriesPerPage - live_entries;
  const double erases = entries / per_cycle; // each sector once per cycle
  return {entries, erases, erases > 0 ? kEndurance / erases / 365.0 : 1e9};
}

} // namespace bootrec
