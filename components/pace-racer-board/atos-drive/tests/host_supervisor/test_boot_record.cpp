// Flight recorder ring (main/boot_record.hpp): wraparound, corrupt and torn
// records, a store that fails, the wear bound over a simulated day, the reply
// size, and that nothing in the recorder waits for another thread.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <thread>

#include "boot_record.hpp"

using namespace bootrec;

static int g_fail = 0;
#define CHECK(c)                                                                                   \
  do {                                                                                             \
    if (!(c)) {                                                                                    \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                                     \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

/// An NVS stand-in: slots hold raw bytes; reads of an empty slot fail as
/// nvs_get_blob does. Can fail every read/write, or tear the next write.
struct MemStore : Store {
  std::map<uint8_t, Record> slots;
  bool fail_reads = false, fail_writes = false, tear_next = false;
  int reads = 0, writes = 0;
  bool read(uint8_t slot, Record &out) override {
    reads++;
    if (fail_reads)
      return false;
    auto it = slots.find(slot);
    if (it == slots.end())
      return false;
    out = it->second;
    return true;
  }
  bool write(uint8_t slot, const Record &r) override {
    writes++;
    if (fail_writes)
      return false;
    Record w = r;
    if (tear_next) { // power lost half way: the second half is still the old bytes
      tear_next = false;
      Record old = slots.count(slot) ? slots[slot] : Record{};
      std::memcpy(reinterpret_cast<uint8_t *>(&w) + 16, reinterpret_cast<uint8_t *>(&old) + 16, 16);
    }
    slots[slot] = w;
    return true;
  }
};

static constexpr uint32_t kFw = (4u << 16) | 24u; // 0.4.24

/// One boot: begin, a few stages, a running checkpoint.
static Recorder *boot(MemStore &st, uint8_t reason, uint8_t reach, const Record *rtc = nullptr) {
  auto *r = new Recorder;
  r->begin(&st, reason, kFw, rtc, 0);
  for (uint8_t s = MOTOR; s <= reach; s++)
    r->stage((Stage)s, true, 100 * s);
  return r;
}

static void test_wraparound() {
  MemStore st;
  uint32_t last_seq = 0;
  for (int b = 0; b < 40; b++) {
    Recorder *r = boot(st, b == 0 ? 1 : 3, FIRST_CMD);
    CHECK(r->on());
    CHECK(r->seq() == last_seq + 1);
    last_seq = r->seq();
    delete r;
  }
  CHECK(st.slots.size() == kSlots);
  Recorder r;
  r.begin(&st, 3, kFw, nullptr, 0);
  CHECK(r.seq() == 41);
  CHECK(r.summary().valid == kSlots);
  CHECK(r.summary().bad == 0);
  // newest-first readback, all 16, consecutive
  for (uint8_t i = 0; i < kSlots; i++) {
    Record x;
    CHECK(r.get(i, x));
    CHECK(x.seq == 41u - i);
  }
}

static void test_corrupt_and_torn() {
  MemStore st;
  for (int b = 0; b < 5; b++)
    delete boot(st, 3, FIRST_CMD);
  // garbage in one slot, a record in the wrong slot, a torn write of the newest
  std::memset(&st.slots[2], 0xA5, sizeof(Record));
  Record moved = st.slots[3];
  st.slots[9] = moved; // seq 3 in slot 9
  st.tear_next = true;
  Recorder *r6 = boot(st, 3, LEASE); // its first write is torn
  const uint32_t s6 = r6->seq();
  CHECK(s6 == 6);
  delete r6;
  Recorder r;
  CHECK(r.begin(&st, 3, kFw, nullptr, 0)); // boots regardless
  CHECK(r.summary().bad >= 2);             // slot 2 garbage, slot 9 misplaced (6 later rewritten)
  CHECK(r.seq() >= 6);                     // sequence continues past the valid ones
  // everything readable is valid
  for (uint8_t i = 0; i < kSlots; i++) {
    Record x;
    if (r.get(i, x))
      CHECK(x.valid());
  }
  // the whole store garbage: starts again at 1, no hang
  MemStore junk;
  for (uint8_t i = 0; i < kSlots; i++)
    std::memset(&junk.slots[i], (int)(i * 37 + 1), sizeof(Record));
  Recorder j;
  CHECK(j.begin(&junk, 1, kFw, nullptr, 0));
  CHECK(j.seq() == 1);
  CHECK(j.summary().bad == kSlots);
  CHECK(j.summary().valid == 0);
}

static void test_failing_store_never_stops_boot() {
  MemStore st;
  st.fail_reads = st.fail_writes = true;
  Recorder r;
  const auto t0 = std::chrono::steady_clock::now();
  CHECK(!r.begin(&st, 1, kFw, nullptr, 0)); // off
  r.stage(MOTOR, true, 1);
  r.failed(2);
  Live in{.now_ms = 700000, .uptime_s = 700, .state = 1};
  CHECK(!r.poll(in, true));
  const auto dt = std::chrono::steady_clock::now() - t0;
  CHECK(dt < std::chrono::milliseconds(50));
  CHECK(st.writes == 2); // first write + one retry, then off
  Recorder n;
  CHECK(!n.begin(nullptr, 1, kFw, nullptr, 0));
  // a store that fails only writes after the start: stage retries respect the gap
  MemStore st2;
  Recorder r2;
  CHECK(r2.begin(&st2, 1, kFw, nullptr, 0));
  st2.fail_writes = true;
  r2.stage(LEASE, false, 10);
  int w0 = st2.writes;
  for (uint32_t t = 0; t < 60000; t += 1000)
    r2.poll(Live{.now_ms = 1000 + t}, true);
  // cppcheck-suppress duplicateExpression ; the store's virtual calls change it in between
  CHECK(st2.writes - w0 <= 8); // ~1 per 10 s, not one per poll
}

static void test_rtc_fold_and_summary() {
  MemStore st;
  delete boot(st, 1, FIRST_CMD); // seq 1 power-on, complete
  Recorder *r2 = boot(st, 3, FIRST_CMD);
  // running: armed, a checkpoint while disarmed at 300 s, then armed again
  r2->poll(Live{.now_ms = 300000, .uptime_s = 300, .heap_min = 30000, .state = 0}, true);
  r2->poll(Live{.now_ms = 301000, .uptime_s = 301, .heap_min = 30000, .state = 1}, false);
  r2->poll(Live{.now_ms = 3064000, .uptime_s = 3064, .heap_min = 29000, .state = 1}, false);
  Record rtc = r2->mirror();
  delete r2;
  // Case (b): it reset (TASK_WDT) and stuck at DRV, twice
  Recorder *r3 = boot(st, 6, DRV, &rtc);
  delete r3;
  Recorder *r4 = boot(st, 6, DRV, nullptr);
  delete r4;
  Recorder r;
  r.begin(&st, 1, kFw, nullptr, 0); // power-on
  Record x;
  CHECK(r.get(3, x)); // seq 2
  CHECK(x.seq == 2);
  CHECK(x.uptime_s == 3064); // from the RTC, not the 300 s flash checkpoint
  CHECK(x.state == 1);
  CHECK(x.flags & F_FROM_RTC);
  CHECK(x.armed == 1);
  CHECK(r.summary().incomplete == 2);
  CHECK(r.summary().last_incomplete_stage == DRV);
  CHECK(r.summary().last_incomplete_seq == 4);
  CHECK(r.summary().since_power_on == 1); // this boot is a power-on
  // a non-power-on boot counts back to seq 1's power-on
  Recorder q;
  q.begin(&st, 3, kFw, nullptr, 0);
  CHECK(q.summary().since_power_on == 1 + 1); // seq 6 power-on + this one
  // stale RTC (another seq) is ignored
  Record bogus = rtc;
  bogus.seq = 99;
  bogus.seal();
  Recorder z;
  z.begin(&st, 3, kFw, &bogus, 0);
  CHECK(z.summary().valid >= 5);
}

static void test_wear_day() {
  // Simulated day: interval writes, a drive every 20 min (armed 15 min, events
  // throttled), soft timeouts and netwd verdict flips during drives; may_write
  // only while DISARMED.
  MemStore st;
  Recorder r;
  r.begin(&st, 1, kFw, nullptr, 0);
  for (uint8_t s = MOTOR; s <= FIRST_CMD; s++)
    r.stage((Stage)s, s < LEASE, s);
  const int w0 = st.writes;
  uint32_t soft = 0;
  for (uint32_t t = 0; t < 86400; t++) {
    const uint32_t m = t % 1200;
    const uint8_t state = m < 900 ? 1 : 0;
    if (state == 1 && m % 120 == 0)
      soft++;
    const uint8_t net = (state == 1 && m % 300 < 5) ? 1 : 0;
    r.poll(Live{.now_ms = 10000 + t * 1000,
                .uptime_s = 10 + t,
                .heap_min = 30000,
                .state = state,
                .net = net,
                .soft = soft},
           state == 0);
  }
  // cppcheck-suppress duplicateExpression ; the store's virtual calls change it in between
  const int day = st.writes - w0;
  std::printf("simulated day, drives every 20 min: %d writes\n", day);
  CHECK(day <= (int)(86400 / (kMinGapMs / 1000))); // hard ceiling from the gap
  CHECK(day < 1000);
  // a worst case: an event every second, always allowed
  MemStore w;
  Recorder rw;
  rw.begin(&w, 1, kFw, nullptr, 0);
  for (uint32_t t = 0; t < 86400; t++)
    rw.poll(Live{.now_ms = t * 1000, .state = (uint8_t)(t & 1)}, true);
  std::printf("worst case, an event every second: %d writes\n", w.writes);
  CHECK(w.writes <= (int)(86400 / 10 + 2));
  const Wear typ = wear_per_day(day + 8 * 4); // + four boots' stages
  const Wear worst = wear_per_day(86400 / 10);
  std::printf("wear typical %.0f entries/day %.3f erases/sector/day %.0f years; worst %.0f "
              "entries/day %.1f erases/sector/day %.1f years\n",
              typ.entries_per_day, typ.erases_per_sector_per_day, typ.years_to_100k,
              worst.entries_per_day, worst.erases_per_sector_per_day, worst.years_to_100k);
  CHECK(worst.years_to_100k > 5);
}

static void test_reply_size() {
  MemStore st;
  // every field at its widest
  for (uint32_t i = 0; i < kSlots; i++) {
    Record x;
    x.seq = 4000000000u + i; // ten digits, seq % kSlots == slot
    x.reason = 15;
    x.stage = ZERO_CAL;
    // the longest end name (D57) on every record
    x.flags = with_end(F_FAILED | F_FROM_RTC, (uint8_t)selfrst::End::TWDT_SUPERVISOR);
    x.fw = (255u << 24) | (255u << 16) | 65535u;
    x.uptime_s = 0xFFFFFFFFu;
    x.heap_min = 0xFFFFFFFFu;
    x.state = 2;
    x.fault = 255;
    x.net = 3;
    x.event = EV_CMD;
    x.writes = 0xFFFF;
    x.soft = x.armed = 0xFF;
    x.seal();
    st.slots[x.seq % kSlots] = x;
  }
  Recorder r;
  r.begin(&st, 15, (255u << 24) | (255u << 16) | 65535u, nullptr, 0);
  health::Identity id;
  id.version = "v0.1.0-123-gabcdef0-dirty-xxxxxx";
  id.axis_name = "drive_right_xxxxxxxxx";
  id.axis = 255;
  id.uptime_s = 0xFFFFFFFFu;
  size_t worst = 0;
  for (unsigned p = 0; p < kPages + 1; p++) {
    const std::string j = boots_json(r, id, p);
    worst = std::max(worst, j.size());
    CHECK(j.size() <= health::kMaxReplyBytes);
    CHECK(j.back() == '}');
    if (p < kPages) { // full pages: kPerPage records each
      size_t n = 0;
      for (size_t at = j.find("{\"seq\""); at != std::string::npos; at = j.find("{\"seq\"", at + 1))
        n++;
      CHECK(n == kPerPage);
    }
  }
  CHECK(boots_json(r, id, 0).find("\"fault\":255") != std::string::npos);
  CHECK(boots_json(r, id, 1).find("\"end\":\"twdt_supervisor\"}") != std::string::npos);
  // driving: no flash read, only this boot's record from RAM
  const MemStore *ms = &st;
  const int reads0 = ms->reads;
  const std::string held = boots_json(r, id, 0, false);
  // cppcheck-suppress knownConditionTrueFalse ; the store's virtual calls change it in between
  CHECK(ms->reads == reads0);
  CHECK(held.find("\"held\":3") != std::string::npos);
  CHECK(boots_json(r, id, 1, false).find("\"held\":4") != std::string::npos);
  std::printf("PACE?boots worst page %zu of %zu B\n", worst, health::kMaxReplyBytes);
}

/// D57: what ended a boot rides in flags bits 2..6, written by the next boot
/// with the RTC fold; the layout and the other flags are untouched.
static void test_end_bits() {
  for (uint8_t e = 0; e < selfrst::kEndCount; e++)
    for (uint8_t f : {0, (int)F_FAILED, (int)F_FROM_RTC, (int)(F_FAILED | F_FROM_RTC)}) {
      const uint8_t g = with_end(f, e);
      CHECK(end_of(g) == e);
      CHECK((g & (F_FAILED | F_FROM_RTC)) == f);
    }
  CHECK(end_of(with_end(with_end(0, 15), 3)) == 3); // overwrites, does not OR
  // The fold: boot 1 ran armed and was ended by the task watchdog; boot 2
  // writes the RTC checkpoint with the end into boot 1's slot.
  MemStore st;
  Recorder a;
  CHECK(a.begin(&st, kReasonPowerOn, 0x00040019, nullptr, 0));
  Live in;
  in.now_ms = 3000000;
  in.uptime_s = 3000;
  in.state = 1; // ARMED: no flash write, RTC only
  a.poll(in, false);
  Record rtc = a.mirror();
  rtc.flags = with_end(rtc.flags, (uint8_t)selfrst::End::TWDT_SUPERVISOR);
  rtc.seal();
  Recorder b;
  CHECK(b.begin(&st, 6 /*TASK_WDT*/, 0x00040019, &rtc, 0));
  Record back;
  CHECK(b.get(1, back));
  CHECK(end_of(back.flags) == (uint8_t)selfrst::End::TWDT_SUPERVISOR);
  CHECK((back.flags & F_FROM_RTC) != 0);
  std::string j;
  append_record(j, back);
  CHECK(j.find("\"rtc\":1,\"end\":\"twdt_supervisor\"}") != std::string::npos);
  // A record without an end prints no end key (as fw 0.4.24 did).
  Record none = back;
  none.flags = F_FROM_RTC;
  j.clear();
  append_record(j, none);
  CHECK(j.find("\"end\"") == std::string::npos);
}

/// A store that takes `ms` per write, as an NVS write with a page erase can.
struct SlowStore : MemStore {
  int ms = 300;
  bool write(uint8_t slot, const Record &r) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    return MemStore::write(slot, r);
  }
};

static void test_reader_never_waits() {
  SlowStore st;
  Recorder r;
  r.begin(&st, 1, kFw, nullptr, 0);
  std::atomic<bool> in{false};
  std::thread writer([&] {
    in = true;
    r.poll(Live{.now_ms = kIntervalMs + 1}, true); // ~300 ms inside write
  });
  while (!in)
    std::this_thread::yield();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const auto t0 = std::chrono::steady_clock::now();
  health::Identity id;
  const std::string j = boots_json(r, id, 0);
  const auto dt = std::chrono::steady_clock::now() - t0;
  writer.join();
  CHECK(dt < std::chrono::milliseconds(20));
  CHECK(j.find("\"busy\":") != std::string::npos);
  CHECK(j.find("\"busy\":0") == std::string::npos); // it said busy instead of waiting
  // and the writer does not wait for a reader either
  std::thread reader([&] {
    for (int i = 0; i < 2000; i++) {
      Record x;
      r.get(1, x);
    }
  });
  const auto t1 = std::chrono::steady_clock::now();
  for (int i = 0; i < 2000; i++)
    r.poll(Live{.now_ms = (uint32_t)i}, false);
  CHECK(std::chrono::steady_clock::now() - t1 < std::chrono::milliseconds(200));
  reader.join();
}

int main() {
  test_wraparound();
  test_corrupt_and_torn();
  test_failing_store_never_stops_boot();
  test_rtc_fold_and_summary();
  test_wear_day();
  test_end_bits();
  test_reply_size();
  test_reader_never_waits();
  if (g_fail) {
    std::printf("%d check(s) FAILED\n", g_fail);
    return 1;
  }
  std::printf("boot_record: all checks passed\n");
  return 0;
}
