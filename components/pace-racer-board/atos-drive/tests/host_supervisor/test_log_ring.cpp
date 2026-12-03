// Host test for the ethernet console's stdout ring and its in-place LOG frame
// (log_ring.hpp): a fixed amount of memory whatever is printed, the latest
// bytes kept when it overflows, the loss counted, and frames byte for byte
// what espp::stream_frame::build_frame() makes.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include "log_ring.hpp"

// Every allocation of the test process is counted, so a test can show that a
// stretch of code made none.
static unsigned long g_allocs = 0;
void *operator new(std::size_t n) {
  g_allocs++;
  if (void *p = std::malloc(n ? n : 1))
    return p;
  std::abort();
}
void *operator new[](std::size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t) noexcept { std::free(p); }

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

static std::span<const uint8_t> bytes(const std::string &s) {
  return {reinterpret_cast<const uint8_t *>(s.data()), s.size()};
}

static std::string drain(logring::Ring &r, size_t chunk = 7) {
  std::string out;
  std::vector<uint8_t> buf(chunk);
  for (size_t n; (n = r.pop(buf)) != 0;)
    out.append(reinterpret_cast<const char *>(buf.data()), n);
  return out;
}

static void what_goes_in_comes_out_in_order() {
  uint8_t mem[16];
  logring::Ring r;
  r.attach(mem, sizeof(mem));
  r.push(bytes("hello "));
  r.push(bytes("wheel"));
  CHECK(r.size() == 11);
  CHECK(drain(r) == "hello wheel");
  CHECK(r.size() == 0 && r.dropped() == 0 && r.peak() == 11);
  // Across the end of the buffer, many times over.
  std::string all, got;
  for (int i = 0; i < 200; i++) {
    const std::string line = "line " + std::to_string(i) + "\n";
    r.push(bytes(line));
    all += line;
    got += drain(r, 5);
  }
  CHECK(got == all);
  CHECK(r.dropped() == 0);
}

static void a_full_ring_keeps_the_latest_and_counts_the_rest() {
  uint8_t mem[8];
  logring::Ring r;
  r.attach(mem, sizeof(mem));
  r.push(bytes("abcdef"));
  r.push(bytes("ghij")); // two over: "ab" go
  CHECK(r.size() == 8 && r.dropped() == 2);
  CHECK(drain(r) == "cdefghij");
  // One write longer than the ring: its tail stays.
  r.push(bytes("0123456789ABC"));
  CHECK(r.dropped() == 2 + 5);
  CHECK(drain(r) == "56789ABC");
  CHECK(r.peak() == 8);
}

static void one_byte_writes_cost_what_long_ones_do() {
  // The stdout of the crash: thousands of one-byte writes and nobody reading.
  // The ring is the only memory there is, so there is nothing to grow.
  static uint8_t mem[8192];
  logring::Ring r;
  r.attach(mem, sizeof(mem));
  std::string all;
  for (int i = 0; i < 50000; i++) {
    const char c = (char)('a' + i % 26);
    r.push({reinterpret_cast<const uint8_t *>(&c), 1});
    all.push_back(c);
  }
  CHECK(r.size() == sizeof(mem));
  CHECK(r.dropped() == 50000 - sizeof(mem));
  CHECK(drain(r, 1024) == all.substr(all.size() - sizeof(mem)));
}

static void ten_thousand_characters_and_no_client_draining() {
  // The 2026-12-02 crash, on the firmware's own sizes: a client is connected
  // and takes nothing, and the wheel prints 10,000 characters one write each
  // (141 pool-limit lines of 71). The old queue took about 32 B of heap per
  // character. Here the memory is the 4096 B the ring was given, no more: no
  // allocation is made, nothing is written outside it, the last 4096
  // characters are kept and the 5,904 lost are counted.
  constexpr size_t kCap = 4096, kGuard = 64, kChars = 10000;
  static uint8_t mem[kGuard + kCap + kGuard];
  std::memset(mem, 0xA5, sizeof(mem));
  std::string all;
  for (size_t i = 0; i < kChars; i++)
    all.push_back(i % 71 == 70 ? '\n' : (char)('!' + i % 90));
  logring::Ring r;
  r.attach(mem + kGuard, kCap);
  const unsigned long allocs_before = g_allocs;
  size_t most = 0;
  for (size_t i = 0; i < kChars; i++) {
    r.push({reinterpret_cast<const uint8_t *>(&all[i]), 1});
    most = std::max(most, r.size());
  }
  const unsigned long push_allocs = g_allocs - allocs_before;
  CHECK(push_allocs == 0);
  CHECK(most == kCap && r.size() == kCap && r.capacity() == kCap);
  CHECK(r.peak() == kCap);
  CHECK(r.dropped() == kChars - kCap);
  bool guards_intact = true;
  for (size_t i = 0; i < kGuard; i++)
    guards_intact = guards_intact && mem[i] == 0xA5 && mem[kGuard + kCap + i] == 0xA5;
  CHECK(guards_intact);
  // The same 10,000 as whole lines (stdout is line-buffered on the board).
  logring::Ring lines;
  static uint8_t mem2[kCap];
  lines.attach(mem2, kCap);
  const unsigned long allocs_lines = g_allocs;
  for (size_t at = 0; at < kChars; at += 71)
    lines.push({reinterpret_cast<const uint8_t *>(all.data() + at), std::min<size_t>(71, kChars - at)});
  CHECK(g_allocs == allocs_lines);
  CHECK(lines.size() == kCap && lines.dropped() == kChars - kCap);
  // What a client that starts reading now gets: the latest 4096, in order,
  // in LOG frames of at most 1024 bytes, framed in a fixed buffer.
  static uint8_t frame[logring::kFrameHeader + 1024 + logring::kFrameCrc];
  std::string got;
  int frames = 0;
  for (size_t n; (n = r.pop({frame + logring::kFrameHeader, 1024})) != 0; frames++) {
    const size_t len = logring::seal_frame(frame, n, 0x11, 0x10, 0x82);
    CHECK(len == logring::kFrameHeader + n + logring::kFrameCrc);
    got.append(reinterpret_cast<const char *>(frame + logring::kFrameHeader), n);
  }
  CHECK(frames == 4);
  CHECK(got == all.substr(kChars - kCap));
  CHECK(drain(lines, 1024) == all.substr(kChars - kCap));
  std::printf("log_ring: 10000 one-character writes, no reader: ring %zu B, most held %zu B, "
              "dropped %u, allocations %lu\n",
              kCap, most, (unsigned)(kChars - kCap), push_allocs);
}

static void no_buffer_drops_everything_and_says_so() {
  logring::Ring r;
  r.push(bytes("nobody home"));
  CHECK(r.size() == 0 && r.dropped() == 11);
  uint8_t out[4];
  CHECK(r.pop(out) == 0);
  // A session ends: its bytes are forgotten, the counters are since boot.
  uint8_t mem[8];
  r.attach(mem, sizeof(mem));
  r.push(bytes("abc"));
  CHECK(r.detach() == mem);
  CHECK(r.size() == 0 && r.capacity() == 0 && r.dropped() == 11 && r.peak() == 3);
  r.push(bytes("xy"));
  CHECK(r.dropped() == 13);
}

static void a_frame_is_espps() {
  CHECK(logring::crc32(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0xCBF43926u);
  // espp::stream_frame::build_frame(true, 0x10, 0x82, "atos\n") from espp
  // 1.4.3's stream_frame.hpp (flags 0x11 = version 1, reply).
  const uint8_t want[] = {0x54, 0x4F, 0x11, 0x10, 0x82, 0x05, 0x00, 0x00, 0x00,
                          0x61, 0x74, 0x6F, 0x73, 0x0A, 0xF4, 0xA6, 0x8E, 0x03};
  uint8_t frame[logring::kFrameHeader + 5 + logring::kFrameCrc];
  std::memcpy(frame + logring::kFrameHeader, "atos\n", 5);
  CHECK(logring::seal_frame(frame, 5, 0x11, 0x10, 0x82) == sizeof(want));
  CHECK(std::memcmp(frame, want, sizeof(want)) == 0);
  // No payload: header and CRC.
  uint8_t empty[logring::kFrameHeader + logring::kFrameCrc];
  CHECK(logring::seal_frame(empty, 0, 0x11, 0x10, 0x81) == 13);
  CHECK(empty[5] == 0 && empty[8] == 0);
  uint32_t crc = 0;
  std::memcpy(&crc, empty + 9, 4); // little-endian host, as the board is
  CHECK(crc == logring::crc32(empty, 9));
}

int main() {
  what_goes_in_comes_out_in_order();
  a_full_ring_keeps_the_latest_and_counts_the_rest();
  one_byte_writes_cost_what_long_ones_do();
  ten_thousand_characters_and_no_client_draining();
  no_buffer_drops_everything_and_says_so();
  a_frame_is_espps();
  if (g_fail) {
    std::printf("log_ring: %d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("log_ring: all checks passed\n");
  return 0;
}
