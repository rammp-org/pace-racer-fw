// Host test for the ethernet console's stdout ring and its in-place LOG frame
// (log_ring.hpp): a fixed amount of memory whatever is printed, the latest
// bytes kept when it overflows, the loss counted, and frames byte for byte
// what espp::stream_frame::build_frame() makes.

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "log_ring.hpp"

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
  no_buffer_drops_everything_and_says_so();
  a_frame_is_espps();
  if (g_fail) {
    std::printf("log_ring: %d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("log_ring: all checks passed\n");
  return 0;
}
