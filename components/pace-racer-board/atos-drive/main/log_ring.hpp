#pragma once

// The ethernet console's stdout mirror, as bytes in a fixed ring.
//
// EthLink used to queue one heap-allocated LOG frame per stdout write, capped
// at 16 KB of frame bytes. stdout is unbuffered, so a write can be one byte: a
// 14-byte frame, about 32 B of heap with its block header and its deque slot,
// which makes the "16 KB" cap 1,170 allocations and about 38 KB. A second
// queue filled while the first was being sent, and a client that had stopped
// reading held both for 2 s per queued frame. drive_left's core dump of
// 2026-12-02 has at least 505 such frames queued when a 1472 B allocation
// failed (wheel-coredumps.md, section 4).
//
// Here the printing task copies its bytes into a ring EthLink holds as a
// member for its whole life, and allocates nothing. When the ring is full the oldest bytes go: a
// console shows the latest output, and the count of bytes lost says so
// (PACE?health console.log_dropped). EthLink's own task takes the bytes out
// up to kChunk at a time and frames them in place (seal_frame), so many small
// writes leave as one frame and one TCP segment.
//
// Pure, no espp and no IDF: host-tested in tests/host_supervisor/test_log_ring.cpp.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace logring {

class Ring {
public:
  /// Use `buf` (cap bytes) from now on. nullptr = no room: every byte pushed
  /// counts as dropped. Whatever was queued is forgotten.
  void attach(uint8_t *buf, size_t cap) {
    buf_ = buf;
    cap_ = buf ? cap : 0;
    head_ = size_ = 0;
  }
  /// Stop using the buffer and hand it back to the caller.
  uint8_t *detach() {
    uint8_t *b = buf_;
    attach(nullptr, 0);
    return b;
  }

  /// Append, dropping the oldest bytes to make room (and the front of `in` if
  /// it alone is longer than the ring).
  void push(std::span<const uint8_t> in) {
    if (in.size() > cap_) {
      dropped_ += (uint32_t)(in.size() - cap_);
      in = in.last(cap_);
    }
    if (in.empty())
      return;
    if (const size_t over = size_ + in.size() > cap_ ? size_ + in.size() - cap_ : 0) {
      head_ = (head_ + over) % cap_;
      size_ -= over;
      dropped_ += (uint32_t)over;
    }
    const size_t at = (head_ + size_) % cap_;
    const size_t first = std::min(in.size(), cap_ - at);
    std::memcpy(buf_ + at, in.data(), first);
    std::memcpy(buf_, in.data() + first, in.size() - first);
    size_ += in.size();
    peak_ = std::max<uint32_t>(peak_, (uint32_t)size_);
  }

  /// Take the oldest bytes out, as many as fit in `out`. Returns how many.
  size_t pop(std::span<uint8_t> out) {
    const size_t n = std::min(out.size(), size_);
    if (n == 0)
      return 0;
    const size_t first = std::min(n, cap_ - head_);
    std::memcpy(out.data(), buf_ + head_, first);
    std::memcpy(out.data() + first, buf_, n - first);
    head_ = (head_ + n) % cap_;
    size_ -= n;
    return n;
  }

  size_t size() const { return size_; }
  size_t capacity() const { return cap_; }
  /// Bytes lost since boot: pushed out by newer ones, or pushed with no buffer.
  uint32_t dropped() const { return dropped_; }
  /// The most bytes ever waiting, since boot.
  uint32_t peak() const { return peak_; }

private:
  uint8_t *buf_{nullptr};
  size_t cap_{0}, head_{0}, size_{0};
  uint32_t dropped_{0}, peak_{0};
};

// ---- one espp stream_frame, built in place ------------------------------------
//
// espp::stream_frame::build_frame() returns a new vector per frame, and with
// exceptions off a failed allocation is an abort(). The layout it writes
// (stream_frame.hpp, version 1, no correlation id):
//   'T' 'O' | flags | module | type | payload length u32 LE | payload | CRC-32 LE
// with the CRC (zlib's, reflected 0xEDB88320) over everything before it.
// EthLink static_asserts the sizes, magic and version against espp's.

inline constexpr size_t kFrameHeader = 9;
inline constexpr size_t kFrameCrc = 4;
inline constexpr uint16_t kFrameMagic = 0x4F54;
inline constexpr uint8_t kFrameVersion = 1;

inline uint32_t crc32(const uint8_t *data, size_t len) {
  uint32_t crc = ~0u;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++)
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
  }
  return ~crc;
}

/// Frame the payload_len bytes already at frame + kFrameHeader: the header in
/// front of them, the CRC behind. `frame` has room for kFrameHeader +
/// payload_len + kFrameCrc. Returns the frame's length.
inline size_t seal_frame(uint8_t *frame, size_t payload_len, uint8_t flags, uint8_t module,
                         uint8_t type) {
  frame[0] = (uint8_t)(kFrameMagic & 0xFF);
  frame[1] = (uint8_t)(kFrameMagic >> 8);
  frame[2] = flags;
  frame[3] = module;
  frame[4] = type;
  for (int i = 0; i < 4; i++)
    frame[5 + i] = (uint8_t)(payload_len >> (8 * i));
  const size_t body = kFrameHeader + payload_len;
  const uint32_t crc = crc32(frame, body);
  for (int i = 0; i < 4; i++)
    frame[body + i] = (uint8_t)(crc >> (8 * i));
  return body + kFrameCrc;
}

} // namespace logring
