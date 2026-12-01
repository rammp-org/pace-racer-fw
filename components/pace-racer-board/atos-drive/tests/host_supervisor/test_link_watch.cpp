// Host test for the RTPS rebuild backstop (link_watch.hpp, D47): silence
// thresholds, the discovery grace, backoff growth and reset, the hold-down,
// and that it never acts while the drive could be under command.

#include <cstdio>
#include <vector>

#include "link_watch.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

using linkwatch::Decision;
using linkwatch::Input;
using linkwatch::Watch;
using rammp::BoardState;

namespace {

// A link that ticks at 50 Hz like Link::tick. The participant is up unless
// told otherwise; after a REBUILD it is down until the hold-down has passed,
// as Link does it.
struct Sim {
  Watch w;
  uint32_t now{1000};
  uint32_t rx{0};
  bool up{true};
  BoardState state{BoardState::FAULT};
  bool console{false};
  bool heap{true};
  std::vector<uint32_t> rebuild_at;
  int n{0};
  Decision last{Decision::WAIT};

  Decision tick() {
    if (!up && !w.holding_down(now))
      up = true; // Link brings it back once the hold has passed
    last = w.step(Input{now, rx, up, state, console, heap});
    if (last == Decision::REBUILD) {
      rebuild_at.push_back(now);
      n++;
      up = false;
    }
    now += 20;
    return last;
  }
  void run_ms(uint32_t ms, bool commands = false) {
    for (uint32_t t = 0; t < ms; t += 20) {
      if (commands)
        rx++;
      tick();
    }
  }
};

} // namespace

int main() {
  // drive_stopped: the gate.
  CHECK(!linkwatch::drive_stopped(BoardState::ARMED, false));
  CHECK(!linkwatch::drive_stopped(BoardState::SAFE_STOPPING, false));
  CHECK(linkwatch::drive_stopped(BoardState::HOLDING, false));
  CHECK(linkwatch::drive_stopped(BoardState::FAULT, false));
  CHECK(linkwatch::drive_stopped(BoardState::DISARMED, false));
  CHECK(!linkwatch::drive_stopped(BoardState::DISARMED, true)); // console run on the bench

  // 1. Commands flowing: never rebuilds.
  {
    Sim s;
    s.state = BoardState::ARMED;
    s.run_ms(120000, true);
    CHECK(s.n == 0);
    CHECK(s.w.rebuilds() == 0);
  }

  // 2. Commands stop (the chair, 2026-12-01: the MIB rebooted, the board in
  //    FAULT(WATCHDOG) holding). First rebuild at 3 s of silence, not before.
  {
    Sim s;
    s.run_ms(5000, true);
    const uint32_t last_cmd = s.now - 20;
    s.run_ms(2900);
    CHECK(s.n == 0);
    s.run_ms(200);
    CHECK(s.n == 1);
    CHECK(s.rebuild_at[0] - last_cmd >= 3000 && s.rebuild_at[0] - last_cmd <= 3040);
    // Down for the hold, then up.
    CHECK(s.w.holding_down(s.rebuild_at[0] + 14980));
    CHECK(!s.w.holding_down(s.rebuild_at[0] + 15000));
  }

  // 3. MIB off for good: backoff 3 s, then max(6, grace 10) = 10 s, 12, 24,
  //    48, 60, 60 ... of silence, each counted from the participant coming
  //    back up after its 15 s hold.
  {
    Sim s;
    s.run_ms(2000, true);
    s.run_ms(20 * 60 * 1000);
    const uint32_t want_silence[] = {10000, 12000, 24000, 48000, 60000, 60000, 60000};
    CHECK(s.n >= 8);
    for (int i = 0; i < 7 && i + 1 < s.n; i++) {
      const uint32_t gap = s.rebuild_at[i + 1] - s.rebuild_at[i];
      const uint32_t want = 15000 + want_silence[i];
      if (!(gap >= want && gap <= want + 60))
        std::printf("  rebuild %d -> %d: %u ms, want %u\n", i, i + 1, gap, want);
      CHECK(gap >= want && gap <= want + 60);
    }
    // ~75 s per rebuild once at the ceiling: 20 min holds a bounded count.
    CHECK(s.n <= 20);
    CHECK(s.w.rebuilds() == (uint32_t)s.n);
  }

  // 4. Backoff resets once commands flow again.
  {
    Sim s;
    s.run_ms(1000, true);
    s.run_ms(3 * 60 * 1000); // several rebuilds, backoff at the ceiling
    CHECK(s.n >= 4);
    CHECK(s.w.threshold_ms() == 60000);
    while (!s.up)
      s.tick();
    s.run_ms(1000, true); // the MIB is back
    CHECK(s.w.threshold_ms() == 3000);
    const int before = s.n;
    const uint32_t last_cmd = s.now - 20;
    s.run_ms(3100);
    CHECK(s.n == before + 1);
    CHECK(s.rebuild_at[before] - last_cmd >= 3000 && s.rebuild_at[before] - last_cmd <= 3040);
  }

  // 5. Never while armed or safe-stopping, however long the silence; acts
  //    as soon as the supervisor is stopped.
  {
    Sim s;
    s.state = BoardState::ARMED; // (cannot happen: the watchdog fires at 200 ms)
    s.run_ms(1000, true);
    s.run_ms(30000);
    CHECK(s.n == 0);
    CHECK(s.last == Decision::HELD_DRIVE);
    s.state = BoardState::SAFE_STOPPING;
    s.run_ms(10000);
    CHECK(s.n == 0);
    s.state = BoardState::HOLDING;
    s.tick();
    CHECK(s.n == 1);
  }

  // 6. Never while a console command drives a disarmed board.
  {
    Sim s;
    s.state = BoardState::DISARMED;
    s.console = true;
    s.run_ms(1000, true);
    s.run_ms(30000);
    CHECK(s.n == 0);
    s.console = false;
    s.tick();
    CHECK(s.n == 1);
  }

  // 7. Heap short: held, no backoff spent; acts once the heap is back.
  {
    Sim s;
    s.heap = false;
    s.run_ms(1000, true);
    s.run_ms(10000);
    CHECK(s.n == 0);
    CHECK(s.last == Decision::HELD_HEAP);
    CHECK(s.w.threshold_ms() == 3000);
    s.heap = true;
    s.tick();
    CHECK(s.n == 1);
  }

  // 8. A participant that has heard nothing since it came up (boot, new
  //    lease, after a rebuild) gets the 10 s discovery grace, not 3 s.
  {
    Sim s;
    s.run_ms(9900);
    CHECK(s.n == 0);
    s.run_ms(200);
    CHECK(s.n == 1);
  }

  // 9. The clock only runs while the participant is up: a lease lost for a
  //    minute (or an OTA suspend) is not silence.
  {
    Sim s;
    s.run_ms(1000, true);
    s.up = false;
    for (int i = 0; i < 3000; i++) { // 60 s down, Link-style: stays down
      s.last = s.w.step(Input{s.now, s.rx, false, s.state, false, true});
      s.now += 20;
    }
    CHECK(s.n == 0);
    CHECK(s.w.silence_ms(s.now) == 0);
    s.up = true;
    s.run_ms(9900);
    CHECK(s.n == 0); // came up, heard nothing: grace
    s.run_ms(200);
    CHECK(s.n == 1);
  }

  // 10. A command just after a rebuild's hold (the fix worked) resets the
  //     backoff; the next silence gets 3 s again.
  {
    Sim s;
    s.run_ms(1000, true);
    s.run_ms(3100);
    CHECK(s.n == 1);
    while (!s.up)
      s.tick();
    s.run_ms(2000); // discovery
    s.run_ms(500, true);
    CHECK(s.n == 1);
    CHECK(s.w.threshold_ms() == 3000);
  }

  // 11. Clock wrap (uint32 ms, 49.7 days).
  {
    Sim s;
    s.now = 0xFFFFFFFFu - 2000;
    s.run_ms(1000, true);
    s.run_ms(2900);
    CHECK(s.n == 0);
    s.run_ms(200);
    CHECK(s.n == 1);
    CHECK(s.w.holding_down(s.rebuild_at[0] + 100));
  }

  std::printf("%s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
