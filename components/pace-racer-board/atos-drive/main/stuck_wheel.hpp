#pragma once

// A wheel stuck under a speed command (D58): how the hall speed loop treats a
// wheel that is asked to move and does not, so that it breaks away without
// storing a full torque ceiling in the integrator, and so that a stall clears
// itself once the master has stopped asking.
//
// The problem (2026-12-07 driving, 2026-12-04/06/08 stalls). In turns on the
// spot a wheel sat still for 1.1 to 2.0 s while commanded, then broke away
// past the command of that moment (2.47 rad/s against 1.35; 1.6 against 0.39).
// While the rotor is stuck the speed reference h_set keeps ramping to the
// command and the integrator climbs to the torque ceiling (30 A, folding to
// 15 A through the I^2t budget), so at breakaway the loop holds a full
// integrator and a large error. The right wheel also latched FAULT(STALL)
// three times in five days, each needing a laptop to clear.
//
// What this header decides (the FOC task applies it, atos_drive.cpp HALL_SPEED;
// hall feedback and the speed sub-mode only):
//
//   Stuck      motion wanted for no_step_s, and no hall step for no_step_s.
//              Wanted = the target and the ramped setpoint both above
//              min_target_rpm in the same direction (the setpoint too, so a
//              slow ramp from rest is not counted as stuck time). Ends on the
//              break_steps-th net hall step past where the wheel stuck, in
//              the commanded direction (BREAKAWAY), or when motion is no longer wanted in
//              that direction: the command fell to the threshold or reversed
//              (RELEASED).
//   Hold       while stuck the setpoint ramps to hold_rpm (or the target, if
//              smaller) in the commanded direction, not to the command. At
//              BREAKAWAY it ramps on from there, or from the measured speed if
//              that is higher, at the command's acceleration limit as
//              everywhere else: the error at breakaway is the hold speed.
//   Ramp       while stuck the integrator moves toward its clamp at ramp_a_s
//              instead of integrating the (now small) error, but only while
//              the wheel is no faster than the held setpoint (error in the
//              commanded direction or zero). A wheel that rolled back and now
//              recovers faster than the hold integrates its error as usual,
//              inside the stuck clamp, so the ramp never adds current to it.
//   Clamp      while stuck the integrator is clamped at min(amps, integ_amps);
//              moving, at amps as before.
//   Bleed      at BREAKAWAY and RELEASED the integrator is scaled once by keep.
//   Stall      the guard's "pushing" is judged against the clamp in force.
//
// Every parameter has an off value that makes it do nothing (Params{} is all
// off): with all of them off, update() never reports stuck, goal_rpm() is the
// target, integ_clamp() is amps and integrate() is the loop's own integration,
// so the loop is exactly what it was before D58 (tests/host_supervisor/
// test_stuck_wheel.cpp runs both and compares them tick for tick).
//
// Pure: no ESP-IDF. Host-tested in tests/host_supervisor/test_stuck_wheel.cpp,
// which also carries a plant model (a mass with static and kinetic friction on
// quantised hall steps) for the before/after breakaway numbers.

#include <algorithm>
#include <array>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>

#include "health.hpp"

namespace stuck {

/// The speed-loop side. Defaults are the off values.
struct Params {
  float no_step_s{0.0f};      ///< stuck after this long wanted without a hall step; 0 = off
  float min_target_rpm{0.0f}; ///< |target| above this is "motion wanted"
  float hold_rpm{0.0f};       ///< setpoint while stuck; 0 = keep ramping to the target
  float ramp_a_s{0.0f};       ///< integrator ramp while stuck, A/s; 0 = integrate the error
  float integ_amps{0.0f};     ///< integrator clamp while stuck, A; 0 = amps
  float keep{1.0f};           ///< integrator kept at BREAKAWAY / RELEASED; 1 = all
  int break_steps{1};         ///< net steps in the commanded direction = BREAKAWAY; 1 = first
  float overshoot_band_rpm{0.0f}; ///< overshoot_cap() band; 0 = no limiter
};

/// Net hall steps over a stall window that still count as "no motion" (a
/// hand-held wheel bounces). A breakaway must need more than this
/// (Params::break_steps), or a bouncing blocked wheel is bled every bounce and
/// the guard's window never closes.
inline constexpr int kStallNoMotionSteps = 2;

enum class Event : uint8_t {
  NONE = 0,
  STUCK = 1,     ///< became stuck this tick
  BREAKAWAY = 2, ///< stuck -> moving: break_steps net steps in the commanded direction
  RELEASED = 3,  ///< stuck, and the command fell to the threshold or reversed
};

/// Per-wheel stuck state. One instance, owned by the FOC task.
class Detector {
public:
  /// One speed-loop tick, before the setpoint ramps. `set_rpm` is the loop's
  /// setpoint as it stands, `steps` the hall step accumulator, `since_step_s`
  /// the time since its last validated transition (HallPoller::since_s()).
  Event update(const Params &p, float target_rpm, float set_rpm, int steps, float since_step_s,
               float dt) {
    const bool wanted = p.no_step_s > 0.0f && std::fabs(target_rpm) > p.min_target_rpm &&
                        std::fabs(set_rpm) > p.min_target_rpm && target_rpm * set_rpm > 0.0f;
    const int want = wanted ? (target_rpm > 0.0f ? 1 : -1) : 0;
    if (want != dir_) { // started, stopped or reversed: a new wanted run
      const Event ev = stuck_ ? Event::RELEASED : Event::NONE;
      stuck_ = false;
      dir_ = want;
      wanted_s_ = 0.0f;
      return ev;
    }
    if (dir_ == 0)
      return Event::NONE;
    wanted_s_ = std::min(wanted_s_ + dt, 1.0e4f);
    if (!stuck_) {
      if (wanted_s_ >= p.no_step_s && since_step_s >= p.no_step_s) {
        stuck_ = true;
        ref_steps_ = steps;
        stuck_s_ = 0.0f;
        return Event::STUCK;
      }
      return Event::NONE;
    }
    stuck_s_ = std::min(stuck_s_ + dt, 1.0e4f);
    if ((steps - ref_steps_) * dir_ >= std::max(p.break_steps, 1)) {
      stuck_ = false;
      return Event::BREAKAWAY;
    }
    return Event::NONE;
  }

  /// Not in the hall speed sub-mode (or entering HALL afresh): not stuck, no event.
  void reset() {
    stuck_ = false;
    dir_ = 0;
    wanted_s_ = 0.0f;
  }

  bool stuck() const { return stuck_; }
  int dir() const { return dir_; }
  /// Length of the current stuck episode, or of the last one once it ended.
  float stuck_s() const { return stuck_s_; }
  /// Hall steps in the commanded direction since the episode began.
  int progress(int steps) const { return (steps - ref_steps_) * (dir_ ? dir_ : 1); }

  /// Where the setpoint ramps to: the target, or the hold speed while stuck.
  float goal_rpm(const Params &p, float target_rpm) const {
    if (!stuck_ || p.hold_rpm <= 0.0f)
      return target_rpm;
    return (float)dir_ * std::min(std::fabs(target_rpm), p.hold_rpm);
  }

  /// The integrator's clamp in force: amps, or min(amps, integ_amps) while stuck.
  float integ_clamp(const Params &p, float amps) const {
    if (!stuck_ || p.integ_amps <= 0.0f)
      return amps;
    return std::min(amps, p.integ_amps);
  }

  /// This tick's integrator. ki = 0 is "integrator off" (held at 0) as before.
  /// While stuck with a ramp and the error in the commanded direction (or 0):
  /// toward dir * clamp at ramp_a_s. Otherwise, stuck or not, the loop's own
  /// ki * err integration. Either way inside +-integ_clamp().
  float integrate(const Params &p, float integ, float ki, float err_rpm, float amps,
                  float dt) const {
    if (ki <= 0.0f)
      return 0.0f;
    const float c = integ_clamp(p, amps);
    if (stuck_ && p.ramp_a_s > 0.0f && (float)dir_ * err_rpm >= 0.0f) {
      const float step = p.ramp_a_s * dt;
      return std::clamp(integ + std::clamp((float)dir_ * c - integ, -step, step), -c, c);
    }
    return std::clamp(integ + ki * err_rpm * dt, -c, c);
  }

  /// The D40 slew anti-windup puts back last tick's integrator. Last tick's
  /// value may sit above this tick's stuck clamp (the tick the wheel went
  /// stuck, or the ceiling folded), so it is clamped again here; moving, it is
  /// returned as is (as before D58). The bleed is applied before last tick's
  /// value is taken, so putting it back never undoes the bleed.
  float restore(const Params &p, float integ_prev, float amps) const {
    if (!stuck_)
      return integ_prev;
    const float c = integ_clamp(p, amps);
    return std::clamp(integ_prev, -c, c);
  }

  /// Setpoint at BREAKAWAY: the held setpoint, or the measured speed if the
  /// wheel already turns faster, never past the target. The ramp to the
  /// target goes on from there at the acceleration limit.
  float resume_rpm(float target_rpm, float rpm_meas, float set_rpm) const {
    const float d = (float)(dir_ ? dir_ : 1);
    return d * std::clamp(std::max(d * rpm_meas, d * set_rpm), 0.0f, std::fabs(target_rpm));
  }

private:
  bool stuck_{false};
  int dir_{0};
  int ref_steps_{0};
  float wanted_s_{0.0f};
  float stuck_s_{0.0f};
};

/// The hall stall guard (D36, revised D58), one FOC tick at a time: motion
/// wanted and the integrator past `frac` of the clamp in force for `window`
/// ticks, with at most 2 hall steps of net progress -> stalled. Same rule as
/// before D58; the clamp it is judged against is now an input.
class StallGuard {
public:
  bool update(bool wants_motion, float integ_abs, float clamp, float frac, int steps,
              int window_ticks) {
    const bool pushing = clamp > 0.0f && integ_abs >= frac * clamp;
    if (!(wants_motion && pushing)) {
      ticks_ = 0;
      return false;
    }
    if (ticks_ == 0)
      ref_steps_ = steps;
    if (++ticks_ < window_ticks)
      return false;
    ticks_ = 0; // next window
    last_progress_ = steps - ref_steps_;
    return std::abs(last_progress_) <= kStallNoMotionSteps;
  }
  void reset() { ticks_ = 0; }
  int ticks() const { return ticks_; }
  /// Net hall steps over the last window that closed.
  int last_progress() const { return last_progress_; }

private:
  int ticks_{0};
  int ref_steps_{0};
  int last_progress_{0};
};

// ---- Overshoot limiter (D58b) ---------------------------------------------------

/// Driving torque past the wheel's own setpoint (hall speed sub-mode). A wheel
/// that breaks free of stiction, or any wheel running ahead of its setpoint,
/// gets no more driving torque once its measured speed is past |set_rpm| +
/// band in its direction of motion: full up to set + band, linear to zero at
/// set + 2 band. Only driving torque (iq in the direction of motion) is
/// scaled, and never below zero: torque that opposes motion (braking, a
/// downhill hold, a reversal) and a wheel at rest are untouched, and the
/// limiter never brakes by itself. The first band is a deadband over the
/// speed estimate's ripple, so a wheel tracking its setpoint never sees it.
/// band <= 0: off (iqref returned as is).
inline float overshoot_cap(float iqref, float set_rpm, float rpm_meas, float band) {
  if (band <= 0.0f || iqref * rpm_meas <= 0.0f)
    return iqref; // off, at rest, or torque against motion
  const float d = rpm_meas > 0.0f ? 1.0f : -1.0f;
  const float past = d * rpm_meas - std::max(d * set_rpm, 0.0f) - band;
  if (past <= 0.0f)
    return iqref;
  return iqref * std::max(0.0f, 1.0f - past / band);
}

// ---- Supervisor side: a STALL fault that clears itself ------------------------

/// Defaults are the off values: never clears by itself, every stall latches.
struct ClearPolicy {
  uint32_t clear_ms{0};    ///< "stop" commanded this long -> DISARMED; 0 = latch as before
  uint32_t latch_count{1}; ///< this many stalls inside window_ms latch for real
  uint32_t window_ms{60000};
};

inline constexpr size_t kMaxLatchCount = 8;

/// When a STALL fault may clear itself. Times in microseconds, any epoch.
class StallLatch {
public:
  /// A stall fault was entered. True = this one latches (a CLEAR_FAULT is
  /// needed, as before D58): auto-clear is off, or it is the latch_count-th
  /// stall inside window_ms.
  bool on_trip(const ClearPolicy &p, int64_t now_us) {
    stop_since_us_ = -1;
    if (p.clear_ms == 0 || p.latch_count <= 1)
      return true;
    uint32_t recent = 1; // this one
    for (const int64_t t : trips_)
      if (t != kNever && now_us - t < (int64_t)p.window_ms * 1000)
        recent++; // cppcheck-suppress useStlAlgorithm ; 8 entries, kept like soft_starts_
    trips_[next_] = now_us;
    next_ = (next_ + 1) % trips_.size();
    return recent >= p.latch_count;
  }

  /// Each supervisor tick while in a self-clearing STALL fault. `stop` = the
  /// newest command is fresh and asks for no motion. True once that has held
  /// continuously for clear_ms.
  bool tick(const ClearPolicy &p, bool stop, int64_t now_us) {
    if (!stop) {
      stop_since_us_ = -1;
      return false;
    }
    if (stop_since_us_ < 0)
      stop_since_us_ = now_us;
    return now_us - stop_since_us_ >= (int64_t)p.clear_ms * 1000;
  }

private:
  static constexpr int64_t kNever = INT64_MIN / 2;
  std::array<int64_t, kMaxLatchCount> trips_ = [] {
    std::array<int64_t, kMaxLatchCount> a{};
    a.fill(kNever);
    return a;
  }();
  size_t next_{0};
  int64_t stop_since_us_{-1};
};

// ---- Evidence: what the wheel was doing at each breakaway and stall trip -------

/// One moment, written by the FOC task. 36 B.
struct Snap {
  uint32_t boot{0};     ///< boot number since power-on (RTC boot counter) it was taken in
  uint32_t t_ms{0};     ///< uptime
  float cmd_rpm{0};     ///< commanded target
  float set_rpm{0};     ///< h_set, the loop's ramped setpoint (before any reset)
  float integ_a{0};     ///< speed-loop integrator (before any bleed)
  float iq_a{0};        ///< last iq reference out of the hall drive
  float amps{0};        ///< torque ceiling in force (A)
  uint32_t stuck_ms{0}; ///< length of the stuck episode (0 if the wheel was not stuck)
  int32_t steps{0};     ///< hall steps of progress: in the episode (breakaway), the window (stall)
};
static_assert(sizeof(Snap) == 36);

struct Counts {
  uint32_t stuck{0};    ///< stuck episodes begun
  uint32_t brk{0};      ///< stuck -> moving
  uint32_t released{0}; ///< stuck, then the command dropped or reversed
  uint32_t trip{0};     ///< stall guard trips (FAULT(STALL) raised)
};

struct EvidenceCopy {
  bool valid{false};
  Counts counts;
  Snap trip; ///< the last stall trip
  Snap brk;  ///< the last breakaway
};

/// Seqlocked words, single writer (the FOC task), any number of readers. Lives
/// in RTC memory (survives every reset but a power-on); begin() at boot keeps
/// it if it checks out, else zeroes it. Stored word by word through relaxed
/// atomics like FocState, so a torn read is discarded, never undefined.
class Evidence {
public:
  static constexpr uint32_t kMagic = 0x57C0D058u; ///< "stuck", layout 1 (D58)
  static constexpr size_t kWords = (sizeof(Counts) + 2 * sizeof(Snap)) / 4;

  /// At boot, before the FOC task runs. A power-on starts afresh (RTC memory
  /// is arbitrary then), as does a bad magic or a write cut short by the
  /// reset. True if last boot's evidence was kept.
  bool begin(bool power_on) {
    if (!power_on && magic_.load(std::memory_order_relaxed) == kMagic &&
        (seq_.load(std::memory_order_relaxed) & 1u) == 0)
      return true;
    for (auto &w : words_)
      w.store(0, std::memory_order_relaxed);
    seq_.store(0, std::memory_order_relaxed);
    magic_.store(kMagic, std::memory_order_relaxed);
    return false;
  }

  void count(uint32_t Counts::*field) {
    Payload p = load_unlocked();
    p.counts.*field += 1;
    store(p);
  }
  void breakaway(const Snap &s) {
    Payload p = load_unlocked();
    p.counts.brk += 1;
    p.brk = s;
    store(p);
  }
  void stall(const Snap &s) {
    Payload p = load_unlocked();
    p.counts.trip += 1;
    p.trip = s;
    store(p);
  }

  EvidenceCopy read() const {
    EvidenceCopy out;
    if (magic_.load(std::memory_order_relaxed) != kMagic)
      return out;
    uint32_t w[kWords];
    uint32_t before, after;
    int tries = 0;
    do {
      before = seq_.load(std::memory_order_acquire);
      for (size_t i = 0; i < kWords; i++)
        w[i] = words_[i].load(std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_acquire);
      after = seq_.load(std::memory_order_relaxed);
    } while (((before & 1u) || before != after) && ++tries < 1000);
    if ((before & 1u) || before != after)
      return out; // the writer never let go: report nothing rather than a torn copy
    Payload p;
    std::memcpy(&p, w, sizeof(p));
    out.valid = true;
    out.counts = p.counts;
    out.trip = p.trip;
    out.brk = p.brk;
    return out;
  }

private:
  struct Payload {
    Counts counts;
    Snap trip, brk;
  };
  static_assert(sizeof(Payload) == kWords * 4);

  /// The writer's own view: it is the only writer, so no retry is needed.
  Payload load_unlocked() const {
    uint32_t w[kWords];
    for (size_t i = 0; i < kWords; i++)
      w[i] = words_[i].load(std::memory_order_relaxed);
    Payload p;
    std::memcpy(&p, w, sizeof(p));
    return p;
  }
  void store(const Payload &p) {
    uint32_t w[kWords];
    std::memcpy(w, &p, sizeof(p));
    const uint32_t v = seq_.load(std::memory_order_relaxed);
    seq_.store(v + 1, std::memory_order_relaxed); // odd: write in progress
    std::atomic_thread_fence(std::memory_order_release);
    for (size_t i = 0; i < kWords; i++)
      words_[i].store(w[i], std::memory_order_relaxed);
    seq_.store(v + 2, std::memory_order_release);
  }

  std::atomic<uint32_t> magic_{0};
  std::atomic<uint32_t> seq_{0};
  std::array<std::atomic<uint32_t>, kWords> words_{};
};

// ---- PACE?stuck -------------------------------------------------------------------

/// Supervisor-side counters (drive_supervisor.hpp).
struct SupCounts {
  uint32_t faults{0};      ///< FAULT(STALL) entered
  uint32_t auto_clears{0}; ///< cleared by themselves after a stop
  uint32_t latched{0};     ///< latched for real (auto-clear off, or the latch_count-th)
};

/// Peak of the estimated supply power per wheel, W (D59): 1.5 x (vd.id +
/// vq.iq), the dq power with this firmware's amplitude-invariant Clarke, so
/// motor-side only (no bridge losses). Sampled by the supervisor at 100 Hz from
/// the loop's last values, so a peak shorter than 10 ms can be missed. Supply
/// current is not measured anywhere; this is the nearest the board has.
/// Regeneration (negative) is not tracked. 8 bytes.
class SupplyPeak {
public:
  struct Pair {
    float boot_w{0}; ///< since boot
    float read_w{0}; ///< since the last take()
  };
  void sample(float vd, float id, float vq, float iq) {
    const float p = 1.5f * (vd * id + vq * iq);
    if (!(p > 0.0f)) // regeneration, zero or NaN
      return;
    boot_w_ = std::max(boot_w_, p);
    read_w_ = std::max(read_w_, p);
  }
  /// Both peaks; restarts the since-read one.
  Pair take() {
    const Pair r{boot_w_, read_w_};
    read_w_ = 0.0f;
    return r;
  }

private:
  float boot_w_{0}, read_w_{0};
};

struct Report {
  health::Identity id;
  Params params;
  ClearPolicy clear;
  float stall_window_s{0};
  float max_a{0};          ///< the drive ceiling in force with torque_limit 0 (D59)
  SupplyPeak::Pair supply; ///< estimated supply power peaks, W (D59)
  uint32_t boot{0}; ///< this boot's number since power-on
  bool stuck_now{false};
  EvidenceCopy ev;
  SupCounts sup;
};

inline void append_snap(std::string &s, const char *key, const Snap &n) {
  health::appendf(s,
                  ",\"%s\":{\"boot\":%" PRIu32 ",\"t_ms\":%" PRIu32
                  ",\"cmd_rpm\":%.1f,\"set_rpm\":%.1f,\"integ_a\":%.2f,\"iq_a\":%.2f",
                  key, n.boot, n.t_ms, (double)n.cmd_rpm, (double)n.set_rpm, (double)n.integ_a,
                  (double)n.iq_a);
  health::appendf(s, ",\"amps\":%.1f,\"stuck_ms\":%" PRIu32 ",\"steps\":%" PRId32 "}",
                  (double)n.amps, n.stuck_ms, n.steps);
}

/// {"reply":"stuck",...,"params":{..},"count":{..},"supply_w":{..},"trip":{..},"brk":{..}}.
/// Floats are bounded in the firmware (rpm by kMaxRpm, amps by the ceiling);
/// test_health-style worst case in test_stuck_wheel.cpp.
inline std::string stuck_json(const Report &r) {
  std::string s;
  s.reserve(900);
  health::append_identity(s, "stuck", r.id);
  health::appendf(s,
                  ",\"params\":{\"no_step_ms\":%" PRIu32 ",\"min_rpm\":%.1f,\"hold_rpm\":%.1f"
                  ",\"ramp_a_s\":%.1f,\"integ_a\":%.1f,\"keep\":%.2f,\"stall_s\":%.2f"
                  ",\"max_a\":%.1f",
                  (uint32_t)std::lround(r.params.no_step_s * 1000.0f),
                  (double)r.params.min_target_rpm, (double)r.params.hold_rpm,
                  (double)r.params.ramp_a_s, (double)r.params.integ_amps, (double)r.params.keep,
                  (double)r.stall_window_s, (double)r.max_a);
  health::appendf(s,
                  ",\"clear_ms\":%" PRIu32 ",\"latch\":%" PRIu32 ",\"latch_window_s\":%" PRIu32
                  "},\"boot\":%" PRIu32 ",\"stuck_now\":%d,\"valid\":%d",
                  r.clear.clear_ms, r.clear.latch_count, r.clear.window_ms / 1000, r.boot,
                  r.stuck_now ? 1 : 0, r.ev.valid ? 1 : 0);
  health::appendf(s,
                  ",\"count\":{\"stuck\":%" PRIu32 ",\"brk\":%" PRIu32 ",\"released\":%" PRIu32
                  ",\"trip\":%" PRIu32 ",\"faults\":%" PRIu32 ",\"auto_clear\":%" PRIu32
                  ",\"latched\":%" PRIu32 "}",
                  r.ev.counts.stuck, r.ev.counts.brk, r.ev.counts.released, r.ev.counts.trip,
                  r.sup.faults, r.sup.auto_clears, r.sup.latched);
  // Bounded for the reply buffer: the firmware's |v| and |i| give a few kW.
  const auto watts = [](float w) { return (double)std::clamp(w, 0.0f, 99999.0f); };
  health::appendf(s, ",\"supply_w\":{\"boot\":%.0f,\"read\":%.0f}", watts(r.supply.boot_w),
                  watts(r.supply.read_w));
  append_snap(s, "trip", r.ev.trip);
  append_snap(s, "brk", r.ev.brk);
  s += "}";
  return s;
}

} // namespace stuck
