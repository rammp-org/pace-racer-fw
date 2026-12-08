// Host test for the stuck-wheel rules (stuck_wheel.hpp, D58), built with the
// hub20 constants: the detector, the setpoint hold, the integrator ramp, clamp
// and bleed, the stall guard, the evidence store and PACE?stuck; then a plant
// simulation that runs the HALL_SPEED loop of atos_drive.cpp tick for tick
// against a wheel with static and kinetic friction on quantised hall steps,
// once with every D58 constant at its off value (the loop before D58) and once
// with the hub20 values.
//
// THE SIMULATION IS A MODEL, NOT A MEASUREMENT. The plant is one wheel with an
// effective inertia and Coulomb friction (static > kinetic); the chair, the
// other wheel, tyre scrub, cogging and the MIB's planner are not in it. Its
// numbers compare the two loops on the same plant; they do not predict the
// chair.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "foc_math.hpp"
#include "motor_params.hpp"
#include "rest_hold.hpp"
#include "stuck_wheel.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

using stuck::Detector;
using stuck::Event;
using stuck::Params;

// The firmware's: atos_drive.cpp kStuck, from the hub20 motor_params.
static constexpr Params kOn{.no_step_s = motor::kStuckNoStepS,
                            .min_target_rpm = motor::kStuckMinTargetRpm,
                            .hold_rpm = motor::kStuckHoldRpm,
                            .ramp_a_s = motor::kStuckRampApS,
                            .integ_amps = motor::kStuckIntegAmps,
                            .keep = motor::kBreakawayKeep,
                            .break_steps = motor::kStuckBreakSteps,
                            .overshoot_band_rpm = motor::kOvershootBandRpm};
// The image before D58b (6095f5f: 0.20 s, 25 A/s, 20 A, no overshoot limiter,
// 10 rpm threshold), for the D58b comparison.
static constexpr Params kImageA{.no_step_s = 0.20f,
                                .min_target_rpm = 10.0f,
                                .hold_rpm = motor::kStuckHoldRpm,
                                .ramp_a_s = 25.0f,
                                .integ_amps = 20.0f,
                                .keep = motor::kBreakawayKeep,
                                .break_steps = motor::kStuckBreakSteps,
                                .overshoot_band_rpm = 0.0f};
static constexpr Params kOff{.min_target_rpm = motor::kStuckMinTargetRpm}; // every other field off
static constexpr float kDt = 50.0e-6f;                                     // FOC tick, 20 kHz
static constexpr int kStallTicksOff = 40000;                               // 2 s, before D58

// ---- Detector, unit cases --------------------------------------------------------

static void test_detector() {
  // Off: never stuck, goal is the target, clamp is amps, integrate is ki*err.
  {
    Detector d;
    for (int i = 0; i < 200000; i++)
      CHECK(d.update(kOff, 50.0f, 50.0f, 0, 100.0f, kDt) == Event::NONE);
    CHECK(!d.stuck());
    CHECK(d.goal_rpm(kOff, 50.0f) == 50.0f);
    CHECK(d.integ_clamp(kOff, 30.0f) == 30.0f);
    CHECK(d.integrate(kOff, 5.0f, 0.6f, 10.0f, 30.0f, 0.01f) ==
          std::clamp(5.0f + 0.6f * 10.0f * 0.01f, -30.0f, 30.0f));
    CHECK(d.integrate(kOff, 29.99f, 0.6f, 120.0f, 30.0f, 0.01f) == 30.0f);
    CHECK(d.integrate(kOff, 5.0f, 0.0f, 10.0f, 30.0f, 0.01f) == 0.0f); // ki 0: held at 0
  }
  // On: stuck after no_step_s wanted and no_step_s without a step, not before.
  {
    Detector d;
    float t = 0;
    int stuck_at = -1;
    for (int i = 0; i < 20000; i++, t += kDt) {
      // the wheel last stepped long ago; wanted from t = 0
      if (d.update(kOn, 20.0f, 20.0f, 7, 10.0f, kDt) == Event::STUCK)
        stuck_at = i;
    }
    CHECK(stuck_at >= 0);
    CHECK(std::fabs(stuck_at * kDt - motor::kStuckNoStepS) < 2 * kDt);
    CHECK(d.stuck() && d.dir() == 1);
    // Setpoint goal is the hold speed, or the target when it is smaller.
    CHECK(d.goal_rpm(kOn, 20.0f) == motor::kStuckHoldRpm);
    CHECK(d.goal_rpm(kOn, 12.0f) == 12.0f);
    // Clamp: the stuck clamp, never above amps (a folded ceiling wins).
    CHECK(d.integ_clamp(kOn, 30.0f) == motor::kStuckIntegAmps);
    CHECK(d.integ_clamp(kOn, 15.0f) == 15.0f);
    // A backward step does not end it, nor do steps the stall guard calls no
    // motion; the kStuckBreakSteps-th net step past the stuck point does.
    CHECK(d.update(kOn, 20.0f, 20.0f, 6, 0.0f, kDt) == Event::NONE);
    CHECK(d.update(kOn, 20.0f, 20.0f, 7, 0.0f, kDt) == Event::NONE); // back where it stuck
    for (int k = 1; k < motor::kStuckBreakSteps; k++)
      CHECK(d.update(kOn, 20.0f, 20.0f, 7 + k, 0.0f, kDt) == Event::NONE);
    CHECK(d.stuck());
    CHECK(d.update(kOn, 20.0f, 20.0f, 7 + motor::kStuckBreakSteps, 0.0f, kDt) == Event::BREAKAWAY);
    CHECK(!d.stuck());
    CHECK(d.goal_rpm(kOn, 20.0f) == 20.0f);
    // Resume from the measured speed, inside [0, |target|] in the commanded direction.
    // Resume from the held setpoint, or the measured speed if higher, never past the target.
    CHECK(d.resume_rpm(20.0f, 4.0f, 15.0f) == 15.0f);
    CHECK(d.resume_rpm(20.0f, -3.0f, 15.0f) == 15.0f);
    CHECK(d.resume_rpm(20.0f, 18.0f, 15.0f) == 18.0f);
    CHECK(d.resume_rpm(20.0f, 40.0f, 15.0f) == 20.0f);
    // Re-sticking needs no_step_s without a step again: one tick after the step, no.
    CHECK(d.update(kOn, 20.0f, 20.0f, 7 + motor::kStuckBreakSteps, kDt, kDt) == Event::NONE);
    CHECK(!d.stuck());
  }
  // Off value of break_steps: the first step, as before.
  {
    Params p = kOn;
    p.break_steps = 1;
    Detector d;
    for (int i = 0; i < 8000; i++)
      d.update(p, 20.0f, 20.0f, 0, 10.0f, kDt);
    CHECK(d.stuck());
    CHECK(d.update(p, 20.0f, 20.0f, 1, 0.0f, kDt) == Event::BREAKAWAY);
  }
  // Reverse direction: the same in the negative sense.
  {
    Detector d;
    for (int i = 0; i < 8000; i++)
      d.update(kOn, -20.0f, -20.0f, 0, 10.0f, kDt);
    CHECK(d.stuck() && d.dir() == -1);
    CHECK(d.goal_rpm(kOn, -20.0f) == -motor::kStuckHoldRpm);
    CHECK(d.update(kOn, -20.0f, -20.0f, 1, 0.0f, kDt) == Event::NONE); // wrong way
    CHECK(d.update(kOn, -20.0f, -20.0f, -motor::kStuckBreakSteps + 1, 0.0f, kDt) == Event::NONE);
    CHECK(d.update(kOn, -20.0f, -20.0f, -motor::kStuckBreakSteps, 0.0f, kDt) == Event::BREAKAWAY);
    CHECK(d.resume_rpm(-20.0f, -5.0f, -15.0f) == -15.0f);
    CHECK(d.resume_rpm(-20.0f, -17.0f, -15.0f) == -17.0f);
  }
  // Command drops to the threshold, or reverses, while stuck: RELEASED.
  {
    Detector d;
    for (int i = 0; i < 8000; i++)
      d.update(kOn, 20.0f, 20.0f, 0, 10.0f, kDt);
    CHECK(d.stuck());
    CHECK(d.update(kOn, motor::kStuckMinTargetRpm, motor::kStuckMinTargetRpm, 0, 10.0f, kDt) ==
          Event::RELEASED);
    CHECK(!d.stuck() && d.dir() == 0);
    for (int i = 0; i < 8000; i++)
      d.update(kOn, 20.0f, 20.0f, 0, 10.0f, kDt);
    // The setpoint is still +15: reversed target, nothing wanted until it has crossed.
    CHECK(d.update(kOn, -20.0f, 15.0f, 0, 10.0f, kDt) == Event::RELEASED);
    CHECK(d.dir() == 0 && !d.stuck());
    CHECK(d.update(kOn, -20.0f, -5.0f, 0, 10.0f, kDt) == Event::NONE);
    CHECK(d.dir() == 0);
    CHECK(d.update(kOn, -20.0f, -11.0f, 0, 10.0f, kDt) == Event::NONE);
    CHECK(d.dir() == -1 && !d.stuck());
    // ... and in the new direction it needs no_step_s again before it is stuck.
    int ticks = 1;
    while (!d.stuck() && ticks < 10000) {
      d.update(kOn, -20.0f, -20.0f, 0, 10.0f, kDt);
      ticks++;
    }
    CHECK(std::fabs(ticks * kDt - motor::kStuckNoStepS) < 2 * kDt);
  }
  // A setpoint still under the threshold (a slow ramp from rest) is not wanted.
  {
    Detector d;
    for (int i = 0; i < 20000; i++)
      CHECK(d.update(kOn, 20.0f, motor::kStuckMinTargetRpm - 0.1f, 0, 10.0f, kDt) == Event::NONE);
    CHECK(!d.stuck() && d.dir() == 0);
  }
  // A wheel turning at or above the hold speed never gets stuck: at 15 rpm it
  // steps every 1/30 s.
  {
    Detector d;
    const float step_s = 60.0f / (motor::kStuckHoldRpm * 6.0f * motor::kPolePairs);
    CHECK(step_s < motor::kStuckNoStepS / 3.0f);
    float since = 0;
    int steps = 0;
    for (int i = 0; i < 200000; i++) {
      since += kDt;
      if (since >= step_s) {
        since = 0;
        steps++;
      }
      CHECK(d.update(kOn, 20.0f, 20.0f, steps, since, kDt) != Event::STUCK);
    }
  }
  // The integrator ramp: toward +clamp at ramp_a_s; ki 0 still holds it at 0.
  {
    Detector d;
    for (int i = 0; i < 8000; i++)
      d.update(kOn, 20.0f, 20.0f, 0, 10.0f, kDt);
    float integ = 0;
    float t = 0;
    while (integ < motor::kStuckIntegAmps - 1e-3f && t < 10) {
      integ = d.integrate(kOn, integ, 0.6f, 15.0f, 30.0f, kDt);
      t += kDt;
    }
    std::printf("  stuck integrator 0 -> %.0f A in %.2f s (ramp %.0f A/s)\n",
                (double)motor::kStuckIntegAmps, (double)t, (double)motor::kStuckRampApS);
    CHECK(std::fabs(t - motor::kStuckIntegAmps / motor::kStuckRampApS) < 0.01f);
    // Above the clamp at entry: clamped at once (toward zero only).
    CHECK(d.integrate(kOn, motor::kStuckIntegAmps + 3.0f, 0.6f, 15.0f, 30.0f, kDt) ==
          motor::kStuckIntegAmps);
    // Folded ceiling: never above amps.
    CHECK(d.integrate(kOn, 14.9f, 0.6f, 15.0f, 15.0f, 1.0f) == 15.0f);
    // Wrong sign (a reversal): moves toward +clamp at the ramp, through zero.
    CHECK(std::fabs(d.integrate(kOn, -5.0f, 0.6f, 15.0f, 30.0f, 0.1f) -
                    (-5.0f + motor::kStuckRampApS * 0.1f)) < 1e-4f);
    CHECK(d.integrate(kOn, 5.0f, 0.0f, 15.0f, 30.0f, kDt) == 0.0f);
    // Faster than the hold (error against the commanded direction): no ramp,
    // the loop's own ki * err, inside the stuck clamp.
    CHECK(std::fabs(d.integrate(kOn, 18.0f, 0.6f, -15.0f, 30.0f, 0.1f) - 17.1f) < 1e-4f);
    CHECK(d.integrate(kOn, 19.9f, 0.6f, -1.0f, 30.0f, kDt) < 19.9f);
    CHECK(d.integrate(kOn, motor::kStuckIntegAmps + 2.0f, 0.6f, -1.0f, 30.0f, kDt) ==
          motor::kStuckIntegAmps);
  }
  // Review B: stuck, rolled back 20 steps (slope), then forward at twice the
  // hold speed. Still stuck until past where it stuck, and the integrator
  // falls while the wheel is faster than the held setpoint.
  {
    Detector d;
    int steps = 0;
    float integ = 0;
    for (int i = 0; i < 8000; i++)
      d.update(kOn, 20.0f, 20.0f, steps, 10.0f, kDt);
    CHECK(d.stuck());
    const float hold = motor::kStuckHoldRpm;
    for (int i = 0; i < 20000; i++) // 1 s pushing, not moving: ramps
      integ = d.integrate(kOn, integ, 0.6f, hold, 30.0f, kDt);
    // roll back 20 steps at -10 rpm: the error is in the commanded direction, still ramps
    const float step_s_back = 60.0f / (10.0f * 6.0f * motor::kPolePairs);
    float since = 0;
    while (steps > -20) {
      since += kDt;
      if (since >= step_s_back) {
        since = 0;
        steps--;
      }
      CHECK(d.update(kOn, 20.0f, 20.0f, steps, since, kDt) == Event::NONE);
      const float prev = integ;
      integ = d.integrate(kOn, integ, 0.6f, hold - (-10.0f), 30.0f, kDt);
      CHECK(integ >= prev && integ <= motor::kStuckIntegAmps);
    }
    // forward at 2 x hold: faster than the setpoint, so the integrator falls
    const float fwd = 2.0f * hold;
    const float step_s_fwd = 60.0f / (fwd * 6.0f * motor::kPolePairs);
    const float at_turn = integ;
    bool rose = false;
    Event ev = Event::NONE;
    while (ev != Event::BREAKAWAY) {
      since += kDt;
      if (since >= step_s_fwd) {
        since = 0;
        steps++;
      }
      ev = d.update(kOn, 20.0f, 20.0f, steps, since, kDt);
      if (ev != Event::NONE && ev != Event::BREAKAWAY)
        break;
      const float prev = integ;
      integ = d.integrate(kOn, integ, 0.6f, hold - fwd, 30.0f, kDt);
      rose = rose || integ > prev;
    }
    std::printf("  rolled back 20 steps, forward at %.0f rpm: integrator %.1f -> %.1f A at "
                "breakaway (step %d)\n",
                (double)fwd, (double)at_turn, (double)integ, steps);
    CHECK(ev == Event::BREAKAWAY && steps == motor::kStuckBreakSteps);
    CHECK(!rose && integ < at_turn);
  }
  // The slew anti-windup's restore keeps the stuck clamp (D40 x D58).
  {
    Detector d;
    CHECK(d.restore(kOn, 25.0f, 30.0f) == 25.0f); // moving: as before
    for (int i = 0; i < 8000; i++)
      d.update(kOn, 20.0f, 20.0f, 0, 10.0f, kDt);
    CHECK(d.stuck());
    CHECK(d.restore(kOn, 25.0f, 30.0f) == motor::kStuckIntegAmps);
    CHECK(d.restore(kOn, -25.0f, 30.0f) == -motor::kStuckIntegAmps);
    CHECK(d.restore(kOn, 12.0f, 30.0f) == 12.0f);
    CHECK(d.restore(kOn, 18.0f, 15.0f) == 15.0f); // folded ceiling
  }
}

// ---- Stall guard and the supervisor's latch ----------------------------------------

// ---- Overshoot limiter (D58b) ---------------------------------------------------------

static void test_overshoot_cap() {
  using stuck::overshoot_cap;
  const float band = 4.0f;
  // Off: as is.
  CHECK(overshoot_cap(20.0f, 10.0f, 30.0f, 0.0f) == 20.0f);
  // At rest, or torque against motion (braking, a downhill hold, a reversal): untouched.
  CHECK(overshoot_cap(20.0f, 10.0f, 0.0f, band) == 20.0f);
  CHECK(overshoot_cap(-20.0f, 10.0f, 30.0f, band) == -20.0f);
  CHECK(overshoot_cap(20.0f, -10.0f, -30.0f, band) == 20.0f);
  // Driving torque: full up to set + band, half at set + 1.5 band, zero from set + 2 band.
  CHECK(overshoot_cap(20.0f, 10.0f, 13.9f, band) == 20.0f);
  CHECK(overshoot_cap(20.0f, 10.0f, 14.0f, band) == 20.0f);
  CHECK(std::fabs(overshoot_cap(20.0f, 10.0f, 16.0f, band) - 10.0f) < 1e-4f);
  CHECK(overshoot_cap(20.0f, 10.0f, 18.0f, band) == 0.0f);
  CHECK(overshoot_cap(20.0f, 10.0f, 80.0f, band) == 0.0f); // never negative
  // Reverse direction, mirrored.
  CHECK(std::fabs(overshoot_cap(-20.0f, -10.0f, -16.0f, band) - (-10.0f)) < 1e-4f);
  CHECK(overshoot_cap(-20.0f, -10.0f, -18.5f, band) == 0.0f);
  // Setpoint at zero (rest hold, or the setpoint ramped down to 0): the band
  // is a deadband around zero, so a creeping wheel is never touched.
  CHECK(overshoot_cap(5.0f, 0.0f, 3.9f, band) == 5.0f);
  CHECK(overshoot_cap(5.0f, 0.0f, 9.0f, band) == 0.0f);
  // Reversal: setpoint already negative, wheel still forward, the loop still
  // asking forward torque (rare): measured against 0, not against the setpoint.
  CHECK(overshoot_cap(5.0f, -10.0f, 3.0f, band) == 5.0f);
  CHECK(overshoot_cap(5.0f, -10.0f, 9.0f, band) == 0.0f);
  CHECK(overshoot_cap(-5.0f, -10.0f, 9.0f, band) == -5.0f); // braking: untouched
}

static void test_stall_guard() {
  stuck::StallGuard g;
  // Not pushing (under 0.8 of the clamp): never.
  for (int i = 0; i < 100000; i++)
    CHECK(!g.update(true, 15.9f, 20.0f, 0.8f, 0, 60000));
  // Pushing at the stuck clamp, no progress: trips at exactly the window.
  int at = -1;
  for (int i = 0; i < 100000 && at < 0; i++)
    if (g.update(true, 16.0f, 20.0f, 0.8f, 0, 60000))
      at = i + 1;
  CHECK(at == 60000);
  // The same integrator judged against amps 30 (before D58) never trips.
  g.reset();
  for (int i = 0; i < 100000; i++)
    CHECK(!g.update(true, 20.0f, 30.0f, 0.8f, 0, 60000));
  // Three steps of progress in the window: no trip; two: trip.
  g.reset();
  bool tripped = false;
  for (int i = 0; i < 60000; i++)
    tripped = g.update(true, 25.0f, 30.0f, 0.8f, i / 20000, 60000) || tripped;
  CHECK(tripped && g.last_progress() == 2); // two steps over the window: still a stall
  g.reset();
  tripped = false;
  for (int i = 0; i < 60000; i++)
    tripped = g.update(true, 25.0f, 30.0f, 0.8f, (i * 3) / 59999, 60000) || tripped;
  CHECK(!tripped && g.last_progress() == 3);
}

static void test_stall_latch() {
  using stuck::ClearPolicy;
  using stuck::StallLatch;
  const ClearPolicy on{motor::kStallAutoClearMs, motor::kStallLatchCount,
                       motor::kStallLatchWindowMs};
  const ClearPolicy off{};
  {
    StallLatch l;
    CHECK(l.on_trip(off, 0)); // off: every stall latches
  }
  StallLatch l;
  int64_t t = 1000000;
  CHECK(!l.on_trip(on, t)); // 1st: clears itself
  // Stop for 0.99 s, then motion, then stop again: the second stop must run a full second.
  CHECK(!l.tick(on, true, t));
  CHECK(!l.tick(on, true, t + 990000));
  CHECK(!l.tick(on, false, t + 1000000));
  CHECK(!l.tick(on, true, t + 1010000));
  CHECK(!l.tick(on, true, t + 2000000));
  CHECK(l.tick(on, true, t + 2010000));
  CHECK(!l.on_trip(on, t + 20000000));  // 2nd within 60 s
  CHECK(l.on_trip(on, t + 40000000));   // 3rd within 60 s: latches
  CHECK(!l.on_trip(on, t + 200000000)); // much later: the window has passed
  CHECK(!l.on_trip(on, t + 250000000)); // 2 in 60 s
  CHECK(l.on_trip(on, t + 259000000));  // 3 in 60 s
}

// ---- Evidence and PACE?stuck ---------------------------------------------------------

static void test_evidence() {
  stuck::Evidence ev;
  CHECK(!ev.begin(true));
  CHECK(ev.read().valid);
  ev.count(&stuck::Counts::stuck);
  stuck::Snap s;
  s.boot = 3;
  s.t_ms = 12345;
  s.cmd_rpm = 17.7f;
  s.integ_a = 20.0f;
  s.stuck_ms = 1840;
  s.steps = 1;
  ev.breakaway(s);
  ev.stall(s);
  ev.count(&stuck::Counts::released);
  auto c = ev.read();
  CHECK(c.valid && c.counts.stuck == 1 && c.counts.brk == 1 && c.counts.trip == 1 &&
        c.counts.released == 1);
  CHECK(c.brk.t_ms == 12345 && c.brk.stuck_ms == 1840 && c.trip.integ_a == 20.0f);
  // A reset keeps it; a power-on does not.
  CHECK(ev.begin(false));
  CHECK(ev.read().counts.brk == 1);
  CHECK(!ev.begin(true));
  CHECK(ev.read().counts.brk == 0);

  // PACE?stuck worst case against one frame.
  stuck::Report r;
  std::memset(r.id.mac, 0xff, sizeof(r.id.mac));
  r.id.version = "v0.1.0-48-g5a3fb9d-dirty-longer-than-32";
  r.id.axis_name = "drive_right_and_more";
  r.id.axis = -2147483647 - 1;
  r.id.uptime_s = 4294967295u;
  r.params = kOn;
  r.params.min_target_rpm = r.params.hold_rpm = r.params.ramp_a_s = r.params.integ_amps = 99999.9f;
  r.clear = {4294967295u, 4294967295u, 4294967295u};
  r.stall_window_s = 99999.9f;
  r.boot = 4294967295u;
  r.stuck_now = true;
  const uint32_t big = 4294967295u;
  r.ev.valid = true;
  r.ev.counts = {big, big, big, big};
  r.sup = {big, big, big};
  stuck::Snap w;
  w.boot = w.t_ms = w.stuck_ms = big;
  w.steps = -2147483647 - 1;
  w.cmd_rpm = w.set_rpm = -9999.9f; // |rpm| <= kMaxRpm in the firmware
  w.integ_a = w.iq_a = w.amps = -999.99f;
  r.ev.trip = r.ev.brk = w;
  r.max_a = 99999.9f;
  r.supply = {1e9f, 1e9f}; // printed clamped to 99999
  const std::string js = stuck::stuck_json(r);
  std::printf("  PACE?stuck worst case %zu of %zu B\n", js.size(), health::kMaxReplyBytes);
  CHECK(js.size() <= health::kMaxReplyBytes);
  CHECK(js.find("\"reply\":\"stuck\"") != std::string::npos);
  CHECK(js.find("\"trip\":{\"boot\":") != std::string::npos);
  CHECK(js.find("\"brk\":{\"boot\":") != std::string::npos);
  CHECK(js.find("\"supply_w\":{\"boot\":99999,\"read\":99999}") != std::string::npos);
  CHECK(js.back() == '}');

  // D59: the supply power peaks, since boot and since the last read.
  {
    stuck::SupplyPeak sp;
    sp.sample(2.0f, 1.0f, 10.0f, 20.0f);   // 1.5 x (2 + 200) = 303 W
    sp.sample(-5.0f, 0.0f, -10.0f, 20.0f); // regenerating: not a peak
    sp.sample(NAN, 1.0f, 1.0f, 1.0f);
    auto p = sp.take();
    CHECK(std::fabs(p.boot_w - 303.0f) < 1e-3f && std::fabs(p.read_w - 303.0f) < 1e-3f);
    sp.sample(1.0f, 0.0f, 10.0f, 10.0f); // 150 W
    p = sp.take();
    CHECK(std::fabs(p.boot_w - 303.0f) < 1e-3f && std::fabs(p.read_w - 150.0f) < 1e-3f);
    p = sp.take();
    CHECK(p.read_w == 0.0f && p.boot_w > 300.0f);
    CHECK(sizeof(stuck::SupplyPeak) == 8);
  }
}

// ---- Plant simulation ------------------------------------------------------------------

namespace sim {

constexpr float kStepRad = 2.0f * motor::kPi / (6.0f * motor::kPolePairs); // 3 deg
constexpr float kKp = motor::kHallSpeedKpRight, kKi = motor::kHallSpeedKiRight;
constexpr float kErrClamp = 120.0f;    // atos_drive.cpp kHallErrClampRpm
constexpr float kTauI = 1.0f / 169.0f; // current loop, first order (D40)
constexpr float kSlewAPerS = motor::kIqSlewAPerMs * 1000.0f;
constexpr float kRestSettleS = 0.25f, kRestPull = 1.0f, kStallMinSet = 10.0f;
constexpr float kRadSToRpm = motor::kRadSToRpm;

struct Plant {
  float J{3.4f};   ///< kg m^2 at the wheel (half the chair's yaw inertia, reflected)
  float Ts{45.0f}; ///< N.m static (breakaway) friction
  float Tk{30.0f}; ///< N.m kinetic friction
  float b{0.5f};   ///< N.m per rad/s viscous
  float w{0}, th{0};
  bool moving{false};
  float rock_s{0}; ///< hand-held: rocks one step forward and back, each this long; 0 = no
  /// Blocked with compliance (tyre on a curb, a hand on the rim): the rim
  /// turns torque / spring_nm_rad, a little behind the torque, and no further.
  float spring_nm_rad{0};
  /// Blocked, creeping forward at this many hall steps a second whatever the torque.
  float creep_steps_s{0};
  float clock{0};
  void step(float torque, float dt) {
    clock += dt;
    if (spring_nm_rad > 0) {
      const float th_eq = torque / spring_nm_rad;
      th += (th_eq - th) * std::min(1.0f, dt / 0.02f); // 20 ms lag
      w = 0;
      return;
    }
    if (creep_steps_s > 0) {
      th = creep_steps_s * clock * kStepRad;
      w = creep_steps_s * kStepRad;
      return;
    }
    if (!moving) {
      if (std::fabs(torque) > Ts) {
        moving = true;
      } else {
        w = 0;
        return;
      }
    }
    const float s = w != 0 ? (w > 0 ? 1.0f : -1.0f) : (torque > 0 ? 1.0f : -1.0f);
    const float wn = w + (torque - s * Tk - b * w) / J * dt;
    if (w != 0 && wn * w <= 0 && std::fabs(torque) <= Ts) { // through zero: sticks
      w = 0;
      moving = false;
      return;
    }
    w = wn;
    th += w * dt;
  }
  int steps() const {
    const int rock = rock_s > 0 && std::fmod(clock, 2.0f * rock_s) >= rock_s ? 1 : 0;
    return (int)std::floor(th / kStepRad) + rock;
  }
};

/// What a run reports.
struct Result {
  float t_stuck{-1}; ///< first time the wheel was wanted and not moving (stuck begins)
  float t_break{-1}; ///< first breakaway after a stuck spell
  float stuck_s{0};  ///< stuck time until the first breakaway
  float iq_break{0}, integ_break{0};
  // In the kWindowS after the first breakaway:
  float peak_rpm{0};      ///< fastest
  float overshoot_rpm{0}; ///< max(speed - command)
  float over_max_rpm{0};  ///< max(speed - the largest command so far): past anything commanded
  float cmd_at_peak{0};
  float mean_rpm{0}, mean_cmd_rpm{0};
  float integ_probe{0}; ///< integrator 0.3 s after the command first falls under the threshold
  int restick{0};       ///< the plant stuck again (speed to zero while commanded)
  float t_trip{-1};     ///< stall guard
  int stuck_events{0}, breakaways{0}, released{0};
  float max_integ_stuck{0}; ///< largest |integrator| while the detector said stuck
  float max_integ{0};       ///< largest |integrator|
  float max_iq{0};
  float min_amps{1e9f};
  float heat_max_frac{0};                                       ///< of the I^2t budget
  std::vector<float> iq_trace, w_trace, cmd_trace, integ_trace; ///< every 1 ms
};

using CmdFn =
    float (*)(float t);          // commanded wheel rpm at time t (the MIB stream, sampled at 20 Hz)
constexpr float kWindowS = 1.5f; // breakaway metrics are taken over this long after it

/// The HALL_SPEED loop of atos_drive.cpp with hall feedback, tick for tick,
/// plus the hall poller's step count and since_s, the 2 Hz hall PLL, the iq
/// slew, a first-order current loop, the supervisor's I^2t budget (100 Hz) and
/// the stall guard. The speed governor is left out (its band sits above
/// 180 rpm here). After a stall trip the wheel coasts.
Result run(const Params &p, int stall_ticks, Plant pl, CmdFn cmd, float t_end, float ramp_rpm_s,
           float amps_cap = motor::kMaxAmps, bool keep_trace = false) {
  Result r;
  Detector det;
  stuck::StallGuard guard;
  float h_set = 0, h_integ = 0, h_iq = 0, iq = 0;
  bool h_rest = false, h_rest_slipped = false;
  int h_rest_steps = 0;
  // hall poller and PLL
  int last_steps = pl.steps();
  float since = 10.0f;
  const float wn = 2.0f * motor::kPi * motor::kHallPllHz;
  const float pkp = 2.0f * 0.7f * wn, pki = wn * wn;
  float pth = last_steps * kStepRad, pw = 0;
  // I^2t budget (drive_supervisor.hpp update_peak_budget_locked)
  constexpr float kCont2 = motor::kContAmps * motor::kContAmps;
  constexpr float kBudget = (motor::kMaxAmps * motor::kMaxAmps - kCont2) * motor::kPeakSeconds;
  float heat = 0, amps = amps_cap;
  bool tripped = false, was_stuck_spell = false;
  float hold_cmd = 0, t_drop = -1, max_cmd = 0;
  const int n = (int)(t_end / kDt);
  for (int i = 0; i < n; i++) {
    const float t = i * kDt;
    // MIB stream at 20 Hz
    if (i % 1000 == 0) {
      const float prev = hold_cmd;
      hold_cmd = cmd(t);
      max_cmd = std::max(max_cmd, std::fabs(hold_cmd));
      if (t_drop < 0 && std::fabs(prev) > kStallMinSet && std::fabs(hold_cmd) <= kStallMinSet)
        t_drop = t;
    }
    if (t_drop >= 0 && std::fabs(t - (t_drop + 0.3f)) < 0.5f * kDt)
      r.integ_probe = h_integ;
    // supervisor at 100 Hz: budget -> amps
    if (i % 200 == 0) {
      heat = std::clamp(heat + (iq * iq - kCont2) * 0.01f, 0.0f, kBudget);
      const float frac = std::clamp((kBudget - heat) / (0.25f * kBudget), 0.0f, 1.0f);
      amps = std::min(amps_cap, motor::kContAmps + (motor::kMaxAmps - motor::kContAmps) * frac);
      r.heat_max_frac = std::max(r.heat_max_frac, heat / kBudget);
      r.min_amps = std::min(r.min_amps, amps);
    }
    // hall poller + PLL (HallDrive::update)
    const int st = pl.steps();
    since += kDt;
    if (st != last_steps) {
      last_steps = st;
      since = 0;
    }
    const float e = std::clamp(st * kStepRad - pth, -0.5f, 0.5f);
    pw += pki * e * kDt;
    pth += (pw + pkp * e) * kDt;
    const float rpm_meas = pw * kRadSToRpm;

    float iqref = 0;
    if (!tripped) {
      const float target = hold_cmd;
      const Event ev = det.update(p, target, h_set, st, since, kDt);
      if (ev == Event::STUCK) {
        r.stuck_events++;
        if (r.t_stuck < 0)
          r.t_stuck = t;
        was_stuck_spell = true;
      } else if (ev == Event::BREAKAWAY) {
        r.breakaways++;
        h_set = det.resume_rpm(target, rpm_meas, h_set);
        h_integ *= p.keep;
      } else if (ev == Event::RELEASED) {
        r.released++;
        h_integ *= p.keep;
      }
      const float step = ramp_rpm_s * kDt;
      h_set += std::clamp(det.goal_rpm(p, target) - h_set, -step, step);
      if (target == 0.0f && (h_rest || h_set == 0.0f)) {
        if (!h_rest && foc::rest_settled(rpm_meas, since, motor::kStoppedRpm, kRestSettleS)) {
          h_rest = true;
          h_rest_slipped = false;
          h_rest_steps = st;
        }
        if (h_rest) {
          const int perr = h_rest_steps - st;
          h_set = foc::rest_pullback_rpm(perr, kRestPull, kStallMinSet);
          if (std::abs(perr) <= 1) {
            if (!h_rest_slipped)
              h_integ -= h_integ * std::min(1.0f, kDt / 0.5f);
          } else {
            h_rest_slipped = true;
          }
        }
      } else {
        h_rest = false;
      }
      const float serr = std::clamp(h_set - rpm_meas, -kErrClamp, kErrClamp);
      const float integ_prev = h_integ;
      h_integ = det.integrate(p, h_integ, kKi, serr, amps, kDt);
      if (det.stuck())
        r.max_integ_stuck = std::max(r.max_integ_stuck, std::fabs(h_integ));
      r.max_integ = std::max(r.max_integ, std::fabs(h_integ));
      iqref = std::clamp(kKp * serr + h_integ, -amps, amps);
      iqref = stuck::overshoot_cap(iqref, h_set, rpm_meas, p.overshoot_band_rpm);
      const float want = iqref;
      iqref = foc::slew_rising(want, h_iq, kSlewAPerS * kDt);
      if (iqref != want && (want > iqref ? h_integ > integ_prev : h_integ < integ_prev))
        h_integ = det.restore(p, integ_prev, amps);
      h_iq = iqref;
      const bool wants_motion = std::fabs(h_set) > kStallMinSet || det.stuck();
      if (guard.update(wants_motion, std::fabs(h_integ), det.integ_clamp(p, amps), 0.8f, st,
                       stall_ticks)) {
        tripped = true;
        r.t_trip = t;
        iqref = 0;
      }
    }
    iq += (iqref - iq) * (kDt / kTauI);
    r.max_iq = std::max(r.max_iq, std::fabs(iq));
    const bool was_moving = pl.moving;
    pl.step(motor::kKt * iq, kDt);
    // A spell of the wheel not moving while wanted, judged by the plant (the
    // same for both loops, whatever the detector says).
    if (!was_moving && pl.moving && r.t_break < 0 && t > 0.2f) {
      r.t_break = t;
      r.iq_break = iq;
      r.integ_break = h_integ;
    }
    if (r.t_break >= 0 && t < r.t_break + kWindowS) {
      const float w_rpm = pl.w * kRadSToRpm;
      if (std::fabs(w_rpm) > std::fabs(r.peak_rpm)) {
        r.peak_rpm = w_rpm;
        r.cmd_at_peak = hold_cmd;
      }
      const float sgn = hold_cmd >= 0 ? 1.0f : -1.0f;
      r.overshoot_rpm = std::max(r.overshoot_rpm, sgn * (w_rpm - hold_cmd));
      r.over_max_rpm = std::max(r.over_max_rpm, std::fabs(w_rpm) - max_cmd);
      r.mean_rpm += w_rpm * kDt / kWindowS;
      r.mean_cmd_rpm += hold_cmd * kDt / kWindowS;
      if (was_moving && !pl.moving)
        r.restick++;
    }
    if (keep_trace && i % 20 == 0) { // 1 ms
      r.iq_trace.push_back(iq);
      r.w_trace.push_back(pl.w);
      r.cmd_trace.push_back(hold_cmd);
      r.integ_trace.push_back(h_integ);
    }
  }
  (void)was_stuck_spell;
  return r;
}

// Commands, wheel rpm (1 rad/s = 9.55 rpm). The board ramps them at the
// MIB's 7.4 rad/s^2 accel limit (70.7 rpm/s, under the 150 rpm/s ceiling).
constexpr float kRampMib = 7.4f * kRadSToRpm;
/// The planner's ramp from rest to `rad_s` at the MIB's 7.4 rad/s^2, in rpm.
float planned(float t, float rad_s) { return std::min(rad_s, 7.4f * t) * kRadSToRpm; }
/// 15:36:29-like: 1.85 rad/s, then 1.35 rad/s from 2.0 s.
float cmd_twist(float t) { return (t < 2.0f ? planned(t, 1.85f) : 1.35f * kRadSToRpm); }
/// 15:45:53-like: 1.6 rad/s, then the command falls to 0.39 rad/s (under the threshold) at 1.8 s.
float cmd_drop(float t) { return t < 1.8f ? planned(t, 1.6f) : 0.39f * kRadSToRpm; }
float cmd_zero_after(float t) { return t < 1.8f ? planned(t, 1.6f) : 0.0f; }
float cmd_reverse(float t) { return t < 1.0f ? planned(t, 1.6f) : -1.6f * kRadSToRpm; }
// Starts: stepped (the board's ramp shapes it) and planned.
float cmd_start(float) { return 3.0f * kRadSToRpm; }
float cmd_start_planned(float t) { return planned(t, 3.0f); }
float cmd_slow_planned(float t) { return std::min(1.2f, 1.0f * t) * kRadSToRpm; }
float cmd_big(float) { return 60.0f; }
float cmd_steady(float t) { return planned(t, 1.85f); }
/// The MIB's lower twist speed: 0.9 rad/s, then 0.6 rad/s from 2.0 s (8.6 -> 5.7 rpm).
float cmd_twist_slow(float t) { return t < 2.0f ? planned(t, 0.9f) : 0.6f * kRadSToRpm; }
float cmd_six_rpm(float t) { return std::min(6.0f, 70.7f * t); }
float cmd_zero(float) { return 0.0f; }
float cmd_go_stop(float t) { return t < 2.5f ? planned(t, 2.0f) : 0.0f; }
constexpr int kStartCmds = 5;
/// The normal-start commands by index (a switch, not a table of function
/// pointers, which cppcheck cannot parse).
CmdFn start_cmd(int c) {
  switch (c) {
  case 0:
    return cmd_start;
  case 1:
    return cmd_start_planned;
  case 2:
    return cmd_slow_planned;
  case 3:
    return cmd_steady;
  default:
    return cmd_big;
  }
}

void print_row(const char *name, const Result &b, const Result &a) {
  auto rs = [](float rpm) { return rpm / kRadSToRpm; };
  std::printf(
      "  %-34s | brk at %5.2f / %5.2f s | integ@brk %5.1f / %5.1f A | peak %5.2f / %5.2f "
      "rad/s | over cmd %5.2f / %5.2f rad/s | mean/cmd %4.2f / %4.2f | re-stuck %d / %d\n",
      name, (double)b.t_break, (double)a.t_break, (double)b.integ_break, (double)a.integ_break,
      (double)rs(b.peak_rpm), (double)rs(a.peak_rpm), (double)rs(b.overshoot_rpm),
      (double)rs(a.overshoot_rpm), (double)(b.mean_cmd_rpm != 0 ? b.mean_rpm / b.mean_cmd_rpm : 0),
      (double)(a.mean_cmd_rpm != 0 ? a.mean_rpm / a.mean_cmd_rpm : 0), b.restick, a.restick);
}

} // namespace sim

static void test_simulation() {
  using namespace sim;
  // The hall PLL's speed estimate at a steady low speed, with a hall placement
  // error of up to 15 % of a step on each boundary: how far it reads above the
  // true speed, against kOvershootBandRpm (the limiter's deadband).
  {
    const float off[6] = {0.0f, 0.15f, -0.10f, 0.12f, -0.15f, 0.05f};
    const float wn = 2.0f * motor::kPi * motor::kHallPllHz;
    const float pkp = 2.0f * 0.7f * wn, pki = wn * wn;
    float worst = 0;
    for (float rpm : {5.0f, 7.0f, 10.0f, 12.0f, 15.0f, 20.0f}) {
      const float w = rpm / kRadSToRpm;
      float th = 0, pth = 0, pw = w, lo = 1e9f, hi = -1e9f;
      for (int i = 0; i < 20 * 20000; i++) {
        th += w * kDt;
        int st = (int)std::floor(th / kStepRad);
        if (th < (st + off[((st % 6) + 6) % 6]) * kStepRad)
          st--;
        const float e = std::clamp(st * kStepRad - pth, -0.5f, 0.5f);
        pw += pki * e * kDt;
        pth += (pw + pkp * e) * kDt;
        if (i > 10 * 20000) {
          lo = std::min(lo, pw * kRadSToRpm);
          hi = std::max(hi, pw * kRadSToRpm);
        }
      }
      std::printf("  hall PLL at %.0f rpm, 15 %% placement error: reads %.2f .. %.2f rpm\n",
                  (double)rpm, (double)lo, (double)hi);
      worst = std::max(worst, hi - rpm);
    }
    CHECK(motor::kOvershootBandRpm == 0.0f || worst < 0.5f * motor::kOvershootBandRpm);
  }
  std::printf("  simulation (a model, not a measurement): before D58 / with D58\n");
  // Today's time to the clamp, from the gains: a locked wheel, command steps.
  {
    Plant locked;
    locked.Ts = 1e9f;
    for (float rad_s : {1.1f, 1.35f, 1.85f}) {
      const float rpm = rad_s * kRadSToRpm;
      std::printf("  before: integrator grows %.1f A/s at a %.2f rad/s error: 20 A at %.1f s, "
                  "30 A at %.1f s\n",
                  (double)(kKi * rpm), (double)rad_s, (double)(20.0f / (kKi * rpm)),
                  (double)(30.0f / (kKi * rpm)));
    }
  }

  // 1. The 15:36:29-like twist, over a spread of plants.
  struct Case {
    const char *name;
    float J, Ts, Tk;
  };
  const Case cases[] = {
      {"J 3.4, Ts 45, Tk 30 (nominal)", 3.4f, 45.0f, 30.0f},
      {"J 3.4, Ts 45, Tk 22", 3.4f, 45.0f, 22.0f},
      {"J 3.4, Ts 45, Tk 38", 3.4f, 45.0f, 38.0f},
      {"J 3.4, Ts 38, Tk 25", 3.4f, 38.0f, 25.0f},
      {"J 3.4, Ts 30, Tk 20", 3.4f, 30.0f, 20.0f},
      {"J 2.0, Ts 45, Tk 30", 2.0f, 45.0f, 30.0f},
      {"J 5.0, Ts 45, Tk 30", 5.0f, 45.0f, 30.0f},
  };
  std::printf("  twist 1.85 -> 1.35 rad/s at 2.0 s (15:36:29-like), %.1f s after the breakaway; "
              "before / after\n",
              (double)kWindowS);
  float over_b = 0, over_a = 0;
  for (const auto &c : cases) {
    Plant pl;
    pl.J = c.J;
    pl.Ts = c.Ts;
    pl.Tk = c.Tk;
    const Result b = run(kOff, kStallTicksOff, pl, cmd_twist, 6.0f, kRampMib);
    const Result a = run(kOn, motor::kStallTicks, pl, cmd_twist, 6.0f, kRampMib);
    print_row(c.name, b, a);
    if (const char *dir = std::getenv("STUCK_SIM_CSV"); dir && &c == &cases[0]) {
      // The nominal case, 1 ms rows, for the PR figure.
      const Result bt =
          run(kOff, kStallTicksOff, pl, cmd_twist, 4.5f, kRampMib, motor::kMaxAmps, true);
      const Result at =
          run(kOn, motor::kStallTicks, pl, cmd_twist, 4.5f, kRampMib, motor::kMaxAmps, true);
      const std::string path = std::string(dir) + "/stuck_sim_twist.csv";
      if (FILE *f = std::fopen(path.c_str(), "w")) {
        std::fprintf(f, "t_s,cmd_rad_s,before_w_rad_s,before_iq_a,before_integ_a,after_w_rad_s,"
                        "after_iq_a,after_integ_a\n");
        for (size_t k = 0; k < bt.w_trace.size() && k < at.w_trace.size(); k++)
          std::fprintf(f, "%.3f,%.4f,%.4f,%.3f,%.3f,%.4f,%.3f,%.3f\n", (double)(k * 0.001f),
                       (double)(bt.cmd_trace[k] / kRadSToRpm), (double)bt.w_trace[k],
                       (double)bt.iq_trace[k], (double)bt.integ_trace[k], (double)at.w_trace[k],
                       (double)at.iq_trace[k], (double)at.integ_trace[k]);
        std::fclose(f);
        std::printf("  wrote %s\n", path.c_str());
      }
    }
    CHECK(b.t_trip < 0 && a.t_trip < 0); // both break away, neither trips
    // No worse than before D58: per plant, past the largest command so far (a
    // lurch past anything commanded); over the command of the moment, on the
    // mean over the plants (asserted after the loop). Per plant that second
    // measure also counts a wheel that broke away sooner and was still at
    // speed when the command fell (Ts 30: 0.42 against 0.32 rad/s, its peak
    // under the 1.85 rad/s command).
    //
    // Asserted only up to a 22.5 A stuck clamp (the largest that keeps both
    // in this model). At 25 A it is printed, not asserted: the chair measured
    // what a breakaway needs, 25 to 27 A of iq on the left wheel with the
    // integrator at the 20 A clamp (2026-12-08, image 6095f5f), and that
    // measurement outranks this plant model's friction guesses.
    std::printf("      past the largest command %.2f / %.2f rad/s\n",
                (double)(b.over_max_rpm / kRadSToRpm), (double)(a.over_max_rpm / kRadSToRpm));
    if (motor::kStuckIntegAmps <= 22.5f)
      CHECK(a.over_max_rpm <= b.over_max_rpm + 0.5f);
    over_b += b.overshoot_rpm;
    over_a += a.overshoot_rpm;
    CHECK(a.max_integ_stuck <= motor::kStuckIntegAmps + 1e-3f);
    CHECK(a.max_iq <= motor::kMaxAmps + 1e-3f);
  }
  std::printf("  twist, overshoot past the command, mean over the plants: %.2f before D58, %.2f "
              "with D58 (rad/s)\n",
              (double)(over_b / 7 / kRadSToRpm), (double)(over_a / 7 / kRadSToRpm));
  if (motor::kStuckIntegAmps <= 22.5f) // see above: printed only at 25 A
    CHECK(over_a <= over_b);

  // 2. Command falls under the threshold while stuck (15:45:53-like), and to 0.
  //    The nominal plant (reported; it may break away before the drop), and a
  //    plant that cannot break away under the 30 A ceiling (asserted: the
  //    drop releases it and the integrator is no larger than before).
  for (float ts : {45.0f, 50.0f}) {
    Plant pl;
    pl.Ts = ts;
    struct Drop {
      CmdFn fn;
      const char *what;
    };
    const Drop drops[] = {{cmd_drop, "1.6 -> 0.39 rad/s at 1.8 s"},
                          {cmd_zero_after, "1.6 -> 0 rad/s at 1.8 s"}};
    for (const Drop &d : drops) {
      const Result b = run(kOff, kStallTicksOff, pl, d.fn, 10.0f, kRampMib);
      const Result a = run(kOn, motor::kStallTicks, pl, d.fn, 10.0f, kRampMib);
      char name[48];
      std::snprintf(name, sizeof(name), "%s, Ts %.0f", d.what, (double)ts);
      print_row(name, b, a);
      std::printf("      integrator 0.3 s after the drop %.1f / %.1f A; breakaways after %d\n",
                  (double)b.integ_probe, (double)a.integ_probe, a.breakaways);
      if (ts == 50.0f) {
        CHECK(a.released == 1);
        CHECK(std::fabs(a.integ_probe) <= motor::kStuckIntegAmps);
        CHECK(a.overshoot_rpm <= b.overshoot_rpm + 0.5f);
      }
    }
  }

  // 3. Normal starts: how many enter the stuck state, how many the overshoot
  //    limiter touches, and what each does to them against before D58 (peak
  //    speed, time to 90 % of the command).
  {
    struct Starts {
      int runs = 0, same = 0, stuck = 0, limited = 0;
      float stuck_peak = 0, lim_peak = -9, late = 0, early = 0;
    };
    auto starts = [&](const Params &p) {
      Starts r;
      for (float J : {2.0f, 3.4f, 5.0f}) {
        for (float ts : {2.0f, 6.0f, 10.0f, 12.0f}) {
          for (float phase : {0.0f, 0.5f, 0.99f}) { // where in its first step the wheel starts
            Plant easy;
            easy.J = J;
            easy.Ts = ts;
            easy.Tk = 0.67f * ts;
            easy.th = phase * kStepRad;
            for (int c = 0; c < kStartCmds; c++) {
              const CmdFn f = start_cmd(c);
              for (float ramp : {kRampMib, motor::kMaxAccelRpmS, 30.0f}) {
                const Result b =
                    run(kOff, kStallTicksOff, easy, f, 2.0f, ramp, motor::kMaxAmps, true);
                const Result a =
                    run(p, motor::kStallTicks, easy, f, 2.0f, ramp, motor::kMaxAmps, true);
                r.runs++;
                CHECK(a.t_trip < 0);
                if (a.iq_trace == b.iq_trace && a.w_trace == b.w_trace) {
                  r.same++;
                  continue;
                }
                const float wa = *std::max_element(a.w_trace.begin(), a.w_trace.end());
                const float wb = *std::max_element(b.w_trace.begin(), b.w_trace.end());
                const float goal = 0.9f * a.cmd_trace.back() / kRadSToRpm;
                auto reach = [&](const std::vector<float> &w) {
                  for (size_t k = 0; k < w.size(); k++)
                    // cppcheck-suppress useStlAlgorithm ; an index, not an element, is wanted
                    if (w[k] >= goal)
                      return k * 0.001f;
                  return 2.0f;
                };
                const float late = reach(a.w_trace) - reach(b.w_trace);
                r.late = std::max(r.late, late);
                r.early = std::min(r.early, late);
                if (a.stuck_events > 0) {
                  r.stuck++;
                  r.stuck_peak = std::max(r.stuck_peak, wa - wb);
                } else {
                  r.limited++;
                  r.lim_peak = std::max(r.lim_peak, wa - wb);
                }
              }
            }
          }
        }
      }
      return r;
    };
    auto show = [](const char *name, const Starts &r) {
      std::printf("  normal starts, %-22s: %d runs, %d identical to before; %d enter the stuck "
                  "state (peak at most %+.2f rad/s against before); %d touched only by the "
                  "limiter (peak at most %+.2f rad/s); 90 %% of the command %+.2f to %+.2f s\n",
                  name, r.runs, r.same, r.stuck, (double)r.stuck_peak, r.limited,
                  (double)(r.limited ? r.lim_peak : 0.0f), (double)r.early, (double)r.late);
    };
    Params a10 = kImageA;
    Params lim10 = kImageA;
    lim10.overshoot_band_rpm = 4.0f;
    Params a5 = kImageA;
    a5.min_target_rpm = 5.0f;
    show("image A", starts(a10));
    show("A + limiter", starts(lim10));
    show("A + 5 rpm", starts(a5));
    const Starts k = starts(kOn);
    show("this build", k);
    // A false stuck may change a start, but not into a lurch: at most 0.1 rad/s
    // above the peak before D58. The limiter alone may only lower a peak.
    CHECK(k.stuck_peak <= 0.1f);
    CHECK(k.limited == 0 || k.lim_peak <= 1e-3f);
    // Where a start from rest first counts as stuck (J 3.4, the planned 1.85 rad/s).
    float first = -1;
    for (float ts = 2.0f; ts <= 46.0f && first < 0; ts += 1.0f) {
      Plant pl;
      pl.Ts = ts;
      pl.Tk = 0.67f * ts;
      pl.th = 0.99f * kStepRad;
      if (run(kOn, motor::kStallTicks, pl, cmd_steady, 2.0f, kRampMib).stuck_events > 0)
        first = ts;
    }
    std::printf("  normal starts: J 2-5, Ts 2-12 N.m, 3 start phases, 5 commands, 3 ramps. A "
                "start first counts as stuck at Ts %.0f N.m (%.1f A) for J 3.4, planned 1.85 "
                "rad/s\n",
                (double)first, (double)(first / motor::kKt));
  }

  // 4. A wheel held by hand (never breaks away): the stall guard.
  {
    Plant held;
    held.Ts = 1e9f;
    const Result b = run(kOff, kStallTicksOff, held, cmd_steady, 8.0f, kRampMib);
    const Result a = run(kOn, motor::kStallTicks, held, cmd_steady, 8.0f, kRampMib);
    std::printf("  held wheel, 1.85 rad/s: stall trip at %.2f s before, %.2f s after (stuck at "
                "%.2f s); integrator max %.1f A; ceiling min %.1f / %.1f A; heat max %.0f / %.0f "
                "%% of the budget\n",
                (double)b.t_trip, (double)a.t_trip, (double)a.t_stuck, (double)a.max_integ_stuck,
                (double)b.min_amps, (double)a.min_amps, (double)(100 * b.heat_max_frac),
                (double)(100 * a.heat_max_frac));
    CHECK(b.t_trip > 0 && a.t_trip > 0);
    CHECK(a.max_integ_stuck <= motor::kStuckIntegAmps + 1e-3f);
    const Result b2 = run(kOff, kStallTicksOff, held, cmd_big, 8.0f, motor::kMaxAccelRpmS);
    const Result a2 = run(kOn, motor::kStallTicks, held, cmd_big, 8.0f, motor::kMaxAccelRpmS);
    std::printf("  held wheel, 60 rpm step: stall trip at %.2f s before, %.2f s after; heat max "
                "%.0f / %.0f %%\n",
                (double)b2.t_trip, (double)a2.t_trip, (double)(100 * b2.heat_max_frac),
                (double)(100 * a2.heat_max_frac));
    CHECK(b2.t_trip > 0 && a2.t_trip > 0);
    // Held, and rocking one step forward and back (play in the hub): still a stall.
    for (float rs : {0.1f, 0.25f, 0.5f, 1.0f}) {
      Plant rock = held;
      rock.rock_s = rs;
      const Result rb = run(kOff, kStallTicksOff, rock, cmd_steady, 12.0f, kRampMib);
      const Result ra = run(kOn, motor::kStallTicks, rock, cmd_steady, 12.0f, kRampMib);
      std::printf("  held wheel rocking +-1 step every %.2f s: stall trip at %.2f s before, %.2f s "
                  "after (%d stuck, %d breakaways)\n",
                  (double)rs, (double)rb.t_trip, (double)ra.t_trip, ra.stuck_events, ra.breakaways);
      CHECK(rb.t_trip > 0 && ra.t_trip > 0);
    }
  }

  // 4b. Review A: a blocked wheel with compliance steps with the current,
  //     +1/-1 or +2/-2, forever. With a breakaway on the first step it was bled
  //     every bounce and the guard's window kept resetting; with
  //     kStuckBreakSteps it stays stuck and the guard trips.
  {
    Params one = kOn;
    one.break_steps = 1;
    // Steps at 30 A: a bounce of +-1 (1.05-1.9) or +-2 (2.05-2.9); just over
    // a whole number puts the step boundary between the bled and the full current.
    for (float steps_at_30a : {1.05f, 1.1f, 1.2f, 1.35f, 1.5f, 1.9f, 2.05f, 2.1f, 2.2f, 2.5f}) {
      Plant spring;
      spring.Ts = 1e9f;
      spring.spring_nm_rad = motor::kKt * motor::kMaxAmps / (steps_at_30a * kStepRad);
      const Result b = run(kOff, kStallTicksOff, spring, cmd_steady, 20.0f, kRampMib);
      const Result a1 = run(one, motor::kStallTicks, spring, cmd_steady, 20.0f, kRampMib);
      const Result a = run(kOn, motor::kStallTicks, spring, cmd_steady, 20.0f, kRampMib);
      std::printf("  blocked wheel, spring %.2f steps at 30 A (bounces +-%d): stall trip before "
                  "%.2f s; break on 1 step %.2f s (%d stuck, %d breakaways); break on %d steps "
                  "%.2f s (%d stuck, %d breakaways), heat max %.0f %%\n",
                  (double)steps_at_30a, (int)steps_at_30a, (double)b.t_trip, (double)a1.t_trip,
                  a1.stuck_events, a1.breakaways, motor::kStuckBreakSteps, (double)a.t_trip,
                  a.stuck_events, a.breakaways, (double)(100 * a.heat_max_frac));
      CHECK(b.t_trip > 0);
      CHECK(a.t_trip > 0 && a.t_trip < 6.0f);
      CHECK(a.breakaways == 0);
      CHECK(a.t_trip <= a1.t_trip);
    }
  }

  // 4c. Blocked, but creeping forward slower than a step a second: no limit
  //     cycle is needed for it to trip or not; it must stay bounded.
  {
    for (float rate : {0.2f, 0.5f, 0.9f, 1.5f}) {
      Plant creep;
      creep.creep_steps_s = rate;
      const Result b = run(kOff, kStallTicksOff, creep, cmd_steady, 20.0f, kRampMib);
      const Result a = run(kOn, motor::kStallTicks, creep, cmd_steady, 20.0f, kRampMib);
      std::printf("  creeping %.1f steps/s: trip before %.2f s, after %.2f s; after: %d stuck, "
                  "%d breakaways, integrator max %.1f A (%.1f while stuck), iq max %.1f A, "
                  "heat max %.0f %%, ceiling min %.1f A\n",
                  (double)rate, (double)b.t_trip, (double)a.t_trip, a.stuck_events, a.breakaways,
                  (double)a.max_integ, (double)a.max_integ_stuck, (double)a.max_iq,
                  (double)(100 * a.heat_max_frac), (double)a.min_amps);
      CHECK(a.max_integ_stuck <= motor::kStuckIntegAmps + 1e-3f);
      CHECK(a.max_integ <= b.max_integ + 1e-3f);
      CHECK(a.max_iq <= motor::kMaxAmps + 1e-3f);
    }
  }

  // 5. Re-sticking right after breakaway (kinetic friction almost the static).
  {
    Plant sticky;
    sticky.Tk = 0.97f * sticky.Ts;
    sticky.b = 0;
    const Result a = run(kOn, motor::kStallTicks, sticky, cmd_steady, 8.0f, kRampMib);
    const Result b = run(kOff, kStallTicksOff, sticky, cmd_steady, 8.0f, kRampMib);
    print_row("re-sticking plant, Ts 45 Tk 43.6", b, a);
    std::printf("      after: %d stuck / %d breakaways in 8 s, integrator max while stuck %.1f A, "
                "trip %.2f s; before: trip %.2f s\n",
                a.stuck_events, a.breakaways, (double)a.max_integ_stuck, (double)a.t_trip,
                (double)b.t_trip);
    CHECK(a.max_integ_stuck <= motor::kStuckIntegAmps + 1e-3f);
    CHECK(a.stuck_events <= (int)(8.0f / motor::kStuckNoStepS)); // at most one per window
  }

  // 6. Folded ceiling: the clamp never exceeds amps.
  {
    Plant pl;
    pl.Ts = 23.0f; // 14.7 A: breaks away only under the 15 A ceiling, after being stuck
    pl.Tk = 15.0f;
    const Result b = run(kOff, kStallTicksOff, pl, cmd_twist, 6.0f, kRampMib, motor::kContAmps);
    const Result a = run(kOn, motor::kStallTicks, pl, cmd_twist, 6.0f, kRampMib, motor::kContAmps);
    print_row("ceiling 15 A, Ts 23 Tk 15", b, a);
    CHECK(a.stuck_events >= 1);
    CHECK(a.max_integ_stuck <= motor::kContAmps + 1e-3f);
    CHECK(a.max_iq <= motor::kContAmps + 1e-3f);
  }

  // 7. Reversal while stuck.
  {
    Plant pl;
    const Result b = run(kOff, kStallTicksOff, pl, cmd_reverse, 6.0f, kRampMib);
    const Result a = run(kOn, motor::kStallTicks, pl, cmd_reverse, 6.0f, kRampMib);
    print_row("+1.6 -> -1.6 rad/s at 1.0 s", b, a);
    CHECK(a.released >= 1);
    CHECK(a.max_integ_stuck <= motor::kStuckIntegAmps + 1e-3f);
  }

  // 8. Sensitivity of the first guesses: kBreakawayKeep x kStuckRampApS, means
  //    (and worst) over the seven twist plants above. For tuning on the chair.
  {
    auto sweep = [&](const char *name, const Params &p, int stall, CmdFn cmd = cmd_twist) {
      float brk = 0, over = 0, worst_over = 0, mean = 0, worst_mean = 9, past = 0;
      for (const auto &c : cases) {
        Plant pl;
        pl.J = c.J;
        pl.Ts = c.Ts;
        pl.Tk = c.Tk;
        const Result r = run(p, stall, pl, cmd, 6.0f, kRampMib);
        const float m = r.mean_cmd_rpm != 0 ? r.mean_rpm / r.mean_cmd_rpm : 0;
        brk += r.t_break / 7;
        over += r.overshoot_rpm / kRadSToRpm / 7;
        worst_over = std::max(worst_over, r.overshoot_rpm / kRadSToRpm);
        past = std::max(past, r.over_max_rpm / kRadSToRpm);
        mean += m / 7;
        worst_mean = std::min(worst_mean, m);
      }
      std::printf("  %-26s | brk %.2f s | over cmd %.2f (worst %.2f) rad/s | past the largest "
                  "command, worst %.2f rad/s | mean/cmd %.2f (worst %.2f)\n",
                  name, (double)brk, (double)over, (double)worst_over, (double)past, (double)mean,
                  (double)worst_mean);
    };
    std::printf("  sensitivity, twist plants (hold %.0f rpm, no step %.2f s):\n",
                (double)motor::kStuckHoldRpm, (double)motor::kStuckNoStepS);
    sweep("before D58", kOff, kStallTicksOff);
    {
      Params p = kImageA; // the first guesses, before the chair retune
      p.no_step_s = 0.30f;
      p.ramp_a_s = 10.0f;
      p.integ_amps = 20.0f;
      sweep("0.30 s, 10 A/s, 20 A", p, motor::kStallTicks);
    }
    // One of the three chair values at a time, and the bleed, around the retune.
    struct Alt {
      const char *name;
      float no_step, ramp, clamp, keep;
    };
    for (const Alt &x : {Alt{"0.20 s, 25 A/s, 25 A", 0.20f, 25.0f, 25.0f, 0.7f},
                         Alt{"0.20 s, 15 A/s, 25 A", 0.20f, 15.0f, 25.0f, 0.7f},
                         Alt{"0.30 s, 25 A/s, 25 A", 0.30f, 25.0f, 25.0f, 0.7f},
                         Alt{"0.20 s, 25 A/s, 25 A, k.5", 0.20f, 25.0f, 25.0f, 0.5f}}) {
      Params p = kImageA;
      p.no_step_s = x.no_step;
      p.ramp_a_s = x.ramp;
      p.integ_amps = x.clamp;
      p.keep = x.keep;
      sweep(x.name, p, motor::kStallTicks);
    }
    for (int bs : {1, 2, 3, 4}) {
      Params p = kImageA;
      p.break_steps = bs;
      char name[40];
      std::snprintf(name, sizeof(name), "this PR, break %d step%s", bs, bs > 1 ? "s" : "");
      sweep(name, p, motor::kStallTicks);
    }
    for (float ramp : {10.0f, 15.0f, 20.0f}) {
      for (float keep : {0.7f, 0.85f, 1.0f}) {
        Params p = kImageA;
        p.ramp_a_s = ramp;
        p.keep = keep;
        char name[40];
        std::snprintf(name, sizeof(name), "ramp %2.0f A/s, keep %.2f", (double)ramp, (double)keep);
        sweep(name, p, motor::kStallTicks);
      }
    }

    // 9. D58b: the overshoot limiter, a 25 A stuck clamp, and a 5 rpm threshold.
    {
      Params lim = kImageA;
      lim.overshoot_band_rpm = 4.0f;
      Params lim25 = lim;
      lim25.integ_amps = 25.0f;
      Params lim25t5 = lim25;
      lim25t5.min_target_rpm = 5.0f;
      struct Row {
        const char *name;
        Params p;
        int stall;
      };
      const Row rows[] = {{"before D58", kOff, kStallTicksOff},
                          {"image A (6095f5f)", kImageA, motor::kStallTicks},
                          {"A + limiter (20 A)", lim, motor::kStallTicks},
                          {"A + limiter + 25 A", lim25, motor::kStallTicks},
                          {"A + limiter + 25 A + 5 rpm", lim25t5, motor::kStallTicks},
                          {"this build (kOn)", kOn, motor::kStallTicks}};
      std::printf("  D58b, twist 1.85 -> 1.35 rad/s (wheel 17.7 -> 12.9 rpm):\n");
      for (const Row &r : rows)
        sweep(r.name, r.p, r.stall);
      std::printf(
          "  D58b, slow twist 0.9 -> 0.6 rad/s (wheel 8.6 -> 5.7 rpm, the MIB's lower twist "
          "speed):\n");
      for (const Row &r : rows)
        sweep(r.name, r.p, r.stall, cmd_twist_slow);
      std::printf("  D58b, stuck clamp with the limiter and 5 rpm (twist / slow twist):\n");
      for (float clamp : {20.0f, 22.5f, 25.0f, 27.5f, 30.0f}) {
        Params p = lim25t5;
        p.integ_amps = clamp;
        char name[40];
        std::snprintf(name, sizeof(name), "limiter, 5 rpm, %.1f A", (double)clamp);
        sweep(name, p, motor::kStallTicks);
        sweep(name, p, motor::kStallTicks, cmd_twist_slow);
      }
      // The final constants, asserted: overshoot no worse than before D58 on the
      // slow twist (the fast twist is asserted in 1), per plant past the largest
      // command and on the mean over the plants.
      float ob = 0, oa = 0;
      for (const auto &c : cases) {
        Plant pl;
        pl.J = c.J;
        pl.Ts = c.Ts;
        pl.Tk = c.Tk;
        const Result b = run(kOff, kStallTicksOff, pl, cmd_twist_slow, 6.0f, kRampMib);
        const Result a = run(kOn, motor::kStallTicks, pl, cmd_twist_slow, 6.0f, kRampMib);
        CHECK(a.over_max_rpm <= b.over_max_rpm + 0.5f);
        CHECK(a.max_iq <= motor::kMaxAmps + 1e-3f);
        CHECK(a.t_trip < 0 || b.t_trip > 0);
        ob += b.overshoot_rpm;
        oa += a.overshoot_rpm;
      }
      CHECK(oa <= ob);

      // A blocked wheel under a 6 rpm command must trip; a rest hold never does.
      {
        Plant held;
        held.Ts = 1e9f;
        const Result b = run(kOff, kStallTicksOff, held, cmd_six_rpm, 20.0f, kRampMib);
        const Result ia = run(kImageA, motor::kStallTicks, held, cmd_six_rpm, 20.0f, kRampMib);
        const Result a = run(kOn, motor::kStallTicks, held, cmd_six_rpm, 20.0f, kRampMib);
        Params p5 = kOn;
        p5.min_target_rpm = 5.0f;
        const Result a5 = run(p5, motor::kStallTicks, held, cmd_six_rpm, 20.0f, kRampMib);
        std::printf("  blocked wheel, 6 rpm command: trip before D58 %.2f s, image A %.2f s, this "
                    "build %.2f s; with a 5 rpm threshold %.2f s (stuck %d, integrator max %.1f A, "
                    "heat max %.0f %%)\n",
                    (double)b.t_trip, (double)ia.t_trip, (double)a.t_trip, (double)a5.t_trip,
                    a5.stuck_events, (double)a5.max_integ_stuck, (double)(100 * a5.heat_max_frac));
        // The guard sees a stuck wheel under a command below its own 10 rpm.
        CHECK(a5.t_trip > 0 && a5.t_trip < 6.0f);
        if (motor::kStuckMinTargetRpm < 6.0f)
          CHECK(a.t_trip > 0 && a.t_trip < 6.0f);
        Plant creep;
        creep.creep_steps_s = 0.5f; // pushed along at rest (a slope, a hand)
        const Result r = run(kOn, motor::kStallTicks, creep, cmd_zero, 30.0f, kRampMib);
        std::printf("  rest hold, wheel pushed 0.5 steps/s for 30 s: trip %.2f s, stuck %d\n",
                    (double)r.t_trip, r.stuck_events);
        CHECK(r.t_trip < 0 && r.stuck_events == 0);
        const Result r5 = run(p5, motor::kStallTicks, creep, cmd_zero, 30.0f, kRampMib);
        CHECK(r5.t_trip < 0 && r5.stuck_events == 0); // and with a 5 rpm threshold
      }

      // Decelerations: the setpoint ramps down faster than the wheel coasts.
      // The loop brakes (torque against motion), which the limiter never touches.
      {
        Plant easy;
        easy.Ts = 10.0f;
        easy.Tk = 7.0f;
        for (float ramp : {kRampMib, motor::kMaxAccelRpmS}) {
          const Result ia = run(kImageA, motor::kStallTicks, easy, cmd_go_stop, 5.0f, ramp,
                                motor::kMaxAmps, true);
          const Result a =
              run(kOn, motor::kStallTicks, easy, cmd_go_stop, 5.0f, ramp, motor::kMaxAmps, true);
          float dw = 0, last_a = 0, last_ia = 0;
          for (size_t k = 0; k < a.w_trace.size(); k++) {
            dw = std::max(dw, std::fabs(a.w_trace[k] - ia.w_trace[k]));
            if (std::fabs(a.w_trace[k]) > 0.01f)
              last_a = k * 0.001f;
            if (std::fabs(ia.w_trace[k]) > 0.01f)
              last_ia = k * 0.001f;
          }
          std::printf("  2 rad/s then stop, board ramp %.0f rpm/s: speed differs by at most %.3f "
                      "rad/s from image A; stopped at %.2f / %.2f s\n",
                      (double)ramp, (double)dw, (double)last_ia, (double)last_a);
        }
      }
    }
  }

  // 10. D59 (fw 0.4.27): the kDriveMaxAmps ceiling (22 A) and the 20 A stuck
  //     clamp, against 0.4.26 (30 A ceiling, 25 A clamp). Sections 1-9 run at
  //     the 30 A ceiling (amps_cap's default), so they judge the detector
  //     alone; this one judges the ceiling. A plant needs Ts / Kt of iq to
  //     break away; under the ceiling it cannot, and the stall guard trips.
  {
    Params v26 = kOn;
    v26.integ_amps = 25.0f;
    const float cap = motor::kDriveMaxAmps;
    std::printf(
        "  D59, 0.4.26 (30 A ceiling, 25 A clamp) / 0.4.27 (%.0f A ceiling, %.0f A clamp):\n",
        (double)cap, (double)motor::kStuckIntegAmps);
    struct Twist {
      CmdFn fn;
      const char *what;
    };
    const Twist twists[] = {{cmd_twist, "twist 1.85 -> 1.35 rad/s"},
                            {cmd_twist_slow, "slow twist 0.9 -> 0.6 rad/s"}};
    for (const Twist &tw : twists) {
      int lost = 0, both = 0;
      float brk_o = 0, brk_a = 0, sum_over_o = 0, sum_over_a = 0, past_o = 0, past_a = 0;
      std::printf("    %s\n", tw.what);
      for (const auto &c : cases) {
        Plant pl;
        pl.J = c.J;
        pl.Ts = c.Ts;
        pl.Tk = c.Tk;
        const Result o = run(v26, motor::kStallTicks, pl, tw.fn, 6.0f, kRampMib, motor::kMaxAmps);
        const Result a = run(kOn, motor::kStallTicks, pl, tw.fn, 6.0f, kRampMib, cap);
        const float need = c.Ts / motor::kKt;
        std::printf("    %-30s needs %4.1f A | brk %5.2f / %5.2f s | trip %5.2f / %5.2f s | iq max "
                    "%4.1f / %4.1f A | over cmd %.2f / %.2f, past largest %.2f / %.2f rad/s\n",
                    c.name, (double)need, (double)o.t_break, (double)a.t_break, (double)o.t_trip,
                    (double)a.t_trip, (double)o.max_iq, (double)a.max_iq,
                    (double)(o.overshoot_rpm / kRadSToRpm), (double)(a.overshoot_rpm / kRadSToRpm),
                    (double)(o.over_max_rpm / kRadSToRpm), (double)(a.over_max_rpm / kRadSToRpm));
        CHECK(a.max_iq <= cap + 1e-3f);
        CHECK(a.max_integ_stuck <= motor::kStuckIntegAmps + 1e-3f);
        if (need < cap - 0.5f) // under the ceiling: breaks away, no trip
          CHECK(a.t_break > 0 && a.t_trip < 0);
        // Over it: never breaks away. Under the fast twist (above the guard's
        // 10 rpm) the guard trips; under the slow one (8.6 rpm) neither the
        // detector nor the guard sees motion wanted, as in 0.4.26 (whose Ts 45
        // plants did not break away there either), and the budget folds the
        // ceiling to kContAmps.
        if (need > cap) {
          CHECK(a.t_break < 0);
          if (tw.fn == cmd_twist)
            CHECK(a.t_trip > 0 && a.t_trip < 6.0f);
        }
        if (o.t_break > 0 && a.t_break < 0)
          lost++;
        if (o.t_break > 0 && a.t_break > 0) {
          both++;
          brk_o += o.t_break;
          brk_a += a.t_break;
          sum_over_o += o.overshoot_rpm;
          sum_over_a += a.overshoot_rpm;
          past_o = std::max(past_o, o.over_max_rpm);
          past_a = std::max(past_a, a.over_max_rpm);
        }
      }
      const float k = both > 0 ? 1.0f / both : 0.0f;
      std::printf("    %s: %d of 7 plants no longer break away (stall trip); the %d that still do: "
                  "brk %.2f / %.2f s, over cmd %.2f / %.2f rad/s, past largest %.2f / %.2f rad/s\n",
                  tw.what, lost, both, (double)(brk_o * k), (double)(brk_a * k),
                  (double)(sum_over_o * k / kRadSToRpm), (double)(sum_over_a * k / kRadSToRpm),
                  (double)(past_o / kRadSToRpm), (double)(past_a / kRadSToRpm));
    }
    if (const char *dir = std::getenv("STUCK_SIM_CSV")) {
      // Two plants, 1 ms rows, for the PR figure: the nominal one (needs
      // 28.8 A) and Ts 30 (19.2 A), 0.4.26 and 0.4.27.
      Plant hard, easy;
      easy.Ts = 30.0f;
      easy.Tk = 20.0f;
      const Result h6 =
          run(v26, motor::kStallTicks, hard, cmd_twist, 5.0f, kRampMib, motor::kMaxAmps, true);
      const Result h7 = run(kOn, motor::kStallTicks, hard, cmd_twist, 5.0f, kRampMib, cap, true);
      const Result e6 =
          run(v26, motor::kStallTicks, easy, cmd_twist, 5.0f, kRampMib, motor::kMaxAmps, true);
      const Result e7 = run(kOn, motor::kStallTicks, easy, cmd_twist, 5.0f, kRampMib, cap, true);
      const std::string path = std::string(dir) + "/ceiling_sim_twist.csv";
      if (FILE *f = std::fopen(path.c_str(), "w")) {
        std::fprintf(f, "t_s,cmd_rad_s,ts45_v26_w,ts45_v26_iq,ts45_v27_w,ts45_v27_iq,ts30_v26_w,"
                        "ts30_v26_iq,ts30_v27_w,ts30_v27_iq\n");
        const size_t n =
            std::min({h6.w_trace.size(), h7.w_trace.size(), e6.w_trace.size(), e7.w_trace.size()});
        for (size_t k = 0; k < n; k++)
          std::fprintf(f, "%.3f,%.4f,%.4f,%.3f,%.4f,%.3f,%.4f,%.3f,%.4f,%.3f\n",
                       (double)(k * 0.001f), (double)(h6.cmd_trace[k] / kRadSToRpm),
                       (double)h6.w_trace[k], (double)h6.iq_trace[k], (double)h7.w_trace[k],
                       (double)h7.iq_trace[k], (double)e6.w_trace[k], (double)e6.iq_trace[k],
                       (double)e7.w_trace[k], (double)e7.iq_trace[k]);
        std::fclose(f);
        std::printf("    wrote %s\n", path.c_str());
      }
    }
    // Where the ceiling bites, J 3.4, Tk 0.67 Ts, the twist.
    {
      float last = 0, t_last = 0;
      for (float ts = 20.0f; ts <= 46.0f; ts += 1.0f) {
        Plant pl;
        pl.Ts = ts;
        pl.Tk = 0.67f * ts;
        const Result a = run(kOn, motor::kStallTicks, pl, cmd_twist, 6.0f, kRampMib, cap);
        if (a.t_break > 0) {
          last = ts;
          t_last = a.t_break;
        }
      }
      std::printf(
          "    twist, largest static friction that still breaks away: Ts %.0f N.m (%.1f A), "
          "at %.2f s\n",
          (double)last, (double)(last / motor::kKt), (double)t_last);
      CHECK(last / motor::kKt <= cap);
    }
    // Blocked wheels: the trip, 0.4.26 / 0.4.27.
    {
      Plant held;
      held.Ts = 1e9f;
      const Result o =
          run(v26, motor::kStallTicks, held, cmd_steady, 8.0f, kRampMib, motor::kMaxAmps);
      const Result a = run(kOn, motor::kStallTicks, held, cmd_steady, 8.0f, kRampMib, cap);
      const Result o2 =
          run(v26, motor::kStallTicks, held, cmd_big, 8.0f, motor::kMaxAccelRpmS, motor::kMaxAmps);
      const Result a2 =
          run(kOn, motor::kStallTicks, held, cmd_big, 8.0f, motor::kMaxAccelRpmS, cap);
      Plant spring;
      spring.Ts = 1e9f;
      spring.spring_nm_rad = motor::kKt * motor::kMaxAmps / (1.5f * kStepRad);
      const Result o3 =
          run(v26, motor::kStallTicks, spring, cmd_steady, 20.0f, kRampMib, motor::kMaxAmps);
      const Result a3 = run(kOn, motor::kStallTicks, spring, cmd_steady, 20.0f, kRampMib, cap);
      std::printf(
          "    blocked wheel trip: held, 1.85 rad/s %.2f / %.2f s (heat max %.0f / %.0f %%); "
          "held, 60 rpm step %.2f / %.2f s; spring (bounces) %.2f / %.2f s\n",
          (double)o.t_trip, (double)a.t_trip, (double)(100 * o.heat_max_frac),
          (double)(100 * a.heat_max_frac), (double)o2.t_trip, (double)a2.t_trip, (double)o3.t_trip,
          (double)a3.t_trip);
      CHECK(a.t_trip > 0 && a.t_trip < 6.0f);
      CHECK(a2.t_trip > 0 && a2.t_trip < 6.0f);
      CHECK(a3.t_trip > 0 && a3.t_trip < 6.0f);
      CHECK(a.max_iq <= cap + 1e-3f && a2.max_iq <= cap + 1e-3f && a3.max_iq <= cap + 1e-3f);
    }
  }
}

// ---- I^2t budget: 3 s at the stuck clamp -------------------------------------------------

static void test_budget() {
  constexpr float kCont2 = motor::kContAmps * motor::kContAmps;
  constexpr float kBudget = (motor::kMaxAmps * motor::kMaxAmps - kCont2) * motor::kPeakSeconds;
  const float window_s = motor::kStallTicks / 20000.0f;
  const float a2 = motor::kStuckIntegAmps * motor::kStuckIntegAmps - kCont2;
  const float heat = a2 * window_s;
  const float i2 = motor::kMaxAmps * motor::kMaxAmps - kCont2;
  // Integrator alone at the stuck clamp, and iq at the 30 A ceiling (what a
  // stuck wheel draws: Kp x 15 rpm adds 10.5 A to the integrator).
  std::printf("  budget %.0f A^2s, full ceiling until %.0f (75 %%); %.0f A for %.1f s uses %.0f "
              "(%.0f %%): %s, at %.2f s; at the 30 A ceiling the fold starts at %.2f s\n",
              (double)kBudget, (double)(0.75f * kBudget), (double)motor::kStuckIntegAmps,
              (double)window_s, (double)heat, (double)(100 * heat / kBudget),
              heat < 0.75f * kBudget ? "no fold" : "folds inside the window",
              (double)(0.75f * kBudget / a2), (double)(0.75f * kBudget / i2));
  // Whatever the fold, the stuck clamp is min(ceiling, kStuckIntegAmps) and the
  // guard judges against it, so a folded ceiling keeps the guard armed (the
  // held-wheel and blocked-wheel runs above assert the trip).
  CHECK(heat <= kBudget * 1.0f);
  // D59: a stuck wheel now draws at most kDriveMaxAmps (test_supervisor
  // checks the cap's fold timing at it, tick for tick).
  const float d2 = motor::kDriveMaxAmps * motor::kDriveMaxAmps - kCont2;
  std::printf("  at the %.0f A drive ceiling the fold starts at %.2f s; the stall window uses %.0f "
              "%% of the budget\n",
              (double)motor::kDriveMaxAmps, (double)(0.75f * kBudget / d2),
              (double)(100 * d2 * window_s / kBudget));
  CHECK(d2 * window_s < 0.75f * kBudget); // no fold inside the stall window
}

int main() {
  test_detector();
  test_overshoot_cap();
  test_stall_guard();
  test_stall_latch();
  test_evidence();
  test_budget();
  test_simulation();
  std::printf("%s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
