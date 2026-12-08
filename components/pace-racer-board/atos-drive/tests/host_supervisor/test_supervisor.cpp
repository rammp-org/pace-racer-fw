// Host test for the D40 changes: the profile acceleration ceiling as the
// supervisor applies it (ARMED velocity, SAFE_STOPPING, HOLDING), and the
// rising-only iq slew in foc_math.hpp. Built once per motor profile.

#include <cmath>
#include <cstdio>
#include <string_view>

#include "drive_supervisor.hpp"
#include "foc_math.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)
static bool near(float a, float b, float tol = 1e-3f) { return std::fabs(a - b) <= tol; }

// The plant as the supervisor sees it, and what its hooks last asked for.
struct Fake {
  supervisor::Measured m;
  float vel_rpm{NAN}, vel_ramp{NAN};
  float pos_maxrpm{NAN};
  int velocity_calls{0}, position_calls{0};
  float cap{NAN}; ///< cap_amps of the last torque / velocity / position call
};
static float g_lim_amps = NAN; ///< what Hooks::max_amps ('lim') returns; NAN = unset

static supervisor::Supervisor make(Fake &f) {
  supervisor::Hooks h;
  h.coast = [] {};
  h.uncoast = [] {};
  h.idle = [] {};
  h.reset_controllers = [] {};
  h.torque = [&f](float, float cap, float) { f.cap = cap; };
  h.velocity = [&f](float rpm, float ramp, float cap, float) {
    f.vel_rpm = rpm;
    f.vel_ramp = ramp;
    f.cap = cap;
    f.velocity_calls++;
  };
  h.position = [&f](float, float maxrpm, float cap, bool) {
    f.pos_maxrpm = maxrpm;
    f.cap = cap;
    f.position_calls++;
  };
  h.max_amps = [] { return std::isnan(g_lim_amps) ? 1e9f : g_lim_amps; };
  h.measure = [&f] { return f.m; };
  return supervisor::Supervisor(std::move(h), rammp::AxisId::DRIVE_LEFT);
}

static rammp::MotorCommand vel_cmd(uint8_t seq, float rad_s, float accel) {
  rammp::MotorCommand c{};
  c.seq = seq;
  c.requested_state = rammp::RequestedState::ARMED;
  c.mode = rammp::ControlMode::VELOCITY;
  c.velocity = rad_s;
  c.accel_limit = accel;
  return c;
}

static void tick(supervisor::Supervisor &s) {
  g_fake_now_us += 10000; // the 100 Hz supervisor tick
  s.tick();
}

static void test_accel_ceiling() {
  Fake f;
  auto s = make(f);
  const float ceil = motor::kMaxAccelRpmS; // rpm/s, 0 = none
  g_fake_now_us = 1000000;

  // accel_limit 0: the ceiling where the profile has one, else a step.
  s.on_command(vel_cmd(1, 3.0f, 0.0f));
  tick(s);
  CHECK(s.board_state() == rammp::BoardState::ARMED);
  CHECK(near(f.vel_rpm, 3.0f * motor::kRadSToRpm));
  if (ceil > 0) {
    CHECK(near(f.vel_ramp, ceil, 0.01f));
    CHECK(near(s.state().accel_limit_eff, ceil * motor::kRpmToRadS));
  } else {
    CHECK(f.vel_ramp >= 1.0e5f);
    CHECK(s.state().accel_limit_eff == 0.0f);
  }

  // A request under the ceiling passes; one over it is clamped to it.
  s.on_command(vel_cmd(2, 3.0f, 5.0f));
  tick(s);
  CHECK(near(f.vel_ramp, 5.0f * motor::kRadSToRpm, 0.01f));
  s.on_command(vel_cmd(3, 3.0f, 100.0f));
  tick(s);
  CHECK(near(f.vel_ramp, ceil > 0 ? ceil : 100.0f * motor::kRadSToRpm, 0.01f));

  // hub20: the ceiling sits above the MIB NORMAL worst case per wheel
  // (1.0 m/s^2 linear + 2.0 rad/s^2 yaw, 0.254 m wheel, 0.558 m track).
  if (ceil > 0 && motor::kName == std::string_view("hub20")) {
    const float r = 0.127f, half_track = 0.279f;
    const float normal_rad_s2 = (1.0f + 2.0f * half_track) / r;
    CHECK(ceil * motor::kRpmToRadS > normal_rad_s2);
  }

  // SAFE_STOP with accel_limit 0: the stop-path ramp, not the drive ceiling.
  auto stop = vel_cmd(4, 3.0f, 0.0f);
  stop.requested_state = rammp::RequestedState::SAFE_STOP;
  f.m.velocity_rad_s = 3.0f;
  s.on_command(stop);
  tick(s);
  CHECK(s.board_state() == rammp::BoardState::SAFE_STOPPING);
  CHECK(near(f.vel_rpm, 0.0f));
  CHECK(near(f.vel_ramp, motor::kSafeStopRampRpmS, 0.01f));

  // Stopped: HOLDING runs the position loop, which has no setpoint ramp.
  f.m.velocity_rad_s = 0.0f;
  stop.seq = 5;
  s.on_command(stop);
  tick(s);
  CHECK(s.board_state() == rammp::BoardState::HOLDING);
  CHECK(f.position_calls > 0);
  CHECK(near(f.pos_maxrpm, motor::kHoldMaxRpm));
}

// D59: kDriveMaxAmps is the cap with torque_limit 0 and the upper bound on any
// torque_limit, in every mode and in safe stop; torque_limit_eff reports it.
static void test_drive_ceiling() {
  using rammp::ControlMode;
  const float ceil_a = motor::kDriveMaxAmps;
  const float ceil_nm = ceil_a * motor::kKt;
  if (motor::kName == std::string_view("hub20"))
    CHECK(ceil_a == 22.0f);
  else
    CHECK(ceil_a == motor::kMaxAmps); // off: as before
  uint8_t seq = 1;
  for (ControlMode mode :
       {ControlMode::TORQUE, ControlMode::VELOCITY, ControlMode::POSITION, ControlMode::HOLD}) {
    Fake f;
    auto s = make(f);
    g_fake_now_us = 1000000;
    for (float lim : {0.0f, 1.5f * ceil_nm, 1000.0f, 0.5f * ceil_nm}) {
      auto c = vel_cmd(seq++, 1.0f, 0.0f);
      c.mode = mode;
      c.torque = 1000.0f; // asks for far more than any cap
      c.torque_limit = lim;
      f.cap = NAN;
      s.on_command(c);
      tick(s);
      CHECK(s.board_state() == rammp::BoardState::ARMED);
      const float want = lim > 0 && lim < ceil_nm ? lim : ceil_nm;
      CHECK(near(s.state().torque_limit_eff, want, 1e-3f));
      CHECK(near(f.cap, want / motor::kKt, 1e-3f));
    }
    // A lower 'lim' (Hooks::max_amps) still wins.
    g_lim_amps = 0.5f * ceil_a;
    auto c = vel_cmd(seq++, 1.0f, 0.0f);
    c.mode = mode;
    s.on_command(c);
    tick(s);
    CHECK(near(f.cap, 0.5f * ceil_a, 1e-3f));
    g_lim_amps = NAN;
    // Safe stop takes its cap from the same place.
    auto stop = vel_cmd(seq++, 1.0f, 0.0f);
    stop.mode = mode;
    stop.torque_limit = 1000.0f;
    stop.requested_state = rammp::RequestedState::SAFE_STOP;
    f.m.velocity_rad_s = 3.0f;
    s.on_command(stop);
    tick(s);
    CHECK(s.board_state() == rammp::BoardState::SAFE_STOPPING);
    CHECK(near(f.cap, ceil_a, 1e-3f));
  }
  std::printf("  %s: drive ceiling %.1f A (%.1f N.m) in TORQUE, VELOCITY, POSITION, HOLD and safe "
              "stop\n",
              motor::kName, (double)ceil_a, (double)ceil_nm);

  // The budget at a steady kDriveMaxAmps: the cap stays at it until the fold
  // reaches it, then follows the fold down (hub20: 3.9 s full, 22 A to 4.6 s).
  if (motor::kContAmps < motor::kMaxAmps) {
    Fake f;
    auto s = make(f);
    g_fake_now_us = 1000000;
    float t_below = -1;
    for (int i = 0; i < 1000 && t_below < 0; i++) {
      f.m.iq = f.cap > 0 ? f.cap : ceil_a; // the wheel draws whatever it is allowed
      auto c = vel_cmd(seq++, 1.0f, 0.0f);
      s.on_command(c);
      tick(s);
      if (f.cap < ceil_a - 0.01f)
        t_below = i * 0.01f;
    }
    const float cont2 = motor::kContAmps * motor::kContAmps;
    const float budget = (motor::kMaxAmps * motor::kMaxAmps - cont2) * motor::kPeakSeconds;
    const float frac = (ceil_a - motor::kContAmps) / (motor::kMaxAmps - motor::kContAmps);
    const float expect = (budget - frac * 0.25f * budget) / (ceil_a * ceil_a - cont2);
    std::printf("  %s: at a steady %.0f A the cap first drops at %.2f s (expected %.2f s; the fold "
                "starts at %.2f s)\n",
                motor::kName, (double)ceil_a, (double)t_below, (double)expect,
                (double)(0.75f * budget / (ceil_a * ceil_a - cont2)));
    CHECK(t_below > 0 && near(t_below, expect, 0.05f));
  }
}

static void test_slew_rising() {
  using foc::slew_rising;
  // Off: anything passes.
  CHECK(slew_rising(30.0f, 0.0f, 0.0f) == 30.0f);
  // Rising either way is limited to one step.
  CHECK(near(slew_rising(30.0f, 0.0f, 0.1f), 0.1f));
  CHECK(near(slew_rising(30.0f, 5.0f, 0.1f), 5.1f));
  CHECK(near(slew_rising(-30.0f, -5.0f, 0.1f), -5.1f));
  // Toward zero is immediate.
  CHECK(slew_rising(2.0f, 30.0f, 0.1f) == 2.0f);
  CHECK(slew_rising(0.0f, -30.0f, 0.1f) == 0.0f);
  // A sign change drops to zero at once, then rises.
  CHECK(near(slew_rising(-30.0f, 20.0f, 0.1f), -0.1f));
  CHECK(near(slew_rising(30.0f, -20.0f, 0.1f), 0.1f));
  // Inside the step: exact.
  CHECK(slew_rising(5.05f, 5.0f, 0.1f) == 5.05f);

  // The profile rate at the 20 kHz tick: a full kMaxAmps rise takes
  // kMaxAmps / kIqSlewAPerMs ms, and the unload back to 0 one tick.
  if (motor::kIqSlewAPerMs > 0) {
    const float dt = 50.0e-6f, step = motor::kIqSlewAPerMs * 1000.0f * dt;
    float iq = 0.0f;
    int ticks = 0;
    while (iq < motor::kMaxAmps && ticks < 100000) {
      iq = slew_rising(motor::kMaxAmps, iq, step);
      ticks++;
    }
    const float ms = ticks * dt * 1000.0f;
    CHECK(near(ms, motor::kMaxAmps / motor::kIqSlewAPerMs, 0.1f));
    std::printf("  %s: 0 -> %.0f A in %.2f ms at %.1f A/ms\n", motor::kName, motor::kMaxAmps, ms,
                motor::kIqSlewAPerMs);
    CHECK(slew_rising(0.0f, iq, step) == 0.0f);
  }
}

// D44, D45: hub20 boots its drive wheels on their own entries (one pair for both since
// D45); every other profile, and an unassigned axis, on the profile's hall defaults.
static void test_hall_gains_for_axis() {
  const auto fallback = motor::hall_gains_for_axis(255);
  CHECK(near(fallback.kp, motor::kSpeedKpHall) && near(fallback.ki, motor::kSpeedKiHall));
#if defined(ATOS_MOTOR_HUB20)
  const auto l = motor::hall_gains_for_axis(2), r = motor::hall_gains_for_axis(3);
  CHECK(near(l.kp, 0.7f) && near(l.ki, 0.6f));
  CHECK(near(r.kp, 0.7f) && near(r.ki, 0.6f));
  CHECK(near(motor::kHallPllHz, 2.0f) && near(motor::kDefaultVoltLimit, 22.0f));
  CHECK(motor::kDefaultVoltLimit <= motor::kMaxPhaseVolts);
#else
  CHECK(near(motor::hall_gains_for_axis(2).kp, motor::kSpeedKpHall));
#if defined(ATOS_MOTOR_FLATBOT)
  CHECK(near(motor::kHallPllHz, 3.0f));
#else
  CHECK(near(motor::kHallPllHz, 10.0f));
#endif
#endif
  // Inside the MotorTuning bounds, so a tune from the MIB can always reach them.
  for (int a : {2, 3, 255}) {
    const auto g = motor::hall_gains_for_axis(a);
    CHECK(g.kp >= motor::kTuneKpMinRpm && g.kp <= motor::kTuneKpMaxRpm);
    CHECK(g.ki >= motor::kTuneKiMinRpm && g.ki <= motor::kTuneKiMaxRpm);
  }
  CHECK(motor::kHallPllHz >= motor::kTunePllMinHz && motor::kHallPllHz <= motor::kTunePllMaxHz);
}

// Command-stream statistics (PACE?health "cmd"): gaps, lost and reordered
// seq, stream breaks and watchdog trips, without changing what the watchdog does.
static void test_cmd_stats() {
  Fake f;
  auto s = make(f);
  g_fake_now_us = 5000000;
  const auto send = [&](uint8_t seq, uint32_t after_ms) {
    g_fake_now_us += (int64_t)after_ms * 1000;
    auto c = vel_cmd(seq, 1.0f, 0.0f);
    s.on_command(c);
    s.tick();
  };
  send(10, 0); // first command: a stream begins, no gap yet
  auto st = s.cmd_stats();
  CHECK(st.received == 1 && st.streams == 1 && st.gap_max_ms == 0);
  CHECK(s.board_state() == rammp::BoardState::ARMED);

  send(11, 50);
  send(12, 50);
  st = s.cmd_stats();
  CHECK(st.received == 3 && st.gap_max_ms == 50 && st.seq_lost == 0 && st.seq_reorder == 0);
  CHECK(st.tick_gap_max_ms == 50); // this test ticks once per command
  CHECK(st.gaps_half == 0 && st.gaps_watchdog == 0 && st.age_max_armed_ms == 0);

  // Two commands lost on the way: seq skips 13 and 14, the gap is 150 ms.
  send(15, 150);
  st = s.cmd_stats();
  CHECK(st.seq_lost == 2 && st.gap_max_ms == 150 && st.gaps_half == 1 && st.gaps_watchdog == 0);
  CHECK(st.watchdog_trips == 0 && s.board_state() == rammp::BoardState::ARMED);

  // A late duplicate and a wrap are told apart: 15 again is a reorder, 255 -> 0 is +1.
  send(15, 20);
  CHECK(s.cmd_stats().seq_reorder == 1);
  send(255, 20);
  const uint32_t lost_before_wrap = s.cmd_stats().seq_lost;
  send(0, 20);
  CHECK(s.cmd_stats().seq_lost == lost_before_wrap);

  // 250 ms without a command while ARMED: the watchdog stops the drive, once.
  for (int i = 0; i < 25; i++)
    tick(s);
  CHECK(s.board_state() != rammp::BoardState::ARMED);
  CHECK(s.cmd_stats().watchdog_trips == 1);
  for (int i = 0; i < 25; i++)
    tick(s);
  st = s.cmd_stats();
  CHECK(st.watchdog_trips == 1);
  // The oldest command a tick saw while ARMED is the one that tripped it.
  CHECK(st.age_max_armed_ms >= motor::kWatchdogMs && st.age_max_armed_ms < motor::kWatchdogMs + 20);

  // The next command ends a 500 ms gap: watchdog-sized, still inside the stream.
  send(1, 0);
  st = s.cmd_stats();
  CHECK(st.gaps_watchdog == 1 && st.gap_max_ms == 500);
  CHECK(st.gap_recent_ms >= 500);

  // A MIB that was away for 3 s and restarts its seq: a new stream, not a loss.
  const uint32_t lost = st.seq_lost, reorder = st.seq_reorder, gmax = st.gap_max_ms;
  send(200, 3000);
  st = s.cmd_stats();
  CHECK(st.streams == 2 && st.seq_lost == lost && st.seq_reorder == reorder);
  CHECK(st.gap_max_ms == gmax && st.gap_recent_ms >= 3000);

  // The recent maximum forgets after two 10 s windows of a healthy stream.
  uint8_t seq = 201;
  for (int i = 0; i < 450; i++) // 22.5 s
    send(seq++, 50);
  CHECK(s.cmd_stats().gap_recent_ms == 50);
}

int main() {
  test_drive_ceiling();
  std::printf("profile %s: accel ceiling %.0f rpm/s, iq slew %.1f A/ms\n", motor::kName,
              motor::kMaxAccelRpmS, motor::kIqSlewAPerMs);
  test_accel_ceiling();
  test_slew_rising();
  test_hall_gains_for_axis();
  test_cmd_stats();
  std::printf("%s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
