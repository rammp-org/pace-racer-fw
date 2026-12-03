// Host test for the soft command timeout (D55): a command gap stops the wheel
// as the 200 ms watchdog always did, the wheel recovers by itself on a healthy
// stream, and latches FAULT(WATCHDOG) only after kWatchdogHardMs or on
// flapping. Built once per motor profile.
//
// The plant: the supervisor hands the FOC loop a target and a ramp; the ramp
// itself runs in the FOC task (atos_drive.cpp, HALL_SPEED:
// h_set += clamp(target - h_set, -ramp*dt, ramp*dt)). Plant below copies that
// rule, with the wheel following h_set exactly, so the speed it reports is the
// speed reference the loop would chase. Entering the speed loop from coast
// starts at the measured speed (atos_drive.cpp, mode == HALL && prev_mode !=
// HALL); from HOLDING the reference continues from the hold's output, which
// at rest is 0.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "drive_supervisor.hpp"

static int g_fail = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                  \
      g_fail++;                                                                                    \
    }                                                                                              \
  } while (0)

using rammp::BoardState;
using rammp::ControlMode;
using rammp::FaultCode;
using rammp::RequestedState;

struct Plant {
  enum Loop { COAST, SPEED, POS } loop{COAST};
  bool hiz{true};
  float target_rpm{0}, ramp_rpm_s{0};
  float rpm{0}; ///< wheel speed = the loop's reference
  int uncoasts{0}, coasts{0};
  float max_target_abs{0}; ///< largest |target| handed to the speed loop
  float max_slope{0};      ///< largest |d rpm / dt| the plant moved, rpm/s

  void step(float dt) {
    const float before = rpm;
    if (loop == SPEED && !hiz) {
      const float stepv = ramp_rpm_s * dt;
      rpm += std::clamp(target_rpm - rpm, -stepv, stepv);
    } else if (loop == POS && !hiz) {
      rpm = 0.0f; // the hold at rest
    }
    // Coast: the wheel keeps rolling (no friction modelled).
    max_slope = std::max(max_slope, std::fabs(rpm - before) / dt);
  }
};

struct Rig {
  Plant p;
  supervisor::Measured m;
  supervisor::Supervisor s;
  uint8_t seq{0};
  rammp::MotorCommand proto{};

  static supervisor::Hooks hooks(Plant &p, supervisor::Measured &m) {
    supervisor::Hooks h;
    h.coast = [&p] {
      p.hiz = true;
      p.coasts++;
    };
    h.uncoast = [&p] {
      p.hiz = false;
      p.uncoasts++;
    };
    h.idle = [&p] {
      p.target_rpm = 0;
      p.loop = Plant::COAST;
    };
    h.reset_controllers = [] {};
    h.torque = [](float, float, float) {};
    h.velocity = [&p](float rpm, float ramp, float, float) {
      p.target_rpm = rpm;
      p.ramp_rpm_s = ramp;
      p.loop = Plant::SPEED;
      p.max_target_abs = std::max(p.max_target_abs, std::fabs(rpm));
    };
    h.position = [&p](float, float, float, bool) { p.loop = Plant::POS; };
    h.measure = [&p, &m] {
      m.velocity_rad_s = p.rpm * motor::kRpmToRadS;
      return m;
    };
    return h;
  }

  Rig()
      : s(hooks(p, m), rammp::AxisId::DRIVE_LEFT) {
    g_fake_now_us = 1000000;
    proto.requested_state = RequestedState::ARMED;
    proto.mode = ControlMode::VELOCITY;
    proto.velocity = 3.0f;    // rad/s, 28.6 rpm
    proto.accel_limit = 5.0f; // rad/s^2, 47.7 rpm/s: under every profile's ceiling
  }

  void send() {
    auto c = proto;
    c.seq = ++seq;
    s.on_command(c);
  }
  void tick() {
    g_fake_now_us += 10000; // the 100 Hz supervisor tick
    s.tick();
    p.step(0.01f);
  }
  /// Run for `ms`, a command every `every_ms` (0 = none), the first one now.
  /// Calls `each` after every tick.
  template <typename F> void run(int ms, int every_ms, F each) {
    for (int t = 0; t < ms; t += 10) {
      if (every_ms > 0 && t % every_ms == 0)
        send();
      tick();
      each();
    }
  }
  void run(int ms, int every_ms) {
    run(ms, every_ms, [] {});
  }
  BoardState reported() const { return s.state().state; }
};

static float rpm_of(float rad_s) { return rad_s * motor::kRadSToRpm; }
static float accel_rpm_s(const rammp::MotorCommand &c) {
  const float ceil = motor::kMaxAccelRpmS;
  const float lim = c.accel_limit * motor::kRadSToRpm;
  if (ceil > 0 && (lim <= 0 || lim > ceil))
    return ceil;
  return lim;
}

// Drive at speed, the stream stops for `gap_ms`, comes back at 20 Hz. Returns
// what happened, for the per-gap checks.
struct GapResult {
  bool stopped{false}, faulted{false}, reported_fault{false}, rearmed{false};
  int rearm_after_ms{-1}; ///< from the first returning command
  float max_rpm_after{0}; ///< wheel speed after the stream returned
  float max_slope_after{0};
};
static GapResult gap_then_stream(Rig &r, int gap_ms, int after_ms) {
  GapResult g;
  r.run(2000, 50); // up to speed
  CHECK(r.s.board_state() == BoardState::ARMED);
  CHECK(std::fabs(r.p.rpm - rpm_of(r.proto.velocity)) < 0.5f);
  r.run(gap_ms, 0, [&] {
    const auto st = r.s.board_state();
    g.stopped |= st == BoardState::SAFE_STOPPING || st == BoardState::HOLDING;
    g.faulted |= st == BoardState::FAULT;
    g.reported_fault |= r.reported() == BoardState::FAULT;
    // While the stream is away nothing asks for speed.
    CHECK(st == BoardState::ARMED || r.p.target_rpm == 0.0f || r.p.loop != Plant::SPEED);
  });
  r.p.max_slope = 0;
  int t = 0;
  r.run(after_ms, 50, [&] {
    t += 10;
    const auto st = r.s.board_state();
    g.faulted |= st == BoardState::FAULT;
    g.reported_fault |= r.reported() == BoardState::FAULT;
    if (st == BoardState::ARMED && !g.rearmed) {
      g.rearmed = true;
      g.rearm_after_ms = t;
      r.p.max_slope = 0; // judge the ramp from the hold on, not the stop before it
    }
    if (g.rearmed)
      g.max_rpm_after = std::max(g.max_rpm_after, std::fabs(r.p.rpm));
  });
  g.max_slope_after = r.p.max_slope;
  return g;
}

// 250 ms gap: stop, hold, recover with no clear; the ramp back is under the
// command's accel limit and never passes the commanded speed.
static void test_gap_250ms() {
  Rig r;
  const uint8_t clear = r.proto.clear_fault_req_id;
  const auto g = gap_then_stream(r, 250, 3000);
  CHECK(g.stopped);
  CHECK(!g.faulted && !g.reported_fault);
  CHECK(g.rearmed);
  CHECK(r.s.board_state() == BoardState::ARMED);
  CHECK(r.s.state().fault_code == FaultCode::NONE);
  CHECK(r.proto.clear_fault_req_id == clear); // nobody cleared anything
  const float cmd_rpm = rpm_of(r.proto.velocity);
  CHECK(g.max_rpm_after <= cmd_rpm + 1e-3f);
  CHECK(g.max_slope_after <= accel_rpm_s(r.proto) * 1.001f);
  CHECK(std::fabs(r.p.rpm - cmd_rpm) < 0.5f); // back at the commanded speed
  // The speed loop got the command's ramp, not a step.
  CHECK(r.p.ramp_rpm_s > 0 && r.p.ramp_rpm_s < 1.0e5f);
  CHECK(r.p.max_target_abs <= cmd_rpm + 1e-3f);
  const auto st = r.s.cmd_stats();
  CHECK(st.soft_timeouts == 1 && st.soft_recoveries == 1 && st.hard_faults == 0);
  CHECK(st.watchdog_trips == 1);
  // Soft from 200 ms of age to the re-arm: the stop takes ~0.6 s at 47.7 rpm/s.
  CHECK(st.soft_max_ms >= 400 && st.soft_max_ms < 1000);
  std::printf("  250 ms gap: re-armed %d ms after the stream returned, soft %u ms, "
              "max slope %.1f rpm/s (limit %.1f)\n",
              g.rearm_after_ms, st.soft_max_ms, g.max_slope_after, accel_rpm_s(r.proto));
}

// 2 s gap: held long enough to be reported FAULT(WATCHDOG) to the MIB, then
// recovered by the stream alone, and no longer reported as a fault.
static void test_gap_2s() {
  Rig r;
  const auto g = gap_then_stream(r, 2000, 3000);
  CHECK(g.stopped && !g.faulted);
  CHECK(g.reported_fault); // the MIB saw FAULT(WATCHDOG) during the hold
  CHECK(g.rearmed);
  CHECK(r.reported() == BoardState::ARMED && r.s.state().fault_code == FaultCode::NONE);
  CHECK(g.max_rpm_after <= rpm_of(r.proto.velocity) + 1e-3f);
  CHECK(g.max_slope_after <= accel_rpm_s(r.proto) * 1.001f);
  // Healthy = kRecoverCmds at 20 Hz: 150 ms after the first returning command.
  CHECK(g.rearm_after_ms >= (int)motor::kRecoverSpanMs && g.rearm_after_ms <= 250);
  const auto st = r.s.cmd_stats();
  CHECK(st.soft_timeouts == 1 && st.soft_recoveries == 1 && st.hard_faults == 0);
  CHECK(st.soft_max_ms >= 1800 && st.soft_max_ms <= 2100);
}

// When the reported FAULT starts, and that the supervisor itself is HOLDING.
static void test_report_timing() {
  Rig r;
  r.run(2000, 50);
  int first_report = -1, t = 0;
  r.run(3000, 0, [&] {
    t += 10;
    if (first_report < 0 && r.reported() == BoardState::FAULT) {
      first_report = t;
      CHECK(r.s.board_state() == BoardState::HOLDING);
      CHECK(r.s.state().fault_code == FaultCode::WATCHDOG);
      CHECK(r.s.state().mode == ControlMode::HOLD);
    }
  });
  // Soft begins at age 200 ms (150 ms into the gap); reported 1 s later.
  CHECK(first_report >= (int)(motor::kWatchdogMs + motor::kSoftFaultReportMs) - 50 &&
        first_report <= (int)(motor::kWatchdogMs + motor::kSoftFaultReportMs) - 50 + 20);
  CHECK(r.s.soft_timeout());
}

// No healthy stream for kWatchdogHardMs: latched FAULT(WATCHDOG) holding, as
// before D55. The stream returning does not clear it; only a new clear id.
static void test_hard_timeout() {
  Rig r;
  r.run(2000, 50);
  int latched_at = -1, t = 0;
  r.run((int)motor::kWatchdogHardMs + 1000, 0, [&] {
    t += 10;
    if (latched_at < 0 && r.s.board_state() == BoardState::FAULT)
      latched_at = t;
  });
  // The last command was 50 ms old when the gap began: soft at 150 ms, latch 60 s later.
  CHECK(latched_at >= (int)(motor::kWatchdogMs + motor::kWatchdogHardMs) - 50 &&
        latched_at <= (int)(motor::kWatchdogMs + motor::kWatchdogHardMs) - 50 + 20);
  CHECK(r.s.state().fault_code == FaultCode::WATCHDOG);
  CHECK(r.s.state().mode == ControlMode::HOLD); // still holding
  CHECK(!r.s.soft_timeout());
  // The stream back, same clear id: stays latched and held.
  r.run(3000, 50);
  CHECK(r.s.board_state() == BoardState::FAULT && r.s.state().fault_code == FaultCode::WATCHDOG);
  CHECK(r.p.loop == Plant::POS);
  // A new clear id: DISARMED, coasting (the MIB sends DISARMED with it; an
  // ARMED stream with the clear re-arms in the same tick, as before D55).
  r.proto.clear_fault_req_id++;
  r.proto.requested_state = RequestedState::DISARMED;
  r.run(100, 50);
  CHECK(r.s.board_state() == BoardState::DISARMED);
  CHECK(r.p.hiz);
  r.proto.requested_state = RequestedState::ARMED;
  const auto st = r.s.cmd_stats();
  CHECK(st.soft_timeouts == 1 && st.soft_recoveries == 0 && st.hard_faults == 1);
  CHECK(st.soft_max_ms >= motor::kWatchdogHardMs && st.soft_max_ms < motor::kWatchdogHardMs + 50);
  // And then arms again on the stream as ever.
  r.run(500, 50);
  CHECK(r.s.board_state() == BoardState::ARMED);
}

// More than kSoftFlapMax soft timeouts begun inside kSoftFlapWindowMs: the
// next one latches. Spread out, they do not.
static void test_flapping() {
  Rig r;
  r.run(2000, 50);
  for (uint32_t i = 0; i < motor::kSoftFlapMax; i++) {
    r.run(250, 0);   // gap
    r.run(2500, 50); // stop, recover, back up to speed
    CHECK(r.s.board_state() == BoardState::ARMED);
  }
  auto st = r.s.cmd_stats();
  CHECK(st.soft_timeouts == motor::kSoftFlapMax && st.soft_recoveries == motor::kSoftFlapMax);
  // The sixth inside the minute: stops as ever, then latches at the hold, and
  // the stream returning does not undo it.
  r.run(250, 0);
  r.run(2500, 50);
  CHECK(r.s.board_state() == BoardState::FAULT);
  CHECK(r.s.state().fault_code == FaultCode::WATCHDOG);
  st = r.s.cmd_stats();
  CHECK(st.soft_timeouts == motor::kSoftFlapMax + 1 && st.hard_faults == 1);
  CHECK(st.soft_recoveries == motor::kSoftFlapMax);

  // Spread out: one gap every 15 s is 4 per minute, never more than 5.
  Rig q;
  q.run(2000, 50);
  for (int i = 0; i < 12; i++) {
    q.run(250, 0);
    q.run(14750, 50);
    CHECK(q.s.board_state() == BoardState::ARMED);
  }
  CHECK(q.s.cmd_stats().hard_faults == 0 && q.s.cmd_stats().soft_recoveries == 12);
}

// One stray command, or a burst released at once, inside a gap is not a stream.
static void test_stray_and_burst() {
  Rig r;
  r.run(2000, 50);
  r.run(500, 0); // soft, stopping
  CHECK(r.s.soft_timeout());
  r.send(); // one stray, fresh
  r.run(150, 0, [&] { CHECK(r.s.board_state() != BoardState::ARMED); });
  r.send();
  r.run(150, 0, [&] { CHECK(r.s.board_state() != BoardState::ARMED); }); // two, 150 ms apart
  r.run(1500, 0);
  CHECK(r.s.board_state() == BoardState::HOLDING && r.s.soft_timeout());
  // A burst: five commands in the same millisecond.
  for (int i = 0; i < 5; i++)
    r.send();
  r.run(190, 0, [&] { CHECK(r.s.board_state() != BoardState::ARMED); });
  CHECK(r.s.cmd_stats().soft_recoveries == 0);
  // The burst counts once: with two more at 20 Hz behind it, three arrivals.
  r.run(100, 50, [&] { CHECK(r.s.board_state() != BoardState::ARMED); });
  r.run(300, 0);
  // Three at 20 Hz after a gap: still one short.
  r.run(150, 50, [&] { CHECK(r.s.board_state() != BoardState::ARMED); });
  CHECK(r.s.board_state() == BoardState::HOLDING);
  r.run(300, 0);
  // A real stream: recovers.
  r.run(1000, 50);
  CHECK(r.s.board_state() == BoardState::ARMED);
  CHECK(r.s.cmd_stats().soft_recoveries == 1);
}

// The stream comes back asking for DISARMED (the MIB left drive): DISARMED on
// the first fresh command, coasting, the soft timeout over (not a recovery).
static void test_returns_disarmed() {
  Rig r;
  r.run(2000, 50);
  r.run(600, 0);
  CHECK(r.s.soft_timeout());
  const int coasts = r.p.coasts;
  r.proto.requested_state = RequestedState::DISARMED;
  r.send();
  r.tick();
  CHECK(r.s.board_state() == BoardState::DISARMED);
  CHECK(r.p.hiz && r.p.coasts > coasts);
  CHECK(!r.s.soft_timeout());
  r.run(1000, 50);
  CHECK(r.s.board_state() == BoardState::DISARMED);
  const auto st = r.s.cmd_stats();
  CHECK(st.soft_timeouts == 1 && st.soft_recoveries == 0 && st.hard_faults == 0);
}

// E-stop during a soft timeout: Hi-Z at once, held while requested.
static void test_estop_in_soft() {
  Rig r;
  r.run(2000, 50);
  r.run(1500, 0);
  CHECK(r.s.soft_timeout() && r.reported() == BoardState::FAULT);
  r.proto.requested_state = RequestedState::ESTOP;
  r.send();
  r.tick();
  CHECK(r.s.board_state() == BoardState::DISARMED && r.reported() == BoardState::DISARMED);
  CHECK(r.p.hiz && !r.s.soft_timeout());
  r.run(1000, 50);
  CHECK(r.s.board_state() == BoardState::DISARMED);
}

// A real fault during a soft timeout wins: it latches with its own code and
// coasts, and the stream returning does not recover it.
static void test_fault_in_soft() {
  Rig r;
  r.run(2000, 50);
  r.run(400, 0);
  CHECK(r.s.soft_timeout());
  r.m.soft_trip = true;
  r.tick();
  r.m.soft_trip = false;
  CHECK(r.s.board_state() == BoardState::FAULT);
  CHECK(r.s.state().fault_code == FaultCode::OVERCURRENT);
  CHECK(r.s.state().mode == ControlMode::COAST);
  CHECK(r.p.hiz && !r.s.soft_timeout());
  r.run(2000, 50);
  CHECK(r.s.board_state() == BoardState::FAULT);
  CHECK(r.s.state().fault_code == FaultCode::OVERCURRENT);
  const auto st = r.s.cmd_stats();
  CHECK(st.soft_recoveries == 0 && st.hard_faults == 0);
}

// No master: DISARMED forever, never energized. A master that only ever sent
// DISARMED and went away: the same, and no soft timeout.
static void test_no_master() {
  Rig r;
  r.run((int)motor::kWatchdogHardMs + 5000, 0);
  CHECK(r.s.board_state() == BoardState::DISARMED);
  CHECK(r.p.uncoasts == 0);
  CHECK(r.s.cmd_stats().soft_timeouts == 0 && r.s.cmd_stats().watchdog_trips == 0);

  Rig q;
  q.proto.requested_state = RequestedState::DISARMED;
  q.run(1000, 50);
  q.run((int)motor::kWatchdogHardMs + 5000, 0);
  CHECK(q.s.board_state() == BoardState::DISARMED && q.reported() == BoardState::DISARMED);
  CHECK(q.p.uncoasts == 0);
  CHECK(q.s.cmd_stats().soft_timeouts == 0);
}

// Recovery only into a command that ramps from the hold or does not move.
static void test_recoverable_modes() {
  // TORQUE: stays held (and would latch at the hard timeout).
  Rig r;
  r.run(2000, 50);
  r.run(250, 0);
  r.proto.mode = ControlMode::TORQUE;
  r.proto.torque = 5.0f;
  r.run(3000, 50);
  CHECK(r.s.board_state() == BoardState::HOLDING && r.s.soft_timeout());
  CHECK(r.reported() == BoardState::FAULT); // the MIB is told after kSoftFaultReportMs
  // Back to a ramped velocity command: recovers.
  r.proto.mode = ControlMode::VELOCITY;
  r.run(500, 50);
  CHECK(r.s.board_state() == BoardState::ARMED);

  // accel_limit 0: the profile ceiling ramps on hub20 (recovers, at the
  // ceiling); a profile without a ceiling would step, so it stays held.
  Rig q;
  q.run(2000, 50);
  q.proto.accel_limit = 0.0f;
  q.run(250, 0);
  q.run(4000, 50, [&] {
    if (q.s.board_state() != BoardState::ARMED)
      q.p.max_slope = 0; // the stop runs at kSafeStopRampRpmS; judge the ramp back
  });
  if (motor::kMaxAccelRpmS > 0) {
    CHECK(q.s.board_state() == BoardState::ARMED);
    CHECK(q.p.max_slope <= motor::kMaxAccelRpmS * 1.001f);
    CHECK(std::fabs(q.p.ramp_rpm_s - motor::kMaxAccelRpmS) < 0.01f);
  } else {
    CHECK(q.s.board_state() == BoardState::HOLDING && q.s.soft_timeout());
  }

  // A healthy SAFE_STOP stream ends the soft timeout in the hold.
  Rig s;
  s.run(2000, 50);
  s.run(250, 0);
  s.proto.requested_state = RequestedState::SAFE_STOP;
  s.run(2000, 50);
  CHECK(s.s.board_state() == BoardState::HOLDING && !s.s.soft_timeout());
  CHECK(s.reported() == BoardState::HOLDING);
  CHECK(s.s.cmd_stats().soft_recoveries == 1);
}

// The last command said ARMED + COAST (the MIB at rest): the soft timeout
// leaves the bridge Hi-Z, as the watchdog did. Never more energized.
static void test_coast_stays_coast() {
  Rig r;
  r.proto.mode = ControlMode::COAST;
  r.proto.velocity = 0.0f;
  r.run(1000, 50);
  CHECK(r.s.board_state() == BoardState::ARMED && r.p.hiz);
  const int uncoasts = r.p.uncoasts;
  r.run(2000, 0, [&] { CHECK(r.p.hiz); });
  CHECK(r.p.uncoasts == uncoasts);
  CHECK(r.s.soft_timeout());
  r.run(500, 50);
  CHECK(r.s.board_state() == BoardState::ARMED && r.p.hiz);
}

// A soft timeout that reaches its hold after kSoftFaultReportMs on a stream
// that is already healthy leaves at once and is never reported as FAULT.
static void test_no_fault_blip() {
  Rig r;
  r.proto.accel_limit = 1.0f; // 9.5 rpm/s: a 3 s stop from 28.6 rpm
  r.run(5000, 50);
  r.run(250, 0);
  bool reported_fault = false;
  r.run(5000, 50, [&] { reported_fault |= r.reported() == BoardState::FAULT; });
  CHECK(!reported_fault);
  CHECK(r.s.board_state() == BoardState::ARMED);
  CHECK(r.s.cmd_stats().soft_max_ms > motor::kSoftFaultReportMs);
}

// An operator clearing the FAULT(WATCHDOG) the MIB is shown during a long soft
// timeout: the same as clearing a latched one (DISARMED, coasting). Without
// the clear, the same commands (a SAFE_STOP stray) change nothing.
static void test_clear_reported_fault() {
  Rig r;
  r.run(2000, 50);
  r.run(1500, 0);
  CHECK(r.reported() == BoardState::FAULT && r.s.board_state() == BoardState::HOLDING);
  r.proto.requested_state = RequestedState::SAFE_STOP;
  r.send();
  r.tick();
  CHECK(r.reported() == BoardState::FAULT && r.s.soft_timeout());
  r.proto.clear_fault_req_id++;
  r.send();
  r.tick();
  CHECK(r.s.board_state() == BoardState::DISARMED && r.reported() == BoardState::DISARMED);
  CHECK(r.p.hiz && !r.s.soft_timeout());
  CHECK(r.s.state().clear_fault_ack == r.proto.clear_fault_req_id);
  CHECK(r.s.cmd_stats().hard_faults == 0 && r.s.cmd_stats().soft_recoveries == 0);
}

int main() {
  std::printf(
      "profile %s: watchdog %u ms, hard %u ms, recover %u cmds / %u ms, flap > %u in %u ms, "
      "report FAULT after %u ms\n",
      motor::kName, (unsigned)motor::kWatchdogMs, (unsigned)motor::kWatchdogHardMs,
      (unsigned)motor::kRecoverCmds, (unsigned)motor::kRecoverSpanMs, (unsigned)motor::kSoftFlapMax,
      (unsigned)motor::kSoftFlapWindowMs, (unsigned)motor::kSoftFaultReportMs);
  test_gap_250ms();
  test_gap_2s();
  test_report_timing();
  test_hard_timeout();
  test_flapping();
  test_stray_and_burst();
  test_returns_disarmed();
  test_estop_in_soft();
  test_fault_in_soft();
  test_no_master();
  test_recoverable_modes();
  test_coast_stays_coast();
  test_no_fault_blip();
  test_clear_reported_fault();
  std::printf("%s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
