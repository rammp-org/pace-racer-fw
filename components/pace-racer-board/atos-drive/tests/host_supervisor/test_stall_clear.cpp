// Host test for the self-clearing stall (D58): FAULT(STALL) is entered and
// unloaded as before, then clears itself to DISARMED once the command has
// disarmed the wheel (DISARMED or ESTOP), fresh, for kStallAutoClearMs; the kStallLatchCount-th
// stall in kStallLatchWindowMs latches as before. Built once per motor
// profile: hub20 has it on, the others keep the latch (the off values).

#include <cstdio>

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

static constexpr bool kOn = motor::kStallAutoClearMs > 0;

struct Rig {
  supervisor::Measured m;
  bool stall_next{false}, hall_next{false};
  bool hiz{true};
  int uncoasts{0};
  supervisor::Supervisor s;
  uint8_t seq{0};
  rammp::MotorCommand cmd{};

  supervisor::Hooks hooks() {
    supervisor::Hooks h;
    h.coast = [this] { hiz = true; };
    h.uncoast = [this] {
      hiz = false;
      uncoasts++;
    };
    h.idle = [] {};
    h.reset_controllers = [] {};
    h.torque = [](float, float, float) {};
    h.velocity = [](float, float, float, float) {};
    h.position = [](float, float, float, bool) {};
    h.measure = [this] {
      supervisor::Measured out = m;
      out.stall = stall_next;
      out.hall_fault = hall_next;
      stall_next = hall_next = false;
      return out;
    };
    return h;
  }
  Rig()
      : s(hooks(), rammp::AxisId::DRIVE_RIGHT) {
    g_fake_now_us = 1000000;
    drive(1.5f);
  }
  void drive(float v) {
    cmd.requested_state = RequestedState::ARMED;
    cmd.mode = ControlMode::VELOCITY;
    cmd.velocity = v;
    cmd.accel_limit = 7.4f;
  }
  /// What the MIB sends once it has left the driving states (IDLE).
  void disarm() {
    cmd.requested_state = RequestedState::DISARMED;
    cmd.mode = ControlMode::VELOCITY;
    cmd.velocity = 0.0f;
  }
  /// `ms` of 100 Hz ticks with a command every 50 ms (0 = none).
  void run(int ms, bool send = true) {
    for (int t = 0; t < ms; t += 10) {
      if (send && t % 50 == 0) {
        auto c = cmd;
        c.seq = ++seq;
        s.on_command(c);
      }
      g_fake_now_us += 10000;
      s.tick();
    }
  }
  /// Run until the board leaves FAULT, at most `ms`. Returns the ms it took, or -1.
  int run_until_clear(int ms) {
    for (int t = 0; t < ms; t += 10) {
      if (t % 50 == 0) {
        auto c = cmd;
        c.seq = ++seq;
        s.on_command(c);
      }
      g_fake_now_us += 10000;
      s.tick();
      if (s.board_state() != BoardState::FAULT)
        return t + 10;
    }
    return -1;
  }
  void stall() {
    stall_next = true;
    run(10);
  }
  BoardState st() const { return s.state().state; }
  FaultCode fault() const { return s.state().fault_code; }
};

static void armed(Rig &r) {
  r.drive(1.5f);
  r.run(300);
  CHECK(r.st() == BoardState::ARMED);
}

int main() {
  std::printf("  profile %s: stall auto-clear %s (%u ms; stall number %u inside %u s latches)\n",
              motor::kName, kOn ? "on" : "off", (unsigned)motor::kStallAutoClearMs,
              (unsigned)motor::kStallLatchCount, (unsigned)(motor::kStallLatchWindowMs / 1000));

  // 1. The stall itself: FAULT(STALL), coasting, reported to the MIB, as before.
  {
    Rig r;
    armed(r);
    r.stall();
    CHECK(r.st() == BoardState::FAULT && r.fault() == FaultCode::STALL);
    CHECK(r.hiz);
    // Still commanded to move: stays faulted, never re-energized.
    const int u = r.uncoasts;
    r.run(10000);
    CHECK(r.st() == BoardState::FAULT && r.fault() == FaultCode::STALL);
    CHECK(r.uncoasts == u && r.hiz);
    // The MIB stops the planner but stays ARMED (AUTONOMOUS, SHARED,
    // PUSH_ASSIST, or DRIVE_ENABLED before the planner is at rest): zero
    // velocity, then COAST at rest. Never clears: it would re-arm the wheel.
    r.drive(0.0f);
    r.run(5000);
    r.cmd.mode = ControlMode::COAST;
    r.run(5000);
    CHECK(r.st() == BoardState::FAULT && r.fault() == FaultCode::STALL);
    // The MIB leaves the driving state and disarms: DISARMED after
    // kStallAutoClearMs, not before, and it stays DISARMED.
    r.disarm();
    const int took = r.run_until_clear(5000);
    if (kOn) {
      std::printf("  DISARMED request -> DISARMED after %d ms\n", took);
      CHECK(took >= (int)motor::kStallAutoClearMs && took <= (int)motor::kStallAutoClearMs + 60);
      r.run(1000);
      CHECK(r.st() == BoardState::DISARMED && r.fault() == FaultCode::NONE);
      // Only a new ARMED request (the operator enabling the drive) arms it.
      r.drive(0.0f);
      r.run(100);
      CHECK(r.st() == BoardState::ARMED && r.fault() == FaultCode::NONE);
      const auto c = r.s.stall_counts();
      CHECK(c.faults == 1 && c.auto_clears == 1 && c.latched == 0);
    } else {
      CHECK(took < 0); // latched as before
      CHECK(r.s.stall_counts().latched == 1);
    }
  }

  // 2. What counts as "stop", and that it must be continuous and fresh.
  {
    struct StopCase {
      RequestedState rs;
      ControlMode mode;
      float v, torque;
      bool stop;
    };
    const StopCase cases[] = {
        {RequestedState::DISARMED, ControlMode::VELOCITY, 1.5f, 0, true},
        {RequestedState::ESTOP, ControlMode::VELOCITY, 1.5f, 0, true},
        {RequestedState::SAFE_STOP, ControlMode::VELOCITY, 1.5f, 0, false},
        {RequestedState::ARMED, ControlMode::COAST, 0, 0, false},
        {RequestedState::ARMED, ControlMode::HOLD, 0, 0, false},
        {RequestedState::ARMED, ControlMode::VELOCITY, 0, 0, false},
        {RequestedState::ARMED, ControlMode::VELOCITY, 0.05f, 0, false},
        {RequestedState::ARMED, ControlMode::VELOCITY, -1.5f, 0, false},
        {RequestedState::ARMED, ControlMode::TORQUE, 0, 0, false},
        {RequestedState::ARMED, ControlMode::POSITION, 0, 0, false},
    };
    for (const auto &c : cases) {
      Rig r;
      armed(r);
      r.stall();
      r.cmd.requested_state = c.rs;
      r.cmd.mode = c.mode;
      r.cmd.velocity = c.v;
      const int took = r.run_until_clear(3000);
      CHECK((took > 0) == (kOn && c.stop));
    }
    // Interrupted: 0.9 s disarmed, a moment of an ARMED request, then a full second again.
    Rig r;
    armed(r);
    r.stall();
    r.disarm();
    r.run(900);
    CHECK(r.st() == BoardState::FAULT);
    r.drive(0.0f);
    r.run(100);
    r.disarm();
    const int took = r.run_until_clear(3000);
    CHECK(kOn ? (took >= (int)motor::kStallAutoClearMs) : took < 0);
    // Stale: the stream stops while faulted. Never clears on silence.
    Rig q;
    armed(q);
    q.stall();
    q.disarm();
    q.run(100);
    q.run(5000, /*send=*/false);
    CHECK(q.st() == BoardState::FAULT && q.fault() == FaultCode::STALL);
  }

  // 3. Third stall inside the window latches; a clear id still clears; then counts start over.
  if (kOn) {
    Rig r;
    for (uint32_t n = 1; n <= motor::kStallLatchCount; n++) {
      armed(r);
      r.stall();
      r.disarm();
      const int took = r.run_until_clear(5000);
      if (n < motor::kStallLatchCount) {
        CHECK(took > 0);
      } else {
        CHECK(took < 0);
        CHECK(r.st() == BoardState::FAULT && r.fault() == FaultCode::STALL);
      }
    }
    // A DISARMED request leaves the latch in place (as before for every fault).
    r.cmd.requested_state = RequestedState::DISARMED;
    r.run(5000);
    CHECK(r.st() == BoardState::FAULT);
    r.cmd.clear_fault_req_id++;
    r.run(50);
    CHECK(r.st() == BoardState::DISARMED && r.fault() == FaultCode::NONE);
    const auto c = r.s.stall_counts();
    CHECK(c.faults == motor::kStallLatchCount && c.latched == 1 &&
          c.auto_clears == motor::kStallLatchCount - 1);
    // Past the window: clears itself again.
    g_fake_now_us += (int64_t)motor::kStallLatchWindowMs * 1000;
    armed(r);
    r.stall();
    r.disarm();
    CHECK(r.run_until_clear(5000) > 0);
  }

  // 4. A clear id clears a self-clearing stall at once, as any fault.
  {
    Rig r;
    armed(r);
    r.stall();
    r.cmd.clear_fault_req_id++;
    r.run(20);
    CHECK(r.st() != BoardState::FAULT && r.fault() == FaultCode::NONE);
  }

  // 5. Every other fault is unchanged: a hall fault stays latched through a stop.
  {
    Rig r;
    armed(r);
    r.hall_next = true;
    r.run(10);
    CHECK(r.st() == BoardState::FAULT && r.fault() == FaultCode::HALL);
    r.drive(0.0f);
    r.run(5000);
    r.cmd.requested_state = RequestedState::DISARMED;
    r.run(5000);
    CHECK(r.st() == BoardState::FAULT && r.fault() == FaultCode::HALL);
    CHECK(r.s.stall_counts().faults == 0);
  }

  std::printf("%s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
