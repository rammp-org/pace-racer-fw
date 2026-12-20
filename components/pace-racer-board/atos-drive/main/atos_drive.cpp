// atos-drive: the PACE RACER board as an ATOS (RTPS) motor controller.
//
// Fork of halls-sensorless (2026-09-16), kept whole: the bench-validated FOC
// sampler, current loop, hall/encoder commutation, and console live on
// unchanged below. What this app adds is the network side of the contract in
// rammp-rtps motor_message.hpp (see ../../../docs/ATOS_MOTOR_API.md):
//
//   axis_config.hpp      NVS: which wheel this board is, and its calibration
//   atos_link.hpp        DHCP ethernet, RTPS participant, MotorCommand in /
//                        MotorState out
//   drive_supervisor.hpp the state machine, watchdog, and the mapping from
//                        MotorCommand fields onto the FOC atomics below
//
// The console stays for provisioning, calibration and tuning. Its motion
// commands are refused while a MotorCommand stream is live so the board never
// has two masters. The ethernet-load and RTPS-telemetry experiments of the
// parent app (net_load.hpp, rtps_telem.hpp, 'eth'/'etx'/'rtps'...) are gone;
// their results are in ETHERNET_FOC_COEXISTENCE.md and the memory notes.
//
// ---- parent app history (halls-sensorless) ----------------------------------
//
// ---- stage 0 results (2026-07-21, 24 V bus) ----------------------------------
//   - Null vector is TEP (on_full): sampling at TEP read 3.56 A (matching a
//     clamp's 3.65 A and the async cross-check 3.45 A); TEZ read ~0. espp's
//     register_pwm_sample_callback docstring names the wrong edge.
//   - ~7.8 us/conversion, stable over millions of samples, after driving the
//     ADC HAL directly and hoisting adc_oneshot_hal_setup + REGI2C calibration
//     to init (adc_oneshot_read_isr re-ran that every call and tripped the WDT).
//   - GAIN_20 linear to at least 8.5 A; current scale ~2.8% low vs clamp (fine).
//   - No FPU in an ISR on Xtensa — the sampler is integer-only.
// See foc_sampler.hpp for how all of that is implemented.
//
// Console protocol (line-based, same shape as commanded-current):
//   d <duty>     common-mode duty on all three phases
//   v <volts>    differential A->B volts about the common mode
//   e <0|1>      sample edge: 0 = TEZ, 1 = TEP; also re-enables after a trip/overrun
//   n <N>        sample (and control) every Nth PWM period (1 = 20 kHz)
//   m <1|2>      conversions per sampling ISR: 1 alternates phases, 2 both in one window
//   p <x> <y>    manually sample phases x,y (0=A,1=B,2=C); disables auto-selection
//   p auto       re-enable automatic two-lowest-duty phase selection
//   z            re-run the zero-current calibration (outputs forced off)
//   a            async median-of-3 cross-check read (suspends the ISR sampler)
//   s            print and reset the ISR timing statistics
//   r            dump DRV8353 registers
//   f            outputs off
//
// Streams CSV at 25 Hz:
//   %time(s), dc0, u_v, ia, ib, ic, ialpha, ibeta, foc_khz, coalesce, isr_us

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <type_traits>

#include "driver/gpio.h"
#include "hal/mcpwm_ll.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "logger.hpp"
#include "pace-racer-board.hpp"
#include "task.hpp"

#include "fast_math.hpp" // espp::fast_sin / fast_cos

#include "foc_math.hpp"
#include "foc_observer.hpp"
#include "foc_sampler.hpp"
#include "hall_drive.hpp"

#include "atos_link.hpp"
#include "axis_config.hpp"
#include "boot_record.hpp"
#include "drive_supervisor.hpp"
#include "health.hpp"
#include "last_line.hpp"
#include "motor_params.hpp"
#include "rest_hold.hpp"
#include "stuck_wheel.hpp"

#include "demo_link.hpp" // native USB: telemetry, console, OTA, reset, core dump
#include "eth_link.hpp"  // the same service stream over TCP: OTA, console, reset

// The main task runs app_main, whose own frame is ~4.6 KB (every hook, config and
// lambda lives in it), and the console loop. Boot peaks at ~8.8 KB, in the float
// prints of FocSampler::zero_calibrate. At the old 8 KB the task ran ~140 B past
// the bottom of its stack into the heap block below it, so whichever object the
// heap layout put there got overwritten: the interrupt-descriptor list (panic in
// set_edge), the OTA partition descriptors (boot or OTA panic, rollback), the
// running partition's label. The stack high-water mark did not show it: the
// overflowing frame skipped the bottom bytes. 'bootlog' prints the true margin.
static_assert(CONFIG_ESP_MAIN_TASK_STACK_SIZE >= 16384,
              "main task stack below 16 KB: app_main overflows it (see above). A stale "
              "sdkconfig keeps the old value: delete it or set CONFIG_ESP_MAIN_TASK_STACK_SIZE");

using namespace std::chrono_literals;

static constexpr float kTwoPi = 6.28318530718f;

// Bring-up runs on 24 V, not 48 V: switching ripple scales with bus voltage and
// L is only 94 uH/phase, so halving the bus halves the ripple on a 10 A command.
// MUST match the bench supply: SVPWM scales duties by it, so the observer's
// commanded-voltage model is only right when this is the real bus voltage.
// (24 V was the bring-up value; 48 V doubles ripple to ~6-7 App on 94 uH —
// watch the LM75s. Re-zero with 'z' after changing supplies.)
static constexpr float kBusVoltage = motor::kBusVoltage;
// Lowered from 15 A during stage-3 bring-up: the I/f ramp was running the current
// away to ~22 A before the hardware OCP caught it. 10 A trips a runaway early
// (real commands are <=6 A + a few A of hunting overshoot) and spares the FETs.
// 15 A: above the lying-conversion creep band so phantom trips stop; real
// protection during bring-up is the scope + PSU current limit + DRV8353 VDS
// OCP (17-22 A, verified firing — fault 0x0620).
// Both now per motor profile (motor_params.hpp): hub20 boots at 15/18 A.
static constexpr float kTripAmps = motor::kBootTripAmps;
static constexpr float kMaxTargetAmps = motor::kBootTargetAmps; // raise live with 'lim'

// High-power staircase ('lim', 'vl', 'vds', 'tl'): the escalation limits are
// runtime commands so a run doesn't need a reflash, bounded by these hard
// ceilings. The ordering that must survive every escalation step:
//   target < soft trip < plausibility gate (trip+3) < DRV VDS OCP < ADC rail.
// The '#range' line at zero-cal prints the actual ADC rail in amps (~±40 A at
// GAIN_20 with a centered zero) — the trip is blind past it.
static constexpr float kHardMaxTargetAmps = 30.0f; // raised for the 500 W campaign 2026-08-20
static constexpr float kHardMaxTripAmps = 45.0f;   // raised 35->45 2026-08-26: phantom phase-C spikes (clamp-verified <35 A real); DRV VDS OCP still backstops
static constexpr float kHardMaxVolts = motor::kMaxPhaseVolts; // 'vl' ceiling, 0.94 * vbus/sqrt(3),
                                                   // the SVPWM linear-region edge
// Board thermal guard: any LM75 above the limit while driving -> the same
// gentle STOPPING path as 'stop', with the data intact. Raised deliberately
// run-by-run with 'tl' to walk toward failure instead of ending in a bang.
// The LM75s see board copper, not FET junctions — the FLIR owns Tj; this
// catches the slow soak and the case where nobody is watching.
static constexpr float kTempLimitC = 80.0f;

// Stage 4: I/f -> observer handoff by CURRENT-DECAY CONVERGENCE (the "I-f with
// smooth transition" method). The synthetic angle is never touched; instead iq
// decays slowly, which forces the rotor's load angle toward 90 deg (torque
// balance: T = k*lam*I*sin(gamma), smaller I -> larger gamma), which rotates
// the rotor flux onto the synthetic d-axis. When the observer agrees the
// frames have converged (|th_est - th_drive| small), switching the angle
// source is a near-no-op — torque is continuous by construction. An angle
// CROSSFADE was tried first and failed on hardware: it swings the current
// vector toward max-torque orientation with iq unchanged, so torque-per-amp
// jumps ~5-10x mid-blend and the acceleration burst slipped the rotor.
static constexpr float kHoEngageRpm = 60.0f;
static constexpr float kHoRevertRpm = 45.0f;
static constexpr float kHoDecayAps = 1.0f; // iq decay rate during CONVERGE
// Absolute CONVERGE floor. A FRACTIONAL floor (25% of run amps) made
// convergence impossible at high run amps on the dyno: the load angle only
// reaches 90° when iq decays to ~the machine's actual drag current (sinγ =
// T/(k·λ·I)), and drag doesn't scale with the commanded amps — at `run 10` the
// 2.5 A floor parked aerr at ~90° until the stuck-abort fired, forever. 0.5 A
// matches the unloaded converge current observed on this rig.
static constexpr float kIqFloorAmps = 0.5f;
static constexpr float kConvergeDeg = 15.0f;       // frames agree inside this cone
static constexpr uint32_t kEngageTicks = 1000;     // 50 ms sustained above engage rpm
static constexpr uint32_t kConvergeTicks = 400;    // 20 ms inside the cone -> switch
static constexpr uint32_t kConvStuckTicks = 10000; // 500 ms at floor unconverged -> abort
static constexpr uint32_t kCooldownTicks = 10000;  // 500 ms after revert/abort: no chatter
// Outer speed loop, active only in CLOSED: rpm setpoint (ramped at the run's
// ramp rate) -> iq command, clamped to ±run amps (amps = torque ceiling).
// Few-Hz loop around a 400 rad/s current loop — decades of separation.
static constexpr float kSpeedKp = motor::kSpeedKpEnc; // A per rpm (dyno tune; per profile)
static constexpr float kSpeedKi = 0.2f;  // A per rpm-second
// Hall feedback (2026-09-28). The planner streams setpoints and reads the
// velocity back. P alone cannot start a loaded wheel: the current it can ask
// for is Kp * setpoint, and 0.125 A/rpm at 30 rpm (3.75 A) did not break the
// rover loose. The integrator supplies the breakaway current; 2.0 wound
// 20 A/s per 10 rpm and was too lively, 0.5 builds 5 A in a second. Needs
// the 10 Hz tracking loop in hall_drive.hpp.
// Per profile, and on hub20 per wheel: hall_speed_kp()/hall_speed_ki() read the provisioned
// axis (motor::hall_gains_for_axis, D44).
// Fail-safe: while the observer has authority, |rotor flux| leaving this band
// around lambda_pm for ~40 ms means the estimate is lost — coast, don't fight.
static constexpr float kFluxFailLo = 0.35f;
static constexpr float kFluxFailHi = 3.0f;
static constexpr uint32_t kFluxFailTicks = 800; // ~40 ms of control ticks
// Gentle stop: keep the loop CLOSED and unload to 0 A first (the PI integrator
// keeps cancelling back-EMF, so no transient), then request hardware Hi-Z
// coast. The old stop reset the PI while the bridge was live — the integrator's
// ~bemf worth of voltage vanished instantly and the bemf drove a current spike
// through 94 uH (seen on the clamp as a big phase-A kick at every stop).
static constexpr uint32_t kStopUnloadTicks = 2000; // ~100 ms at 20 kHz
// Never command 0 or 1: a zero comparator wedges the MCPWM generator, and duty 1
// leaves no null window. SVPWM centers duties at 0.5.
static constexpr float kMinDuty = 0.03f;
static constexpr float kMaxDuty = 0.97f;
static constexpr float kCenterDuty = 0.5f;   // SVPWM idle: all phases at 0.5 = no current
static constexpr float kPwmPeriodUs = 50.0f; // espp BldcDriver is fixed at 20 kHz

// dq current-loop voltage limit. The loop output is a voltage; this caps it so a
// bad command or gain can't slam the full bus. 8 V into ~0.15 ohm is ~50 A DC,
// but the loop is regulating current, so this is just the ceiling — start here.
static constexpr float kVoltageLimit = motor::kDefaultVoltLimit;

// Current-loop PI gains, per motor (motor_params.hpp). 169 rad/s bandwidth,
// ki = kp*R/L; the NineBot values are the auto-tuner's verified-overdamped
// crossover, the hub's are those scaled by its R and L.
static constexpr float kDefaultKp = motor::kDefaultKp; // V/A
static constexpr float kDefaultKi = motor::kDefaultKi; // V/(A*s)

// I/f open-loop startup (stage 2b). Pole pairs from motor_params.hpp.
static constexpr int kPolePairs = motor::kPolePairs;
static constexpr float kAlignMs = 300.0f; // DC-align time before the ramp
// Gentle first-spin defaults (override with `run <amps> <rpm> <ramp_s>`).
static constexpr float kSpinAmps = 2.0f;
static constexpr float kSpinRpm = 50.0f;
static constexpr float kSpinRampS = 2.0f;
// Mechanical rpm -> electrical rad/s.
static constexpr float kRpmToOmegaE = (float)kPolePairs * 6.28318530718f / 60.0f;

// Hall pins (validation ground truth, never in the control path).
static constexpr auto kHallA = GPIO_NUM_3;
static constexpr auto kHallB = GPIO_NUM_46;
static constexpr auto kHallC = GPIO_NUM_9;

// Flux-observer defaults. R and L from current-control plant ID (per-phase =
// half the A->B series fit): NineBot S = 0.323 ohm / 336 uH. lambda_pm seeded
// from vq at speed. All tunable from the console ('mp', 'og') — dial in from the
// logs. NOTE: kObsR ideally validated against the stage-2a vd=id*R slope.
static constexpr float kObsR = motor::kObsR;
static constexpr float kObsL = motor::kObsL;
// Measured on the NineBot S 2026-07-27 (I/f spin, 'flux' column): 0.025-0.027.
static constexpr float kObsLambda = motor::kObsLambda;
static constexpr float kObsFluxGain = 1.0e5f;
static constexpr float kObsPllKp = 300.0f;
static constexpr float kObsPllKi = 22500.0f;

// CSA at GAIN_20 (not the BSP's GAIN_5 constant): 10 A is 200 mV, ~0.021 A/LSB.
static constexpr float kMvToA = 1.0f / (0.001f * 20.0f * 1000.0f); // 0.05 A/mV

// GPIO2 is ADC1_CH1 — same SAR unit and pin row as the current-sense inputs
// (GPIO4/5/6). Toggling it in the sampling ISR injected charge into the SAR
// 1-2 us before every first-slot aperture and was THE dominant conversion
// corruptor (1322:0 slot asymmetry, 66% pair disagreement at idle). Keep NC;
// if ISR timing ever needs scoping again, use a non-ADC GPIO.
static constexpr auto kScopePin = GPIO_NUM_NC;
static constexpr std::array<adc_channel_t, 3> kPhaseChannels = {
    ADC_CHANNEL_3, // phase A, GPIO4
    ADC_CHANNEL_4, // phase B, GPIO5
    ADC_CHANNEL_5, // phase C, GPIO6
};

namespace {

// Output of the FOC task, read by the 25 Hz stream.
struct FocSnapshot {
  float id, iq;       // measured, rotor frame
  float iqref;        // effective torque-current target
  float vd, vq;       // PI outputs: loop effort. |v|/vlim -> saturation; in a
                      // HOLD soak vd/id is the copper resistance live (winding
                      // temperature proxy); 1.5*(vd*id+vq*iq) is electrical W
  float th_drive_deg; // angle actually driving the SVPWM (synthetic in stages 2-3)
  float rpm_drive;    // mechanical, from the drive frequency
  float th_est_deg;   // observer PLL electrical angle
  float rpm_est;      // observer mechanical speed
  float flux_mag;     // |rotor flux| — should sit near lambda_pm when locked
  char state;         // H hold, S I/f, V converging, C closed (sensorless), X stopping
};

// The FOC task rewrites all five values every control period (up to 20 kHz); the
// stream reads them ~40 ms later. Five independent atomics tear — the stream can
// mix ia from one cycle with ialpha from the next, which is nonsensical since
// ialpha == ia by definition. Publish the whole snapshot atomically with a
// seqlock: writer bumps the sequence odd before the store and even after; the
// reader retries while it saw an odd or changed sequence. Single writer (FOC
// task, CPU1), single reader (stream, CPU0); acquire/release order the payload.
//
// The payload itself is stored word-by-word through relaxed atomics, not as a
// plain struct copy: a concurrent plain copy is a data race the compiler may
// tear or reorder regardless of the fences (Boehm, "Can seqlocks get along
// with programming language memory models?"). With atomic words a torn read
// can still be OBSERVED mid-write, but it is then discarded by the sequence
// check instead of being undefined behavior.
struct FocState {
  static_assert(std::is_trivially_copyable_v<FocSnapshot>);
  static constexpr size_t kSnapWords = (sizeof(FocSnapshot) + 3) / 4;

  std::atomic<uint32_t> seq{0};
  std::array<std::atomic<uint32_t>, kSnapWords> snap_words{};

  std::atomic<uint32_t> task_runs{0};     // FOC-task wakeups
  std::atomic<uint32_t> notifications{0}; // sum of ulTaskNotifyTake() returns
  std::atomic<uint32_t> compute_cyc_max{0};
  // Longest time between two consecutive FOC-task runs, CPU cycles. Not
  // measured in this build (always 0): the measurement was two lines in the
  // FOC task, and fw 0.4.19 leaves that task as fw 0.4.15 has it.
  std::atomic<uint32_t> period_cyc_max{0};

  void publish(const FocSnapshot &s) {
    uint32_t w[kSnapWords] = {};
    std::memcpy(w, &s, sizeof(s));
    const uint32_t v = seq.load(std::memory_order_relaxed);
    seq.store(v + 1, std::memory_order_relaxed); // odd: write in progress
    std::atomic_thread_fence(std::memory_order_release);
    for (size_t i = 0; i < kSnapWords; i++)
      snap_words[i].store(w[i], std::memory_order_relaxed);
    seq.store(v + 2, std::memory_order_release); // even: stable
  }
  FocSnapshot read() const {
    uint32_t w[kSnapWords];
    uint32_t before, after;
    do {
      before = seq.load(std::memory_order_acquire);
      for (size_t i = 0; i < kSnapWords; i++)
        w[i] = snap_words[i].load(std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_acquire);
      after = seq.load(std::memory_order_relaxed);
    } while ((before & 1u) || before != after);
    FocSnapshot s;
    std::memcpy(&s, w, sizeof(s));
    return s;
  }
};

// Latest board temperatures, refreshed at 2 Hz by the stream task. File-scope so
// the RTPS telemetry publisher can emit the same values the CSV stream prints.
std::array<float, 4> g_temps = {NAN, NAN, NAN, NAN};

sensorless::FocSampler g_sampler;
sensorless::FluxObserver g_observer;
sensorless::HallPoller g_hall_poller; // interrupt-free: polled each FOC tick
sensorless::HallDrive g_hall_drive;
std::atomic<bool> g_hall_ready{false}; // poller initialized (app_main -> FOC task)
FocState g_foc;
TaskHandle_t g_foc_task = nullptr;
std::shared_ptr<espp::BldcDriver> g_driver;

// Three-phase duty write that lands all three comparators in the SAME PWM
// period. espp's set_pwm() writes the shadow registers one after another, and
// the hardware copies shadow -> active at TEZ: if TEZ falls between the first
// and last write, one phase runs the new duty a whole period before the other
// two. On the NineBot or the hub (hundreds of uH) that one-period mismatch is a
// small current blip; on a ~4 uH drone outrunner it was 13 A/us into the
// windings and latched the DRV8353 VDS OCP on every boot (2026-10-23, PR #20).
// The FOC task is the worst offender: it wakes on the TEP sample and its write
// lands around TEZ. If the counter is within kDutyGuardTicks of TEZ on the way
// down, wait for TEZ to pass, then write the three values back-to-back with
// interrupts off. Bounded spin (one guard window at most, ~3 us).
static constexpr uint32_t kDutyHalfPeriodTicks = espp::BldcDriver::TICKS_PER_PERIOD / 2;
static constexpr uint32_t kDutyGuardTicks = 240; // 3 us at 80 MHz
static portMUX_TYPE g_duty_mux = portMUX_INITIALIZER_UNLOCKED;
static void set_duties(float a, float b, float c) {
  static const sensorless::PwmComparators *cmp = nullptr;
  if (!g_driver || !g_driver->is_enabled())
    return; // same as espp set_pwm on a disabled driver
  if (!cmp)
    cmp = &sensorless::borrow_pwm_comparators(*g_driver);
  // Same mapping as espp set_pwm: duty in [0, 1] of half a period (up-down count).
  auto ticks = [](float d) { return (uint32_t)(std::clamp(d, 0.0f, 1.0f) * (float)kDutyHalfPeriodTicks); };
  const uint32_t ta = ticks(a), tb = ticks(b), tc = ticks(c);
  // Counter position straight from the peripheral (group 0, timer 0: the BSP
  // creates the one and only MCPWM timer, which the sampler ISR also assumes).
  mcpwm_dev_t *dev = MCPWM_LL_GET_HW(0);
  for (int i = 0; i < 256; i++) { // bounded: 256 x ~20 ns reads covers the 3 us guard
    const uint32_t cnt = mcpwm_ll_timer_get_count_value(dev, 0);
    const bool down = mcpwm_ll_timer_get_count_direction(dev, 0) == MCPWM_TIMER_DIRECTION_DOWN;
    if (!(down && cnt < kDutyGuardTicks))
      break;
  }
  taskENTER_CRITICAL(&g_duty_mux);
  mcpwm_comparator_set_compare_value((*cmp)[0], ta);
  mcpwm_comparator_set_compare_value((*cmp)[1], tb);
  mcpwm_comparator_set_compare_value((*cmp)[2], tc);
  taskEXIT_CRITICAL(&g_duty_mux);
}
std::shared_ptr<espp::PaceRacerBoard::Encoder> g_encoder; // MT6701 SSI, read by BSP task

// Observer parameters, console-tunable. Written by the console, read by the FOC
// task each tick via g_observer.set_params().
std::atomic<float> g_obs_r{kObsR};
std::atomic<float> g_obs_l{kObsL};
std::atomic<float> g_obs_lambda{kObsLambda};
std::atomic<float> g_obs_flux_gain{kObsFluxGain};
std::atomic<float> g_obs_pll_kp{kObsPllKp};
std::atomic<float> g_obs_pll_ki{kObsPllKi};

// Control setpoints, written by the console, read by the FOC task.
std::atomic<float> g_id_target{0.0f};
std::atomic<float> g_iq_target{0.0f};
std::atomic<float> g_theta{0.0f}; // synthetic electrical angle (rad); fixed in stage 2a
std::atomic<float> g_kp{kDefaultKp};
std::atomic<float> g_ki{kDefaultKi};
std::atomic<bool> g_reset_pi{true};
std::atomic<bool> g_reset_obs{true};
// Phase C's current sense reads large spurious spikes during rotation (30-50 A
// at ~0 real current — confirmed by hand-spinning with nothing commanded; A and
// B stay clean). Those bursts defeat the median filter and poison the dq loop.
// So do NOT auto-select: always measure A and B and reconstruct C. This is what
// the board's third shunt is for — pick the two good channels. Re-enable
// auto-select with 'p auto' only if C's sensing is fixed.
std::atomic<bool> g_auto_phase{false};

// Control mode. HOLD: fixed angle + fixed Id/Iq from the console (stage 2a).
// SPIN: I/f startup, then stage-4 handoff to the observer angle (sub-state in
// the FOC task: I/f -> BLEND -> CLOSED, shown as S/B/C in the stream).
// STOPPING: loop stays closed at 0 A targets in a still-rotating frame until
// the current is unloaded, then the stream task applies hardware Hi-Z coast.
// HALL: hall-commutated FOC (this app's reason to exist) — absolute angle from
// the calibrated hall table, works from 0 rpm under load. Sub-modes L/W/Q.
enum Mode { HOLD = 0, SPIN = 1, STOPPING = 2, HALL = 3, RLV = 4 };
std::atomic<int> g_mode{HOLD};

// Hall-drive sub-mode and parameters ('hrun', 'sine', 'hiq').
enum HallSub { HALL_SPEED = 0, HALL_SINE = 1, HALL_TORQUE = 2, HALL_POS = 3 };
std::atomic<int> g_hall_sub{HALL_SPEED};
std::atomic<float> g_hall_amps{0.0f};  // iq clamp = torque ceiling in HALL
// HALL_TORQUE speed governor (mech rpm, 0 = off). Torque in the direction of
// motion is scaled by (vmax - |rpm|) / band and goes negative above vmax, so a
// torque command can never run the wheel past the velocity limit; below
// vmax - band it is untouched. band = 20% of vmax, at least 5 rpm: wider than
// the hall speed noise at chair speeds, so the roll-off is a slope, not a bang.
std::atomic<float> g_hall_vmax{0.0f};
std::atomic<float> g_hall_rpm{0.0f};   // hrun setpoint (mech rpm)
std::atomic<float> g_hall_ramp{50.0f}; // setpoint ramp, rpm/s
std::atomic<float> g_hall_set_pub{0.0f};
std::atomic<bool> g_spd_gains_custom{false}; // 'sg' was used: hv must not overwrite the tune // the ramped speed reference the loop is tracking, for the stream

// Console-driven setpoints ('hv'): a browser or script nudging the speed
// target while the drive runs. Fixed ramp, a demo ceiling well under the
// profile's, and a heartbeat watchdog ('wd <ms>'): if no console line arrives
// within the window while the drive is live, it takes the same gentle
// unload-then-coast path as 'stop'. A closed tab must not leave a wheel
// spinning. 0 = off (the default: a human at a terminal has no heartbeat).
static constexpr float kHvMaxRpm = 100.0f;
static constexpr float kHvRampRpmS = 50.0f;
static constexpr float kHvDefaultAmps = 12.0f; // ~7 N.m on the NineBot: more than the bench's 5 N.m brake cap
std::atomic<uint32_t> g_console_wd_ms{0};
std::unique_ptr<demo::DemoLink> g_demo_link;
std::unique_ptr<demo::EthLink> g_eth_link;
std::atomic<int64_t> g_console_last_us{0};

// Encoder commutation (MT6701 through the bench's 2.5:1 gearing). 15 pp over
// a 2.5 encoder-turns-per-rotor-turn gear makes elec = EXACTLY 6 x the encoder
// angle — an integer, so the single-turn absolute count maps to a unique
// electrical angle with no homing. Offset from `ecal` (or `eofs`); validated
// on the dyno 2026-08-19: slope 6.005, lash ~6 elec-deg incl. friction.
static constexpr float kEncGear = 2.5f;
static constexpr float kEncToElec = (float)kPolePairs / kEncGear; // = 6.0 exactly
static constexpr float kEncCntToRad = 6.28318530718f / 16384.0f;
static constexpr float kEncRpmTau = 0.05f; // LPF on encoder-derived rotor rpm
std::atomic<int> g_theta_src{0};           // HALL-mode angle source: 0 = hall table, 1 = encoder
// ATOS feedback source (NVS 'fb'): true = the drive commutates and measures on
// the halls, false = on the encoder. The console spin commands still pick their
// own source; this only decides what the supervisor's hooks ask for.
std::atomic<bool> g_fb_hall{true};
std::atomic<float> g_enc_ofs{0.0f};        // elec rad: th = kEncToElec*enc + ofs
std::atomic<bool> g_enc_cal{false};        // offset known — gates erun/eiq

// Position mode (HALL_POS): P(D) on the encoder accumulator (rotor degrees)
// cascading a speed setpoint into the existing speed PI. Gains host-tuned
// via 'pg' — the autotune campaign sweeps them from outside.
std::atomic<float> g_pos_target{0.0f}; // rotor accumulated deg
std::atomic<float> g_pos_maxrpm{60.0f};
std::atomic<float> g_pos_kp{2.0f};   // rpm per deg
std::atomic<float> g_pos_kd{0.0f};   // rpm per (deg/s)
std::atomic<bool> g_pos_kick{false}; // console pulses on epos: re-seed the D term

// R/L identification (RLV mode): fixed d-axis voltage step at theta 0 with
// the current PI bypassed, currents captured at full tick rate below. R comes
// from the V/I slope across several step levels (kills the deadtime offset),
// L from the exponential rise tau = L/R.
std::atomic<float> g_rl_volts{0.0f};
std::atomic<int> g_rl_left{0};

// Capture ring for step-response figures. The host arms it ('cap'), the FOC
// task fills it, the host reads it back ('capdump'). Mode 0 records
// rotor_pos_deg / rotor_rpm / iq at a decimated rate; mode 1 records
// ialpha / ibeta / valpha every tick (for R/L fits).
static constexpr int kCapMax = motor::kCapRows; // 12 B a row: 36 KB, or 6 KB on hub20
static float g_cap_buf[kCapMax][3];
std::atomic<int> g_cap_n{0};
std::atomic<int> g_cap_want{0}; // 0 = idle
std::atomic<int> g_cap_every{20};
std::atomic<int> g_cap_mode{0};

// 'sq 1': suppress the CSV stream. app_main starts it quiet on the chair's
// wheels (motor::kQuietConsole, R7).
std::atomic<bool> g_stream_quiet{false};
std::atomic<bool> g_ota_saved_quiet{false}; // g_stream_quiet before an OTA began
std::atomic<float> g_sine_amp{0.0f};     // sine sweep amplitude, mech rpm
std::atomic<float> g_sine_period{8.0f};  // sine period, s
std::atomic<float> g_hall_iq{0.0f};      // hiq torque command
// hcal handshake: console arms N ticks PER DIRECTION, FOC task accumulates
// while I/f drives (both directions required — the load-angle bias cancels in
// the two-direction mean), stream task reports the table (FOC can't print).
std::atomic<uint32_t> g_hcal_ticks{0};
std::atomic<int> g_hcal_result{0}; // 0 idle, 1 ok -> report, -1 failed -> report
// 'hofs' trim (deg), accumulated by the console and applied from the FOC task —
// the hall table is read every control tick on CPU1, so the console must not
// rewrite it directly.
std::atomic<float> g_hofs_pending{0.0f};
// Speed-loop error clamp in HALL mode: one garbage rpm sample (hall edge
// bounce) must produce a bounded nudge, not an iq slam to the rail. Wide
// enough that a full-scale step still reaches the current cap through Kp.
static constexpr float kHallErrClampRpm = 120.0f;
// Handoff parameters ('ho <engage_rpm> <revert_rpm> <decay_A_per_s>').
std::atomic<float> g_ho_engage{kHoEngageRpm};
std::atomic<float> g_ho_revert{kHoRevertRpm};
std::atomic<float> g_ho_decay{kHoDecayAps};
// Speed-loop gains ('sg <kp> <ki>', or a MotorTuning over ATOS).
std::atomic<float> g_spd_kp{kSpeedKp};
std::atomic<float> g_spd_ki{kSpeedKi};
// A MotorTuning asked for `persist`: the stream task writes the live gains to
// NVS on its next tick. The supervisor tick must not block on flash.
std::atomic<bool> g_tune_save_pending{false};
// Escalation limits ('lim', 'vl', 'tl') — see the hard-ceiling constants.
std::atomic<float> g_max_target{kMaxTargetAmps};
// iq reference slew in HALL mode, A/ms, 0 = off ('isl'; per profile, D40).
// Only a rising |iq| is slowed: every decrease toward zero, and every stop
// path (STOPPING, idle, coast), passes at once.
std::atomic<float> g_iq_slew{motor::kIqSlewAPerMs};
std::atomic<float> g_vlim{kVoltageLimit};
std::atomic<float> g_temp_limit{kTempLimitC};
// FOC task -> stream/console handshakes (SPI can't run on the control task).
std::atomic<bool> g_request_coast{false};     // apply DRV8353 Hi-Z coast
std::atomic<bool> g_failsafe_msg{false};      // observer fail-safe fired, report it
std::atomic<bool> g_ceiling_msg{false};       // speed collapsed with iq pinned at the clamp
std::atomic<bool> g_coasting{false};          // outputs are Hi-Z; drive cmds must clear

// ATOS side. The supervisor owns the state machine and drives the atomics above
// through hooks (see app_main); the link carries MotorCommand/MotorState.
axiscfg::AxisConfig g_axis;
std::unique_ptr<atoslink::Link> g_link;
std::unique_ptr<supervisor::Supervisor> g_sup;
std::atomic<float> g_enc_rpm_pub{0.0f};   // filtered encoder rotor rpm, for telemetry

// Shaft position and speed from the selected feedback source. Hall position is
// the ISR-validated step accumulator: one step per electrical sector, so
// 360/(6*pp) mech degrees per step (4 deg on the NineBot, 3 on the hub motor).
// Coarse, but multiturn and live whether or not the bridge is driving.
static constexpr float kHallStepRad = 6.28318530718f / (6.0f * (float)kPolePairs);
inline float shaft_position_rad() {
  if (g_fb_hall.load(std::memory_order_relaxed))
    return (float)g_hall_poller.steps() * kHallStepRad;
  return g_encoder ? g_encoder->get_radians() / kEncGear : 0.0f;
}
inline float hall_speed_kp() { return motor::hall_gains_for_axis((int)g_axis.axis_id).kp; }
inline float hall_speed_ki() { return motor::hall_gains_for_axis((int)g_axis.axis_id).ki; }
/// Speed-loop gains follow the feedback source unless 'sg' overrode them.
inline void apply_feedback_gains() {
  if (g_fb_hall.load(std::memory_order_relaxed)) {
    g_spd_kp.store(hall_speed_kp());
    g_spd_ki.store(hall_speed_ki());
  } else {
    g_spd_kp.store(kSpeedKp);
    g_spd_ki.store(kSpeedKi);
  }
}
inline float shaft_rpm() {
  if (g_fb_hall.load(std::memory_order_relaxed))
    return g_hall_drive.rpm_filtered();
  return g_enc_rpm_pub.load(std::memory_order_relaxed);
}
std::atomic<uint16_t> g_drv_status{0};    // last DRV8353 fault poll, raw
std::atomic<bool> g_ev_soft_trip{false};  // guard events for the supervisor, edge-triggered
std::atomic<bool> g_ev_hall_fault{false}; // hall inputs illegal while driving on them
std::atomic<bool> g_ev_stall{false};      // no motion near the integrator clamp for kStallTicks
// Detector budgets, FOC ticks at 20 kHz. The stall window is motor::kStallTicks
// (hub20 3 s since D58, other profiles 2 s).
static constexpr int kHallIllegalTicks = 1000; // 50 ms of 000/111
static constexpr float kStallIntegFrac = 0.8f; // "near the cap": share of the integrator clamp
static constexpr float kStallMinSetRpm = 10.0f; // below this a stopped rotor is the plan
// Stuck wheel (D58, stuck_wheel.hpp; constants and their off values in
// motor_params.hpp). The detector is the FOC task's alone; the evidence lives
// in RTC memory (every reset but a power-on keeps it) and is read by PACE?stuck.
static constexpr stuck::Params kStuck{.no_step_s = motor::kStuckNoStepS,
                                      .min_target_rpm = motor::kStuckMinTargetRpm,
                                      .hold_rpm = motor::kStuckHoldRpm,
                                      .ramp_a_s = motor::kStuckRampApS,
                                      .integ_amps = motor::kStuckIntegAmps,
                                      .keep = motor::kBreakawayKeep,
                                      .break_steps = motor::kStuckBreakSteps,
                                      .overshoot_band_rpm = motor::kOvershootBandRpm};
static_assert(motor::kStuckNoStepS == 0.0f || motor::kStuckBreakSteps > stuck::kStallNoMotionSteps,
              "a breakaway must need more net steps than the stall guard calls no motion");
// The stall guard counts a wheel as asked to move when |h_set| > kStallMinSetRpm
// (also the rest hold's pull-back cap, so a rest hold, target 0, never counts)
// or when the stuck detector says stuck. Stuck needs a target and setpoint over
// kStuckMinTargetRpm, so a wheel stuck under a 5 to 10 rpm command is still
// guarded, and a rest hold (target 0) is never stuck. The detector's threshold
// may therefore sit at or below the guard's, not above it: a wheel the guard
// calls "asked to move" must also be one the detector can call stuck.
static_assert(motor::kStuckMinTargetRpm <= kStallMinSetRpm,
              "the stuck detector must cover every setpoint the stall guard calls motion");
static_assert(motor::kStuckHoldRpm == 0.0f || motor::kStuckHoldRpm > kStallMinSetRpm,
              "a held setpoint must still count as motion wanted for the stall guard");
stuck::Detector g_stuck;
RTC_NOINIT_ATTR stuck::Evidence s_stuck_ev;
std::atomic<uint32_t> g_stuck_boot{0}; // boot number since power-on, stamped on each snapshot
std::atomic<bool> g_stuck_now{false};  // the detector's state, for PACE?stuck
/// Evidence of a stuck-wheel event (FOC task): a stuck episode begun, a
/// breakaway, a release, or a stall trip. Once per event, so it stays out of
/// IRAM (noinline, flash .text); the per-tick decisions are inlined in the loop.
enum class StuckNote : uint8_t { STUCK, BREAKAWAY, RELEASED, STALL };
__attribute__((noinline)) void stuck_note(StuckNote what, float cmd_rpm, float set_rpm,
                                          float integ_a, float iq_a, float amps, float stuck_s,
                                          int steps) {
  if (what == StuckNote::STUCK) {
    s_stuck_ev.count(&stuck::Counts::stuck);
    return;
  }
  if (what == StuckNote::RELEASED) {
    s_stuck_ev.count(&stuck::Counts::released);
    return;
  }
  stuck::Snap s;
  s.boot = g_stuck_boot.load(std::memory_order_relaxed);
  s.t_ms = (uint32_t)(esp_timer_get_time() / 1000);
  s.cmd_rpm = cmd_rpm;
  s.set_rpm = set_rpm;
  s.integ_a = integ_a;
  s.iq_a = iq_a;
  s.amps = amps;
  s.stuck_ms = (uint32_t)(stuck_s * 1000.0f);
  s.steps = steps;
  if (what == StuckNote::BREAKAWAY)
    s_stuck_ev.breakaway(s);
  else
    s_stuck_ev.stall(s);
}
// Speed-loop rest hold (rest_hold.hpp, D43): anchor once no hall step has come
// for this long, and pull back this many rpm per step beyond the deadband.
static constexpr float kRestSettleS = 0.25f;
static constexpr float kRestPullRpmPerStep = 1.0f;
std::atomic<bool> g_ev_thermal{false};
std::atomic<bool> g_ev_overrun{false};
std::atomic<bool> g_ev_drv_fault{false};
std::atomic<float> g_spin_amps{0.0f};         // Id during align, Iq during ramp
std::atomic<float> g_spin_omega_target{0.0f}; // electrical rad/s
std::atomic<float> g_spin_ramp_rate{0.0f};    // electrical rad/s^2
std::atomic<uint32_t> g_spin_align_ticks{0};  // align duration in control ticks

// Textbook PI with clamped integrator (anti-windup) and clamped output, matching
// the current-control harness. Float, FOC-task context.
struct PI {
  float kp{0}, ki{0}, integ{0}, lim{0};
  float step(float err, float dt) {
    integ = std::clamp(integ + ki * err * dt, -lim, lim);
    return std::clamp(kp * err + integ, -lim, lim);
  }
  void reset() { integ = 0; }
};

// High-priority control task pinned to CPU1. Woken by the sampler ISR once per
// (decimated) PWM period; runs the full dq current loop (the float FOC math the
// ISR cannot do). Stage 2a: regulate Id/Iq at a fixed synthetic angle — no
// rotation. Id holds the rotor at that electrical angle; Iq would make torque.
// IRAM_ATTR: the control loop runs up to 20 kHz and is worth keeping out of the
// flash cache. Unlike the sampling ISR (see foc_sampler.hpp, where IRAM_ATTR
// mis-orders the literal pool at -O2 and fails to link with "dangerous
// relocation"), this is an ordinary task function and places cleanly.
//
// Note this improves how long the loop TAKES, not when it starts. Measured
// 2026-08-04: sampler late% is dominated by ISR entry latency, so neither this
// nor a bigger cache moves it — see main/linker.lf.
IRAM_ATTR void foc_task_fn(void *) {
  PI pi_d{}, pi_q{};
  uint32_t last_cyc = 0;
  bool have_last = false;

  for (;;) {
    // pdTRUE clears the count on read, so `got` is how many samples the ISR
    // signalled since we last ran — 1 when we keep up, >1 when we fell behind.
    uint32_t got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
    if (got == 0) { // sampler idle/disabled — hold the loop reset and idle
      have_last = false;
      pi_d.reset();
      pi_q.reset();
      continue;
    }

    const uint32_t c0 = esp_cpu_get_cycle_count();
    float dt = have_last ? (float)(c0 - last_cyc) / 240.0e6f : 50.0e-6f;
    if (dt <= 0.0f || dt > 0.01f)
      dt = 50.0e-6f; // guard the first tick / long gaps
    last_cyc = c0;
    have_last = true;

    pi_d.kp = pi_q.kp = g_kp.load(std::memory_order_relaxed);
    pi_d.ki = pi_q.ki = g_ki.load(std::memory_order_relaxed);
    pi_d.lim = pi_q.lim = g_vlim.load(std::memory_order_relaxed);
    if (g_reset_pi.exchange(false)) {
      pi_d.reset();
      pi_q.reset();
    }
    if (g_reset_obs.exchange(false))
      g_observer.reset();

    // While the bridge coasts (Hi-Z after any stop/trip), the loop output is
    // disconnected from the plant — integrating the ~50 mA measurement noise
    // here wound both integrators to the -vlim rail within ~8 s (seen
    // 2026-08-06: a parked board streaming vd=vq=-20, |v|/vlim 141%), and a
    // HOLD-mode `id`/`iq` re-engage would apply that railed vector as a
    // current bang. Hold the PIs reset; every re-engage then starts from 0 V.
    // STOPPING is unaffected: it unloads with the loop closed BEFORE the
    // coast request, so the live-PI gotcha (§9) is respected.
    if (g_coasting.load(std::memory_order_relaxed)) {
      pi_d.reset();
      pi_q.reset();
    }

    // Measured phase currents -> Clarke -> Park (rotor frame).
    const int px = g_sampler.phase_x();
    const int py = g_sampler.phase_y();
    float i3[3];
    i3[px] = g_sampler.amps_x();
    i3[py] = g_sampler.amps_y();
    i3[3 - px - py] = -(i3[px] + i3[py]);
    const auto ab = foc::clarke(i3[0], i3[1]);

    // Software overcurrent: respond like 'stop', not like a brake — unload to
    // 0 A with the loop closed (works at any angle: zero-current regulation is
    // just current nulling), then the STOPPING path requests Hi-Z. The stream
    // task prints the trip report from the frozen capture.
    if (g_sampler.take_soft_trip()) {
      g_id_target.store(0);
      g_iq_target.store(0);
      g_mode.store(STOPPING);
    }

    // Decide the electrical angle and the dq current targets from the mode.
    // HOLD: both from the console. SPIN: I/f startup, then the stage-4 handoff
    // sub-states — CONVERGE decays iq so the rotor's load angle walks the
    // frames together (see the constants block), then CLOSED drives on the
    // observer angle (true sensorless, torque mode — speed loop is a later
    // stage). STOPPING: rotate the last frame at the last omega with 0 A
    // targets and an INTACT PI so the current unloads without a bemf
    // transient, then hand off to the stream task for Hi-Z coast.
    enum HoState { IF_DRIVE = 0, CONVERGE = 1, CLOSED = 2 };
    static int prev_mode = HOLD;
    static int ho = IF_DRIVE;
    static float iq_cmd = 0.0f; // decayed torque command (CONVERGE and CLOSED)
    static uint32_t flux_bad = 0, engage_ok = 0, conv_ok = 0, conv_stuck = 0, cooldown = 0;
    static float sp_theta = 0.0f, sp_omega = 0.0f, last_th = 0.0f;
    static uint32_t sp_align_left = 0, stop_ticks = 0;
    static bool stop_requested = false;
    static float h_set = 0.0f, h_integ = 0.0f, h_time = 0.0f; // HALL-mode speed loop
    static float h_iq = 0.0f; // last HALL iq reference, the slew limit's state
    // cppcheck-suppress variableScope ; static: the rest hold's state across FOC ticks
    static bool h_rest = false, h_rest_slipped = false; // speed-loop rest hold (see HALL_SPEED)
    // cppcheck-suppress variableScope ; static: the rest hold's state across FOC ticks
    static int h_rest_steps = 0;
    const int mode = g_mode.load(std::memory_order_relaxed);

    // The duration budgets below (kEngageTicks, kStopUnloadTicks, ...) are
    // written in 20 kHz control ticks. Decimation ('n <N>') divides the control
    // rate, so scale them here — otherwise the documented 100 ms unload becomes
    // N x 100 ms at 'n N'.
    const uint32_t dec = std::max<uint32_t>(1, g_sampler.decimation());
    auto in_ticks = [dec](uint32_t ticks_at_20khz) {
      return std::max<uint32_t>(1, ticks_at_20khz / dec);
    };

    // Hall commutation state advances every tick regardless of mode, so the
    // angle/speed are already live when HALL engages and `hs` always reports.
    if (g_hall_ready.load(std::memory_order_relaxed)) {
      // Console 'hofs' trims land here: this task reads the hall table every
      // tick, so the console queues the trim instead of rewriting the table
      // concurrently.
      const float hofs = g_hofs_pending.exchange(0.0f, std::memory_order_relaxed);
      if (hofs != 0.0f)
        g_hall_drive.add_offset_deg(hofs);
      g_hall_poller.poll(dt);
      g_hall_drive.update(g_hall_poller, dt);
    }
    // Encoder commutation state, also live every tick. count_/rpm are atomics
    // the BSP's 1 kHz SSI task refreshes, so the angle here is up to 1 ms
    // stale: 5.4 elec-deg at 60 rpm (0.4% torque) — bump the BSP update rate
    // before chasing higher speeds on the encoder.
    static float enc_rpm_f = 0.0f; // filtered rotor mech rpm
    float enc_theta_e = 0.0f;
    if (g_encoder) {
      enc_theta_e = kEncToElec * (float)g_encoder->get_count() * kEncCntToRad +
                    g_enc_ofs.load(std::memory_order_relaxed);
      enc_theta_e -= kTwoPi * floorf(enc_theta_e / kTwoPi);
      const float erpm = g_encoder->get_rpm() / kEncGear;
      enc_rpm_f += (erpm - enc_rpm_f) * std::min(1.0f, dt / kEncRpmTau);
      g_enc_rpm_pub.store(enc_rpm_f, std::memory_order_relaxed);
    }
    if (mode == SPIN && prev_mode != SPIN) { // entering spin: reset the ramp
      sp_theta = 0.0f;
      sp_omega = 0.0f;
      sp_align_left = in_ticks(g_spin_align_ticks.load(std::memory_order_relaxed));
      iq_cmd = g_spin_amps.load(std::memory_order_relaxed); // full current from the start
      ho = IF_DRIVE;
      flux_bad = engage_ok = conv_ok = conv_stuck = cooldown = 0;
      pi_d.reset();
      pi_q.reset();
      g_observer.reset();
    }
    if (mode == STOPPING && prev_mode != STOPPING) {
      sp_theta = last_th; // frame continuity with whatever was being applied
      stop_ticks = 0;     // sp_omega carries over (0 if we were in HOLD)
      stop_requested = false;
    }
    if (mode == HALL && prev_mode != HALL) {
      // bumpless: setpoint = actual speed, from whichever sensor will drive
      h_set = g_theta_src.load(std::memory_order_relaxed) ? enc_rpm_f : g_hall_drive.rpm_filtered();
      h_integ = 0.0f;
      h_time = 0.0f;
      h_rest = false;
      g_stuck.reset();
      h_iq = 0.0f; // the current PI restarts from 0 V below, so the slew starts at 0 A
      pi_d.reset();
      pi_q.reset();
    }
    prev_mode = mode;

    float th, idref, iqref;
    char mstate = 'H';
    if (mode == SPIN) {
      const float amps = g_spin_amps.load(std::memory_order_relaxed);
      if (sp_align_left > 0) { // DC align at angle 0
        sp_align_left--;
        th = 0.0f;
        idref = amps;
        iqref = 0.0f;
        mstate = 'S';
      } else {
        const float th_est = g_observer.theta();
        const float rpm_est = g_observer.omega() / kRpmToOmegaE; // mechanical
        const float lam = g_obs_lambda.load(std::memory_order_relaxed);
        const float flux = g_observer.flux_mag();
        const bool flux_ok = flux > kFluxFailLo * lam && flux < kFluxFailHi * lam;
        const float revert = g_ho_revert.load(std::memory_order_relaxed);
        idref = 0.0f;
        if (cooldown)
          cooldown--;
        static float spd_set = 0.0f, spd_integ = 0.0f; // speed loop state
        if (ho == CLOSED) { // observer drives; synthetic state shadows it for revert
          th = th_est;
          sp_theta = th_est;
          sp_omega = g_observer.omega();
          // Outer speed loop: ramp the rpm setpoint toward the run target at
          // the run's ramp rate, PI to an iq command bounded by ±amps. Seeded
          // at the CONVERGE exit (setpoint = actual rpm, integrator = decayed
          // iq), so the transfer is bumpless.
          const float rpm_t = g_spin_omega_target.load(std::memory_order_relaxed) / kRpmToOmegaE;
          const float step = g_spin_ramp_rate.load(std::memory_order_relaxed) / kRpmToOmegaE * dt;
          spd_set += std::clamp(rpm_t - spd_set, -step, step);
          const float serr = spd_set - rpm_est;
          const float ki = g_spd_ki.load(std::memory_order_relaxed);
          // ki = 0 is "integrator off": hold it at 0, seed included.
          spd_integ = ki > 0 ? std::clamp(spd_integ + ki * serr * dt, -amps, amps) : 0.0f;
          iq_cmd =
              std::clamp(g_spd_kp.load(std::memory_order_relaxed) * serr + spd_integ, -amps, amps);
          iqref = iq_cmd;
          mstate = 'C';
          if (rpm_est < revert) {
            // Speed collapsed. If iq was pinned at the clamp, the LOAD beat
            // the torque ceiling — I/f has the same ceiling and no angle
            // feedback, so reverting just pole-slips against the brake (seen
            // on the dyno as oscillation). Gentle-stop and say so. A revert
            // WITH headroom is the original estimate-loss case: back to I/f.
            if (iq_cmd >= 0.95f * amps || iq_cmd <= -0.95f * amps) {
              g_mode.store(STOPPING);
              g_id_target.store(0);
              g_iq_target.store(0);
              g_ceiling_msg.store(true);
              ho = IF_DRIVE;
            } else {
              ho = IF_DRIVE; // continuity: sp_theta/sp_omega already track the observer
              cooldown = in_ticks(kCooldownTicks);
            }
          }
        } else { // synthetic I/f ramp keeps running under IF_DRIVE and CONVERGE
          // Sign-aware ramp: negative rpm targets spin the frame backward
          // (needed for the bidirectional hcal that cancels the load-angle
          // bias). Rate is always positive; approach the target from 0.
          const float wt = g_spin_omega_target.load(std::memory_order_relaxed);
          const float wstep = g_spin_ramp_rate.load(std::memory_order_relaxed) * dt;
          sp_omega += std::clamp(wt - sp_omega, -wstep, wstep);
          sp_theta += sp_omega * dt;
          sp_theta -= kTwoPi * floorf(sp_theta / kTwoPi);
          th = sp_theta;
          if (ho == IF_DRIVE) {
            // Ramped restore: after an abort/revert leaves iq_cmd low, walk it
            // back to the run amps at the decay rate instead of snapping — the
            // instant floor→amps step on conv-stuck abort was a torque bang
            // that raced (and sometimes beat) the soft trip to the VDS OCP.
            iq_cmd = std::min(iq_cmd + g_ho_decay.load(std::memory_order_relaxed) * dt, amps);
            iqref = iq_cmd;
            mstate = 'S';
            // Engage only on a SUSTAINED healthy estimate (a single noisy tick
            // triggered chatter on hardware), and never during the cooldown.
            const bool ok =
                !cooldown && flux_ok && rpm_est >= g_ho_engage.load(std::memory_order_relaxed);
            engage_ok = ok ? engage_ok + 1 : 0;
            if (engage_ok >= in_ticks(kEngageTicks)) {
              ho = CONVERGE;
              iq_cmd = amps;
              engage_ok = conv_ok = conv_stuck = 0;
            }
          } else { // CONVERGE: decay iq, let the load angle align the frames
            const float floor_a = std::min(kIqFloorAmps, amps);
            iq_cmd = std::max(iq_cmd - g_ho_decay.load(std::memory_order_relaxed) * dt, floor_a);
            iqref = iq_cmd;
            mstate = 'V';
            float e = th_est - sp_theta; // frame disagreement, -> 0 as gamma -> 90 deg
            e -= kTwoPi * floorf(e / kTwoPi + 0.5f);
            constexpr float kConvergeRad = kConvergeDeg * 3.14159265f / 180.0f;
            conv_ok = (e < kConvergeRad && e > -kConvergeRad) ? conv_ok + 1 : 0;
            if (iq_cmd <= floor_a)
              conv_stuck++;
            if (conv_ok >= in_ticks(kConvergeTicks)) { // frames agree: switching is a near-no-op
              ho = CLOSED;
              th = th_est;
              sp_theta = th_est;
              sp_omega = g_observer.omega();
              spd_set = rpm_est;  // bumpless speed-loop entry: zero error,
              spd_integ = iq_cmd; // integrator holds the converged torque
            } else if (rpm_est < revert || conv_stuck >= in_ticks(kConvStuckTicks)) {
              ho = IF_DRIVE; // didn't converge / estimate collapsed: back to stiff I/f
              cooldown = in_ticks(kCooldownTicks);
            }
          }
        }
        // Fail-safe: the observer has (or is gaining) authority and its flux
        // estimate left the physical band — the rotor is lost. Coast, never
        // fight a bad angle with real current.
        if (ho != IF_DRIVE) {
          flux_bad = flux_ok ? 0 : flux_bad + 1;
          if (flux_bad >= in_ticks(kFluxFailTicks)) {
            // Same gentle exit as 'stop': closed-loop unload, then Hi-Z. A
            // hard cut here was itself a violent event (bemf brake bang that
            // could fire the hardware OCP and muddy the diagnosis).
            g_mode.store(STOPPING);
            g_id_target.store(0);
            g_iq_target.store(0);
            g_failsafe_msg.store(true);
            ho = IF_DRIVE;
            flux_bad = 0;
          }
        }
      }
    } else if (mode == HALL) {
      // Sensor-commutated FOC: absolute angle from the hall table (hrun/sine/
      // hiq) or the MT6701 (erun/eiq), torque from the speed loop or a direct
      // iq. Works from 0 rpm under load — where the observer can't. The
      // encoder source has no stall blind spot: the angle stays live between
      // hall edges instead of freezing while the rotor creeps.
      const bool esrc = g_theta_src.load(std::memory_order_relaxed) != 0;
      const float rpm_meas = esrc ? enc_rpm_f : g_hall_drive.rpm_filtered();
      const float amps = g_hall_amps.load(std::memory_order_relaxed);
      th = esrc ? enc_theta_e : g_hall_drive.theta();
      idref = 0.0f;
      const int sub = g_hall_sub.load(std::memory_order_relaxed);
      if (sub != HALL_SPEED)
        h_rest = false;
      // The stuck detector (D58) runs on halls in the speed sub-mode only.
      if (sub != HALL_SPEED || esrc)
        g_stuck.reset();
      float integ_prev = h_integ; // before this tick's integration, for the slew's anti-windup
      if (sub == HALL_TORQUE) {
        iqref = std::clamp(g_hall_iq.load(std::memory_order_relaxed), -amps, amps);
        // Track so a later switch to speed control enters bumplessly.
        h_set = rpm_meas;
        h_integ = iqref;
        mstate = 'Q';
      } else {
        float target;
        if (sub == HALL_SINE) {
          h_time += dt;
          const float per = std::max(g_sine_period.load(std::memory_order_relaxed), 1.0f);
          target = g_sine_amp.load(std::memory_order_relaxed) * sinf(kTwoPi * h_time / per);
          h_set = target; // sine IS the profile — no extra rate limit on top
          mstate = 'W';
        } else if (sub == HALL_POS) {
          // Position P(D) on the shaft accumulator (encoder or hall steps) -> rpm setpoint.
          const float pos_deg = shaft_position_rad() * (180.0f / 3.14159265f);
          float perr = g_pos_target.load(std::memory_order_relaxed) - pos_deg;
          // On halls the position is quantized to one step, so an error inside
          // one step is not an error: treat it as zero and let the speed
          // integrator bleed off instead of winding up against the detent.
          if (g_fb_hall.load(std::memory_order_relaxed) &&
              std::fabs(perr) <= kHallStepRad * (180.0f / 3.14159265f)) {
            perr = 0.0f;
            h_integ -= h_integ * std::min(1.0f, dt / 0.5f);
          }
          static float perr_prev = 0.0f;
          if (g_pos_kick.exchange(false, std::memory_order_relaxed))
            perr_prev = perr; // no derivative kick on a fresh setpoint
          const float pdterm = (perr - perr_prev) / dt;
          perr_prev = perr;
          const float maxrpm = g_pos_maxrpm.load(std::memory_order_relaxed);
          h_set = std::clamp(g_pos_kp.load(std::memory_order_relaxed) * perr +
                                 g_pos_kd.load(std::memory_order_relaxed) * pdterm,
                             -maxrpm, maxrpm);
          mstate = 'P';
        } else {
          target = g_hall_rpm.load(std::memory_order_relaxed);
          // Stuck wheel (D58). Stuck: the setpoint ramps to the hold speed,
          // not the command. Breakaway: it ramps on from the hold (or the
          // measured speed, if higher) and the integrator is bled once (also
          // when the command drops or reverses while stuck). All inert with
          // the off values.
          if (!esrc) {
            const int hsteps = g_hall_poller.steps();
            const stuck::Event sev =
                g_stuck.update(kStuck, target, h_set, hsteps, g_hall_poller.since_s(), dt);
            if (sev == stuck::Event::STUCK) {
              stuck_note(StuckNote::STUCK, 0, 0, 0, 0, 0, 0, 0);
            } else if (sev == stuck::Event::BREAKAWAY) {
              stuck_note(StuckNote::BREAKAWAY, target, h_set, h_integ, h_iq, amps,
                         g_stuck.stuck_s(), g_stuck.progress(hsteps));
              h_set = g_stuck.resume_rpm(target, rpm_meas, h_set);
              h_integ *= kStuck.keep;
            } else if (sev == stuck::Event::RELEASED) {
              stuck_note(StuckNote::RELEASED, 0, 0, 0, 0, 0, 0, 0);
              h_integ *= kStuck.keep;
            }
          }
          const float step = g_hall_ramp.load(std::memory_order_relaxed) * dt;
          h_set += std::clamp(g_stuck.goal_rpm(kStuck, target) - h_set, -step, step);
          mstate = 'L';
          // Rest hold. A zero setpoint on a stopped wheel kept whatever current
          // the integrator held at the last hall edge (1-1.5 A at rest on the
          // chair, 2026-10-29): the halls freeze, the error reads 0 and nothing
          // unwinds it. So anchor the stop position and run the HOLD deadband:
          // within one step the integrator bleeds to 0, past it the setpoint
          // pulls back to the anchor. A slip means the slope needs that
          // current, so the bleed stays off until the wheel is driven again.
          // D43: anchor only after kRestSettleS without a hall step (the speed
          // loop's overshoot through zero is not a slip), and pull back in
          // proportion to the steps beyond the deadband, not a 10 rpm kick.
          if (!esrc && target == 0.0f && (h_rest || h_set == 0.0f)) {
            const int steps_now = g_hall_poller.steps();
            if (!h_rest && foc::rest_settled(rpm_meas, g_hall_poller.since_s(),
                                             motor::kStoppedRpm, kRestSettleS)) {
              h_rest = true;
              h_rest_slipped = false;
              h_rest_steps = steps_now;
            }
            if (h_rest) {
              const int perr = h_rest_steps - steps_now;
              h_set = foc::rest_pullback_rpm(perr, kRestPullRpmPerStep, kStallMinSetRpm);
              if (std::abs(perr) <= 1) {
                if (!h_rest_slipped)
                  h_integ -= h_integ * std::min(1.0f, dt / 0.5f);
              } else {
                h_rest_slipped = true;
              }
              mstate = 'Z';
            }
          } else {
            h_rest = false;
          }
        }
        g_hall_set_pub.store(h_set, std::memory_order_relaxed);
        const float serr = std::clamp(h_set - rpm_meas, -kHallErrClampRpm, kHallErrClampRpm);
        const float ki = g_spd_ki.load(std::memory_order_relaxed);
        // ki = 0 is "integrator off": hold it at 0, the torque-mode seed included.
        // Stuck (D58): ramped toward a lower clamp instead (stuck_wheel.hpp);
        // otherwise exactly clamp(h_integ + ki * serr * dt, -amps, amps).
        integ_prev = h_integ;
        h_integ = g_stuck.integrate(kStuck, h_integ, ki, serr, amps, dt);
        g_stuck_now.store(g_stuck.stuck(), std::memory_order_relaxed);
        iqref = std::clamp(g_spd_kp.load(std::memory_order_relaxed) * serr + h_integ, -amps, amps);
      }
      // Speed governor (see g_hall_vmax): torque in the direction of motion
      // rolls off to zero across a band and goes negative beyond it, whatever
      // the sub-mode asked for. Symmetric, so reverse runaway is caught too.
      // TORQUE: the band sits BELOW the limit, so a torque command settles
      // under it. Speed/position: the band sits ABOVE the limit, so the loop
      // can reach its (already clamped) setpoint and only a released stall or
      // a wound integrator gets cut. Measured 2026-09-25: a stalled speed loop
      // released at the 10 A cap hit 18.5 rad/s against a 6.3 rad/s limit.
      {
        const float vmax = g_hall_vmax.load(std::memory_order_relaxed);
        if (vmax > 0.0f) {
          const float band = std::max(0.2f * vmax, 5.0f);
          const float edge = sub == HALL_TORQUE ? vmax - band : vmax;
          const float fwd_cap = amps * std::clamp((edge + band - rpm_meas) / band, -1.0f, 1.0f);
          const float rev_cap = -amps * std::clamp((edge + band + rpm_meas) / band, -1.0f, 1.0f);
          iqref = std::clamp(iqref, rev_cap, fwd_cap);
        }
      }
      // Overshoot limiter (D58b): in the hall speed sub-mode, driving torque
      // rolls off once the wheel runs kOvershootBandRpm past its own setpoint
      // (zero at twice the band); torque against motion is untouched and it
      // never brakes by itself (stuck_wheel.hpp overshoot_cap). Off: band 0.
      if (sub == HALL_SPEED && !esrc)
        iqref = stuck::overshoot_cap(iqref, h_set, rpm_meas, kStuck.overshoot_band_rpm);
      // iq slew (D40), last, so it covers every sub-mode and the governor's
      // brake: a rising |iq| grows at most g_iq_slew A/ms; anything toward
      // zero passes at once. Torque mode too: a slew is board protection, and
      // a full-scale rise (15 ms at 2 A/ms) fits inside one MIB command period.
      // Anti-windup for the speed/position loop: while the slew holds iq short
      // of what the loop asked for, the integrator keeps last tick's value
      // whenever this tick's step would push it further the same way.
      {
        const float slew = g_iq_slew.load(std::memory_order_relaxed);
        const float want = iqref;
        iqref = foc::slew_rising(want, h_iq, slew * 1000.0f * dt);
        if (sub != HALL_TORQUE && iqref != want &&
            (want > iqref ? h_integ > integ_prev : h_integ < integ_prev))
          h_integ = g_stuck.restore(kStuck, integ_prev, amps);
        h_iq = iqref;
      }
      // Frame continuity for STOPPING (trip/'stop'/thermal all exit through it).
      sp_theta = th;
      sp_omega = esrc ? rpm_meas * kRpmToOmegaE : g_hall_drive.omega_e();

      // Feedback guards, only while commutating on the halls. Both exit like a
      // trip: unload through STOPPING, Hi-Z coast, and the supervisor names it.
      //   HALL:  an illegal input state (000/111) for 50 ms. A legal-but-wrong
      //          state from one bad line is caught by the stall guard instead.
      //   STALL: speed or position sub-mode asking for motion, the speed
      //          integrator past kStallIntegFrac of its clamp in force (pushing
      //          hard, and smooth unlike iq, which chatters 6..10 A at a stalled
      //          sector edge), and no net hall progress over motor::kStallTicks
      //          (a hand-held wheel bounces +/-1 step). A blocked wheel, or halls
      //          that stopped reporting. Torque sub-mode is exempt: pushing on a
      //          wall at a commanded torque is legitimate. The clamp in force is
      //          the stuck clamp while stuck (D58), else amps: judged against
      //          amps, a stuck wheel's integrator could never reach 0.8 x 30 A.
      static int hall_illegal_ticks = 0;
      static stuck::StallGuard stall_guard;
      if (!esrc) {
        const uint8_t hs = g_hall_poller.raw_state();
        hall_illegal_ticks = (hs == 0 || hs == 7) ? hall_illegal_ticks + 1 : 0;
        const int steps_now = g_hall_poller.steps();
        const bool wants_motion =
            sub != HALL_TORQUE && (std::fabs(h_set) > kStallMinSetRpm || g_stuck.stuck());
        const bool stalled =
            stall_guard.update(wants_motion, std::fabs(h_integ), g_stuck.integ_clamp(kStuck, amps),
                               kStallIntegFrac, steps_now, motor::kStallTicks);
        if (hall_illegal_ticks >= kHallIllegalTicks || stalled) {
          if (hall_illegal_ticks >= kHallIllegalTicks) {
            g_ev_hall_fault.store(true);
          } else {
            stuck_note(StuckNote::STALL, g_hall_rpm.load(std::memory_order_relaxed), h_set, h_integ,
                       h_iq, amps, g_stuck.stuck() ? g_stuck.stuck_s() : 0.0f,
                       stall_guard.last_progress());
            g_ev_stall.store(true);
          }
          hall_illegal_ticks = 0;
          stall_guard.reset();
          g_hall_iq.store(0.0f);
          g_hall_rpm.store(0.0f);
          g_mode.store(STOPPING); // takes effect next tick, like a trip
        }
      } else {
        hall_illegal_ticks = 0;
        stall_guard.reset();
      }
    } else if (mode == RLV) {
      // R/L identification: the branch only counts down; the actual voltage
      // step is injected after the PI (see below) so the loops can't fight it.
      th = 0.0f;
      idref = 0.0f;
      iqref = 0.0f;
      sp_omega = 0.0f;
      mstate = 'R';
      int left = g_rl_left.load(std::memory_order_relaxed);
      if (left > 0) {
        g_rl_left.store(left - 1, std::memory_order_relaxed);
      } else {
        g_id_target.store(0.0f);
        g_iq_target.store(0.0f);
        g_theta.store(0.0f);
        g_mode.store(HOLD);
      }
    } else if (mode == STOPPING) {
      sp_theta += sp_omega * dt; // keep the frame rotating: no dq frame jump
      sp_theta -= kTwoPi * floorf(sp_theta / kTwoPi);
      th = sp_theta;
      idref = 0.0f;
      iqref = 0.0f;
      mstate = 'X';
      if (!stop_requested && ++stop_ticks >= in_ticks(kStopUnloadTicks)) {
        stop_requested = true;
        g_request_coast.store(true);
      }
    } else { // HOLD
      th = g_theta.load(std::memory_order_relaxed);
      th -= kTwoPi * floorf(th / kTwoPi);
      idref = g_id_target.load(std::memory_order_relaxed);
      iqref = g_iq_target.load(std::memory_order_relaxed);
      sp_omega = 0.0f;
    }
    last_th = th;

    // Hall calibration: while I/f drives (SPIN in 'S', align done), the drive
    // angle is ground truth for whatever sector the halls currently report.
    // Requires equal ticks in each spin direction (load-angle cancellation).
    static bool cal_active = false;
    const uint32_t cal_arm_ticks = g_hcal_ticks.load(std::memory_order_relaxed);
    if (cal_arm_ticks > 0 && mode == SPIN && mstate == 'S' && sp_align_left == 0 &&
        g_hall_ready.load(std::memory_order_relaxed)) {
      if (!cal_active) {
        g_hall_drive.cal_arm(in_ticks(cal_arm_ticks));
        cal_active = true;
      }
      // Accumulate ONLY while the rotor actually rotates (a hall transition
      // within the last 50 ms). Pre-breakaway/hand-start stall time otherwise
      // smears a full sweep of drive angles into one parked sector — that
      // poisoned a whole table on the dyno while looking perfectly uniform.
      const int r = g_hall_poller.since_s() < 0.05f
                        ? g_hall_drive.cal_step(g_hall_poller.sector(), th, sp_omega >= 0.0f)
                        : 0;
      if (r != 0) {
        g_hcal_result.store(r, std::memory_order_relaxed);
        g_hcal_ticks.store(0, std::memory_order_relaxed);
        cal_active = false;
      }
    } else if (cal_arm_ticks == 0) {
      cal_active = false; // console can re-arm cleanly
    }

    const float s = espp::fast_sin(th);
    const float c = espp::fast_cos(th);
    const auto dq = foc::park(ab, s, c);

    // Two PI current loops -> dq voltage -> inverse Park -> SVPWM -> duties.
    float vd = pi_d.step(idref - dq.d, dt);
    float vq = pi_q.step(iqref - dq.q, dt);
    if (mode == RLV) { // open-loop voltage step for the R/L fit
      vd = g_rl_volts.load(std::memory_order_relaxed);
      vq = 0.0f;
      pi_d.reset();
      pi_q.reset();
    }
    const auto vab = foc::inverse_park({vd, vq}, s, c);
    const auto duties = foc::svpwm(vab, kBusVoltage, kMinDuty, kMaxDuty);
    set_duties(duties.a, duties.b, duties.c);
    if (g_auto_phase.load(std::memory_order_relaxed))
      g_sampler.select_lowest_two(duties.a, duties.b, duties.c);

    // Flux observer — runs in parallel, NO control authority (the I/f angle above
    // still drives). Feed it this tick's measured current and the PREVIOUS tick's
    // applied voltage (that voltage produced this current). Purely for logging
    // theta_est against the halls; nothing downstream uses its output yet.
    static float va_prev = 0.0f, vb_prev = 0.0f;
    g_observer.set_params({g_obs_r.load(std::memory_order_relaxed),
                           g_obs_l.load(std::memory_order_relaxed),
                           g_obs_lambda.load(std::memory_order_relaxed),
                           g_obs_flux_gain.load(std::memory_order_relaxed),
                           g_obs_pll_kp.load(std::memory_order_relaxed),
                           g_obs_pll_ki.load(std::memory_order_relaxed)});
    g_observer.update(ab.alpha, ab.beta, va_prev, vb_prev, dt);
    va_prev = vab.alpha;
    vb_prev = vab.beta;

    constexpr float kRadToDeg = 180.0f / 3.14159265f;
    g_foc.publish({dq.d, dq.q, iqref, vd, vq, th * kRadToDeg, sp_omega / kRpmToOmegaE,
                   g_observer.theta() * kRadToDeg, g_observer.omega() / kRpmToOmegaE,
                   g_observer.flux_mag(), mstate});

    // Fill the capture ring if the host armed it.
    {
      const int want = g_cap_want.load(std::memory_order_relaxed);
      if (want > 0) {
        static int cap_div = 0;
        if (++cap_div >= g_cap_every.load(std::memory_order_relaxed)) {
          cap_div = 0;
          const int n = g_cap_n.load(std::memory_order_relaxed);
          if (n < want && n < kCapMax) {
            const int cm = g_cap_mode.load(std::memory_order_relaxed);
            if (cm == 1) {
              g_cap_buf[n][0] = ab.alpha;
              g_cap_buf[n][1] = ab.beta;
              g_cap_buf[n][2] = vab.alpha;
            } else if (cm == 2) {
              // smooth encoder cal: drive angle vs raw encoder electrical
              // angle (no offset applied), sampled while I/f rotates. The
              // host circular-means (th - enc) over both spin directions.
              float ee = 0.0f;
              if (g_encoder) {
                ee = kEncToElec * (float)g_encoder->get_count() * kEncCntToRad;
                ee -= kTwoPi * floorf(ee / kTwoPi);
              }
              g_cap_buf[n][0] = th * (180.0f / 3.14159265f);
              g_cap_buf[n][1] = ee * (180.0f / 3.14159265f);
              g_cap_buf[n][2] = dq.q;
            } else {
              g_cap_buf[n][0] =
                  g_encoder ? g_encoder->get_radians() / kEncGear * (180.0f / 3.14159265f) : 0.0f;
              g_cap_buf[n][1] = enc_rpm_f;
              g_cap_buf[n][2] = dq.q;
            }
            g_cap_n.store(n + 1, std::memory_order_relaxed);
          } else {
            g_cap_want.store(0, std::memory_order_relaxed);
          }
        }
      }
    }

    const uint32_t dt_cyc = esp_cpu_get_cycle_count() - c0;
    if (dt_cyc > g_foc.compute_cyc_max.load(std::memory_order_relaxed))
      g_foc.compute_cyc_max.store(dt_cyc, std::memory_order_relaxed);
    g_foc.task_runs.fetch_add(1, std::memory_order_relaxed);
    g_foc.notifications.fetch_add(got, std::memory_order_relaxed);
  }
}

void drv_check(const std::shared_ptr<espp::PaceRacerBoard::GateDriver> &gd, const char *where);

// DRV8353 VSENSE overcurrent protection (SEN_OCP), runtime-settable by 'sen'.
// configure_drv honours it so that 'clr' and the boot retry do not re-arm a
// protection the operator has deliberately turned off. SEN_OCP trips on the SP
// pin exceeding SEN_LVL (0.25 V) which across the 1 mOhm shunt is ~250 A, so it
// cannot fire legitimately; VDS OCP and the software trip are the real limits.
// Default OFF: measured 2026-09-23, enabling it trips SA_OC instantly on this
// board with no motor attached and no current flowing, which latches the whole
// bridge off and blocks every operation. Re-enable with 'sen 1' to investigate.
std::atomic<bool> g_sense_ocp{false};

// Write the DRV8353's protection and sense configuration, then read it back.
// Shared by boot, boot's retry loop, and 'clr'. It has to be re-runnable: an
// ENABLE reset pulse longer than the device's reset window puts it through
// sleep, and every register comes back at its power-on default.
// VDS OCP level written at boot and on every 'clr' (motor_params kBootVdsLevel).
// 'vds' changes it live until the next of those.
static constexpr auto kBootVds =
    static_cast<espp::PaceRacerBoard::GateDriver::VdsLevel>(motor::kBootVdsLevel);

bool configure_drv(const std::shared_ptr<espp::PaceRacerBoard::GateDriver> &gd,
                   espp::PaceRacerBoard::GateDriver::OcpControl &ocp,
                   espp::PaceRacerBoard::GateDriver::CsaControl &csa,
                   espp::PaceRacerBoard::GateDriver::DriverControl &dcv, bool trace = false) {
  using GD = espp::PaceRacerBoard::GateDriver;
  std::error_code ec;
  gd->clear_faults(ec);
  if (trace)
    drv_check(gd, "after clr_flt");
  // Force-write DRIVER_CONTROL rather than read-modify-write, so a poisoned
  // COAST bit from an old binary cannot survive.
  GD::DriverControl drv_ctl{.raw = 0x0000};
  // Traced write by write on the first pass: if a specific register write is
  // what asserts the fault, this names it instead of leaving it to inference.
  bool ok = gd->write_driver_control(drv_ctl, ec);
  if (trace)
    drv_check(gd, "w driver_ctl");
  ok = ok && gd->set_ocp_mode(GD::OcpMode::LATCHED_SHUTDOWN, ec) &&
       gd->set_ocp_deglitch(GD::OcpDeglitch::US_4, ec) &&
       gd->set_vds_level(kBootVds, ec); // per profile: hub20 0.30 V, board protection only
  if (trace)
    drv_check(gd, "w ocp/vds");
  const bool want_sen = g_sense_ocp.load();
  ok = ok && gd->set_sense_overcurrent_enabled(want_sen, ec) &&
       gd->set_sense_level(GD::SenseLevel::V_0_25, ec) && gd->set_csa_gain(GD::CsaGain::GAIN_20, ec);
  gd->clear_faults(ec); // the CSA write itself can trip SEN_OCP; clear after it
  if (trace)
    drv_check(gd, "w csa");
  gd->clear_faults(ec);
  ocp = gd->read_ocp_control(ec);
  csa = gd->read_csa_control(ec);
  dcv = gd->read_driver_control(ec);
  return ok && !ec && !dcv.coast() && !dcv.brake() &&
         ocp.ocp_mode() == GD::OcpMode::LATCHED_SHUTDOWN &&
         ocp.deglitch() == GD::OcpDeglitch::US_4 && ocp.vds_level() == kBootVds &&
         csa.sense_overcurrent_disabled() != want_sen &&
         csa.sense_level() == GD::SenseLevel::V_0_25 && csa.gain() == GD::CsaGain::GAIN_20;
}

// Read and print the DRV8353 fault + VGS status with a label. Boot drives the
// gates in several distinct steps (enable, each set_pwm, zero-cal, set_edge,
// sampler enable) and the periodic poll only looks every 5 s, so without this
// a fault latched anywhere in boot just shows up as "fault at 4.9 s" with no
// idea which step caused it. Two SPI reads, boot-only, no timing cost.
struct DrvCheck {
  const char *where;
  uint16_t f1, vgs;
  bool spi_ok;
};
// Buffered, because boot prints are lost in the USB re-enumeration gap after a
// flash (see the note in the DRV config retry loop). 'bootlog' replays them.
std::array<DrvCheck, 12> g_drv_checks{};
size_t g_drv_check_n = 0;
TaskHandle_t g_main_task = nullptr; // app_main / console task, for its stack margin

// ---- Health reports (PACE?health / PACE?net / PACE?stacks, health.hpp) -------
//
// Read-only, built on the discovery responder's task (eth_link, priority 4)
// when a host asks. Everything here reads atomics or takes a mutex its owner
// holds for microseconds; the two things that are not free are kept off the
// poll path:
//  - a task-name lookup holds the kernel lock with interrupts masked, so the
//    stack marks are read only while the bridge is Hi-Z (g_coasting) and at
//    most every kStackReadEveryUs; stacks.age_s tells. No task handle is kept
//    between two readings (see kStackTasks). The RTPS tasks, which come and
//    go, are sampled by the link task that owns them;
//  - heap_caps_get_largest_free_block() walks the whole heap inside the heap
//    lock, interrupts masked on the calling core. The sampler ISR's late
//    margin is 5 us, so it is refreshed only while the bridge is Hi-Z
//    (g_coasting) and at most every kHeapWalkEveryS; heap.largest_age_s tells.

// Resets since power-on. RTC memory survives a software reset, a panic and a
// watchdog; after a power cycle its content is arbitrary, the check fails and
// the count starts again.
struct BootCount {
  uint32_t magic;
  uint32_t boots; ///< this boot included
  uint32_t sw;    ///< esp_restart(): OTA, console/ethernet reset, network watchdog
  uint32_t panic; ///< exception, abort
  uint32_t wdt;   ///< task, interrupt or other watchdog
  uint32_t brownout;
  uint32_t check;
  static constexpr uint32_t kMagic = 0x424F4F54; // "BOOT"
  uint32_t sum() const {
    return (magic ^ boots ^ (sw << 8) ^ (panic << 16) ^ (wdt << 24) ^ brownout) * 16777619u;
  }
};
RTC_NOINIT_ATTR BootCount s_boot_count;

void note_boot() {
  BootCount &b = s_boot_count;
  const auto reason = esp_reset_reason();
  if (reason == ESP_RST_POWERON || b.magic != BootCount::kMagic || b.check != b.sum())
    b = {};
  b.magic = BootCount::kMagic;
  b.boots++;
  switch (reason) {
  case ESP_RST_SW:
    b.sw++;
    break;
  case ESP_RST_PANIC:
    b.panic++;
    break;
  case ESP_RST_INT_WDT:
  case ESP_RST_TASK_WDT:
  case ESP_RST_WDT:
    b.wdt++;
    break;
  case ESP_RST_BROWNOUT:
    b.brownout++;
    break;
  default:
    break;
  }
  b.check = b.sum();
}

// Tasks that live from boot to reset, by the name each is created with.
// FreeRTOS keeps 15 characters, hence "pace racer inte" (rrupts).
//
// Only the numbers are kept, never a TaskHandle_t. Up to fw 0.4.20 the handles
// were looked up once at the end of boot and kept. On the first boot after an
// OTA the ethernet link's self-confirm thread was a second task named
// "eth_link" (demo::detach_named_thread says why); the lookup returned that
// one, the thread ended seconds later, and the next PACE?stacks read a stack
// pointer out of its freed TCB: 0 B "unused" on drive_right, a LoadProhibited
// panic on drive_left (2026-12-03 08:07, uxTaskGetStackHighWaterMark from
// health_report). A handle is now looked up by name and used in the same
// pass, about 20 short kernel critical sections (as the 'atos' command does
// six at a time), and only while the bridge is Hi-Z.
constexpr const char *kStackTasks[] = {
    "main",     "foc",       "supervisor", "stream",          "AtosLink", "netwd",
    "eth_link", "eth_rx",    "usb_rx",     "con_tx",          "tcpip",    "w5500_tsk",
    "sys_evt",  "esp_timer", "TinyUSB",    "pace racer inte", "ipc0",     "ipc1",
    "IDLE0",    "IDLE1",
};
static_assert(std::size(kStackTasks) + atoslink::kRtpsTaskCount <= health::kMaxStacks,
              "PACE?stacks holds health::kMaxStacks tasks");
// Responder task only (health_report is the discovery responder's).
struct StackMark {
  int32_t unused{-1};
};
StackMark g_stack_marks[std::size(kStackTasks)];
int64_t g_stacks_read_us = 0; // 0 = not read yet
constexpr int64_t kStackReadEveryUs = 5 * 1000 * 1000;

constexpr uint32_t kHeapWalkEveryS = 10;
std::atomic<uint32_t> g_heap_largest{0};
std::atomic<uint32_t> g_heap_largest_at_s{0};

health::Identity health_identity() {
  health::Identity id;
  id.version = esp_app_get_description()->version;
  id.axis = (int)g_axis.axis_id;
  id.axis_name = axiscfg::axis_name(g_axis.axis_id);
  esp_read_mac(id.mac, ESP_MAC_BASE);
  id.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
  return id;
}

// ---- Flight recorder (boot_record.hpp) ----------------------------------------
//
// One record per boot in NVS (namespace "bootrec", keys ra..rp), read back with
// PACE?boots. Who touches flash, and when:
//  - app_main (main task, priority 1) writes this boot's first record and the
//    stages before each step that can hang or return. All of them run before
//    the supervisor exists or with it DISARMED and the bridge at 0 A, as the
//    axis config read at boot always has.
//  - the stream task (priority 0, rec_poll once a second) writes the later
//    stages and the checkpoints, and only when rec_may_write(): supervisor
//    DISARMED and no console command driving. Never the supervisor, the FOC
//    task, the sampler ISR, the RTPS tasks or netwd. A write stops the cache
//    on both cores for its duration (milliseconds; tens with an NVS page
//    erase), which is why it waits for DISARMED: no command watchdog runs
//    there and the bridge carries no load.
//  - the discovery responder (eth_link, priority 4) reads one record at a
//    time for PACE?boots, only while rec_may_read() (also when Hi-Z in
//    ARMED+COAST: a read stops the cache for microseconds), and gives up at
//    once if the stream task is writing (a try-lock, never a wait).
// While armed, the checkpoint lives in RTC memory (s_rec_rtc, refreshed every
// second); the next boot copies it into flash unless the reset was a
// power-on, which wipes RTC.
class NvsBootStore : public bootrec::Store {
public:
  bool open() { return nvs_open("bootrec", NVS_READWRITE, &h_) == ESP_OK; }
  bool read(uint8_t slot, bootrec::Record &out) override {
    const char key[3] = {'r', (char)('a' + slot), 0};
    size_t n = sizeof(out);
    return nvs_get_blob(h_, key, &out, &n) == ESP_OK && n == sizeof(out);
  }
  bool write(uint8_t slot, const bootrec::Record &r) override {
    const char key[3] = {'r', (char)('a' + slot), 0};
    return nvs_set_blob(h_, key, &r, sizeof(r)) == ESP_OK && nvs_commit(h_) == ESP_OK;
  }

private:
  nvs_handle_t h_{0};
};
static_assert(bootrec::kSlots <= 26, "one letter per slot key");
NvsBootStore g_rec_store;
bootrec::Recorder g_rec;
RTC_NOINIT_ATTR bootrec::Record s_rec_rtc;

uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

/// Flash writes allowed: nothing commanded yet (boot), or the supervisor
/// DISARMED with no console drive (as atoslink's drive_fn decides it).
bool rec_may_write() {
  if (!g_sup)
    return true;
  const auto st = g_sup->state();
  const bool console_drive = st.mode == rammp::ControlMode::COAST && g_mode.load() != HOLD;
  return st.state == rammp::BoardState::DISARMED && !console_drive;
}
/// Flash reads: as writes, or whenever the bridge is Hi-Z.
bool rec_may_read() { return g_coasting.load(std::memory_order_relaxed) || rec_may_write(); }

void rec_begin(espp::Logger &logger) {
  const auto reason = esp_reset_reason();
  const bool rtc_ok = reason != ESP_RST_POWERON && s_rec_rtc.valid();
  const esp_err_t merr = axiscfg::mount();
  if (merr != ESP_OK || !g_rec_store.open()) {
    logger.error("bootrec: NVS unavailable ({}); flight recorder off", esp_err_to_name(merr));
    return;
  }
  // What ended the last boot (lastline::begin, D57) goes into its record with
  // the checkpoint the RTC kept; a power-on keeps neither.
  bootrec::Record last = s_rec_rtc;
  if (rtc_ok) {
    last.flags = bootrec::with_end(last.flags, (uint8_t)lastline::last_end());
    last.seal();
  }
  if (!g_rec.begin(&g_rec_store, (uint8_t)reason, motor::kFwVersion, rtc_ok ? &last : nullptr,
                   now_ms())) {
    logger.error("bootrec: first write failed; flight recorder off");
    return;
  }
  s_rec_rtc = g_rec.mirror();
  const auto &sm = g_rec.summary();
  logger.info("bootrec: boot #{} | {} earlier records ({} bad) | {} since power-on | {} "
              "incomplete, last at {}",
              g_rec.seq(), sm.valid, sm.bad, sm.since_power_on, sm.incomplete,
              bootrec::stage_name(sm.last_incomplete_stage));
}
void rec_stage(bootrec::Stage s, bool write) {
  lastline::boot_beat(); // app_main is alive: the RTC watchdog's boot feed (D57)
  g_rec.stage(s, write && rec_may_write(), now_ms());
  s_rec_rtc = g_rec.mirror();
}
void rec_failed() {
  g_rec.failed(now_ms());
  s_rec_rtc = g_rec.mirror();
  lastline::give_up(); // mute as before, not a restart every 30 s (last_line.hpp)
}
/// Stream task, once a second.
void rec_poll() {
  if (!g_rec.on())
    return;
  const uint32_t t = now_ms();
  if (g_link) {
    if (g_rec.stage() < bootrec::LEASE && !g_link->ip().empty())
      g_rec.stage(bootrec::LEASE, false, t);
    if (g_rec.stage() < bootrec::RTPS && g_link->rtps_up())
      g_rec.stage(bootrec::RTPS, false, t);
  }
  bootrec::Live in;
  in.now_ms = t;
  in.uptime_s = t / 1000;
  in.heap_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
  if (g_sup) {
    const auto st = g_sup->state();
    const auto cs = g_sup->cmd_stats();
    if (g_rec.stage() < bootrec::FIRST_CMD && cs.received > 0)
      g_rec.stage(bootrec::FIRST_CMD, false, t);
    in.state = (uint8_t)st.state;
    in.fault = (uint8_t)st.fault_code;
    in.soft = cs.soft_timeouts;
  }
  if (g_link && g_link->monitor())
    in.net = g_link->monitor()->cause_code();
  g_rec.poll(in, rec_may_write());
  s_rec_rtc = g_rec.mirror();
}

std::string health_report(std::string_view what) {
  if (what == "health") {
    health::Health h;
    h.id = health_identity();
    const uint32_t now_s = h.id.uptime_s;
    h.heap_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    h.heap_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    if (g_coasting.load(std::memory_order_relaxed) &&
        (g_heap_largest_at_s.load() == 0 ||
         now_s - g_heap_largest_at_s.load() >= kHeapWalkEveryS)) {
      g_heap_largest.store(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
      g_heap_largest_at_s.store(now_s ? now_s : 1);
    }
    h.heap_largest = g_heap_largest.load();
    h.heap_largest_age_s = g_heap_largest_at_s.load() ? now_s - g_heap_largest_at_s.load() : now_s;
    h.reset_reason = demo::reset_reason_name();
    h.boots = s_boot_count.boots;
    h.resets_sw = s_boot_count.sw;
    h.resets_panic = s_boot_count.panic;
    h.resets_wdt = s_boot_count.wdt;
    h.resets_brownout = s_boot_count.brownout;
    h.last_end = selfrst::end_name(lastline::last_end());
    if (g_sup) {
      const auto st = g_sup->state();
      h.state = (int)st.state;
      h.mode = (int)st.mode;
      h.fault = (int)st.fault_code;
      h.cmd_age_ms = st.cmd_age_ms;
      const auto cs = g_sup->cmd_stats();
      h.tick_gap_max_ms = cs.tick_gap_max_ms;
      h.cmd_received = cs.received;
      h.cmd_streams = cs.streams;
      h.gap_max_ms = cs.gap_max_ms;
      h.gap_recent_ms = cs.gap_recent_ms;
      h.gaps_half = cs.gaps_half;
      h.gaps_watchdog = cs.gaps_watchdog;
      h.age_max_armed_ms = cs.age_max_armed_ms;
      h.seq_lost = cs.seq_lost;
      h.seq_reorder = cs.seq_reorder;
      h.watchdog_trips = cs.watchdog_trips;
      h.soft_timeouts = cs.soft_timeouts;
      h.soft_recoveries = cs.soft_recoveries;
      h.hard_faults = cs.hard_faults;
      h.soft_max_ms = cs.soft_max_ms;
      h.soft_now = g_sup->soft_timeout();
      const auto sc = g_sup->stall_counts();
      h.stuck_clr = sc.auto_clears;
      h.stuck_latch = sc.latched;
    }
    {
      const auto ev = s_stuck_ev.read();
      h.stuck_n = ev.counts.stuck;
      h.stuck_brk = ev.counts.brk;
      h.stuck_trip = ev.counts.trip;
    }
    h.watchdog_ms = motor::kWatchdogMs;
    h.rec_on = g_rec.on();
    h.rec_seq = g_rec.seq();
    h.rec_since_power_on = g_rec.summary().since_power_on;
    h.rec_incomplete = g_rec.summary().incomplete;
    h.rec_last_incomplete_seq = g_rec.summary().last_incomplete_seq;
    h.rec_last_incomplete = g_rec.summary().incomplete
                                ? bootrec::stage_name(g_rec.summary().last_incomplete_stage)
                                : "none";
    h.csv_quiet = g_stream_quiet.load(std::memory_order_relaxed);
    h.uart_waits = demo::DemoLink::uart_waits();
    h.uart_dropped = demo::DemoLink::uart_dropped();
    if (g_eth_link) {
      h.log_dropped = g_eth_link->log_dropped();
      h.log_peak = g_eth_link->log_peak();
    }
    const auto tot = g_sampler.totals();
    const auto ss = g_sampler.stats();
    h.sampler_enabled = g_sampler.is_enabled();
    h.samples = tot.samples;
    h.late = tot.late;
    h.isr_max_us = (uint32_t)ss.max_us;
    h.foc_runs = g_foc.task_runs.load(std::memory_order_relaxed);
    h.foc_notifications = g_foc.notifications.load(std::memory_order_relaxed);
    h.foc_compute_max_us = g_foc.compute_cyc_max.load(std::memory_order_relaxed) / 240u;
    h.foc_period_max_us = g_foc.period_cyc_max.load(std::memory_order_relaxed) / 240u;
    return health::health_json(h);
  }
  // "boots", "boots1" .. : one page of the flight recorder, newest first.
  if (what.size() <= 6 && what.substr(0, 5) == "boots") {
    unsigned page = 0;
    if (what.size() == 6) {
      if (what[5] < '0' || what[5] > '9')
        return {};
      page = (unsigned)(what[5] - '0');
    }
    return bootrec::boots_json(g_rec, health_identity(), page, rec_may_read());
  }
  if (what == "stuck") {
    stuck::Report r;
    r.id = health_identity();
    r.params = kStuck;
    r.clear = {motor::kStallAutoClearMs, motor::kStallLatchCount, motor::kStallLatchWindowMs};
    r.stall_window_s = (float)motor::kStallTicks / 20000.0f;
    r.boot = g_stuck_boot.load();
    r.stuck_now = g_stuck_now.load(std::memory_order_relaxed);
    r.ev = s_stuck_ev.read();
    if (g_sup)
      r.sup = g_sup->stall_counts();
    return stuck::stuck_json(r);
  }
  if (what == "restart") {
    selfrst::Report r;
    r.id = health_identity();
    lastline::fill(r);
    return selfrst::restart_json(r);
  }
  if (what == "net") {
    health::Net n;
    n.id = health_identity();
    if (g_link) {
      g_link->fill(n);
      if (const auto *mon = g_link->monitor())
        mon->fill(n);
    }
    return health::net_json(n);
  }
  if (what == "stacks") {
    // A mark only ever falls, so an old figure is as good as a new one. With
    // the bridge driven nothing is looked up: the reply is the last reading
    // and its age. The handle lives from the lookup to the scan below it
    // (uxTaskGetStackHighWaterMark scans the unused bytes with nothing
    // locked) and no longer.
    const int64_t now = esp_timer_get_time();
    if (g_coasting.load(std::memory_order_relaxed) &&
        (g_stacks_read_us == 0 || now - g_stacks_read_us >= kStackReadEveryUs)) {
      for (size_t i = 0; i < std::size(kStackTasks); i++) {
        const TaskHandle_t t = xTaskGetHandle(kStackTasks[i]);
        g_stack_marks[i].unused = t ? (int32_t)uxTaskGetStackHighWaterMark(t) : -1;
      }
      g_stacks_read_us = now ? now : 1;
    }
    health::StackList list;
    for (size_t i = 0; i < std::size(kStackTasks); i++)
      list.add(kStackTasks[i], g_stack_marks[i].unused);
    if (g_link)
      for (size_t i = 0; i < atoslink::kRtpsTaskCount; i++)
        list.add(atoslink::kRtpsTasks[i],
                 g_link->occupancy().stack_unused[i].load(std::memory_order_relaxed));
    const int32_t age_s =
        g_stacks_read_us ? (int32_t)((now - g_stacks_read_us) / 1000000) : (int32_t)-1;
    return health::stacks_json(health_identity(), list.items, list.count, age_s);
  }
  return {};
}

void drv_check(const std::shared_ptr<espp::PaceRacerBoard::GateDriver> &gd, const char *where) {
  std::error_code ec;
  auto fs = gd->fault_status(ec);
  auto vgs = gd->vgs_status(ec);
  if (g_drv_check_n < g_drv_checks.size())
    g_drv_checks[g_drv_check_n++] = {where, fs.raw, vgs.raw, !ec};
  if (ec) {
    fmt::print("#drvchk {:<16} SPI read failed: {}\n", where, ec.message());
    return;
  }
  fmt::print("#drvchk {:<16} fault1=0x{:04x} vgs2=0x{:04x}{}\n", where, fs.raw, vgs.raw,
             (fs.raw || vgs.raw) ? "  <-- FAULT APPEARED HERE" : "");
}

// Fault-reset pulse on the DRV8353 ENABLE pin. The datasheet's reset window is
// a low pulse of tens of microseconds: long enough to drop the latches, short
// enough not to enter sleep. 50 us sits in that window.
//
// Deliberately NOT BldcDriver::disable()/enable(): those stop and restart the
// MCPWM timer, and the current sampler runs off that timer's ISR, so the
// control loop would go dark and trip its own overrun guard. Driving the pin
// leaves PWM running; the gates go Hi-Z for the pulse, which is what we want.
void drv_reset_pulse() {
  // GPIO_NUM_47 = BSP MOTOR_ENABLE_PIN (protected there, so spelled out, as the
  // 'enc p' handler does for the encoder MISO pin).
  gpio_set_level(GPIO_NUM_47, 0);
  esp_rom_delay_us(50);
  gpio_set_level(GPIO_NUM_47, 1);
  // Datasheet wake time from a reset pulse is ~1 ms; give it margin before SPI.
  std::this_thread::sleep_for(5ms);
}

} // namespace

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "sensorless", .level = espp::Logger::Verbosity::INFO});
  logger.info("Bootup — stage 1: synchronized sampler + FOC task (Clarke only, no rotation)");
  g_main_task = xTaskGetCurrentTaskHandle();
  // What ended the last boot, before anything overwrites RTC memory; and the
  // RTC watchdog, armed since the bootloader, re-armed for boot (D57).
  lastline::begin();
  note_boot();
  // Stuck-wheel evidence (D58): kept across resets, not across a power-on.
  s_stuck_ev.begin(esp_reset_reason() == ESP_RST_POWERON);
  g_stuck_boot.store(s_boot_count.boots);
  // Flight recorder first, before anything that can hang (boot_record.hpp).
  rec_begin(logger);
  g_stream_quiet.store(motor::kQuietConsole);

  using Bsp = espp::PaceRacerBoard;
  auto &bsp = Bsp::get();
  bsp.set_log_level(espp::Logger::Verbosity::WARN);
  // The BSP constructor starts LED breathing (a 30 ms timer + two 5 kHz LEDC
  // outputs); kill it — this app measures microsecond-scale analog events.
  bsp.stop_breathing();

  rec_stage(bootrec::MOTOR, true);
  // LM75 board temperatures for the high-power runs: streamed at 2 Hz and
  // backing the 'tl' thermal guard. Missing sensors degrade to NaN columns.
  {
    std::error_code tec;
    if (!bsp.init_temperature_sensors(tec))
      logger.warn("Temperature sensors unavailable ({}) — temps stream as NaN, 'tl' guard idle",
                  tec.message());
  }

  // Skip BldcMotor sensor alignment — it DRIVES THE MOTOR at boot.
  auto motor_cfg = bsp.default_motor_config;
  motor_cfg.zero_electric_offset = 1e-6f;
  motor_cfg.sensor_direction = espp::detail::SensorDirection::CLOCKWISE;
  if (!bsp.init_motor(motor_cfg,
                      // intr_priority 2: the sampler ISR must outrank SPI (W5500,
                      // DRV8353, encoder), I2C and USB, or ~5 % of samples land
                      // late (BSP DriverConfig docs, PR #9; 4.7 % -> 0.0 % on the
                      // drone bench, PR #20). A late conversion at high duty lands
                      // outside the low-side shunt window and reads ~0 A. 3
                      // starved the console while driving.
                      {.power_supply_voltage = kBusVoltage, .limit_voltage = kBusVoltage,
                       .intr_priority = 2})) {
    logger.error("BSP motor init failed");
    rec_failed();
    return;
  }
  auto driver = bsp.motor_driver();
  g_driver = driver;
  g_encoder = bsp.encoder();

  // What the gate driver looked like before we wrote anything: separates a
  // fault inherited from power-on from one our own config writes provoke.
  drv_check(bsp.gate_driver(), "virgin pre-cfg");

  rec_stage(bootrec::DRV, true);
  // Hardware protection + known-good driver state. An ESP32 reboot does NOT
  // power-cycle the DRV8353, so this also clears whatever was latched before.
  {
    using GD = Bsp::GateDriver;
    GD::OcpControl ocp{};
    GD::CsaControl csa{};
    GD::DriverControl dcv{};
    auto gd = bsp.gate_driver();
    if (!configure_drv(gd, ocp, csa, dcv, /*trace=*/true)) {
      // Do NOT return into a silent console: a one-shot error is lost in the
      // USB re-enumeration gap after reset, and "board totally mute" cost two
      // long debug detours (2026-07-30). Keep shouting; retry so flipping VM
      // on recovers without another reset.
      while (true) {
        fmt::print("! DRV8353 config failed (ocp=0x{:04x} csa=0x{:04x} drv=0x{:04x}) — is VM "
                   "on? Retrying in 2 s\n",
                   ocp.raw, csa.raw, dcv.raw);
        std::this_thread::sleep_for(2s);
        lastline::boot_beat(); // waiting for motor power is not a hang
        if (configure_drv(gd, ocp, csa, dcv)) {
          fmt::print("#DRV8353 recovered — continuing boot\n");
          break;
        }
      }
    }
    logger.info("DRV8353 armed: CSA GAIN_20, VDS {:.2f} V (level {}), SEN 0.25 V, latched",
                motor::kBootVdsLevel >= 5 ? 0.20f + 0.10f * (float)(motor::kBootVdsLevel - 5)
                                          : 0.06f + 0.01f * (float)motor::kBootVdsLevel,
                motor::kBootVdsLevel);
    drv_check(gd, "after config");
  }

  rec_stage(bootrec::ZERO_CAL, true);
  if (!g_sampler.init({.bsp = &bsp,
                       .driver = driver,
                       .phase_channels = kPhaseChannels,
                       .mv_to_a = kMvToA,
                       .trip_amps = kTripAmps,
                       .trip_rule = {.samples = motor::kTripSamples,
                                     .leaky = motor::kTripLeaky,
                                     .fast_conversions = motor::kTripFastConversions},
                       .scope_pin = kScopePin},
                      logger)) {
    rec_failed();
    return;
  }

  // Control task before the sampler is notified — it must exist to be notified.
  // CPU1 keeps the 20 kHz control cadence off the console/stream tasks on CPU0.
  // Abort on failure: enabling the sampler and bridge with no task consuming
  // samples would leave drive commands running open-loop.
  if (xTaskCreatePinnedToCore(foc_task_fn, "foc", 4096, nullptr, 20, &g_foc_task, 1) != pdPASS) {
    logger.error("Failed to create the FOC control task — not running");
    rec_failed();
    return;
  }
  g_sampler.set_notify_task(g_foc_task);

  driver->enable();
  drv_check(bsp.gate_driver(), "after enable");
  set_duties(kCenterDuty, kCenterDuty, kCenterDuty);
  drv_check(bsp.gate_driver(), "after pwm center");

  if (!g_sampler.zero_calibrate(logger)) {
    logger.error("Zero-current reading is noisy or railed — sensing broken, not running");
    rec_failed();
    return;
  }
  drv_check(bsp.gate_driver(), "after zero cal");
  set_duties(kCenterDuty, kCenterDuty, kCenterDuty);

  if (!g_sampler.set_edge(true /*TEP*/, logger)) {
    rec_failed();
    return;
  }
  drv_check(bsp.gate_driver(), "after set_edge");
  set_duties(kCenterDuty, kCenterDuty, kCenterDuty);
  // Enabling the sampler starts the FOC task's control loop. With Id*=Iq*=0 the
  // loop commands 0 V -> centered duties -> no current, so this is safe.
  g_sampler.enable();
  drv_check(bsp.gate_driver(), "after sampler on");
  std::this_thread::sleep_for(200ms);
  drv_check(bsp.gate_driver(), "sampler +200ms");

  // Measure phases A and B, reconstruct C (its sense is noisy under rotation).
  g_sampler.set_phases(0, 1);

  // Hall sensor: ground-truth angle for validating the observer. Never used in
  // the control path — it exists here only to log theta_hall alongside theta_est.
  // Halls: POLLED in the FOC task, never interrupts — a floating/oscillating
  // hall line as an any-edge interrupt source wedged CPU0 on first wire-up
  // (2026-07-30) and killed the console before the banner. See hall_drive.hpp.
  rec_stage(bootrec::HALLS, false);
  g_hall_poller.init(kHallA, kHallB, kHallC);
  g_hall_drive.init(kRpmToOmegaE);
  g_hall_ready.store(true); // publish AFTER init — the FOC task gates on this
  drv_check(bsp.gate_driver(), "after halls");

  // ---- ATOS: provisioning, supervisor, link -----------------------------------
  //
  // NVS first: the encoder offset and hall table come back so the board boots
  // driveable; the axis id decides whether the link joins any topic at all.
  rec_stage(bootrec::CONFIG, false);
  axiscfg::load(g_axis, logger);
  if (g_axis.enc_calibrated()) {
    g_enc_ofs.store(g_axis.enc_ofs_rad);
    g_enc_cal.store(true);
  }
  if (g_axis.hall_calibrated()) {
    g_hall_drive.set_centers_deg(g_axis.hall_deg.data());
  }
  g_fb_hall.store(g_axis.feedback == axiscfg::Feedback::HALL);
  apply_feedback_gains();
  // A tune saved over ATOS (MotorTuning.persist) or 'tune save' overrides the
  // per-source defaults, and 'hv' must not put them back.
  if (g_axis.tuning_saved()) {
    g_spd_kp.store(std::clamp(g_axis.spd_kp, motor::kTuneKpMinRpm, motor::kTuneKpMaxRpm));
    g_spd_ki.store(std::clamp(g_axis.spd_ki, motor::kTuneKiMinRpm, motor::kTuneKiMaxRpm));
    g_spd_gains_custom.store(true);
  }
  // Hall tracking bandwidth: a saved tune's, else the profile's (hub20 2 Hz, D44).
  g_hall_drive.set_pll_hz(std::isnan(g_axis.pll_hz) ? motor::kHallPllHz : g_axis.pll_hz);
  logger.info("axis: {} | feedback {} ({}) | enc ofs {} | hall table {} | motor {} | tune {}",
              axiscfg::axis_name(g_axis.axis_id), axiscfg::feedback_name(g_axis.feedback),
              g_axis.feedback_calibrated() ? "calibrated" : "NOT CALIBRATED, cannot arm",
              g_axis.enc_calibrated() ? "restored" : "UNKNOWN ('ecal')",
              g_axis.hall_calibrated() ? "restored" : "UNKNOWN ('hcal')", motor::kName,
              g_axis.tuning_saved() ? "restored from NVS" : "compiled defaults");

  // The hooks are the only way the supervisor reaches the FOC atomics. Each is
  // idempotent: the supervisor re-applies the active one every 10 ms tick, so a
  // hook is a "make it so", not an event. All run on the supervisor task, which
  // may use SPI (the coast write) like the stream task does.
  supervisor::Hooks hooks;
  hooks.coast = [&bsp]() {
    g_id_target.store(0);
    g_iq_target.store(0);
    g_hall_iq.store(0);
    g_mode.store(HOLD);
    if (!g_coasting.load()) {
      std::error_code cec;
      bsp.gate_driver()->set_coast(true, cec);
      if (cec) {
        g_request_coast.store(true); // the stream task retries until it lands
      } else {
        g_coasting.store(true);
        g_reset_pi.store(true);
      }
    }
  };
  hooks.uncoast = [&bsp]() {
    if (g_coasting.exchange(false)) {
      std::error_code cec;
      bsp.gate_driver()->set_coast(false, cec);
      if (cec) {
        g_coasting.store(true); // still Hi-Z; the next tick tries again
        fmt::print("! uncoast SPI write failed: {}\n", cec.message());
      }
      g_reset_pi.store(true);
    }
  };
  hooks.max_amps = []() { return g_max_target.load(); };
  hooks.torque = [](float iq, float cap, float max_rpm) {
    g_hall_amps.store(std::clamp(cap, 0.0f, g_max_target.load()));
    g_hall_vmax.store(std::clamp(max_rpm, 0.0f, motor::kMaxRpm));
    g_hall_iq.store(iq);
    g_hall_sub.store(HALL_TORQUE);
    g_theta_src.store(g_fb_hall.load() ? 0 : 1);
    g_mode.store(HALL);
  };
  hooks.velocity = [](float rpm, float ramp, float cap, float max_rpm) {
    g_hall_amps.store(std::clamp(cap, 0.0f, g_max_target.load()));
    g_hall_vmax.store(std::clamp(max_rpm, 0.0f, motor::kMaxRpm));
    g_hall_rpm.store(std::clamp(rpm, -motor::kMaxRpm, motor::kMaxRpm));
    g_hall_ramp.store(ramp);
    g_hall_sub.store(HALL_SPEED);
    g_theta_src.store(g_fb_hall.load() ? 0 : 1);
    g_mode.store(HALL);
  };
  hooks.position = [](float deg, float maxrpm, float cap, bool fresh) {
    g_pos_target.store(deg);
    g_pos_maxrpm.store(std::clamp(maxrpm, 1.0f, motor::kMaxRpm));
    g_hall_vmax.store(std::clamp(maxrpm, 0.0f, motor::kMaxRpm));
    g_hall_amps.store(std::clamp(cap, 0.0f, g_max_target.load()));
    if (fresh)
      g_pos_kick.store(true);
    g_hall_sub.store(HALL_POS);
    g_theta_src.store(g_fb_hall.load() ? 0 : 1);
    g_mode.store(HALL);
  };
  hooks.idle = []() {
    g_id_target.store(0);
    g_iq_target.store(0);
    g_hall_iq.store(0);
    g_hall_rpm.store(0);
    if (g_mode.load() == HALL)
      g_mode.store(HOLD);
  };
  // Mode changes must NOT reset the current-loop PI while the bridge is live
  // (SENSORLESS_FOC.md s9: a reset at speed is a bemf transient). The speed
  // loop enters bumplessly on its own (HALL_TORQUE tracks h_set/h_integ); the
  // position loop only needs its derivative re-seeded.
  hooks.reset_controllers = []() { g_pos_kick.store(true); };
  hooks.measure = []() {
    supervisor::Measured m;
    const auto sn = g_foc.read();
    m.position_rad = shaft_position_rad();
    m.velocity_rad_s = shaft_rpm() * motor::kRpmToRadS;
    m.iq = sn.iq;
    m.id = sn.id;
    m.vd = sn.vd;
    m.vq = sn.vq;
    m.temps = g_temps;
    m.drv_status = g_drv_status.load();
    m.coasting = g_coasting.load();
    m.sampler_enabled = g_sampler.is_enabled();
    m.fb_calibrated = g_fb_hall.load() ? g_hall_drive.calibrated() : (g_encoder && g_enc_cal.load());
    m.soft_trip = g_ev_soft_trip.exchange(false);
    m.thermal = g_ev_thermal.exchange(false);
    m.overrun = g_ev_overrun.exchange(false);
    m.drv_fault = g_ev_drv_fault.exchange(false);
    m.hall_fault = g_ev_hall_fault.exchange(false);
    m.stall = g_ev_stall.exchange(false);
    m.speed_kp_rpm = g_spd_kp.load();
    m.speed_ki_rpm = g_spd_ki.load();
    m.pll_hz = g_hall_drive.pll_hz();
    return m;
  };
  // Outer-loop tune from the wire, already clamped by the supervisor. Live: the
  // integrator keeps its state, only the slope changes (ki = 0 zeroes it, in the loop). Marked custom so 'hv'
  // does not revert it; the flash write, if asked for, happens on the stream task.
  hooks.tuning = [](float kp_rpm, float ki_rpm, float pll_hz, bool persist) {
    g_spd_gains_custom.store(true);
    g_spd_kp.store(kp_rpm);
    g_spd_ki.store(ki_rpm);
    g_hall_drive.set_pll_hz(pll_hz);
    if (persist)
      g_tune_save_pending.store(true);
  };
  g_sup = std::make_unique<supervisor::Supervisor>(std::move(hooks), g_axis.axis_id);
  if (!g_axis.assigned())
    g_sup->raise(rammp::FaultCode::UNASSIGNED_AXIS);

  // 100 Hz supervisor tick. Priority 6 on CPU0: above the stream/console
  // (default 0..5), well below the FOC task (20, CPU1). Absolute deadline so a
  // slow SPI coast write does not stretch the watchdog resolution.
  //
  // On the task watchdog (D57): espp::Task feeds it after every loop, so a
  // supervisor stuck for 10 s (CONFIG_ESP_TASK_WDT_TIMEOUT_S; worst tick gap
  // measured 1.7 s, at boot) panics: the gate driver goes off in the panic
  // handler, a core dump is written, the chip restarts. Unconditional: with
  // the supervisor stuck nothing applies commands or the command watchdog, so
  // the bridge would keep its last target. After each tick it also decides
  // whether a chip restart is allowed (linkwatch::restart_allowed) and feeds
  // the RTC watchdog and netwd's task-watchdog entry by that (last_line.hpp).
  auto sup_task = espp::Task({.callback =
                                  [](std::mutex &m, std::condition_variable &cv) -> bool {
                                    static auto next = std::chrono::steady_clock::now();
                                    g_sup->tick();
                                    {
                                      const auto bs = g_sup->board_state();
                                      const auto st = g_sup->state();
                                      const bool console_drive =
                                          st.mode == rammp::ControlMode::COAST &&
                                          g_mode.load() != HOLD;
                                      lastline::supervisor_tick(
                                          (uint8_t)bs, linkwatch::restart_allowed(bs, console_drive,
                                                                                  st.velocity));
                                    }
                                    next += 10ms;
                                    const auto now = std::chrono::steady_clock::now();
                                    if (next <= now) {
                                      next = now;
                                      return false;
                                    }
                                    std::unique_lock<std::mutex> lk(m);
                                    cv.wait_until(lk, next);
                                    return false;
                                  },
                              .task_config = {.name = "supervisor",
                                              .stack_size_bytes = 6 * 1024,
                                              .priority = 6,
                                              .core_id = 0},
                              .log_level = espp::Logger::Verbosity::WARN});
  sup_task.start();
  lastline::set_supervisor_watched(sup_task.start_watchdog());

  // DHCP ethernet + RTPS. With the axis unassigned the link brings ethernet up
  // and stops there; 'axis <n>' followed by a reboot joins the topics.
  // Ethernet comes up regardless of the axis: once a board is inside a wheel
  // the service stream on tcp :5555 (EthLink, below) is the only way to
  // provision it, and the coexistence measurements showed an idle W5500 costs
  // the control loop nothing.
  g_link = std::make_unique<atoslink::Link>(atoslink::Config{
      .axis = g_axis.axis_id,
      .on_command = [](const rammp::MotorCommand &c) { g_sup->on_command(c); },
      .on_tuning = [](const rammp::MotorTuning &t) { g_sup->on_tuning(t); },
      .state_fn = []() { return g_sup->state(); },
      // Rebuild-on-silence gate (D47): the supervisor's state, and whether a
      // console command is driving a board the supervisor has coasting.
      .drive_fn =
          []() {
            const auto st = g_sup->state();
            return atoslink::Drive{.state = st.state,
                                   .console_drive = st.mode == rammp::ControlMode::COAST &&
                                                    g_mode.load() != HOLD};
          },
      .restart_ok_fn = []() { return lastline::restart_ok(); },
      .hostname = std::string("pace-racer-") + axiscfg::axis_name(g_axis.axis_id),
      .publish_hz = motor::kStateHz,
  });
  rec_stage(bootrec::ETHERNET, true);
  const bool eth_up = g_link->start(bsp, logger);
  if (!eth_up)
    logger.error("atos: link start failed; console only");
  else
    rec_stage(bootrec::LINK, false); // written by the stream task with the lease

  // 10 Hz CSV stream + periodic DRV fault poll, silent while disarmed. Raw
  // angle columns are gone on purpose: at spin speeds the electrical period
  // aliases against the stream rate, so th_* sampled at 10 Hz is noise — derr
  // (est - hall, wrapped) is the only angle-derived number that means anything
  // here, and rpm_est vs rpm_hall carries the observer-tracking story.
  // aerr = wrapped th_est - th_drive (deg): the handoff's convergence signal.
  // ~+90 under light-load I/f, walks to ~0 during 'V' as iq decays, ~0 in 'C'.
  // vd/vq are the current-loop PI outputs (host derives P = 1.5*(vd*id+vq*iq),
  // bus current, |v|/vlim saturation, and the vd/id copper-R proxy from them).
  // t0..t3 are the LM75s, refreshed at 2 Hz, NaN when a read fails.
  // rpm_set is the ramped speed reference while a hall speed loop runs, else 0.
  fmt::print("%t, mode, id, iq, iqref, vd, vq, aerr, rpm_drive, rpm_est, rpm_hall, flux, "
             "t0, t1, t2, t3, rpm_set\n");
  auto stream_fn = [&](std::mutex &m, std::condition_variable &cv) {
    static auto start = std::chrono::steady_clock::now();
    static int tick = 0;
    // File-scope so the RTPS publisher emits the same values as the CSV stream —
    // the two transports must carry an identical sample to be comparable.
    auto &temps = g_temps;
    ++tick;

    // A MotorTuning with persist set: write the live gains here, off the
    // supervisor tick. Rare, and a few ms on this task costs nothing.
    if (g_tune_save_pending.exchange(false)) {
      const float kp = g_spd_kp.load(), ki = g_spd_ki.load(), hz = g_hall_drive.pll_hz();
      if (axiscfg::save_tuning(kp, ki, hz, logger)) {
        g_axis.spd_kp = kp;
        g_axis.spd_ki = ki;
        g_axis.pll_hz = hz;
        fmt::print("#tune saved kp={:.4g} ki={:.4g} A/rpm pll={:.1f} Hz (ATOS persist)\n", kp, ki, hz);
      }
    }

    // Flight recorder checkpoint (boot_record.hpp): RAM every second, flash
    // only when due and DISARMED. This task is the recorder's only writer
    // after boot.
    if (tick % 20 == 0)
      rec_poll();

    // Board temperatures every 5th tick (2 Hz — LM75 conversion is ~100 ms and
    // the I2C traffic, like the DRV fault poll, briefly delays the sampling ISR;
    // late-rejection covers it). The thermal guard fires the same gentle
    // STOPPING path as 'stop' — never a brake — so an unattended soak ends as a
    // clean unload + coast with the stream still telling the story.
    if (tick % 10 == 0 && bsp.temperature_sensors_initialized()) {
      Bsp::TemperatureErrors terrs;
      auto tr = bsp.board_temperatures_c(terrs);
      int hot = -1;
      const float tl = g_temp_limit.load(std::memory_order_relaxed);
      for (size_t i = 0; i < temps.size(); i++) {
        temps[i] = terrs[i] ? NAN : tr[i];
        if (!terrs[i] && tr[i] > tl)
          hot = (int)i;
      }
      const int md = g_mode.load(std::memory_order_relaxed);
      const bool driving =
          g_sampler.is_enabled() &&
          (md == SPIN || md == HALL || g_id_target.load() != 0.0f || g_iq_target.load() != 0.0f);
      if (hot >= 0 && driving) {
        g_id_target.store(0);
        g_iq_target.store(0);
        g_mode.store(STOPPING);
        g_ev_thermal.store(true);
        fmt::print("! thermal guard: T{}={:.1f}C > {:.0f}C limit — unloading to 0 A, then Hi-Z "
                   "coast ('tl' to raise)\n",
                   hot, temps[hot], tl);
      }
    }

    if (g_sampler.take_tripped()) {
      g_ev_soft_trip.store(true);
      auto ti = g_sampler.trip_info();
      auto st = g_sampler.stats();
      // Report only — the FOC task already switched itself to STOPPING
      // (closed-loop unload -> Hi-Z coast). No brake, no disarm, no frame jump.
      // Everything needed to call glitch-vs-real: which limit fired, filtered
      // vs raw at the trip tick, and the filter counters since arm.
      // Which rule fired (D41): the sustained count on the filtered currents,
      // or the fast path on a measured phase's raw conversions.
      const std::string rule =
          ti.fast ? fmt::format(" (fast: ADC railed for {} conversions)",
                                motor::kTripFastConversions)
                  : fmt::format(" ({} {} samples)", motor::kTripSamples,
                                motor::kTripLeaky ? "net" : "consecutive");
      fmt::print(
          "! soft trip >{:.0f}A on {}{}{} — unloading to 0 A, then Hi-Z coast "
          "(any drive command re-engages)\n"
          "!  filtered A={:+.1f} B={:+.1f} C={:+.1f}  raw {}={:+.1f}\n"
          "!  since arm: imp={}/{}/{} rej={}/{}/{} esc={}/{}/{} max|A|={:.0f}/{:.0f}/{:.0f}\n",
          g_sampler.trip_amps(), "ABC"[ti.trip_phase], ti.trip_phase == ti.recon ? " (recon)" : "",
          rule, ti.amps[0], ti.amps[1], ti.amps[2], "ABC"[ti.raw_phase], ti.raw_amps, st.imp[0],
          st.imp[1], st.imp[2], st.rej[0], st.rej[1], st.rej[2], st.esc[0], st.esc[1], st.esc[2],
          st.max_amps[0], st.max_amps[1], st.max_amps[2]);
      g_sampler.dump_summary();
    }
    if (g_sampler.take_overran()) {
      // Persistent lateness/overrun disabled the sampler, which stops the
      // control task — the bridge would otherwise hold its last duties
      // indefinitely. Force a defined state: zero targets, center the duties
      // (no differential voltage), and request Hi-Z coast below.
      g_mode.store(HOLD);
      g_id_target.store(0);
      g_iq_target.store(0);
      g_reset_pi.store(true);
      set_duties(kCenterDuty, kCenterDuty, kCenterDuty);
      g_request_coast.store(true);
      g_ev_overrun.store(true);
      fmt::print("! sampler persistently late / over budget — disabled; duties centered, "
                 "coasting. 'e 1' to re-arm once the cause is fixed\n");
    }
    // Coast handshake: the FOC task can't touch SPI, so it requests Hi-Z here
    // (end of a gentle stop, the observer fail-safe, or the late/overrun path).
    if (g_request_coast.exchange(false)) {
      std::error_code cec;
      bsp.gate_driver()->set_coast(true, cec);
      if (cec) {
        // A transient SPI failure must not consume the safety request: requeue
        // it so the next stream tick (100 ms) retries until the coast lands.
        g_request_coast.store(true);
        fmt::print("! coast SPI write failed: {} — outputs still live, retrying\n", cec.message());
      } else {
        g_coasting.store(true);
        g_mode.store(HOLD);
        g_reset_pi.store(true);
        fmt::print("#coast — outputs Hi-Z (any drive command re-engages)\n");
      }
    }
    if (g_failsafe_msg.exchange(false)) {
      fmt::print("! observer fail-safe: flux left the band — coasting, disarmed\n");
    }
    if (g_ceiling_msg.exchange(false)) {
      fmt::print("! torque ceiling exceeded: speed collapsed with iq pinned at the clamp — "
                 "unloading to 0 A, then Hi-Z coast (back the brake off; raise `run` amps "
                 "before more load)\n");
    }
    if (int hc = g_hcal_result.exchange(0)) {
      if (hc > 0) {
        for (int sc = 0; sc < 6; sc++)
          g_axis.hall_deg[sc] = g_hall_drive.center_deg(sc);
        axiscfg::save_hall(g_axis.hall_deg, logger);
        fmt::print("#hcal OK — sector centers (deg, saved):");
        for (int sc = 0; sc < 6; sc++)
          fmt::print(" {}={:.1f}", sc, g_hall_drive.center_deg(sc));
        fmt::print("  (hall modes unlocked; trim with 'hofs <deg>')\n");
      } else {
        fmt::print("! hcal FAILED — not every sector seen enough (counts:");
        for (int sc = 0; sc < 6; sc++)
          fmt::print(" {}", g_hall_drive.cal_count(sc));
        fmt::print("). Longer/steadier I/f spin, check hall wiring ('hs')\n");
      }
    }
    // DRV fault poll every ~5 s: the SPI transaction briefly stalls the sampling
    // ISR on CPU0 (the sampler's late-rejection handles the resulting late
    // samples, but keeping it infrequent means fewer to reject).
    if (tick % 100 == 0) {
      std::error_code fec;
      auto fs = bsp.gate_driver()->fault_status(fec);
      if (!fec)
        g_drv_status.store(fs.raw);
      if (!fec && fs.raw != 0) {
        g_ev_drv_fault.store(true);
        g_sampler.disable();
        g_mode.store(HOLD);
        g_id_target.store(0);
        g_iq_target.store(0);
        set_duties(kCenterDuty, kCenterDuty, kCenterDuty);
        fmt::print("! DRV8353 fault 0x{:04x} — disarmed (power-cycle VM to clear)\n", fs.raw);
      }
    }

    // Console heartbeat watchdog ('wd <ms>'). Same exit as 'stop'; one-shot,
    // so the operator sees exactly one line and the drive stays down until a
    // fresh command (which also re-arms the timestamp).
    if (const uint32_t wd = g_console_wd_ms.load(std::memory_order_relaxed); wd > 0) {
      const int64_t age_us = esp_timer_get_time() - g_console_last_us.load(std::memory_order_relaxed);
      const int md = g_mode.load(std::memory_order_relaxed);
      const bool live = g_sampler.is_enabled() && md != HOLD && md != STOPPING;
      if (live && age_us > (int64_t)wd * 1000) {
        g_console_wd_ms.store(0);
        g_hall_rpm.store(0);
        g_hall_iq.store(0);
        g_id_target.store(0);
        g_iq_target.store(0);
        g_mode.store(STOPPING);
        fmt::print("! watchdog: no console line for {} ms — unloading, then Hi-Z coast\n",
                   (int)(age_us / 1000));
      }
    }

    // Silent while disarmed — an idle bench prints nothing; trips, faults, and
    // command echoes are the only unsolicited output.
    if (g_sampler.is_enabled()) {
      float seconds =
          std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();

      // Hall rpm from the polled commutation estimator (signed; the sign
      // convention is the drive frame's once hcal has run).
      float rpm_hall = g_hall_drive.rpm_filtered();

      auto sn = g_foc.read();
      // Observer-vs-drive angle, folded to [-180, 180) — the CONVERGE signal.
      float aerr = sn.th_est_deg - sn.th_drive_deg;
      aerr -= 360.0f * floorf(aerr / 360.0f + 0.5f);
      // 'sq 1' silences the CSV firehose. The host quiets the stream around
      // serial open/close: data in flight when the macOS CDC endpoint closes
      // is the prime suspect for the console wedge that only a USB replug
      // clears (2026-08-20 — esptool can't even reach the ROM afterwards).
      const bool speed_loop = g_mode.load(std::memory_order_relaxed) == HALL &&
                              g_hall_sub.load(std::memory_order_relaxed) != HALL_TORQUE;
      const float rpm_set = speed_loop ? g_hall_set_pub.load(std::memory_order_relaxed) : 0.0f;
      if (g_demo_link) {
        const std::array<float, 13> sample{rpm_set, rpm_hall, sn.iq, sn.iqref, sn.id, sn.vd,
                                           sn.vq, temps[0], temps[1], temps[2], temps[3],
                                           static_cast<float>(sn.state),
                                           g_enc_rpm_pub.load(std::memory_order_relaxed)};
        g_demo_link->emit(sample);
      }
      if (!g_stream_quiet.load(std::memory_order_relaxed) && tick % 2 == 0)
        fmt::print("{:.2f}, {}, {:.2f}, {:.2f}, {:.2f}, {:.2f}, {:.2f}, {:.0f}, {:.0f}, {:.0f}, "
                   "{:.0f}, {:.4f}, {:.1f}, {:.1f}, {:.1f}, {:.1f}, {:.1f}\n",
                   seconds, sn.state, sn.id, sn.iq, sn.iqref, sn.vd, sn.vq, aerr, sn.rpm_drive,
                   sn.rpm_est, rpm_hall, sn.flux_mag, temps[0], temps[1], temps[2], temps[3],
                   rpm_set);
    }
    std::unique_lock<std::mutex> lk(m);
    cv.wait_for(lk, 50ms); // 20 Hz: telemetry every tick, CSV every other
    return false;
  };
  // Native USB link. before_ota: flash writes disable the cache, and the
  // sampling ISR is not IRAM-resident (MCPWM_ISR_IRAM_SAFE=n), so the drive
  // must be unloaded and the sampler off before the first DATA frame lands.
  // Shared by the USB and ethernet OTA services.
  std::function<void()> before_ota = [&]() {
    g_console_wd_ms.store(0);
    g_hall_rpm.store(0);
    g_hall_iq.store(0);
    g_id_target.store(0);
    g_iq_target.store(0);
    if (g_sampler.is_enabled() && g_mode.load() != HOLD) {
      g_mode.store(STOPPING); // gentle unload, then the FOC task requests coast
      std::this_thread::sleep_for(400ms);
    }
    g_sampler.disable();
    g_mode.store(HOLD);
    set_duties(kCenterDuty, kCenterDuty, kCenterDuty);
    g_request_coast.store(true);
    // Free the heap the upload needs: the CSV stream feeds the ethernet log
    // tee (16 KB queue), and the RTPS participant holds ~65 KB (Domain + engine
    // tasks). Running out mid-upload aborts in a failed new (PANIC).
    // after_ota_abort brings both back if the session ends without a FINISH.
    g_ota_saved_quiet.store(g_stream_quiet.exchange(true));
    if (g_link)
      g_link->suspend();
    fmt::print("#ota: drive unloaded, sampler off, CSV quiet, RTPS down\n");
  };
  // A session before_ota began ended without a successful FINISH (OtaGuard):
  // CSV back as it was and the participant back on the current lease. The
  // drive stays unloaded (sampler off, coast) until the console re-arms it.
  std::function<void()> after_ota_abort = []() {
    g_stream_quiet.store(g_ota_saved_quiet.load());
    if (g_link)
      g_link->resume();
    fmt::print("#ota: session ended without an update; RTPS and CSV restored\n");
  };
  g_demo_link = std::make_unique<demo::DemoLink>(demo::DemoLink::Config{
      .product = "PACE RACER",
      .serial = "pace-racer-dyno",
      .pid = 0x0d41,
      .channels = {"rpm_set", "rpm_hall", "iq", "iqref", "id", "vd", "vq", "t0", "t1", "t2", "t3",
                   "mode", "rpm_enc"},
      .before_ota = before_ota,
      .after_ota_abort = after_ota_abort,
      // Never self-confirm on uptime alone: a wheel board is reached over
      // ethernet only, so EthLink confirms once the network is really up.
      .self_verify_after_s = 0,
  });
  if (std::error_code usb_ec; !g_demo_link->start(usb_ec))
    logger.error("USB link failed: {}", usb_ec.message());

  // The same service stream over TCP (:5555) plus a UDP "PACE?" responder
  // (:5556): flash, console, reset and rollback for a board whose USB port is
  // inside a wheel. Console lines land in DemoLink's queue, so the loop below
  // serves both transports; stdout is teed to the connected client.
  if (eth_up) {
    g_eth_link = std::make_unique<demo::EthLink>(
        demo::EthLink::Config{
            .product = "PACE RACER",
            .before_ota = before_ota,
            .after_ota_abort = after_ota_abort,
            .on_line = [](std::string_view l) { g_demo_link->push_line(l); },
            .info_json =
                []() {
                  return fmt::format(
                      "\"axis\":{},\"axis_name\":\"{}\",\"fb\":\"{}\",\"hall_cal\":{},"
                      "\"enc_cal\":{},\"motor\":\"{}\",\"api\":{},\"rtps_restarts\":{},"
                      "\"rtps_rebuilds\":{},\"core_dump\":{}{}{}",
                      (int)g_axis.axis_id, axiscfg::axis_name(g_axis.axis_id),
                      axiscfg::feedback_name(g_axis.feedback),
                      g_axis.hall_calibrated() ? "true" : "false",
                      g_axis.enc_calibrated() ? "true" : "false", motor::kName,
                      RAMMP_MOTOR_API_VERSION,
                      g_link ? g_link->counters().restarts.load(std::memory_order_relaxed) : 0u,
                      g_link ? g_link->counters().rebuilds.load(std::memory_order_relaxed) : 0u,
                      g_demo_link->core_dump().has_core_dump() ? "true" : "false",
                      g_link && g_link->monitor() ? "," : "",
                      g_link && g_link->monitor() ? g_link->monitor()->info_json() : std::string{});
                },
            .report_json = health_report,
            .ip_fn = []() { return g_link ? g_link->ip() : std::string{}; },
            .core_dump = &g_demo_link->core_dump(),
        },
        g_demo_link->ota());
    if (g_eth_link->start())
      g_demo_link->set_log_sink([](std::span<const uint8_t> b) { g_eth_link->log_sink(b); });
    else
      logger.error("ethernet service stream failed to start");
  }

  // Capture module (0x30) on the vendor stream: the capture ring, binary and
  // reliable. 'capdump' prints 3000 rows through stdout, and the stdout mirror
  // on the vendor stream is best-effort (drops when the FIFO is full), so a
  // browser reading a 20 kHz R/L trace needs request/reply instead:
  //   0x01 META            -> 0x81 [n u32][every u32][mode u8][want u32][fs_hz f32]
  //   0x02 READ [off u32][count u16] -> 0x82 [off u32][rows: 3 x f32 each]  (count <= 340)
  g_demo_link->worker().register_module(
      0x30,
      [](const espp::stream_frame::Frame &f) {
        if (f.is_reply())
          return;
        std::vector<uint8_t> p;
        auto put_u32 = [&](uint32_t v) {
          for (int i = 0; i < 4; i++)
            p.push_back((v >> (8 * i)) & 0xff);
        };
        auto put_f32 = [&](float v) {
          uint32_t u;
          memcpy(&u, &v, 4);
          put_u32(u);
        };
        if (f.type == 0x01) {
          put_u32((uint32_t)g_cap_n.load());
          put_u32((uint32_t)g_cap_every.load());
          p.push_back((uint8_t)g_cap_mode.load());
          put_u32((uint32_t)g_cap_want.load());
          put_f32(20000.0f);
          g_demo_link->reply(espp::stream_frame::build_frame(true, 0x30, 0x81, p));
        } else if (f.type == 0x02 && f.payload.size() >= 6) {
          uint32_t off = f.payload[0] | (f.payload[1] << 8) | (f.payload[2] << 16) |
                         ((uint32_t)f.payload[3] << 24);
          uint32_t count = f.payload[4] | (f.payload[5] << 8);
          const uint32_t n = (uint32_t)g_cap_n.load();
          if (off > n)
            off = n;
          count = std::min<uint32_t>({count, 340u, n - off});
          put_u32(off);
          for (uint32_t i = 0; i < count; i++)
            for (int c = 0; c < 3; c++)
              put_f32(g_cap_buf[off + i][c]);
          g_demo_link->reply(espp::stream_frame::build_frame(true, 0x30, 0x82, p));
        }
      },
      {.name = "Capture", .app = "", .description = "Binary readout of the 20 kHz capture ring", .protocol = ""});

  auto stream_task = espp::Task({.callback = stream_fn,
                                 .task_config = {.name = "stream", .stack_size_bytes = 8 * 1024},
                                 .log_level = espp::Logger::Verbosity::WARN});
  stream_task.start();
  setvbuf(stdin, nullptr, _IONBF, 0);
  fmt::print(
      "#ready bus={:.1f}V pwm=20kHz. ATOS-DRIVE: MotorCommand in, MotorState out.\n"
      "#  ATOS: axis [<0..3>|clear] | fb [hall|enc] | atos | clr (DRV fault reset) | bootlog\n"
      "#  HALL: hcal (after: ho 9999 45 1 | run 2 30 5) then\n"
      "#        hrun <A> <rpm> [ramp] | sine <A> <rpm_amp> <period_s> | hiq <A>\n"
      "#        hv <rpm> [A] (nudge setpoint, 100 rpm cap) | wd <ms> (console heartbeat, 0 off)\n"
      "#        hofs <deg> | hs | hset <s0..s5 deg> | enc   SPIN: run [<A> <rpm> <ramp_s>] | stop\n"
      "#  ENC:  ecal [<A>] | eofs <deg> | erun <A> <rpm> [ramp] | eiq <A>\n"
      "#        epos <deg> [maxrpm] [A] | pg <kp> [kd] | rl [V] [ms] | cap ... | capdump\n"
      "#  g <kp> <ki> | sg <kp> <ki> | mp/og ... | f | e 1\n"
      "#  limits: lim <target_A> <trip_A> | vl <volts> | isl <A/ms> | tl <degC> | vds <0-4>\n"
      "#gains kp={:.5g} ki={:.5g} | obs R={:.4g} L={:.4g}uH lam={:.5g} fg={:.4g} "
      "pll={:.4g}/{:.4g}\n"
      "#lim target={:.1f}A trip={:.1f}A | vlim {:.1f} V | iq slew {:.1f} A/ms | tlimit {:.0f} C\n",
      kBusVoltage, g_kp.load(), g_ki.load(), g_obs_r.load(), g_obs_l.load() * 1e6f,
      g_obs_lambda.load(), g_obs_flux_gain.load(), g_obs_pll_kp.load(), g_obs_pll_ki.load(),
      g_max_target.load(), g_sampler.trip_amps(), g_vlim.load(), g_iq_slew.load(),
      g_temp_limit.load());

  // Boot is over and its log is out. From here on a sealed wheel does not make
  // any task wait for a UART nobody reads (R7); 'uq 0' brings the wait back.
  demo::DemoLink::uart_wait(!motor::kQuietConsole);
  // The RTC watchdog is the supervisor task's to feed from here (D57).
  lastline::boot_done();

  // USB-Serial-JTAG stdin is non-blocking: getchar() returns EOF when idle.
  char line[128];
  size_t len = 0;
  while (true) {
    int ch = g_demo_link ? g_demo_link->getc() : -1; // CDC terminal or a WebUSB console frame
    if (ch < 0)
      ch = getchar(); // UART0 console (idf.py monitor)
    if (ch < 0) {
      if (g_demo_link)
        g_demo_link->poll_ota();
      std::this_thread::sleep_for(50ms);
      continue;
    }
    if (ch != '\n' && ch != '\r') {
      if (len < sizeof(line) - 1)
        line[len++] = (char)ch;
      continue;
    }
    if (len == 0)
      continue;
    line[len] = '\0';
    len = 0;
    g_console_last_us.store(esp_timer_get_time(), std::memory_order_relaxed);

    // Any drive command must first release a hardware Hi-Z coast.
    auto uncoast = [&]() {
      if (g_coasting.exchange(false)) {
        std::error_code cec;
        bsp.gate_driver()->set_coast(false, cec);
        if (cec)
          fmt::print("! uncoast SPI write failed: {}\n", cec.message());
        g_reset_pi.store(true);
      }
    };

    float a = 0, b = 0;
    int x = 0, y = 0;

    // One master at a time: while MotorCommands are arriving, the console may
    // look, provision and stop, but not drive. 'stop' and 'f' stay allowed.
    {
      static constexpr const char *kDrives[] = {"run",  "hrun", "sine", "hiq", "erun", "eiq",
                                                "epos", "rl",   "ecal", "id ", "iq ",  "th ",
                                                "hv"};
      bool drives = false;
      for (const char *d : kDrives)
        if (strncmp(line, d, strlen(d)) == 0)
          drives = true;
      if (drives && g_sup && g_sup->stream_live()) {
        fmt::print("! refused: a MotorCommand stream is live (age {} ms); stop the MIB first\n",
                   g_sup->state().cmd_age_ms);
        continue;
      }
    }

    if (strncmp(line, "axis", 4) == 0) {
      // axis            show provisioning
      // axis <0..3>     set this board's wheel (takes effect at the next boot)
      // axis clear      factory: unassigned, no calibration
      if (sscanf(line, "axis %d", &x) == 1) {
        if (!axiscfg::valid_axis((uint8_t)x)) {
          fmt::print("! axis: 0..{} only (", (int)rammp::kAxisCount - 1);
          for (const auto &ax : rammp::kAxes)
            fmt::print(" {}={}", (int)ax.id, ax.segment);
          fmt::print(" )\n");
        } else if (axiscfg::save_axis((rammp::AxisId)x, logger)) {
          fmt::print("#axis {} = {} saved; reboot to join its topics\n", x,
                     rammp::axis((rammp::AxisId)x).segment);
        }
      } else if (strcmp(line, "axis clear") == 0) {
        if (axiscfg::clear(logger))
          fmt::print("#axis cleared: unassigned, calibration forgotten; reboot\n");
      } else {
        fmt::print("#axis {} ({}) | fb {}{} | enc ofs {} | hall table {} | motor {} | api v{} fw "
                   "0x{:08x}\n",
                   (int)g_axis.axis_id, axiscfg::axis_name(g_axis.axis_id),
                   axiscfg::feedback_name(g_axis.feedback),
                   g_axis.feedback_calibrated() ? "" : " (NOT CALIBRATED)",
                   g_axis.enc_calibrated() ? "saved" : "NONE",
                   g_axis.hall_calibrated() ? "saved" : "NONE", motor::kName,
                   RAMMP_MOTOR_API_VERSION, motor::kFwVersion);
      }
    } else if (strncmp(line, "fb", 2) == 0 && (line[2] == ' ' || line[2] == 0)) {
      // fb hall|enc — which sensor the ATOS drive commutates and measures on.
      // Takes effect immediately for the next command and is saved for boot.
      // Arming needs the chosen source calibrated: hcal for halls, ecal for enc.
      axiscfg::Feedback fb = g_axis.feedback;
      if (strcmp(line, "fb hall") == 0)
        fb = axiscfg::Feedback::HALL;
      else if (strcmp(line, "fb enc") == 0)
        fb = axiscfg::Feedback::ENCODER;
      else if (line[2] != 0) {
        fmt::print("! fb hall | fb enc\n");
        continue;
      }
      if (line[2] != 0 && axiscfg::save_feedback(fb, logger))
        g_axis.feedback = fb;
      g_fb_hall.store(g_axis.feedback == axiscfg::Feedback::HALL);
      apply_feedback_gains();
      fmt::print("#fb {} ({}) | pos {:.3f} rad rpm {:.1f} | speed gains kp={} ki={} | hall pll {:.1f} Hz\n",
                 axiscfg::feedback_name(g_axis.feedback),
                 g_axis.feedback_calibrated() ? "calibrated" : "NOT CALIBRATED, cannot arm",
                 shaft_position_rad(), shaft_rpm(), g_spd_kp.load(), g_spd_ki.load(),
                 g_hall_drive.pll_hz());
    } else if (sscanf(line, "hpll %f", &a) == 1) {
      // hpll <hz> — hall speed tracking-loop bandwidth (see HallDrive).
      g_hall_drive.set_pll_hz(a);
      fmt::print("#hall pll {:.1f} Hz\n", g_hall_drive.pll_hz());
    } else if (strncmp(line, "tune", 4) == 0 && (line[4] == ' ' || line[4] == 0)) {
      // tune            the outer-loop tune in force, in both unit systems, and what NVS holds
      // tune save       keep the live values across reboots (what MotorTuning.persist does)
      // tune clear      back to the compiled per-source defaults at the next boot
      const float kp = g_spd_kp.load(), ki = g_spd_ki.load(), hz = g_hall_drive.pll_hz();
      if (strcmp(line, "tune save") == 0) {
        if (axiscfg::save_tuning(kp, ki, hz, logger)) {
          g_axis.spd_kp = kp;
          g_axis.spd_ki = ki;
          g_axis.pll_hz = hz;
        }
      } else if (strcmp(line, "tune clear") == 0) {
        if (axiscfg::clear_tuning(logger)) {
          g_axis.spd_kp = g_axis.spd_ki = g_axis.pll_hz = NAN;
        }
      } else if (line[4] != 0) {
        fmt::print("! tune | tune save | tune clear  (live values: sg <kp> <ki>, hpll <hz>)\n");
        continue;
      }
      const auto st = g_sup->state();
      fmt::print("#tune live kp={:.4g} ki={:.4g} A/rpm pll={:.1f} Hz | wire kp={:.4g} A/(rad/s) "
                 "ki={:.4g} A/rad ack={} | nvs {}{}\n",
                 kp, ki, hz, st.speed_kp, st.speed_ki, st.tuning_ack,
                 g_axis.tuning_saved() ? fmt::format("kp={:.4g} ki={:.4g}", g_axis.spd_kp, g_axis.spd_ki)
                                       : std::string("none"),
                 std::isnan(g_axis.pll_hz) ? "" : fmt::format(" pll={:.1f}", g_axis.pll_hz));
    } else if (strcmp(line, "atos") == 0) {
      // Link and state-machine status in one line.
      const auto stack_unused = [](const char *task) {
        TaskHandle_t t = xTaskGetHandle(task);
        return t ? (int)uxTaskGetStackHighWaterMark(t) : -1;
      };
      const auto st = g_sup->state();
      const auto &c = g_link->counters();
      fmt::print("#atos link={} ip={} rx={} tx={}/{} overrun={} matched cmd={} state={} "
                 "restarts={} rebuilds={} | "
                 "state={} mode={} fault={} cmd_age={}ms seq={} ack={} | pos={:.3f} rad vel={:.3f} "
                 "rad/s tq={:.2f} Nm lim tq={:.1f} vel={:.1f} acc={:.1f} | tune rx={} ack={} "
                 "kp={:.3g} ki={:.3g} pll={:.1f} | heap free={} min={} largest={} | "
                 "stack unused rtps_protocol={} rtps_reactor={} rtps_worker_0={} "
                 "rtps_worker_1={} rtps_job_retry={} netwd={} | {}\n",
                 g_link->up() ? "up" : "down", g_link->ip(), c.rx.load(), c.tx_ok.load(),
                 c.tx_fail.load(), c.overrun.load(), c.cmd_matched.load(), c.state_matched.load(),
                 c.restarts.load(), c.rebuilds.load(), (int)st.state, (int)st.mode,
                 (int)st.fault_code, st.cmd_age_ms, st.last_cmd_seq, st.clear_fault_ack,
                 st.position, st.velocity, st.torque_est, st.torque_limit_eff, st.vel_limit_eff,
                 st.accel_limit_eff, c.rx_tune.load(), st.tuning_ack, st.speed_kp, st.speed_ki,
                 st.hall_pll_hz, heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                 heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                 // Bytes of each task's stack never touched since it started (D49,
                 // D50); -1 while the task does not exist (RTPS tasks: participant
                 // down).
                 stack_unused("rtps_protocol"), stack_unused("rtps_reactor"),
                 stack_unused("rtps_worker_0"), stack_unused("rtps_worker_1"),
                 stack_unused("rtps_job_retry"), stack_unused("netwd"),
                 g_link->monitor() ? g_link->monitor()->status() : std::string("netwd off"));
    } else if (strcmp(line, "bootlog") == 0) {
      // Replay the boot-time DRV fault checks. The first line with a nonzero
      // fault1/vgs2 names the boot step that latched it.
      fmt::print("#bootlog {} checks\n", (int)g_drv_check_n);
      bool named = false;
      for (size_t i = 0; i < g_drv_check_n; i++) {
        const auto &c = g_drv_checks[i];
        const bool bad = c.f1 || c.vgs;
        fmt::print("#  {:<16} fault1=0x{:04x} vgs2=0x{:04x}{}{}\n", c.where, c.f1, c.vgs,
                   c.spi_ok ? "" : " (SPI FAILED)", (bad && !named) ? "  <-- FIRST FAULT" : "");
        if (bad)
          named = true;
      }
      if (!named)
        fmt::print("#  boot was clean — the fault latches after boot\n");
      fmt::print("#  nvs init: {}{}\n", esp_err_to_name(axiscfg::g_init_err),
                 axiscfg::g_wiped ? " -> ERASED (calibration lost)" : "");
      fmt::print("#  main task stack: {} B never used of {} | heap {}\n",
                 (unsigned)uxTaskGetStackHighWaterMark(g_main_task), CONFIG_ESP_MAIN_TASK_STACK_SIZE,
                 heap_caps_check_integrity_all(true) ? "intact" : "CORRUPT");
    } else if (strncmp(line, "sen", 3) == 0) {
      // sen <0|1> — turn the DRV8353 VSENSE overcurrent protection (SEN_OCP)
      // off or on. It trips when the SP pin exceeds the SEN_LVL threshold
      // (0.25 V), which across this board's 1 mOhm shunt is ~250 A, so it can
      // never fire legitimately: a latched SA_OC/SB_OC/SC_OC with the motor
      // stationary is spurious. Turning it off leaves VDS OCP (~17-22 A), the
      // sampler's software trip and the supply current limit all in place.
      int en = 1;
      if (sscanf(line, "sen %d", &en) != 1) {
        fmt::print("! sen <0|1>\n");
      } else {
        std::error_code sec;
        g_sense_ocp.store(en != 0);
        bsp.gate_driver()->set_sense_overcurrent_enabled(en != 0, sec);
        bsp.gate_driver()->clear_faults(sec);
        auto csa2 = bsp.gate_driver()->read_csa_control(sec);
        if (sec)
          fmt::print("! sen: SPI failed: {}\n", sec.message());
        else
          fmt::print("#sen {} (csa=0x{:04x}) — VDS OCP and the software trip still armed\n",
                     csa2.sense_overcurrent_disabled() ? "OFF" : "ON", csa2.raw);
      }
    } else if (strncmp(line, "clr", 3) == 0) {
      // clr — reset the DRV8353's latched faults without a VM power cycle:
      // ENABLE reset pulse, re-apply the config (a pulse that overshoots into
      // sleep resets every register), then report what is still asserted.
      // A fault that comes straight back is live, not a leftover latch.
      using GD = Bsp::GateDriver;
      g_mode.store(HOLD);
      g_id_target.store(0);
      g_iq_target.store(0);
      g_hall_iq.store(0);
      g_reset_pi.store(true);
      set_duties(kCenterDuty, kCenterDuty, kCenterDuty);

      auto gd = bsp.gate_driver();
      GD::OcpControl ocp{};
      GD::CsaControl csa{};
      GD::DriverControl dcv{};
      drv_reset_pulse();
      const bool cfg_ok = configure_drv(gd, ocp, csa, dcv);

      std::error_code fec;
      auto fs = gd->fault_status(fec);
      auto vgs = gd->vgs_status(fec);
      if (fec) {
        fmt::print("! clr: SPI read failed: {}\n", fec.message());
      } else if (fs.raw == 0 && vgs.raw == 0) {
        fmt::print("#clr OK — faults cleared (fault1=0x0000 vgs2=0x0000), config {}\n",
                   cfg_ok ? "verified" : "FAILED");
      } else {
        fmt::print("! clr: fault1=0x{:04x} vgs2=0x{:04x} still asserted after reset pulse "
                   "(config {}) —",
                   fs.raw, vgs.raw, cfg_ok ? "verified" : "FAILED");
        if (fs.gate_driver_fault())
          fmt::print(" GDF");
        if (fs.vds_ocp_fault())
          fmt::print(" VDS_OCP");
        if (fs.undervoltage_lockout())
          fmt::print(" UVLO");
        if (fs.overtemperature_shutdown())
          fmt::print(" OTSD");
        if (fs.any_vds_fault())
          fmt::print(" VDS[{}{}{}{}{}{}]", fs.vds_high_side_a() ? "HA" : "",
                     fs.vds_low_side_a() ? "LA" : "", fs.vds_high_side_b() ? "HB" : "",
                     fs.vds_low_side_b() ? "LB" : "", fs.vds_high_side_c() ? "HC" : "",
                     fs.vds_low_side_c() ? "LC" : "");
        fmt::print(" | vgs:");
        static constexpr const char *kVgsNames[6] = {"LC", "HC", "LB", "HB", "LA", "HA"};
        for (int i = 0; i < 6; i++)
          if (vgs.raw & (1u << i))
            fmt::print(" {}", kVgsNames[i]);
        if (vgs.raw & (1u << 6))
          fmt::print(" GDUV");
        if (vgs.raw & (1u << 7))
          fmt::print(" OTW");
        if (vgs.raw & (1u << 8))
          fmt::print(" SC_OC");
        if (vgs.raw & (1u << 9))
          fmt::print(" SB_OC");
        if (vgs.raw & (1u << 10))
          fmt::print(" SA_OC");
        fmt::print("\n  live fault: do NOT drive. Scope the named gate, or retry with the "
                   "motor disconnected to split board from motor.\n");
      }
    } else if (strncmp(line, "run", 3) == 0) {
      // run [<amps> <rpm> <ramp_s>] — I/f open-loop spin. Defaults are gentle.
      float amps = kSpinAmps, rpm = kSpinRpm, ramp = kSpinRampS;
      sscanf(line, "run %f %f %f", &amps, &rpm, &ramp);
      amps = std::clamp(amps, 0.0f, g_max_target.load());
      if (ramp < 0.1f)
        ramp = 0.1f;
      const float wt = rpm * kRpmToOmegaE;
      g_spin_amps.store(amps);
      g_spin_omega_target.store(wt);
      g_spin_ramp_rate.store(std::fabs(wt) / ramp);           // rate positive; wt carries direction
      g_spin_align_ticks.store((uint32_t)(kAlignMs * 20.0f)); // 50 us ticks
      if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else {
        uncoast();
        g_mode.store(SPIN);
        fmt::print("#run I/f: align {:.0f}ms @ {:.1f}A, then ramp to {:.0f} rpm over {:.1f}s "
                   "(Iq={:.1f}A); handoff to observer above {:.0f} rpm\n",
                   kAlignMs, amps, rpm, ramp, amps, g_ho_engage.load());
      }
    } else if (strncmp(line, "stop", 4) == 0) {
      // Gentle stop: targets to 0 with the PI INTACT in a still-rotating frame
      // (no bemf transient), then the FOC task requests Hi-Z coast ~100 ms in.
      g_id_target.store(0);
      g_iq_target.store(0);
      if (g_sampler.is_enabled() && g_mode.load() != HOLD) {
        g_mode.store(STOPPING);
        fmt::print("#stop — unloading to 0 A, then Hi-Z coast\n");
      } else { // nothing driving: coast immediately
        g_mode.store(HOLD);
        g_request_coast.store(true);
        fmt::print("#stop\n");
      }
    } else if (strncmp(line, "hv", 2) == 0 && (line[2] == ' ' || line[2] == '\0')) {
      // hv <rpm> [<amps>] — nudge the hall speed setpoint. Starts the hall speed
      // loop if it is not already running; otherwise only the target moves, at
      // a fixed ramp, so a stream of small steps from a UI behaves like one
      // smooth command instead of restarting the run each time. Clamped to
      // kHvMaxRpm regardless of the profile.
      float rpm = 0.0f, amps = -1.0f;
      const int n = sscanf(line, "hv %f %f", &rpm, &amps);
      const bool running = g_mode.load() == HALL && g_hall_sub.load() == HALL_SPEED;
      const bool use_enc = g_encoder && g_enc_cal.load(); // erun when possible, hrun otherwise
      if (n < 1) {
        fmt::print("#hv set={:.1f} ref={:.1f} rpm | {} | source {} | ceiling {:.0f} rpm | wd {} ms\n",
                   g_hall_rpm.load(), running ? g_hall_set_pub.load() : 0.0f,
                   running ? "speed loop running" : "not running", use_enc ? "encoder" : "halls",
                   kHvMaxRpm, g_console_wd_ms.load());
      } else if (!use_enc && !g_hall_drive.calibrated()) {
        fmt::print("! hall table uncalibrated — run: ho 9999 45 1 | run 2 30 5 | hcal, "
                   "then retry\n");
      } else if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else {
        rpm = std::clamp(rpm, -kHvMaxRpm, kHvMaxRpm);
        if (amps < 0.0f)
          amps = running ? g_hall_amps.load() : kHvDefaultAmps;
        amps = std::clamp(amps, 0.0f, g_max_target.load());
        g_hall_amps.store(amps);
        g_hall_rpm.store(rpm);
        g_hall_ramp.store(kHvRampRpmS);
        if (!running) {
          // Encoder commutation when the offset is known (erun): the angle stays
          // live between hall edges, which is what makes low speed smooth on the
          // dyno. Speed gains follow the source, as 'fb' would set them.
          if (!g_spd_gains_custom.load()) { // a characterization 'sg' wins over the per-source defaults
            g_spd_kp.store(use_enc ? kSpeedKp : hall_speed_kp());
            g_spd_ki.store(use_enc ? kSpeedKi : hall_speed_ki());
          }
          g_hall_sub.store(HALL_SPEED);
          g_theta_src.store(use_enc ? 1 : 0);
          uncoast();
          g_mode.store(HALL);
        }
        fmt::print("#hv {:.1f} rpm @ {:.0f} rpm/s, torque ceiling {:.1f}A{}\n", rpm, kHvRampRpmS,
                   amps, running ? "" : (use_enc ? " (encoder speed loop started)" : " (hall speed loop started)"));
      }
    } else if (strcmp(line, "mi") == 0) {
      // Motor / build constants in one machine-readable line, for a host that
      // characterizes the motor and wants to compare against what is compiled in.
      fmt::print("#mi name={} pp={} gear={:.2f} kt={:.3f} r={:.4f} l_uh={:.1f} lambda={:.4f} "
                 "vbus={:.1f} kp={:.4f} ki={:.2f} vlim={:.1f} maxrpm={:.0f} maxamps={:.1f} "
                 "spd_kp={:.4f} spd_ki={:.4f} enc_cal={} hall_cal={}\n",
                 motor::kName, kPolePairs, kEncGear, motor::kKt, g_obs_r.load(),
                 g_obs_l.load() * 1e6f, g_obs_lambda.load(), kBusVoltage, g_kp.load(),
                 g_ki.load(), g_vlim.load(), motor::kMaxRpm, g_max_target.load(),
                 g_spd_kp.load(), g_spd_ki.load(), g_enc_cal.load() ? 1 : 0,
                 g_hall_drive.calibrated() ? 1 : 0);
    } else if (strcmp(line, "hb") == 0) {
      // Heartbeat: nothing but the timestamp update above. Silent on purpose,
      // so a UI can keep 'wd' fed without flooding its own console view.
    } else if (sscanf(line, "wd %d", &x) == 1) {
      g_console_wd_ms.store(x < 0 ? 0u : (uint32_t)x);
      g_console_last_us.store(esp_timer_get_time());
      fmt::print("#wd {}\n", x > 0 ? fmt::format("{} ms", x) : std::string("off"));
    } else if (strncmp(line, "hrun", 4) == 0 || strncmp(line, "sine", 4) == 0 ||
               strncmp(line, "hiq", 3) == 0) {
      // Hall-drive modes. All gated on a completed hcal — driving on the
      // uncalibrated default table can command torque in the wrong direction.
      if (!g_hall_drive.calibrated()) {
        fmt::print("! hall table uncalibrated — run: ho 9999 45 1 | run 2 30 5 | hcal, "
                   "then retry\n");
      } else if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else if (strncmp(line, "hrun", 4) == 0) {
        // hrun <amps> <rpm> [<ramp_s>] — hall-FOC speed mode (works loaded, from 0).
        float amps = 3.0f, rpm = 30.0f, ramp = 3.0f;
        sscanf(line, "hrun %f %f %f", &amps, &rpm, &ramp);
        amps = std::clamp(amps, 0.0f, g_max_target.load());
        if (ramp < 0.1f)
          ramp = 0.1f;
        g_hall_amps.store(amps);
        g_hall_rpm.store(std::clamp(rpm, -motor::kMaxRpm, motor::kMaxRpm));
        g_hall_ramp.store(std::fabs(rpm) / ramp);
        g_hall_sub.store(HALL_SPEED);
        g_theta_src.store(0);
        uncoast();
        g_mode.store(HALL);
        fmt::print("#hall speed: {:.0f} rpm over {:.1f}s, torque ceiling {:.1f}A\n", rpm, ramp,
                   amps);
      } else if (strncmp(line, "sine", 4) == 0) {
        // sine <amps> <rpm_amp> <period_s> — speed follows rpm_amp*sin(2pi t/T),
        // through zero and reversal. Crank the brake between periods.
        float amps = 3.0f, ampr = 30.0f, per = 8.0f;
        sscanf(line, "sine %f %f %f", &amps, &ampr, &per);
        amps = std::clamp(amps, 0.0f, g_max_target.load());
        g_hall_amps.store(amps);
        g_sine_amp.store(std::clamp(ampr, 0.0f, 400.0f));
        g_sine_period.store(std::clamp(per, 1.0f, 600.0f));
        g_hall_sub.store(HALL_SINE);
        g_theta_src.store(0);
        uncoast();
        g_mode.store(HALL);
        fmt::print("#hall sine: ±{:.0f} rpm, {:.1f}s period, torque ceiling {:.1f}A\n",
                   g_sine_amp.load(), g_sine_period.load(), amps);
      } else {
        // hiq <amps> — direct hall-frame torque (stall/slow torque testing).
        float amps = 0.0f;
        sscanf(line, "hiq %f", &amps);
        amps = std::clamp(amps, -g_max_target.load(), g_max_target.load());
        g_hall_iq.store(amps);
        g_hall_amps.store(g_max_target.load());
        g_hall_vmax.store(0.0f); // console torque: no governor
        g_hall_sub.store(HALL_TORQUE);
        g_theta_src.store(0);
        uncoast();
        g_mode.store(HALL);
        fmt::print("#hall iq* {:.2f} A (absolute angle — holds torque at stall)\n", amps);
      }
    } else if (strncmp(line, "erun", 4) == 0 || strncmp(line, "eiq", 3) == 0) {
      // Encoder-drive modes: the HALL machinery with theta = 6*enc + ofs.
      // Gated on a known offset — driving on ofs=0 is the hall-table-
      // uncalibrated mistake all over again.
      if (!g_encoder || !g_enc_cal.load()) {
        fmt::print("! encoder offset unknown — run 'ecal <A>' (or 'eofs <deg>' to restore "
                   "a saved one)\n");
      } else if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else if (strncmp(line, "erun", 4) == 0) {
        // erun <amps> <rpm> [<ramp_s>] — encoder-FOC speed mode.
        float amps = 3.0f, rpm = 30.0f, ramp = 3.0f;
        sscanf(line, "erun %f %f %f", &amps, &rpm, &ramp);
        amps = std::clamp(amps, 0.0f, g_max_target.load());
        if (ramp < 0.1f)
          ramp = 0.1f;
        g_hall_amps.store(amps);
        g_hall_rpm.store(std::clamp(rpm, -motor::kMaxRpm, motor::kMaxRpm));
        g_hall_ramp.store(std::fabs(rpm) / ramp);
        g_hall_sub.store(HALL_SPEED);
        g_theta_src.store(1);
        uncoast();
        g_mode.store(HALL);
        fmt::print("#enc speed: {:.0f} rpm over {:.1f}s, torque ceiling {:.1f}A\n", rpm, ramp,
                   amps);
      } else {
        // eiq <amps> — direct encoder-frame torque (stall creep test: the
        // angle tracks the rotor between hall edges, so no 60-deg blind spot).
        float amps = 0.0f;
        sscanf(line, "eiq %f", &amps);
        amps = std::clamp(amps, -g_max_target.load(), g_max_target.load());
        g_hall_iq.store(amps);
        g_hall_amps.store(g_max_target.load());
        g_hall_vmax.store(0.0f); // console torque: no governor
        g_hall_sub.store(HALL_TORQUE);
        g_theta_src.store(1);
        uncoast();
        g_mode.store(HALL);
        fmt::print("#enc iq* {:.2f} A\n", amps);
      }
    } else if (strncmp(line, "epos", 4) == 0) {
      // epos <rotor_deg> [maxrpm] [amps] — encoder position mode. Target is
      // absolute on the rotor accumulator (read the current value from 'enc'
      // acc/2.5). Same gates as erun.
      if (!g_encoder || !g_enc_cal.load()) {
        fmt::print("! encoder offset unknown — run 'ecal <A>' (or 'eofs <deg>')\n");
      } else if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else {
        float deg = 0.0f, maxrpm = 60.0f, amps = 8.0f;
        if (sscanf(line, "epos %f %f %f", &deg, &maxrpm, &amps) < 1) {
          fmt::print("! epos <rotor_deg> [maxrpm] [amps]\n");
        } else {
          g_pos_target.store(deg);
          g_pos_maxrpm.store(std::clamp(maxrpm, 1.0f, 400.0f));
          g_hall_amps.store(std::clamp(amps, 0.0f, g_max_target.load()));
          g_pos_kick.store(true);
          g_hall_sub.store(HALL_POS);
          g_theta_src.store(1);
          uncoast();
          g_mode.store(HALL);
          fmt::print("#enc pos* {:.1f} deg (maxrpm {:.0f}, ceiling {:.1f}A, kp={:.3g} kd={:.3g})\n",
                     deg, g_pos_maxrpm.load(), g_hall_amps.load(), g_pos_kp.load(),
                     g_pos_kd.load());
        }
      }
    } else if (strncmp(line, "pg", 2) == 0 && line[2] == ' ') {
      // pg <kp> [<kd>] — position gains, rpm per deg / rpm per (deg/s)
      float kp = g_pos_kp.load(), kd = g_pos_kd.load();
      if (sscanf(line, "pg %f %f", &kp, &kd) >= 1) {
        g_pos_kp.store(kp);
        g_pos_kd.store(kd);
        fmt::print("#pos gains kp={:.4g} rpm/deg kd={:.4g} rpm/(deg/s)\n", kp, kd);
      }
    } else if (strncmp(line, "rl", 2) == 0 && (line[2] == ' ' || line[2] == '\0')) {
      // rl [<volts>] [<ms>] — R/L identification: open-loop d-axis voltage
      // step at theta 0, currents captured every tick. Run several levels and
      // fit R from the V/I slope (the deadtime error drops out) and L from
      // the exponential rise. 2.5 V max = ~7.7 A peak into 0.32 ohm.
      float v = 1.5f;
      int ms = 15;
      sscanf(line, "rl %f %d", &v, &ms);
      v = std::clamp(v, 0.1f, 2.5f);
      ms = std::clamp(ms, 2, std::min(100, kCapMax / 20)); // 20 rows per ms; the ring bounds it
      if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else {
        uncoast();
        g_cap_mode.store(1);
        g_cap_every.store(1);
        g_cap_n.store(0);
        g_cap_want.store(std::min(ms * 20, (int)kCapMax));
        g_rl_volts.store(v);
        g_rl_left.store(ms * 20);
        g_mode.store(RLV);
        fmt::print("#rl step {:.2f} V for {} ms — 'capdump' when done\n", v, ms);
      }
    } else if (sscanf(line, "sq %d", &x) == 1) {
      g_stream_quiet.store(x != 0);
      fmt::print("#stream {}\n", x ? "quiet" : "on");
    } else if (sscanf(line, "uq %d", &x) == 1) {
      // 'uq 1': no task waits for the UART (what does not fit its FIFO is
      // dropped there); 'uq 0': every byte goes out, at the printer's expense.
      demo::DemoLink::uart_wait(x == 0);
      fmt::print("#uart {} (dropped {} B so far)\n", x ? "never waited for" : "waited for",
                 demo::DemoLink::uart_dropped());
    } else if (strncmp(line, "capdump", 7) == 0) {
      const int n = g_cap_n.load();
      fmt::print("#capdump n={} every={} mode={}\n", n, g_cap_every.load(), g_cap_mode.load());
      for (int idx = 0; idx < n; idx++) {
        fmt::print("@{},{:.4f},{:.4f},{:.4f}\n", idx, g_cap_buf[idx][0], g_cap_buf[idx][1],
                   g_cap_buf[idx][2]);
        if ((idx & 63) == 63)
          vTaskDelay(1); // let the USB CDC buffer drain
      }
      fmt::print("#capend\n");
    } else if (strncmp(line, "cap", 3) == 0 && (line[3] == ' ' || line[3] == '\0')) {
      // cap [<every>] [<n>] [<mode>] — arm the capture ring. every = FOC ticks
      // per row (20 = 1 kHz), mode 0 = pos/rpm/iq, 1 = ialpha/ibeta/valpha.
      int every = 20, n = kCapMax, cmode = 0;
      sscanf(line, "cap %d %d %d", &every, &n, &cmode);
      g_cap_mode.store(std::clamp(cmode, 0, 2));
      g_cap_every.store(std::clamp(every, 1, 20000));
      g_cap_n.store(0);
      g_cap_want.store(std::clamp(n, 1, (int)kCapMax));
      fmt::print("#cap armed every={} n={} mode={}\n", g_cap_every.load(), g_cap_want.load(),
                 g_cap_mode.load());
    } else if (strncmp(line, "ecal", 4) == 0) {
      // ecal [<A>] — measure the encoder->electrical offset. d-axis current
      // locks the rotor at 4 known drive angles, each approached from both
      // directions so gear lash and friction hysteresis average out; the
      // offset is the circular mean of (drive angle - 6*enc). ~10 s, paced
      // from this console task; exits through the normal gentle stop.
      float amps = 6.0f;
      sscanf(line, "ecal %f", &amps);
      amps = std::clamp(amps, 1.0f, g_max_target.load());
      if (!g_encoder) {
        fmt::print("! no encoder\n");
      } else if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' first\n");
      } else {
        constexpr float kDeg2Rad = 3.14159265f / 180.0f;
        uncoast();
        g_iq_target.store(0.0f);
        g_theta.store(0.0f);
        g_mode.store(HOLD);
        for (float ramp_a = 2.0f; ramp_a < amps + 1.9f; ramp_a += 2.0f) {
          g_id_target.store(std::min(ramp_a, amps));
          vTaskDelay(pdMS_TO_TICKS(150));
        }
        float ss = 0.0f, cs = 0.0f;
        for (int p = 0; p < 4; p++) {
          const float base = 90.0f * (float)p;
          for (int dir = -1; dir <= 1; dir += 2) {
            g_theta.store((base + 25.0f * (float)dir) * kDeg2Rad);
            vTaskDelay(pdMS_TO_TICKS(350));
            g_theta.store(base * kDeg2Rad);
            vTaskDelay(pdMS_TO_TICKS(650));
            const float enc_e = kEncToElec * (float)g_encoder->get_count() * kEncCntToRad;
            ss += sinf(base * kDeg2Rad - enc_e);
            cs += cosf(base * kDeg2Rad - enc_e);
          }
        }
        g_id_target.store(0.0f);
        g_mode.store(STOPPING); // unload, then Hi-Z coast — the standard exit
        float ofs = atan2f(ss, cs);
        if (ofs < 0.0f)
          ofs += kTwoPi;
        g_enc_ofs.store(ofs);
        g_enc_cal.store(true);
        if (axiscfg::save_enc_ofs(ofs, logger))
          g_axis.enc_ofs_rad = ofs;
        // consistency: resultant length of the 8 unit vectors, 1.0 = all agree
        fmt::print("#ecal OK ofs={:.2f} deg (elec = 6 x enc + ofs) consistency={:.3f} — "
                   "erun/eiq unlocked\n",
                   ofs / kDeg2Rad, sqrtf(ss * ss + cs * cs) / 8.0f);
      }
    } else if (sscanf(line, "eofs %f", &a) == 1) {
      float ofs = fmodf(a, 360.0f) * 3.14159265f / 180.0f;
      if (ofs < 0.0f)
        ofs += kTwoPi;
      g_enc_ofs.store(ofs);
      g_enc_cal.store(true);
      if (axiscfg::save_enc_ofs(ofs, logger))
        g_axis.enc_ofs_rad = ofs;
      fmt::print("#enc ofs {:.2f} deg — erun/eiq unlocked, saved\n", ofs * 180.0f / 3.14159265f);
    } else if (strncmp(line, "enc p", 5) == 0) {
      // enc pu | enc pd — bias the encoder MISO line (GPIO35) with the weak
      // internal pull, then read `enc` again. A floating DO follows the pull
      // (pu -> cnt 16383, pd -> cnt 0); a driven line ignores it. This is the
      // is-anything-connected test for the SSI link.
      bool up = line[5] == 'u';
      // GPIO_NUM_35 = BSP ENCODER_SPI_MISO_PIN (protected there, so spelled out)
      gpio_set_pull_mode(GPIO_NUM_35, up ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
      fmt::print("#enc miso(GPIO35) pull={} — read 'enc' and compare cnt\n", up ? "UP" : "DOWN");
    } else if (strcmp(line, "enc") == 0) {
      // MT6701 snapshot next to the halls. Read-only — the encoder has no
      // control authority yet; the BSP task samples it continuously. The SSI
      // status bits are the mount check: field must be NORMAL, track must be
      // OK, and cnt must move smoothly with the wheel (16384 counts/mech rev).
      if (!g_encoder) {
        fmt::print("! encoder not initialized\n");
      } else {
        auto fs = g_encoder->get_magnetic_field_strength();
        const char *fss =
            fs == espp::PaceRacerBoard::Encoder::MagneticFieldStrength::NORMAL       ? "NORMAL"
            : fs == espp::PaceRacerBoard::Encoder::MagneticFieldStrength::TOO_STRONG ? "TOO_STRONG"
                                                                                     : "TOO_WEAK";
        bool lost =
            g_encoder->get_tracking_status() == espp::PaceRacerBoard::Encoder::TrackingStatus::LOST;
        float the = kEncToElec * (float)g_encoder->get_count() * kEncCntToRad + g_enc_ofs.load();
        the -= kTwoPi * floorf(the / kTwoPi);
        fmt::print("#enc cnt={} mech={:.2f}deg acc={:.1f}deg rpm={:.2f} field={} track={} btn={} "
                   "| elec={:.1f}deg ofs={:.1f}deg cal={:d} src={} | hall sec={} steps={} "
                   "rpm={:.1f}\n",
                   g_encoder->get_count(), g_encoder->get_mechanical_degrees(),
                   g_encoder->get_degrees(), g_encoder->get_rpm(), fss, lost ? "LOST" : "OK",
                   g_encoder->get_push_button() ? 1 : 0, the * 180.0f / 3.14159265f,
                   g_enc_ofs.load() * 180.0f / 3.14159265f, g_enc_cal.load() ? 1 : 0,
                   g_theta_src.load() ? "ENC" : "HALL", g_hall_poller.sector(),
                   g_hall_poller.steps(), g_hall_drive.rpm_filtered());
      }
    } else if (strncmp(line, "hset", 4) == 0) {
      // hset <s0..s5 deg> — restore a hall table captured earlier from `hs`
      // (sector centers, drive-frame degrees). Unlocks hall modes without the
      // hcal spin; intended for re-arming after a VM power-cycle reboot.
      float hc[6];
      if (sscanf(line, "hset %f %f %f %f %f %f", &hc[0], &hc[1], &hc[2], &hc[3], &hc[4], &hc[5]) ==
          6) {
        g_hall_drive.set_centers_deg(hc);
        std::copy(hc, hc + 6, g_axis.hall_deg.begin());
        axiscfg::save_hall(g_axis.hall_deg, logger);
        fmt::print("#hset OK — sector centers (deg):");
        for (int sc = 0; sc < 6; sc++)
          fmt::print(" {}={:.1f}", sc, g_hall_drive.center_deg(sc));
        fmt::print("\n  (hall modes unlocked; trim with 'hofs <deg>')\n");
      } else {
        fmt::print("! hset needs 6 sector centers in degrees (capture them with 'hs')\n");
      }
    } else if (strncmp(line, "hcal", 4) == 0) {
      // hcal [<secs>] — calibrate the hall table against the I/f drive angle,
      // <secs> PER DIRECTION. Spin both ways: ho 9999 45 1, then run 3 30 5 /
      // run 3 -30 5. Completes only when both direction budgets are filled.
      float secs = 6.0f;
      sscanf(line, "hcal %f", &secs);
      secs = std::clamp(secs, 2.0f, 30.0f);
      g_hcal_ticks.store((uint32_t)(secs * 20000.0f));
      fmt::print("#hcal armed: {:.0f}s PER DIRECTION of ROTATING I/f ticks (stall time doesn't "
                 "count — hand-start freely). Spin forward AND reverse (run 3 30 5, stop, "
                 "run 3 -30 5); result prints when both fill ('hs' shows calleft)\n",
                 secs);
    } else if (sscanf(line, "hofs %f", &a) == 1) {
      g_hofs_pending.fetch_add(a, std::memory_order_relaxed);
      fmt::print("#hall offset trim {:+.1f} deg queued (applied within one control tick)\n", a);
    } else if (strcmp(line, "hs") == 0) {
      // A=bit2 B=bit1 C=bit0. Stuck 0b000/0b111 = dead line or no power;
      // a healthy standstill shows one of the six legal states.
      fmt::print("#hall state=0b{:03b} (A={} B={} C={}) sector={} steps={} rpm={:.1f} cal={:d} "
                 "| glitch={} illegal={} bounce={} rej={} interval={:.1f}ms calleft={}/{}\n"
                 "#hall centers(deg):",
                 g_hall_poller.raw_state(), (g_hall_poller.raw_state() >> 2) & 1,
                 (g_hall_poller.raw_state() >> 1) & 1, g_hall_poller.raw_state() & 1,
                 g_hall_poller.sector(), g_hall_poller.steps(), g_hall_drive.rpm_filtered(),
                 g_hall_drive.calibrated() ? 1 : 0, g_hall_poller.glitches(),
                 g_hall_poller.illegals(), g_hall_poller.bounces(), g_hall_poller.rejects(),
                 g_hall_poller.interval_s() * 1e3f, g_hall_drive.cal_fwd_left(),
                 g_hall_drive.cal_rev_left());
      for (int sc = 0; sc < 6; sc++)
        fmt::print(" {}={:.1f}", sc, g_hall_drive.center_deg(sc));
      fmt::print("\n");
    } else if (sscanf(line, "id %f", &a) == 1) {
      // Reject outright with the sampler down: no control updates can run, so
      // uncoasting and accepting the target would leave the bridge live with
      // an unregulated command.
      if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' to enable before commanding current\n");
      } else {
        uncoast();
        g_mode.store(HOLD);
        g_id_target.store(std::clamp(a, -g_max_target.load(), g_max_target.load()));
        fmt::print("#id* {:.3f} A\n", g_id_target.load());
      }
    } else if (sscanf(line, "iq %f", &a) == 1) {
      if (!g_sampler.is_enabled()) {
        fmt::print("! sampler disabled — 'e 1' to enable before commanding current\n");
      } else {
        uncoast();
        g_mode.store(HOLD);
        g_iq_target.store(std::clamp(a, -g_max_target.load(), g_max_target.load()));
        fmt::print("#iq* {:.3f} A\n", g_iq_target.load());
      }
    } else if (sscanf(line, "th %f", &a) == 1) {
      uncoast();
      g_mode.store(HOLD);
      g_theta.store(a * 3.14159265f / 180.0f);
      fmt::print("#theta {:.1f} deg\n", a);
    } else if (strncmp(line, "ho", 2) == 0 && (line[2] == ' ' || line[2] == '\0')) {
      // ho <engage_rpm> <revert_rpm> <decay_A_per_s> — stage-4 handoff tuning.
      float en = g_ho_engage.load(), rv = g_ho_revert.load(), dc = g_ho_decay.load();
      sscanf(line, "ho %f %f %f", &en, &rv, &dc);
      g_ho_engage.store(en);
      g_ho_revert.store(rv);
      g_ho_decay.store(std::clamp(dc, 0.1f, 10.0f));
      fmt::print("#handoff engage={:.0f}rpm revert={:.0f}rpm decay={:.2g}A/s\n", en, rv,
                 g_ho_decay.load());
    } else if (sscanf(line, "sg %f %f", &a, &b) == 2) {
      g_spd_gains_custom.store(true);
      g_spd_kp.store(a);
      g_spd_ki.store(b);
      fmt::print("#speed gains kp={:.4g} A/rpm ki={:.4g} A/rpm-s\n", a, b);
    } else if (sscanf(line, "lim %f %f", &a, &b) == 2) {
      // lim <target_A> <trip_A> — escalation step. Keep the layer order: the
      // trip needs >=2 A of visibility above the target (speed-loop overshoot
      // rides on top of the clamp), and the plausibility gate follows the trip
      // at +3 inside the sampler.
      a = std::clamp(a, 0.5f, kHardMaxTargetAmps);
      b = std::clamp(b, a + 2.0f, kHardMaxTripAmps);
      g_max_target.store(a);
      g_sampler.set_trip_amps(b);
      fmt::print(
          "#lim target={:.1f}A trip={:.1f}A plausible={:.1f}A (hard ceilings {:.0f}/{:.0f})\n", a,
          b, b + 3.0f, kHardMaxTargetAmps, kHardMaxTripAmps);
    } else if (sscanf(line, "vl %f", &a) == 1) {
      // vl <volts> — current-loop voltage clamp. Under load vq ~ iq*R + w*lam:
      // at 20 A the iR term alone is ~6.5 V, so the 8 V boot default saturates
      // the speed loop at low rpm — raise deliberately. Slew-gate check: even
      // at 24 V, di/dt through 2L is ~1.8 A/tick, well under the 5 A gate.
      a = std::clamp(a, 1.0f, kHardMaxVolts);
      g_vlim.store(a);
      fmt::print("#vlim {:.1f} V (hard ceiling {:.0f})\n", a, kHardMaxVolts);
    } else if (sscanf(line, "isl %f", &a) == 1) {
      // isl <A/ms> — HALL-mode iq slew (D40), rising |iq| only. Up to the hard
      // ceiling; 0 = off only where the profile has none, so a console line
      // cannot take the chair's limit away (a reflash can).
      // cppcheck-suppress knownConditionTrueFalse ; true on profiles without a slew, by design
      a = (a <= 0.0f && motor::kIqSlewAPerMs <= 0.0f) ? 0.0f
                                                       : std::clamp(a, 0.1f, motor::kMaxIqSlewAPerMs);
      g_iq_slew.store(a);
      fmt::print("#iq slew {} (profile {:.1f}, hard ceiling {:.0f} A/ms)\n",
                 a > 0.0f ? fmt::format("{:.2f} A/ms", a) : std::string("off"),
                 motor::kIqSlewAPerMs, motor::kMaxIqSlewAPerMs);
    } else if (strcmp(line, "isl") == 0) {
      const float v = g_iq_slew.load();
      fmt::print("#iq slew {}\n", v > 0.0f ? fmt::format("{:.2f} A/ms", v) : std::string("off"));
    } else if (sscanf(line, "tl %f", &a) == 1) {
      // tl <degC> — board thermal guard threshold (any LM75, while driving).
      a = std::clamp(a, 30.0f, 120.0f);
      g_temp_limit.store(a);
      fmt::print("#tlimit {:.0f} C\n", a);
    } else if (sscanf(line, "vds %d", &x) == 1 && x >= 0 && x <= 6) {
      // vds <0-5> — DRV8353 hardware OCP threshold. 0-4 are the fine steps
      // (0.06-0.10 V); 5 is the chip's next step, a 2x jump to 0.20 V
      // (~58-74 A cold). At 5 the VDS trip sits beyond the current-sense ADC
      // rail, so the 30 A software trip is the outermost real current
      // protection — high-power runs only, keep them short, thermal guard on.
      // Rdson rises ~1.5-2x with junction temp, so the amp threshold DERATES
      // as the FETs heat: late-run OCP trips at lower current are physics.
      // 6 (0.30 V) added 2026-08-27, user-authorized: three real VDS OCP trips
      // (0x0628 x2, 0x060a) ended 850-950 W attempts at 400 rpm; level 6 is the
      // last-resort rung after the 520 rpm speed route.
      const int lvl = x; // enum indices 0-5 map 1:1 for these steps
      std::error_code vec;
      auto gd = bsp.gate_driver();
      gd->set_vds_level(static_cast<Bsp::GateDriver::VdsLevel>(lvl), vec);
      auto ocp = gd->read_ocp_control(vec);
      if (vec || (int)ocp.vds_level() != lvl) {
        fmt::print("! vds write failed (ocp=0x{:04x}{}{})\n", ocp.raw, vec ? ", " : "",
                   vec ? vec.message() : "");
      } else {
        static constexpr const char *kVdsEstAmps[7] = {"17-22", "20-26", "23-30",
                                                       "26-33", "29-37", "58-74", "87-111"};
        fmt::print("#vds {:.2f}V (~{} A cold, derates hot){}\n",
                   x >= 5 ? 0.20f + 0.10f * (float)(x - 5) : 0.06f + 0.01f * (float)x,
                   kVdsEstAmps[x],
                   x >= 5 ? " — SW 30A trip is now the outer current guard" : "");
      }
    } else if (sscanf(line, "odg %d", &x) == 1 && (x == 1 || x == 2 || x == 4 || x == 8)) {
      // odg <1|2|4|8> — VDS OCP deglitch, us. 8 rides through switching-edge
      // and slip-jerk transients that nuisance-trip at 4; the DC threshold is
      // unchanged.
      std::error_code vec;
      auto gd = bsp.gate_driver();
      const int idx = (x == 1) ? 0 : (x == 2) ? 1 : (x == 4) ? 2 : 3;
      gd->set_ocp_deglitch(static_cast<Bsp::GateDriver::OcpDeglitch>(idx), vec);
      if (vec)
        fmt::print("! odg write failed: {}\n", vec.message());
      else
        fmt::print("#ocp deglitch {} us\n", x);
    } else if (sscanf(line, "g %f %f", &a, &b) == 2) {
      g_kp.store(a);
      g_ki.store(b);
      g_reset_pi.store(true);
      fmt::print("#gains kp={:.5g} ki={:.5g}\n", a, b);
    } else if (strncmp(line, "mp", 2) == 0) {
      // mp <R> <L_uH> <lambda_pm> — observer motor params.
      float r = g_obs_r.load(), luh = g_obs_l.load() * 1e6f, lam = g_obs_lambda.load();
      sscanf(line, "mp %f %f %f", &r, &luh, &lam);
      g_obs_r.store(r);
      g_obs_l.store(luh * 1e-6f);
      g_obs_lambda.store(lam);
      g_reset_obs.store(true);
      fmt::print("#obs R={:.4g} ohm L={:.4g} uH lambda_pm={:.5g} Wb\n", r, luh, lam);
    } else if (strncmp(line, "og", 2) == 0) {
      // og <flux_gain> <pll_kp> <pll_ki> — observer/PLL gains.
      float fg = g_obs_flux_gain.load(), kp = g_obs_pll_kp.load(), ki = g_obs_pll_ki.load();
      sscanf(line, "og %f %f %f", &fg, &kp, &ki);
      g_obs_flux_gain.store(fg);
      g_obs_pll_kp.store(kp);
      g_obs_pll_ki.store(ki);
      g_reset_obs.store(true);
      fmt::print("#obs flux_gain={:.4g} pll_kp={:.4g} pll_ki={:.4g}\n", fg, kp, ki);
    } else if (sscanf(line, "e %d", &x) == 1) {
      uncoast();
      g_sampler.disable();
      g_mode.store(HOLD);
      g_id_target.store(0);
      g_iq_target.store(0);
      g_reset_pi.store(true);
      g_reset_obs.store(true);
      set_duties(kCenterDuty, kCenterDuty, kCenterDuty);
      g_sampler.set_edge(x != 0, logger);
      g_sampler.enable(); // recovery path after a trip/overrun
      fmt::print("#edge {} — armed, targets zeroed\n",
                 g_sampler.at_tep() ? "TEP (on_full)" : "TEZ (on_empty)");
    } else if (sscanf(line, "p %d %d", &x, &y) == 2 && x >= 0 && x < 3 && y >= 0 && y < 3 &&
               x != y) {
      g_auto_phase.store(false);
      g_sampler.set_phases(std::min(x, y), std::max(x, y));
      fmt::print("#phases x={} y={} (auto OFF)\n", g_sampler.phase_x(), g_sampler.phase_y());
    } else if (strncmp(line, "p auto", 6) == 0) {
      g_auto_phase.store(true);
      fmt::print("#phases auto ON\n");
    } else if (sscanf(line, "dbl %d", &x) == 1) {
      g_sampler.set_double_sample(x != 0);
      fmt::print("#dbl {}\n", x ? "ON — verification pair on the settled channel; expect "
                                  "dis~0 in 's' if the hop-settling fix holds"
                                : "OFF — single settled conversion (normal op)");
    } else if (sscanf(line, "m %d", &x) == 1 && (x == 1 || x == 2)) {
      g_sampler.set_samples_per_isr(x);
      fmt::print("#samples_per_isr {} ({})\n", x,
                 x == 1 ? "alternating phases, 50 us skew" : "both phases in one window");
    } else if (sscanf(line, "n %d", &x) == 1 && x >= 1 && x <= 64) {
      g_sampler.set_decimation((uint32_t)x);
      fmt::print("#decimation {} -> {:.1f} kHz sample+control rate\n", x, 20.0f / (float)x);
    } else if (line[0] == 'c') {
      g_sampler.dump_capture(); // last 256 samples: raw amps + isr_us per sample
    } else if (line[0] == 'z') {
      g_mode.store(HOLD); // zeroing brakes the bridge; disarm so nothing fights it
      g_id_target.store(0);
      g_iq_target.store(0);
      g_reset_pi.store(true);
      if (!g_sampler.zero_calibrate(logger)) {
        // The previous offsets were kept and everything was left disabled
        // (outputs off, sampler down) — nothing resumes on a failed zero.
        fmt::print("! zero calibration FAILED — previous offsets kept, outputs off, sampler "
                   "disabled ('e 1' re-arms after the sense path is fixed)\n");
      }
    } else if (line[0] == 'a') {
      const bool was_enabled = g_sampler.is_enabled();
      g_sampler.disable();
      std::this_thread::sleep_for(2ms);
      float amps[3];
      for (int p = 0; p < 3; p++)
        amps[p] =
            (g_sampler.read_raw_async(p) - g_sampler.raw_zero(p)) * g_sampler.amps_per_count();
      g_sampler.prime();
      if (was_enabled)
        g_sampler.enable();
      fmt::print("#async ia={:.3f} ib={:.3f} ic={:.3f} A\n", amps[0], amps[1], amps[2]);
    } else if (line[0] == 's') {
      auto st = g_sampler.stats();
      uint32_t runs = g_foc.task_runs.load();
      uint32_t notes = g_foc.notifications.load();
      if (st.count == 0) {
        fmt::print("#stats count=0 enabled={:d} — no samples taken\n",
                   g_sampler.is_enabled() ? 1 : 0);
      } else {
        // Filter counters are per phase A/B/C: imp = implausible (>12 A) held,
        // rej = in-band slew rejections, esc = escapes (filter followed a real
        // move), max|A| = largest raw conversion seen. Cleared here and on arm.
        fmt::print("#stats n={} en={:d} late={} ({:.1f}%) isr={:.1f}/{:.1f}/{:.1f}us | "
                   "imp={}/{}/{} rej={}/{}/{} esc={}/{}/{} max|A|={:.0f}/{:.0f}/{:.0f} | "
                   "foc runs={} coalesce={:.2f} cmax={:.0f}us\n",
                   st.count, g_sampler.is_enabled() ? 1 : 0, st.late,
                   100.0f * (float)st.late / (float)st.count, st.min_us, st.avg_us, st.max_us,
                   st.imp[0], st.imp[1], st.imp[2], st.rej[0], st.rej[1], st.rej[2], st.esc[0],
                   st.esc[1], st.esc[2], st.max_amps[0], st.max_amps[1], st.max_amps[2], runs,
                   runs ? (float)notes / (float)runs : 0.0f,
                   (float)g_foc.compute_cyc_max.load() / 240.0f);
        if (g_sampler.double_sample()) {
          auto db = g_sampler.dbl_stats();
          fmt::print("#dbl pairs={} dis={} spike: agree={} first={} second={} maxD={:.1f}A\n",
                     db.pairs, db.dis, db.spike_agree, db.spike_first, db.spike_second,
                     db.max_delta_amps);
        }
      }
      g_sampler.reset_stats();
      g_foc.compute_cyc_max.store(0);
    } else if (line[0] == 'r') {
      std::error_code rec;
      auto regs = bsp.gate_driver()->read_all_registers(rec);
      if (rec) {
        fmt::print("#err register read failed: {}\n", rec.message());
      } else {
        fmt::print("#regs fault1=0x{:04x} vgs2=0x{:04x} drv_ctl=0x{:04x} gate_hs=0x{:04x} "
                   "gate_ls=0x{:04x} ocp=0x{:04x} csa=0x{:04x} nfault_active={:d}\n",
                   regs.fault_status_1, regs.vgs_status_2, regs.driver_control, regs.gate_drive_hs,
                   regs.gate_drive_ls, regs.ocp_control, regs.csa_control,
                   bsp.gate_driver()->fault_pin_active() ? 1 : 0);
      }
    } else if (line[0] == 'f') {
      // Disarm: back to HOLD, zero targets, reset PI. The loop keeps running
      // (sampler stays enabled) but commands 0 V -> centered duties -> no current.
      g_mode.store(HOLD);
      g_id_target.store(0);
      g_iq_target.store(0);
      g_reset_pi.store(true);
      fmt::print("#disarmed (id*=iq*=0)\n");
    } else {
      fmt::print("#err unknown command\n");
    }
  }
}
