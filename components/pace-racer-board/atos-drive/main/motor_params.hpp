#pragma once

// Motor and drive constants the ATOS contract depends on. Everything a
// MotorCommand limit of 0 resolves to, and every unit conversion between the
// wire (rad, rad/s, N.m at the shaft) and the FOC atomics (rpm, amps, rotor
// degrees), reads from here.
//
// Three profiles: the NineBot S on the dyno (default), which the whole FOC
// stack was validated on; the same motor with office ceilings for the flatbot
// rover (ATOS_MOTOR=flatbot); and the wheelchair hub motor the chair ships with
// (ATOS_MOTOR=hub20). The profile is a compile-time choice on purpose: a
// MotorCommand can only lower these limits, never raise them.
//
// Hub motor numbers are from its datasheet (2026-09-16) and NOT yet measured on
// this board: R/L via 'rl', Kt via a torque-sensor sweep, and the current-loop
// gains 'g <kp> <ki>' all have to be redone before the chair drives on them.

#include <cstdint>

namespace motor {

#if defined(ATOS_MOTOR_FLATBOT)
// The office rover: two NineBot S wheels, no encoder, halls only. Same motor
// as the dyno block below but with ceilings the MIB cannot raise: walking
// pace and two thirds of the current. No acceleration ceiling: the planner
// streams setpoints and owns the ramp through accel_limit (0 = step). Raising
// any of these is a reflash on purpose. 60 rpm on the 9 in wheel is 0.72 m/s.
inline constexpr const char *kName = "flatbot";
inline constexpr int kPolePairs = 15;
inline constexpr float kKt = 0.60f;
inline constexpr float kMaxRpm = 60.0f;   // vel_limit = 0 and hard ceiling
inline constexpr float kMaxAmps = 20.0f;  // torque_limit = 0 and hard ceiling (12 N.m)
inline constexpr float kHoldAmps = 4.0f;  // HOLDING cap, ~2.4 N.m
inline constexpr float kBootTargetAmps = 8.0f; // 'lim' at boot: the drive's real |iq| cap
inline constexpr float kBootTripAmps = 15.0f;  // soft overcurrent trip at boot
inline constexpr float kContAmps = kMaxAmps;   // no peak budget: kMaxAmps is continuous
inline constexpr float kPeakSeconds = 0.0f;
inline constexpr int kBootVdsLevel = 0;        // DRV8353 VDS 0.06 V, ~17-22 A cold
inline constexpr float kSpeedKpEnc = 0.05f;  // speed-loop Kp, A/rpm, encoder feedback
inline constexpr float kSpeedKpHall = 0.25f; // speed-loop Kp, A/rpm, hall feedback
inline constexpr float kSpeedKiHall = 0.5f;  // speed-loop Ki, A/rpm-s, hall feedback
inline constexpr float kHallPllHz = 3.0f;    // hall speed tracking loop, Hz
inline constexpr float kMaxAccelRpmS = 0.0f; // no accel ceiling: accel_limit 0 = step
inline constexpr float kIqSlewAPerMs = 0.0f; // no iq slew limit (D40)
// Soft trip rule (D41): 3 consecutive samples over kBootTripAmps, no fast path.
inline constexpr int kTripSamples = 3;
inline constexpr bool kTripLeaky = false;
inline constexpr int kTripFastConversions = 0;
inline constexpr float kObsR = 0.323f;
inline constexpr float kObsL = 336.0e-6f;
inline constexpr float kObsLambda = 0.026f;
inline constexpr float kBusVoltage = 48.0f;
inline constexpr float kDefaultKp = 0.0568f;
inline constexpr float kDefaultKi = 54.5f;
inline constexpr float kDefaultVoltLimit = 8.0f; // back-EMF at 60 rpm is 2.5 V, 3x margin
#elif defined(ATOS_MOTOR_HUB20)
// Wheelchair hub motor: 48 V, 17 N.m / 7.5 A rated, 51 N.m / 22 A peak, 150 rpm
// rated / 180 rpm peak, 4096 CPR quadrature encoder (A/B differential), halls.
// R, L, lambda and the current-loop gains below are MEASURED on this drive
// (2026-09-24, board 8c:fd:49:a2:de:b0, 48 V): the datasheet's 0.7 ohm /
// 1.885 mH / Ke-derived lambda 0.077 were 30-50 % off, and at 0.077 the
// observer never locked (flux pinned at the parameter). See hub_motor_cal.py
// in halls-sensorless for the procedure.
inline constexpr const char *kName = "hub20";
inline constexpr int kPolePairs = 20;
// N.m/A = 1.5 * pp * lambda. 17 N.m at 10.9 A peak = 7.7 A RMS, which is the
// datasheet's rated 7.5 A (RMS) within 3 %.
inline constexpr float kKt = 1.56f;
inline constexpr float kMaxRpm = 180.0f;  // vel_limit = 0. No-load figure at 48 V.
// torque_limit = 0: the burst ceiling, 46.8 N.m. Above the datasheet's 22 A
// peak on purpose (2026-10-29): turning in place spikes past 15 A and the chair
// wants all the board can give. The board ran 30 A stalls on the dyno.
inline constexpr float kMaxAmps = 30.0f;
// Peak budget (supervisor): an I^2*t budget above kContAmps^2 worth
// kPeakSeconds at kMaxAmps. Full ceiling for the first 3/4 of it, then a
// linear fold to kContAmps: from rest, 30 A for 1.5 s, then under 16 A by
// ~3 s; 22 A holds ~4.5 s, 20 A ~7 s. Refills below kContAmps (full ~6 s
// after stopping). 15 A sustained is
// the measured warm limit of the bare board (no heatsinks on the chair).
inline constexpr float kContAmps = 15.0f;
inline constexpr float kPeakSeconds = 2.0f;
inline constexpr float kHoldAmps = 10.0f; // HOLDING cap: ~16 N.m; 15 A sustained is
                                          // the measured warm thermal limit.
// 'lim' at boot: the ATOS hooks clamp every current to the target, so it
// matches the burst ceiling. The software trip is the real overcurrent guard,
// 5 A over the bursts (the dyno's 35 A guard; plausibility gate at 38 A, inside
// the ADC rail). VDS OCP only protects the board itself (D42): 0.30 V across
// the ISC0802NLS (2.7 typ / 3.6 max mOhm cold, ~1.5x at 100 C, ~1.8x at 150 C)
// is ~83-111 A cold, ~56-75 A at 100 C, ~46-62 A at 150 C, so even hot it sits
// above the 35 A trip and the ~40 A ADC rail. 0.20 V fell to ~31-41 A with hot
// FETs, inside a legitimate 30 A burst. Higher levels would leave a wider band
// above the rail where VDS is the only fast cut-off.
inline constexpr float kBootTargetAmps = 30.0f;
inline constexpr float kBootTripAmps = 35.0f;
inline constexpr int kBootVdsLevel = 6;
// Speed-loop Kp (A/rpm), half the dyno/rover values: those made the chair
// jitter (2026-10-29). Ki is unchanged, it supplies the breakaway current.
inline constexpr float kSpeedKpEnc = 0.025f;
inline constexpr float kSpeedKpHall = 0.125f;
inline constexpr float kSpeedKiHall = 0.5f;
// Hall speed tracking loop, Hz, and the hall speed gains the hub20 drive wheels boot on.
// One pair for both wheels (2026-11-11, D45): Kp 0.7 A/rpm, Ki 0.6 A/rpm-s, under both of
// the per-wheel tunes the chair drove on from 2026-11-01 (left 0.8011 / 0.7121, right
// 0.9792 / 0.8011; auto-tuned per wheel, then taken down 15 % when 'vl' went to 22 V
// because at full strength they limit-cycled the loaded chair). 10 Hz tracking with the
// 0.125 / 0.5 defaults felt nervous to the driver; 2 Hz is what he chose. The left and
// right constants stay separate so a wheel can take its own tune again. kSpeedKpHall /
// kSpeedKiHall above stay the fallback for an axis without its own entry.
inline constexpr float kHallPllHz = 2.0f;
inline constexpr float kHallSpeedKpLeft = 0.7f, kHallSpeedKiLeft = 0.6f;   // drive_left
inline constexpr float kHallSpeedKpRight = 0.7f, kHallSpeedKiRight = 0.6f; // drive_right
inline constexpr float kObsR = 0.51f;     // ohm/phase, 'rl' at 0.6/1.0/1.5 V steps
inline constexpr float kObsL = 804.0e-6f; // H/phase (the sheet's 1.885 mH is ~2x phase)
// Wb. Observer locks 0.045..0.052 (rpm_est = rpm_hall within 0.2 % from 60
// down to 7 rpm), unlocks at 0.060. NOT zero: the observer fail-safe band is
// 0.35*lambda..3*lambda, which with lambda = 0 can never be satisfied.
inline constexpr float kObsLambda = 0.052f;
// Bus, V. SVPWM scales duties by this, so it must be the real bus or every
// commanded volt lands short. 45 V was the bench series supply; the chair's
// 48 V pack sits 46-50 V, re-check with the 'mi' line against the pack.
inline constexpr float kBusVoltage = 45.0f;
// Current-loop PI at the validated 169 rad/s closed-loop bandwidth
// (Kp/L = 169, Ki/Kp = R/L), from the measured R and L.
inline constexpr float kDefaultKp = 0.136f; // V/A
inline constexpr float kDefaultKi = 86.0f;  // V/(A*s)
// 'vl' boot default. Back-EMF is omega_e * lambda = 4.8 V at 30 rpm and 9.6 V
// at 60, so the NineBot's 8 V clamp would stall the I/f spin outright.
// Raised 16 -> 22 V (2026-11-01): at 16 V a wheel held at the 30 A ceiling ran out of
// voltage near 3 rad/s (30 A x 0.51 ohm + back-EMF is ~18-20 V), lost control of the
// current and tripped the 35 A soft trip on hard turns at speed. 'vl' ceiling is
// kMaxPhaseVolts (~24 V at kBusVoltage 45).
inline constexpr float kDefaultVoltLimit = 22.0f;
// Acceleration ceiling (D35, D40): accel_limit 0 or larger means this. The MIB
// streams VELOCITY at 20 Hz with accel_limit 0, so without it the reference
// stepped every 50 ms. It must sit above what the planner asks for or the chair
// lags the stick: the NORMAL worst case per wheel, 1.0 m/s^2 linear plus
// 2.0 rad/s^2 yaw on the 0.558 m track, is 12.3 rad/s^2 on the 0.254 m wheel
// (117 rpm/s). 150 rpm/s (15.7 rad/s^2, 2.0 m/s^2 at the rim) is 1.28x that:
// each 50 ms planner step is reached inside its period, and 0 to 180 rpm takes
// 1.2 s. SAFE_STOP keeps kSafeStopRampRpmS (200 rpm/s): a stop may be firmer.
inline constexpr float kMaxAccelRpmS = 150.0f;
// iq reference slew, A/ms, rising |iq| only (D40). The current loop is first
// order at 169 rad/s (tau 5.9 ms): a full 30 A step starts at 5 A/ms and lands
// in ~18 ms. 2 A/ms turns the step into a ramp the loop follows (0 to 30 A in
// 15 ms, ~2.5 tau; L di/dt = 1.6 V of the 16 V 'vl'), 0.1 A per 20 kHz tick,
// and stays far faster than the few-Hz speed loop and the 50 ms MIB period.
inline constexpr float kIqSlewAPerMs = 2.0f;
// Soft trip rule (D41). The chair tripped (2026-11-01) at ~25 A real on a
// reconstructed phase C of -35 A: at high modulation the highest-duty phase's
// low-side window is a few us, an ISR that enters late converts outside it and
// reads ~0 A, and the slew-gate filter latched onto those reads. Three
// consecutive samples (150 us) is too short to ride that out. So: a net 1 ms
// over the trip (leaky count, 20 samples at 20 kHz, +1 over / -1 clean), or
// at once on 10 consecutive conversions of one measured phase with the ADC
// railed (1 ms: each phase converts every other tick; D43, was 4 past the
// 38 A gate, which noise at a real ~33 A matched). The rail is ~+-40 A at
// GAIN_20 ('#range' at boot prints each board's). The DRV8353 VDS OCP
// (0.30 V, D42) stays the fast hardware backstop.
inline constexpr int kTripSamples = 20;
inline constexpr bool kTripLeaky = true;
inline constexpr int kTripFastConversions = 10;
#else
// NineBot S on the dyno: 15 pp, Kt 0.60 N.m/A measured (report fig 5), 520 rpm
// speed clamp from the 1 kW campaign, 30 A hard target ceiling.
inline constexpr const char *kName = "ninebot";
inline constexpr int kPolePairs = 15;
inline constexpr float kKt = 0.60f;
inline constexpr float kMaxRpm = 520.0f;
inline constexpr float kMaxAmps = 30.0f;
inline constexpr float kHoldAmps = 8.0f; // ~4.8 N.m; a bench number, no slope to hold
inline constexpr float kBootTargetAmps = 8.0f; // 'lim' at boot; raise live for campaigns
inline constexpr float kBootTripAmps = 15.0f;
inline constexpr float kContAmps = kMaxAmps;
inline constexpr float kPeakSeconds = 0.0f;
inline constexpr int kBootVdsLevel = 0;
inline constexpr float kSpeedKpEnc = 0.05f;
inline constexpr float kSpeedKpHall = 0.25f;
inline constexpr float kSpeedKiHall = 0.5f;
inline constexpr float kHallPllHz = 10.0f;
inline constexpr float kObsR = 0.323f;
inline constexpr float kObsL = 336.0e-6f;
inline constexpr float kObsLambda = 0.026f; // measured
inline constexpr float kBusVoltage = 48.0f;
inline constexpr float kDefaultKp = 0.0568f; // V/A, tuned on the dyno
inline constexpr float kDefaultKi = 54.5f;   // V/(A*s)
inline constexpr float kDefaultVoltLimit = 8.0f;
inline constexpr float kMaxAccelRpmS = 0.0f; // no accel ceiling: 0 = step (D24)
inline constexpr float kIqSlewAPerMs = 0.0f; // no iq slew limit (D40)
inline constexpr int kTripSamples = 3; // soft trip: 3 consecutive samples, no fast path (D41)
inline constexpr bool kTripLeaky = false;
inline constexpr int kTripFastConversions = 0;
#endif

/// Drive ceiling, A (D59): the |iq| in force when a command's torque_limit is
/// 0, and the most any torque_limit can ask for, in every mode (the
/// supervisor's cap_amps_locked() is the one place every mode's cap comes
/// from). The I^2t budget (kMaxAmps, kContAmps, kPeakSeconds) is unchanged and
/// folds below it as before. Off: kMaxAmps.
#if defined(ATOS_MOTOR_HUB20)
// 22 A (34 N.m), the datasheet peak. On the chair (2026-12-08, fw 0.4.26) the
// 48 V supply's 15 A limit tripped twice in ordinary turns and both wheels
// latched DRV_FAULT 0x80 (UVLO); breakaways had taken 17.9 to 29.5 A per wheel,
// 30.0 A on the left wheel just before the first trip. An ESTIMATE, not a
// measurement (supply current is not measured): if the loss at a stall goes
// with I^2 and two wheels near 28 A made the trip, 22 A is about 60 % of that
// power. Cost: the hardest from-rest twists seen (25 to 29.5 A) now stall-trip
// instead of breaking away. Budget at a steady 22 A: full for 3.9 s, the fold
// reaches 22 A at 4.6 s, then settles toward kContAmps. The MIB can still ask
// for less with torque_limit; it cannot ask for more.
inline constexpr float kDriveMaxAmps = 22.0f;
#else
inline constexpr float kDriveMaxAmps = kMaxAmps;
#endif
static_assert(kDriveMaxAmps > 0.0f && kDriveMaxAmps <= kMaxAmps,
              "kDriveMaxAmps is a ceiling under kMaxAmps");

/// Whether the board keeps its console quiet unless asked (R7). The chair's
/// wheels are sealed: nobody reads their UART or their 10 Hz CSV, and at
/// 115200 baud every byte printed there is 87 us that the printing task spends
/// waiting. So on hub20 the CSV stream starts off ('sq 0' turns it on; every
/// host tool already sends 'sq 1' when it connects), and once boot is over no
/// task waits for the UART: a print puts what fits into its 128-byte FIFO and
/// drops the rest there ('uq 0' goes back to waiting). USB and ethernet
/// consoles get everything either way. Bench profiles keep the old behaviour.
#if defined(ATOS_MOTOR_HUB20)
inline constexpr bool kQuietConsole = true;
#else
inline constexpr bool kQuietConsole = false;
#endif

/// Hall speed-loop gains (A/rpm, A/rpm-s) for a wheel: hub20 carries an entry per drive
/// wheel, every other profile and an unassigned axis get the profile's kSpeedKpHall /
/// kSpeedKiHall. Axis numbers are rammp::AxisId (2 = drive_left, 3 = drive_right).
struct HallGains {
  float kp, ki;
};
inline constexpr HallGains hall_gains_for_axis(int axis_id) {
#if defined(ATOS_MOTOR_HUB20)
  if (axis_id == 2)
    return {kHallSpeedKpLeft, kHallSpeedKiLeft};
  if (axis_id == 3)
    return {kHallSpeedKpRight, kHallSpeedKiRight};
#endif
  (void)axis_id;
  return {kSpeedKpHall, kSpeedKiHall};
}

// 'isl' hard ceiling, A/ms. Above ~5 A/ms (169 rad/s x 30 A) the slew no longer
// shapes anything the current loop would not do on its own.
inline constexpr float kMaxIqSlewAPerMs = 10.0f;

// 'vl' hard ceiling: the most phase voltage SVPWM can synthesize from the bus,
// with margin. Derived so it follows kBusVoltage instead of being a stale
// literal from whatever supply was on the bench that day.
inline constexpr float kMaxPhaseVolts = 0.94f * kBusVoltage / 1.7320508f;

// SAFE_STOP ramp when the command's accel_limit is 0. The one place 0 does not
// mean "step": a step to zero rpm under load is a jolt on the stop path.
inline constexpr float kSafeStopRampRpmS = 200.0f;
// Below this the safe stop is over and HOLDING takes the position.
inline constexpr float kStoppedRpm = 2.0f;
// Position hold speed clamp while HOLDING (rpm). Small: it only corrects creep.
inline constexpr float kHoldMaxRpm = 30.0f;

// MotorState publish rate (D13, raised 20 -> 50 Hz 2026-10-29 for tuning
// logs on the MIB dashboard; RTPS saturated ~70 Hz delivered in Aug 2026).
inline constexpr uint32_t kStateHz = 50;

// Command watchdog, ms. The contract: the MIB sends >= 10 Hz, idle or not.
// A command this old while the drive is energized is a SOFT timeout (D55): the
// same safe stop and hold as ever, but the board recovers by itself once a
// healthy stream is back. Timing and stopping are unchanged from D12/D17.
inline constexpr uint32_t kWatchdogMs = 200;

// Soft command timeout (D55). A soft timeout that has not recovered this long
// after it began latches FAULT(WATCHDOG) exactly as the 200 ms watchdog used to
// (hold, then a new clear_fault_req_id or DISARMED). The owner's number ("a
// minute or so"), his to tune: wheel restarts on 2026-12-03 took 6 to 13 s to
// get commands back four times and 65 and 90 s twice, so a minute does not
// cover the slow ones; a longer value only lengthens a hold, never motion.
inline constexpr uint32_t kWatchdogHardMs = 60000;
// "Healthy stream" = this many commands in a row, each within kWatchdogMs of
// the one before, seq moving forward, spanning at least kRecoverSpanMs. At the
// MIB's 20 Hz that is 150 ms of normal stream (10 Hz, the contract's floor:
// 300 ms). Commands under kRecoverMinSpacingMs after the last one counted are
// not counted, so a burst of late commands released at once is one arrival;
// one stray command never recovers.
inline constexpr uint32_t kRecoverCmds = 4;
inline constexpr uint32_t kRecoverSpanMs = 150;
inline constexpr uint32_t kRecoverMinSpacingMs = 25;
// Flapping: more than kSoftFlapMax soft timeouts begun inside kSoftFlapWindowMs
// and the next one latches like the hard timeout, so a marginal link cannot
// stop-start the chair indefinitely.
inline constexpr uint32_t kSoftFlapMax = 5;
inline constexpr uint32_t kSoftFlapWindowMs = 60000;
// A soft timeout still holding this long after it began is reported to the MIB
// as FAULT(WATCHDOG) (MotorState only; the board still recovers by itself).
// Today's MIB stops both wheels when either reports FAULT and only then, so
// this bounds how long it can drive one wheel while the other holds. 1 s
// covers the MIB stalls measured on 2026-12-03 (100 to 708 ms) plus the
// recovery stream.
inline constexpr uint32_t kSoftFaultReportMs = 1000;

// Stuck wheel (D58, stuck_wheel.hpp): hall feedback, speed sub-mode only. Each
// constant's off value (in the comment, and what every other profile uses)
// restores the behaviour before D58 exactly. hub20 values as driven on the
// chair on 2026-12-08 (a handful of twists on one floor, not a tuning study).
#if defined(ATOS_MOTOR_HUB20)
// Stuck = target and setpoint above kStuckMinTargetRpm for kStuckNoStepS and
// no hall step for kStuckNoStepS. Off: 0 (never stuck: every other stuck
// constant is then inert). At the hold speed a hub wheel steps every 33 ms
// (120 steps a turn), 6 step periods in 0.20 s; any wheel turning faster than
// 2.5 rpm steps inside it (static_assert below). 0.20 s since the chair data
// of 2026-12-08 (0.30 s first): turns started too slowly. A wheel starting
// from rest needs time to cover its first 3 deg step: in the plant model
// (test_stuck_wheel.cpp) up to 0.18 s after the setpoint passed 10 rpm on a
// nearly frictionless wheel and up to 0.29 s with static friction up to
// 14 N.m, so at 0.20 s 61 of the model's 540 normal starts enter the stuck
// state (none at 0.30 s); they then reach 90 % of the command 0.12 s sooner
// to 0.23 s later than before, peak at most 0.09 rad/s higher. The threshold
// is the stall guard's own kStallMinSetRpm, so "wanted" means the same to both.
inline constexpr float kStuckNoStepS = 0.20f;
inline constexpr float kStuckMinTargetRpm = 10.0f;
// Setpoint while stuck, rpm. Off: 0 (h_set keeps ramping to the command).
// Above kStallMinSetRpm (10) so the stall guard still sees motion wanted.
inline constexpr float kStuckHoldRpm = 15.0f;
// Integrator ramp while stuck, A/s. Off: 0 (it integrates Ki x error). From 0
// it reaches kStuckIntegAmps (20 A) in 0.8 s; 25 A/s since the chair data of
// 2026-12-08 (10 A/s first: 1.7 s to the 17 A the left wheel needed). Before D58, with Ki 0.6
// A/rpm-s (hall_gains_for_axis, both wheels), a stuck wheel's integrator grew at 0.6 x error: 9 A/s
// at a 15 rpm error (20 A at 2.2 s, the 30 A clamp at 3.3 s), 6.3 to 10.6 A/s at the 1.1 to 1.85
// rad/s twist commands of 2026-12-07 (30 A at 2.8 to 4.8 s), and the 30 A clamp in 0.9 s once the
// error ramps to the 120 rpm error clamp on a large command.
inline constexpr float kStuckRampApS = 25.0f;
// Integrator clamp while stuck, A (min with the ceiling in force, so never
// above it). Off: 0 (the ceiling, as for a moving wheel). 20 A (D59, fw
// 0.4.27), down from 25 A in 0.4.26. The 0.4.26 clamp bounded only the
// integrator: while stuck iq is Kp x (hold error) + this clamp, so on the
// chair (2026-12-08) breakaways still took 17.9 to 29.5 A of iq and the left
// wheel reached the 30 A ceiling (iq 30.0 A, integrator 24.3 A) just before
// the supply's 15 A limit tripped. kDriveMaxAmps (22 A) now bounds the total;
// at 20 A the integrator leaves the proportional term 2 A of headroom under it
// at the 15 rpm hold. Chair breakaways measured with the 20 A clamp (6095f5f):
// integrator 19.6 A / iq 26.9 A and 20.0 A / 25.0 A on the left wheel (those
// now stall-trip), 11.6 to 12.8 A / 20.6 to 20.7 A otherwise (those still
// break away). A stall trip with the integrator at this clamp (PACE?stuck
// "trip") says the wheel needed more than the ceiling allows. I^2t: 22 A for
// the 3 s stall window uses (22^2 - 15^2) x 3 = 777 A^2s, 58 % of the
// 1350 A^2s budget, so the ceiling does not fold inside the window.
inline constexpr float kStuckIntegAmps = 20.0f;
// Integrator kept at a breakaway (and when the command drops or reverses while
// stuck), once. Off: 1.
inline constexpr float kBreakawayKeep = 0.7f;
// Net hall steps past where the wheel stuck, in the commanded direction, that
// count as a breakaway. Above the stall guard's 2-step "no motion" tolerance,
// so a blocked wheel with compliance (tyre on a curb, a hand on the rim) that
// steps +-1 or +-2 as the current rises and falls stays stuck, and the guard's
// window is never broken by a bleed. Off: 1 (the first step).
inline constexpr int kStuckBreakSteps = 3;
// Overshoot limiter (D58b, stuck::overshoot_cap), hall speed sub-mode: driving
// torque is untouched up to h_set + this band and falls to zero at h_set +
// 2 x band; torque against motion is never touched. Off: 0. 4 rpm: the 2 Hz
// hall PLL's ripple at a steady 5 to 20 rpm is at most 1.7 rpm peak to peak
// in the model, with a 15 % hall placement error on each boundary (under
// 1 rpm at 10 to 20 rpm), and it overshoots a 0 -> 15 rpm step by 0.8 rpm,
// so a wheel tracking its setpoint stays inside the first band. Off (0) on
// hub20 since image c: it did not help in the model. In the model
// it trims the peak of 131 of 540 normal starts (never raises one) and does
// not reduce the breakaway lurch: the 2 Hz estimate lags the wheel by about
// 0.1 s, longer than the lurch takes to build.
inline constexpr float kOvershootBandRpm = 0.0f;
// Stall guard window, FOC ticks at 20 kHz. Off: 40000 (2 s).
inline constexpr int kStallTicks = 60000;
// A STALL fault clears itself to DISARMED once the master has disarmed the
// wheel (a DISARMED or ESTOP request) for this long, fresh. An ARMED stop
// does not count: the MIB keeps the wheels ARMED at rest in its autonomy
// states, and a clear there would re-arm the wheel with no operator action.
// Off: 0 (latched until a CLEAR_FAULT, as before).
inline constexpr uint32_t kStallAutoClearMs = 1000;
// The kStallLatchCount-th stall inside kStallLatchWindowMs latches for real.
// Off: 1 (every stall latches; same as kStallAutoClearMs 0).
inline constexpr uint32_t kStallLatchCount = 3;
inline constexpr uint32_t kStallLatchWindowMs = 60000;
#else
inline constexpr float kStuckNoStepS = 0.0f;
inline constexpr float kStuckMinTargetRpm = 10.0f;
inline constexpr float kStuckHoldRpm = 0.0f;
inline constexpr float kStuckRampApS = 0.0f;
inline constexpr float kStuckIntegAmps = 0.0f;
inline constexpr float kBreakawayKeep = 1.0f;
inline constexpr int kStuckBreakSteps = 1;
inline constexpr float kOvershootBandRpm = 0.0f;
inline constexpr int kStallTicks = 40000;
inline constexpr uint32_t kStallAutoClearMs = 0;
inline constexpr uint32_t kStallLatchCount = 1;
inline constexpr uint32_t kStallLatchWindowMs = 60000;
#endif
// A wheel turning at the hold speed steps at least 3 times inside kStuckNoStepS
// (hub20: 15 rpm x 120 steps a turn = 30 steps/s, 33 ms each, against 200 ms).
static_assert(kStuckNoStepS == 0.0f || kStuckHoldRpm == 0.0f ||
                  kStuckNoStepS >= 3.0f * 60.0f / (kStuckHoldRpm * 6.0f * (float)kPolePairs),
              "kStuckNoStepS must cover several hall steps at the hold speed");
static_assert(kStuckHoldRpm == 0.0f || kStuckHoldRpm > kStuckMinTargetRpm,
              "the hold speed must stay above the stall guard's kStallMinSetRpm");
static_assert(kStuckBreakSteps >= 1, "a breakaway needs at least one step");
static_assert(kStallLatchCount >= 1 && kStallLatchCount <= 8, "stuck::kMaxLatchCount");

// MotorTuning bounds (D37). The wire carries SI (A per rad/s, A per rad, Hz);
// the loop runs in A/rpm. Anything a MotorTuning asks for is clamped into
// these, so a typo on the MIB cannot make the speed loop unstable or the
// tracking loop useless. The upper bounds are 8x the rover's hall defaults
// (0.25 A/rpm, 0.5 A/rpm-s); the PLL range is HallDrive's own. Both gains go
// to 0: switching a term off is a tune, not a typo (a negative on the wire).
inline constexpr float kTuneKpMinRpm = 0.0f, kTuneKpMaxRpm = 2.0f; // A/rpm
inline constexpr float kTuneKiMinRpm = 0.0f, kTuneKiMaxRpm = 4.0f;   // A/rpm-s
inline constexpr float kTunePllMinHz = 0.5f, kTunePllMaxHz = 50.0f;

// Firmware version reported in MotorState (major<<24 | minor<<16 | patch).
// cppcheck-suppress badBitmaskCheck ; major 0 spelled out on purpose
inline constexpr uint32_t kFwVersion = (0u << 24) | (4u << 16) | 27u;

// Conversions.
inline constexpr float kPi = 3.14159265358979f;
inline constexpr float kRpmToRadS = 2.0f * kPi / 60.0f;
inline constexpr float kRadSToRpm = 60.0f / (2.0f * kPi);
inline constexpr float kRadToDeg = 180.0f / kPi;
inline constexpr float kDegToRad = kPi / 180.0f;

} // namespace motor
