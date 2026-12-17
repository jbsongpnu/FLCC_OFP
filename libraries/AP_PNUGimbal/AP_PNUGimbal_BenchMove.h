#pragma once

// PNU : TEMPORARY C2-B BENCH MOVEMENT PROFILE.  DELETE THIS FILE AFTER THE BENCH TEST.
//
// GIMBAL-001 stage C2-B.  This is a TEMPORARY COMMAND SOURCE and nothing else.  It
// exists to drive one fixed, known trajectory into the existing PNUGimbal command path
// so that the stage 2 supervision can be exercised against a MOVING axis, which a
// stationary command can never do.
//
// WHAT IT IS NOT: it is not stabilisation, not homing, not a mount interface, and not a
// step towards any of them.  The eventual command source is AP_Mount, which already
// calls AP_PNUGimbal_Backend::set_target() from AP_Mount_PNUGimbal::update().  This
// class writes the SAME quantity through the SAME seam, so replacing it later removes a
// source and adds a source - it does not touch command limiting, Pos-Vel encoding, CAN
// transmission, feedback handling or supervision, none of which know it exists.
//
// HOW TO BUILD IT:
//
//     ./waf configure --board sitl --define PNU_GIMBAL_BENCH_MOVE=1
//     ./waf copter
//
// STATUS, 2026-12-16: THIS IS A RETAINED ENGINEERING FACILITY, not a temporary fixture.
// It stays in the tree, off by default, on the SAR BenchDebug precedent - per-axis gain
// tuning needs it again whenever a drive is replaced, gains are revised or the structure
// is changed, and rebuilding a deleted fixture from a changelog entry is how a tuning
// campaign loses its baseline.  Tools/pnu/test_procedures/C2B_bench_builds.md documents
// the six supported configurations.  The removal procedure below stays accurate, and is
// no longer the plan.
//
// HOW TO REMOVE IT, if that ever changes:
//
//   1. delete this file and AP_PNUGimbal_BenchMove.cpp if one has been added,
//   2. delete the four #if PNU_GIMBAL_BENCH_MOVE blocks in AP_PNUGimbal_Backend.cpp -
//      the member, the start on C2B_READY entry, the target override and the phase
//      report - and the two in AP_PNUGimbal_Backend.h,
//   3. delete the #include of this header from AP_PNUGimbal_Backend.h and from
//      tests/test_pnugimbal_backend.cpp,
//   4. delete the B-series and Q-series tests from tests/test_pnugimbal_backend.cpp.
//
// Nothing else in the driver refers to it.

#include "AP_PNUGimbal_config.h"
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Math/AP_Math.h>

// DEFAULT 0, AND THE WHOLE FEATURE IS BEHIND IT.  A production build does not merely
// leave this unused - every method here is inline and nothing instantiates the class, so
// no code is emitted at all.  Verified with arm-none-eabi-nm on the CubeOrangePlus
// binary: no AP_PNUGimbal_BenchProfile symbol of any kind.
#ifndef PNU_GIMBAL_BENCH_MOVE
#define PNU_GIMBAL_BENCH_MOVE 0
#endif

// Selects the Roll-only single-cycle preliminary profile instead of the committed
// three-axis one.  See AP_PNUGimbal_BenchProfile::SLOTS.  It changes WHICH profile runs
// and nothing about whether it reaches a motor.
#ifndef PNU_GIMBAL_BENCH_ROLL_ONLY
#define PNU_GIMBAL_BENCH_ROLL_ONLY 0
#endif
#ifndef PNU_GIMBAL_BENCH_YAW_ONLY
#define PNU_GIMBAL_BENCH_YAW_ONLY 0
#endif
#ifndef PNU_GIMBAL_BENCH_PITCH_ONLY
#define PNU_GIMBAL_BENCH_PITCH_ONLY 0
#endif

// WHICH WAY THE OFFSET COSINE TRAVELS, default positive (0 -> +10 -> 0).  Set to 1 for
// the negative sweep (0 -> -10 -> 0).  Compile time and not a parameter, for the same
// reason the axis is: an operator choosing at runtime which way a bench axis travels is
// the thing this architecture exists to avoid.  It selects WHICH profile runs and
// authorises nothing - PNU_GIMBAL_BENCH_OUTPUT below still decides whether any of it
// reaches a motor.
#ifndef PNU_GIMBAL_BENCH_NEGATIVE
#define PNU_GIMBAL_BENCH_NEGATIVE 0
#endif

// EXACTLY ONE AXIS, OR ALL THREE.  The selectors pick WHICH axis the single-axis profile
// moves; they are not additive and asking for two is a configuration mistake, not a
// two-axis profile, so it stops the build rather than silently running one of them.
#define PNU_GIMBAL_BENCH_SINGLE (PNU_GIMBAL_BENCH_ROLL_ONLY + \
                                 PNU_GIMBAL_BENCH_YAW_ONLY + \
                                 PNU_GIMBAL_BENCH_PITCH_ONLY)
#if PNU_GIMBAL_BENCH_SINGLE > 1
#error "choose at most one of PNU_GIMBAL_BENCH_ROLL_ONLY, _YAW_ONLY, _PITCH_ONLY"
#endif

// HARDWARE MOVEMENT AUTHORISATION - the reviewed change of 2026-12-16.
//
// Until this change, output was ANDed with the board being SITL and no configuration of
// any hardware board could authorise a nonzero command.  The physical prerequisites are
// now confirmed by the operator - mechanical clearance on all three axes, equipment
// support, and an independent motor-power disconnect - so ONE named macro, default 0,
// now opens it on hardware as well.
//
// WHAT HAS NOT CHANGED, and must not:
//
//   * PNU_GIMBAL_BENCH_MOVE=1 ALONE IS STILL A DRY RUN ON HARDWARE.  That is the exact
//     build verified on 2026-12-16 in 01_S1_RollOnly.bin - profile, sequencing, settling,
//     reporting and supervision all running with the wire carrying zero - and it stays
//     bit-for-bit that build.  Nothing that was safe yesterday became movable today.
//   * The production build is untouched: neither macro set, output 0.
//   * Every RUNTIME prerequisite still applies and none is bypassed here.  GMOV must be
//     1, GZRO must have confirmed all three axes, the session reference must be valid,
//     mount targets stay refused, the arming restrictions stand, and the whole of stage 2
//     supervision - tracking error, envelope, wrong-way, overrun, freshness, settling -
//     runs exactly as before.  This macro decides whether a computed angle is allowed to
//     leave the FC.  It decides nothing else.
//
// WHAT THIS DOES NOT ESTABLISH.  GIMBAL-006 is OPEN.  There is no verified continuous
// torque limit, TMAX is an encoding range, PVEL is not a verified shaft-speed bound, and
// the effort/stall helper is detection wired to nothing.  Every supervision threshold is
// provisional and none is a hardware acceptance criterion.  A firmware that CAN move is
// not a firmware that is SAFE to move: the independent protection and the physical bench
// conditions are verified by the operator before energising, not by this file.
//
//   ./waf configure --board CubeOrangePlus --define PNU_GIMBAL_BENCH_MOVE=1
//                                          --define PNU_GIMBAL_BENCH_HW_MOVE=1
//                                          --define PNU_GIMBAL_BENCH_ROLL_ONLY=1
//
// REMOVAL.  Rebuild without the defines for the dry-run or production firmware; see the
// header of this file for deleting the facility outright.
#ifndef PNU_GIMBAL_BENCH_HW_MOVE
#define PNU_GIMBAL_BENCH_HW_MOVE 0
#endif

// STILL NOT OVERRIDABLE AS A SINGLE FLAG.  PNU_GIMBAL_BENCH_OUTPUT remains DERIVED and
// defining it externally is still a compile error, so the authorisation cannot be reached
// by one stray define: it takes TWO deliberate macros, and the one that matters is named
// for exactly what it does.
#ifdef PNU_GIMBAL_BENCH_OUTPUT
#error "PNU_GIMBAL_BENCH_OUTPUT is derived and must not be defined externally"
#endif

// HW_MOVE without MOVE is a mistake, not a shortcut: there would be no profile to emit.
#if PNU_GIMBAL_BENCH_HW_MOVE && !PNU_GIMBAL_BENCH_MOVE
#error "PNU_GIMBAL_BENCH_HW_MOVE needs PNU_GIMBAL_BENCH_MOVE=1"
#endif

// SITL keeps its authorisation from the board alone, so every existing SITL test and
// every existing SITL run is unaffected by this change.
#if PNU_GIMBAL_BENCH_MOVE && (PNU_GIMBAL_BENCH_HW_MOVE || (CONFIG_HAL_BOARD == HAL_BOARD_SITL))
#define PNU_GIMBAL_BENCH_OUTPUT 1
#else
#define PNU_GIMBAL_BENCH_OUTPUT 0
#endif

// The belt to that brace, rewritten for what is now true: output on a non-SITL board is
// reachable ONLY through PNU_GIMBAL_BENCH_HW_MOVE.  If the arithmetic above ever drifts
// so that a hardware build could reach 1 by any other route, the build stops here rather
// than producing a firmware that moves.
#if PNU_GIMBAL_BENCH_OUTPUT && (CONFIG_HAL_BOARD != HAL_BOARD_SITL) && !PNU_GIMBAL_BENCH_HW_MOVE
#error "hardware bench movement requires PNU_GIMBAL_BENCH_HW_MOVE"
#endif

// The generator itself is compiled unconditionally so that it can be unit tested without
// a special build.  It holds no reference to the backend and touches no hardware; it is
// a clock-driven function from (time, SLEW) to three angles.
class AP_PNUGimbal_BenchProfile {
public:
    // FIXED BENCH CONSTANTS, NOT PARAMETERS.  A parameter is a thing an operator is
    // invited to choose, and nobody has a basis for choosing any of these - they are the
    // profile this one bench test runs, and they are written here so that reading the
    // log tells you exactly what was commanded.
    // AMPLITUDE_DEG is the PEAK TRAVEL from the session zero - the furthest the command
    // ever gets - and it is what the MVENV check below is written against.  HALF_AMP_DEG
    // is the offset cosine's own amplitude, which is half of it, because the waveform is
    // lifted so that it starts and ends AT zero rather than passing through it.
    static constexpr float    AMPLITUDE_DEG = 10.0f;
    static constexpr float    HALF_AMP_DEG  = AMPLITUDE_DEG * 0.5f;

    // +1 travels 0 -> +10 -> 0; -1 travels 0 -> -10 -> 0.
    static constexpr int8_t   DIRECTION     = PNU_GIMBAL_BENCH_NEGATIVE ? -1 : +1;

    // THE ROLL-ONLY PRELIMINARY RUN, selected at COMPILE TIME and off by default, so the
    // committed three-axis profile is what a bench build produces unless somebody edits
    // the configure line.  It is not a parameter and not a request interface: an operator
    // choosing at runtime which axis moves is the thing this architecture exists to avoid.
    //
    // WHY IT EXISTS.  Nothing yet knows whether the 1.0 deg tracking bound suits this
    // hardware - P4 was stationary, so no moving lag was ever exercised, and the SITL
    // figures belong to a simulated plant that is not this drive.  Roll carries position
    // KP 53.6 against 8.04 and is the best balanced of the two gravity-loaded axes, so it
    // is the axis most likely to track.  Its result is what decides whether the softer
    // Pitch and Yaw should be commanded to move at all.
    //
    //   ./waf configure --board <board> --define PNU_GIMBAL_BENCH_MOVE=1
    //                                    --define PNU_GIMBAL_BENCH_ROLL_ONLY=1
    //
    // IT AUTHORISES NOTHING.  This selects WHICH profile runs; whether any of it reaches
    // a motor is PNU_GIMBAL_BENCH_OUTPUT above, which is derived from the board and is
    // still 0 on every hardware build.  The two are independent on purpose - this variant
    // is preparable, reviewable and testable with the movement gate shut.
    //
    // Amplitude, SLEW, PVEL, the settle interval, supervision and the trajectory
    // arithmetic are all UNCHANGED - only the cycle count and the number of slots differ.
#if PNU_GIMBAL_BENCH_SINGLE
    static constexpr uint8_t  CYCLES        = 1;
    static constexpr uint8_t  SLOTS         = 1;                        // the chosen axis alone
#else
    static constexpr uint8_t  CYCLES        = 2;
    static constexpr uint8_t  SLOTS         = AP_PNUGIMBAL_NUM_AXES;    // Roll, Yaw, Pitch
#endif

    // THE INTER-AXIS INTERVAL.  Long enough that each axis's supervision state is fully
    // quiet before the next axis starts: it exceeds the 200 ms tracking dwell by an
    // order of magnitude and equals the 2000 ms oscillation window, so no accumulator
    // carries evidence from one axis into the next. It also puts an unmistakable
    // stationary band between axes in the log, which is what makes a per-axis amplitude
    // and phase measurement possible without guessing where one profile ended.
    static constexpr uint32_t SETTLE_MS     = 2000;

    enum class Phase : uint8_t {
        IDLE     = 0,   // not started
        MOVING   = 1,   // the active axis is following its offset cosine
        SETTLING = 2,   // the active axis is commanded to zero and being watched
        DONE     = 3,   // all three complete; everything commanded to zero
        REFUSED  = 4,   // the configuration could not run the profile
        // TERMINAL, AND COMMANDED EXACTLY LIKE DONE: every axis at its approved stationary
        // target, nothing moving, no restart.  It is the end state the sequence already
        // had, reached by a failed settling check rather than by completion, so it adds a
        // new reason to stop and no new hold behaviour.  Whether the stop is ALSO a fault
        // is left to the existing stationary supervision, which is unchanged.
        FAILED   = 5,   // an axis did not settle; the sequence stopped
    };

    // What the operator is told the sequence is, so the log says which profile ran.
    static const char *order_str(void)
    {
#if PNU_GIMBAL_BENCH_ROLL_ONLY
        // UNCHANGED WORDING ON PURPOSE.  This exact string is in the hardware-tested
        // Roll-only firmware of 2026-12-16; rebuilding that build must still produce
        // that binary, so the label is not retitled now that Roll is complete.
        return "roll only, PRELIMINARY";
#elif PNU_GIMBAL_BENCH_YAW_ONLY
        return "yaw only, TUNING";
#elif PNU_GIMBAL_BENCH_PITCH_ONLY
        return "pitch only, TUNING";
#else
        return "roll-yaw-pitch";
#endif
    }

    // Which way the sweep goes, so the log says that too and not only which axis.
    // A sign rather than a word, because the start message is already near the 50-char
    // statustext chunk boundary and "0..+10 deg" says it in one character.
    static const char *dir_str(void)
    {
        return PNU_GIMBAL_BENCH_NEGATIVE ? "-" : "+";
    }

    // Roll, then Yaw, then Pitch.  One axis moves at a time; the other two are held at
    // the session-local zero throughout.  Slot 0 is Roll, so the Roll-only variant is
    // this same table stopped after one slot - no reordering and no second code path.
    static uint8_t order(uint8_t slot)
    {
#if PNU_GIMBAL_BENCH_YAW_ONLY
        (void)slot;
        return AP_PNUGIMBAL_AXIS_YAW;
#elif PNU_GIMBAL_BENCH_PITCH_ONLY
        (void)slot;
        return AP_PNUGIMBAL_AXIS_PITCH;
#else
        // Roll-only needs no case of its own: slot 0 is already Roll, so it is this
        // same table stopped after one slot.
        switch (slot) {
        case 0:  return AP_PNUGIMBAL_AXIS_ROLL;
        case 1:  return AP_PNUGIMBAL_AXIS_YAW;
        default: return AP_PNUGIMBAL_AXIS_PITCH;
        }
#endif
    }

    // T = 2*pi*sqrt(A_pk*A_half)/SLEW, which holds the PEAK COMMANDED ACCELERATION at
    // exactly what the old centred sine produced at the same SLEW.
    //
    // WHY ACCELERATION AND NOT VELOCITY.  The old profile was theta = A*sin(w*t) with
    // T = 2*pi*A/SLEW, so its peak rate was exactly SLEW and its peak acceleration was
    // A*w^2 = SLEW^2/A.  Matching the peak VELOCITY instead would have made the new
    // waveform, which travels the same 10 deg in half the sweep, accelerate harder than
    // anything the drives have been shown to follow - and acceleration is what the
    // position loop has to find torque for.  Holding alpha fixed instead:
    //
    //     w_new   = SLEW / sqrt(A_pk*A_half)
    //     alpha   = A_half*w_new^2 = SLEW^2/A_pk     <- identical to the old waveform
    //     v_peak  = A_half*w_new   = SLEW*sqrt(A_half/A_pk) = 0.7071*SLEW
    //     T_new   = 2*pi*sqrt(A_pk*A_half)/SLEW      = 0.7071*T_old
    //
    // So the sweep is 29 % quicker and 29 % gentler in peak rate, at the same peak
    // acceleration.  SLEW keeps its meaning everywhere else in the driver: this is the
    // bench profile's own reading of it and the general slew limiter is untouched.
    static float period_s(float slew_degs)
    {
        if (!isfinite(slew_degs) || !is_positive(slew_degs)) {
            return 0.0f;
        }
        return (float)M_2PI * sqrtf(AMPLITUDE_DEG * HALF_AMP_DEG) / slew_degs;
    }

    // theta(t) = DIR * A_half * (1 - cos(2*pi*t/T)).
    //
    // THE POINT OF THE OFFSET IS THE ENDPOINTS.  A centred sine is at its FASTEST where
    // it is at zero, so the old profile both started and finished at full commanded rate
    // and the finish was a step from SLEW to nothing - up to 30 deg/s of commanded
    // velocity discontinuity, which is where the stopping transient measured on Roll came
    // from.  This waveform has zero velocity at t = 0 and at t = n*T, so the trajectory
    // starts and ends with the axis already stationary and the handover to the stationary
    // zero command is continuous in position AND in rate.
    //
    // A pure function of (t, T, dir) so that both directions are testable in one build.
    static float command_deg(float t_s, float period, int8_t dir)
    {
        if (!isfinite(t_s) || !isfinite(period) || !is_positive(period)) {
            return 0.0f;
        }
        return (float)dir * HALF_AMP_DEG *
               (1.0f - cosf((float)M_2PI * t_s / period));
    }

    // Returns false and sets reason if this configuration cannot run the profile.  The
    // caller reports it; nothing is bypassed and no value is adjusted to make it fit.
    bool start(uint32_t now_ms, float slew_degs, float env_deg, const char *&reason)
    {
        if (_started) {
            // ONE SEQUENCE PER INITIALISATION SESSION.  Not restarted on completion, not
            // retried after an interruption, and not re-armed by re-entering C2B_READY.
            reason = "already run this session";
            return false;
        }
        if (!isfinite(slew_degs) || !is_positive(slew_degs)) {
            reason = "PNU_SLEW must be > 0";
            return false;
        }
        if (!isfinite(env_deg) || (fabsf(env_deg) < AMPLITUDE_DEG)) {
            // REPORTED, NOT BYPASSED AND NOT WIDENED.  The envelope is the operator's
            // statement about how far this axis may travel. A profile that does not fit
            // inside it is a configuration conflict, and the answer is to say so.
            reason = "PNU_MVENV too small for the 10 deg profile";
            return false;
        }
        _started = true;
        _period_s = period_s(slew_degs);
        _slot = 0;
        _phase = Phase::MOVING;
        _phase_ms = now_ms;
        return true;
    }

    void refuse(void) { _started = true; _phase = Phase::REFUSED; }

    // Fills target_deg with the commanded offset from the session-local zero for every
    // axis - exactly zero for all but the active one - and returns the phase.
    // @settled is the caller's settling verdict for the axis now in its settle window -
    // see AP_PNUGimbal_Backend::settle_dwell_ok().  It is read ONLY at the end of that
    // window, and ignored in every other phase.
    Phase update(uint32_t now_ms, float target_deg[AP_PNUGIMBAL_NUM_AXES], bool settled)
    {
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            target_deg[axis] = 0.0f;
        }
        switch (_phase) {
        case Phase::MOVING: {
            const float t_s = (float)(now_ms - _phase_ms) * 1.0e-3f;
            const float end_s = (float)CYCLES * _period_s;
            if (!is_positive(_period_s) || (t_s >= end_s)) {
                // EXACTLY ZERO, WRITTEN RATHER THAN EVALUATED.  1-cos(2*pi*CYCLES) is not
                // 0.0f in float arithmetic - the argument error is small but it is not
                // zero, and the end of a profile is precisely where an exact number
                // matters.  Unlike the old centred sine this is no longer a discontinuity
                // in RATE as well: the waveform is already stationary when it gets here,
                // so writing zero rather than 4e-7 deg is now the only thing this does.
                _phase = Phase::SETTLING;
                _phase_ms = now_ms;
                break;
            }
            target_deg[order(_slot)] = command_deg(t_s, _period_s, DIRECTION);
            break;
        }
        case Phase::SETTLING:
            if ((now_ms - _phase_ms) >= SETTLE_MS) {
                // THE VERDICT GATES THE ADVANCE.  Before this the slot advanced on the
                // timer alone and the settling result changed only the wording of a
                // statustext, so a failed check started the next axis anyway.  It was
                // caught one tick later by the stationary rule - but only because both
                // happen to use the same tolerance, which is an accident of two equal
                // constants and not an interlock.  An independent single-axis response
                // test must not begin with a previous axis parked away from its target.
                if (!settled) {
                    _phase = Phase::FAILED;
                    _phase_ms = now_ms;
                    break;
                }
                _slot++;
                if (_slot >= SLOTS) {
                    _phase = Phase::DONE;
                } else {
                    _phase = Phase::MOVING;
                }
                _phase_ms = now_ms;
            }
            break;
        case Phase::IDLE:
        case Phase::DONE:
        case Phase::REFUSED:
        case Phase::FAILED:
            break;
        }
        return _phase;
    }

    // True while the active axis is FOLLOWING a trajectory or still RECOVERING from
    // one.  Both are the same question for supervision: the axis has somewhere to get
    // to and has not got there yet, so a lag is 2A's business with its dwell and not the
    // hold rule's, which has no dwell at all.  The settle window is exactly the interval
    // in which a just-finished axis is still closing on zero.
    bool     axis_under_trajectory(void) const
    {
        return (_phase == Phase::MOVING) || (_phase == Phase::SETTLING);
    }

    Phase    phase(void) const      { return _phase; }
    uint8_t  slot(void) const       { return _slot; }
    uint8_t  active_axis(void) const { return order(_slot); }
    float    period(void) const     { return _period_s; }
    bool     started(void) const    { return _started; }

private:
    Phase    _phase = Phase::IDLE;
    bool     _started = false;
    uint8_t  _slot = 0;
    float    _period_s = 0.0f;
    uint32_t _phase_ms = 0;
};
