#pragma once

#include "AP_PNUGimbal_config.h"
#include "AP_PNUGimbal_BenchMove.h"

#if AP_PNUGIMBAL_ENABLED

#include <AP_PNU_CAN/AP_PNU_CAN_Backend.h>

// PNU : the gimbal layer of an AP_PNU_CAN backend.
//
// AP_PNU_CAN_Backend says what every protocol on the shared bus must do - init, update,
// claim a frame.  This layer adds what a *gimbal* must do, and it is where the mount's
// LIFECYCLE lives: whether the hardware is in a state to be pointed at all.
//
// THE LIFECYCLE IS NOT THE MOUNT MODE.  MAV_MOUNT_MODE_* says *where to point*; the State
// below says *whether the hardware can be pointed*.  RETRACT is a targeting mode - point
// at the retract angles - not "motors off".  They are orthogonal and both are needed.
//
// WHY THE STATE MACHINE IS HERE, and not in AP_Mount_PNUGimbal or AP_PNUGimbal_CubeMars:
//   - it runs in the CAN thread, where feedback actually arrives, so a fault transition is
//     immediate rather than waiting for the next 50 Hz mount tick;
//   - it survives HAL_MOUNT_ENABLED=0, which this project supports (PNU-ISSUE D13);
//   - a second motor protocol would need the same lifecycle, so it has to be protocol
//     neutral.  Everything protocol-specific is a pure virtual in the protocol-primitives
//     block below.
//
// Everything in the public interface is axis-oriented and protocol-free.  Nothing here
// mentions CAN ids, bit packing or DLCs, and nothing above this line should have to.

// How long an axis may go without feedback before it stops counting as valid.  Section 9
// of the protocol note leaves the stale-feedback policy to the application; this layer's
// policy is to invalidate, report once, and let the state machine decide what it means.
#define AP_PNUGIMBAL_FB_TIMEOUT_MS   (500U)

// How long INIT waits for every axis to come up enabled before giving up.
//
// IT IS MEASURED FROM ENTERING INIT, not from boot - _state_entered_ms, which set_state()
// stamps.  That matters once CAN_Dn_PNU_GDLY can hold the backend in STANDBY first: the
// drive still gets the full five seconds to come up after it has been spoken to.
#define AP_PNUGIMBAL_INIT_TIMEOUT_MS (5000U)

// GIMBAL-001 STAGE B - COMMISSIONING INSTRUMENTATION.  Everything in this block is off
// unless CAN_Dn_PNU_GDLY or CAN_Dn_PNU_GPRB is set, and both default to 0.
//
// The question it exists to answer: a GL60 II bench run on 2026-12-07 recorded
// tx_requests=9, tx_success=0, tx_timedout=9, rx_received=0 - nine frames, the exact
// count of three CLEAR, three ENABLE and the three DISABLE that FAULT queues, and not one
// of them acknowledged by anything.  That is consistent BOTH with a drive that had not
// finished booting 20 ms after the FC did, AND with a drive that is not on the bus at all.
// The delay separates them; nothing else here changes.

// Upper bound on CAN_Dn_PNU_GDLY, clamped in init() as well as declared in the parameter
// metadata, because a parameter range is documentation and not an enforcement.
#define AP_PNUGIMBAL_MAX_STARTUP_DELAY_MS (60000U)

// How often the repeated-ENABLE probe re-queues the universal ENABLE while in INIT.
//
// 100 ms IS A DELIBERATELY SLOW GUESS AND IS NOT A FEEDBACK RATE.  If the drive answers
// one frame per command then this sets the feedback rate too, and 10 Hz is far below what
// stabilisation or the SAR's attitude freshness budget would need - choosing that number
// is GIMBAL-001's actual job and it needs a measurement first.  What 100 ms buys here is
// that it is comfortably inside AP_PNUGIMBAL_FB_TIMEOUT_MS, so one answered probe keeps
// an axis valid, while putting only 30 frames a second on the bus.
#define AP_PNUGIMBAL_PROBE_PERIOD_MS (100U)

// How many CAN transmissions may fail, with NO successful transmission at all, before the
// probe stops.  30 is about one second of probing at the period above.
//
// This bound is the whole reason the probe is safe to leave enabled: without it, a repeated
// command into a bus with no acknowledging peer would transmit for the full INIT window
// where the un-probed driver sends six frames and stops.
#define AP_PNUGIMBAL_PROBE_MAX_TX_FAILS (30U)

// GIMBAL-001 STAGE C1 - SEQUENTIAL Pos-Vel COMMUNICATION COMMISSIONING.
//
// Stage B answered its question with a NO.  On 2026-12-07, with the CAN_H/CAN_L swap
// corrected, 150 repeated universal ENABLE commands were all acknowledged - tx_success=156,
// tx_timedout=0, ECR=0 - and the drive transmitted NOTHING: rx_received=0.  CLEAR and ENABLE
// do not make this drive talk.  An ordinary Pos-Vel command does, with no ENABLE needed.
//
// C1 is therefore a commissioning mode and not a fix.  It walks the configured axes in
// order, sends each one a Pos-Vel(0 rad, 0 rad/s) probe until that axis answers with a
// decodable frame reporting ENABLED, and then STOPS - it never reaches ALIGN or RUN, so a
// bench with one motor can prove communication without three motors being present and
// without all_axes_enabled() being weakened.
//
// Pos-Vel(0, 0) IS NOT A TORQUE-FREE FRAME.  Bench, 2026-12-07: under manual torque the
// drive generates resisting torque and holds its current position.  The speed limit bounds
// how fast the drive's internal position REFERENCE may slew, not how hard it pulls.  Do not
// describe this frame as passive, safe under load, or equivalent to disabling the drive.

// How long one axis gets, from its CLEAR going out to a frame that passes every check.
// Three of these plus the universal sends must fit inside AP_PNUGIMBAL_INIT_TIMEOUT_MS'
// worth of bench patience; at the probe period below it is ten attempts, and the probe IS
// the retry - an explicit retry count multiplying a timeout that already contains repeats
// would be counting the same thing twice.
#define AP_PNUGIMBAL_COMM_AXIS_MS    (1000U)

// GIMBAL-001 stage C1, D1.  DETECTION IS NOT VERIFICATION.  The 2026-12-07 cold-start bench
// run passed all three axes on one probe each: three frames, in about 150 ms, for a drive
// that has to answer a 100 Hz command stream in RUN.  A drive that answers once and dies
// would have passed identically, which is the one failure mode that matters.
//
// So an axis that has answered is held under probe for a sustained window and must keep
// answering.  The numbers below are a floor chosen to be cheap, not a measurement: five
// answers is one more than the cold-start run produced in total, and 500 ms is one feedback
// timeout, so an axis must survive the window that would otherwise have invalidated it.
//
// NONE OF THIS MEASURES A RATE.  A 10 Hz probe answered five times says nothing about ICD
// 14.7's 40 ms ATT_FRESH budget, which needs better than 25 Hz measured end to end.  That
// is still GIMBAL-001's open question and still blocks step 3f.
#define AP_PNUGIMBAL_COMM_VERIFY_MS     (500U)    // minimum sustained window, per axis
#define AP_PNUGIMBAL_COMM_MIN_ANSWERS   (5U)      // counted from the probing baseline
#define AP_PNUGIMBAL_COMM_MAX_AGE_MS    (250U)    // worst permitted gap: 2.5 probe periods
#define AP_PNUGIMBAL_COMM_VERIFY_MAX_MS (2000U)   // give up verifying one axis
// The whole run, from enter_commission().  Three axes may each spend AP_PNUGIMBAL_COMM_AXIS_MS
// being detected and the last may then spend AP_PNUGIMBAL_COMM_VERIFY_MAX_MS being verified,
// so this is the sum plus a tick's slack.  It exists so that no arrangement of partial
// failures can leave COMMISSION running indefinitely.
#define AP_PNUGIMBAL_COMM_TOTAL_MS      (5100U)

// GIMBAL-001 STAGE C2-A - THE NORMAL STARTUP PATH, WITHOUT INTENTIONAL MOVEMENT.
//
// C1 proved communication and then stopped in FAULT on purpose.  C2-A runs the SAME
// detection and the SAME sustained verification in INIT, and then - instead of stopping -
// seeds the command from the measured angle, holds exactly that angle for a fixed window,
// and reaches RUN still holding it.  CAN_Dn_PNU_GRUN gates all of it and defaults to 0.
//
// WHAT C2-A DELIBERATELY DOES NOT DO.  It never accepts a mount target, so it never moves
// anywhere on purpose; that is C2-B and C2-B is not written.  It refuses to run with
// homing enabled, it never zero-sets, and it reports the mount UNHEALTHY throughout, so a
// vehicle cannot arm on a bench session and an armed one aborts it.

// How fresh the measured angle must be before it may become the initial hold target.
// Two driver ticks: short enough that the shaft cannot have moved appreciably between the
// sample and the first command referencing it, long enough to be reachable within one
// probe period.
//
// IT IS NOT A RATE AND IT IS NOT ICD 14.7's 40 ms ATT_FRESH BUDGET.  It bounds the age of
// ONE sample at ONE instant.  The budget is a sustained end-to-end property, which C2-A
// measures and reports rather than asserts.
#define AP_PNUGIMBAL_SEED_MAX_AGE_MS (20U)

// How long ALIGN may wait for a sample that fresh before giving up.  One probe period
// would do on the bench; this is ten of them.
#define AP_PNUGIMBAL_ALIGN_FRESH_MS  (1000U)

// ---- GIMBAL-001 stage C2-B, STAGE 2 SUPERVISION ------------------------------------
//
// EVERY NUMBER BELOW IS PROVISIONAL AND SIMULATION-ONLY.  None is derived from a measured
// drive, and P4 cannot supply one: it was stationary, so no tracking lag was ever
// exercised and its RMS is a noise floor rather than a tracking bound.  They exist so the
// structure can be tested; they are NOT hardware acceptance criteria and must not be
// quoted as protection limits.  See ISSUES.md A23.
//
// They are compile-time constants rather than parameters on purpose - a value nothing has
// justified should not be presented to an operator as a setting.  Every helper takes its
// thresholds as ARGUMENTS, so a test supplies its own and these are only the defaults the
// production call sites use.
#define AP_PNUGIMBAL_C2B_TRACK_TOL_DEG     (1.0f)   // provisional tracking-error bound
// THE MOVING AXIS HAS ITS OWN BOUND, and this is the split of what used to be one
// constant.  Until 2026-12-17 the 1.0 deg above was applied to all three axes alike -
// to the one under a trajectory AND to the two sitting at their stationary targets -
// so raising it for bench tuning would have raised the sustained-offset bound on the
// held axes at the same time.  They are now separate numbers: this one is read only
// where relaxed[axis] is true - the axis of a powered build that is actually executing
// its trajectory - and every other case keeps 1.0 deg unchanged.
//
// WHY 3.0.  Yaw's measured equivalent lag is about 325 ms, and a lag tau produces a
// peak tracking error of roughly tau*v_peak with no instability whatever - 2.30 deg at
// SLEW = 10 on the new waveform.  The 1.0 deg bound was therefore measuring the lag and
// aborting the trial that was meant to measure it: it faulted at SLEW = 5 at 0.44 s,
// exactly where that arithmetic says it must.  This is an AUTHORISED BENCH TUNING
// BOUND and nothing else - it is not a tracking acceptance criterion, and a trial that
// merely avoids faulting has not thereby tracked well.  Evaluate the measured RMS and
// peak error on their own.
//
// IT IS UNREACHABLE IN A PRODUCTION BUILD, AND IN A DRY RUN.  It is selected by
// relaxed[], which is written only inside #if PNU_GIMBAL_BENCH_MOVE and only while the
// state is C2B_MOVING - a state a dry run never enters, because its output gate is shut
// and bench_tick() therefore never asks for it.  Without a bench profile every element is
// false on every tick and this constant is never the one selected.  RUN is untouched.
#define AP_PNUGIMBAL_C2B_MOVE_TOL_DEG      (3.0f)   // bench tuning, MOVING axis only
#define AP_PNUGIMBAL_C2B_TRACK_DWELL_MS    (200U)   // provisional sustained-error dwell
#define AP_PNUGIMBAL_C2B_HOLD_TOL_DEG      (0.5f)   // provisional C2-B stationary bound
#define AP_PNUGIMBAL_C2B_DIR_TOL_DEG       (0.25f)  // provisional wrong-direction margin
#define AP_PNUGIMBAL_C2B_OVERRUN_DEG       (0.5f)   // provisional past-the-target margin
// NOT SAR ICD ATT_FRESH, which is 40 ms end to end at a different interface for a
// different consumer.  This bounds how stale a sample may be when C2-B's own supervision
// acts on it.  Yaw's worst measured Gap in P4 was 110.009 ms, which exceeds this - that
// is the open question, not a reason to raise the number until it stops complaining.
#define AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS     (50U)
// Above the P4 stationary noise floor - worst axis RMS 0.012713 deg, position LSB
// 0.0020983 deg - so quantisation cannot manufacture a reversal.
#define AP_PNUGIMBAL_C2B_OSC_DEADBAND_DEG  (0.05f)
#define AP_PNUGIMBAL_C2B_OSC_REVERSALS     (4U)     // within the window, to call it oscillating
#define AP_PNUGIMBAL_C2B_OSC_WINDOW_MS     (2000U)
#define AP_PNUGIMBAL_C2B_OSC_GROWTH        (1.2f)   // half-cycle peak ratio counted as growth
#define AP_PNUGIMBAL_C2B_OSC_GROW_CYCLES   (3U)     // consecutive growing half-cycles

// The initial current-position hold window.  One second of commanding the angle the drive
// itself just reported, watching what the drive does with it, before anything else is
// allowed to happen.  A FIXED CONSTANT RATHER THAN A PARAMETER: it is a bench observation
// window and a parameter would cost an index for a number nobody tunes in the field.
#define AP_PNUGIMBAL_HOLD_MS         (1000U)

// How often the RUN half of the measurement reports and starts a fresh window.  The hold
// window answers "did the link survive the first second"; this answers "is it still there
// a minute later", which is a different question and the one a bench session spends its
// time on.  5 s is 500 commands per axis at the driver rate - enough for a worst-gap
// figure to mean something, short enough that an operator watching the GCS sees a problem
// while the mount is still in front of them.
#define AP_PNUGIMBAL_RUN_REPORT_MS   (5000U)

// GIMBAL-001 stage C2-A diagnostic Zero Setting, CAN_Dn_PNU_GZRO.
//
// THESE THREE ARE INITIAL ENGINEERING VALUES FOR ONE BENCH TEST, chosen by the operator
// and NOT validated against hardware.  They are compile-time rather than parameters so
// that changing them is a deliberate, reviewable act rather than a field edit between
// runs - the first hardware result is what decides whether any of them is right.
//
// TOL is the window a FRESHLY RECEIVED post-zero sample must fall in for that axis to be
// called zero-confirmed.  It is 238x the 2.0983 mdeg feedback resolution at PMAX = 1.2,
// so it tests the drive and not the encoding.
#define AP_PNUGIMBAL_ZERODIAG_TOL_DEG   (0.5f)
// DEV is the movement-abort limit, measured from the same 0.0 rad the axes were zeroed to.
// It is NOT a torque limit and NOT a verified safety limit: it bounds TRAVEL, and only
// while feedback keeps arriving.  At PVEL = 5 deg/s an axis takes 400 ms to cross it.
#define AP_PNUGIMBAL_ZERODIAG_DEV_DEG   (2.0f)
// How long all three axes get to produce fresh post-zero feedback before the run aborts.
#define AP_PNUGIMBAL_ZERODIAG_WAIT_MS   (1000U)

// The phase marker written to GHLD's Ph column, so a log holds the hold window and the RUN
// windows as separate, comparable rows rather than one running total.  INIT and ALIGN are
// deliberately absent: GCMI already carries those, measured at the 100 ms probe period
// instead of the command period, and the two are not the same measurement.
#define AP_PNUGIMBAL_RATE_PHASE_HOLD (0U)
#define AP_PNUGIMBAL_RATE_PHASE_RUN  (1U)

// SLEW LIMITER TIMING.  advance_commanded() measures the interval between its own calls
// rather than assuming AP_PNU_CAN_LOOP_HZ, so that CAN_Dn_PNU_SLEW means degrees per
// second whatever the driver thread is actually doing - PNUCAN-001.  Two bounds are
// needed around that measurement:
//
//   - the FIRST call after entering RUN has no previous call to measure an interval
//     from, so it uses the NOMINAL period.  That is what every call used before 5.1.27,
//     so it cannot be larger than an ordinary step;
//   - a measured interval is CLAMPED.  A thread that has been held off for a second must
//     not be allowed to repay the whole second in one command step: this limit exists to
//     bound how fast anything can tell a bulky payload to move, and a late loop is not a
//     reason to move it faster.  Clamping makes the mount LAG its target after a stall,
//     which is the safe direction to be wrong in.  Five nominal periods - longer than all
//     but a handful of the ticks seen in a SITL run, short enough that the largest step a
//     stall can produce is still only five ordinary ones.
#define AP_PNUGIMBAL_SLEW_DT_NOM_US  (1000000UL / AP_PNU_CAN_LOOP_HZ)
#define AP_PNUGIMBAL_SLEW_DT_MAX_US  (5UL * AP_PNUGIMBAL_SLEW_DT_NOM_US)

// HOMING: how far an axis backs off between the first approach to an endpoint and the
// reconfirm approach, as a fraction of that axis' nominal travel.  Derived rather than a
// parameter so it scales with the axis - 2% is 1.2 degrees on a 60 degree axis and 0.8 on
// a 40 degree one - and it must exceed CAN_Dn_PNU_HRTOL or the reconfirm is not a real
// second approach.  init() checks that.
#define AP_PNUGIMBAL_HOMING_BACKOFF_FRAC (0.02f)

// HOMING: slack added to every derived phase timeout, for the time a drive takes to react.
#define AP_PNUGIMBAL_HOMING_SLACK_MS     (2000U)

// GIMBAL-005a stage 5.  THE LEASH, and it is what replaces MIT's torque bound.
//
// MIT homing could state its worst case in one line: the seek carries kp = 0, so at a stop
// the torque settles at HKD * HVEL and stays there however long the axis is jammed.  A
// Pos-Vel seek has no such bound - the drive runs its own cascaded position loop, the
// commanded angle would keep advancing while the measured angle stopped, and the error, and
// with it the torque, would grow without limit.  The FC cannot cap the drive's output from
// the CAN frame in this mode at all.
//
// So the ramp is leashed to the measurement: the commanded angle may never lead the last
// valid feedback by more than this, and it advances only when a NEW feedback frame says the
// axis actually moved.  Blocked, the command stops where it is, the position error settles
// at the lead, and the torque settles with it.  That restores a bounded worst case; the
// HTRQ detector is what then ends the approach, not what makes it safe.
//
// WHY ONE DEGREE.  Two hardware numbers, from different axes and so an ORDER OF MAGNITUDE
// ESTIMATE rather than a measurement: the C2-B roll runs at SLEW 2 peaked at 0.2014 deg of
// tracking error, and reported pitch torque across 18 movement tests peaked near 0.042 Nm.
// That puts the drive near 0.2 Nm per degree of position error, so a one degree leash
// settles blocked torque in the region of the 0.2 Nm HTRQ default - the leash and the
// detector arrive at the same place, which is the property worth having. It is also ten
// times HDLT, so a leashed command still produces motion a stall detector can distinguish.
// CONFIRM ON THE BENCH BEFORE A POWERED STOP: see GIMBAL-006 and the stage 5 hardware list.
#define AP_PNUGIMBAL_HOMING_LEAD_DEG     (1.0f)

// GIMBAL-005a stage 5 rev 2, A30.  THE DIRECTIONAL TRAVEL PREREQUISITE.  In Pos-Vel the
// angle-only dwell may accept a stop only once the axis has actually gone somewhere in the
// direction it was told to go, since this phase started.
//
// WHY A THRESHOLD AT ALL, AND WHY THIS ONE.  HRTOL is the distance two approaches to the
// same stop may differ by and still be called the same stop, so it is already this
// project's statement of "far enough apart to be a real difference in position" - and
// init() ALREADY refuses a configuration in which it is not smaller than the backoff
// distance, which is the shortest travel any seek phase legitimately makes.  So reusing it
// costs no parameter and cannot make a RESEEK impossible to satisfy.  At the shipped
// defaults it is 0.5 deg against a 1.2 deg roll backoff and a 0.8 deg yaw backoff, and
// five times the 0.1 deg HDLT the dwell judges movement by.
//
// The hardware false endpoint of 2026-12-18 travelled 0.049 deg - a tenth of this.
//
// A31.  THE PREREQUISITE COVERS THE TORQUE PATH TOO.  A30 gated the dwell alone and left
// torque as independent evidence; the same day, pitch entered SEEK_CCW still pressed on the
// CW stop at 0.2076 Nm and five FRESH samples of that residual contact confirmed HTRQ about
// 50 ms later, with the axis stationary, so the CW stop was accepted as the CCW endpoint.
// Torque at the stop being left is evidence about THAT stop.  Neither path may accept until
// the axis has gone somewhere, and the torque evidence is dropped when the gate opens.
#define AP_PNUGIMBAL_HOMING_TRAVEL_THRESH(reconfirm_rad) (reconfirm_rad)

// GIMBAL-005a stage 5 rev 2, A30.  HOW LONG AN AXIS MAY TAKE TO SET OFF.  Reversing away
// from a loaded stop is not instant: the leash has to build before the drive sees the full
// commanded error, and the contact has to release.  Waiting for the sweep timeout instead
// would leave a genuinely blocked axis pushing for a minute - 62 s on a 60 deg axis at
// HVEL 2 - so the start of a phase gets its own, much shorter, bound.
//
// EVERY TERM IS AN EXISTING QUANTITY, none of them invented here:
//   - lead/HVEL      the time the leashed ramp needs to reach full commanded error
//   - 2 x HSTL       twice the dwell that would otherwise mis-fire, so a reversal slower
//                    than the dwell is normal rather than fatal - the 2026-12-18 hardware
//                    was stationary for at least the whole 1000 ms dwell
//   - SLACK_MS       the same allowance the sweep timeout already carries
// At the shipped defaults with HVEL 2 that is 500 + 2000 + 2000 = 4500 ms, about 7% of the
// sweep timeout, and it scales with the operator's own HVEL and HSTL rather than fixing a
// number that only suits one of them.
//
// NOT VALIDATED ON HARDWARE.  The one recorded reversal was cut short by the defect this
// bound exists to catch, so its true duration is unknown and 4500 ms is a margin over a
// lower bound, not over a measurement.  See GIMBAL-006 and the stage 5 hardware list.

// GIMBAL-005a stage 5.  Five DISTINCT fresh feedback samples confirm a torque threshold,
// decided by PNU 2026-12-17.  A fixed constant, not a parameter: it is the shape of the
// evidence, not a tuning knob.  At the roughly 100 Hz the drives answer, five samples is
// about 50 ms - against the 0.183 Nm/s rise rate seen in the one recorded blocked-axis
// event, under 0.01 Nm of overshoot past the threshold.  The existing 1000 ms HSTL dwell
// is NOT used for this: a second of continued contact at that rate would add 0.183 Nm.
#define AP_PNUGIMBAL_TORQUE_CONFIRM_SAMPLES (5U)

// GIMBAL-005a stage 5.  How long a released contact has to fall back below HTRQ before the
// release is called failed.  Derived from the confirm count rather than guessed: the same
// five samples that confirmed the contact, with the slack a drive needs to react.
#define AP_PNUGIMBAL_RELEASE_MS          (500U)

// GIMBAL-005a stage 5.  Trim is re-read at about 2 Hz, per PNU.  Parameter reads are cheap,
// but the degree-to-radian conversion and the change detection are not free at the loop
// rate, and a trim that updated per tick would also sidestep the slew limiter's job of
// keeping the change gradual.
#define AP_PNUGIMBAL_TRIM_REFRESH_MS     (500U)

// GIMB LOGGING RATE, as a divisor of the driver tick.  2 gives 50 Hz per axis, which is
// above the 25 Hz that step 3f's 40 ms ATT_FRESH budget would need and well above any
// feedback rate the fake has been run at.  It is a CONSTANT and not a parameter by
// decision D2 of the stage 1 design: the only time anybody changes it is commissioning,
// and a parameter would cost an index and a reboot for that.
//
// It is a divisor rather than a period so that the rows land on the same ticks as the
// transmit, which is what makes Cmd meaningful - see note_position_sent().
#define AP_PNUGIMBAL_LOG_DIVISOR     (AP_PNU_CAN_LOOP_HZ / 50U)

// GTMP is a SLOW record and deliberately not part of GIMB.  Drive temperature changes on a
// thermal time constant, so 1 Hz says everything 50 Hz would and costs a fiftieth of it.
#define AP_PNUGIMBAL_TEMP_LOG_DIVISOR (AP_PNU_CAN_LOOP_HZ / 1U)

// Rate limit for this layer's warnings.  Deliberately one limiter per cause: a 2026-10-14
// lesson from the camera path is that several permanent warnings sharing one limiter crowd
// out genuine faults.
#define AP_PNUGIMBAL_WARN_MS         (10000U)

// One axis command.  This is a superset: each protocol, and each control mode within a
// protocol, uses the subset it understands and ignores the rest.
struct AP_PNUGimbal_Target {
    float position_rad = 0.0f;      // target angle
    float velocity_rads = 0.0f;     // target angular rate, or a speed limit
    float kp = 0.0f;                // stiffness, impedance-style modes only
    float kd = 0.0f;                // damping, impedance-style modes only
    float torque_nm = 0.0f;         // feed-forward torque
};

// One axis' most recent decoded feedback.
struct AP_PNUGimbal_Feedback {
    float position_rad = 0.0f;
    float velocity_rads = 0.0f;
    float torque_nm = 0.0f;
    int8_t driver_temp_c = 0;
    int8_t motor_temp_c = 0;
    uint8_t status = 0;             // raw protocol status code, NOT normalised
    uint32_t last_update_ms = 0;    // AP_HAL::millis() of the frame this came from
    uint32_t frame_cnt = 0;         // feedback frames accepted for this axis
    bool valid = false;             // false until the axis has reported at least once
};

class AP_PNUGimbal_Backend : public AP_PNU_CAN_Backend {
public:
    using AP_PNU_CAN_Backend::AP_PNU_CAN_Backend;

    CLASS_NO_COPY(AP_PNUGimbal_Backend);

    // THE NUMBERING IS LOAD-BEARING.  GIMB's St column logs the raw value, so 0 to 5 are
    // fixed by every log already recorded and STANDBY is appended rather than inserted in
    // the position it occupies in time.  Read St == 6 as "before INIT", not "after FAULT".
    enum class State : uint8_t {
        INIT        = 0,    // clearing faults, enabling, waiting for all axes
        HOMING      = 1,    // the Appendix 1 endpoint search - step 1d, CAN_Dn_PNU_HOME
        ALIGN       = 2,    // seed the command from the measured angle
        RUN         = 3,    // normal operation; mount targets accepted
        MAINTENANCE = 4,    // FC off the bus so a PC can configure a motor over UART
        FAULT       = 5,    // motors disabled; operator must clear
        STANDBY     = 6,    // CAN_Dn_PNU_GDLY: nothing queued, nothing transmitted
        COMMISSION  = 7,    // CAN_Dn_PNU_GCMI: GIMBAL-001 stage C1, never reaches RUN
        // APPENDED for the same reason STANDBY and COMMISSION were: GIMB's St column logs
        // the raw value and 0-7 are fixed by every log already recorded on hardware.  It
        // sits between ALIGN and RUN in time and at the end of the enumeration on the wire.
        HOLD        = 8,    // CAN_Dn_PNU_GRUN: GIMBAL-001 stage C2-A initial hold window
        // APPENDED AGAIN, same reason: 0-8 are fixed by every log recorded on hardware,
        // including the seven P4 runs.  GIMB's St column logs the raw value, so these two
        // may only ever be added at the end - see ISSUES.md A20 for the logs that depend
        // on it.
        C2B_READY   = 9,    // CAN_Dn_PNU_GMOV: holding the approved stationary target
        C2B_MOVING  = 10,   // reserved for stage 2.  UNREACHABLE in stage 1 - see
                            //   c2b_movement_permitted(), which returns false always
    };

    // GIMBAL-001 stage C1, per axis.  COMM_DETECTED is DELIBERATELY NOT a health state:
    // it says one frame passed every check, and nothing about sustained feedback, about
    // mechanical homing, or about readiness to fly.  check_feedback_timeout() can take an
    // axis' validity away again 500 ms later and C1 treats that as a failure.
    enum class CommState : uint8_t {
        IDLE     = 0,   // not reached yet
        CLEARING = 1,   // CLEAR queued, waiting for it to leave the mailbox
        ENABLING = 2,   // ENABLE queued, waiting for it to leave the mailbox
        PROBING  = 3,   // Pos-Vel probes going out, waiting for an answer
        DETECTED = 4,   // one frame passed every check; this axis joins the probe set
        FAILED   = 5,   // the per-axis budget ran out, or the axis went quiet again
        // APPENDED, like State::STANDBY and State::COMMISSION before it: GCMI's CSt column
        // logs the raw value and 0-5 are fixed by every commissioning log already recorded
        // on hardware.  DETECTED now means "detected, under sustained probe"; VERIFIED is
        // the only value C1 will complete on.
        VERIFIED = 6,   // sustained: enough answers, long enough, with no gap and no fault
    };
    static const char *comm_state_str(CommState state);

    // Why a commissioning tick decided what it did.  Pure, and reported through a return
    // value rather than a statustext, so the policy is testable in a binary with no GCS.
    enum class CommVerdict : uint8_t {
        WAIT           = 0,
        DETECTED       = 1,
        FAILED_FAULT   = 2,   // the drive reported a fault code - Appendix 1 item 6
        FAILED_STATUS  = 3,   // frames arrived, none of them ever said ENABLED
        FAILED_SILENT  = 4,   // the budget ran out with no frame at all
    };

    // GIMBAL-001 stage C1, D1.  The SECOND judgement, on an axis that has already been
    // detected and is now being held under probe.  Separate from comm_judge() rather than
    // folded into it because the two ask different questions of different evidence:
    // detection asks "did anything answer", verification asks "did it keep answering, fast
    // enough, without ever reporting anything but enabled".
    enum class VerifyVerdict : uint8_t {
        WAIT            = 0,
        VERIFIED        = 1,
        // A BACKSTOP, NOT THE USUAL PATH.  AP_PNUGIMBAL_COMM_MAX_AGE_MS is deliberately
        // tighter than AP_PNUGIMBAL_FB_TIMEOUT_MS, so a drive that simply stops answering
        // trips FAILED_GAP first and this never fires - which is the point of having the
        // tighter bound.  It is kept because the two are different diagnoses and the
        // constants above are a provisional floor, not a measurement.
        FAILED_QUIET    = 2,   // feedback.valid went away - the 500 ms timeout won
        FAILED_STATUS   = 3,   // it answered, but stopped saying ENABLED, or reported a fault
        FAILED_GAP      = 4,   // it answered, but at some point went stale beyond the bound
        FAILED_SLOW     = 5,   // the window expired without enough answers
    };

    // GIMBAL-001 stage C2-A.  What one tick of the shared detect-and-verify sequence
    // decided.  It exists because C1 and C2 want the SAME sequence and DIFFERENT endings:
    // C1 ends every run in FAULT with a summary, C2 carries on into ALIGN.  Returning the
    // outcome instead of acting on it is what lets one implementation serve both.
    enum class CommOutcome : uint8_t {
        RUNNING  = 0,
        COMPLETE = 1,   // every axis VERIFIED
        FAILED   = 2,   // @reason says which axis and why
    };

    // AP_PNU_CAN_Backend.  update() and healthy() are final: the lifecycle is this
    // layer's job and a protocol backend must not be able to bypass it.
    void update(uint32_t tick) override final;
    bool healthy(void) const override final;
    const char *name(void) const override final { return "Gimbal"; }

    // ---- interface for the mount layer -------------------------------------------
    // Per-axis command, in the gimbal frame.  Clamped to the mechanical limit and
    // rejected if non-finite.  Setting a target moves nothing unless the state machine
    // has reached RUN.
    void set_target(uint8_t axis, const AP_PNUGimbal_Target &target);

    // Most recent decoded feedback for one axis.  false if that axis has never reported,
    // or has stopped reporting for longer than AP_PNUGIMBAL_FB_TIMEOUT_MS.
    bool get_feedback(uint8_t axis, AP_PNUGimbal_Feedback &feedback) const;

    State get_state(void) const { return _state; }
    static const char *state_str(State state);

    // Operator actions.  Zero-setting persistence is unspecified by the protocol note, so
    // it stays explicit and is refused where it could surprise anyone.
    void request_zero(uint8_t axis);
    void request_clear_errors(uint8_t axis);

    // The Appendix 1 endpoint search, one axis at a time in the order roll, pitch, yaw.
    // Each axis: approach one stop, back off, approach again and compare the two readings;
    // repeat the other way; validate the travel between them; move to the midpoint; settle;
    // zero; verify.  See AP_PNUGimbal_Homing.cpp.
    enum class HomingPhase : uint8_t {
        SEEK_CW     = 0,
        BACKOFF_CW  = 1,
        RESEEK_CW   = 2,
        SEEK_CCW    = 3,
        BACKOFF_CCW = 4,
        RESEEK_CCW  = 5,
        VALIDATE    = 6,
        GOTO_MID    = 7,
        SETTLE      = 8,
        ZERO        = 9,
        VERIFY      = 10,
    };
    static const char *homing_phase_str(HomingPhase phase);

    HomingPhase get_homing_phase(void) const { return _homing_phase; }
    uint8_t get_homing_axis(void) const { return _homing_axis; }

protected:

    // ---- coordinate transforms -----------------------------------------------------
    // Pure, so that the arithmetic can be tested without a vehicle and the caller cannot
    // drift from a second copy of it.  GIMBAL-005a stage 4.
    //
    //   MOUNT frame   what AP_Mount asks for; 0 is the payload's neutral attitude
    //   MOTOR frame   what the drive's encoder reports
    //   dir           +1 or -1, CAN_Dn_PNU_DRLL / DPIT / DYAW
    //   offset        THE MOTOR ENCODER ANGLE AT THE VERIFIED MECHANICAL MIDPOINT.  A
    //                 motor-frame quantity, radians here and degrees everywhere an
    //                 operator sees it.  0 when no midpoint has been established, which
    //                 makes both transforms the identity this driver had before stage 4.
    //
    //   motor = offset + dir * clamp(mount, -mech, +mech)
    //   mount = dir * (motor - offset)
    //
    // THE CLAMP IS APPLIED IN THE MOUNT FRAME AND THEN TRANSFORMED, so the permitted
    // motor interval travels with the offset: [offset - mech, offset + mech].  Clamping
    // to +-mech in the motor frame instead - which is what this driver did until stage 4 -
    // is only correct while the encoder zero IS the midpoint.
    //
    // THE OFFSET IS A POSITION TRANSLATION AND APPLIES TO NOTHING ELSE.  Angular rate and
    // torque are translation invariant; only dir applies to them.
    static float mount_to_motor(float mount_rad, float dir, float offset_rad,
                                float mech_rad);
    static float motor_to_mount(float motor_rad, float dir, float offset_rad);

    // Why the repeated-ENABLE probe must stop, or nullptr while it may carry on.
    //
    // Pure for the same reason mid_offset_acceptable() is: GCS::_singleton is nullptr in a
    // test binary, so a policy that announced itself could not be exercised off-vehicle.
    // The caller does the announcing.
    //
    // @tx_failed_delta counts BOTH kinds of failure, and they are genuinely different
    // things.  An immediate one is AP_PNU_CAN::send_frame() returning false - the
    // interface would not take the frame.  A deferred one is tx_timedout or tx_abort: the
    // interface took the frame, put it in a mailbox, and no node on the wire ever
    // acknowledged it.  Only the second kind is produced by a bus with nobody on it, which
    // is exactly the case this bound exists for, and it is invisible to send_frame().
    static const char *probe_stop_reason(bool armed, bool busoff,
                                         uint32_t tx_success_delta,
                                         uint32_t tx_failed_delta);

    // GIMBAL-001 stage C1.  One tick's judgement on the axis currently under test.
    //
    // A FRAME IS NOT A PASS.  @new_frame says a frame arrived after a probe went out;
    // @enabled says its status nibble was 0x1.  Both are required, because Q1 established
    // that this drive answers a Pos-Vel command whether or not it was ever enabled - so
    // the arrival of feedback proves communication and says nothing about control mode.
    static CommVerdict comm_judge(bool fb_valid, bool new_frame, bool enabled, bool fault,
                                  bool seen_any, uint32_t elapsed_ms, uint32_t budget_ms);

    // GIMBAL-001 stage C1, D1.  One tick's judgement on an axis under sustained probe.
    //
    // @answers is the running count of frames that passed every check, counted from the
    // probing baseline, so the frame that caused detection counts as the first of them.
    // @max_age_ms is the WORST feedback age seen since detection, not the current one: a
    // single long gap inside an otherwise healthy window is exactly the symptom a drive
    // that answers unreliably would show, and a count of frames cannot see it.
    //
    // The thresholds are the compile-time constants above rather than arguments, so that a
    // test exercises the shipped policy and not a copy of it.
    static VerifyVerdict comm_verify_judge(bool fb_valid, bool enabled, bool fault,
                                           uint32_t answers, uint32_t elapsed_ms,
                                           uint32_t max_age_ms);

    // GIMBAL-001 stage C1, D2.  Whether a zero-setting request may be accepted.  Pure and
    // reporting through @reason for the same reason mid_offset_acceptable() is: a policy
    // that announced itself could not be exercised in a binary with no GCS singleton - and
    // this one has no caller anywhere in the tree (GIMBAL-008), so a unit test is the ONLY
    // thing that can exercise it at all.
    static bool zero_allowed(State state, bool locked_by_commission, const char *&reason);

    // GIMBAL-001 stage C2-A.  Protected for the reason zero_allowed() is: both are
    // decisions the hold depends on, and both of their callers report to a ground station
    // that does not exist off-vehicle, so a unit test has to reach them directly.
    //
    // align_fresh(): every axis reporting, ENABLED, and carrying a sample young enough to
    // command against.  hold_seed_targets(): the whole of the hold's effect on what gets
    // transmitted - the measured angle, UNCLAMPED, as both target and commanded.
    bool align_fresh(uint32_t now_ms, const char *&reason) const;
    void hold_seed_targets(void);

    // Whether a proposed midpoint may be accepted.  Pure, and it reports through @reason
    // rather than a statustext so that every refusal is testable off-vehicle.
    static bool mid_offset_acceptable(State state, bool feedback_valid, bool enabled,
                                      float offset_rad, float mech_rad, float p_max_rad,
                                      const char *&reason);

    // Establish the midpoint for one axis.  STAGE 4 SHIPS THIS UNCALLED: stage 5 measures
    // the value and calls it, and until then every axis runs with an invalid offset and
    // the driver behaves exactly as it did before.
    //
    // It must be called BEFORE set_state(ALIGN), never from RUN - mid_offset_acceptable()
    // enforces that.  ALIGN then re-seeds the commanded angle from measured feedback, so
    // the new frame cannot arrive as a step: seed_commanded_from_feedback() works in the
    // motor frame and is unaffected by the offset.
    //
    // A REFUSED LATCH CHANGES NOTHING - neither the value nor the validity flag.
    //
    // A PARTIALLY LATCHED SET CANNOT MOVE ANYTHING.  While one axis holds a midpoint and
    // another does not, set_target() is still writing _axis[].target - but during HOMING
    // that target is never copied into commanded, because advance_commanded() runs only
    // in RUN and the homing routines write commanded directly.  send_motion() sends
    // commanded().  The isolation is not something stage 4 added; it is why stage 5 may
    // latch axis by axis.
    //
    // And a partial set cannot survive a failure: homing_abort() calls
    // set_state(FAULT), whose arm calls invalidate_origin(), whose clear_origin_state()
    // discards every midpoint WHATEVER _homed_this_boot says.
    bool latch_mid_offset(uint8_t axis, float offset_rad, const char *&reason);

    // GIMBAL-012.  THE OPERATING LIMIT, FROM WHAT THE MOUNT ACTUALLY MEASURED.
    //
    // MRLL/MPIT/MYAW are NOMINAL - what the operator believes the axis can do.  On
    // 2026-12-18 pitch measured 59.26 deg stop to stop, so its real half-travel is 29.63,
    // and the nominal 30 let RUN command 0.37 deg PAST the stop and hold there until RTRQ
    // faulted.  Roll was 0.20 deg out the same way and escaped only because its target
    // happened to be zero.
    //
    //     run_limit = MIN(nominal, measured_half) - MARG
    //
    // MARG is reused rather than duplicated: it already means "how far inside the
    // mechanical limit the operating limit sits", and homing already requires the measured
    // travel to be at least twice the resulting limit.  THE MARGIN IS APPLIED EXACTLY ONCE
    // - homing_travel_plausible() uses MARG to judge whether a SWEEP was big enough, which
    // is a different question asked at a different time, and neither reads the other's
    // result.
    //
    // Symmetric, and that is not an approximation: _theta_mid_rad is the arithmetic mean
    // of the two endpoints, so after the re-zero the two sides are equal BY CONSTRUCTION.
    // Storing them independently would store the same number twice.
    static bool run_limit_compute(float mech_rad, float measured_half_rad,
                                  float margin_rad, float &limit_rad);
    bool latch_run_limit(uint8_t axis, float cw_rad, float ccw_rad, const char *&reason);

    // The final clamp, in the MOTOR frame, applied in RUN only.  Homing must reach the
    // mechanical stops - that is its whole purpose - so it is not subject to this.
    float apply_run_soft_limit(uint8_t axis, float motor_rad) const;

    // True when RUN must NOT transmit: this mount has to home, and this axis has no
    // measured limit.  Falling back to the nominal one is the bug this exists to prevent.
    bool run_limit_missing(uint8_t axis) const;

    // True the FIRST time an axis is refused for a missing limit, so the protocol layer
    // can announce it without owning the latch.  A refusal repeats every tick; the
    // statustext must not.
    bool run_limit_refusal_due(uint8_t axis);

    // ---- GIMBAL-005a stage 5 ---------------------------------------------------------
    // PROTECTED rather than private for the reason the C2-B pure halves are: the gtest
    // fixture derives from this class, and the leash and the torque confirmation are the
    // two pieces that can be judged without a GCS to report to.
    // GIMBAL-005a stage 5, Pos-Vel homing.  homing_seek() and homing_hold() DISPATCH on
    // CAN_Dn_PNU_MODE so the existing MIT path is reached unchanged; the Pos-Vel halves are
    // the leashed ramp and a plain Pos-Vel command.
    void homing_seek(uint8_t axis, bool positive);
    void homing_hold(uint8_t axis, float position_rad);
    void homing_command_posvel(uint8_t axis, float position_rad, float speed_rads);
    void homing_ramp(uint8_t axis, bool positive);
    void homing_ramp_reset(uint8_t axis);
    bool homing_posvel(void) const { return _homing_posvel_mode; }
    bool homing_endpoint_reached(uint8_t axis, bool positive);

    // A30.  Has the axis travelled far enough in the commanded direction, since this phase
    // started, for a dwell at the end of it to mean anything?  Pos-Vel only; MIT keeps the
    // angle-only rule it was flown with.
    void homing_update_travel(uint8_t axis, bool positive);
    bool homing_travel_seen(void) const { return _homing_travel_seen; }
    uint32_t homing_start_timeout_ms(void) const;

    // A30.  Appendix 1 item 5's travel bounds, extracted so the SECOND endpoint can be
    // judged against the first one the moment it is proposed, instead of only after both
    // have been found and reconfirmed.  Pure: no logging, no state.
    bool homing_travel_plausible(uint8_t axis, float separation_rad,
                                 float &min_rad, float &max_rad) const;

    // True while the active homing axis is approaching a stop - the phases in which
    // contact is intended, and the only ones RTRQ supervision steps aside for.
    bool homing_in_seek(void) const {
        return (_homing_phase == HomingPhase::SEEK_CW) ||
               (_homing_phase == HomingPhase::RESEEK_CW) ||
               (_homing_phase == HomingPhase::SEEK_CCW) ||
               (_homing_phase == HomingPhase::RESEEK_CCW) ||
               (_homing_phase == HomingPhase::BACKOFF_CW) ||
               (_homing_phase == HomingPhase::BACKOFF_CCW);
    }

    // GIMBAL-005a stage 5.  True once @threshold_nm has been met or exceeded on
    // AP_PNUGIMBAL_TORQUE_CONFIRM_SAMPLES consecutive DISTINCT fresh samples for @axis.  A
    // sample that is stale, invalid or under the threshold resets the count - the evidence
    // has to be consecutive, not merely cumulative.
    bool torque_confirmed(uint8_t axis, float threshold_nm);
    void torque_confirm_reset(uint8_t axis);
    void torque_confirm_reset_all(void);

    // GIMBAL-005a stage 5.  RTRQ supervision for every state that is not an endpoint seek.
    // Returns true when it has faulted the mount.
    bool run_torque_watch(void);

    // GIMBAL-005a stage 5.  Re-read CAN_Dn_PNU_TRRL/TRPT/TRYW at about 2 Hz.
    void refresh_trim(uint32_t now_ms);

    // GIMBAL-005a stage 5.  Pos-Vel homing: the leashed ramp's commanded angle, and the
    // frame counter that gates its advance.  The ramp advances on NEW feedback only, so a
    // tick that re-reads the same frame cannot walk the command away from a blocked axis.
    // A30.  THE DIRECTIONAL TRAVEL GATE'S STATE, here rather than with the rest of the
    // phase machine because homing_update_travel() and the dwell reference it arms are the
    // pure halves a test fixture can exercise - the same reason the leash state below is
    // protected.  homing_endpoint_reached() and the phase machine itself stay private.
    // GIMBAL-012.  Measured operating limit per axis, motor frame, post-re-zero.  Latched
    // by homing as each axis finishes, cleared with the origin by clear_origin_state() -
    // the reference they are measured from dies at the same moment.
    bool _homing_enabled = false;        // CAN_Dn_PNU_HOME
    float _run_limit_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    bool _run_limit_valid[AP_PNUGIMBAL_NUM_AXES] = {};
    bool _run_limit_reported[AP_PNUGIMBAL_NUM_AXES] = {};

    float _phase_start_angle_rad = 0.0f; // angle on entering the phase, for backoff
    float _stall_ref_angle_rad = 0.0f;   // stall detector reference
    uint32_t _stall_ref_ms = 0;
    bool _homing_travel_seen = false;    // cleared on every phase change

    float _homing_ramp_rad = 0.0f;
    uint32_t _homing_ramp_fb_cnt = 0;
    bool _homing_ramp_valid = false;

    // GIMBAL-005a stage 5.  Five-distinct-sample torque confirmation, per axis.  The frame
    // counter is what makes a sample DISTINCT: re-reading one frame on a later tick is not
    // a second piece of evidence, the same reasoning homing_stalled() already uses.
    uint8_t _torque_cnt[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _torque_fb_cnt[AP_PNUGIMBAL_NUM_AXES] = {};
    bool _torque_fb_seen[AP_PNUGIMBAL_NUM_AXES] = {};

    // GIMBAL-005a stage 5.  Torque supervision thresholds and the operator trim, in the
    // units the code works in.  The trim is re-read at AP_PNUGIMBAL_TRIM_REFRESH_MS.
    bool _homing_posvel_mode = false;    // CAN_Dn_PNU_MODE == POS_VEL, read once at init
    float _homing_torque_nm = 0.0f;
    float _run_torque_nm = 0.0f;
    float _trim_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _trim_read_ms = 0;

    // PROTECTED for the stage 5 gtests, which configure a homing approach the same way
    // configure() already sets the mechanical limits.  Read once at init in production;
    // nothing outside this class writes them there.
    // homing tuning, all read once at init - see the CAN_Dn_PNU_H* parameters
    float _homing_vel_rads = 0.0f;
    float _homing_kd = 0.0f;
    float _homing_kp = 0.0f;
    uint32_t _homing_stall_ms = 0;
    float _homing_stall_delta_rad = 0.0f;
    float _homing_range_tol_rad = 0.0f;
    float _homing_reconfirm_tol_rad = 0.0f;

    // ---- protocol primitives, provided by the derived class -----------------------
    // Validate the protocol's own configuration.  Called by init() once the shared
    // parameters have been read and checked.
    virtual bool protocol_init(void) = 0;

    // Queue an enable or disable for every axis.  Queued, not sent: the driver's single
    // send_frame() is the only thing that touches the bus.
    virtual void queue_enable(bool enable) = 0;
    virtual void queue_zero(uint8_t axis) = 0;
    virtual void queue_clear_errors(uint8_t axis) = 0;

    // GIMBAL-001 stage C1 needs ONE axis enabled at a time, which queue_enable() cannot
    // express.  queue_enable(false) STAYS ALL-AXIS: set_state(FAULT) depends on disabling
    // every motor, and narrowing that would be a safety regression, not a refactor.
    virtual void queue_enable_axis(uint8_t axis, bool enable) = 0;

    // True while THIS axis still has a queued universal.  any_pending() is bus-wide and
    // cannot sequence one axis behind another.
    virtual bool axis_pending(uint8_t axis) const = 0;

    // True while any axis still has a queued command that has not gone out.  The state
    // machine uses it to know when a disable has actually reached the motors.
    virtual bool any_pending(void) const = 0;

    // Send whatever is outstanding.  Called only when allow_transmit() is true, and the
    // implementation must consult allow_motion() before sending a motion command.
    virtual void transmit(uint32_t tick) = 0;

    // Interpret a raw protocol status code.
    virtual bool status_is_enabled(uint8_t status) const = 0;
    virtual bool status_is_fault(uint8_t status) const = 0;

    // False when the protocol cannot run the Appendix 1 search safely in its current
    // configuration.  For CubeMars that means "not in MIT mode": MIT is the only mode in
    // which the host bounds the torque pushed into a hard stop, and the appendix specifies
    // it for exactly that reason.  @reason is filled in with something an operator can act
    // on.
    virtual bool homing_supported(const char *&reason) const = 0;

    // ---- for the derived class to consult ------------------------------------------
    // True when a motion command may go out: RUN, and HOMING.
    //
    // HOMING is the exception that has to be understood.  Its commands deliberately bypass
    // BOTH the mechanical clamp and the slew limit, because before the zero is found the
    // clamp is relative to wherever the mount powered up and would prevent ever reaching an
    // endpoint.  During HOMING the ONLY thing protecting the payload is the bounded
    // stiffness and torque the homing commands carry - which is why MIT mode is mandatory.
    // ---- GIMBAL-001 stage C2-B, stage 1 semantics ------------------------------------
    //
    // THE PURE HALVES, split from their reporting wrappers for the reason
    // clear_origin_state() is split from invalidate_origin(): GCS_SEND_TEXT expands to
    // gcs().send_text() and GCS::_singleton is nullptr in a test binary, so a semantic
    // that only exists inside a reporting method cannot be tested at all.  Each returns
    // whether it changed anything, which is also what makes the wrappers idempotent.
    bool c2b_establish_reference(void);
    bool c2b_clear_reference(void);

    // Establish the session reference.  Called once, from the GZRO confirmation path.
    void c2b_set_reference(void);

    // Revoke it.  Called wherever the origin is already being invalidated, so the two
    // cannot drift apart.
    void c2b_invalidate_reference(const char *reason);

    // Every condition for entering C2B_READY, read together.
    bool c2b_ready_allowed(void) const;

    // The target an axis is approved to hold.  THE ONLY reader of _c2b_hold_rad outside
    // the advance rule, and the value C2B_READY commands - which is why entering that
    // state cannot move anything: it commands what is already in force.
    float c2b_stationary_target(uint8_t axis) const;

    // The five conditions under which a completed movement may advance the approved
    // stationary target.  Returns false in stage 1 under every input, because no movement
    // can complete.  The new target is the REQUESTED one, never the measured one.
    // Run every applicable supervision function for one tick of C2B_READY and report.
    // Returns false once it has faulted, like zero_diag_watch() above it.
    // moving[] marks the axes following a trajectory.  During C2B_MOVING exactly one is
    // set; in C2B_READY none is, and the inactive axes of a move are supervised against
    // their approved stationary targets exactly as they are in READY.
    // moving[]  - the axis is under trajectory supervision: a profile is running on it
    //             OR it is in the settle window that follows one.  Suppresses the
    //             dwell-free hold check, which the settle window would otherwise trip.
    // relaxed[] - a trajectory is ACTUALLY EXECUTING on the axis.  Selects the wider
    //             bench tracking bound.  A strict subset of moving[]: it excludes the
    //             settle window and the whole of a dry run.  See A28.7.
    bool c2b_supervise(uint32_t now_ms, const bool moving[AP_PNUGIMBAL_NUM_AXES],
                       const bool relaxed[AP_PNUGIMBAL_NUM_AXES]);

#if PNU_GIMBAL_BENCH_MOVE
    // TEMPORARY, see AP_PNUGimbal_BenchMove.h.  Advances the profile and reports phase
    // changes; fills offset_deg with the commanded offset from the stationary target.
    // Returns true while a trajectory is running, which is what selects C2B_MOVING.
    bool bench_tick(uint32_t now_ms, float offset_deg[AP_PNUGIMBAL_NUM_AXES]);
#endif

    bool c2b_advance_stationary_target(uint8_t axis, float requested_rad,
                                       bool authorised, bool arrived, bool settled,
                                       bool supervision_clean, bool feedback_fresh);

    bool allow_motion(void) const {
        return (_state == State::RUN) || (_state == State::HOMING) ||
               (_state == State::HOLD) || (_state == State::C2B_READY) ||
               (_state == State::C2B_MOVING);
    }

    // GIMBAL-001 stage C2-B, THE STAGE 1 FAIL-CLOSED GATE.
    //
    // Stage 1 implements the state structure, the reference bookkeeping and the target
    // semantics.  It implements NONE of the supervision that controlled movement needs:
    // no tracking-error check, no unexpected-movement check, no oscillation detector, no
    // moving-axis freshness bound, and no torque protection of any kind - GIMBAL-006 is
    // open and nothing in this driver addresses it.
    //
    // So this returns false, always, with no parameter and no build flag that changes it.
    // C2B_MOVING is therefore unreachable in production, and every path that could start
    // a movement consults this first.  The alternative - leaving the path callable
    // because the checks are "scheduled" - is how an unsupervised movement reaches
    // hardware.  The constant is the protection.
    //
    // Unit tests drive the target bookkeeping by calling the semantic helpers directly.
    // THERE IS DELIBERATELY NO TEST HOOK THAT FLIPS THIS: a bypass compiled into
    // production firmware is the thing being prevented.
    // STILL FALSE ON EVERY BUILD THAT CAN REACH A MOTOR.  PNU_GIMBAL_BENCH_OUTPUT is
    // ANDed with the board being SITL, so this is a false constant in production and in
    // every ChibiOS build, bench or not.  See AP_PNUGimbal_BenchMove.h.
    static bool c2b_movement_permitted(void) { return PNU_GIMBAL_BENCH_OUTPUT != 0; }

    // The two states in which the C2-B supervision owns the axis.  C2-A's fixed-zero
    // watchdog is scoped out of exactly these and of nothing else.
    static bool c2b_state(State st)
    {
        return (st == State::C2B_READY) || (st == State::C2B_MOVING);
    }

    // ---- GIMBAL-001 stage C2-B, stage 2: supervision -------------------------------
    //
    // EVERY ONE OF THESE IS A PURE STATIC FUNCTION taking explicit inputs and carrying no
    // hidden state beyond the accumulator it is handed by reference.  That is deliberate
    // and it is what makes stage 2 testable at all: a supervision rule buried inside a
    // state transition could only be exercised by producing the movement it supervises,
    // and stage 2 is not allowed to produce any.  See ISSUES.md A23.
    //
    // NONE of them reports to the GCS, for the same reason mid_offset_acceptable() does
    // not: GCS::_singleton is nullptr in a test binary.  The callers report.

    // 2A.  Sustained tracking error, with a dwell measured in real time rather than in
    // samples, so a change of update rate does not change the meaning.
    //
    // THE DWELL ACCUMULATES ONLY INTERVALS BETWEEN CONSECUTIVE FRESH VIOLATING SAMPLES.
    // A stale sample breaks the chain without clearing what has accumulated, so a gap in
    // the feedback can neither complete a dwell - which it must not, because nothing was
    // observed during it - nor erase a real sustained error that straddles it.
    // An in-tolerance sample clears the accumulator outright: an intermittent excursion
    // is a transient, and transients must not add up into a fault.
    struct TrackState {
        uint32_t accum_ms = 0;      // fresh violating time accumulated
        uint32_t last_ms = 0;       // when the previous fresh violating sample arrived
        uint32_t last_cnt = 0;      // feedback.frame_cnt of that sample
        // AN EXPLICIT FLAG RATHER THAN last_ms == 0.  A sentinel that collides with a
        // legal input is a bug waiting for the input: AP_HAL::millis() really is 0 for
        // the first millisecond after boot, and a test that starts its clock at 0 - as
        // ours do - silently loses its first interval.  Found by exactly that.
        bool     armed = false;
    };
    // fb_cnt is feedback.frame_cnt: the dwell advances only when a DISTINCT sample has
    // arrived, so re-reading one measurement cannot complete it however often the driver
    // ticks.  The same counter the homing stall detector already uses.
    static bool track_error_fault(float cmd_rad, float meas_rad, bool fb_fresh,
                                  uint32_t fb_cnt, float tol_rad, uint32_t dwell_ms,
                                  uint32_t now_ms, TrackState &st);

    // 2A-dual.  HAS THE AXIS SETTLED?  The same machinery as track_error_fault() with the
    // predicate inverted: the axis must be within tol_rad of its approved stationary
    // target CONTINUOUSLY for dwell_ms, measured over distinct fresh samples.
    //
    // WHY A DWELL AND NOT A TOUCH.  Asking only "is it inside the band now", or "was it
    // ever inside during the window", passes an axis that crosses zero on its way
    // somewhere else.  A sine ending at zero crosses its target at speed, so a momentary
    // reading inside the band is exactly what an axis that has NOT settled looks like.
    //
    // THE ACCUMULATOR CLEARS ON ANY OUT-OF-TOLERANCE SAMPLE, so a non-zero accumulator is
    // always an UNBROKEN run ending at the latest sample.  Testing it at the end of the
    // settle window therefore asks "has it been in the band continuously for the last
    // dwell_ms", which is the question, and no separate latch is needed or wanted.
    //
    // STALE CLEARS THE ACCUMULATOR, which is where this DIFFERS from 2A.  2A is asking
    // whether a fault has been proven and must not convict an axis over an interval
    // nobody watched, so there it pauses.  This is asking the opposite question - whether
    // stability has been PROVEN - and a claim of continuous settling cannot be assembled
    // from fragments separated by intervals in which the axis was unobserved.  An
    // unobserved gap is not evidence of stillness, so the run restarts after it.
    //
    // THE TWO FAILURES ARE NOT THE SAME FINDING, hence the enum rather than a bool.  An
    // axis parked off target has been measured and failed; an axis whose feedback kept
    // breaking has NOT been measured, and saying it "did not settle" would assert
    // something nobody observed.  Only the first is a statement about the mechanism.
    //
    // A PREDICTION, RECORDED BEFORE THE FACT: P4 measured Yaw gaps of 110 ms against this
    // 50 ms freshness bound, so on hardware Yaw may well report NOT VERIFIED while sitting
    // mechanically still.  That is the honest outcome - the link was too broken to judge
    // the axis - and it is the reason the two reasons are reported separately.
    enum class Settle : uint8_t {
        WAITING     = 0,    // fresh and in the band, dwell not yet complete
        SETTLED     = 1,    // in the band continuously for dwell_ms, all of it observed
        OUT_OF_BAND = 2,    // MEASURED off target - a finding about the axis
        NOT_FRESH   = 3,    // feedback discontinuity - no finding about the axis at all
    };
    static Settle settle_judge(float meas_rad, float target_rad, bool fb_fresh,
                               uint32_t fb_cnt, float tol_rad, uint32_t dwell_ms,
                               uint32_t now_ms, TrackState &st);

    // 2B.  Movement inconsistent with the authorised command.  Separate from 2A because a
    // large lag and a movement in the wrong direction are different failures with
    // different causes, and collapsing them loses which one happened.
    enum class MoveVerdict : uint8_t {
        OK            = 0,
        HOLD_MOVED    = 1,      // the command was stationary and the axis was not
        WRONG_WAY     = 2,      // the axis moved against the commanded direction
        OVERRUN       = 3,      // the axis went past the final requested target
    };
    // cmd_moving says whether this axis is being commanded along a trajectory.  IT IS
    // A STATEMENT ABOUT THE STATE, NOT ABOUT cmd_step.  A smooth trajectory's
    // instantaneous step passes through zero at every extremum, so inferring "the
    // command is stationary" from one tick's step calls a moving axis stationary twice
    // per cycle - and then judges its legitimate lag against the hold tolerance.
    static MoveVerdict move_judge(float cmd_rad, float prev_cmd_rad,
                                  float meas_rad, float prev_meas_rad,
                                  float final_rad, bool fb_fresh, bool cmd_moving,
                                  float hold_tol_rad, float dir_tol_rad,
                                  float overrun_tol_rad);

    // 2C.  Whether a sample may be acted on at all.  Deliberately stricter than
    // fb.valid: validity says the link is alive, this says the datum is recent enough to
    // supervise a moving axis with.
    static bool fb_fresh_enough(bool valid, bool enabled, uint32_t age_ms,
                                uint32_t max_age_ms);

    // 2D.  The relative command envelope, measured from the session zero.  Rejects
    // non-finite input before anything else, so a bad float never reaches the comparison.
    static bool envelope_ok(float requested_rad, float zero_rad, float env_rad);

    // 2E.  Oscillation.  Counted direction reversals of the tracking error outside a
    // deadband, with the peak of each half cycle kept so growth can be told from decay.
    //
    // WHY NOT A PEAK-ERROR THRESHOLD.  The 2026-12-14 Yaw incident grew out of a period
    // that looked stable, so any rule that only asks "is the error large yet" answers no
    // until it is too late.  Reversal counting sees the character of the motion before
    // the amplitude is remarkable.
    //
    // WHY NOT A FILTER OR AN FFT.  Both need per-axis state and per-sample arithmetic
    // this driver has no budget for, on a board already carrying three axes at 100 Hz.
    // Counting sign changes with a deadband costs a compare and a branch.
    struct OscState {
        float    half_peak = 0.0f;      // largest |err| seen in the current half cycle
        float    prev_peak = 0.0f;      // and in the one before it
        int8_t   sign = 0;              // -1, 0 or +1; 0 until the error first leaves the deadband
        uint8_t  reversals = 0;
        uint8_t  growing = 0;           // consecutive half cycles whose peak grew
        uint32_t window_ms = 0;         // when the current counting window opened
    };
    enum class OscVerdict : uint8_t {
        QUIET      = 0,     // inside the deadband, or too few reversals to say anything
        OSCILLATING = 1,    // enough reversals in the window, amplitude not growing
        GROWING    = 2,     // enough reversals AND consecutive half cycles growing
    };
    static OscVerdict osc_judge(float err_rad, bool fb_fresh, float deadband_rad,
                                uint8_t reversals_needed, uint32_t window_ms,
                                float growth_ratio, uint8_t grow_cycles,
                                uint32_t now_ms, OscState &st);

    // 2F.  Effort against motion.  DETECTION ONLY, AND NOTHING CALLS IT.
    //
    // It is written and tested because the correlation it looks for - reported torque
    // sustained while measured position stops changing - is the shape of the 2026-12-14
    // failure, and because it needs no absolute torque threshold to be meaningful: both
    // of its levels are arguments.
    //
    // IT IS NOT WIRED IN, and that is not an oversight.  Choosing a torque number would
    // mean inventing one: TMAX is a feedback encoding range, reported torque is not an
    // independently verified quantity, and no bench measurement of either exists.
    // GIMBAL-006 is open and this does not close it - detecting a stall is not limiting
    // the torque that produced it.
    struct EffortState {
        uint32_t accum_ms = 0;
        uint32_t last_ms = 0;
        bool     armed = false;     // see TrackState::armed
    };
    static bool effort_stall(float torque_nm, float moved_rad, bool fb_fresh,
                             float torque_floor_nm, float motion_floor_rad,
                             uint32_t dwell_ms, uint32_t now_ms, EffortState &st);

    // True when ANYTHING may go out - a universal, a probe or a motion command.  Beside
    // allow_motion() because the two are read together and mean different things: this one
    // is about the bus being the driver's to use, that one about the payload being allowed
    // to be told to move.
    bool allow_transmit(void) const;

    // The slew-limited command for one axis - what should actually be sent, which is not
    // the same as what the mount asked for.
    const AP_PNUGimbal_Target &commanded(uint8_t axis) const { return _axis[axis].commanded; }
    bool commanded_valid(uint8_t axis) const { return _axis[axis].target_valid; }

    // ---- GIMBAL-001 stage C1, for the protocol backend's transmit() ------------------
    // True when this axis is due a commissioning probe on this tick.  GATED ON THE STATE
    // as well as on the flag, so no probe can escape once commissioning has ended - which
    // matters because the state it ends in queues an all-axis DISABLE.
    bool probe_due(uint8_t axis) const {
        if ((axis >= AP_PNUGIMBAL_NUM_AXES) || !_probe_due[axis]) {
            return false;
        }
        if (_state == State::COMMISSION) {
            return true;
        }
        // GIMBAL-001 stage C2-A.  The same probe, in the normal startup path, and only
        // while CAN_Dn_PNU_GRUN is set.  ALIGN is included because the seed has to be
        // FRESH and nothing else transmits in that state - allow_motion() is false there
        // and there is no target to send yet either.
        return _run_probe_enabled &&
               ((_state == State::INIT) || (_state == State::ALIGN));
    }

    // The protocol backend calls this ONLY after send_frame() returned true, so the count
    // is frames that reached the interface rather than frames that were prepared.
    void probe_sent(uint8_t axis);

    // Record the position a protocol backend has just put on the wire, for GIMB's Cmd
    // column.  Called ONLY after a successful send_frame(), and only by a mode that
    // carries a position field - so Cmd is "the last position actually transmitted",
    // never "the latest value prepared".  Velocity mode carries no position and must not
    // call this; GIMB then logs NaN, which is the honest answer.
    //
    // TWO LIMITS ON WHAT "TRANSMITTED" MEANS HERE.
    //   - send_frame() returning true is THE CAN INTERFACE ACCEPTING THE FRAME FOR
    //     TRANSMISSION.  It is not an acknowledgement, not arbitration success and
    //     certainly not confirmation that a motor received or acted on anything.  The
    //     GLII protocol has no acknowledgement at all (sec 3, sec 9.6).
    //   - @position_rad is the PRE-ENCODING float.  What the motor receives is the
    //     quantised field - 16 bits over +-PNU_PMAX in MIT, float32 in position/velocity -
    //     so Cmd is what the host meant, not the exact number on the wire.
    //
    // This is logging state and nothing reads it for control.
    void note_position_sent(uint8_t axis, float position_rad);

    // GIMBAL-001 stage C2-A.  The RECEIVE side of the same measurement, called by the
    // protocol backend the moment a feedback frame has been accepted and stored - which
    // is the only place the true arrival time exists.
    //
    // WHY IT CANNOT BE DONE FROM THE DRIVER TICK.  update() samples once per tick, and
    // the tick runs immediately after the RX drain that has just stamped the frame, so a
    // sampled age reads near zero whatever the inter-arrival time was.  At the 100 ms
    // probe period of C1 that error is small and the sampled age is a usable proxy; at a
    // 10 ms command period the proxy collapses entirely.  Measured in SITL, 2026-12-07:
    // a 100 Hz stream reported a worst "gap" of 1 ms.
    //
    // No locking.  rx_spin() and tx_spin() are both called from AP_PNU_CAN::loop(), so
    // this and note_position_sent() run on the same thread, in that order, every tick.
    void note_feedback_received(uint8_t axis);

    // TEST FIXTURE ACCESS, read only, and nothing in production uses them.  The window's
    // counters are read in one place on the vehicle - rate_report(), which reports to a
    // ground station - and GCS::_singleton is nullptr in a unit test binary, so without
    // plain readers the measurement cannot be checked off-vehicle at all.
    uint32_t rate_max_gap_us(uint8_t axis) const {
        return (axis < AP_PNUGIMBAL_NUM_AXES) ? _rate_max_gap_us[axis] : 0;
    }
    uint32_t rate_max_age_ms(uint8_t axis) const {
        return (axis < AP_PNUGIMBAL_NUM_AXES) ? _rate_max_age_ms[axis] : 0;
    }
    // Signed, in RADIANS, as stored.  GHLD logs it in degrees.
    float rate_max_dev_rad(uint8_t axis) const {
        return (axis < AP_PNUGIMBAL_NUM_AXES) ? _rate_max_dev_rad[axis] : 0.0f;
    }

    // GHLD's record shape, named rather than written inline at the Write() call.  A
    // dataflash record whose four descriptor strings disagree does not fail to build and
    // does not fail to log - it writes a MALFORMED record - so the one thing worth
    // testing about it is that the four stay the same length as each other and as the
    // argument list.  Naming them is what lets the test check the strings the logger
    // actually uses instead of a copy that can drift from them.
    static constexpr const char *GHLD_LABELS =
        "TimeUS,I,Ph,TX,RX,El,Gap,Age,Late,Uns,Mov,MxD,TxF";
    static constexpr const char *GHLD_UNITS = "s#---sss--dd-";
    static constexpr const char *GHLD_MULTS = "F----CFC--00-";
    static constexpr const char *GHLD_FMT   = "QBBIIIIHIIffI";

    // The hold summary's movement line, named for the same reason: a test can then check
    // the length of the string the firmware actually sends.  It carries BOTH numbers,
    // because either one alone misleads - see rate_report().
    static constexpr const char *C2_MOVED_FMT =
        "PNUGimbal: C2 %s final %+.2f deg, max %+.2f deg";

    bool rate_is_active(void) const { return _rate_active; }
    // The hold-entry reference MxD and Mov are both measured from.
    float hold_rad(uint8_t axis) const {
        return (axis < AP_PNUGIMBAL_NUM_AXES) ? _hold_rad[axis] : 0.0f;
    }

    // Protected for the same fixture: it opens a measurement window without any of the
    // state machine around it, which is what lets a test feed arrivals by hand.  The
    // production callers are enter_hold() and the RUN arm.
    void rate_open(uint32_t now_ms, uint8_t phase);

    // Discard the origin - the measured midpoint and the homed flag together.  Protected
    // beside report_axis_fault() and for the same reason: it is lifecycle state that a
    // protocol backend may have cause to invalidate, for instance on a decoded power-on
    // signature.  Nothing calls it from a protocol backend today.
    void invalidate_origin(const char *reason);

    // The clearing half of invalidate_origin(), without the statustext, returning whether
    // anything was actually discarded.  Split out because the two have DIFFERENT
    // CONDITIONS: the message is worth sending only once, but the midpoints must be
    // cleared whatever _homed_this_boot happens to say.  Gating both on the flag was a
    // real defect - a homing run that latched the roll midpoint and then aborted before
    // yaw finished would have left that midpoint behind, because _homed_this_boot is not
    // set until all three axes are done.  Found by the stage 4 gtest.
    bool clear_origin_state(void);

    // Drop to FAULT, naming the reason.  Called from a protocol backend when it decodes a
    // fault status, so the transition happens on the frame rather than a tick later.
    void report_axis_fault(uint8_t axis, const char *reason);

    bool init(void) override;

    static const char *axis_name(uint8_t axis);

    // PNU-ISSUE(D1/D10) lesson: every member carries an initialiser, inside this struct
    // as well as outside it.
    struct AxisState {
        AP_PNUGimbal_Target target;      // what the mount asked for, mechanically clamped
        AP_PNUGimbal_Target commanded;   // slew-limited; what transmit() should send
        AP_PNUGimbal_Feedback feedback;
        bool target_valid = false;       // nothing is commanded until a target arrives
        bool timeout_reported = false;
    };
    AxisState _axis[AP_PNUGIMBAL_NUM_AXES];

    // Mechanical travel bounds, radians, symmetric - the hard stops.  MNT1_*_MIN/MAX carry
    // the operating limits CAN_Dn_PNU_MARG inside these.  See set_target().
    float _mech_limit_rad[AP_PNUGIMBAL_NUM_AXES] = {};

    // How far inside the mechanical limit the operating limit sits, per side.
    float _operating_margin_rad = 0.0f;

    // THE MEASURED MECHANICAL MIDPOINT, per axis, in the MOTOR frame.
    //
    // _mid_offset_valid is a SEPARATE FLAG and not a sentinel value, because 0.0 is a
    // perfectly legitimate measured midpoint - an axis whose encoder zero really is the
    // centre of travel - and must not be confused with "never measured".
    //
    // Both are cleared together by invalidate_origin(), so an origin that is gone cannot
    // leave a stale midpoint behind it.
    float _mid_offset_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    bool _mid_offset_valid[AP_PNUGIMBAL_NUM_AXES] = {};

    // SIGN CONVENTION.  +1 or -1 per axis, from CAN_Dn_PNU_DRLL / DPIT / DYAW.
    //
    // Everything stored in this class is in the MOTOR frame - targets, commanded values,
    // feedback, homing endpoints.  The conversion to the mount's convention happens in
    // exactly two places, set_target() on the way in and get_feedback() on the way out, so
    // there is one pair of boundaries to reason about rather than a sign sprinkled through
    // the code.  The gimbal is still undergoing mechanical design changes, which is why
    // this is configuration rather than a constant.
    float _axis_dir[AP_PNUGIMBAL_NUM_AXES] = {1.0f, 1.0f, 1.0f};

    // PROTECTED RATHER THAN PRIVATE, and only these three.  The lifecycle state has a
    // public getter already, so nothing is hidden by keeping it private - but set_state()
    // announces every transition to a ground station, and GCS::_singleton is nullptr in a
    // test binary.  A derived fixture that can place the backend in a state is the only
    // way the gates below it - allow_motion(), allow_transmit(), probe_due(), healthy() -
    // can be exercised at all.  The other two are here for the same reason and no other.
    State _state = State::INIT;
    bool _run_probe_enabled = false;         // CAN_Dn_PNU_GRUN, read once in init()
    bool _zero_diag_enabled = false;         // CAN_Dn_PNU_GZRO, read once in init()
    bool _c2b_enabled = false;               // CAN_Dn_PNU_GMOV, read once in init()
    // All three axes latched; the hold targets 0.0 rad rather than the measured angle.
    // PROTECTED rather than private with the rest of the zero_diag state because
    // c2b_ready_allowed() reads it as a C2-B prerequisite and the gtest fixture has to be
    // able to drive that prerequisite - see tests/test_pnugimbal_backend.cpp.
    bool     _zero_diag_done = false;
    // Moved here for the same reason: the mount-target refusal is the property that keeps
    // C2-B from ever being commanded by the mount, and proving it needs the counter plus
    // the ability to prime the warning's rate limiter, because the statustext itself
    // cannot run in a test binary.
    uint32_t _hold_refused_cnt = 0;
    uint32_t _last_hold_refusal_ms = 0;

    // ---- GIMBAL-001 stage C2-B, stage 1: the reference and target bookkeeping --------
    //
    // FIVE QUANTITIES, DELIBERATELY NOT ONE.  Collapsing any pair of them is how a state
    // transition turns into a movement command, or how a drifting axis redefines what
    // "correct" means.  See Tools/pnu/test_procedures/C2B_design_proposal.md section 5.
    //
    //   1. the session-local zero        - _c2b_zero_rad, IMMUTABLE once set
    //   2. the approved stationary target - _c2b_hold_rad, advanced only by the rules in
    //                                       c2b_advance_stationary_target()
    //   3. the trajectory command         - state.commanded, which already exists
    //   4. the final requested target     - stage 2; nothing requests anything yet
    //   5. the measured position          - state.feedback.position_rad, which is
    //                                       COMPARED against the others and NEVER
    //                                       ASSIGNED to any of them
    //
    // Set once, when the GZRO sequence confirms all three axes, and never written again
    // for the life of the session.  It is 0.0 rad by construction - that is what the
    // drives were just zeroed to - and it is stored explicitly rather than assumed so
    // that the frame every C2-B quantity is expressed in has a name.
    float    _c2b_zero_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    // Where each axis is approved to be standing still.  Starts at the session zero.
    // Advances ONLY through c2b_advance_stationary_target(), which stage 1 can never
    // satisfy because no movement can complete.
    float    _c2b_hold_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    // THE SOFTWARE'S BELIEF THAT A SESSION REFERENCE EXISTS - nothing more.
    //
    // It says the GZRO sequence ran this session and confirmed all three axes against
    // fresh post-zero feedback.  IT DOES NOT SAY THE PHYSICAL MOTOR REFERENCE IS CORRECT,
    // and it cannot: the FC has no way to tell a valid drive origin from a lost one, and
    // a fresh reading in a wrong frame is not stale.  GIMBAL-011.
    bool     _c2b_ref_valid = false;
    // Per-axis supervision accumulators.  Cleared whenever the reference is, so a new
    // session never inherits a half-built verdict from the previous one.
    TrackState  _c2b_track[AP_PNUGIMBAL_NUM_AXES];
    OscState    _c2b_osc[AP_PNUGIMBAL_NUM_AXES];
    float       _c2b_prev_meas_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    float       _c2b_prev_cmd_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    bool        _c2b_prev_valid[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t    _c2b_stale_ticks[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t    _c2b_stale_said_ms = 0;     // rate limit on the staleness report
    uint32_t    _c2b_osc_said_ms = 0;       // rate limit on the oscillation report
#if PNU_GIMBAL_BENCH_MOVE
    AP_PNUGimbal_BenchProfile _bench;       // TEMPORARY, see AP_PNUGimbal_BenchMove.h
    AP_PNUGimbal_BenchProfile::Phase _bench_said = AP_PNUGimbal_BenchProfile::Phase::IDLE;
    uint8_t  _bench_said_slot = 0;      // the slot that _bench_said belongs to
    bool        _bench_settled = false;     // is the active axis settled AT THIS INSTANT
    TrackState  _bench_settle_st;           // its in-tolerance dwell, see settle_judge()
    Settle      _bench_settle_last = Settle::WAITING;   // the latest verdict in this window
    bool        _bench_settle_broken = false;           // feedback broke the dwell in it
#endif
    bool _probe_due[AP_PNUGIMBAL_NUM_AXES] = {};

private:

    void run_state_machine(void);
    void set_state(State state, const char *reason);
    void enter_init(void);              // INIT entry actions, shared with init()

    // GIMBAL-001 stage C2-A diagnostic Zero Setting, CAN_Dn_PNU_GZRO.  All three are
    // no-ops unless that parameter is set, and all three live only on the C2-A path.
    bool zero_diag_run(uint32_t now_ms);    // true once every axis is zero-confirmed
    bool zero_diag_watch(void);             // false once it has aborted into FAULT
    void zero_diag_send(uint8_t axis);      // the narrow lockout exception, one per axis

    // GIMBAL-001 stage B.  Called once per tick from INIT only.
    void run_probe(uint32_t now_ms);

    // The half of INIT that decides where to go once every axis is up.  Extracted so the
    // C2-A path reaches ALIGN through exactly the same homing decision, and the same
    // "limits are relative" warnings, as the ordinary one.
    void init_advance(void);

    // GIMBAL-001 stage C1 and C2-A.  One tick of the shared sequence, called from
    // COMMISSION and - when CAN_Dn_PNU_GRUN is set - from INIT.  It contains the armed
    // check, the whole-run cap, the per-axis detection and the sustained verification,
    // and it decides nothing about what happens afterwards.
    CommOutcome run_comm_sequence(uint32_t now_ms, const char *&reason);
    void comm_reset(uint32_t now_ms, const char *tag);
    void comm_stop(void);                 // cancel every outstanding probe

    // GIMBAL-001 stage C1.  Called once per tick from COMMISSION only.
    void enter_commission(void);
    void run_commission(uint32_t now_ms);
    void comm_begin_axis(uint8_t axis, uint32_t now_ms);
    void comm_set(uint8_t axis, CommState state);
    bool comm_account(uint8_t axis);      // count a new frame; true if one arrived
    void comm_schedule_probe(uint8_t axis, uint32_t now_ms);
    void comm_finish(bool ok, const char *reason);
#if HAL_LOGGING_ENABLED
    void log_commission(uint32_t tick);
#endif
    uint32_t probe_tx_success_delta(void) const;
    uint32_t probe_tx_failed_delta(void) const;
    bool probe_busoff(void) const;
    // Re-baseline the interface counters the three helpers above subtract from.  Shared
    // by the stage B probe and the stage C2-A hold window; they never run together, the
    // first being an INIT-only feature of a build with CAN_Dn_PNU_GRUN clear.
    void snapshot_can_base(void);

    // GIMBAL-001 stage C2-A.
    void enter_hold(void);
    void run_hold(uint32_t now_ms);
    void rate_sample(uint32_t now_ms);    // worst feedback AGE, per axis - not the gap
    void rate_report(uint32_t now_ms, bool verbose);
    void report_hold_refusal(uint8_t axis);
#if HAL_LOGGING_ENABLED
    void log_rate(uint32_t now_ms);
#endif

    // AP_PNUGimbal_Homing.cpp
    void start_homing(void);
    void run_homing(void);
    void homing_set_phase(HomingPhase phase);

    void homing_abort(const char *reason);
    bool homing_stalled(void);
    bool homing_phase_elapsed(uint32_t limit_ms) const;
    uint32_t homing_sweep_timeout_ms(uint8_t axis) const;
    void homing_command_velocity(uint8_t axis, float velocity_rads);
    void homing_command_position(uint8_t axis, float position_rad, float kp);
    void homing_hold_idle_axes(void);
    float homing_nominal_travel_rad(uint8_t axis) const;
    void advance_commanded(void);
    void seed_commanded_from_feedback(void);
    void check_feedback_timeout(void);
#if HAL_LOGGING_ENABLED
    void log_feedback(uint32_t tick);

    // GTMP : reported drive temperatures, 1 Hz per axis.  Observation only - nothing reads
    // these values and no threshold exists.
    void log_temps(uint32_t tick);
#endif
    bool all_axes_enabled(void) const;
    void report_rejected_target(uint8_t axis);

    uint32_t _state_entered_ms = 0;
    bool _maintenance_latched = false;   // entered once, held until reboot

    // GIMBAL-001 stage B.  Read once in init(); 0 and false are the production behaviour.
    uint32_t _startup_delay_ms = 0;      // CAN_Dn_PNU_GDLY, clamped
    bool _probe_enabled = false;         // CAN_Dn_PNU_GPRB

    // Probe run state.  Reset by enter_init(), so a fault that is cleared gets a fresh
    // attempt rather than inheriting the previous one's exhausted budget.
    uint32_t _probe_last_ms = 0;
    uint32_t _probe_cnt = 0;             // ENABLE repeats queued this INIT
    bool _probe_stopped = false;
    bool _probe_base_valid = false;      // the CAN counters below have been sampled
    uint32_t _probe_base_tx_success = 0;
    uint32_t _probe_base_tx_timedout = 0;   // deferred: queued, never acknowledged
    uint32_t _probe_base_tx_abort = 0;      // deferred: aborted on a bus error
    uint32_t _probe_base_tx_err = 0;        // immediate: send_frame() refusals
    uint32_t _probe_base_busoff = 0;

    // GIMBAL-001 stage C1.  Read once in init(); false is the production behaviour.
    bool _commission_enabled = false;        // CAN_Dn_PNU_GCMI
    CommState _comm[AP_PNUGIMBAL_NUM_AXES] = {};
    uint8_t _comm_axis = 0;                  // the axis currently under test
    uint32_t _comm_axis_started_ms = 0;      // when that axis' budget started
    uint32_t _comm_probe_last_ms[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _comm_probes[AP_PNUGIMBAL_NUM_AXES] = {};   // probe frames that went out
    uint32_t _comm_valid[AP_PNUGIMBAL_NUM_AXES] = {};    // answers that passed every check
    uint32_t _comm_last_fc[AP_PNUGIMBAL_NUM_AXES] = {};  // frame_cnt at the previous tick
    bool _comm_seen_any[AP_PNUGIMBAL_NUM_AXES] = {};     // any frame at all, pass or not
    const char *_comm_fail[AP_PNUGIMBAL_NUM_AXES] = {};  // nullptr while no failure
    uint32_t _comm_started_ms = 0;                       // enter_commission(), for the cap
    uint32_t _comm_detected_ms[AP_PNUGIMBAL_NUM_AXES] = {};  // when the window opened
    uint32_t _comm_max_age_ms[AP_PNUGIMBAL_NUM_AXES] = {};   // worst gap since detection

    // GIMBAL-001 stage C1, D2 and D3.  Both latch for the rest of the boot, because FAULT
    // is terminal and the conditions they describe cannot un-happen.
    //
    // D2: a C1 run ends in FAULT BY DESIGN, and FAULT is a state where request_zero() is
    // otherwise permitted.  The bench indicates the motor zero survives a power cycle, so
    // an operator reaching for a zero to tidy up the uncalibrated angles C1 just printed
    // could redefine the drive's coordinate reference permanently.  MAINTENANCE is
    // untouched - that is the state where zeroing is meant to happen.
    bool _zero_locked_by_commission = false;
    // D3: after a SUCCESSFUL run the probe stops and the motors are disabled, so silence is
    // the intended outcome.  Only the severity and wording of the statustext change; the
    // validity flag, the origin invalidation, the counters and the GIMB record do not.
    bool _commission_silence_expected = false;
    // "C1" or "C2": which caller the sequence is running for, so one set of statustexts
    // can say which path produced them.  Not behaviour - wording.
    const char *_comm_tag = "C1";

    // GIMBAL-001 stage C2-A.
    uint32_t _align_probe_ms = 0;            // ALIGN's shared probe clock
    uint32_t _hold_started_ms = 0;
    // The angle each axis was commanded to hold, motor frame.  Kept separately from
    // _axis[].target so the report can say how far the drive actually drifted from it.
    float _hold_rad[AP_PNUGIMBAL_NUM_AXES] = {};

    // GIMBAL-001 stage C2-A diagnostic Zero Setting state, CAN_Dn_PNU_GZRO.
    //
    // _zero_diag_sent IS BOOT SCOPED AND IS NEVER CLEARED.  enter_init() does not touch
    // it and neither does request_clear_errors(), so a second pass through ALIGN after a
    // cleared fault finds every axis already sent and cannot zero a drive twice.  That is
    // the whole mechanism preventing a repeat, and it is deliberately not a state test.
    bool     _zero_diag_sent[AP_PNUGIMBAL_NUM_AXES] = {};
    // Set when the driver has ACCEPTED the zero frame, which is when the confirmation
    // baseline below is taken.  Acceptance is not proof the drive has acted on it - see
    // zero_diag_run() - which is why confirmation gets a window rather than one sample.
    bool     _zero_diag_based[AP_PNUGIMBAL_NUM_AXES] = {};
    bool     _zero_diag_shown[AP_PNUGIMBAL_NUM_AXES] = {};  // first post-zero sample printed
    // Latched per axis, and nothing below revokes it.  A static offset that develops after
    // confirmation is the gimbal's own imbalance working against Position KI = 0; that is
    // zero_diag_watch()'s business, not this flag's.
    bool     _zero_diag_ok[AP_PNUGIMBAL_NUM_AXES] = {};
    // feedback.frame_cnt latched when the zero frame was ACCEPTED BY THE DRIVER, not when
    // it was queued: frames arriving in between are still pre-zero and must not count.  A
    // strictly greater count is the only thing accepted as a post-zero sample, so a
    // retained pre-zero reading - the exact failure mode the operator called out - cannot
    // confirm anything.
    uint32_t _zero_diag_fc[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _zero_diag_started_ms = 0;

    // C2-A rate instrumentation.  Opened by enter_hold() for the hold window, then
    // re-opened at HOLD -> RUN and every AP_PNUGIMBAL_RUN_REPORT_MS after it, so the three
    // phases of a session are separate measurements rather than one running total.
    // INIT and ALIGN are covered by GCMI and are not counted here.
    //
    // WHAT EACH ONE IS, because several of them are easy to confuse:
    //   _rate_tx        position-carrying frames the INTERFACE ACCEPTED, per axis
    //   _rate_rx_base   feedback.frame_cnt when the window opened; RX is the delta
    //   _rate_max_gap_us  THE WORST INTERVAL BETWEEN TWO ACCEPTED FRAMES, measured at
    //                   arrival by note_feedback_received() and in MICROSECONDS.  This is
    //                   the real inter-arrival gap; nothing sampled at the driver tick can
    //                   be, for the reason given on that method
    //   _rate_max_age_ms  the worst feedback age sampled ONCE PER TICK.  Kept because it
    //                   is what check_feedback_timeout() and GIMBAL-009 actually act on,
    //                   and it is NOT a gap - on a stream answered every tick it reads
    //                   near zero by construction
    //   _rate_miss      commands after which no new frame had arrived by the time the NEXT
    //                   command went out.  AN UPPER BOUND ON LOSSES, NOT A LOSS COUNT: a
    //                   response that was merely one tick late counts here.  The losses
    //                   are TX - RX at the window's close, logged separately as Uns
    //   _rate_prev_rx_us  arrival time of the previous accepted frame, per axis
    //   _rate_max_dev_rad THE LARGEST EXCURSION FROM THE HOLD ANGLE SEEN IN THIS WINDOW,
    //                   SIGNED, sampled at every accepted frame.  GHLD's Mov is the
    //                   displacement AT THE INSTANT THE WINDOW CLOSES, so an excursion
    //                   that returns is invisible to it; this is the one that is not.
    //                   Signed rather than absolute because the direction of a drift is
    //                   what says whether gravity or the command is behind it - take
    //                   fabsf() for the magnitude
    bool _rate_active = false;
    uint8_t _rate_phase = 0;             // 0 = the initial hold window, 1 = RUN
    uint32_t _rate_started_ms = 0;
    uint32_t _rate_report_ms = 0;        // when the current window opened, for the period
    uint32_t _rate_tx[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _rate_rx_base[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _rate_max_gap_us[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _rate_max_age_ms[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _rate_miss[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _rate_last_fc[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _rate_prev_rx_us[AP_PNUGIMBAL_NUM_AXES] = {};
    bool _rate_prev_rx_valid[AP_PNUGIMBAL_NUM_AXES] = {};
    float _rate_max_dev_rad[AP_PNUGIMBAL_NUM_AXES] = {};

    // HOMING.  All angles are in the pre-zero encoder frame, which is relative to wherever
    // the mount powered up - that is the whole reason this sequence exists.
    // (moved to the protected block beside the GIMBAL-012 run-limit state, which a test
    // fixture has to set alongside it to exercise run_limit_missing())
    bool _homed_this_boot = false;       // cleared by invalidate_origin() - see GIMBAL-007
    HomingPhase _homing_phase = HomingPhase::SEEK_CW;
    uint8_t _homing_axis = 0;
    uint32_t _phase_entered_ms = 0;
    // _phase_start_angle_rad, _stall_ref_angle_rad, _stall_ref_ms and _homing_travel_seen
    // are declared with the leash state in the protected block above: A30's pure helpers
    // read and write them and the test fixture reaches those helpers.  See the note there.
    uint32_t _stall_last_fb_cnt = 0;     // the frame the detector last judged on
    float _theta_first_rad = 0.0f;       // first approach, awaiting its reconfirm
    // (GIMBAL-012 run-limit state and _homing_enabled moved to the protected block beside
    // the A30 travel-gate state, for the same reason: a test fixture must set them.)
    float _theta_cw_rad = 0.0f;
    float _theta_ccw_rad = 0.0f;
    float _theta_mid_rad = 0.0f;
    float _hold_angle_rad[AP_PNUGIMBAL_NUM_AXES] = {};



    float _slew_rate_rads = 0.0f;        // 0 means no limit
    uint32_t _slew_last_us = 0;          // advance_commanded()'s previous call
    bool _slew_last_valid = false;       // false until there is an interval to measure

    // GIMB.  Command side: what went out and when, per axis.  _last_sent_valid stays
    // false until a position-carrying frame has actually been sent for that axis, so a
    // mount that has never transmitted logs NaN rather than a plausible zero.
    float _last_sent_rad[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t _last_sent_ms[AP_PNUGIMBAL_NUM_AXES] = {};
    bool _last_sent_valid[AP_PNUGIMBAL_NUM_AXES] = {};

    // the frame_cnt each axis had when it was last logged, so a row can say whether it
    // carries a NEW sample or repeats the one before it
    uint32_t _logged_fb_cnt[AP_PNUGIMBAL_NUM_AXES] = {};

    uint32_t _rejected_target_cnt = 0;
    uint32_t _last_rejected_target_warn_ms = 0;
};

#endif  // AP_PNUGIMBAL_ENABLED
