#include "AP_PNUGimbal_Backend.h"

#if AP_PNUGIMBAL_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>

#include <AP_PNU_CAN/AP_PNU_CAN.h>

extern const AP_HAL::HAL &hal;

const char *AP_PNUGimbal_Backend::axis_name(uint8_t axis)
{
    switch (axis) {
    case AP_PNUGIMBAL_AXIS_ROLL:  return "roll";
    case AP_PNUGIMBAL_AXIS_PITCH: return "pitch";
    case AP_PNUGIMBAL_AXIS_YAW:   return "yaw";
    }
    return "?";
}

const char *AP_PNUGimbal_Backend::state_str(State state)
{
    switch (state) {
    case State::INIT:        return "INIT";
    case State::HOMING:      return "HOMING";
    case State::ALIGN:       return "ALIGN";
    case State::RUN:         return "RUN";
    case State::MAINTENANCE: return "MAINTENANCE";
    case State::FAULT:       return "FAULT";
    case State::STANDBY:     return "STANDBY";
    case State::COMMISSION:  return "COMMISSION";
    case State::HOLD:        return "HOLD";
    case State::C2B_READY:   return "C2B_READY";
    case State::C2B_MOVING:  return "C2B_MOVING";
    }
    return "?";
}

const char *AP_PNUGimbal_Backend::comm_state_str(CommState state)
{
    switch (state) {
    case CommState::IDLE:     return "idle";
    case CommState::CLEARING: return "clearing";
    case CommState::ENABLING: return "enabling";
    case CommState::PROBING:  return "probing";
    case CommState::DETECTED: return "detected";
    case CommState::FAILED:   return "FAILED";
    case CommState::VERIFIED: return "VERIFIED";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

bool AP_PNUGimbal_Backend::init(void)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _mech_limit_rad[axis] = _frontend.get_mech_limit_rad(axis);
        if (!isfinite(_mech_limit_rad[axis]) || !is_positive(_mech_limit_rad[axis])) {
            _frontend.set_init_error("%s mechanical limit must be > 0", axis_name(axis));
            return false;
        }
    }

    _operating_margin_rad = radians(_frontend.get_operating_margin_degs());
    if (!isfinite(_operating_margin_rad) || !is_positive(_operating_margin_rad)) {
        _frontend.set_init_error("PNU_MARG must be > 0");
        return false;
    }
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (_operating_margin_rad >= _mech_limit_rad[axis]) {
            _frontend.set_init_error("PNU_MARG exceeds %s mech limit", axis_name(axis));
            return false;
        }
        _axis_dir[axis] = _frontend.get_axis_direction(axis);
    }

    const float slew_degs = _frontend.get_slew_rate_degs();
    if (!isfinite(slew_degs) || is_negative(slew_degs)) {
        _frontend.set_init_error("PNU_SLEW must be >= 0");
        return false;
    }
    _slew_rate_rads = radians(slew_degs);

    // GIMBAL-005a stage 5.  Torque supervision, read once.  RTRQ 0 disables the RUN check
    // deliberately - a mount whose torque reporting is not trusted should be able to run
    // without it rather than fault at random - but HTRQ may not be zero when homing is on,
    // because in Pos-Vel it is half of how an endpoint is recognised at all.
    _homing_posvel_mode = (_frontend.get_gimbal_mode() == 1);   // CubeMars Mode::POS_VEL
    _homing_torque_nm = _frontend.get_homing_torque_nm();
    _run_torque_nm    = _frontend.get_run_torque_nm();
    if (!isfinite(_homing_torque_nm) || is_negative(_homing_torque_nm) ||
        !isfinite(_run_torque_nm) || is_negative(_run_torque_nm)) {
        _frontend.set_init_error("PNU_HTRQ/RTRQ must be >= 0");
        return false;
    }

    _homing_enabled = _frontend.get_homing_enabled();
    if (_homing_enabled) {
        _homing_vel_rads         = radians(_frontend.get_homing_vel_degs());
        _homing_kd               = _frontend.get_homing_kd();
        _homing_kp               = _frontend.get_homing_kp();
        _homing_stall_ms         = _frontend.get_homing_stall_ms();
        _homing_stall_delta_rad  = radians(_frontend.get_homing_stall_delta_degs());
        _homing_range_tol_rad    = radians(_frontend.get_homing_range_tol_degs());
        _homing_reconfirm_tol_rad = radians(_frontend.get_homing_reconfirm_tol_degs());

        if (!is_positive(_homing_vel_rads) || !is_positive(_homing_kd) ||
            !is_positive(_homing_kp) || (_homing_stall_ms == 0) ||
            !is_positive(_homing_stall_delta_rad) ||
            !is_positive(_homing_range_tol_rad) ||
            !is_positive(_homing_reconfirm_tol_rad)) {
            _frontend.set_init_error("PNU_H* homing values must all be > 0");
            return false;
        }

        // In Pos-Vel the torque threshold is not optional: the leash bounds the push but
        // HTRQ is what notices the stop, and with it at zero a Pos-Vel search would have
        // only the HSTL dwell left - which is the slow contact PNU asked to stop making.
        if (_homing_posvel_mode && !is_positive(_homing_torque_nm)) {
            _frontend.set_init_error("PNU_HTRQ must be > 0 for Pos-Vel homing");
            return false;
        }

        // the reconfirm tolerance has to be smaller than the backoff, or the second
        // approach starts inside the tolerance band and proves nothing
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            const float backoff_rad = homing_nominal_travel_rad(axis) *
                                      AP_PNUGIMBAL_HOMING_BACKOFF_FRAC;
            if (_homing_reconfirm_tol_rad >= backoff_rad) {
                _frontend.set_init_error("PNU_HRTOL too large for %s backoff",
                                         axis_name(axis));
                return false;
            }
        }
    }

    if (!protocol_init()) {
        // protocol_init() has recorded why
        return false;
    }

    // asked after protocol_init(), because only the protocol knows whether its current
    // configuration can run the sequence safely - for CubeMars that means MIT mode
    if (_homing_enabled) {
        // Refusing the whole gimbal backend rather than just skipping homing is
        // deliberate.  Skipping it would let the mount reach RUN, which makes healthy()
        // true and lets the vehicle arm on a mount whose limits are relative to wherever
        // it powered up - while the operator believes homing happened.  Refusing keeps
        // healthy() false, so the arming interlock still bites.
        //
        // The parameter that has to change is @RebootRequired, hence the instruction.
        const char *reason = nullptr;
        if (!homing_supported(reason)) {
            _frontend.set_init_error("homing needs %s, reboot",
                                     reason != nullptr ? reason : "?");
            return false;
        }
    }

    // MAINTENANCE is latched at init and held until reboot.  Entering is live, leaving is
    // not: the vendor utility can change the CAN id, the control mode and the P/V/T
    // ranges, and the central warning of the protocol note is that a host/device mismatch
    // does not fail, it silently rescales every command and every reading.  A reboot
    // forces a fresh init and - once step 1d lands - a fresh homing run against whatever
    // the motor now believes.
    if (_frontend.get_maintenance()) {
        _maintenance_latched = true;
    }

    // GIMBAL-001 stage B.  Both read once, here, and both default to the behaviour the
    // driver already had.  Reading them once rather than every tick is deliberate: a
    // commissioning run has to be the same run from start to finish, and a parameter that
    // changed under a half-finished INIT would make the CAN statistics unattributable.
    _startup_delay_ms = _frontend.get_gimbal_startup_delay_ms();
    if (_startup_delay_ms > AP_PNUGIMBAL_MAX_STARTUP_DELAY_MS) {
        _startup_delay_ms = AP_PNUGIMBAL_MAX_STARTUP_DELAY_MS;
    }
    _probe_enabled = (_frontend.get_gimbal_probe() != 0);
    _commission_enabled = (_frontend.get_gimbal_commission() != 0);

    // GIMBAL-001 stage C2-A.  CAN_Dn_PNU_GRUN, read once here with the rest of them.
    //
    // BOTH CHECKS BELOW REFUSE THE WHOLE BACKEND rather than quietly turning C2-A off.
    // Refusing keeps healthy() false and the arming interlock biting, and it says so on
    // the GCS; turning the feature off silently would leave an operator who set the
    // parameter believing a hold was protecting the payload when nothing was.  It is the
    // same reasoning that makes an unsupported homing configuration refuse to start.
    _run_probe_enabled = (_frontend.get_gimbal_run_probe() != 0);
    if (_run_probe_enabled) {
        // A ZERO SLEW LIMIT IS NOT A SAFE DEFAULT, it is the absence of a limit:
        // advance_commanded() passes the target through whole when CAN_Dn_PNU_SLEW is 0.
        // C2-A never accepts a target, so this cannot bite today - it is required so that
        // the parameter set a C2-A bench run is signed off with is the one C2-B inherits.
        if (!is_positive(_slew_rate_rads)) {
            _frontend.set_init_error("PNU_GRUN needs PNU_SLEW > 0");
            return false;
        }
        // The Appendix 1 endpoint search drives into the hard stops and needs MIT mode;
        // C2-A commands a Pos-Vel hold and must never start a sweep.  protocol_init()
        // already refuses MIT-only homing in Pos-Vel mode, so this is belt and braces -
        // and it is the check requirement 13 can actually be tested against.
        if (_homing_enabled) {
            _frontend.set_init_error("PNU_GRUN needs PNU_HOME = 0");
            return false;
        }
        if (_commission_enabled) {
            // Both are commissioning modes and they disagree about the ending.  GCMI wins
            // by refusing rather than by precedence, so neither is ever silently ignored.
            _frontend.set_init_error("PNU_GRUN and PNU_GCMI are exclusive");
            return false;
        }
        // D2, for the whole boot.  See zero_allowed(): a C2-A session ends in FAULT having
        // printed uncalibrated angles, which is the exact situation the C1 lockout exists
        // for.  Set here rather than at the FAULT, because C2-A reaches FAULT by several
        // routes and the hazard is the same at each of them.
        _zero_locked_by_commission = true;
    }

    // GIMBAL-001 stage C2-A diagnostic Zero Setting.  A SEPARATE PARAMETER FROM GRUN on
    // purpose.  GRUN on its own is the unchanged C2-A that seeds the hold from the measured
    // angle; zeroing redefines the coordinate system the drive reports in, so an operator
    // has to ask for it by name, in addition, and reboot to do it.
    _zero_diag_enabled = (_frontend.get_gimbal_zero_diag() != 0);
    if (_zero_diag_enabled && !_run_probe_enabled) {
        // Refuse the backend rather than ignore the parameter, for the reason given above:
        // a silently-off diagnostic would leave the operator believing the drives had been
        // zeroed when they had not, and reading the hold that follows as if they had.
        _frontend.set_init_error("PNU_GZRO needs PNU_GRUN = 1");
        return false;
    }

    // GIMBAL-001 stage C2-B, stage 1.  GMOV depends on BOTH, and is refused rather than
    // ignored for the same reason GZRO is: the only reference C2-B will accept is the
    // session-local zero that the GZRO sequence establishes and confirms against fresh
    // post-zero feedback.  Without it there is nothing to express a relative command in,
    // and an operator who set GMOV expecting otherwise should be told, not left to infer
    // it from a state that never arrives.
    _c2b_enabled = (_frontend.get_gimbal_move() != 0);
    if (_c2b_enabled && !_zero_diag_enabled) {
        _frontend.set_init_error("PNU_GMOV needs PNU_GZRO = 1");
        return false;
    }
    if (_c2b_enabled && !_run_probe_enabled) {
        _frontend.set_init_error("PNU_GMOV needs PNU_GRUN = 1");
        return false;
    }

    _state_entered_ms = AP_HAL::millis();

    if (_startup_delay_ms > 0) {
        // STANDBY instead of INIT.  Nothing is queued, so there is nothing for transmit()
        // to send even if it ran, and allow_transmit() returns false so it does not.
        //
        // The delay is measured from HERE, which is backend construction inside
        // AP_PNU_CAN::init() - a few milliseconds into boot, and therefore within a few
        // milliseconds of when the motors were powered if they share the FC's supply.
        // The statustext emitted when it expires carries the actual millis() so the
        // reference point never has to be assumed.
        //
        // RETURNING WITHOUT enter_init() IS THE WHOLE MECHANISM.  No sleep, no thread is
        // blocked, no other backend is affected, and run_state_machine() keeps being
        // called on every tick exactly as before - it simply has a state to be in that
        // transmits nothing.
        _state = State::STANDBY;
        return true;
    }

    if (_commission_enabled) {
        // GIMBAL-001 stage C1.  Same reason enter_init() is called directly below:
        // set_state() early-returns on a state it is already in, and at boot there is no
        // GCS to hear the transition anyway.
        _state = State::COMMISSION;
        enter_commission();
        return true;
    }

    // THE STATE MACHINE IS ALREADY IN INIT - that is the member's initial value - so
    // set_state(State::INIT) early-returns and INIT's entry actions would never run at
    // boot.  They are performed here instead.
    //
    // Found by the fake gimbal on its very first run, 2026-10-30.  Without this the
    // driver transmitted NOTHING at boot: no clear-errors, no enable, no motion.  No
    // feedback could therefore arrive, all_axes_enabled() stayed false, and INIT timed
    // out into FAULT after 5 s - whose own entry queued a disable, which was the only
    // frame the motors ever saw.  A real gimbal would have behaved identically on the
    // bench, and the statustexts explaining it all fire before any GCS has connected.
    enter_init();
    return true;
}


// The INIT entry actions, in one place so that init() and set_state() cannot drift
// apart.  Clear any latched fault first, then ask for motor control.
void AP_PNUGimbal_Backend::enter_init(void)
{
    // GIMBAL-001 stage C2-A diagnostic Zero Setting: the per-axis BUDGET restarts if INIT
    // is re-entered after a cleared fault, but _zero_diag_sent does NOT - so a second pass
    // waits for fresh feedback and re-checks the tolerance without ever sending a second
    // zero to a drive.  Resetting the clock only stops that pass timing out instantly
    // against the first pass's start and reporting the wrong reason.
    _zero_diag_started_ms = 0;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _axis[axis].target_valid = false;
    }

    if (_run_probe_enabled) {
        // GIMBAL-001 stage C2-A.  THE WIRE SEQUENCE IS C1'S, FRAME FOR FRAME: one axis at
        // a time, CLEAR, then ENABLE, then Pos-Vel(0,0) probes, in the order roll, pitch,
        // yaw.  That is the sequence three real GL60 II motors have passed, and keeping it
        // identical is what lets the hardware evidence apply to this path at all.  An
        // all-axis CLEAR and a broadcast ENABLE - what the line below does in production -
        // would be a different sequence on the wire with no bench result behind it.
        const uint32_t now_ms = AP_HAL::millis();
        comm_reset(now_ms, "C2");
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 startup probe, %u answers over %u ms per axis",
                      (unsigned)AP_PNUGIMBAL_COMM_MIN_ANSWERS,
                      (unsigned)AP_PNUGIMBAL_COMM_VERIFY_MS);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 holds the measured angle %u ms, no mount targets",
                      (unsigned)AP_PNUGIMBAL_HOLD_MS);
        comm_begin_axis(0, now_ms);
    } else {
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            queue_clear_errors(axis);
        }
        queue_enable(true);
    }

    // GIMBAL-001 stage B.  A FRESH INIT IS A FRESH ATTEMPT.  Clearing a fault returns the
    // mount to INIT, and that is an operator action on a bench, so the probe gets its
    // budget back rather than inheriting an exhausted one.  Nothing here starts the probe;
    // run_probe() does, and only if CAN_Dn_PNU_GPRB is set.
    _probe_cnt = 0;
    _probe_last_ms = 0;
    _probe_stopped = false;
    _probe_base_valid = false;
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

// GIMBAL-005a stage 5.  OPERATOR POINTING TRIM, re-read at about 2 Hz per PNU.
//
// WHAT IT IS.  A pointing offset added once to the mount-frame target in set_target(),
// where it sits in front of the mechanical clamp and the slew limiter and therefore gets
// both for free: a trim cannot command past the hard stops, and a trim CHANGE arrives as a
// slew-limited move rather than a step.
//
// WHAT IT IS NOT, and these are the four things PNU asked be kept apart.  It is not the
// mechanical midpoint - that is _mid_offset_rad[], latched once by homing from a measured
// pair of endpoints, and nothing here writes it.  It is not a re-zero - no SET_ZERO is
// queued when a trim changes, and the drive's own origin is untouched.  It is not
// stabilisation - AP_Mount has already subtracted the vehicle's lean by the time a target
// arrives here.  And it is not the stock MNT1_NEUTRAL_X/Y/Z, which AP_Mount_PNUGimbal
// blocks outright.
void AP_PNUGimbal_Backend::refresh_trim(uint32_t now_ms)
{
    if ((_trim_read_ms != 0) && ((now_ms - _trim_read_ms) < AP_PNUGIMBAL_TRIM_REFRESH_MS)) {
        return;
    }
    _trim_read_ms = now_ms;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const float trim_deg = _frontend.get_trim_deg(axis);

        // A non-finite or out-of-range trim is IGNORED, not clamped: clamping would leave
        // the mount pointing somewhere the operator never asked for while the parameter
        // says otherwise. The mechanical limit is what bounds the result in any case.
        if (!isfinite(trim_deg) || (fabsf(trim_deg) > degrees(_mech_limit_rad[axis]))) {
            continue;
        }
        _trim_rad[axis] = radians(trim_deg);
    }
}

// GIMBAL-005a stage 5.  ABNORMAL-LOAD SUPERVISION.
//
// RTRQ is the protection threshold and it applies in every state EXCEPT an endpoint seek,
// where pressing on a stop is the intended behaviour and HTRQ is the measurement that
// matters.  The two are not alternatives: RTRQ is the higher number and it still applies
// during the rest of homing, so a Pos-Vel search that runs away is caught by it.
//
// WHAT THIS IS NOT.  It is detection, not limitation.  Nothing here bounds what the drive
// applies - see GIMBAL-006, which is open for exactly that reason - and the FAULT it
// raises DISABLES EVERY MOTOR, which on a gravity-loaded roll or pitch axis means the
// payload is released rather than held.  That is the existing fault behaviour and this
// change does not alter it, but it is the reason RTRQ defaults well above anything the
// bench has measured in normal movement, and the reason 0 disables the check.
bool AP_PNUGimbal_Backend::run_torque_watch(void)
{
    if (!is_positive(_run_torque_nm)) {
        return false;               // disabled by parameter
    }

    // Already faulted, or not yet commanding anything: nothing to supervise, and the
    // counters must not carry evidence across the gap.
    if ((_state == State::FAULT) || (_state == State::MAINTENANCE)) {
        torque_confirm_reset_all();
        return false;
    }

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        // The seeking axis is exempt WHILE it is seeking: that is where contact is the
        // point.  Every other axis, including the two being held out of the way, is
        // supervised throughout - a held axis loading up during someone else's sweep is
        // precisely the collision the mechanical limits exist to prevent.
        if ((_state == State::HOMING) && (axis == _homing_axis) && homing_in_seek()) {
            continue;
        }

        if (!torque_confirmed(axis, _run_torque_nm)) {
            continue;
        }

        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: %s torque %.3f Nm over %.3f in %s",
                      axis_name(axis), (double)fabsf(_axis[axis].feedback.torque_nm),
                      (double)_run_torque_nm, state_str(_state));
        set_state(State::FAULT, "abnormal torque");
        torque_confirm_reset_all();
        return true;
    }
    return false;
}

void AP_PNUGimbal_Backend::update(uint32_t tick)
{
    check_feedback_timeout();

    // GIMBAL-005a stage 5.  Operator trim, re-read at about 2 Hz.  Before the state machine
    // so a target built this tick already carries the current value.
    refresh_trim(AP_HAL::millis());

    // GIMBAL-005a stage 5.  Abnormal-load supervision, ahead of the state machine so a
    // confirmed overload is acted on before another command is built on top of it.  It
    // faults and returns true; there is nothing useful to do afterwards on that tick.
    if (run_torque_watch()) {
        return;
    }

    run_state_machine();

    if (_state == State::RUN) {
        advance_commanded();
    }

    if (allow_transmit()) {
        transmit(tick);
    }

#if HAL_LOGGING_ENABLED
    // LAST, so that Cmd reflects whatever transmit() just put on the wire rather than
    // the tick before it.  Logging only - nothing above this line reads anything it writes.
    log_feedback(tick);
    log_temps(tick);
    // GCMI carries the detection and verification evidence, and C2-A runs exactly the same
    // sequence in INIT and keeps probing through ALIGN - so the same record describes it.
    if ((_state == State::COMMISSION) ||
        (_run_probe_enabled && ((_state == State::INIT) || (_state == State::ALIGN)))) {
        log_commission(tick);
    }
#endif
}

void AP_PNUGimbal_Backend::set_state(State state, const char *reason)
{
    if (state == _state) {
        return;
    }

    const State previous = _state;
    _state = state;
    _state_entered_ms = AP_HAL::millis();

    // Edge triggered, so no rate limit is needed and none is wanted: a mount flapping
    // between two states is itself the thing worth seeing.
    const MAV_SEVERITY severity = (state == State::FAULT) ? MAV_SEVERITY_CRITICAL
                                                          : MAV_SEVERITY_INFO;
    GCS_SEND_TEXT(severity, "PNUGimbal: %s -> %s (%s)",
                  state_str(previous), state_str(state), reason);

    switch (state) {
    case State::INIT:
        enter_init();
        break;

    case State::HOMING:
        start_homing();
        break;

    case State::ALIGN:
        seed_commanded_from_feedback();
        _align_probe_ms = 0;        // GIMBAL-001 stage C2-A: probe at once, see below
        break;

    case State::MAINTENANCE:
    case State::FAULT:
        // DISABLING THE MOTORS LOSES THE ORIGIN, so it goes out with the disable command.
        // This is the ONLY place in the driver that disables, which is why the
        // invalidation belongs here rather than at each of the four ways to reach FAULT -
        // GIMBAL-007.
        //
        // Until this existed, invalidate_origin() was reachable only from
        // check_feedback_timeout(), so a status fault with feedback still flowing - an
        // overcurrent in the air, a motor reporting 0x0 - disabled all three axes while
        // _homed_this_boot stayed set.  Measured in SITL on 2026-12-06 before this line:
        // the disable went out to all three motors and "origin lost" never did.
        //
        // Idempotent, so the feedback-loss route - which has already invalidated by the
        // time it arrives here - does not say it twice.
        invalidate_origin("motors disabled");

        // the disable is queued here and flushed by allow_transmit(); after that the
        // driver sends nothing at all for this backend
        queue_enable(false);
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            _axis[axis].target_valid = false;
        }
        break;

    case State::STANDBY:
        // Unreachable through set_state(): init() assigns _state directly, because there
        // is no GCS listening that early and the transition has no entry actions.  Named
        // so the switch stays exhaustive and a future entry action has an obvious home.
        break;

    case State::COMMISSION:
        enter_commission();
        break;

    case State::HOLD:
        enter_hold();
        break;

    case State::C2B_READY:
        // NO ENTRY ACTION THAT COMMANDS ANYTHING, and that is the point.  The targets
        // already hold the approved stationary values - set when the reference was
        // established, and advanced only by a completed movement, which stage 1 cannot
        // produce.  Entering this state therefore commands exactly what was already being
        // commanded, so the transition cannot move an axis.
        //
        // The bug this avoids: if entry seeded the target from the session zero, then
        // READY -> MOVING -> arrive at +5 deg -> READY would command a move back to 0 as
        // a side effect of a state change.  See C2B_design_proposal.md section 5.
        break;

    case State::C2B_MOVING:
        // NO ENTRY ACTION.  Entering the moving state must not itself move anything: the
        // trajectory is written by bench_tick() on the same tick, from a profile that
        // begins at exactly zero offset, so the first commanded angle of a movement is
        // the angle already being held.
        break;

    case State::RUN:
        // The slew limiter measures the interval between its own calls and only runs in
        // RUN, so on entry there is no previous call to measure from.  Saying so here
        // costs one step at the nominal rate instead of one step sized by however long
        // the mount spent in HOMING.  See advance_commanded().
        _slew_last_valid = false;
        break;
    }
}

void AP_PNUGimbal_Backend::run_state_machine(void)
{
    // MAINTENANCE wins over everything and is latched until reboot.  Its purpose is a PC
    // on a motor's UART running the vendor utility, so the FC must be completely off the
    // bus: CAN has priority over PWM on these drives and a live command stream while the
    // utility is writing configuration is asking for trouble.
    if (_maintenance_latched) {
        set_state(State::MAINTENANCE, "PNU_MAINT set");
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();

    switch (_state) {

    case State::STANDBY:
        // GIMBAL-001 stage B.  The ONLY thing this state does is wait, and the only thing
        // it changes is WHEN the first CLEAR and ENABLE go out.  Feedback that arrives
        // anyway is still decoded and still counted by handle_frame() - a drive that
        // transmits autonomously would therefore announce itself here, which is a result
        // worth having and not an error.
        if ((now_ms - _state_entered_ms) < _startup_delay_ms) {
            return;
        }
        set_state(_commission_enabled ? State::COMMISSION : State::INIT,
                  "startup delay elapsed");

        // The one line this feature exists to produce.  It is emitted at ACTUAL INIT
        // ENTRY, carries the boot time of that moment, and names the configuration - so a
        // @SYS/can0_stats.txt reading taken afterwards can be attributed to this attempt
        // rather than to the FC's own startup, and the three test configurations are
        // distinguishable from the GCS log alone.
        //
        // Unlike the boot-time messages this one stands a chance of being SEEN: a USB GCS
        // that takes several seconds to enumerate is usually listening by the time a ten
        // second delay expires, which the 20 ms original never allowed for.
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: delayed %s at t=%u ms (GDLY=%u, probe %s)",
                      state_str(_state), (unsigned)now_ms, (unsigned)_startup_delay_ms,
                      _probe_enabled ? "on" : "off");
        return;

    case State::INIT:
        if (_run_probe_enabled) {
            // GIMBAL-001 stage C2-A.  THE SAME SEQUENCE C1 RUNS, judged by the same code,
            // with the same per-axis budget, the same sustained window and the same
            // three-axis requirement.  It replaces the generic fault scan and the
            // all_axes_enabled() poll below rather than running beside them: those ask
            // "has anything reported", and the whole lesson of the cold-start bench run is
            // that one frame per axis is not an answer to that question.
            const char *reason = "?";
            const CommOutcome outcome = run_comm_sequence(now_ms, reason);
            if (outcome == CommOutcome::RUNNING) {
                return;
            }
            comm_stop();
            if (outcome == CommOutcome::FAILED) {
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                              "PNUGimbal: C2 startup verification FAILED - %s", reason);
                set_state(State::FAULT, reason);
                return;
            }
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "PNUGimbal: C2 all axes verified in %u ms",
                          (unsigned)(now_ms - _comm_started_ms));
            // Every axis is valid and ENABLED by construction, so init_advance() takes the
            // same decision it would have taken for the ordinary path - and init() has
            // already refused to enable C2-A with homing on, so that decision is ALIGN.
            init_advance();
            return;
        }

        // any axis reporting a fault during startup aborts, per Appendix 1 item 6 -
        // "abort if the feedback Status/Error value is not 1"
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            if (_axis[axis].feedback.valid && status_is_fault(_axis[axis].feedback.status)) {
                report_axis_fault(axis, "fault during init");
                return;
            }
        }
        if (all_axes_enabled()) {
            init_advance();
            return;
        }
        // GIMBAL-001 stage B.  AFTER the all_axes_enabled() return above, so an axis set
        // that has already come up is never probed, and BEFORE the timeout below, which
        // ends the probe by ending INIT.
        run_probe(now_ms);

        if ((now_ms - _state_entered_ms) > AP_PNUGIMBAL_INIT_TIMEOUT_MS) {
            set_state(State::FAULT, "init timeout, no feedback");
        }
        return;

    case State::COMMISSION:
        // GIMBAL-001 stage C1.  It has NO path to ALIGN or RUN: every exit is
        // comm_finish(), which lands in FAULT and takes the existing all-axis DISABLE
        // with it.  That is what keeps a one-motor bench from ever being flyable.
        run_commission(now_ms);
        return;

    case State::HOMING:
        run_homing();
        return;

    case State::ALIGN:
        if (_run_probe_enabled) {
            // GIMBAL-001 stage C2-A.  ALIGN IS NO LONGER A ONE-SHOT on this path: it keeps
            // the probe running and waits for a sample young enough to command against.
            // Without it the seed would be whatever arrived up to a whole probe period ago
            // - 100 ms during which a hand on the payload can move the shaft, and the hold
            // would then command the angle the shaft USED to be at, as a step.
            //
            // ONE CLOCK FOR ALL THREE AXES, which is why this does not reuse
            // comm_schedule_probe().  During detection each axis carries its OWN probe
            // phase, because each one started at the moment the axis before it was
            // detected - 40 ms apart in the SITL run of 2026-12-07.  Their answers are
            // staggered by the same amount, so no single tick ever sees all three fresh,
            // and a freshness rule that wants all three at once can never be met.  ALIGN
            // probes them together and is satisfied on the next tick.
            if ((_align_probe_ms == 0) ||
                ((now_ms - _align_probe_ms) >= AP_PNUGIMBAL_PROBE_PERIOD_MS)) {
                _align_probe_ms = now_ms;
                for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
                    _probe_due[axis] = true;
                }
            }
            const char *why = "?";
            if (!align_fresh(now_ms, why)) {
                if ((now_ms - _state_entered_ms) > AP_PNUGIMBAL_ALIGN_FRESH_MS) {
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                                  "PNUGimbal: C2 no fresh measurement to seed - %s", why);
                    set_state(State::FAULT, "stale seed");
                }
                return;
            }
            // GIMBAL-001 stage C2-A diagnostic Zero Setting, CAN_Dn_PNU_GZRO.  IT SITS
            // HERE, and nowhere else, because this is the only window in the whole session
            // where all three drives are verified, answering, and still being told
            // Pos-Vel(0,0) by the ALIGN probe - which is precisely the state the successful
            // single-motor bench run of 2026-12-07 performed its zero from.  The probe
            // keeps running above while this works, so the commanded position and the
            // speed limit both stay at zero until every axis has been confirmed.
            if (_zero_diag_enabled) {
                if (!zero_diag_watch()) {
                    return;
                }
                if (!zero_diag_run(now_ms)) {
                    return;             // still working, or already aborted into FAULT
                }
                comm_stop();
                set_state(State::HOLD, "zero-confirmed, holding 0.0 deg");
                return;
            }
            // RE-SEED FROM THE FRESH SAMPLE.  set_state(ALIGN) already seeded once on
            // entry; that one is now known to be older than the bound and is overwritten.
            seed_commanded_from_feedback();
            comm_stop();
            set_state(State::HOLD, "seeded from fresh measurement");
            return;
        }
        // ALIGN is a one-shot: it seeds the command from the measured angle so the first
        // mount target is approached from where the mount actually is, rather than
        // arriving as a step from zero.  The slew limiter does the rest, which is why
        // there is no ramp here - one mechanism, two jobs.
        set_state(State::RUN, "command seeded from measured");
        return;

    case State::HOLD:
        if (!zero_diag_watch()) {
            return;
        }
        run_hold(now_ms);
        return;

    case State::RUN:
    // C2B_READY SHARES EVERY ONE OF RUN'S CHECKS and is listed here rather than given its
    // own branch so it cannot accidentally be given fewer.  The armed abort, the
    // feedback-valid test, the status test and zero_diag_watch() all apply unchanged.
    case State::C2B_READY:
    case State::C2B_MOVING:
        // GIMBAL-001 stage C2-A IS A DISARMED BENCH MODE.  healthy() is false for the whole
        // session so the vehicle should not get this far, but ARMING_SKIPCHK exists and an
        // operator who used it must not end up flying a mount that refuses every target.
        if (_run_probe_enabled && hal.util->get_soft_armed()) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: C2 is bench only - armed, aborting");
            set_state(State::FAULT, "armed during C2 bench test");
            return;
        }
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            if (!_axis[axis].feedback.valid) {
                report_axis_fault(axis, "feedback lost");
                return;
            }
            // ANYTHING THAT IS NOT ENABLED FAULTS HERE, not only the codes sec 7's table
            // lists.  A motor reporting 0x0 disabled is not holding the payload, and a code
            // the table does not define is a drive doing something this driver has no model
            // for.  Flying on through either of those because status_is_fault() happens to
            // return false was a gap rather than a decision.
            if (!status_is_enabled(_axis[axis].feedback.status)) {
                report_axis_fault(axis, status_is_fault(_axis[axis].feedback.status)
                                        ? "fault reported" : "not enabled");
                return;
            }
        }
        // WHICH SUPERVISION OWNS THE AXIS IS A PROPERTY OF THE STATE, not of what is
        // convenient.  zero_diag_watch() asks "how far is this axis from 0.0", against a
        // fixed 2 deg.  That is the correct question in HOLD and RUN, where C2-A commands
        // zero permanently and therefore every displacement is unintended.  It is not a
        // question that has an answer in the C2-B states, where the commanded angle is
        // the approved stationary target or a trajectory and an axis is SUPPOSED to be
        // somewhere other than 0.0.
        //
        // IT IS NOT DISABLED AND NOTHING IS LEFT UNSUPERVISED.  In the C2-B states
        // c2b_supervise() runs instead, and while stationary it is STRICTER than what it
        // replaces: 0.5 deg from the approved target against C2-A's 2 deg, plus a bound
        // on where the measurement may be at all.  With CAN_Dn_PNU_GMOV = 0 - every build
        // that has flown or sat on a bench - neither C2-B state is reachable and this is
        // the same unconditional call it has always been.
        if (!c2b_state(_state)) {
            if (!zero_diag_watch()) {
                return;
            }
        }
        // C2-A's measurement does not stop at the end of the hold window, and it does not
        // run on as one total either: RUN gets its own windows, so "the link during the
        // hold" and "the link a minute into RUN" are separate numbers.  Both calls do
        // nothing unless enter_hold() opened the measurement.
        rate_sample(now_ms);
        if (_rate_active &&
            ((now_ms - _rate_report_ms) >= AP_PNUGIMBAL_RUN_REPORT_MS)) {
            rate_report(now_ms, false);
            rate_open(now_ms, AP_PNUGIMBAL_RATE_PHASE_RUN);
        }

        if (c2b_state(_state)) {
            // REVOCATION, TESTED ON EVERY TICK rather than assumed to be impossible.
            // Dropping back to RUN leaves the mount exactly where C2-A would have it -
            // holding the same angle, refusing the same mount targets - so losing C2-B
            // authorisation costs the C2-B bookkeeping and nothing else.  It does not
            // move an axis, because RUN commands the same stationary angle.
            if (!c2b_ready_allowed()) {
                set_state(State::RUN, "C2B authorisation revoked");
                return;
            }
            // READY COMMANDS THE APPROVED STATIONARY TARGET, EVERY TICK.  In stage 1 that
            // is the session zero, which is already what hold_seed_targets() wrote, so
            // this assigns the value that is already there and no frame changes.  It is
            // done explicitly anyway: the property wanted is "READY commands the approved
            // target", not "the two happen to be equal", and stage 2 advances one of them.
            //
            // advance_commanded() runs in RUN only, so nothing slews here and commanded
            // follows target directly - which is correct for a stationary target and is
            // why entering this state cannot produce a step.
            float bench_deg[AP_PNUGIMBAL_NUM_AXES] = {};
#if PNU_GIMBAL_BENCH_MOVE
            // THE PROFILE OWNS THE STATE, because the profile is what knows whether a
            // trajectory is running.  READY holds the approved stationary target; MOVING
            // executes a trajectory on ONE axis while the other two hold theirs.
            const bool moving = bench_tick(now_ms, bench_deg);
            if (!c2b_movement_permitted()) {
                // A HARDWARE BENCH BUILD.  The profile still runs, sequences and reports,
                // and not one degree of it reaches a target.  PNU_GIMBAL_BENCH_OUTPUT is
                // ANDed with the board being SITL precisely so this cannot be configured
                // away; see AP_PNUGimbal_BenchMove.h.
                for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
                    bench_deg[axis] = 0.0f;
                }
            } else {
                const State want = moving ? State::C2B_MOVING : State::C2B_READY;
                if (_state != want) {
                    set_state(want, moving ? "C2B trajectory start"
                                           : "C2B trajectory complete");
                }
            }
#endif
            for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
                auto &state = _axis[axis];
                // THE PROFILE IS AN OFFSET FROM THE APPROVED STATIONARY TARGET, which in
                // this stage is the session-local zero.  bench_deg is all zeros unless a
                // bench build is running a profile, so for every other build this is the
                // stationary assignment it always was.
                state.target.position_rad = c2b_stationary_target(axis) +
                                            radians(bench_deg[axis]);
                state.target.velocity_rads = 0.0f;

                // NO SECOND SLEW LIMIT.  advance_commanded() deliberately does not run in
                // this state. The trajectory generator is itself rate limited - its peak
                // rate IS PNU_SLEW by construction, T = 2*pi*A/SLEW - so passing it
                // through the step limiter as well would clip it at every zero crossing,
                // which is exactly where a sinusoid moves fastest, and turn a smooth
                // command into a distorted one with accumulating phase lag.
                state.commanded = state.target;
            }
            // STAGE 2 SUPERVISION.  It runs here, against a stationary command, because
            // that is the only command stage 2 can produce.
            bool axis_moving[AP_PNUGIMBAL_NUM_AXES] = {};
            // THE RELAXED TRACKING BOUND IS NOT THE SAME FLAG, and this is the fix for
            // A28.7.  axis_moving covers the settle window as well as the move, because
            // that is what the dwell-free hold check has to stay off for.  The wider
            // tracking bound must NOT: it is an allowance for following a trajectory, so
            // it belongs to the interval in which a trajectory is actually executing and
            // to no other.  In a DRY RUN the profile sequences and reports while every
            // command is forced to zero, so the axis is genuinely holding a stationary
            // target and is judged at the stationary bound, exactly as it was before the
            // bound was split.
            bool axis_relaxed[AP_PNUGIMBAL_NUM_AXES] = {};
#if PNU_GIMBAL_BENCH_MOVE
            // EXACTLY ONE AXIS AT A TIME.  The other two are supervised against their
            // approved stationary targets here just as they are in READY - a held axis
            // is a held axis whether or not a different axis happens to be moving.
            //
            // IT COVERS THE SETTLE WINDOW AS WELL AS THE MOVE.  When a profile ends the
            // command snaps to exactly zero while the axis is still travelling, so for a
            // moment it is legitimately far from a stationary command - measured at
            // 0.53 deg at SLEW = 5, which the 0.5 deg hold rule faulted INSTANTLY,
            // because the hold rule is the one check with no dwell. The settle window is
            // precisely the interval in which that is expected, so for its duration the
            // axis stays under trajectory supervision: tracking error still applies - at
            // the STATIONARY 1.0 deg bound, because by then the command is stationary and
            // the trajectory allowance has ended with it - as do the envelope and
            // freshness rules, and an axis that is genuinely stuck still faults. What does
            // not apply is a dwell-free hold check against an axis that was told to be
            // somewhere else a few milliseconds ago.
            if (_bench.axis_under_trajectory()) {
                axis_moving[_bench.active_axis()] = true;
            }
            // THE EXECUTION STATE, NOT THE PROFILE PHASE AND NOT THE COMMANDED VELOCITY.
            // C2B_MOVING is entered only where bench_tick() reports Phase::MOVING on a
            // build whose output gate is open - a dry run never reaches it, and SETTLING
            // has already left it - so this one test covers every case the bound is meant
            // for and none that it is not.  Reading the STATE rather than the commanded
            // rate is deliberate: an offset cosine is momentarily stationary at its
            // reversal, which is where a lagging axis is furthest behind, and that is the
            // last moment at which the allowance should evaporate.
            if (_state == State::C2B_MOVING) {
                axis_relaxed[_bench.active_axis()] = true;
            }
#endif
            if (!c2b_supervise(now_ms, axis_moving, axis_relaxed)) {
                return;     // already faulted
            }

            // THE FAIL-CLOSED GATE, read on every tick rather than once.  Nothing
            // requests movement, and if something did this is what would refuse it.
            // Stage 2 added supervision and did NOT open this.
            if (!c2b_movement_permitted()) {
                return;
            }
            return;         // stage 3 puts the movement request handling here
        }

        // C2-B entry.  Structure only: the state it enters commands the angle already
        // being commanded, so this transition moves nothing.
        if (c2b_ready_allowed()) {
            set_state(State::C2B_READY, "C2B reference valid");
#if PNU_GIMBAL_BENCH_MOVE
            // TEMPORARY BENCH PROFILE, see AP_PNUGimbal_BenchMove.h.  Started here and
            // nowhere else: there is no request interface, no trigger parameter and no
            // way to ask for it twice - entry into C2B_READY after an authorised
            // initialisation is the whole of the condition, and the profile's own latch
            // means a second entry cannot re-arm it.
            {
                const char *why = nullptr;
                const float env_deg = _frontend.get_gimbal_move_env_deg();
                const float slew_degs = _frontend.get_slew_rate_degs();
                if (_bench.start(now_ms, slew_degs, env_deg, why)) {
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                                  "PNUGimbal: C2B bench cos 0..%s%.0f deg x%u, SLEW %.1f, "
                                  "T %.2f s",
                                  AP_PNUGimbal_BenchProfile::dir_str(),
                                  (double)AP_PNUGimbal_BenchProfile::AMPLITUDE_DEG,
                                  (unsigned)AP_PNUGimbal_BenchProfile::CYCLES,
                                  (double)slew_degs, (double)_bench.period());
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                                  "PNUGimbal: C2B bench PVEL %.0f, MVENV %.0f, order %s",
                                  (double)_frontend.get_posvel_speed_degs(),
                                  (double)env_deg,
                                  AP_PNUGimbal_BenchProfile::order_str());
                } else {
                    // REPORTED AND REFUSED.  Nothing is widened to make the profile fit.
                    _bench.refuse();
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                                  "PNUGimbal: C2B bench profile refused - %s", why);
                }
            }
#endif
        }
        return;

    case State::MAINTENANCE:
    case State::FAULT:
        // both are terminal until something explicitly clears them.  FAULT is left by
        // request_clear_errors(); MAINTENANCE only by a reboot.
        return;
    }
}

// Where INIT goes once every axis is up and reporting ENABLED.  One copy, so the C2-A path
// cannot drift from the ordinary one over the homing decision - which is the decision that
// says whether the mechanical clamp means anything.
void AP_PNUGimbal_Backend::init_advance(void)
{
    // HOMING is needed once per ORIGIN, not once per INIT.  A second INIT after a
    // cleared fault is still working in the frame the first homing established, so
    // re-running the endpoint search would drive the payload into its stops for no
    // reason.  _homed_this_boot carries that, and invalidate_origin() is the only
    // thing that takes it away again.
    //
    // ARMED AND UNHOMED HAS NO SAFE ANSWER, so it faults.  healthy() is false
    // outside RUN, so the vehicle cannot normally be armed before homing finishes -
    // but ARMING_SKIPCHK bit 16 lets an operator arm anyway, and a fault cleared in
    // flight then arrives here with the aircraft airborne.  Homing must not start
    // mid-air.  Falling through to ALIGN instead is worse than faulting and was the
    // behaviour until this was fixed: the mount would reach RUN with its limits
    // relative to wherever the drive's encoder happened to sit, the mechanical
    // clamp protecting nothing, and healthy() reporting that all was well.
    const bool armed = hal.util->get_soft_armed();
    if (!_homing_enabled) {
        // CAN_Dn_PNU_HOME is 0, so the zero is wherever the mount powered up -
        // the encoder is relative and its zero does not persist.  The mechanical
        // clamp therefore protects nothing and the zero has to be set by hand.
        // Said once per boot rather than left to be discovered.
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "PNUGimbal: PNU_HOME=0, zero not found - limits are relative");
        // GIMBAL-005a stage 4, policy A+.  The line above has always been true;
        // this one says what it means for an operator, because "relative" is easy
        // to read as a detail rather than as "the clamp protects nothing".
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "PNUGimbal: position UNCALIBRATED, stops not protected");
        set_state(State::ALIGN, "all axes enabled, homing skipped");
    } else if (_homed_this_boot) {
        set_state(State::ALIGN, "already homed this boot");
    } else if (armed) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: armed and not homed - mount refused");
        set_state(State::FAULT, "armed and not homed");
    } else {
        set_state(State::HOMING, "all axes enabled");
    }
}

// Transmission is permitted in RUN, during startup while commands are being queued, and
// in MAINTENANCE or FAULT only for as long as it takes the queued disable to go out.
bool AP_PNUGimbal_Backend::allow_transmit(void) const
{
    switch (_state) {
    case State::INIT:
    case State::HOMING:
    case State::ALIGN:
    case State::RUN:
    case State::HOLD:
    case State::C2B_READY:
    case State::C2B_MOVING:
    case State::COMMISSION:
        return true;
    case State::MAINTENANCE:
    case State::FAULT:
        return any_pending();
    case State::STANDBY:
        // GIMBAL-001 stage B.  THE DELAY IS ONLY MEANINGFUL IF THE BUS IS SILENT, so this
        // is the guarantee rather than an optimisation.  enter_init() has not run, so
        // nothing is pending either - but a false here is what makes "no universal and no
        // motion command during the delay" a property of the state machine instead of a
        // property of what happens to be queued.
        return false;
    }
    return false;
}

bool AP_PNUGimbal_Backend::all_axes_enabled(void) const
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (!_axis[axis].feedback.valid) {
            return false;
        }
        if (!status_is_enabled(_axis[axis].feedback.status)) {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage B : the repeated-ENABLE probe.
//
// WHAT IT IS.  While INIT is waiting, re-queue the universal ENABLE every
// AP_PNUGIMBAL_PROBE_PERIOD_MS instead of sending it once.  Nothing else changes: it is
// the same frame on the same id with the same payload that enter_init() already sends,
// FF FF FF FF FF FF FF FC, and the GLII manual's section 3 gives it no motion semantics
// of any kind.  It is idempotent on a drive that is already enabled.
//
// WHY IT MIGHT MATTER.  If the drive answers only the frames it receives - which is what
// the bench suggests and what nothing in the manual contradicts - then a driver that
// speaks once and falls silent can observe at most one feedback frame per boot, before
// any ground station is listening, and the axis then times out at 520 ms.  Repeating the
// command makes INIT an observation window instead of a single shot.
//
// WHAT IT IS NOT.  It is not a keep-alive for RUN, it is not a feedback-rate decision,
// and it does not make a single-motor rig reach RUN - all_axes_enabled() is untouched and
// still wants three axes.  It is a bench instrument with a five second ceiling.
//
// WHY IT HAS TO BE ABLE TO GIVE UP.  The un-probed driver puts six frames on the bus and
// stops, so a bus with nothing on it costs six unacknowledged transmissions.  A repeating
// command does not have that natural end, and an interface transmitting into a bus with no
// acknowledging peer is the one way this feature could make things worse than it found
// them.  So the probe watches the interface's own counters and stops.
// ---------------------------------------------------------------------------

const char *AP_PNUGimbal_Backend::probe_stop_reason(bool armed, bool busoff,
                                                    uint32_t tx_success_delta,
                                                    uint32_t tx_failed_delta)
{
    // ARMED FIRST.  INIT is reachable in flight - a fault cleared by an operator returns
    // the mount here with the aircraft airborne - and a bench instrument has no business
    // adding bus load in that situation whatever else is true.
    if (armed) {
        return "armed";
    }
    if (busoff) {
        return "bus off";
    }
    // NOT ONE FRAME HAS BEEN ACKNOWLEDGED and this many have failed.  Both halves are
    // needed: failures alongside successes are ordinary congestion on a shared bus and
    // are not this probe's business, while failures with no success at all means there is
    // nothing out there to talk to and repeating the question cannot change that.
    if ((tx_success_delta == 0) && (tx_failed_delta >= AP_PNUGIMBAL_PROBE_MAX_TX_FAILS)) {
        return "no CAN TX";
    }
    return nullptr;
}

uint32_t AP_PNUGimbal_Backend::probe_tx_success_delta(void) const
{
    const AP_HAL::CANIface::bus_stats_t *stats = _frontend.get_can_statistics();
    if (stats == nullptr) {
        // No counters from this HAL.  Report a success so the "no CAN TX" rule can never
        // fire on missing information - the armed and bus-off rules still apply, and INIT
        // still ends the probe after five seconds.
        return 1;
    }
    return stats->tx_success - _probe_base_tx_success;
}

uint32_t AP_PNUGimbal_Backend::probe_tx_failed_delta(void) const
{
    // The deferred half, and the only half a bus with no peer produces.  send_frame()
    // succeeds for such a frame - the interface accepts it into a mailbox quite happily -
    // and it is counted here milliseconds later when the deadline passes with no
    // acknowledgement.
    uint32_t failed = _frontend.get_tx_error_count() - _probe_base_tx_err;

    const AP_HAL::CANIface::bus_stats_t *stats = _frontend.get_can_statistics();
    if (stats != nullptr) {
        failed += (stats->tx_timedout - _probe_base_tx_timedout) +
                  (stats->tx_abort - _probe_base_tx_abort);
    }
    return failed;
}

// Re-baseline the interface counters the three delta helpers subtract from.  The stage B
// probe takes its baseline on its first tick; the stage C2-A hold window takes one of its
// own when it opens, so "CAN failures during the hold" means during the hold.  They cannot
// collide: CAN_Dn_PNU_GRUN replaces the whole of INIT's ordinary path, run_probe()
// included.
void AP_PNUGimbal_Backend::snapshot_can_base(void)
{
    _probe_base_valid = true;
    _probe_base_tx_err = _frontend.get_tx_error_count();
    _probe_base_tx_success = 0;
    _probe_base_tx_timedout = 0;
    _probe_base_tx_abort = 0;
    _probe_base_busoff = 0;
    const AP_HAL::CANIface::bus_stats_t *stats = _frontend.get_can_statistics();
    if (stats != nullptr) {
        _probe_base_tx_success = stats->tx_success;
        _probe_base_tx_timedout = stats->tx_timedout;
        _probe_base_tx_abort = stats->tx_abort;
        _probe_base_busoff = stats->num_busoff_err;
    }
}

bool AP_PNUGimbal_Backend::probe_busoff(void) const
{
    if (_frontend.can_is_busoff()) {
        return true;
    }
    const AP_HAL::CANIface::bus_stats_t *stats = _frontend.get_can_statistics();
    // is_busoff() is cleared by the interface on its next select(), so a recovery that
    // happened between two of this driver's ticks is only visible as a change in the
    // cumulative count.
    return (stats != nullptr) && (stats->num_busoff_err != _probe_base_busoff);
}

void AP_PNUGimbal_Backend::run_probe(uint32_t now_ms)
{
    if (!_probe_enabled || _probe_stopped) {
        return;
    }

    if (!_probe_base_valid) {
        // Sampled on the first probe tick of this INIT rather than at enter_init(), so the
        // six frames enter_init() itself queued are NOT charged to the probe.  Whether
        // those six were acknowledged is a separate question and the operator reads it
        // from the absolute counters.
        snapshot_can_base();
    }

    const char *stop = probe_stop_reason(hal.util->get_soft_armed(), probe_busoff(),
                                         probe_tx_success_delta(), probe_tx_failed_delta());
    if (stop != nullptr) {
        _probe_stopped = true;
        // WARNING, and edge triggered: the probe stopping is the answer to the question
        // the probe was asked, not a nuisance.
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "PNUGimbal: ENABLE probe stopped, %s (%u sent)",
                      stop, (unsigned)_probe_cnt);
        return;
    }

    if ((_probe_cnt != 0) &&
        ((now_ms - _probe_last_ms) < AP_PNUGIMBAL_PROBE_PERIOD_MS)) {
        return;
    }
    _probe_last_ms = now_ms;
    _probe_cnt++;

    // The same call enter_init() makes.  It sets PENDING_ENABLE on every axis and clears
    // PENDING_DISABLE; transmit() then sends one universal per axis per tick and clears
    // each bit only on a successful send.  Nothing new reaches the bus.
    queue_enable(true);
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C1 : sequential Pos-Vel communication commissioning.
//
// WHAT THE BENCH ESTABLISHED, 2026-12-07, one unloaded GL60 II:
//   - a Pos-Vel command is answered with feedback even when NO enable was ever sent;
//   - Pos-Vel(0 rad, 0 rad/s) does not rotate the shaft toward the target, at 10 Hz or
//     at 100 Hz;
//   - but under manual torque the drive RESISTS and holds its current position, so the
//     frame is not torque free and the speed limit bounds the reference slew, not the
//     effort;
//   - the position field reports where the shaft actually is, not the commanded zero.
//
// WHAT IT DID NOT ESTABLISH: any bound on that holding torque, anything under load, and
// anything about a drive that is faulted.  GIMBAL-006 is unchanged by all of this.
//
// SEQUENTIAL ONSET, CUMULATIVE MAINTENANCE.  Axes start in order, but an axis that has
// answered KEEPS BEING PROBED for the rest of the run.  Stopping it would be wrong rather
// than merely wasteful: AP_PNUGIMBAL_FB_TIMEOUT_MS is 500 ms and check_feedback_timeout()
// runs every tick in every state, so on a drive that answers only what it is asked, the
// first axis would go stale while the third was still being probed.
// ---------------------------------------------------------------------------

AP_PNUGimbal_Backend::CommVerdict
AP_PNUGimbal_Backend::comm_judge(bool fb_valid, bool new_frame, bool enabled, bool fault,
                                 bool seen_any, uint32_t elapsed_ms, uint32_t budget_ms)
{
    // Appendix 1 item 6 - "abort if the feedback Status/Error value is not 1" - and the
    // fault half of it comes first, because a drive reporting overcurrent or an
    // overtemperature is not a commissioning result to wait out.
    if (fault) {
        return CommVerdict::FAILED_FAULT;
    }
    // BOTH HALVES ARE REQUIRED.  A frame proves the wire works; the status nibble is the
    // only thing that says the drive is in control mode, and Q1 established that this
    // drive answers whether or not it was ever enabled.
    if (fb_valid && new_frame && enabled) {
        return CommVerdict::DETECTED;
    }
    if (elapsed_ms >= budget_ms) {
        // The two failures are different faults with different fixes: one is a wiring,
        // id or bitrate problem, the other is a drive that is talking but not in control
        // mode.  Reporting them as one would send an operator to the wrong place.
        return seen_any ? CommVerdict::FAILED_STATUS : CommVerdict::FAILED_SILENT;
    }
    return CommVerdict::WAIT;
}

AP_PNUGimbal_Backend::VerifyVerdict
AP_PNUGimbal_Backend::comm_verify_judge(bool fb_valid, bool enabled, bool fault,
                                        uint32_t answers, uint32_t elapsed_ms,
                                        uint32_t max_age_ms)
{
    // Losing validity outright is reported separately from a gap, because they are
    // different drives: one stopped, the other is answering unreliably.
    if (!fb_valid) {
        return VerifyVerdict::FAILED_QUIET;
    }
    if (fault || !enabled) {
        return VerifyVerdict::FAILED_STATUS;
    }
    // THE WORST GAP, NOT THE CURRENT ONE.  An axis can look perfectly healthy on the tick
    // it is judged and still have gone silent for 400 ms inside the window.  Counting
    // frames cannot see that; this is the check that can.
    if (max_age_ms > AP_PNUGIMBAL_COMM_MAX_AGE_MS) {
        return VerifyVerdict::FAILED_GAP;
    }
    if ((answers >= AP_PNUGIMBAL_COMM_MIN_ANSWERS) &&
        (elapsed_ms >= AP_PNUGIMBAL_COMM_VERIFY_MS)) {
        return VerifyVerdict::VERIFIED;
    }
    // BOTH conditions above are required, so a drive answering faster than the probe
    // period cannot shorten the window and a slow one cannot pass on duration alone.
    if (elapsed_ms >= AP_PNUGIMBAL_COMM_VERIFY_MAX_MS) {
        return VerifyVerdict::FAILED_SLOW;
    }
    return VerifyVerdict::WAIT;
}

// Clear every per-axis counter the sequence keeps, and name the caller.  Shared by C1's
// enter_commission() and C2-A's enter_init() so neither can forget one of them.
void AP_PNUGimbal_Backend::comm_reset(uint32_t now_ms, const char *tag)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _comm[axis] = CommState::IDLE;
        _comm_probe_last_ms[axis] = 0;
        _comm_probes[axis] = 0;
        _comm_valid[axis] = 0;
        _comm_last_fc[axis] = 0;
        _comm_seen_any[axis] = false;
        _comm_fail[axis] = nullptr;
        _probe_due[axis] = false;
        _comm_detected_ms[axis] = 0;
        _comm_max_age_ms[axis] = 0;
        // NOTHING IS COMMANDED WHILE THE SEQUENCE RUNS.  allow_motion() is false in
        // COMMISSION and in INIT so send_motion() cannot run anyway; this makes it true of
        // the data as well as of the control flow.
        _axis[axis].target_valid = false;
    }

    _comm_started_ms = now_ms;
    _comm_tag = tag;
}

// Cancel every outstanding probe request.  comm_finish() does this as part of ending a C1
// run; C2-A needs it on its own, because its sequence ends by carrying on rather than by
// finishing - and a probe left due would otherwise fire once more out of ALIGN.
void AP_PNUGimbal_Backend::comm_stop(void)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _probe_due[axis] = false;
    }
}

void AP_PNUGimbal_Backend::enter_commission(void)
{
    const uint32_t now_ms = AP_HAL::millis();

    comm_reset(now_ms, "C1");

    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                  "PNUGimbal: C1 commissioning, %s probe, no zero-set, no RUN",
                  "Pos-Vel(0,0)");
    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                  "PNUGimbal: C1 needs %u answers over %u ms per axis to VERIFY",
                  (unsigned)AP_PNUGIMBAL_COMM_MIN_ANSWERS,
                  (unsigned)AP_PNUGIMBAL_COMM_VERIFY_MS);

    comm_begin_axis(0, now_ms);
}

void AP_PNUGimbal_Backend::comm_set(uint8_t axis, CommState state)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    _comm[axis] = state;
}

void AP_PNUGimbal_Backend::comm_begin_axis(uint8_t axis, uint32_t now_ms)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    _comm_axis = axis;
    _comm_axis_started_ms = now_ms;
    comm_set(axis, CommState::CLEARING);

    // One axis, one CLEAR.  The ENABLE follows only once this has left the mailbox, so
    // the order on the wire is deterministic: CLEAR, then ENABLE, then probes.
    queue_clear_errors(axis);

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: %s %s: CLEAR+ENABLE requested (id %u)",
                  _comm_tag, axis_name(axis), (unsigned)_frontend.get_motor_id(axis));
}

// Count whatever arrived since the last tick.  Returns true if this tick saw a frame the
// previous one did not - which, in PROBING and after at least one probe has gone out, is
// a response to that probe.  frame_cnt is incremented by handle_frame() on every ACCEPTED
// frame, so it has already passed the Master ID, DLC and motor-id checks.
bool AP_PNUGimbal_Backend::comm_account(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return false;
    }
    const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
    if (fb.frame_cnt == _comm_last_fc[axis]) {
        return false;
    }
    _comm_last_fc[axis] = fb.frame_cnt;
    _comm_seen_any[axis] = true;
    if (fb.valid && status_is_enabled(fb.status)) {
        _comm_valid[axis]++;
    }
    return true;
}

void AP_PNUGimbal_Backend::comm_schedule_probe(uint8_t axis, uint32_t now_ms)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    // FIRST PROBE IMMEDIATELY, then on the period.  Waiting a period before the first one
    // would spend a tenth of the axis budget proving nothing.
    if ((_comm_probes[axis] != 0) &&
        ((now_ms - _comm_probe_last_ms[axis]) < AP_PNUGIMBAL_PROBE_PERIOD_MS)) {
        return;
    }
    _probe_due[axis] = true;
}

void AP_PNUGimbal_Backend::probe_sent(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    _probe_due[axis] = false;
    _comm_probe_last_ms[axis] = AP_HAL::millis();
    _comm_probes[axis]++;
}

// GIMBAL-001 stage C1's run, and nothing else: every exit is comm_finish(), which lands
// in FAULT.  The sequence itself is shared with C2-A and lives in run_comm_sequence().
void AP_PNUGimbal_Backend::run_commission(uint32_t now_ms)
{
    const char *reason = "?";
    switch (run_comm_sequence(now_ms, reason)) {
    case CommOutcome::RUNNING:
        return;
    case CommOutcome::COMPLETE:
        comm_finish(true, reason);
        return;
    case CommOutcome::FAILED:
        comm_finish(false, reason);
        return;
    }
}

AP_PNUGimbal_Backend::CommOutcome
AP_PNUGimbal_Backend::run_comm_sequence(uint32_t now_ms, const char *&reason)
{
    // ARMED ENDS IT, AND IS CHECKED BEFORE ANYTHING ELSE.  Neither of the two modes that
    // run this sequence has any business on a bus with an armed aircraft on it, whatever
    // else is true.
    if (hal.util->get_soft_armed()) {
        reason = "armed";
        return CommOutcome::FAILED;
    }

    // A CAP ON THE WHOLE RUN, not only on each axis.  Every per-axis path below is bounded,
    // so this cannot normally fire; it exists so that no future arrangement of partial
    // failures can leave the sequence transmitting indefinitely.
    if ((now_ms - _comm_started_ms) > AP_PNUGIMBAL_COMM_TOTAL_MS) {
        reason = "verification timeout";
        return CommOutcome::FAILED;
    }

    // ---- keep every detected axis alive, and watch how fresh it actually is ----------
    // The period is a REQUEST, not a guarantee: the driver thread can be late and a send
    // can be refused.  So freshness is judged from feedback.valid, which
    // check_feedback_timeout() maintains from the frame's own arrival time.
    uint8_t verified = 0;
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const CommState cs = _comm[axis];
        if ((cs != CommState::DETECTED) && (cs != CommState::VERIFIED)) {
            continue;
        }

        // Probe first, account second, judge last, so the judgement sees this tick's frame.
        comm_schedule_probe(axis, now_ms);
        IGNORE_RETURN(comm_account(axis));

        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        if (fb.valid) {
            const uint32_t age_ms = now_ms - fb.last_update_ms;
            if (age_ms > _comm_max_age_ms[axis]) {
                _comm_max_age_ms[axis] = age_ms;
            }
        }

        // ONE JUDGEMENT FOR BOTH STATES.  An axis that has already verified is held to the
        // same standard for the rest of the run - it keeps being probed, so it keeps having
        // to answer, and it cannot die quietly while the last axis is still being detected.
        // Its answer count and elapsed time only grow, so the judge simply keeps returning
        // VERIFIED until something goes wrong.
        const bool fault = fb.valid && status_is_fault(fb.status);
        const VerifyVerdict verdict =
            comm_verify_judge(fb.valid, status_is_enabled(fb.status), fault,
                              _comm_valid[axis], now_ms - _comm_detected_ms[axis],
                              _comm_max_age_ms[axis]);

        switch (verdict) {
        case VerifyVerdict::WAIT:
            continue;

        case VerifyVerdict::VERIFIED:
            verified++;
            if (cs == CommState::DETECTED) {
                comm_set(axis, CommState::VERIFIED);
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                              "PNUGimbal: %s %s VERIFIED %u answers in %u ms, worst gap %u ms",
                              _comm_tag, axis_name(axis), (unsigned)_comm_valid[axis],
                              (unsigned)(now_ms - _comm_detected_ms[axis]),
                              (unsigned)_comm_max_age_ms[axis]);
            }
            continue;

        case VerifyVerdict::FAILED_QUIET:
            _comm_fail[axis] = "went quiet";
            break;
        case VerifyVerdict::FAILED_STATUS:
            _comm_fail[axis] = "stopped reporting ENABLED";
            break;
        case VerifyVerdict::FAILED_GAP:
            _comm_fail[axis] = "feedback gap too long";
            break;
        case VerifyVerdict::FAILED_SLOW:
            _comm_fail[axis] = "too few answers to verify";
            break;
        }

        comm_set(axis, CommState::FAILED);
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: %s %s FAILED verify - %s (%u answers, worst gap %u ms)",
                      _comm_tag, axis_name(axis), _comm_fail[axis],
                      (unsigned)_comm_valid[axis], (unsigned)_comm_max_age_ms[axis]);
        reason = _comm_fail[axis];
        return CommOutcome::FAILED;
    }

    // COMPLETION MOVED HERE FROM THE DETECTION BRANCH.  Detection starts the next axis;
    // only sustained verification on every axis ends the run.
    if (verified == AP_PNUGIMBAL_NUM_AXES) {
        reason = "all axes verified";
        return CommOutcome::COMPLETE;
    }

    // ---- the axis under test ---------------------------------------------------------
    const uint8_t axis = _comm_axis;
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return CommOutcome::RUNNING;
    }
    AxisState &state = _axis[axis];

    switch (_comm[axis]) {

    case CommState::CLEARING:
        if (axis_pending(axis)) {
            return CommOutcome::RUNNING;    // the CLEAR has not left the mailbox yet
        }
        comm_set(axis, CommState::ENABLING);
        // Kept as a one-time step even though Q1 showed the drive answers without it:
        // the status nibble has to read ENABLED for this axis to pass, and asking is
        // cheap.  No feedback is EXPECTED from it - stage B proved none comes.
        queue_enable_axis(axis, true);
        return CommOutcome::RUNNING;

    case CommState::ENABLING:
        if (axis_pending(axis)) {
            return CommOutcome::RUNNING;
        }
        comm_set(axis, CommState::PROBING);
        // Baseline here, so "a new frame" means one that arrived after the probing began
        // rather than one left over from a previous axis' traffic.
        _comm_last_fc[axis] = state.feedback.frame_cnt;
        _comm_seen_any[axis] = false;
        return CommOutcome::RUNNING;

    case CommState::PROBING: {
        comm_schedule_probe(axis, now_ms);

        const bool new_frame = comm_account(axis);
        // A frame only counts as an ANSWER once a probe has actually reached the
        // interface.  Without this, an autonomously transmitting drive would be credited
        // to a probe that had not gone out.
        const bool answered = new_frame && (_comm_probes[axis] > 0);
        const bool fault = state.feedback.valid && status_is_fault(state.feedback.status);

        const CommVerdict verdict =
            comm_judge(state.feedback.valid, answered,
                       status_is_enabled(state.feedback.status), fault,
                       _comm_seen_any[axis], now_ms - _comm_axis_started_ms,
                       AP_PNUGIMBAL_COMM_AXIS_MS);

        switch (verdict) {
        case CommVerdict::WAIT:
            return CommOutcome::RUNNING;

        case CommVerdict::DETECTED:
            comm_set(axis, CommState::DETECTED);
            _comm_detected_ms[axis] = now_ms;
            _comm_max_age_ms[axis] = 0;
            // DETECTION, NOT A PASS.  The wording says so, because the cold-start bench run
            // showed how little one answered probe is worth.
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "PNUGimbal: %s %s detected st 0x%x pos %.1fdeg, verifying",
                          _comm_tag, axis_name(axis), (unsigned)state.feedback.status,
                          (double)degrees(state.feedback.position_rad));
            // Start the next axis at once and let this one verify alongside it.  Running
            // the windows in series instead would triple the run for no extra evidence -
            // every axis is probed every tick regardless of which one is under test.
            for (uint8_t next = 0; next < AP_PNUGIMBAL_NUM_AXES; next++) {
                if (_comm[next] == CommState::IDLE) {
                    comm_begin_axis(next, now_ms);
                    return CommOutcome::RUNNING;
                }
            }
            return CommOutcome::RUNNING;

        case CommVerdict::FAILED_FAULT:
            _comm_fail[axis] = "drive reported a fault";
            break;
        case CommVerdict::FAILED_STATUS:
            _comm_fail[axis] = "answered but never ENABLED";
            break;
        case CommVerdict::FAILED_SILENT:
            _comm_fail[axis] = "no feedback";
            break;
        }

        comm_set(axis, CommState::FAILED);
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: %s %s FAILED - %s (st 0x%x, %u probes)",
                      _comm_tag, axis_name(axis), _comm_fail[axis],
                      (unsigned)state.feedback.status, (unsigned)_comm_probes[axis]);
        // THE SEQUENCE STOPS AT THE FIRST FAILURE and does not try the next axis.  A
        // bench with one motor therefore ends with that motor DETECTED and the run
        // FAILED, which is the honest description of what happened.
        reason = _comm_fail[axis];
        return CommOutcome::FAILED;
    }

    case CommState::IDLE:
    case CommState::DETECTED:
    case CommState::VERIFIED:
    case CommState::FAILED:
        break;
    }

    return CommOutcome::RUNNING;
}

void AP_PNUGimbal_Backend::comm_finish(bool ok, const char *reason)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _probe_due[axis] = false;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: %s %s %s, %u probes %u answers, worst gap %u ms%s%s",
                      _comm_tag, axis_name(axis), comm_state_str(_comm[axis]),
                      (unsigned)_comm_probes[axis], (unsigned)_comm_valid[axis],
                      (unsigned)_comm_max_age_ms[axis],
                      (_comm_fail[axis] != nullptr) ? " - " : "",
                      (_comm_fail[axis] != nullptr) ? _comm_fail[axis] : "");
    }

    GCS_SEND_TEXT(ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_CRITICAL,
                  "PNUGimbal: C1 %s (%s) - motors now disabled",
                  ok ? "COMPLETE" : "FAILED", reason);

    // D2.  Latched for the rest of the boot: FAULT is terminal, and the reason this run
    // reached it does not stop being true.  MAINTENANCE is deliberately untouched.
    _zero_locked_by_commission = true;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: zero-set locked out, reboot to clear");

    // D3.  ONLY on a successful run.  A failed one is a real loss of feedback and keeps
    // the warning it has always had.
    _commission_silence_expected = ok;

    // THE EXISTING SAFE SHUTDOWN, unchanged: set_state(FAULT) invalidates the origin,
    // queues the ALL-AXIS disable and clears every target, and allow_transmit() then
    // returns any_pending() so the disable goes out and the driver falls silent.
    //
    // THE DISABLE REMOVES HOLDING TORQUE.  During commissioning the drive is holding its
    // position against disturbance; after the disable it is not, and an axis carrying a
    // payload will move under gravity.  That hazard belongs to the mechanical setup, not
    // to this code, and the bench procedure requires an unloaded axis for it.
    set_state(State::FAULT, ok ? "commissioning complete" : "commissioning failed");
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C2-A : the initial current-position hold.
//
// WHAT IT IS.  Once every axis has been detected and VERIFIED by the same sequence C1
// uses, the driver takes one measurement no older than AP_PNUGIMBAL_SEED_MAX_AGE_MS,
// commands exactly that angle for AP_PNUGIMBAL_HOLD_MS, and watches what happens.  It is
// the first time this driver has sent a Pos-Vel frame carrying a NON-ZERO speed limit to a
// real motor, and the whole design of the window is that the target it carries is the
// angle the drive itself has just reported - so the commanded movement is zero by
// construction rather than by trusting a limit.
//
// WHAT IT IS NOT.  It is not stabilisation, it is not a mount mode, and it does not end in
// movement: when the window closes the driver enters RUN still holding the same angle,
// because what would move it is C2-B and C2-B is not written.  set_target() refuses every
// mount target for the whole session.
//
// THE TARGET IS WRITTEN DIRECTLY AND NOT THROUGH set_target().  set_target() clamps to
// +-CAN_Dn_PNU_MRLL/MPIT/MYAW about the midpoint, and with no homing there is no midpoint:
// the clamp is centred on the encoder zero.  Two of the three angles measured on the
// 2026-12-07 bench - roll -31.1 deg against a 30 deg clamp, yaw +35.4 against 20 - lie
// outside it.  Pushing the hold target through that clamp would turn the hold into a
// 15 degree correction sweep on its first frame, which is precisely the movement this
// stage exists to prevent.  AN ENCODER READING OUTSIDE THE CONFIGURED BOUNDS IS REPORTED
// AND HELD, NEVER CORRECTED.
// ---------------------------------------------------------------------------

// Every axis reporting, ENABLED, and carrying a sample young enough to command against.
bool AP_PNUGimbal_Backend::align_fresh(uint32_t now_ms, const char *&reason) const
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        if (!fb.valid) {
            reason = "no feedback";
            return false;
        }
        if (!status_is_enabled(fb.status)) {
            reason = "not enabled";
            return false;
        }
        if ((now_ms - fb.last_update_ms) > AP_PNUGIMBAL_SEED_MAX_AGE_MS) {
            reason = "measurement stale";
            return false;
        }
    }
    reason = nullptr;
    return true;
}

// The whole of the hold's effect on what gets transmitted, with nothing that reports to a
// ground station - so the one property that matters, that the commanded angle is the
// measured angle AND IS NOT CLAMPED, can be proved in a unit test.  GCS::_singleton is
// nullptr in a test binary and any statustext there is a segfault.
// GIMBAL-001 stage C2-A diagnostic Zero Setting, CAN_Dn_PNU_GZRO.  THE ONLY EXCEPTION TO
// THE ZERO-SETTING LOCKOUT, and it is written as a bypass of zero_allowed() rather than as
// a new case inside it, so that the ordinary rule keeps exactly the shape it has.
//
// WHY THE BYPASS IS NOT A WEAKENING.  zero_allowed() refuses C2-A because init() sets
// _zero_locked_by_commission for the whole boot, and the hazard it names is an OPERATOR
// reaching for a zero AFTER a C2 session has ended in FAULT having printed three
// uncalibrated angles.  That hazard is about a human acting on a misleading display at the
// end of a run.  This call happens at the other end: in ALIGN, before any motion is
// commanded, before any FAULT, while the drives are being told Pos-Vel(0,0) - and only
// because the operator set a second parameter and rebooted.  The two do not overlap, and
// request_zero() - the path a human reaches - is untouched and still refuses.
//
// EVERY CONDITION BELOW IS REQUIRED.  The one carrying the weight is _zero_diag_sent,
// which is boot scoped and never cleared: this runs once per axis per boot no matter how
// the state machine is driven afterwards.
void AP_PNUGimbal_Backend::zero_diag_send(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    if (!_run_probe_enabled || !_zero_diag_enabled ||
        (_state != State::ALIGN) || _zero_diag_sent[axis] ||
        hal.util->get_soft_armed()) {
        // Reaching here means the caller is not the one place this was written for, so the
        // run ends rather than the zero being skipped quietly.
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "PNUGimbal: C2 zero refused for %s",
                      axis_name(axis));
        set_state(State::FAULT, "C2 zero refused");
        return;
    }
    _zero_diag_sent[axis] = true;
    queue_zero(axis);
}

// Walks all three axes from "not yet zeroed" to "zero-confirmed".  Returns true only when
// every axis has latched, which is the single gate on opening the speed limit.
bool AP_PNUGimbal_Backend::zero_diag_run(uint32_t now_ms)
{
    if (_zero_diag_done) {
        return true;
    }
    if (_zero_diag_started_ms == 0) {
        _zero_diag_started_ms = now_ms;
        // SAID AT THE MOMENT IT HAPPENS, not in init().  A warning emitted during init is
        // routinely missed on a USB GCS that is still enumerating - the same reason
        // CAN_Dn_PNU_GDLY exists - and this is the one that has to be read, because the
        // parameter is persistent and nothing else reminds the operator it is still set.
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "PNUGimbal: C2 GZRO set - ZEROING ALL 3 DRIVES NOW");
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "PNUGimbal: C2 set GZRO 0 or every boot re-zeroes");
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 tol %.1f deg, window %u ms",
                      (double)AP_PNUGIMBAL_ZERODIAG_TOL_DEG,
                      (unsigned)AP_PNUGIMBAL_ZERODIAG_WAIT_MS);
    }

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (_zero_diag_ok[axis]) {
            continue;
        }
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;

        if (!_zero_diag_sent[axis]) {
            if (!fb.valid) {
                continue;               // align_fresh() has already guaranteed this
            }
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 zero %s req at %.2f deg",
                          axis_name(axis), (double)degrees(fb.position_rad));
            zero_diag_send(axis);
            continue;                   // queued only; the baseline is NOT taken yet
        }

        // ACCEPTED BY THE DRIVER, not merely queued.  The axis pending bit clears only
        // after send_frame() has taken the universal, and transmit() sends universals
        // ahead of motion, so it goes out before the next Pos-Vel(0,0) of the probe.
        if (axis_pending(axis)) {
            continue;
        }

        if (!_zero_diag_based[axis]) {
            // THE BASELINE BELONGS HERE, AFTER ACCEPTANCE - not at queue time.  Between
            // queueing and transmission the drive is still reporting its OLD position, and
            // those frames advance frame_cnt; a baseline taken at queue time would let one
            // of them pass as post-zero and confirm against a pre-zero angle.
            //
            // ACCEPTANCE IS STILL NOT PROOF THE DRIVE HAS ACTED.  The frame has left the
            // controller, nothing more; the drive may answer once or twice more from its
            // old origin before the zero takes effect.  That is exactly why confirmation
            // below is a WINDOW and not a verdict on the first sample.
            _zero_diag_based[axis] = true;
            _zero_diag_fc[axis] = fb.frame_cnt;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 zero %s sent, base f%u",
                          axis_name(axis), (unsigned)fb.frame_cnt);
            continue;
        }

        // FRESH FEEDBACK ONLY.  frame_cnt advances once per accepted frame, so a count
        // strictly greater than the baseline is a sample the drive produced after the zero
        // left.  A retained pre-zero reading can never satisfy this, which is the point:
        // the pre-zero angle is exactly the value that would wrongly confirm.
        if (!fb.valid || (fb.frame_cnt <= _zero_diag_fc[axis])) {
            continue;
        }
        const float pos_deg = degrees(fb.position_rad);
        if (!_zero_diag_shown[axis]) {
            _zero_diag_shown[axis] = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 zero %s post %.3f deg f%u",
                          axis_name(axis), (double)pos_deg, (unsigned)fb.frame_cnt);
        }
        // A SAMPLE OUTSIDE THE TOLERANCE IS NOT A FAILURE, it is simply not yet a
        // confirmation.  The axis keeps its full window; only the window expiring below
        // ends the run.  This is what lets the drive answer once or twice more from its
        // old origin without aborting a test that was about to succeed.
        if (fabsf(pos_deg) > AP_PNUGIMBAL_ZERODIAG_TOL_DEG) {
            continue;
        }
        // LATCHED FOR THE REST OF THE SESSION, on the FIRST qualifying sample.  Step 4 of
        // the operator's requirement: a small offset appearing later does not revoke this,
        // because against Position KI = 0 a loaded axis is expected to sit slightly off
        // its target.  From here the 2 deg movement guard is this axis's protection.
        _zero_diag_ok[axis] = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 zero %s confirmed %.3f deg",
                      axis_name(axis), (double)pos_deg);
    }

    // NO SIMULTANEITY REQUIREMENT.  Each axis latches on its own tick and keeps the latch;
    // this only asks whether all three have done so by now.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (!_zero_diag_ok[axis]) {
            if ((now_ms - _zero_diag_started_ms) > AP_PNUGIMBAL_ZERODIAG_WAIT_MS) {
                // ONE MESSAGE, TWO FAILURES, told apart by the angle.  No qualifying
                // sample inside the window is either "the drive never answered" or "it
                // answered and never came within tolerance"; _zero_diag_shown says which.
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                              "PNUGimbal: C2 zero %s FAILED at %.3f deg%s", axis_name(axis),
                              (double)degrees(_axis[axis].feedback.position_rad),
                              _zero_diag_shown[axis] ? "" : ", no post-zero data");
                // Out through the ordinary path, which disables every motor.  No speed
                // limit has been opened, so nothing has been asked to move.
                set_state(State::FAULT, "zero confirmation timeout");
            }
            return false;
        }
    }

    _zero_diag_done = true;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 all 3 axes zero-confirmed");

    // GIMBAL-001 stage C2-B.  THIS IS THE ONLY PLACE A SESSION REFERENCE IS ESTABLISHED,
    // and it is deliberately here rather than anywhere later: this is the one instant in
    // the session where all three drives have been zeroed and each has confirmed against
    // its own freshly received post-zero feedback.  Nothing afterwards re-establishes it.
    c2b_set_reference();
    return true;
}

// ---- GIMBAL-001 stage C2-B, stage 1 ------------------------------------------------
//
// Structure, reference bookkeeping and target semantics.  NO SUPERVISION, AND THEREFORE
// NO MOVEMENT: see c2b_movement_permitted().

bool AP_PNUGimbal_Backend::c2b_establish_reference(void)
{
    if (_c2b_ref_valid) {
        return false;           // one reference per session; nothing re-establishes it
    }
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        // 0.0 rad by construction - it is what the drives were just zeroed to and
        // confirmed against.  Written explicitly so the frame has a name and a reader
        // does not have to infer it.
        _c2b_zero_rad[axis] = 0.0f;
        // The approved stationary target starts AT the session zero, which is also where
        // hold_seed_targets() has just put the command.  So C2B_READY, whenever it is
        // entered, commands the angle already being commanded.
        _c2b_hold_rad[axis] = _c2b_zero_rad[axis];
    }
    _c2b_ref_valid = true;
    return true;
}

bool AP_PNUGimbal_Backend::c2b_clear_reference(void)
{
    if (!_c2b_ref_valid) {
        return false;
    }
    _c2b_ref_valid = false;
    // The approved stationary target goes with it.  Leaving a target behind an invalid
    // reference would leave a number that means nothing - expressed in a frame the
    // driver has just stopped believing in - available to whatever reads it next.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _c2b_zero_rad[axis] = 0.0f;
        _c2b_hold_rad[axis] = 0.0f;
        _c2b_track[axis] = TrackState{};
        _c2b_osc[axis] = OscState{};
        _c2b_prev_valid[axis] = false;
        _c2b_stale_ticks[axis] = 0;
        _c2b_prev_cmd_rad[axis] = 0.0f;
    }
    return true;
}

void AP_PNUGimbal_Backend::c2b_set_reference(void)
{
    if (!c2b_establish_reference()) {
        return;
    }

    if (_c2b_enabled) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2B session reference set, envelope %.1f deg",
                      (double)_frontend.get_gimbal_move_env_deg());
        // Said every session, because the parameter name reads like a capability.
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      c2b_movement_permitted()
                      ? "PNUGimbal: C2B BENCH BUILD - nonzero commands are authorised"
                      : "PNUGimbal: C2B supervision only - no movement can be requested");
    }
}

void AP_PNUGimbal_Backend::c2b_invalidate_reference(const char *reason)
{
    if (!c2b_clear_reference()) {
        return;                 // idempotent, like invalidate_origin() around it
    }
    // SAID ONLY IF THE SETTING WAS SAID, which is _c2b_enabled - the same gate.  The
    // reference is established on every successful zero sequence, because establishing it
    // is a fact about the session and not a mode the operator has opted into, but with
    // GMOV = 0 nobody was told it existed. Announcing its loss then reports losing
    // something that was never announced, and puts a C2B line in the log of a plain C2-A
    // run - which is exactly the diff a GMOV = 0 regression is looking for.
    if (!_c2b_enabled) {
        return;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "PNUGimbal: C2B reference lost - %s", reason);
}

bool AP_PNUGimbal_Backend::c2b_ready_allowed(void) const
{
    // Read together because they mean one thing: this session has a reference the C2-B
    // bookkeeping can be expressed in, and the driver is in the state that established
    // it.  ARMED IS REFUSED for the same reason C2-A refuses it - a bench mode has no
    // business running on an armed vehicle, and C2-B must not be gentler than C2-A.
    return _c2b_enabled &&
           _zero_diag_done &&
           _c2b_ref_valid &&
           !hal.util->get_soft_armed();
}

float AP_PNUGimbal_Backend::c2b_stationary_target(uint8_t axis) const
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return 0.0f;
    }
    return _c2b_hold_rad[axis];
}

// ---- GIMBAL-001 stage C2-B, stage 2: the supervision helpers -----------------------
//
// Pure, stateless apart from the accumulator each is handed, and none reports to the GCS.
// NOTHING HERE AUTHORISES MOVEMENT; c2b_movement_permitted() is still a false constant.

bool AP_PNUGimbal_Backend::track_error_fault(float cmd_rad, float meas_rad, bool fb_fresh,
                                             uint32_t fb_cnt, float tol_rad,
                                             uint32_t dwell_ms, uint32_t now_ms,
                                             TrackState &st)
{
    if (!isfinite(cmd_rad) || !isfinite(meas_rad)) {
        // A bad float is not a tracking error; it is a broken input, and treating it as
        // one would fault on arithmetic rather than on the axis.
        st.armed = false;
        return false;
    }
    if (!fb_fresh) {
        // BREAK THE CHAIN, KEEP THE ACCUMULATOR.  Time nobody observed must not count
        // toward the dwell - that is how a feedback gap would "complete" a fault that
        // was never seen - but a gap must not erase a sustained error either.
        st.armed = false;
        return false;
    }
    if (fabsf(cmd_rad - meas_rad) <= tol_rad) {
        st.accum_ms = 0;            // in tolerance: whatever came before was a transient
        st.armed = false;
        return false;
    }
    if (!st.armed) {
        st.last_ms = now_ms;        // first fresh violating sample - no interval yet
        st.last_cnt = fb_cnt;
        st.armed = true;
        return false;
    }
    if (fb_cnt == st.last_cnt) {
        // THE SAME MEASUREMENT, READ AGAIN.  A sample stays fresh for as long as the
        // freshness bound allows, so the driver sees it on several consecutive ticks.
        // Charging each of those ticks would let ONE measurement complete a dwell
        // shorter than the freshness bound - evidence counted as many times as it was
        // looked at.  Elapsed time is still what accumulates; a distinct sample is
        // merely what permits it to.
        return (st.accum_ms >= dwell_ms);
    }
    st.accum_ms += (now_ms - st.last_ms);
    st.last_ms = now_ms;
    st.last_cnt = fb_cnt;
    return (st.accum_ms >= dwell_ms);
}

AP_PNUGimbal_Backend::Settle
AP_PNUGimbal_Backend::settle_judge(float meas_rad, float target_rad, bool fb_fresh,
                                   uint32_t fb_cnt, float tol_rad,
                                   uint32_t dwell_ms, uint32_t now_ms,
                                   TrackState &st)
{
    if (!isfinite(meas_rad) || !isfinite(target_rad)) {
        // A broken input is not evidence of settling, and it is not a measurement of the
        // axis either - it is reported as the discontinuity it is.
        st.accum_ms = 0;
        st.armed = false;
        return Settle::NOT_FRESH;
    }
    if (!fb_fresh) {
        // CLEARS, unlike 2A.  Time the axis was not watched cannot be part of a claim
        // that it was continuously still, so the run starts again from the next sample.
        st.accum_ms = 0;
        st.armed = false;
        return Settle::NOT_FRESH;
    }
    if (fabsf(meas_rad - target_rad) > tol_rad) {
        st.accum_ms = 0;            // out of the band: any run that came before is over
        st.armed = false;
        return Settle::OUT_OF_BAND;
    }
    if (!st.armed) {
        st.last_ms = now_ms;        // first fresh in-tolerance sample - no interval yet
        st.last_cnt = fb_cnt;
        st.armed = true;
        return Settle::WAITING;
    }
    if (fb_cnt == st.last_cnt) {
        // THE SAME MEASUREMENT READ AGAIN.  It adds no time, so one sample held by a
        // stalled link can never complete the dwell on its own.
        return (st.accum_ms >= dwell_ms) ? Settle::SETTLED : Settle::WAITING;
    }
    st.accum_ms += (now_ms - st.last_ms);
    st.last_ms = now_ms;
    st.last_cnt = fb_cnt;
    return (st.accum_ms >= dwell_ms) ? Settle::SETTLED : Settle::WAITING;
}

AP_PNUGimbal_Backend::MoveVerdict
AP_PNUGimbal_Backend::move_judge(float cmd_rad, float prev_cmd_rad,
                                 float meas_rad, float prev_meas_rad,
                                 float final_rad, bool fb_fresh, bool cmd_moving,
                                 float hold_tol_rad, float dir_tol_rad,
                                 float overrun_tol_rad)
{
    if (!fb_fresh || !isfinite(meas_rad) || !isfinite(cmd_rad)) {
        return MoveVerdict::OK;     // nothing to judge; the freshness rule owns this
    }

    const float cmd_step = cmd_rad - prev_cmd_rad;
    const float meas_step = meas_rad - prev_meas_rad;

    if (!cmd_moving) {
        // STATIONARY COMMAND - and the caller says so from the STATE, which is the only
        // thing that knows.  This used to read is_zero(cmd_step), and that was wrong for
        // the same reason the old wrong-way rule was: at the peak of a sinusoid the
        // command rate passes through zero, consecutive commands round to the same
        // float, and a perfectly healthy axis lagging by more than the hold tolerance
        // was reported as having "left its hold".  Measured in SITL at 10 deg/s:
        // "left its hold, err 0.92 deg, cmd step 0.000 deg".
        //
        // Measured against the commanded angle, which in C2-B is the APPROVED
        // STATIONARY TARGET and not the immutable session zero - the two
        // differ as soon as a movement completes, and using the zero would read a
        // correctly held nonzero target as a fault.
        //
        // This is NOT the C2-A watchdog and does not use its threshold.  C2-A measures
        // absolute displacement from 0.0 against AP_PNUGIMBAL_ZERODIAG_DEV_DEG and is
        // left exactly as it was.
        return (fabsf(meas_rad - cmd_rad) > hold_tol_rad) ? MoveVerdict::HOLD_MOVED
                                                          : MoveVerdict::OK;
    }

    // MOVING COMMAND.  A lag is not a fault here - that is 2A's job, with a dwell.
    // cmd_step may legitimately be zero on this tick, at an extremum of the trajectory;
    // that is a moment of a movement, not a hold, and the branches below all degrade
    // safely to OK when it is.
    //
    // OPPOSITE SIGNS ARE NOT ENOUGH, and the first version of this rule got that wrong.
    // It read "travel against the commanded direction, which no amount of lag produces",
    // and that claim is false the moment the command REVERSES: at the peak of a
    // sinusoid the command turns while a lagging axis is still travelling the old way,
    // so the signs oppose on every single reversal of a perfectly healthy axis.
    // Measured in SITL at 30 deg/s, where one tick of lag is 0.3 rad/s against a
    // 0.25 deg tolerance - it faulted the axis twice per cycle.
    //
    // The discriminator is whether the motion is making things WORSE.  An axis that is
    // behind a command which has just turned around is closing on it, not running from
    // it; a genuine wrong-way axis increases its distance from where it is told to be.
    const bool opposed = ((cmd_step > 0.0f) && (meas_step < -dir_tol_rad)) ||
                         ((cmd_step < 0.0f) && (meas_step > dir_tol_rad));
    if (opposed && (fabsf(meas_rad - cmd_rad) > fabsf(prev_meas_rad - cmd_rad))) {
        return MoveVerdict::WRONG_WAY;
    }

    // PAST THE REQUESTED TARGET, on the side the move was heading for.  Overshoot beyond
    // the margin is movement the trajectory never asked for, whether it happened during
    // the move or after it completed.
    if ((cmd_step > 0.0f) && (meas_rad > (final_rad + overrun_tol_rad))) {
        return MoveVerdict::OVERRUN;
    }
    if ((cmd_step < 0.0f) && (meas_rad < (final_rad - overrun_tol_rad))) {
        return MoveVerdict::OVERRUN;
    }
    return MoveVerdict::OK;
}

bool AP_PNUGimbal_Backend::fb_fresh_enough(bool valid, bool enabled, uint32_t age_ms,
                                           uint32_t max_age_ms)
{
    // All three, and in this order: a link that is up, a drive that says it is enabled,
    // and a datum young enough to act on.  An axis reporting disabled is not holding the
    // payload whatever its position field says.
    return valid && enabled && (age_ms <= max_age_ms);
}

bool AP_PNUGimbal_Backend::envelope_ok(float requested_rad, float zero_rad, float env_rad)
{
    if (!isfinite(requested_rad) || !isfinite(zero_rad) || !isfinite(env_rad)) {
        return false;               // reject before comparing, so NaN cannot pass
    }
    return fabsf(requested_rad - zero_rad) <= fabsf(env_rad);
}

AP_PNUGimbal_Backend::OscVerdict
AP_PNUGimbal_Backend::osc_judge(float err_rad, bool fb_fresh, float deadband_rad,
                                uint8_t reversals_needed, uint32_t window_ms,
                                float growth_ratio, uint8_t grow_cycles,
                                uint32_t now_ms, OscState &st)
{
    if (!fb_fresh || !isfinite(err_rad)) {
        return OscVerdict::QUIET;   // a gap is not a reversal; skip the sample entirely
    }

    // The window is measured in TIME, not samples, so a feedback gap shortens the
    // evidence rather than stretching the window to fit it.
    if ((st.window_ms == 0) || ((now_ms - st.window_ms) > window_ms)) {
        st.window_ms = now_ms;
        st.reversals = 0;
        st.growing = 0;
        st.half_peak = 0.0f;
        st.prev_peak = 0.0f;
        st.sign = 0;
    }

    const float mag = fabsf(err_rad);
    if (mag <= deadband_rad) {
        // INSIDE THE DEADBAND IS NOT A CROSSING.  Set above the measured noise floor so
        // quantisation cannot manufacture reversals out of a stationary axis.
        return OscVerdict::QUIET;
    }

    const int8_t sign = (err_rad > 0.0f) ? 1 : -1;
    if (st.sign == 0) {
        st.sign = sign;             // first excursion out of the deadband; no reversal yet
        st.half_peak = mag;
        return OscVerdict::QUIET;
    }

    if (sign == st.sign) {
        if (mag > st.half_peak) {
            st.half_peak = mag;
        }
    } else {
        // A REVERSAL: the error crossed the deadband and came out the other side.
        if (st.reversals < 255) {
            st.reversals++;
        }
        if ((st.prev_peak > 0.0f) && (st.half_peak > (st.prev_peak * growth_ratio))) {
            if (st.growing < 255) {
                st.growing++;       // this half cycle peaked higher than the last
            }
        } else {
            st.growing = 0;         // decay or a steady amplitude resets the growth run
        }
        st.prev_peak = st.half_peak;
        st.half_peak = mag;
        st.sign = sign;
    }

    if (st.reversals < reversals_needed) {
        return OscVerdict::QUIET;   // one transient is one reversal, and says nothing
    }
    return (st.growing >= grow_cycles) ? OscVerdict::GROWING : OscVerdict::OSCILLATING;
}

bool AP_PNUGimbal_Backend::effort_stall(float torque_nm, float moved_rad, bool fb_fresh,
                                        float torque_floor_nm, float motion_floor_rad,
                                        uint32_t dwell_ms, uint32_t now_ms,
                                        EffortState &st)
{
    if (!fb_fresh || !isfinite(torque_nm) || !isfinite(moved_rad)) {
        st.armed = false;
        return false;
    }
    // THE CORRELATION, NOT THE LEVEL.  Effort on its own is normal - an axis holding
    // against gravity reports torque all day.  Effort while the shaft has stopped
    // responding is the 2026-12-14 shape, and it needs no absolute torque bound to be
    // recognisable, which is the whole reason this is expressible without one.
    const bool working = (fabsf(torque_nm) >= torque_floor_nm);
    const bool moving  = (fabsf(moved_rad) > motion_floor_rad);
    if (!working || moving) {
        st.accum_ms = 0;
        st.armed = false;
        return false;
    }
    if (!st.armed) {
        st.last_ms = now_ms;
        st.armed = true;
        return false;
    }
    st.accum_ms += (now_ms - st.last_ms);
    st.last_ms = now_ms;
    return (st.accum_ms >= dwell_ms);
}

#if PNU_GIMBAL_BENCH_MOVE
bool AP_PNUGimbal_Backend::bench_tick(uint32_t now_ms,
                                      float offset_deg[AP_PNUGIMBAL_NUM_AXES])
{
    using Phase = AP_PNUGimbal_BenchProfile::Phase;

    // WHAT WAS LAST REPORTED, not what the profile was doing a moment ago.  These used to
    // read _bench.phase() and _bench.slot() before the update, and that silently dropped
    // the FIRST axis: start() has already set the phase to MOVING by the time the first
    // tick runs, so the tick saw no transition and returned before the switch below.
    // Roll ran correctly and never announced itself; Yaw and Pitch did, because their
    // starts happen inside update(). Comparing against what the operator has actually
    // been told announces each axis exactly once, including the first.
    const uint8_t was_slot = _bench_said_slot;
    const Phase was = _bench_said;

    // SETTLING IS WATCHED, NOT ASSUMED, AND THE VERDICT IS TAKEN BEFORE THE ADVANCE.
    // Evaluated here, before update(), because update() reads it at the end of the settle
    // window to decide whether the next axis may start at all.
    //
    // CONTINUOUS AND OBSERVED, NOT MERELY EVER.  The accumulator clears on any
    // out-of-tolerance sample AND on any break in feedback, so a SETTLED verdict means
    // the axis was inside the band without interruption for the dwell ending now and
    // every millisecond of it was watched.  That rules out both the momentary reading a
    // sine crossing its target at speed produces, and a dwell stitched together across
    // intervals in which nothing was known about the axis.
    if (_bench.phase() == Phase::SETTLING) {
        const uint8_t axis = _bench.active_axis();
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        const uint32_t age_ms = now_ms - fb.last_update_ms;
        const bool fresh = fb_fresh_enough(fb.valid, status_is_enabled(fb.status), age_ms,
                                           AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS);
        _bench_settle_last = settle_judge(fb.position_rad, c2b_stationary_target(axis),
                                          fresh, fb.frame_cnt,
                                          radians(AP_PNUGIMBAL_C2B_HOLD_TOL_DEG),
                                          AP_PNUGIMBAL_C2B_TRACK_DWELL_MS, now_ms,
                                          _bench_settle_st);
        // REMEMBERED FOR THE WHOLE WINDOW, because the reason a dwell never completed may
        // have happened early in it.  Only an axis that is off target AT THE END is
        // reported as a finding about the axis.
        if (_bench_settle_last == Settle::NOT_FRESH) {
            _bench_settle_broken = true;
        }
        _bench_settled = (_bench_settle_last == Settle::SETTLED);
    } else {
        // OUTSIDE A SETTLE WINDOW THE ACCUMULATOR IS CLEARED, so each window is judged
        // only on its own axis's samples.  Without this the next axis would inherit the
        // previous one's dwell, against a target that is no longer the one measured.
        _bench_settle_st = TrackState();
        _bench_settled = false;
        _bench_settle_last = Settle::WAITING;
        _bench_settle_broken = false;
    }

    const Phase now = _bench.update(now_ms, offset_deg, _bench_settled);

    if (now == was) {
        return (now == Phase::MOVING);
    }

    // THE SETTLE RESULT IS REPORTED BEFORE THE NEXT AXIS CLEARS IT.  Ordering these the
    // other way round reported every axis but the last as "NOT settled", because the
    // same tick that closes one settle window opens the next movement.
    if ((was == Phase::SETTLING) &&
        ((_bench.slot() != was_slot) || (now == Phase::DONE) || (now == Phase::FAILED))) {
        const uint8_t done_axis = AP_PNUGimbal_BenchProfile::order(was_slot);
        const bool ok = (now != Phase::FAILED);
        // THE TWO FAILURES READ DIFFERENTLY ON PURPOSE.  "NOT settled" is a measurement
        // of the axis; "settling NOT VERIFIED" is the absence of one.  Reporting a
        // feedback outage as though the mechanism had been judged would assert something
        // nobody observed, and would send the operator looking at the wrong thing.
        const char *verdict = ok ? "settled at zero"
                                 : (_bench_settle_last == Settle::OUT_OF_BAND
                                        ? "NOT settled at zero"
                                        : (_bench_settle_broken
                                               ? "settling NOT VERIFIED, feedback broken"
                                               : "NOT settled at zero"));
        GCS_SEND_TEXT(ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: C2B bench %s profile complete, %s",
                      axis_name(done_axis), verdict);
    }

    switch (now) {
    case Phase::MOVING:
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2B bench %s start",
                      axis_name(_bench.active_axis()));
        _bench_settled = false;
        break;
    case Phase::SETTLING:
        // The axis just reached the end of its two cycles.  Its result is reported when
        // the settle window closes, above, because that is when there is a result.
        break;
    case Phase::FAILED:
        // THE SEQUENCE STOPS HERE.  No further axis is commanded, nothing restarts, and
        // every axis holds its approved stationary target - the same commanded state DONE
        // produces.  Whether this is also a FAULT is the existing stationary supervision's
        // decision, taken on its own tolerance, and nothing here pre-empts it.
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: C2B bench SEQUENCE STOPPED, %s settling %s",
                      axis_name(AP_PNUGimbal_BenchProfile::order(was_slot)),
                      (_bench_settle_last == Settle::OUT_OF_BAND || !_bench_settle_broken)
                          ? "failed" : "unverified");
        break;
    case Phase::DONE:
    case Phase::REFUSED:
    case Phase::IDLE:
        break;
    }
    if (now == Phase::DONE) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2B bench sequence complete, all axes holding zero");
    }
    _bench_said = now;
    _bench_said_slot = _bench.slot();
    return (now == Phase::MOVING);
}
#endif  // PNU_GIMBAL_BENCH_MOVE

bool AP_PNUGimbal_Backend::c2b_supervise(uint32_t now_ms,
                                         const bool moving[AP_PNUGIMBAL_NUM_AXES],
                                         const bool relaxed[AP_PNUGIMBAL_NUM_AXES])
{
    // STAGE 2 INTEGRATION.  Everything here runs with a STATIONARY command, because that
    // is the only kind stage 1 and 2 can produce - c2b_movement_permitted() is false, so
    // the commanded angle is the approved stationary target on every tick.  The moving
    // branches of move_judge() and the dwell behaviour under a changing command are
    // therefore exercised by unit tests and NOT by this path; see ISSUES.md A23.6.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        const uint32_t age_ms = now_ms - fb.last_update_ms;
        const bool fresh = fb_fresh_enough(fb.valid, status_is_enabled(fb.status), age_ms,
                                           AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS);

        // 2C.  Staleness is REPORTED, not faulted on, and that is deliberate: the
        // feedback-loss fault already owns the "link is gone" case with its own much
        // longer timeout, and a 50 ms bound exists to stop supervision acting on an old
        // datum rather than to end the session.  Yaw's measured gaps exceed it.
        if (!fresh) {
            _c2b_stale_ticks[axis]++;
            // SAID AT THE FIRST STALE TICK, then rate limited - NOT after a run of them.
            // An earlier version required continuous staleness and reported nothing at
            // all when the feedback rate dropped to 10 Hz: age cycled fresh-stale-fresh
            // every 100 ms, the run never reached the warning interval, and half the
            // supervision ticks were being skipped in silence.  Found in SITL case M21.
            //
            // Degraded supervision is the thing worth saying.  Every rule above acts
            // only on fresh samples, so a stale one is not a hazard in itself - it is
            // coverage the operator is not getting and would otherwise never learn of.
            if ((_c2b_stale_said_ms == 0) ||
                ((now_ms - _c2b_stale_said_ms) > AP_PNUGIMBAL_WARN_MS)) {
                _c2b_stale_said_ms = now_ms;
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                              "PNUGimbal: C2B %s feedback %u ms old, %u ticks unsupervised",
                              axis_name(axis), (unsigned)age_ms,
                              (unsigned)_c2b_stale_ticks[axis]);
            }
        }

        // THE TRAJECTORY COMMAND, NOT THE STATIONARY TARGET.  While nothing moves the
        // two are the same number, so this changes nothing for stage 1 and 2; once a
        // profile is running, comparing the measurement against the final target instead
        // of against where the axis is told to be RIGHT NOW would report the whole
        // remaining travel as tracking error.
        const float cmd_rad = _axis[axis].commanded.position_rad;
        const float meas_rad = fb.position_rad;
        const float err_rad = meas_rad - cmd_rad;

        // 2A.  With a stationary command this is a sustained-offset check; the dwell is
        // what keeps a transient from faulting the session.
        //
        // TWO BOUNDS, SELECTED BY WHETHER A TRAJECTORY IS ACTUALLY EXECUTING ON THIS
        // AXIS.  A held axis, a non-driven axis, an axis in the settle window and every
        // axis of a dry run are judged at 1.0 deg exactly as before; only the axis of a
        // powered build that is executing its profile gets the wider bench tuning bound,
        // because only it can be lagging a moving command.  Note this is relaxed[], not
        // moving[]: see the call site for why they are not the same interval.  The DWELL
        // is the same 200 ms for both - what changed is how far out of tolerance counts,
        // not how long it may stay there.
        const float track_tol_deg = relaxed[axis] ? AP_PNUGIMBAL_C2B_MOVE_TOL_DEG
                                                  : AP_PNUGIMBAL_C2B_TRACK_TOL_DEG;
        if (track_error_fault(cmd_rad, meas_rad, fresh, fb.frame_cnt,
                              radians(track_tol_deg),
                              AP_PNUGIMBAL_C2B_TRACK_DWELL_MS, now_ms, _c2b_track[axis])) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: C2B %s tracking error %.2f deg for %u ms (bound %.1f)",
                          axis_name(axis), (double)degrees(err_rad),
                          (unsigned)_c2b_track[axis].accum_ms, (double)track_tol_deg);
            report_axis_fault(axis, "C2B tracking error");
            return false;
        }

        // 2B.  The command is stationary, so prev_cmd == cmd and this reduces to the
        // HOLD_MOVED branch - measured against the APPROVED STATIONARY TARGET, not the
        // session zero, and with its own threshold rather than C2-A's.
        const float prev_meas = _c2b_prev_valid[axis] ? _c2b_prev_meas_rad[axis] : meas_rad;
        const float prev_cmd = _c2b_prev_valid[axis] ? _c2b_prev_cmd_rad[axis] : cmd_rad;
        const MoveVerdict mv = move_judge(cmd_rad, prev_cmd, meas_rad, prev_meas, cmd_rad,
                                          fresh, moving[axis],
                                          radians(AP_PNUGIMBAL_C2B_HOLD_TOL_DEG),
                                          radians(AP_PNUGIMBAL_C2B_DIR_TOL_DEG),
                                          radians(AP_PNUGIMBAL_C2B_OVERRUN_DEG));
        if (mv != MoveVerdict::OK) {
            // WHICH RULE FIRED IS THE INTERESTING PART.  "unexpected movement" names a
            // family; holding away from a stationary target, travelling against a moving
            // command and running past the requested one are different failures with
            // different causes, and a log that does not say which leaves the reader to
            // guess from the number.
            const char *what = (mv == MoveVerdict::HOLD_MOVED) ? "left its hold"
                             : (mv == MoveVerdict::WRONG_WAY)  ? "moved the wrong way"
                                                               : "overran";
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: C2B %s %s, err %.2f deg, cmd step %.3f deg",
                          axis_name(axis), what, (double)degrees(err_rad),
                          (double)degrees(cmd_rad - prev_cmd));
            report_axis_fault(axis, "C2B unexpected movement");
            return false;
        }

        // 2D ON THE MEASURED SIDE.  The envelope bounds where the axis may BE, not only
        // what may be asked of it, and in the C2-B states this is what stands in for the
        // fixed-zero watchdog that no longer runs here. Same helper the request path
        // uses, applied to the measurement.
        //
        // THE BOUND IS MVENV PLUS THE EXISTING OVERRUN ALLOWANCE, and that is a boundary
        // decision rather than slack.  A trajectory is permitted to command exactly
        // MVENV; an axis sitting at MVENV reports a measurement that is quantised to the
        // nearest 0.0021 deg and may have overshot by a little, so testing the
        // measurement against MVENV itself would fault an axis for being exactly where
        // it was lawfully told to go.  AP_PNUGIMBAL_C2B_OVERRUN_DEG is already the
        // driver's answer to "how far beyond the commanded angle is not yet a fault", so
        // it is reused rather than a new number invented.
        //
        // MVENV IS NOT MECHANICAL-STOP PROTECTION. It is provisional software
        // supervision of a relative angle, it knows nothing about the structure, and
        // GIMBAL-007 is open.
        const float env_rad = radians(_frontend.get_gimbal_move_env_deg() +
                                      AP_PNUGIMBAL_C2B_OVERRUN_DEG);
        if (fresh && !envelope_ok(meas_rad, _c2b_zero_rad[axis], env_rad)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: C2B %s at %.2f deg, outside the %.1f deg envelope",
                          axis_name(axis),
                          (double)degrees(meas_rad - _c2b_zero_rad[axis]),
                          (double)_frontend.get_gimbal_move_env_deg());
            report_axis_fault(axis, "C2B envelope exceeded");
            return false;
        }

        // 2E.  Reported, not faulted on.  An oscillation verdict built from provisional
        // constants is not a basis for disabling three drives; it is a basis for telling
        // the operator what the axis is doing, which is what was missing on 2026-12-14.
        const OscVerdict ov = osc_judge(err_rad, fresh,
                                        radians(AP_PNUGIMBAL_C2B_OSC_DEADBAND_DEG),
                                        AP_PNUGIMBAL_C2B_OSC_REVERSALS,
                                        AP_PNUGIMBAL_C2B_OSC_WINDOW_MS,
                                        AP_PNUGIMBAL_C2B_OSC_GROWTH,
                                        AP_PNUGIMBAL_C2B_OSC_GROW_CYCLES,
                                        now_ms, _c2b_osc[axis]);
        if ((ov != OscVerdict::QUIET) &&
            ((_c2b_osc_said_ms == 0) || ((now_ms - _c2b_osc_said_ms) > AP_PNUGIMBAL_WARN_MS))) {
            _c2b_osc_said_ms = now_ms;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                          "PNUGimbal: C2B %s %s, %u reversals, peak %.2f deg",
                          axis_name(axis),
                          (ov == OscVerdict::GROWING) ? "oscillation GROWING" : "oscillating",
                          (unsigned)_c2b_osc[axis].reversals,
                          (double)degrees(_c2b_osc[axis].half_peak));
        }

        if (fresh) {
            _c2b_prev_meas_rad[axis] = meas_rad;
            _c2b_prev_cmd_rad[axis] = cmd_rad;
            _c2b_prev_valid[axis] = true;
        }
    }
    return true;
}

bool AP_PNUGimbal_Backend::c2b_advance_stationary_target(uint8_t axis, float requested_rad,
                                                         bool authorised, bool arrived,
                                                         bool settled, bool supervision_clean,
                                                         bool feedback_fresh)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return false;
    }
    // ALL FIVE, every time.  A move that went wrong must leave the discrepancy visible
    // rather than quietly redefining success - so if any one of these is false the
    // approved target does not move, and the watchdog keeps referring to the last target
    // the FC actually approved.
    if (!authorised || !arrived || !settled || !supervision_clean || !feedback_fresh) {
        return false;
    }
    if (!_c2b_ref_valid) {
        return false;           // nothing to express the new target against
    }
    // The envelope is measured from the session zero, not from wherever the axis is.
    const float env_rad = radians(fabsf(_frontend.get_gimbal_move_env_deg()));
    if (fabsf(requested_rad - _c2b_zero_rad[axis]) > env_rad) {
        return false;
    }

    // THE REQUESTED TARGET, NEVER THE MEASURED POSITION.  Taking the measured value would
    // make the residual error zero by definition and hide it: with Position KI = 0 and
    // imperfect balance there will be a residual, and it has to stay visible.  This is
    // also what stops a drifting axis from redefining "correct" one tick at a time.
    _c2b_hold_rad[axis] = requested_rad;
    return true;
}

// The C2-A-only movement abort.  Returns false once it has aborted, so every caller stops.
//
// THE REFERENCE IS THE 0.0 RAD THE AXES WERE ZEROED TO, which after enter_hold() is also
// _hold_rad - so this is the same deviation note_feedback_received() already accumulates
// into GHLD.MxD, and GHLD keeps its meaning unchanged.  It is read at the backend tick
// rather than per frame to keep set_state() off the CAN thread; at PVEL = 5 deg/s an axis
// needs 400 ms to travel the 2 deg limit, against a tick measured in milliseconds.
//
// THIS LIMITS TRAVEL, NOT TORQUE.  A blocked axis winding up effort against a mechanical
// stop does not move, so this will not see it - that is what the independent motor power
// disconnect is for, and this does not replace it.
bool AP_PNUGimbal_Backend::zero_diag_watch(void)
{
    if (!_run_probe_enabled || !_zero_diag_enabled) {
        return true;
    }
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        // Per axis, from the moment IT confirmed - so an axis already zeroed is guarded
        // while the others are still being zeroed, before HOLD is anywhere in sight.
        if (!_zero_diag_ok[axis]) {
            continue;
        }
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        if (!fb.valid) {
            continue;               // feedback validity is check_feedback_timeout()'s job
        }
        const float dev_deg = fabsf(degrees(fb.position_rad));
        if (dev_deg > AP_PNUGIMBAL_ZERODIAG_DEV_DEG) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: C2 %s moved %.2f deg, aborting", axis_name(axis),
                          (double)dev_deg);
            report_axis_fault(axis, "C2 movement abort");
            return false;
        }
    }
    return true;
}

void AP_PNUGimbal_Backend::hold_seed_targets(void)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        AxisState &state = _axis[axis];
        // GIMBAL-001 stage C2-A diagnostic Zero Setting: the target is the LITERAL 0.0 rad
        // the drive was just zeroed to, not the angle it happens to report now.  Those two
        // differ by whatever static offset the gimbal's own imbalance produces against
        // Position KI = 0, and folding that offset into the target would command the
        // imbalance instead of measuring it - which is the mistake the previous C2-A made
        // in a different form when it seeded from a pre-zero measurement.
        const float measured_rad = _zero_diag_done ? 0.0f : state.feedback.position_rad;

        state.target = AP_PNUGimbal_Target{};
        state.target.position_rad = measured_rad;
        // Pos-Vel takes its speed limit from CAN_Dn_PNU_PVEL and ignores this field; it is
        // zeroed so that a build configured for velocity mode commands no rate either.
        state.target.velocity_rads = 0.0f;

        // commanded == target, so the first tick of RUN after the window produces a zero
        // slew step.  advance_commanded() does not run in HOLD at all - update() calls it
        // only in RUN - so nothing can move the commanded angle while the window is open.
        state.commanded = state.target;
        state.target_valid = true;

        _hold_rad[axis] = measured_rad;
    }
}

void AP_PNUGimbal_Backend::enter_hold(void)
{
    const uint32_t now_ms = AP_HAL::millis();
    _hold_started_ms = now_ms;

    hold_seed_targets();

    rate_open(now_ms, AP_PNUGIMBAL_RATE_PHASE_HOLD);

    // THE FIRST POSITIVE SPEED LIMIT OF THE SESSION leaves on the next transmit() tick,
    // because hold_seed_targets() has just set target_valid and allow_motion() opens with
    // it.  Everything before this line was Pos-Vel(0,0).  Said separately so the log shows
    // exactly where the drives stopped being commanded to stand still.
    if (_zero_diag_done) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 speed limit opening to %.1f deg/s, target 0.0 deg",
                      (double)_frontend.get_posvel_speed_degs());
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                  "PNUGimbal: C2 hold %u ms at r%.1f p%.1f y%.1f deg, PVEL %.1f deg/s",
                  (unsigned)AP_PNUGIMBAL_HOLD_MS,
                  (double)degrees(_hold_rad[AP_PNUGIMBAL_AXIS_ROLL]),
                  (double)degrees(_hold_rad[AP_PNUGIMBAL_AXIS_PITCH]),
                  (double)degrees(_hold_rad[AP_PNUGIMBAL_AXIS_YAW]),
                  (double)_frontend.get_posvel_speed_degs());

    // An angle outside the configured mechanical bound is a CONFIGURATION fact worth
    // saying out loud before C2-B is allowed to command anything - but it changes nothing
    // here, because nothing here commands anything but the angle already measured.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (fabsf(_hold_rad[axis]) > _mech_limit_rad[axis]) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                          "PNUGimbal: C2 %s at %.1f deg is outside its %.1f deg limit",
                          axis_name(axis), (double)degrees(_hold_rad[axis]),
                          (double)degrees(_mech_limit_rad[axis]));
        }
    }
}

// Start a measurement window, discarding whatever the previous one accumulated.
//
// EVERY COUNTER IS RE-BASELINED, including the CAN interface statistics, so each window's
// numbers belong to that window alone.  The arrival-time history is deliberately NOT
// carried across: the first frame of a new window has no predecessor inside it, and
// measuring a gap across the boundary would charge one window with the other's silence.
void AP_PNUGimbal_Backend::rate_open(uint32_t now_ms, uint8_t phase)
{
    _rate_active = true;
    _rate_phase = phase;
    _rate_started_ms = now_ms;
    _rate_report_ms = now_ms;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const uint32_t fc = _axis[axis].feedback.frame_cnt;
        _rate_tx[axis] = 0;
        _rate_miss[axis] = 0;
        _rate_max_gap_us[axis] = 0;
        _rate_max_age_ms[axis] = 0;
        _rate_rx_base[axis] = fc;
        _rate_last_fc[axis] = fc;
        _rate_prev_rx_valid[axis] = false;
        _rate_prev_rx_us[axis] = 0;
        _rate_max_dev_rad[axis] = 0.0f;
    }

    // _hold_rad IS DELIBERATELY NOT TOUCHED.  It is the angle measured when the hold was
    // entered, and every window - the initial hold and every RUN window after it - is
    // measured against that same reference.  Re-basing it here would make each RUN window
    // report drift from the start of that window rather than from the hold, which is the
    // question nobody is asking.
    snapshot_can_base();
}

// THE REAL INTER-ARRIVAL GAP, measured where the frame actually arrives.
//
// This is the correction to the first C2-A measurement.  rate_sample() below samples the
// feedback AGE once per driver tick, and the tick runs immediately after the RX drain that
// has just stamped the frame - so on a stream that answers every command the age is near
// zero at every sample, and the first SITL run duly reported a worst "gap" of 1 ms on a
// 10 ms stream.  Worse, a genuinely missed answer showed up as roughly one tick LESS than
// the gap it caused, because the age resets as soon as the late frame lands.  A metric
// that UNDER-reports the quantity GIMBAL-009's fault threshold is set against is worse
// than no metric at all.
//
// Microseconds, not milliseconds: the interval being measured is about 10 000 us, and a
// 1 ms quantisation is a 10 per cent error on every sample of it.
//
// ONE LIMIT, STATED RATHER THAN HIDDEN.  This is the interval between frames being
// ACCEPTED BY THIS DRIVER, which includes the RX drain's own scheduling.  It is NOT the
// interval between frames on the wire and must never be reported as CAN latency; only a
// listen-only analyser measures that - GIMBAL-001 section C2-E.
//
// No locking: rx_spin() and tx_spin() are both called from AP_PNU_CAN::loop(), so this
// and note_position_sent() run on the same thread, in that order, every tick.
void AP_PNUGimbal_Backend::note_feedback_received(uint8_t axis)
{
    if ((axis >= AP_PNUGIMBAL_NUM_AXES) || !_rate_active) {
        return;
    }

    const uint32_t now_us = AP_HAL::micros();
    if (_rate_prev_rx_valid[axis]) {
        // Unsigned, so micros() wrapping at 71 minutes still yields the true interval.
        const uint32_t gap_us = now_us - _rate_prev_rx_us[axis];
        if (gap_us > _rate_max_gap_us[axis]) {
            _rate_max_gap_us[axis] = gap_us;
        }
    }
    _rate_prev_rx_us[axis] = now_us;
    _rate_prev_rx_valid[axis] = true;

    // THE LARGEST EXCURSION, and the reason this is here rather than in log_rate(): GHLD's
    // Mov is read once, when the window closes, so an axis that moved and came back reads
    // as 0.00 deg.  This is sampled at every accepted frame instead - the same 50 Hz series
    // GIMB carries - so a transient that returns is still in the record.
    //
    // The caller has already stored this frame (state.feedback = feedback), so the sample
    // is the one that just arrived.  @valid is checked anyway: nothing may enter the
    // maximum from a feedback slot that has never been filled.
    const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
    if (fb.valid) {
        const float dev_rad = fb.position_rad - _hold_rad[axis];
        // fabsf on both sides, so a NEGATIVE excursion larger than any positive one wins
        // and keeps its sign.  The stored value is signed; the magnitude is the caller's
        // fabsf().
        if (fabsf(dev_rad) > fabsf(_rate_max_dev_rad[axis])) {
            _rate_max_dev_rad[axis] = dev_rad;
        }
    }
}

// The worst feedback AGE seen since the window opened, per axis, sampled once per driver
// tick.  KEPT, AND IT IS NOT A GAP - see note_feedback_received() for why a sampled age
// cannot be one at this command rate.  It is retained because age is exactly what
// check_feedback_timeout() and GIMBAL-009 act on, so the number that drives the 500 ms
// fault is worth having beside the number that describes the link.
void AP_PNUGimbal_Backend::rate_sample(uint32_t now_ms)
{
    if (!_rate_active) {
        return;
    }
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        if (!fb.valid) {
            continue;
        }
        const uint32_t age_ms = now_ms - fb.last_update_ms;
        if (age_ms > _rate_max_age_ms[axis]) {
            _rate_max_age_ms[axis] = age_ms;
        }
    }
}

void AP_PNUGimbal_Backend::run_hold(uint32_t now_ms)
{
    // ARMING ENDS THE BENCH TEST, checked before anything else for the same reason the
    // commissioning sequence checks it first.
    if (hal.util->get_soft_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                      "PNUGimbal: C2 is bench only - armed, aborting");
        set_state(State::FAULT, "armed during C2 hold");
        return;
    }

    // The same two rules RUN applies, applied a second earlier.  A drive that stops
    // answering or stops reporting ENABLED while being told to hold its own angle is the
    // failure this window exists to catch, and it must not be allowed to reach RUN.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        if (!fb.valid) {
            report_axis_fault(axis, "feedback lost during hold");
            return;
        }
        if (!status_is_enabled(fb.status)) {
            report_axis_fault(axis, status_is_fault(fb.status) ? "fault during hold"
                                                               : "not enabled during hold");
            return;
        }
    }

    rate_sample(now_ms);

    if ((now_ms - _hold_started_ms) < AP_PNUGIMBAL_HOLD_MS) {
        return;
    }

    rate_report(now_ms, true);

    // NO STEP AT THE END OF THE WINDOW.  commanded already equals target, set_target() is
    // refused for the whole session, and set_state(RUN) only clears the slew limiter's
    // interval - so the first RUN tick computes a zero error and sends the same frame.
    //
    // The command stream itself does not pause either: allow_motion() and allow_transmit()
    // are true in both states and transmit() runs after run_state_machine() on this very
    // tick, so the frame that goes out on the transition is the same frame as the one
    // before it.  Only the measurement window is restarted.
    set_state(State::RUN, "initial hold complete");
    rate_open(now_ms, AP_PNUGIMBAL_RATE_PHASE_RUN);
}

// Close the current window: say what it measured, write it to the log.
//
// @verbose is true for the initial hold, which is the window an operator is watching the
// shaft through and wants every number from.  The RUN windows that follow repeat every
// five seconds, so they get one line naming the worst axis and leave the per-axis detail
// to the GHLD record.
void AP_PNUGimbal_Backend::rate_report(uint32_t now_ms, bool verbose)
{
    const uint32_t elapsed_ms = now_ms - _rate_started_ms;
    const char *phase = (_rate_phase == AP_PNUGIMBAL_RATE_PHASE_HOLD) ? "hold" : "run";

    uint8_t worst_axis = 0;
    uint32_t worst_gap_us = 0;
    uint32_t total_unanswered = 0;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        const uint32_t rx = fb.frame_cnt - _rate_rx_base[axis];
        // UNANSWERED IS THE LOSS COUNT, and _rate_miss is not.  A command whose answer
        // arrived one tick late is counted by _rate_miss and is not a loss; what was
        // never answered at all is the shortfall of RX against TX at the close.  They are
        // reported side by side because the pair is what tells the two cases apart.
        const uint32_t unanswered = (_rate_tx[axis] > rx) ? (_rate_tx[axis] - rx) : 0;
        total_unanswered += unanswered;

        if (_rate_max_gap_us[axis] > worst_gap_us) {
            worst_gap_us = _rate_max_gap_us[axis];
            worst_axis = axis;
        }

        if (!verbose) {
            continue;
        }

        // Integer hertz from the counts and the window, so the number in the log is
        // arithmetic on what was counted rather than the rate anybody configured.
        const uint32_t tx_hz = (elapsed_ms > 0) ? ((_rate_tx[axis] * 1000U) / elapsed_ms) : 0;
        const uint32_t rx_hz = (elapsed_ms > 0) ? ((rx * 1000U) / elapsed_ms) : 0;

        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 %s %s tx %u (%u Hz) rx %u (%u Hz) in %u ms",
                      phase, axis_name(axis), (unsigned)_rate_tx[axis], (unsigned)tx_hz,
                      (unsigned)rx, (unsigned)rx_hz, (unsigned)elapsed_ms);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 %s gap %u.%01u ms age %u ms late %u unans %u",
                      axis_name(axis), (unsigned)(_rate_max_gap_us[axis] / 1000U),
                      (unsigned)((_rate_max_gap_us[axis] % 1000U) / 100U),
                      (unsigned)_rate_max_age_ms[axis], (unsigned)_rate_miss[axis],
                      (unsigned)unanswered);
        // BOTH NUMBERS, because either one alone misleads.  "final" is the net
        // displacement at this instant, which an axis that sagged and was pulled back
        // reports as 0.00; "max" is the largest excursion seen anywhere in the window.
        // These are GHLD's Mov and MxD, computed from the same expressions, so the line
        // the operator hears and the row in the log cannot disagree.
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, C2_MOVED_FMT,
                      axis_name(axis),
                      (double)degrees(fb.position_rad - _hold_rad[axis]),
                      (double)degrees(_rate_max_dev_rad[axis]));
    }

    if (!verbose) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 run %u ms, worst %s gap %u.%01u ms, unans %u, txfail %u",
                      (unsigned)elapsed_ms, axis_name(worst_axis),
                      (unsigned)(worst_gap_us / 1000U),
                      (unsigned)((worst_gap_us % 1000U) / 100U),
                      (unsigned)total_unanswered, (unsigned)probe_tx_failed_delta());
    } else {
        // Bus-wide, not per axis: the interface counts frames and not senders.
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: C2 hold done, CAN tx ok %u failed %u",
                      (unsigned)probe_tx_success_delta(),
                      (unsigned)probe_tx_failed_delta());

        // NOT A COMPLIANCE CLAIM, and not a wire measurement either.  The gap above is the
        // interval between frames this driver ACCEPTED, which includes the RX drain's own
        // scheduling; ICD 14.7's 40 ms ATT_FRESH budget is an end-to-end property and the
        // wire needs a listen-only analyser.  Said on the GCS so the line cannot be read
        // off a log as either one.
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: C2 rates are FC-side, not wire or ATT_FRESH");
    }

#if HAL_LOGGING_ENABLED
    log_rate(now_ms);
#endif
}

#if HAL_LOGGING_ENABLED
// GHLD : one row per axis, written when a measurement window closes - once for the initial
// hold, then every AP_PNUGIMBAL_RUN_REPORT_MS while RUN keeps holding.
//
// GIMB already carries the per-sample evidence at 50 Hz and FCnt there gives the achieved
// rate over any window.  This record is the SUMMARY of one window, in a form that does not
// need deriving - including the things GIMB cannot show at all: the true inter-arrival
// gap, the commands answered late, and the commands never answered.
//
// Ph SEPARATES THE PHASES, which is the whole reason the window restarts rather than
// running on: 0 is the initial current-position hold, 1 is RUN. INIT and ALIGN are not
// here - GCMI carries those, at the probe period rather than the command period.
//
// Gap IS IN MICROSECONDS and Age IS IN MILLISECONDS, and they are different quantities.
// Gap is measured between arrivals; Age is sampled once per tick and reads near zero on a
// healthy stream by construction.  See note_feedback_received().
//
// Mov AND MxD ARE ALSO DIFFERENT QUANTITIES, and the pair is deliberate.  Mov is the
// displacement from the hold angle AT THE INSTANT THIS ROW IS WRITTEN; MxD is the largest
// one seen anywhere in the window, sampled at every accepted frame.  An axis that drifted
// out and came back reads Mov 0.00 and MxD whatever it reached, which is the case Mov
// alone could not show.  Both are signed and both are in degrees.
void AP_PNUGimbal_Backend::log_rate(uint32_t now_ms)
{
    const uint32_t elapsed_ms = now_ms - _rate_started_ms;
    const uint32_t tx_fail = probe_tx_failed_delta();

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        const uint32_t rx = fb.frame_cnt - _rate_rx_base[axis];
        const uint32_t unanswered = (_rate_tx[axis] > rx) ? (_rate_tx[axis] - rx) : 0;

        AP::logger().Write("GHLD",
                           GHLD_LABELS,
                           GHLD_UNITS,
                           GHLD_MULTS,
                           GHLD_FMT,
                           AP_HAL::micros64(),
                           axis,
                           _rate_phase,
                           _rate_tx[axis],
                           rx,
                           elapsed_ms,
                           _rate_max_gap_us[axis],
                           (uint16_t)MIN(_rate_max_age_ms[axis], (uint32_t)UINT16_MAX),
                           _rate_miss[axis],
                           unanswered,
                           degrees(fb.position_rad - _hold_rad[axis]),
                           degrees(_rate_max_dev_rad[axis]),
                           tx_fail);
    }
}
#endif  // HAL_LOGGING_ENABLED

void AP_PNUGimbal_Backend::report_hold_refusal(uint8_t axis)
{
    _hold_refused_cnt++;

    const uint32_t now_ms = AP_HAL::millis();
    if ((_hold_refused_cnt > 1) &&
        ((now_ms - _last_hold_refusal_ms) < AP_PNUGIMBAL_WARN_MS)) {
        return;
    }
    _last_hold_refusal_ms = now_ms;

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                  "PNUGimbal: C2 bench mode, %s target refused (%u)",
                  axis_name(axis), (unsigned)_hold_refused_cnt);
}

void AP_PNUGimbal_Backend::report_axis_fault(uint8_t axis, const char *reason)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    // the axis name is wanted in the message, and set_state() only takes one reason
    // string, so build it here rather than losing which axis failed
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "PNUGimbal: %s axis %s (status 0x%x)",
                  axis_name(axis), reason, (unsigned)_axis[axis].feedback.status);
    set_state(State::FAULT, reason);
}

// ---------------------------------------------------------------------------
// Coordinate transforms - GIMBAL-005a stage 4.  See the header for the frames.
// ---------------------------------------------------------------------------

float AP_PNUGimbal_Backend::mount_to_motor(float mount_rad, float dir, float offset_rad,
                                           float mech_rad)
{
    // THE CLAMP HAPPENS HERE, IN THE MOUNT FRAME, and the result is then rotated and
    // translated - so the permitted motor interval is [offset - mech, offset + mech]
    // rather than [-mech, +mech].  dir is +-1, which maps a symmetric interval onto
    // itself, so the bound holds for either direction.
    float clamped = mount_rad;
    if (is_positive(mech_rad)) {
        clamped = constrain_float(mount_rad, -mech_rad, mech_rad);
    }
    return offset_rad + (dir * clamped);
}

float AP_PNUGimbal_Backend::motor_to_mount(float motor_rad, float dir, float offset_rad)
{
    return dir * (motor_rad - offset_rad);
}

// Pure on purpose: it reports through @reason instead of a statustext, so every refusal
// can be exercised off-vehicle.  The caller decides how to announce one.
bool AP_PNUGimbal_Backend::mid_offset_acceptable(State state, bool feedback_valid,
                                                 bool enabled, float offset_rad,
                                                 float mech_rad, float p_max_rad,
                                                 const char *&reason)
{
    // A MIDPOINT MAY ONLY BE ESTABLISHED WHILE HOMING.  Accepting one in RUN would move
    // every absolute target by the offset under a mount that is already flying - the slew
    // limiter would ramp it rather than step it, but an uncommanded move is an
    // uncommanded move.  HOMING is the only state that has measured anything anyway.
    if (state != State::HOMING) {
        reason = "not homing";
        return false;
    }
    if (!feedback_valid) {
        reason = "feedback stale";
        return false;
    }
    if (!enabled) {
        reason = "axis not enabled";
        return false;
    }
    if (!isfinite(offset_rad)) {
        reason = "offset not finite";
        return false;
    }
    if (!isfinite(mech_rad) || !is_positive(mech_rad)) {
        reason = "mech limit invalid";
        return false;
    }
    if (!isfinite(p_max_rad) || !is_positive(p_max_rad)) {
        reason = "PNU_PMAX invalid";
        return false;
    }
    // REACHABILITY.  Feedback is packed over +-PNU_PMAX whatever the control mode is, so
    // the far end of travel has to be expressible: the largest motor angle this axis can
    // be commanded to, or report, is |offset| + mech.  protocol_init()'s check is the
    // offset-free half of this and stays where it is - the offset does not exist yet when
    // it runs.
    if ((fabsf(offset_rad) + mech_rad) > p_max_rad) {
        reason = "offset+limit exceeds PNU_PMAX";
        return false;
    }
    return true;
}

// STAGE 4 SHIPS THIS UNCALLED.  Stage 5 measures the midpoint and calls it, before
// set_state(ALIGN) - see the header for why that ordering is what keeps the command
// continuous across the change of frame.
bool AP_PNUGimbal_Backend::latch_mid_offset(uint8_t axis, float offset_rad,
                                            const char *&reason)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        reason = "bad axis";
        return false;
    }

    const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
    if (!mid_offset_acceptable(_state, fb.valid, status_is_enabled(fb.status), offset_rad,
                               _mech_limit_rad[axis], _frontend.get_p_max(), reason)) {
        // NOTHING IS TOUCHED ON REFUSAL - not the value, not the flag.  A half-applied
        // midpoint would be worse than none, because the transforms would use it.
        return false;
    }

    _mid_offset_rad[axis] = offset_rad;
    _mid_offset_valid[axis] = true;
    return true;
}

// GIMBAL-012.  Pure, so the arithmetic can be exercised without a vehicle.
//
// @measured_half_rad is HALF the stop-to-stop travel.  @mech_rad is the nominal limit.
// The tighter of the two wins, then MARG comes off it - once.
//
// FAILS rather than clamping to zero when nothing sensible is left: a margin bigger than
// the travel means the axis cannot reach its own operating range, and pretending it has a
// zero-width one would let RUN command exactly one angle and call that normal.
bool AP_PNUGimbal_Backend::run_limit_compute(float mech_rad, float measured_half_rad,
                                             float margin_rad, float &limit_rad)
{
    if (!isfinite(mech_rad) || !isfinite(measured_half_rad) || !isfinite(margin_rad)) {
        return false;
    }
    if (!is_positive(mech_rad) || !is_positive(measured_half_rad) ||
        is_negative(margin_rad)) {
        return false;
    }
    const float limit = MIN(mech_rad, measured_half_rad) - margin_rad;
    if (!is_positive(limit)) {
        return false;
    }
    limit_rad = limit;
    return true;
}

bool AP_PNUGimbal_Backend::latch_run_limit(uint8_t axis, float cw_rad, float ccw_rad,
                                           const char *&reason)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        reason = "bad axis";
        return false;
    }

    // Half the measured travel.  The midpoint is the mean of these two, and the drive has
    // just been re-zeroed on it, so this is the distance to EITHER stop.
    const float half_rad = fabsf(cw_rad - ccw_rad) * 0.5f;

    float limit_rad = 0.0f;
    if (!run_limit_compute(_mech_limit_rad[axis], half_rad, _operating_margin_rad,
                           limit_rad)) {
        reason = "no operating range left";
        return false;
    }

    _run_limit_rad[axis] = limit_rad;
    _run_limit_valid[axis] = true;
    _run_limit_reported[axis] = false;
    return true;
}

float AP_PNUGimbal_Backend::apply_run_soft_limit(uint8_t axis, float motor_rad) const
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return motor_rad;
    }

    // RUN ONLY.  HOMING drives deliberately into the stops, ALIGN and HOLD re-seat the
    // command on a measurement that is already inside the travel, and MAINTENANCE is the
    // operator's.  Clamping any of those would break the measurement this limit is made
    // from.
    if (_state != State::RUN) {
        return motor_rad;
    }
    if (!_run_limit_valid[axis]) {
        // Caller must have asked run_limit_missing() first.  When homing is NOT required
        // there is no measurement to be had and the nominal clamp in set_target() is the
        // only limit there has ever been for that configuration.
        return motor_rad;
    }

    // Motor frame, and the re-zero put the mechanical midpoint at zero, so the interval
    // really is symmetric about the drive's own origin.
    return constrain_float(motor_rad, -_run_limit_rad[axis], _run_limit_rad[axis]);
}

bool AP_PNUGimbal_Backend::run_limit_refusal_due(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES || _run_limit_reported[axis]) {
        return false;
    }
    _run_limit_reported[axis] = true;
    return true;
}

bool AP_PNUGimbal_Backend::run_limit_missing(uint8_t axis) const
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return true;
    }
    if (!_homing_enabled) {
        return false;           // nothing was ever supposed to measure one
    }
    return !_run_limit_valid[axis];
}

// ---------------------------------------------------------------------------
// Targets
// ---------------------------------------------------------------------------

void AP_PNUGimbal_Backend::set_target(uint8_t axis, const AP_PNUGimbal_Target &target)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }

    // GIMBAL-001 stage C2-A.  CAN_Dn_PNU_GRUN IS A BENCH MODE THAT MOVES NOTHING.  The
    // hold target is written by enter_hold() from the measured angle and must not be
    // overridden - not during the hold window, and not after it either, because what
    // would follow the window is C2-B controlled movement and that is not written.
    //
    // REFUSED HERE RATHER THAN IN transmit().  Dropping the frame later would leave
    // _axis[].target holding a mount angle that nothing had sent: a stale target, sitting
    // one changed condition away from being sent as a step.  Refusing at the boundary
    // means the only position in this class is the one the drive reported.
    if (_run_probe_enabled) {
        report_hold_refusal(axis);
        return;
    }

    // Section 9: reject non-finite command floats.  Rejecting here rather than at encode
    // time means a bad value never becomes the last good target either.
    if (!isfinite(target.position_rad) || !isfinite(target.velocity_rads) ||
        !isfinite(target.kp) || !isfinite(target.kd) || !isfinite(target.torque_nm)) {
        report_rejected_target(axis);
        return;
    }

    _axis[axis].target = target;

    // GIMBAL-005a stage 5.  THE OPERATOR TRIM, APPLIED EXACTLY ONCE, and applied here for
    // three reasons: it is the mount frame, so the trim means what the operator thinks it
    // means; it is in front of the mechanical clamp below, so a trim cannot command past a
    // hard stop; and it is in front of advance_commanded(), so changing a trim arrives as
    // a slew-limited move rather than a step.
    //
    // HOMING DOES NOT COME THROUGH HERE.  The search writes _axis[].commanded directly, so
    // "no pointing trim during the endpoint search" is structural rather than a flag -
    // the same isolation that keeps AP_Mount from overriding a sweep.
    // Into the MOTOR frame.  This and get_feedback() are the only two places the mount
    // convention and the motor convention meet.
    //
    // MECHANICAL LIMIT - the hard stop, applied in the layer that owns the wire, and
    // applied in the MOUNT frame before the transform so that it travels with the
    // midpoint.  MNT1_ROLL/PITCH/YAW_MIN/MAX carry the OPERATING limits and AP_Mount has
    // already applied them; this is 5 degrees further out and is applied again on
    // purpose, because the targeting layer and the layer that owns the wire are different
    // layers and a bug in the first must not drive a bulky payload into the skid struts.
    //
    // WHAT IT DOES AND DOES NOT GUARANTEE.  MRLL/MPIT/MYAW are SOFTWARE limits - operator
    // set, provisional, never measured against this mount.  They coincide with the
    // physical stops only if the midpoint is real and the half-travel is right, and
    // WITHOUT A VALID MIDPOINT THEY GUARANTEE NOTHING PHYSICAL: the interval is centred
    // on wherever the encoder happened to sit at power-up.
    const float dir = _axis_dir[axis];
    const float offset_rad = _mid_offset_valid[axis] ? _mid_offset_rad[axis] : 0.0f;

    // GIMBAL-012.  THE MEASURED OPERATING LIMIT, APPLIED AFTER EVERYTHING ELSE - after
    // AP_Mount's stabilisation and its own MNT1_*_MIN/MAX, after the trim, after the
    // nominal mechanical clamp and after the transform into the motor frame.  It is last
    // because it is the only bound in the chain that was MEASURED on this mount; the ones
    // in front of it are all somebody's belief about the hardware.
    //
    // Bounding the TARGET as well as the frame on the wire keeps the slew limiter honest:
    // left unbounded, commanded would walk off past the limit while every frame sent was
    // clamped, and the axis would then lag by that distance when the target came back.
    _axis[axis].target.position_rad =
        apply_run_soft_limit(axis,
                             mount_to_motor(target.position_rad + _trim_rad[axis],
                                            dir, offset_rad, _mech_limit_rad[axis]));

    // THE OFFSET IS A POSITION TRANSLATION.  A rate and a torque are translation
    // invariant, so only the direction applies to them - writing the offset into either
    // would be a units error, not just a frame error.
    _axis[axis].target.velocity_rads = target.velocity_rads * dir;
    _axis[axis].target.torque_nm = target.torque_nm * dir;

    _axis[axis].target_valid = true;
}

bool AP_PNUGimbal_Backend::get_feedback(uint8_t axis, AP_PNUGimbal_Feedback &feedback) const
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return false;
    }
    feedback = _axis[axis].feedback;

    // back out of the MOTOR frame into the mount's convention, the exact inverse of
    // set_target().  Position carries the midpoint; rate and torque carry only the sign.
    const float dir = _axis_dir[axis];
    const float offset_rad = _mid_offset_valid[axis] ? _mid_offset_rad[axis] : 0.0f;

    feedback.position_rad = motor_to_mount(feedback.position_rad, dir, offset_rad);
    feedback.velocity_rads *= dir;
    feedback.torque_nm *= dir;

    return feedback.valid;
}

// Walk the commanded angle toward the target at no more than CAN_Dn_PNU_SLEW deg/s.
//
// This earns its place twice.  ALIGN needs it so that the first mount target - which may
// be 25 degrees away from where the mount is sitting - does not arrive as a step at full
// stiffness.  RUN needs the same limit to bound how fast anything can command a bulky
// payload to move.  One mechanism, and cheaper than ramping stiffness.
void AP_PNUGimbal_Backend::advance_commanded(void)
{
    // THE INTERVAL IS MEASURED, NOT ASSUMED.  Until 5.1.27 the step was
    // _slew_rate_rads / AP_PNU_CAN_LOOP_HZ, which is the step CAN_Dn_PNU_SLEW means only
    // if the driver thread really achieves that rate.  Before 5.1.26 it did not, and the
    // realised limit was 0.70 - 0.72 of the parameter; fixing the loop made this
    // arithmetic accidentally right rather than right, and any future change to the loop
    // rate - or any run of missed ticks - would break it again with no symptom beyond a
    // payload moving at the wrong speed.  PNUCAN-001.
    const uint32_t now_us = AP_HAL::micros();

    // Unsigned throughout, so micros() wrapping at 71 minutes still yields the true
    // interval.  See AP_PNUGIMBAL_SLEW_DT_* for why there is a floor case and a clamp.
    uint32_t dt_us = AP_PNUGIMBAL_SLEW_DT_NOM_US;
    if (_slew_last_valid) {
        dt_us = MIN(now_us - _slew_last_us, (uint32_t)AP_PNUGIMBAL_SLEW_DT_MAX_US);
    }
    _slew_last_us = now_us;
    _slew_last_valid = true;

    // ZERO SLEW RATE AND ZERO ELAPSED TIME BOTH GIVE A ZERO STEP, AND THEY MEAN OPPOSITE
    // THINGS: the first is CAN_Dn_PNU_SLEW = 0, no limit at all; the second is that no
    // time has passed, so nothing may move yet.  They are kept apart here because
    // conflating them is not a rounding error - it lets the target through whole.  SITL
    // hands out the same micros() twice when a tick overruns, and a build that tested
    // only max_step_rad passed a 43 degree target in a single tick on five ticks of a
    // 33 second run.  Measured 2026-11-11, before this guard existed.
    const bool slew_limited = (_slew_rate_rads > 0.0f);
    const float max_step_rad = slew_limited ? _slew_rate_rads * (float(dt_us) * 1.0e-6f)
                                            : 0.0f;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        AxisState &state = _axis[axis];
        if (!state.target_valid) {
            continue;
        }

        // everything except the angle passes straight through - the gains and the
        // feed-forward torque are not things a rate limit means anything for
        const float held_angle = state.commanded.position_rad;
        state.commanded = state.target;

        if (slew_limited) {
            const float err = state.target.position_rad - held_angle;
            state.commanded.position_rad = held_angle + constrain_float(err, -max_step_rad,
                                                                        max_step_rad);
        }
    }
}

// Start from where the mount actually is.  Section 9 of the protocol note requires
// position control to start from the measured current angle; without this the mount snaps
// to the first target the moment stiffness comes up, which with a heavy SAR payload is the
// one thing in this design that could break hardware.
void AP_PNUGimbal_Backend::seed_commanded_from_feedback(void)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        AxisState &state = _axis[axis];
        state.commanded = AP_PNUGimbal_Target{};
        if (state.feedback.valid) {
            state.commanded.position_rad = state.feedback.position_rad;
        }
    }
}

void AP_PNUGimbal_Backend::check_feedback_timeout(void)
{
    const uint32_t now_ms = AP_HAL::millis();

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        AxisState &state = _axis[axis];
        if (!state.feedback.valid) {
            continue;
        }
        if ((now_ms - state.feedback.last_update_ms) < AP_PNUGIMBAL_FB_TIMEOUT_MS) {
            continue;
        }

        state.feedback.valid = false;
        if (!state.timeout_reported) {
            state.timeout_reported = true;
            // GIMBAL-001 stage C1, D3.  THE ONLY THING THAT CHANGES IS THE MESSAGE.  After a
            // SUCCESSFUL commissioning run the probe has stopped and the motors have been
            // disabled, so silence is the intended outcome and reporting it as a warning
            // says something went wrong at the moment nothing did.
            //
            // Everything else below is untouched in every state - the validity flag, the
            // origin invalidation, timeout_reported and the GIMB record - and RUN's own
            // feedback-loss fault does not come through here at all: run_state_machine()'s
            // RUN arm faults on !feedback.valid every tick, independently of this message.
            const bool expected = _commission_silence_expected && (_state == State::FAULT);
            GCS_SEND_TEXT(expected ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                          expected ? "PNUGimbal: %s feedback stopped after %u frames, expected"
                                   : "PNUGimbal: %s feedback lost after %u frames",
                          axis_name(axis), (unsigned)state.feedback.frame_cnt);
        }

        invalidate_origin("feedback lost");
    }
}

// THE ORIGIN IS GONE WHENEVER AN AXIS STOPS REPORTING OR THE MOTORS ARE DISABLED, and the
// first of those is deliberately pessimistic.
//
// PNU confirmed on 2026-11-24 that the motor's zero reference has to be established again
// after startup: a motor reboot loses it, just as an FC reboot loses everything the FC holds.
// The FC cannot tell those apart from a dropped connector.  A power-on cycle takes far longer
// than AP_PNUGIMBAL_FB_TIMEOUT_MS so a reboot always surfaces here - but sec 1 says motors are
// ENABLED at power-up, so a rebooted drive then reports 0x1 exactly like one that never
// stopped, and comparing the recovered angle against the previous one settles nothing either:
// a discontinuity is evidence of loss, its absence is NOT evidence of validity - GIMBAL-007.
//
// So every feedback loss invalidates.  The cost is real and is accepted: a gap longer than the
// timeout ends gimbal stabilisation for the rest of that flight, because homing must never
// restart in the air.  A bogus origin under a heavy payload is the worse of the two.
//
// The second trigger needs no such hedging: a disable is something this driver DID, not
// something it inferred, and set_state() is the single place it happens.
// THE MIDPOINT GOES WITH THE ORIGIN.  Leaving it behind would let the transforms keep
// using a measurement whose reference no longer exists, and every absolute target would be
// wrong by the offset with nothing saying so.  Nothing can transmit a stale command
// either: every route that reaches here lands in FAULT or MAINTENANCE, whose entry clears
// target_valid on every axis, so transmit() has nothing to send and advance_commanded()
// holds the commanded angle where it was.
//
// The midpoints are cleared UNCONDITIONALLY while the message is still sent only once.
// They cannot share the _homed_this_boot guard: that flag is not set until all three axes
// have homed, so a run that latched roll and then aborted during yaw would have kept
// roll's midpoint.  The stage 4 gtest caught exactly that.
bool AP_PNUGimbal_Backend::clear_origin_state(void)
{
    bool had_origin = _homed_this_boot;
    _homed_this_boot = false;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        had_origin = had_origin || _mid_offset_valid[axis];
        _mid_offset_valid[axis] = false;

        // GIMBAL-012.  The operating limit is measured FROM the origin, so it cannot
        // outlive it.  Keeping it would leave a bound that looks measured, centred on a
        // zero that no longer means anything.
        _run_limit_valid[axis] = false;
        _run_limit_rad[axis] = 0.0f;
        _run_limit_reported[axis] = false;
    }
    return had_origin;
}

void AP_PNUGimbal_Backend::invalidate_origin(const char *reason)
{
    // GIMBAL-001 stage C2-B.  The C2-B session reference dies with the origin, from the
    // same call, so the two cannot disagree.  Everything that invalidates one - a fault,
    // a disable, feedback loss - invalidates the other, and C2B_READY becomes
    // unreachable until a new session establishes a new reference.
    c2b_invalidate_reference(reason);

    if (!clear_origin_state()) {
        return;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "PNUGimbal: origin lost (%s), homing required",
                  reason);
}

// ---------------------------------------------------------------------------
// Operator actions
// ---------------------------------------------------------------------------

bool AP_PNUGimbal_Backend::zero_allowed(State state, bool locked_by_commission,
                                        const char *&reason)
{
    // Zero-setting redefines the coordinate system every limit is expressed in, so it is
    // refused while the mount is being flown.  MAINTENANCE and FAULT are the states where
    // it cannot surprise anyone.
    if ((state != State::MAINTENANCE) && (state != State::FAULT)) {
        reason = "not MAINTENANCE or FAULT";
        return false;
    }
    // GIMBAL-001 stage C1, D2.  A commissioning run ends in FAULT BY DESIGN, which made
    // FAULT a routine end state for the first time - and FAULT is a state the gate above
    // would otherwise accept.  C1 has just printed three uncalibrated motor angles, so an
    // operator reaching for a zero to tidy them up is the obvious next move, and the bench
    // indicates that zero then survives a motor power cycle.
    //
    // MAINTENANCE IS DELIBERATELY UNAFFECTED - it is the state where zeroing is meant to
    // happen - and so is every FAULT this boot did not reach through commissioning.
    //
    // C2-A IS LOCKED OUT ON THE SAME ARGUMENT.  It also ends every session in FAULT, it
    // also prints the uncalibrated angles, and it reaches FAULT more ways than C1 does -
    // a verification failure, a lost axis during the hold, an arming.  init() therefore
    // sets the lock for the whole boot as soon as CAN_Dn_PNU_GRUN is seen.
    if ((state == State::FAULT) && locked_by_commission) {
        reason = "FAULT came from commissioning, reboot first";
        return false;
    }
    return true;
}

void AP_PNUGimbal_Backend::request_zero(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    const char *reason = nullptr;
    if (!zero_allowed(_state, _zero_locked_by_commission, reason)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "PNUGimbal: zero refused, %s", reason);
        return;
    }
    queue_zero(axis);
}

void AP_PNUGimbal_Backend::request_clear_errors(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    queue_clear_errors(axis);

    // clearing a fault is also how FAULT is left.  MAINTENANCE is deliberately NOT left
    // this way - see init().
    if (_state == State::FAULT) {
        set_state(State::INIT, "errors cleared");
    }
}

// ---------------------------------------------------------------------------
// Health
// ---------------------------------------------------------------------------

// Healthy means RUN with every axis reporting fresh feedback, and nothing less.
//
// AP_Mount::pre_arm_checks() fails on !healthy() as Check::CAMERA, so this is the arming
// interlock: an unhomed or faulted mount cannot be armed.  That matters because with a
// relative encoder whose zero is assumed not to persist, an unhomed mount's angles are
// relative to wherever it powered up and the mechanical clamp means nothing.  The
// documented operator override is ARMING_SKIPCHK bit 16 (Camera, decimal 65536), the same
// escape hatch PNU-ISSUE(D9b) established for the PMU.
bool AP_PNUGimbal_Backend::healthy(void) const
{
    // GIMBAL-001 stage C2-A is DISARMED BENCH TESTING, so it reports the mount unhealthy
    // for the whole session even once it reaches RUN.  AP_Mount_PNUGimbal::healthy() feeds
    // the pre-arm check, so this is what actually stops a vehicle arming on a mount that
    // refuses every target - the armed checks in the state machine are the backstop for an
    // operator who has set ARMING_SKIPCHK.
    if (_run_probe_enabled) {
        return false;
    }
    if (_state != State::RUN) {
        return false;
    }
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (!_axis[axis].feedback.valid) {
            return false;
        }
    }
    return true;
}

void AP_PNUGimbal_Backend::note_position_sent(uint8_t axis, float position_rad)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    _last_sent_rad[axis] = position_rad;
    _last_sent_ms[axis] = AP_HAL::millis();
    _last_sent_valid[axis] = true;

    // GIMBAL-001 stage C2-A.  THE TX SIDE OF THE MEASUREMENT, counted where the frame
    // actually reached the interface rather than where one was prepared.
    if (!_rate_active) {
        return;
    }
    _rate_tx[axis]++;
    const uint32_t fc = _axis[axis].feedback.frame_cnt;
    // "LATE", NOT "LOST".  This counts commands after which no new frame had arrived by
    // the time the NEXT command went out - which a drive one tick behind produces just as
    // readily as a drive that dropped the answer entirely.  It is an UPPER BOUND on
    // losses.  The losses themselves are the shortfall of RX against TX at the window's
    // close, which rate_report() computes separately and logs as Uns.
    //
    // Judged from the second command onwards, because the first has nothing to compare
    // against - so the window's own boundary cannot manufacture a count.  The last command
    // is never judged either: it is judged by its successor, which falls in the next
    // window.  Both ends are therefore clean.
    if ((_rate_tx[axis] > 1) && (fc == _rate_last_fc[axis])) {
        _rate_miss[axis]++;
    }
    _rate_last_fc[axis] = fc;
}

#if HAL_LOGGING_ENABLED
// ---------------------------------------------------------------------------
// GIMB : the measured state of each axis, which nothing in this project could see before.
//
// WHY THIS RECORD EXISTS.  AP_PNUGimbal_Feedback has been decoded and timestamped on every
// accepted frame since 5.1.13 and NOTHING CONSUMED IT.  The only dataflash record touching
// the gimbal was MNT, and both halves of MNT come from the same command chain - DRoll
// against Roll is the AHRS correction the FC computed, not a tracking error, and no MNT row
// can show whether a motor went anywhere near it.  Torque in particular has no other home,
// and GIMBAL-002's endpoint test cannot be tuned without it.
//
// IT IS PERIODIC, NOT PER FRAME, and that is a deliberate trade.  Logging inside
// handle_frame() would give exact arrival times, but it would put a logger call inside the
// RX drain's 24-frame / 1500 us budget - work that could push a frame past the budget and
// change what the driver does, which stage 1 is not allowed to do.  Worse, a non-critical
// Write() is DROPPED when the logger buffer is full, so a missing row would be
// indistinguishable from a missing frame and any rate derived from the log would be wrong
// with no way to tell.  Periodic rows cannot lie that way: FCnt carries the true count
// whatever the logger did with the rows, and New says outright whether this row carries a
// sample the previous one did not.
//
// What it therefore CANNOT give is inter-frame jitter.  FCnt deltas give the achieved rate
// over any window, which is what GIMBAL-001 needs measured; the distribution within that
// window is a candump question on a bench, not an FC log question.
//
// TimeUS IS LOG-WRITE TIME, NOT CAN RECEPTION TIME.  Age is measured from
// feedback.last_update_ms, which handle_frame() sets when it PROCESSES the frame - the
// driver already receives a hardware rx_time_us in AP_PNU_CAN::rx_spin() and discards it.
// Plumbing that through would change handle_frame()'s signature for the PMU and the SAR
// too, so decision D3 deferred it.  The error is bounded by one RX drain.
//
// EVERY MEASURED COLUMN IS IN THE MOTOR FRAME - decision D1.  No CAN_Dn_PNU_DRLL/DPIT/DYAW
// direction and no midpoint offset is applied, because this is what the state machine and
// the homing detector actually decide on.  Multiply by the configured direction to read it
// in the mount's convention.
// ---------------------------------------------------------------------------
void AP_PNUGimbal_Backend::log_feedback(uint32_t tick)
{
    if ((tick % AP_PNUGIMBAL_LOG_DIVISOR) != 0) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    const uint64_t now_us = AP_HAL::micros64();

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;

        // NEW SAMPLE OR A REPEAT?  frame_cnt is incremented on every accepted frame
        // regardless of payload, so a frame carrying an unchanged angle still counts -
        // which is the same rule homing_stalled() judges by.
        //
        // New says ONLY that this row carries feedback the previously EMITTED row did
        // not.  It is NOT a dataflash write-success indicator: a non-critical Write() is
        // dropped when the buffer is full, and the drop happens after this decision, so a
        // row that never reaches the file still moves _logged_fb_cnt.  When rows are
        // missing from a log, FCnt deltas are authoritative and New is not.
        const bool is_new = (fb.frame_cnt != _logged_fb_cnt[axis]);
        _logged_fb_cnt[axis] = fb.frame_cnt;

        // ages saturate rather than wrap: an axis that has never reported would otherwise
        // show a plausible small number computed from last_update_ms = 0
        const uint16_t fb_age_ms = fb.valid ? (uint16_t)MIN(now_ms - fb.last_update_ms,
                                                            (uint32_t)UINT16_MAX)
                                            : UINT16_MAX;
        const uint16_t tx_age_ms = _last_sent_valid[axis]
                                   ? (uint16_t)MIN(now_ms - _last_sent_ms[axis],
                                                   (uint32_t)UINT16_MAX)
                                   : UINT16_MAX;

        // Cmd and Pos in one row are NOT a synchronised pair and must not be read as one.
        // Cmd is as old as TxA says, Pos as old as Age says, and in any state that does not
        // transmit - MAINTENANCE, FAULT, or RUN before the first target - Cmd holds its
        // last value unchanged while TxA grows without bound.
        //
        // St is always meaningful.  HPh AND HAx ARE NOT: they are only ever written by
        // homing_set_phase(), so outside HOMING they hold whatever the last homing run
        // left behind - SEEK_CW and axis 0 if it never ran, VERIFY and axis 2 after a
        // successful one.  Read them only on rows where St == 1.
        AP::logger().Write("GIMB",
                           "TimeUS,I,Pos,Cmd,Vel,Trq,Stat,Age,TxA,FCnt,New,Val,St,HPh,HAx",
                           "s#ddkt-ss-----#",
                           "F-0000-CC------",
                           "QBffffBHHIBBBBB",
                           now_us,
                           axis,
                           degrees(fb.position_rad),
                           _last_sent_valid[axis] ? degrees(_last_sent_rad[axis]) : nanf(""),
                           degrees(fb.velocity_rads),
                           fb.torque_nm,
                           fb.status,
                           fb_age_ms,
                           tx_age_ms,
                           fb.frame_cnt,
                           (uint8_t)is_new,
                           (uint8_t)fb.valid,
                           (uint8_t)_state,
                           (uint8_t)_homing_phase,
                           _homing_axis);
    }
}
// GCMI : GIMBAL-001 stage C1 progress, one row per axis per logged tick.
//
// A SEPARATE RECORD RATHER THAN MORE GIMB COLUMNS.  GIMB's fifteen fields are a stated
// verification property of this driver and every analysis of an existing log assumes them;
// and this record only exists for the few seconds commissioning runs, so it costs nothing
// in flight where GIMB costs something on every tick.
//
// CSt is the CommState enum: 0 idle, 1 clearing, 2 enabling, 3 probing, 4 DETECTED,
// 5 FAILED.  Prb counts probe frames the interface ACCEPTED - not frames acknowledged on
// the wire, which is @SYS/can0_stats.txt's tx_success and nothing this driver can see.
// Vld counts answers that passed every check INCLUDING the ENABLED status nibble, so
// Prb > 0 with Vld == 0 is a drive that is talking but not in control mode.
// ---------------------------------------------------------------------------
// GTMP : the two temperatures the drive already reports, once a second per axis.
//
// A SEPARATE RECORD RATHER THAN MORE GIMB COLUMNS, for the same reason GCMI is one: GIMB's
// fifteen fields are a stated verification property of this driver and every existing
// analysis of an existing log assumes them.  Temperature is also a far slower quantity than
// anything in GIMB, so sharing its 50 Hz rate would cost fifty times the rows to say the
// same thing.
//
// OBSERVATION ONLY.  Nothing reads TMos or TRot - not the state machine, not any protection,
// not any threshold - and nothing here creates one.  The drive has its own OT setting and its
// own 0xB/0xC fault codes; this record exists so that a bench run produces the thermal history
// those codes would otherwise be the only evidence of.
//
// THE SIGN CONVENTION IS THE MANUAL'S.  decode_feedback() reads both bytes as int8_t, which
// the CubeMars manual confirms, so sub-zero ambient reads correctly and the reportable range
// is -128 to +127 C.  A drive whose winding passed +127 C would wrap - but OT is configured
// at 100 C and 0xC is a fault code, so that is a condition the drive is meant to act on well
// before this record could misreport it.  Rows are what the drive said, not a measurement
// this project has validated: no sensor location, response or accuracy is established.
// ---------------------------------------------------------------------------
void AP_PNUGimbal_Backend::log_temps(uint32_t tick)
{
    if ((tick % AP_PNUGIMBAL_TEMP_LOG_DIVISOR) != 0) {
        return;
    }

    const uint64_t now_us = AP_HAL::micros64();

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        if (!fb.valid) {
            // nothing has ever been reported for this axis, so there is no temperature to
            // record.  A disabled or absent axis never becomes valid, so this is also what
            // keeps rows to the axes that exist.
            continue;
        }
        AP::logger().Write("GTMP",
                           "TimeUS,I,TMos,TRot",
                           "s#OO",
                           "F---",
                           "QBbb",
                           now_us,
                           axis,
                           fb.driver_temp_c,
                           fb.motor_temp_c);
    }
}

void AP_PNUGimbal_Backend::log_commission(uint32_t tick)
{
    if ((tick % AP_PNUGIMBAL_LOG_DIVISOR) != 0) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    const uint64_t now_us = AP_HAL::micros64();

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        const AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        const uint16_t age_ms = fb.valid ? (uint16_t)MIN(now_ms - fb.last_update_ms,
                                                         (uint32_t)UINT16_MAX)
                                         : UINT16_MAX;
        // MxA is the WORST age seen since this axis was detected, which is the evidence a
        // frame count cannot carry: an axis can be answering on the tick it is logged and
        // still have been silent for 400 ms inside its verification window.
        AP::logger().Write("GCMI",
                           "TimeUS,I,CSt,Prb,Vld,FCnt,Age,MxA,Stat,Pos",
                           "s#----ss-d",
                           "F-----CC-0",
                           "QBBIIIHHBf",
                           now_us,
                           axis,
                           (uint8_t)_comm[axis],
                           _comm_probes[axis],
                           _comm_valid[axis],
                           fb.frame_cnt,
                           age_ms,
                           (uint16_t)MIN(_comm_max_age_ms[axis], (uint32_t)UINT16_MAX),
                           fb.status,
                           degrees(fb.position_rad));
    }
}
#endif  // HAL_LOGGING_ENABLED

void AP_PNUGimbal_Backend::report_rejected_target(uint8_t axis)
{
    _rejected_target_cnt++;

    const uint32_t now_ms = AP_HAL::millis();
    if ((_rejected_target_cnt > 1) &&
        ((now_ms - _last_rejected_target_warn_ms) < AP_PNUGIMBAL_WARN_MS)) {
        return;
    }
    _last_rejected_target_warn_ms = now_ms;

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "PNUGimbal: %s target not finite (%u dropped)",
                  axis_name(axis), (unsigned)_rejected_target_cnt);
}

#endif  // AP_PNUGIMBAL_ENABLED
