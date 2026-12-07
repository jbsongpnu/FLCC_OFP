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
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        queue_clear_errors(axis);
        _axis[axis].target_valid = false;
    }
    queue_enable(true);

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

void AP_PNUGimbal_Backend::update(uint32_t tick)
{
    check_feedback_timeout();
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
        set_state(State::INIT, "startup delay elapsed");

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
                      "PNUGimbal: delayed INIT at t=%u ms (GDLY=%u, probe %s)",
                      (unsigned)now_ms, (unsigned)_startup_delay_ms,
                      _probe_enabled ? "on" : "off");
        return;

    case State::INIT:
        // any axis reporting a fault during startup aborts, per Appendix 1 item 6 -
        // "abort if the feedback Status/Error value is not 1"
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            if (_axis[axis].feedback.valid && status_is_fault(_axis[axis].feedback.status)) {
                report_axis_fault(axis, "fault during init");
                return;
            }
        }
        if (all_axes_enabled()) {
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

    case State::HOMING:
        run_homing();
        return;

    case State::ALIGN:
        // ALIGN is a one-shot: it seeds the command from the measured angle so the first
        // mount target is approached from where the mount actually is, rather than
        // arriving as a step from zero.  The slew limiter does the rest, which is why
        // there is no ramp here - one mechanism, two jobs.
        set_state(State::RUN, "command seeded from measured");
        return;

    case State::RUN:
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
        return;

    case State::MAINTENANCE:
    case State::FAULT:
        // both are terminal until something explicitly clears them.  FAULT is left by
        // request_clear_errors(); MAINTENANCE only by a reboot.
        return;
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
        _probe_base_valid = true;
        _probe_base_tx_err = _frontend.get_tx_error_count();
        const AP_HAL::CANIface::bus_stats_t *stats = _frontend.get_can_statistics();
        if (stats != nullptr) {
            _probe_base_tx_success = stats->tx_success;
            _probe_base_tx_timedout = stats->tx_timedout;
            _probe_base_tx_abort = stats->tx_abort;
            _probe_base_busoff = stats->num_busoff_err;
        }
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

// ---------------------------------------------------------------------------
// Targets
// ---------------------------------------------------------------------------

void AP_PNUGimbal_Backend::set_target(uint8_t axis, const AP_PNUGimbal_Target &target)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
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

    _axis[axis].target.position_rad = mount_to_motor(target.position_rad, dir, offset_rad,
                                                     _mech_limit_rad[axis]);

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
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "PNUGimbal: %s feedback lost after %u frames",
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
    }
    return had_origin;
}

void AP_PNUGimbal_Backend::invalidate_origin(const char *reason)
{
    if (!clear_origin_state()) {
        return;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "PNUGimbal: origin lost (%s), homing required",
                  reason);
}

// ---------------------------------------------------------------------------
// Operator actions
// ---------------------------------------------------------------------------

void AP_PNUGimbal_Backend::request_zero(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    // Zero-setting redefines the coordinate system every limit is expressed in, so it is
    // refused while the mount is being flown.  MAINTENANCE and FAULT are the states where
    // it cannot surprise anyone.
    if ((_state != State::MAINTENANCE) && (_state != State::FAULT)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "PNUGimbal: zero refused in %s",
                      state_str(_state));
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
