#include "AP_PNUGimbal_Backend.h"

#if AP_PNUGIMBAL_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>

#include <AP_PNU_CAN/AP_PNU_CAN.h>

// PNU : the Appendix 1 gimbal payload initialisation procedure, from
// PNUGimbal_CAN_Protocol_Type_CubeMars.md.
//
// THIS IS THE MOST HAZARDOUS ROUTINE IN THIS DRIVER.  It deliberately drives a bulky SAR
// payload into three sets of mechanical hard stops, and it does so with the mechanical
// clamp disabled - before the zero is found that clamp is relative to wherever the mount
// powered up, so honouring it would prevent ever reaching an endpoint.  The only thing
// protecting the payload is the bounded stiffness and torque the commands below carry.
//
// WHY MIT MODE IS MANDATORY.  Appendix 1 item 2 specifies it, and the reason is that MIT is
// the only mode where the host bounds the push into a stop.  During a sweep this code sends
// kp = 0, kd = CAN_Dn_PNU_HKD and v = +-CAN_Dn_PNU_HVEL, which is velocity-style impedance
// control: at stall the measured velocity is zero, so the torque settles at
//
//     tau_stall = HKD * HVEL
//
// a number the operator chooses directly.  A position/velocity-mode command runs a cascaded
// loop whose torque the host cannot limit from the CAN frame at all.  init() refuses to arm
// this sequence in any other mode.
//
// ENDPOINT DETECTION IS BY ANGLE ONLY.  Appendix 1 item 4 is explicit: the overcurrent,
// undervoltage and overload status codes are **emergency stop conditions, not endpoint
// detection criteria**.  So an endpoint is "the angle stopped changing while motion was
// still commanded" - a stall detector - and any fault status aborts the whole sequence
// rather than being read as an endpoint.
//
// WHAT IS STILL UNMEASURED.  The stall threshold and dwell, the approach velocity and the
// two gains are all parameters with provisional defaults, and the only one PNU has settled
// is the 1 second dwell.  They need a bench.  CAN_Dn_PNU_HOME therefore DEFAULTS TO 0 - this
// sequence does not run until somebody turns it on deliberately.

const char *AP_PNUGimbal_Backend::homing_phase_str(HomingPhase phase)
{
    switch (phase) {
    case HomingPhase::SEEK_CW:     return "seek CW";
    case HomingPhase::BACKOFF_CW:  return "backoff CW";
    case HomingPhase::RESEEK_CW:   return "reseek CW";
    case HomingPhase::SEEK_CCW:    return "seek CCW";
    case HomingPhase::BACKOFF_CCW: return "backoff CCW";
    case HomingPhase::RESEEK_CCW:  return "reseek CCW";
    case HomingPhase::VALIDATE:    return "validate";
    case HomingPhase::GOTO_MID:    return "goto mid";
    case HomingPhase::SETTLE:      return "settle";
    case HomingPhase::ZERO:        return "zero";
    case HomingPhase::VERIFY:      return "verify";
    }
    return "?";
}

// Nominal total travel of one axis: the mechanical limit is a symmetric plus/minus bound,
// so the stop-to-stop range is twice it - 60 / 60 / 40 degrees for roll / pitch / yaw.
float AP_PNUGimbal_Backend::homing_nominal_travel_rad(uint8_t axis) const
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return 0.0f;
    }
    return 2.0f * _mech_limit_rad[axis];
}

// How long one sweep may take before it is called a failure: the time to cross the whole
// axis at the approach velocity, doubled because the sweep may start from the far end, plus
// slack.  Derived rather than a parameter - a timeout that can be set inconsistently with
// the velocity is a trap.
uint32_t AP_PNUGimbal_Backend::homing_sweep_timeout_ms(uint8_t axis) const
{
    if (!is_positive(_homing_vel_rads)) {
        return AP_PNUGIMBAL_HOMING_SLACK_MS;
    }
    const float sweep_s = (2.0f * homing_nominal_travel_rad(axis)) / _homing_vel_rads;
    return uint32_t(sweep_s * 1000.0f) + AP_PNUGIMBAL_HOMING_SLACK_MS;
}

void AP_PNUGimbal_Backend::start_homing(void)
{
    _homing_axis = AP_PNUGIMBAL_AXIS_ROLL;

    // GIMBAL-005a stage 5.  SAY WHAT THIS RUN IS ACTUALLY USING.  Every value below is a
    // parameter read once at init, so a change to any of them takes effect at the NEXT
    // boot and not during a search - and an operator who has just changed one needs to be
    // able to see, from the log of the run itself, which value the run actually used.
    // Without this the only way to tell HVEL 2 from HVEL 10 is to time the sweeps.
    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                  "PNUGimbal: homing %s at %.1f deg/s, HTRQ %.2f, RTRQ %.2f Nm",
                  homing_posvel() ? "Pos-Vel" : "MIT",
                  (double)degrees(_homing_vel_rads),
                  (double)_homing_torque_nm, (double)_run_torque_nm);

    // Hold every axis where it powered up before anything starts moving.  The manual does
    // not define what an enabled motor does with no command outstanding, and a bulky
    // payload swinging on an uncommanded axis while another drives into a stop is exactly
    // the collision the mechanical limits exist to prevent.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        _hold_angle_rad[axis] = _axis[axis].feedback.position_rad;
    }

    homing_set_phase(HomingPhase::SEEK_CW);
}

void AP_PNUGimbal_Backend::homing_set_phase(HomingPhase phase)
{
    _homing_phase = phase;
    _phase_entered_ms = AP_HAL::millis();
    _phase_start_angle_rad = _axis[_homing_axis].feedback.position_rad;

    // the stall detector is armed fresh on every phase, so a phase that begins already
    // stationary does not immediately read as an endpoint
    _stall_ref_angle_rad = _phase_start_angle_rad;
    _stall_ref_ms = _phase_entered_ms;
    _stall_last_fb_cnt = _axis[_homing_axis].feedback.frame_cnt;

    // A30.  AND RE-ARMING THE DWELL WAS NOT ENOUGH.  On 2026-12-18 the roll axis entered
    // SEEK_CCW resting on the CW stop, stayed within 0.05 deg of it for exactly the 1000 ms
    // dwell while the drive unwound, and the dwell - armed fresh, elapsed honestly - called
    // the stop it had not left the opposite endpoint.  A phase now has to show travel
    // before its dwell counts for anything.
    _homing_travel_seen = false;

    // GIMBAL-005a stage 5.  A new phase is a new question: the leash re-seats on the
    // measurement so the command never starts a phase already leading the axis, and the
    // torque evidence is dropped so samples gathered while approaching one stop cannot
    // count towards confirming the next.
    homing_ramp_reset(_homing_axis);
    torque_confirm_reset_all();
}

bool AP_PNUGimbal_Backend::homing_phase_elapsed(uint32_t limit_ms) const
{
    return (AP_HAL::millis() - _phase_entered_ms) > limit_ms;
}

// Angle-only stall detection, per Appendix 1 item 4.  The axis counts as stopped when it
// has moved less than CAN_Dn_PNU_HDLT in CAN_Dn_PNU_HSTL milliseconds while motion was
// being commanded.  Any movement beyond the threshold re-arms the window.
//
// ONE FEEDBACK FRAME IS ONE OBSERVATION.  This is called from the driver tick, which runs
// faster than the motors report - and how much faster nobody knows, because the manual never
// says what triggers a feedback frame at all (GIMBAL-001).  Re-reading a sample that has
// already been judged looks exactly like "the angle has not changed", so counting ticks
// rather than frames biases the detector toward declaring a stall that has not happened.
// During a sweep a false stall is a false ENDPOINT, and a false endpoint lands in Theta_CW
// or Theta_CCW and from there in the zero the whole mount is measured against.
bool AP_PNUGimbal_Backend::homing_stalled(void)
{
    const AxisState &state = _axis[_homing_axis];

    if (state.feedback.frame_cnt == _stall_last_fb_cnt) {
        // No new evidence this tick.  That is not a finding of "not stalled" - the dwell
        // keeps running and the question simply waits for the next frame.
        return false;
    }
    _stall_last_fb_cnt = state.feedback.frame_cnt;

    const float angle_rad = state.feedback.position_rad;
    const uint32_t now_ms = AP_HAL::millis();

    if (fabsf(angle_rad - _stall_ref_angle_rad) > _homing_stall_delta_rad) {
        // still moving - restart the dwell from here
        _stall_ref_angle_rad = angle_rad;
        _stall_ref_ms = now_ms;
        return false;
    }

    return (now_ms - _stall_ref_ms) >= _homing_stall_ms;
}

// GIMBAL-005a stage 5.  THE ENDPOINT TEST, which is two tests in Pos-Vel and one in MIT.
//
// The angle-only stall detector is Appendix 1 item 4 and it always runs: it is what catches
// an endpoint the torque never reaches, and in MIT it is the whole test, unchanged.
//
// In Pos-Vel it is joined by a torque test, and the conjunction matters - HTRQ confirmed on
// five distinct samples AND the axis not moving. Torque alone is not an endpoint: a leashed
// ramp accelerating a heavy payload, or dragging it up against gravity, loads up without
// having hit anything. Requiring the axis to have stopped as well is what separates "this
// is hard work" from "this has stopped going anywhere", and only the second is a stop.
//
// WHY NOT WAIT FOR THE STALL DWELL IN POS-VEL.  It would work - the stall detector would
// find the same endpoint a second later - but that second is a second of continued contact
// at a load the drive is still applying, which is exactly what PNU asked this to stop doing.
// The torque path gets there in about five feedback frames instead.
// A30.  Watch for the axis setting off, and arm the dwell at the moment it does.
//
// SIGNED, not absolute.  An axis that creeps the WRONG way - which is what a drive
// unwinding against the stop it is leaning on does - must not satisfy a test about having
// approached the opposite stop.  Measured from _phase_start_angle_rad, so it asks about
// this phase only; the previous phase's travel proves nothing about this one's.
void AP_PNUGimbal_Backend::homing_update_travel(uint8_t axis, bool positive)
{
    if (_homing_travel_seen || (axis >= AP_PNUGIMBAL_NUM_AXES)) {
        return;
    }
    if (!_axis[axis].feedback.valid) {
        return;                     // no evidence either way; freshness is judged elsewhere
    }

    const float dir = positive ? 1.0f : -1.0f;
    const float travelled_rad = (_axis[axis].feedback.position_rad -
                                 _phase_start_angle_rad) * dir;
    if (travelled_rad < AP_PNUGIMBAL_HOMING_TRAVEL_THRESH(_homing_reconfirm_tol_rad)) {
        return;
    }

    _homing_travel_seen = true;

    // THE DWELL STARTS HERE, not at the phase boundary.  Time the axis spent stationary
    // before it set off is not evidence about a stop it had not yet reached, and letting it
    // count would hand back most of what the gate above just took away.
    //
    // In practice the dwell has already been restarted by homing_stalled() itself - any
    // motion past HDLT does that, and the threshold here is five times HDLT - so this is
    // belt and braces rather than the load-bearing line.  It is written out because the
    // property is required, not incidental.
    _stall_ref_angle_rad = _axis[axis].feedback.position_rad;
    _stall_ref_ms = AP_HAL::millis();
}

// A30.  How long an axis may take to set off before it is called blocked.  See the
// constant comment in the header for why each term is there.
uint32_t AP_PNUGimbal_Backend::homing_start_timeout_ms(void) const
{
    uint32_t lead_ms = 0;
    if (is_positive(_homing_vel_rads)) {
        lead_ms = (uint32_t)((radians(AP_PNUGIMBAL_HOMING_LEAD_DEG) / _homing_vel_rads) *
                             1000.0f);
    }
    return lead_ms + (2U * _homing_stall_ms) + AP_PNUGIMBAL_HOMING_SLACK_MS;
}

// A30.  Appendix 1 item 5's bounds, as a question rather than as an abort.  Extracted from
// VALIDATE unchanged - same asymmetry, same reasoning - so that the second endpoint can be
// judged against the first the moment it is proposed.
bool AP_PNUGimbal_Backend::homing_travel_plausible(uint8_t axis, float separation_rad,
                                                   float &min_rad, float &max_rad) const
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return false;
    }
    min_rad = 2.0f * (_mech_limit_rad[axis] - _operating_margin_rad);
    max_rad = homing_nominal_travel_rad(axis) + _homing_range_tol_rad;
    return (separation_rad >= min_rad) && (separation_rad <= max_rad);
}

bool AP_PNUGimbal_Backend::homing_endpoint_reached(uint8_t axis, bool positive)
{
    const bool stalled = homing_stalled();

    if (!homing_posvel()) {
        return stalled;             // MIT: angle only, exactly as before
    }

    // A30.  AFTER homing_stalled(), which owns the dwell reference and must see every
    // frame, and BEFORE either path is allowed to mean anything.
    const bool travel_was_seen = _homing_travel_seen;
    homing_update_travel(axis, positive);

    // A31.  THE GATE COVERS BOTH PATHS, and in A30 it did not.
    //
    // A30 gated the dwell and left the torque path open, on the reasoning that torque was
    // independent evidence.  IT IS NOT, IMMEDIATELY AFTER A REVERSAL.  On 2026-12-18 pitch
    // entered SEEK_CCW still pressed against the CW stop at 0.2076 Nm, and five FRESH
    // samples of that residual contact - the counters ARE reset at the phase change, so
    // these were new readings, not inherited ones - confirmed HTRQ about 50 ms later at the
    // drives' roughly 100 Hz answer rate.  The axis had not moved, so the stationary test
    // below passed too, and the CW stop was accepted as the CCW endpoint.
    //
    // Torque at the stop you are leaving is evidence about the stop you are LEAVING.  What
    // makes a reading evidence about the NEXT stop is that the axis went there first.
    //
    // MIT is untouched above: there the frame itself bounds the push, the axis is not
    // leashed off a loaded stop, and the rule it was flown with still holds.
    //
    // THIS IS NOT A TORQUE PROTECTION.  RTRQ supervision, the backoff contact-release check
    // and the 4500 ms start window are all untouched and all still run while this gate is
    // shut - which is what bounds the push if the axis never sets off at all.
    if (!_homing_travel_seen) {
        return false;
    }
    if (!travel_was_seen) {
        // The gate has just opened THIS TICK.  Drop the torque evidence with it: every
        // sample in the counter was taken while the axis leaned on the stop it has only
        // now left, and letting those count would hand back exactly what the gate took.
        // The dwell reference is re-armed by homing_update_travel() for the same reason.
        torque_confirm_reset(axis);
        return false;
    }

    if (stalled) {
        // A30.  SAY SO.  The dwell path used to accept an endpoint in complete silence -
        // the torque path below has always announced itself - so a log showed a phase
        // change with nothing to say which of the two had caused it, and the 2026-12-18
        // false endpoint left no trace at all beyond the fault it eventually caused.
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                      "PNUGimbal: %s endpoint at %.2f deg, %.2f travelled, %.3f Nm",
                      axis_name(axis), (double)degrees(_axis[axis].feedback.position_rad),
                      (double)degrees(fabsf(_axis[axis].feedback.position_rad -
                                            _phase_start_angle_rad)),
                      (double)fabsf(_axis[axis].feedback.torque_nm));
        return true;
    }

    if (!torque_confirmed(axis, _homing_torque_nm)) {
        return false;
    }

    // Torque is confirmed; now ask whether the axis is actually stationary.  This reuses
    // the stall detector's own reference rather than a second opinion about what "not
    // moving" means, so the two tests cannot disagree about the same axis.
    const float moved_rad = fabsf(_axis[axis].feedback.position_rad - _stall_ref_angle_rad);
    if (moved_rad > _homing_stall_delta_rad) {
        return false;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: %s endpoint at %.3f Nm, %.2f deg",
                  axis_name(axis), (double)fabsf(_axis[axis].feedback.torque_nm),
                  (double)degrees(_axis[axis].feedback.position_rad));

    // RELEASE THE LEASH IMMEDIATELY.  The endpoint is found; there is no reason to keep
    // asking for the degree beyond it.  Re-seating the command on the measurement drops the
    // position error, and with it the drive's reason to keep pushing, on this tick rather
    // than after the phase change.
    homing_ramp_reset(axis);
    homing_command_posvel(axis, _axis[axis].feedback.position_rad, _homing_vel_rads);
    return true;
}

// Velocity-style MIT: kp = 0 so position is ignored, kd carries the damping, and the stall
// torque is kd * v.  See the file header.
void AP_PNUGimbal_Backend::homing_command_velocity(uint8_t axis, float velocity_rads)
{
    AP_PNUGimbal_Target target;
    target.position_rad = 0.0f;
    target.velocity_rads = velocity_rads;
    target.kp = 0.0f;
    target.kd = _homing_kd;
    target.torque_nm = 0.0f;

    // written straight to the commanded value: homing bypasses the mechanical clamp in
    // set_target() and the slew limiter in advance_commanded(), deliberately
    _axis[axis].commanded = target;
    _axis[axis].target_valid = true;
}

// Position-style MIT.  Section 4.3 warns explicitly against kd = 0 for position control, so
// the damping term is always carried.
void AP_PNUGimbal_Backend::homing_command_position(uint8_t axis, float position_rad, float kp)
{
    AP_PNUGimbal_Target target;
    target.position_rad = position_rad;
    target.velocity_rads = 0.0f;
    target.kp = kp;
    target.kd = _homing_kd;
    target.torque_nm = 0.0f;

    _axis[axis].commanded = target;
    _axis[axis].target_valid = true;
}

// ---- GIMBAL-005a stage 5: Pos-Vel homing ---------------------------------------------
//
// WHAT CHANGES AND WHAT DOES NOT.  The phase machine below is untouched: the same six
// sweep phases, the same backoff, the same independent reconfirm, the same HTOL travel
// validation and the same midpoint latch.  Two things are different, and only two.
//
// 1. THE COMMAND.  MIT's velocity seek becomes a LEASHED POSITION RAMP.  See
//    AP_PNUGIMBAL_HOMING_LEAD_DEG for why the leash is the whole safety argument: it is
//    what gives the blocked case a bounded torque now that kp = 0 is no longer available.
//
// 2. THE ENDPOINT TEST.  Angle-only stall detection stays - it is Appendix 1 item 4 and
//    it is what catches an endpoint the torque never reaches - but in Pos-Vel it is joined
//    by a torque test, because a leashed ramp against a stop stops moving AND loads up, and
//    waiting out the full HSTL second of contact to say so is exactly what PNU asked not to
//    do.  Either test alone ends the approach; the torque one usually gets there first.
//
// APPENDIX 1 ITEM 4 IS NOT BEING OVERRULED.  It says the overcurrent, undervoltage and
// overload STATUS CODES are emergency stop conditions rather than endpoint criteria, and
// that is still honoured exactly as before - any fault status aborts.  A reported torque
// MAGNITUDE under a bounded command is a different measurement from a drive-raised fault
// flag, and it is the one MIT mode made unnecessary by bounding the push instead.
void AP_PNUGimbal_Backend::homing_command_posvel(uint8_t axis, float position_rad,
                                                 float speed_rads)
{
    AP_PNUGimbal_Target target;
    target.position_rad = position_rad;
    target.velocity_rads = speed_rads;      // Pos-Vel reads this as the SPEED LIMIT
    target.kp = 0.0f;
    target.kd = 0.0f;
    target.torque_nm = 0.0f;

    // Straight to commanded, bypassing the mechanical clamp in set_target() and the slew
    // limiter in advance_commanded(), exactly as the MIT homing commands do and for the
    // same reason: before the zero is found the clamp is relative to wherever the mount
    // powered up and would prevent ever reaching an endpoint.
    _axis[axis].commanded = target;
    _axis[axis].target_valid = true;
}

void AP_PNUGimbal_Backend::homing_ramp_reset(uint8_t axis)
{
    _homing_ramp_rad = _axis[axis].feedback.position_rad;
    _homing_ramp_fb_cnt = _axis[axis].feedback.frame_cnt;
    _homing_ramp_valid = _axis[axis].feedback.valid;
}

// THE LEASH.  The commanded angle is pulled along by the measurement and may never get
// more than AP_PNUGIMBAL_HOMING_LEAD_DEG ahead of it.  Two properties follow, and both
// matter:
//
//   - BLOCKED, THE COMMAND STOPS.  The axis stops moving, so the measurement stops, so the
//     clamp below pins the command one lead ahead and it stays there.  Position error
//     settles at the lead and the torque settles with it, instead of ramping until
//     something inside the drive saturates.
//   - IT ADVANCES ON EVIDENCE, NOT ON TIME.  A tick that re-reads the same feedback frame
//     advances nothing.  Were it time-based, a feedback outage would let the command walk
//     away from an axis nobody could see - which is the failure the whole freshness
//     apparatus exists to prevent.
void AP_PNUGimbal_Backend::homing_ramp(uint8_t axis, bool positive)
{
    const AxisState &state = _axis[axis];
    const float lead_rad = radians(AP_PNUGIMBAL_HOMING_LEAD_DEG);
    const float dir = positive ? 1.0f : -1.0f;

    if (!_homing_ramp_valid) {
        homing_ramp_reset(axis);
    }

    if (state.feedback.valid && (state.feedback.frame_cnt != _homing_ramp_fb_cnt)) {
        _homing_ramp_fb_cnt = state.feedback.frame_cnt;

        // Advance by a FULL LEASH WIDTH - a fixed AP_PNUGIMBAL_HOMING_LEAD_DEG, with no
        // HVEL term in it - and let the clamp below decide whether the axis has earned it.
        // The clamp follows immediately, so on every frame the axis is not overrunning the
        // command is re-pinned to exactly measured + one lead.  It neither accumulates nor
        // decays, which is why GIMB.Cmd - GIMB.Pos reads 1.0 deg on every axis at every
        // HVEL (A36.7).
        //
        // HVEL IS NOT THIS INCREMENT.  It is transmitted as the DRIVE's speed limit by
        // homing_command_posvel() below and shapes no part of the commanded trajectory.
        // The achieved rate is therefore min(drive's own response to that error, HVEL), so
        // HVEL governs only while it is the smaller of the two.  OBSERVED on hardware:
        // yaw stops speeding up at about 3 deg/s however high HVEL goes, while roll and
        // pitch track HVEL to 5.  What inside the drive produces that ceiling is NOT
        // verified - the internal control law is undocumented (A36.7).
        _homing_ramp_rad += dir * lead_rad;

        const float measured_rad = state.feedback.position_rad;
        const float ahead_rad = (_homing_ramp_rad - measured_rad) * dir;
        if (ahead_rad > lead_rad) {
            _homing_ramp_rad = measured_rad + (dir * lead_rad);
        } else if (ahead_rad < 0.0f) {
            // the axis has overrun the command - gravity, momentum or a release.  Do not
            // drag the command backwards into a fight with the payload; re-seat it on the
            // measurement and carry on from there.
            _homing_ramp_rad = measured_rad;
        }
    }

    homing_command_posvel(axis, _homing_ramp_rad, _homing_vel_rads);
}

// Seek one direction, in whichever mode is configured.  MIT keeps its velocity-style
// impedance command; Pos-Vel gets the leashed ramp.
void AP_PNUGimbal_Backend::homing_seek(uint8_t axis, bool positive)
{
    if (homing_posvel()) {
        homing_ramp(axis, positive);
        return;
    }
    homing_command_velocity(axis, positive ? _homing_vel_rads : -_homing_vel_rads);
}

// Hold a position, in whichever mode is configured.  In Pos-Vel the drive's own speed limit
// does the work the MIT gains used to, so HVEL is carried as the limit: a hold with no
// error does not move, and a hold that IS a move - GOTO_MID - is speed-limited rather than
// stiffness-limited.
void AP_PNUGimbal_Backend::homing_hold(uint8_t axis, float position_rad)
{
    if (homing_posvel()) {
        homing_command_posvel(axis, position_rad, _homing_vel_rads);
        return;
    }
    homing_command_position(axis, position_rad, _homing_kp);
}

void AP_PNUGimbal_Backend::homing_hold_idle_axes(void)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        if (axis == _homing_axis) {
            continue;
        }
        homing_hold(axis, _hold_angle_rad[axis]);
    }
}

// ---- GIMBAL-005a stage 5: five-distinct-sample torque confirmation --------------------
//
// ONE FEEDBACK FRAME IS ONE SAMPLE, the same rule homing_stalled() runs on and for the same
// reason: the driver tick is faster than the drives answer, so counting ticks would let one
// frame confirm a threshold five times over. The counter advances only when frame_cnt moves.
//
// CONSECUTIVE, NOT CUMULATIVE.  Anything that is not a qualifying sample - under threshold,
// stale, invalid, non-finite - puts the count back to zero.  A torque that crosses and
// recrosses the line never accumulates its way to a confirmation.
void AP_PNUGimbal_Backend::torque_confirm_reset(uint8_t axis)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return;
    }
    _torque_cnt[axis] = 0;
    _torque_fb_seen[axis] = false;
}

void AP_PNUGimbal_Backend::torque_confirm_reset_all(void)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        torque_confirm_reset(axis);
    }
}

bool AP_PNUGimbal_Backend::torque_confirmed(uint8_t axis, float threshold_nm)
{
    if (axis >= AP_PNUGIMBAL_NUM_AXES) {
        return false;
    }
    const AxisState &state = _axis[axis];

    // A threshold of zero disables the check outright - that is what RTRQ 0 means, and a
    // disabled check must not sit at four samples waiting for someone to re-enable it.
    if (!isfinite(threshold_nm) || !is_positive(threshold_nm)) {
        torque_confirm_reset(axis);
        return false;
    }

    const uint32_t age_ms = AP_HAL::millis() - state.feedback.last_update_ms;
    if (!fb_fresh_enough(state.feedback.valid, status_is_enabled(state.feedback.status),
                         age_ms, AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS)) {
        // NOT EVIDENCE OF ANYTHING.  An axis nobody can see is not an axis under threshold,
        // so the count resets rather than holding: confirmation must not bridge a gap.
        torque_confirm_reset(axis);
        return false;
    }

    if (_torque_fb_seen[axis] && (state.feedback.frame_cnt == _torque_fb_cnt[axis])) {
        // same frame, later tick.  No new evidence, and no finding either way: the count
        // neither advances nor resets, it simply waits.
        return _torque_cnt[axis] >= AP_PNUGIMBAL_TORQUE_CONFIRM_SAMPLES;
    }
    _torque_fb_cnt[axis] = state.feedback.frame_cnt;
    _torque_fb_seen[axis] = true;

    const float torque_nm = state.feedback.torque_nm;
    if (!isfinite(torque_nm) || (fabsf(torque_nm) < threshold_nm)) {
        _torque_cnt[axis] = 0;
        return false;
    }

    if (_torque_cnt[axis] < AP_PNUGIMBAL_TORQUE_CONFIRM_SAMPLES) {
        _torque_cnt[axis]++;
    }
    return _torque_cnt[axis] >= AP_PNUGIMBAL_TORQUE_CONFIRM_SAMPLES;
}

void AP_PNUGimbal_Backend::homing_abort(const char *reason)
{
    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "PNUGimbal: homing %s axis %s: %s",
                  axis_name(_homing_axis), homing_phase_str(_homing_phase), reason);
    set_state(State::FAULT, "homing failed");
}

void AP_PNUGimbal_Backend::run_homing(void)
{
    const uint8_t axis = _homing_axis;

    // Appendix 1 item 6: abort if the feedback status is anything but 1.  Checked before
    // anything else, every tick, because a fault during a sweep means the payload is
    // already pushing on something it should not be.
    for (uint8_t i = 0; i < AP_PNUGIMBAL_NUM_AXES; i++) {
        if (!_axis[i].feedback.valid) {
            homing_abort("feedback lost");
            return;
        }
        if (!status_is_enabled(_axis[i].feedback.status)) {
            homing_abort("status not enabled");
            return;
        }
    }

    homing_hold_idle_axes();

    const float angle_rad = _axis[axis].feedback.position_rad;
    const float travel_rad = homing_nominal_travel_rad(axis);
    const float backoff_rad = travel_rad * AP_PNUGIMBAL_HOMING_BACKOFF_FRAC;

    switch (_homing_phase) {

    case HomingPhase::SEEK_CW:
    case HomingPhase::RESEEK_CW:
        homing_seek(axis, true);
        if (homing_endpoint_reached(axis, true)) {
            if (_homing_phase == HomingPhase::SEEK_CW) {
                _theta_first_rad = angle_rad;
                homing_set_phase(HomingPhase::BACKOFF_CW);
            } else {
                // reconfirm: the two approaches to the same stop must agree, or what was
                // hit the first time was a transient obstruction rather than the endpoint
                if (fabsf(angle_rad - _theta_first_rad) > _homing_reconfirm_tol_rad) {
                    // the two approaches disagree, so the first "stop" was probably a
                    // transient obstruction rather than the endpoint.  Print both readings:
                    // without them PNU_HRTOL cannot be tuned, and telling an operator only
                    // that something failed is the silence PNU-ISSUE(D6) set out to remove.
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                                  "PNUGimbal: %s CW %.2f then %.2f deg", axis_name(axis),
                                  (double)degrees(_theta_first_rad),
                                  (double)degrees(angle_rad));
                    homing_abort("CW endpoint did not reconfirm");
                    return;
                }
                _theta_cw_rad = angle_rad;
                homing_set_phase(HomingPhase::SEEK_CCW);
            }
            return;
        }
        // A30.  BLOCKED BEFORE IT STARTED.  An axis that has not covered the travel
        // threshold in the commanded direction by now is not approaching anything: it is
        // jammed, resting on the stop it was told to seek, or its contact never released.
        // Said in a few seconds rather than after the whole sweep timeout, because the
        // whole time it is pushing - see homing_start_timeout_ms().
        if (homing_posvel() && !_homing_travel_seen &&
            homing_phase_elapsed(homing_start_timeout_ms())) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: %s did not set off CW from %.2f deg in %u ms",
                          axis_name(axis), (double)degrees(_phase_start_angle_rad),
                          (unsigned)homing_start_timeout_ms());
            homing_abort("axis did not set off CW");
            return;
        }
        if (homing_phase_elapsed(homing_sweep_timeout_ms(axis))) {
            homing_abort("no CW endpoint found");
        }
        return;

    case HomingPhase::SEEK_CCW:
    case HomingPhase::RESEEK_CCW:
        homing_seek(axis, false);
        if (homing_endpoint_reached(axis, false)) {
            // A30.  THE CANDIDATE IS JUDGED AGAINST THE ENDPOINT WE ALREADY HAVE, here,
            // before it is stored and before anything backs off it - and whether it came
            // from the dwell or from torque, because an implausible position is implausible
            // either way.  Appendix 1 item 5 asked this question too, but only after both
            // endpoints had been found AND reconfirmed: on 2026-12-18 that was four phases
            // and two and a half seconds of pushing into a stop too late.
            const float separation_rad = fabsf(angle_rad - _theta_cw_rad);
            float min_rad = 0.0f;
            float max_rad = 0.0f;
            if (!homing_travel_plausible(axis, separation_rad, min_rad, max_rad)) {
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                              "PNUGimbal: %s CCW at %.2f is %.1f from CW, need %.1f-%.1f",
                              axis_name(axis), (double)degrees(angle_rad),
                              (double)degrees(separation_rad),
                              (double)degrees(min_rad), (double)degrees(max_rad));
                homing_abort((separation_rad < min_rad)
                             ? "CCW endpoint too close to CW, obstructed?"
                             : "CCW endpoint too far from CW, check PNU_PMAX");
                return;
            }
            if (_homing_phase == HomingPhase::SEEK_CCW) {
                _theta_first_rad = angle_rad;
                homing_set_phase(HomingPhase::BACKOFF_CCW);
            } else {
                if (fabsf(angle_rad - _theta_first_rad) > _homing_reconfirm_tol_rad) {
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                                  "PNUGimbal: %s CCW %.2f then %.2f deg", axis_name(axis),
                                  (double)degrees(_theta_first_rad),
                                  (double)degrees(angle_rad));
                    homing_abort("CCW endpoint did not reconfirm");
                    return;
                }
                _theta_ccw_rad = angle_rad;
                homing_set_phase(HomingPhase::VALIDATE);
            }
            return;
        }
        if (homing_posvel() && !_homing_travel_seen &&
            homing_phase_elapsed(homing_start_timeout_ms())) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: %s did not set off CCW from %.2f deg in %u ms",
                          axis_name(axis), (double)degrees(_phase_start_angle_rad),
                          (unsigned)homing_start_timeout_ms());
            homing_abort("axis did not set off CCW");
            return;
        }
        if (homing_phase_elapsed(homing_sweep_timeout_ms(axis))) {
            homing_abort("no CCW endpoint found");
        }
        return;

    case HomingPhase::BACKOFF_CW:
    case HomingPhase::BACKOFF_CCW: {
        const bool from_cw = (_homing_phase == HomingPhase::BACKOFF_CW);
        homing_seek(axis, !from_cw);

        // GIMBAL-005a stage 5.  CONTACT RELEASE IS VERIFIED, NOT ASSUMED.  Backing off is
        // what releases the stop, so this is where the release is checked: if the axis is
        // still loaded past HTRQ once the drive has had AP_PNUGIMBAL_RELEASE_MS to let go,
        // the contact did not release and continuing would drive the next approach into a
        // payload that is already pressing on something.
        if (homing_posvel() && homing_phase_elapsed(AP_PNUGIMBAL_RELEASE_MS) &&
            torque_confirmed(axis, _homing_torque_nm)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: %s still %.3f Nm after backoff", axis_name(axis),
                          (double)fabsf(_axis[axis].feedback.torque_nm));
            homing_abort("contact did not release");
            return;
        }
        if (fabsf(angle_rad - _phase_start_angle_rad) >= backoff_rad) {
            homing_set_phase(from_cw ? HomingPhase::RESEEK_CW : HomingPhase::RESEEK_CCW);
            return;
        }
        // A30.  A BACKOFF IS A REVERSAL OFF A LOADED STOP, the same event the start bound
        // exists for, so it gets the same bound.  Leaving it to the sweep timeout would
        // mean a minute of a jammed axis being told to move - the backoff is 1.2 deg on a
        // roll axis and the timeout is sized for the 60 deg sweep.
        homing_update_travel(axis, !from_cw);
        if (homing_posvel() && !_homing_travel_seen &&
            homing_phase_elapsed(homing_start_timeout_ms())) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: %s did not release %s stop at %.2f deg in %u ms",
                          axis_name(axis), from_cw ? "CW" : "CCW",
                          (double)degrees(_phase_start_angle_rad),
                          (unsigned)homing_start_timeout_ms());
            homing_abort("backoff did not set off");
            return;
        }
        if (homing_phase_elapsed(homing_sweep_timeout_ms(axis))) {
            homing_abort("backoff did not move");
        }
        return;
    }

    case HomingPhase::VALIDATE: {
        // Appendix 1 item 5: validate the travel between the endpoints.  This is the only
        // runtime check in the whole design that can catch a CAN_Dn_PNU_PMAX mismatch -
        // the failure the protocol note warns about, which does not fail but silently
        // rescales every command and every reading.  A factor-of-two travel reading is its
        // signature, and nothing else in the system would ever notice.
        // The bounds are ASYMMETRIC, and deliberately so - decided 2026-10-19.
        //
        // LOWER: the mount must be able to reach its own operating range, which is twice
        // (mechanical limit - PNU_MARG) - 50 degrees on a 60 degree axis with the defaults.
        // Anything less and something is obstructing the payload, typically the landing
        // skid struts, so it aborts.  Note that a measurement between the operating range
        // and the mechanical range is ACCEPTED and the operating limits stay at their
        // nominal MNT1_* values: stop compliance under a heavy payload eats into the
        // measurement, and deriving tighter limits from it every boot would make the
        // mount's reach vary with how hard it happened to press on its stops.
        //
        // UPPER: nothing should read MORE than the mechanical travel.  Stop compliance only
        // ever makes the measurement smaller, so an over-reading means the endpoint was not
        // an endpoint - or, at about twice nominal, that PNU_PMAX does not match the range
        // configured in the motor.  That is the failure the protocol note warns about, the
        // one that does not fail but silently rescales every command and every reading, and
        // this is the only runtime check in the design that can catch it.
        // A30: the bounds now live in homing_travel_plausible(), because the CCW endpoint
        // is judged against them the moment it is proposed as well as here.  Unchanged
        // numbers, unchanged asymmetry - one copy instead of two.
        const float measured_rad = fabsf(_theta_cw_rad - _theta_ccw_rad);
        float min_rad = 0.0f;
        float max_rad = 0.0f;
        if (!homing_travel_plausible(axis, measured_rad, min_rad, max_rad)) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                          "PNUGimbal: %s travel %.1f deg, need %.1f-%.1f",
                          axis_name(axis), (double)degrees(measured_rad),
                          (double)degrees(min_rad), (double)degrees(max_rad));
            homing_abort((measured_rad < min_rad) ? "travel too small, obstructed?"
                                                  : "travel too large, check PNU_PMAX");
            return;
        }
        _theta_mid_rad = (_theta_cw_rad + _theta_ccw_rad) * 0.5f;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: %s travel %.1f deg, mid %.1f",
                      axis_name(axis), (double)degrees(measured_rad),
                      (double)degrees(_theta_mid_rad));
        homing_set_phase(HomingPhase::GOTO_MID);
        return;
    }

    case HomingPhase::GOTO_MID:
        homing_hold(axis, _theta_mid_rad);
        if (fabsf(angle_rad - _theta_mid_rad) <= _homing_reconfirm_tol_rad) {
            homing_set_phase(HomingPhase::SETTLE);
            return;
        }
        if (homing_phase_elapsed(homing_sweep_timeout_ms(axis))) {
            homing_abort("could not reach midpoint");
        }
        return;

    case HomingPhase::SETTLE:
        // Appendix 1 item 5: confirm the midpoint has been reached AND motion has stopped,
        // before zeroing.  Zeroing while still moving would put the new origin wherever the
        // axis happened to be at that instant.
        homing_hold(axis, _theta_mid_rad);
        if (homing_stalled()) {
            homing_set_phase(HomingPhase::ZERO);
            return;
        }
        if (homing_phase_elapsed(homing_sweep_timeout_ms(axis))) {
            homing_abort("did not settle at midpoint");
        }
        return;

    case HomingPhase::ZERO:
        // hold position while the zero-set goes out, so the origin is taken where we
        // settled rather than wherever the axis drifts to
        homing_hold(axis, _theta_mid_rad);
        queue_zero(axis);
        homing_set_phase(HomingPhase::VERIFY);
        return;

    case HomingPhase::VERIFY:
        // Appendix 1 item 5: verify the zero position has been updated.  Feedback should
        // now read about zero for this axis.  Zero-setting persistence and acknowledgement
        // are both unspecified by the manual, so this read-back is the only confirmation
        // available that the drive accepted the command at all.
        if (any_pending()) {
            // The zero has NOT gone out yet, so keep holding the midpoint in the OLD
            // frame.  Commanding 0 here would mean the old origin, which can be tens of
            // degrees away - the payload would lurch across its travel on the way to a
            // position that is about to stop existing.
            homing_hold(axis, _theta_mid_rad);
            return;
        }
        // the zero has been sent, so 0 is now where the axis is standing and this is a
        // hold rather than a move
        homing_hold(axis, 0.0f);
        if (fabsf(angle_rad) <= _homing_reconfirm_tol_rad) {
            // GIMBAL-012.  LATCH THE OPERATING LIMIT FROM WHAT THIS AXIS MEASURED, here
            // and not at the end of all three, because _theta_cw_rad and _theta_ccw_rad
            // are reused by the next axis and would be gone.
            //
            // A failure here is NOT a homing failure.  The endpoints were found and
            // reconfirmed and the zero was accepted; what has failed is that MARG leaves
            // no operating range inside them.  Homing stands, and run_limit_missing()
            // then refuses to transmit in RUN rather than quietly using the nominal
            // limit, which is the whole point.
            const char *limit_reason = "";
            if (latch_run_limit(axis, _theta_cw_rad, _theta_ccw_rad, limit_reason)) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNUGimbal: %s homed, run limit +-%.2f",
                              axis_name(axis),
                              (double)degrees(_run_limit_rad[axis]));
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,
                              "PNUGimbal: %s homed but no run limit: %s",
                              axis_name(axis), limit_reason);
            }
            _hold_angle_rad[axis] = 0.0f;

            if ((uint32_t(axis) + 1U) < AP_PNUGIMBAL_NUM_AXES) {
                // next axis, in the order roll, pitch, yaw
                _homing_axis = axis + 1;
                homing_set_phase(HomingPhase::SEEK_CW);
                return;
            }

            _homed_this_boot = true;
            set_state(State::ALIGN, "homing complete");
            return;
        }
        if (homing_phase_elapsed(AP_PNUGIMBAL_HOMING_SLACK_MS)) {
            homing_abort("zero not accepted");
        }
        return;
    }
}

#endif  // AP_PNUGIMBAL_ENABLED
