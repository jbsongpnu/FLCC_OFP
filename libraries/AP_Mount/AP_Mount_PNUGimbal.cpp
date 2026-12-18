#include "AP_Mount_config.h"

#if HAL_MOUNT_PNUGIMBAL_ENABLED

#include "AP_Mount_PNUGimbal.h"

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

#include <AP_PNU_CAN/AP_PNU_CAN.h>
#include <RC_Channel/RC_Channel.h>

extern const AP_HAL::HAL& hal;

void AP_Mount_PNUGimbal::init()
{
    AP_Mount_Backend::init();
}

void AP_Mount_PNUGimbal::update()
{
    AP_Mount_Backend::update();

    update_mnt_target();

    // GIMBAL-012.  Before the neutral substitution below, because an axis with no channel
    // is not a neutral request and must not be turned into one.
    apply_absent_rc_defaults();

    // GIMBAL-005a stage 5.  THE STOCK NEUTRAL ANGLES DO NOT REACH THIS MOUNT.
    //
    // MNT1_NEUTRAL_X/Y/Z are an ANGLE TARGET in stock AP_Mount - the position the mount
    // goes to in NEUTRAL mode, and on RC failsafe if MNT1_OPTIONS asks for it.  PNU's trim
    // is a different thing entirely: an offset added to whatever is being pointed at, in
    // every mode.  Letting one parameter be read as both would mean a trim that was
    // absolute in one mode and relative in every other, and double-counted in NEUTRAL,
    // where the stock angle would arrive as a target and the trim would be added to it.
    //
    // So neutral for THIS mount is its own homed midpoint - zero in the mount frame, which
    // is the middle of the measured mechanical travel - and CAN_Dn_PNU_TRRL/TRPT/TRYW
    // offset it downstream in set_target() like any other target.  The stock parameters
    // are left alone, still readable, still meaning what they mean for every other
    // backend; they are simply not consulted here.
    //
    // SUBSTITUTED HERE rather than in send_target_angles(), because the RC-failsafe path
    // has already relabelled its neutral angles as an ordinary ANGLE target by then and
    // the two would be indistinguishable.
    if (uses_stock_neutral()) {
        mnt_target.angle_rad.set(Vector3f{}, false);
        mnt_target.target_type = MountTargetType::ANGLE;
    }

    // have our base class call send_target_angles to command the gimbal
    send_target_to_gimbal();
}

// True when stock AP_Mount is about to point this mount with MNT1_NEUTRAL_X/Y/Z.  Two
// paths reach them: NEUTRAL mode itself, and the RC-failsafe option, which copies them
// into an ANGLE target before this runs - hence the second test, which asks the same
// question the base class asked rather than trying to recognise the answer.
bool AP_Mount_PNUGimbal::uses_stock_neutral() const
{
    if (mnt_target.target_type == MountTargetType::NEUTRAL) {
        return true;
    }
    if ((get_mode() == MAV_MOUNT_MODE_RC_TARGETING) &&
        option_set(Options::NEUTRAL_ON_RC_FS) && rc().in_rc_failsafe()) {
        return true;
    }
    return false;
}

// GIMBAL-012.  ZERO IS NOT "NO INPUT" IN STOCK RC TARGETING - IT IS MID-STICK.
//
// AP_Mount_Backend::get_rc_input() returns 0 for an axis with no RC_n_OPTION assigned, and
// update_mnt_target_from_rc_target() feeds that straight into
//
//     angle = (in + 1) * 0.5 * (max - min) + min
//
// which is the MIDPOINT OF THE CONFIGURED RANGE.  For a symmetric range that is zero and
// nobody notices.  For MNT1_PITCH_MIN/MAX of -90/+30 - the ArduPilot default - it is -30,
// and on 2026-12-18 this mount's pitch ramped there at SLEW and held against its stop
// until RTRQ faulted the vehicle.  Roll and yaw sat still through the same flight only
// because their ranges happened to be symmetric.
//
// So for THIS mount an unassigned axis means "point at nothing in particular", and the
// answer to that is zero: roll and pitch earth-frame, yaw body-frame.  That is the antenna
// pointing straight ahead and staying there while the aircraft moves under it.
//
// WHAT THIS IS NOT.  It is not NEUTRAL mode - that is a mechanical position with
// stabilisation switched off, and the whole point here is that roll and pitch stay
// stabilised by the existing AP_Mount path, untouched.  It is not a failsafe: an axis
// whose channel IS assigned and reading nothing is an RC failure, and the existing
// in_rc_failsafe() and MNT1_OPTIONS NEUTRAL_ON_RC_FS behaviour is left to handle it,
// unchanged.  And it is PER AXIS, so a mount with pitch on a knob and nothing on roll or
// yaw keeps its working pitch.
void AP_Mount_PNUGimbal::apply_absent_rc_defaults()
{
    if (get_mode() != MAV_MOUNT_MODE_RC_TARGETING) {
        return;                 // MAVLink, GPS, sysid and home targeting are untouched
    }
    if (mnt_target.target_type != MountTargetType::ANGLE) {
        // MNT1_RC_RATE > 0 makes RC targeting a RATE source, where an unassigned axis
        // already produces zero rate and holds position.  There is nothing to fix.
        return;
    }

    if (!rc_channel_assigned(_instance, 0)) {
        mnt_target.angle_rad.roll = 0.0f;
        mnt_target.angle_rad.roll_is_ef = true;     // earth frame: hold level
    }
    if (!rc_channel_assigned(_instance, 1)) {
        mnt_target.angle_rad.pitch = 0.0f;
        mnt_target.angle_rad.pitch_is_ef = true;    // earth frame: hold level
    }
    if (!rc_channel_assigned(_instance, 2)) {
        mnt_target.angle_rad.yaw = 0.0f;
        mnt_target.angle_rad.yaw_is_ef = false;     // body frame: straight ahead
    }
}

// Asks the same question get_rc_input() asks, and only that one: IS A CHANNEL ASSIGNED.
// Whether an assigned channel is currently reading anything is a different question with a
// different answer, and it belongs to the failsafe path.
bool AP_Mount_PNUGimbal::rc_channel_assigned(uint8_t instance, uint8_t axis)
{
    RC_Channel::AUX_FUNC fn;
    switch (axis) {
    case 0:
        fn = (instance == 0) ? RC_Channel::AUX_FUNC::MOUNT1_ROLL
                             : RC_Channel::AUX_FUNC::MOUNT2_ROLL;
        break;
    case 1:
        fn = (instance == 0) ? RC_Channel::AUX_FUNC::MOUNT1_PITCH
                             : RC_Channel::AUX_FUNC::MOUNT2_PITCH;
        break;
    case 2:
        fn = (instance == 0) ? RC_Channel::AUX_FUNC::MOUNT1_YAW
                             : RC_Channel::AUX_FUNC::MOUNT2_YAW;
        break;
    default:
        return false;
    }
    return rc().find_channel_for_option(fn) != nullptr;
}

// called by the base class once it has a target for us
void AP_Mount_PNUGimbal::send_target_angles(const MountAngleTarget& angle_rad)
{
    update_angle_outputs(angle_rad);

    AP_PNU_CAN *pnu_can = AP::pnu_can();
    AP_PNUGimbal_Backend *gimbal = (pnu_can != nullptr) ? pnu_can->get_gimbal() : nullptr;
    if (gimbal == nullptr) {
        // MNT1_TYPE selects this mount but no gimbal exists on the CAN bus - either
        // CAN_Dn_PROTOCOL does not select AP_PNU_CAN, or CAN_Dn_PNU_OPTS bit 1 is clear.
        // Say so once: a mount that is configured and silently does nothing is the
        // PNU-ISSUE(D6) problem again.
        if (!_reported_no_driver) {
            _reported_no_driver = true;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                          "PNUGimbal: no gimbal on CAN, check CAN_Dn_PNU_OPTS bit 1");
        }
        return;
    }

    // Writing a target does NOT move anything yet.  AP_PNUGimbal_CubeMars transmits only
    // when it has been enabled, and the lifecycle state machine that enables it is step
    // 1c.  So this is the full path, exercised and logged, with the motors silent - see
    // the class comment.
    AP_PNUGimbal_Target target;
    target.position_rad = _angle_bf_output_rad.x;
    target.velocity_rads = 0.0f;
    WITH_SEMAPHORE(pnu_can->get_semaphore());
    gimbal->set_target(AP_PNUGIMBAL_AXIS_ROLL, target);

    target.position_rad = _angle_bf_output_rad.y;
    gimbal->set_target(AP_PNUGIMBAL_AXIS_PITCH, target);

    target.position_rad = _angle_bf_output_rad.z;
    gimbal->set_target(AP_PNUGIMBAL_AXIS_YAW, target);
}

// Report what we would command.  AP_Mount_Backend::write_log() turns this into the MNT
// message's "actual" columns, so MNT.DRoll against MNT.Roll is the earth-frame target
// against the body-frame demand - and the difference between them IS the AHRS correction.
// That is what makes step 1b provable from a log with no motors connected.
//
// TODO(step 3f): report the MEASURED angles from gimbal->get_feedback() when they are
// valid, rather than the demand.  Unlike AP_Mount_Servo, which notes "No feedback from
// gimbal so simply report demanded servo angles", this mount has real encoder feedback,
// so GIMBAL_DEVICE_ATTITUDE_STATUS can carry truth rather than intent.
//
// This is the same gap step 3f has to close for SAR CAN 0x404, and for the same reason:
// the feedback is already decoded and timestamped per axis, and nothing consumes it.
// Was labelled step 1c, which shipped in 5.1.13 without touching this.
bool AP_Mount_PNUGimbal::get_attitude_quaternion(Quaternion& att_quat)
{
    att_quat.from_euler(constrain_float(_angle_bf_output_rad.x,
                                        radians(_params.roll_angle_min), radians(_params.roll_angle_max)),
                        constrain_float(_angle_bf_output_rad.y,
                                        radians(_params.pitch_angle_min), radians(_params.pitch_angle_max)),
                        constrain_float(_angle_bf_output_rad.z,
                                        radians(_params.yaw_angle_min), radians(_params.yaw_angle_max)));
    return true;
}

// Healthy means the gimbal exists and every axis is reporting fresh feedback.
//
// NOTE for step 1c: this must also return false outside the RUN state, so that
// AP_Mount::pre_arm_checks() blocks arming on a mount that has not homed.  With a relative
// encoder whose zero is assumed not to persist, an unhomed mount's angles are relative to
// wherever it powered up, and the mechanical clamp means nothing.
bool AP_Mount_PNUGimbal::healthy() const
{
    AP_PNU_CAN *pnu_can = AP::pnu_can();
    if (pnu_can == nullptr) {
        return false;
    }
    AP_PNUGimbal_Backend *gimbal = pnu_can->get_gimbal();
    if (gimbal == nullptr) {
        return false;
    }
    return gimbal->healthy();
}

// private methods

// Convert an earth-frame angle target into the body-frame angles the motors must hold.
//
// This is AP_Mount_Servo::update_angle_outputs() adapted: the maths is the same because
// the problem is the same - a mount with no attitude reference of its own, stabilised by
// the FC.  The CubeMars drives are the requires_stabilization == true case.
void AP_Mount_PNUGimbal::update_angle_outputs(const MountAngleTarget& angle_rad)
{
    const AP_AHRS &ahrs = AP::ahrs();

    // target yaw in body frame, with the operating limits applied
    const float yaw_bf_rad = constrain_float(angle_rad.get_bf_yaw(),
                                             radians(_params.yaw_angle_min),
                                             radians(_params.yaw_angle_max));

    // default output to the target earth-frame roll and pitch, body-frame yaw
    _angle_bf_output_rad.x = angle_rad.roll;
    _angle_bf_output_rad.y = angle_rad.pitch;
    _angle_bf_output_rad.z = yaw_bf_rad;

    // no stabilisation in retract or neutral - those are mechanical positions, not
    // attitudes to hold
    switch (mnt_target.target_type) {
    case MountTargetType::NEUTRAL:
    case MountTargetType::RETRACTED:
        return;
    case MountTargetType::ANGLE:
    case MountTargetType::RATE:
    case MountTargetType::LOCATION:
        break;
    }

    // lean angles from AHRS, rotated into the gimbal's yaw frame
    Vector2f ahrs_angle_rad = {ahrs.get_roll_rad(), ahrs.get_pitch_rad()};
    ahrs_angle_rad.rotate(-yaw_bf_rad);

    // subtract the vehicle's lean so the payload holds its earth-frame attitude.
    //
    // This is where the travel budget goes, and it is worth knowing: at the +-25 degree
    // operating limit, a vehicle leaning 25 degrees consumes the entire range, and a
    // multicopter in forward flight leans 15-25 degrees routinely.  The clamp below is
    // then correct behaviour, not a fault - see the README.
    if (angle_rad.roll_is_ef) {
        _angle_bf_output_rad.x -= ahrs_angle_rad.x;
    }
    if (angle_rad.pitch_is_ef) {
        _angle_bf_output_rad.y -= ahrs_angle_rad.y;
    }

    // lead filter, MNT1_LEAD_RLL / MNT1_LEAD_PTCH.  Compensates the lag between the
    // vehicle leaning and the mount reacting; zero by default.
    const Vector3f &gyro = ahrs.get_gyro();

    if (!is_zero(_params.roll_stb_lead) && fabsf(ahrs.get_pitch_rad()) < M_PI/3.0f) {
        const float roll_rate = gyro.x + (ahrs.sin_pitch() / ahrs.cos_pitch()) *
                                (gyro.y * ahrs.sin_roll() + gyro.z * ahrs.cos_roll());
        _angle_bf_output_rad.x -= roll_rate * _params.roll_stb_lead;
    }
    if (!is_zero(_params.pitch_stb_lead)) {
        const float pitch_rate = ahrs.cos_pitch() * gyro.y - ahrs.sin_roll() * gyro.z;
        _angle_bf_output_rad.y -= pitch_rate * _params.pitch_stb_lead;
    }

    // apply the OPERATING limits.  The MECHANICAL limits are applied again in the gimbal
    // backend, which is the layer that owns the wire - see the class comment.
    _angle_bf_output_rad.x = constrain_float(_angle_bf_output_rad.x,
                                             radians(_params.roll_angle_min),
                                             radians(_params.roll_angle_max));
    _angle_bf_output_rad.y = constrain_float(_angle_bf_output_rad.y,
                                             radians(_params.pitch_angle_min),
                                             radians(_params.pitch_angle_max));
}

#endif  // HAL_MOUNT_PNUGIMBAL_ENABLED
