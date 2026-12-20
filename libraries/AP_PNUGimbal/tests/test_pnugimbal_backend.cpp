#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_PNU_CAN/AP_PNU_CAN.h>
#include <AP_PNUGimbal/AP_PNUGimbal_Backend.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// The phase machine, the endpoint paths and run_torque_watch() all report through
// GCS_SEND_TEXT, which is gcs().send_text() on a singleton that a test binary does not
// otherwise have.  AP_PNUSAR's TX test has linked this dummy since it was written; this
// binary simply never did, and A29.11 recorded that as a reachability limit rather than
// as the two missing lines it actually was.
GCS_Dummy _gcs;

#if AP_PNUGIMBAL_ENABLED

// PNU : the GIMBAL-005a stage 4 coordinate transforms, exercised through the REAL
// set_target() and get_feedback() rather than through a second copy of their arithmetic.
//
// AP_PNUGimbal_Backend is abstract and takes an AP_PNU_CAN frontend, so the fixture below
// supplies both: a no-op protocol backend, and ONE AP_PNU_CAN for the whole binary - its
// constructor panics on a second instance, and it calls AP_Param::setup_object_defaults(),
// which is what gives the frontend getters their real defaults without a vehicle.
//
// Everything test-only lives in this file.  No production parameter, public setter or
// runtime debug command exists to make any of it possible; a derived class reaching its
// own protected state is what derivation is for.
//
// THE FORMER HARNESS LIMIT, AND WHY IT IS GONE.  GCS_SEND_TEXT expands to
// gcs().send_text(), and GCS::_singleton is nullptr in a test binary, so every production
// path that reports to the ground station used to SEGFAULT here.  A29.11 recorded that as
// a reachability limit and sent the phase machine, both endpoint paths and
// run_torque_watch() to SITL - roughly forty minutes a regression.  It was never a link
// failure: GCS_Dummy supplies the singleton, AP_PNUSAR's TX test had been doing exactly
// that all along, and the fix is the two lines at the top of this file.
//
// mid_offset_acceptable() still reports through a reason string.  That is now a choice
// about a refusal being inspectable rather than a workaround, and it stays.

class TestBackend : public AP_PNUGimbal_Backend {
public:
    using AP_PNUGimbal_Backend::AP_PNUGimbal_Backend;

    // GHLD's own descriptor strings, republished so the record-shape test checks the
    // strings the logger passes rather than a copy of them.
    using AP_PNUGimbal_Backend::GHLD_LABELS;
    using AP_PNUGimbal_Backend::GHLD_UNITS;
    using AP_PNUGimbal_Backend::GHLD_MULTS;
    using AP_PNUGimbal_Backend::GHLD_FMT;
    using AP_PNUGimbal_Backend::C2_MOVED_FMT;

    bool protocol_init(void) override { return true; }
    void queue_enable(bool) override {}
    void queue_zero(uint8_t) override {}
    void queue_clear_errors(uint8_t) override {}
    void queue_enable_axis(uint8_t, bool) override {}
    bool any_pending(void) const override { return false; }
    bool axis_pending(uint8_t) const override { return false; }
    void transmit(uint32_t) override {}
    bool status_is_enabled(uint8_t status) const override { return status == 1; }
    bool status_is_fault(uint8_t status) const override { return status >= 8; }
    bool homing_supported(const char *&) const override { return true; }
    bool handle_frame(const AP_HAL::CANFrame &) override { return false; }

    // ---- test-only access ----------------------------------------------------------
    void configure(uint8_t axis, float mech_deg, float dir)
    {
        _mech_limit_rad[axis] = radians(mech_deg);
        _axis_dir[axis] = dir;
        _mid_offset_rad[axis] = 0.0f;
        _mid_offset_valid[axis] = false;
        // GIMBAL-012.  The fixture is a shared static, so configuring an axis has to
        // clear what the previous test measured on it - the same reason the midpoint is
        // cleared here.  A stale run limit would also be a real-world bug if any path
        // reconfigured an axis without re-homing.
        _run_limit_rad[axis] = 0.0f;
        _run_limit_valid[axis] = false;
        _run_limit_reported[axis] = false;
    }

    void inject_offset(uint8_t axis, float offset_deg)
    {
        _mid_offset_rad[axis] = radians(offset_deg);
        _mid_offset_valid[axis] = true;
    }

    void set_feedback(uint8_t axis, float motor_deg, uint8_t status = 1)
    {
        _axis[axis].feedback.position_rad = radians(motor_deg);
        _axis[axis].feedback.valid = true;
        _axis[axis].feedback.status = status;
    }

    // GIMBAL-001 stage C2-A, CAN_Dn_PNU_GZRO.  ONLY THE REACHABLE SURFACE IS HERE.
    // zero_diag_run(), zero_diag_watch() and zero_diag_send() are private AND report to
    // the GCS on every branch, so neither derivation nor the harness limit at the top of
    // this file lets them run - see the GZRO coverage note below.
    const AP_PNU_CAN &frontend(void) const { return _frontend; }
    void set_gzro(bool on) { _zero_diag_enabled = on; }
    bool offset_valid(uint8_t axis) const { return _mid_offset_valid[axis]; }
    float offset_deg(uint8_t axis) const { return degrees(_mid_offset_rad[axis]); }
    float motor_target_deg(uint8_t axis) const { return degrees(_axis[axis].target.position_rad); }
    float motor_target_vel_degs(uint8_t axis) const { return degrees(_axis[axis].target.velocity_rads); }
    float motor_target_torque(uint8_t axis) const { return _axis[axis].target.torque_nm; }

    bool try_latch(uint8_t axis, float offset_deg, const char *&reason)
    {
        return latch_mid_offset(axis, radians(offset_deg), reason);
    }

    // GIMBAL-012 ----------------------------------------------------------------------
    bool try_run_limit(uint8_t axis, float cw_deg, float ccw_deg, const char *&reason)
    {
        return latch_run_limit(axis, radians(cw_deg), radians(ccw_deg), reason);
    }
    static bool compute_run_limit(float mech_deg, float half_deg, float margin_deg,
                                  float &limit_deg)
    {
        float limit_rad = 0.0f;
        const bool ok = run_limit_compute(radians(mech_deg), radians(half_deg),
                                          radians(margin_deg), limit_rad);
        limit_deg = ok ? degrees(limit_rad) : 0.0f;
        return ok;
    }
    void set_homing_enabled(bool on) { _homing_enabled = on; }
    bool run_limit_ok(uint8_t axis) const { return _run_limit_valid[axis]; }
    float run_limit_deg(uint8_t axis) const { return degrees(_run_limit_rad[axis]); }
    float soft_limit_deg(uint8_t axis, float motor_deg)
    {
        return degrees(apply_run_soft_limit(axis, radians(motor_deg)));
    }
    bool limit_missing(uint8_t axis) const { return run_limit_missing(axis); }
    bool refusal_due(uint8_t axis) { return run_limit_refusal_due(axis); }
    bool clear_origin_for_test(void) { return clear_origin_state(); }
    // the clearing half, which is what M10 is about - invalidate_origin() itself reports
    // to the GCS and so cannot run in a test binary
    bool force_clear(void) { return clear_origin_state(); }

    // ---- GIMBAL-001 stage C2-B, stage 1 --------------------------------------------
    // The PURE halves, for the same reason force_clear() exists: the reporting wrappers
    // call GCS_SEND_TEXT and cannot run here.  NOTHING BELOW IS A MOVEMENT HOOK - there
    // is no accessor that makes c2b_movement_permitted() true, because a bypass that
    // exists for the tests is a bypass compiled into the firmware.
    using AP_PNUGimbal_Backend::c2b_movement_permitted;
    // Stage 2 supervision.  Pure statics, republished so the tests can supply their own
    // thresholds rather than inherit the provisional constants - which is the point of
    // taking them as arguments.
    using AP_PNUGimbal_Backend::track_error_fault;
    using AP_PNUGimbal_Backend::settle_judge;
    using AP_PNUGimbal_Backend::Settle;
    using AP_PNUGimbal_Backend::move_judge;
    using AP_PNUGimbal_Backend::fb_fresh_enough;
    using AP_PNUGimbal_Backend::envelope_ok;
    using AP_PNUGimbal_Backend::osc_judge;
    using AP_PNUGimbal_Backend::effort_stall;
    using AP_PNUGimbal_Backend::TrackState;
    using AP_PNUGimbal_Backend::MoveVerdict;
    using AP_PNUGimbal_Backend::OscState;
    using AP_PNUGimbal_Backend::OscVerdict;
    using AP_PNUGimbal_Backend::EffortState;
    bool c2b_establish(void) { return c2b_establish_reference(); }
    bool c2b_clear(void) { return c2b_clear_reference(); }
    uint32_t c2b_track_accum(uint8_t axis) const { return _c2b_track[axis].accum_ms; }
    void c2b_track_poke(uint8_t axis, uint32_t ms) { _c2b_track[axis].accum_ms = ms; }
    bool c2b_ref_valid(void) const { return _c2b_ref_valid; }
    void set_gmov(bool on) { _c2b_enabled = on; }
    void set_state_for_test(State s) { _state = s; }
    void set_zero_done(bool on) { _zero_diag_done = on; }
    bool ready_allowed(void) const { return c2b_ready_allowed(); }
    float c2b_target_deg(uint8_t axis) const { return degrees(c2b_stationary_target(axis)); }
    float c2b_zero_deg(uint8_t axis) const { return degrees(_c2b_zero_rad[axis]); }
    bool c2b_advance(uint8_t axis, float requested_deg, bool authorised, bool arrived,
                     bool settled, bool clean, bool fresh)
    {
        return c2b_advance_stationary_target(axis, radians(requested_deg), authorised,
                                             arrived, settled, clean, fresh);
    }
    void set_grun(bool on) { _run_probe_enabled = on; }
    uint32_t refusals(void) const { return _hold_refused_cnt; }
    // report_hold_refusal() warns on its FIRST call and is rate limited after it, so the
    // limiter is primed to swallow the statustext the harness cannot survive.  The
    // refusal itself still runs - only its announcement is suppressed.
    void prime_refusal_limiter(void)
    {
        _hold_refused_cnt = 1;
        _last_hold_refusal_ms = AP_HAL::millis();
    }

    // what a mount target does when it arrives - the C2-A refusal, re-read in a C2-B state
    void offer_mount_target(uint8_t axis, float mount_deg)
    {
        AP_PNUGimbal_Target t{};
        t.position_rad = radians(mount_deg);
        set_target(axis, t);
    }

    // the pure transforms, so the maths can be checked where a vehicle is not needed
    static float fwd(float mount_deg, float dir, float offset_deg, float mech_deg)
    {
        return degrees(mount_to_motor(radians(mount_deg), dir, radians(offset_deg),
                                      radians(mech_deg)));
    }
    static float rev(float motor_deg, float dir, float offset_deg)
    {
        return degrees(motor_to_mount(radians(motor_deg), dir, radians(offset_deg)));
    }
    static bool acceptable(State state, bool fb_valid, bool enabled, float offset_deg,
                           float mech_deg, float p_max_rad, const char *&reason)
    {
        return mid_offset_acceptable(state, fb_valid, enabled, radians(offset_deg),
                                     radians(mech_deg), p_max_rad, reason);
    }

    // GIMBAL-001 stage B.  The probe's stop policy is pure for exactly this reason: the
    // condition it guards against - an interface transmitting into a bus with nothing on
    // it - cannot be produced in SITL, where a multicast datagram that nobody reads still
    // counts as a successful transmission.  So the policy is proved here and the SITL runs
    // prove the rest.
    static const char *probe_stop(bool armed, bool busoff, uint32_t ok, uint32_t failed)
    {
        return probe_stop_reason(armed, busoff, ok, failed);
    }

    // GIMBAL-001 stage C1.  Same reasoning: the decision is pure so it can be exercised
    // without a CAN interface, a drive or a GCS singleton.
    static CommVerdict judge(bool fb_valid, bool new_frame, bool enabled, bool fault,
                             bool seen_any, uint32_t elapsed_ms, uint32_t budget_ms)
    {
        return comm_judge(fb_valid, new_frame, enabled, fault, seen_any, elapsed_ms,
                          budget_ms);
    }

    static bool zero_ok(State state, bool locked, const char *&reason)
    {
        return zero_allowed(state, locked, reason);
    }

    static VerifyVerdict verify(bool fb_valid, bool enabled, bool fault, uint32_t answers,
                                uint32_t elapsed_ms, uint32_t max_age_ms)
    {
        return comm_verify_judge(fb_valid, enabled, fault, answers, elapsed_ms, max_age_ms);
    }

    // ---- GIMBAL-001 stage C2-A -------------------------------------------------------
    // The state is written DIRECTLY and not through set_state(), which reports every
    // transition to a ground station that does not exist in this binary.
    void force_state(State state) { _state = state; }
    void set_run_probe(bool on) { _run_probe_enabled = on; }

    void set_feedback_at(uint8_t axis, float motor_deg, uint8_t status, uint32_t stamp_ms)
    {
        _axis[axis].feedback.position_rad = radians(motor_deg);
        _axis[axis].feedback.status = status;
        _axis[axis].feedback.valid = true;
        _axis[axis].feedback.last_update_ms = stamp_ms;
    }
    void clear_feedback(uint8_t axis) { _axis[axis].feedback.valid = false; }

    // ---- GIMBAL-005a stage 5 ---------------------------------------------------------
    // Torque and frame_cnt, which the older helpers never had to set.  frame_cnt is what
    // makes a sample DISTINCT, so a test that does not move it is testing the duplicate
    // path whether it meant to or not.
    // AGE, not an absolute stamp: torque_confirmed() reads the clock itself, so a fixed
    // timestamp would drift into "stale" as the suite runs.
    void set_fb_torque(uint8_t axis, float torque_nm, uint32_t frame_cnt,
                       uint32_t age_ms = 0, bool valid = true, uint8_t status = 1)
    {
        _axis[axis].feedback.torque_nm = torque_nm;
        _axis[axis].feedback.frame_cnt = frame_cnt;
        _axis[axis].feedback.last_update_ms = AP_HAL::millis() - age_ms;
        _axis[axis].feedback.valid = valid;
        _axis[axis].feedback.status = status;
    }

    // A29.14: the frame transforms are protected statics.  Exposed through the harness
    // rather than loosened in production - the tests need them, the vehicle does not.
    static float m2motor(float mount_rad, float dir, float off_rad, float mech_rad)
    {
        return mount_to_motor(mount_rad, dir, off_rad, mech_rad);
    }
    static float m2mount(float motor_rad, float dir, float off_rad)
    {
        return motor_to_mount(motor_rad, dir, off_rad);
    }

    // A29.14: the reversed-direction tests need a rate alongside the torque, because the
    // offset must reach NEITHER of them - only the sign does.
    void set_fb_vel(uint8_t axis, float vel_rads) { _axis[axis].feedback.velocity_rads = vel_rads; }

    bool confirm_torque(uint8_t axis, float threshold_nm)
    {
        return torque_confirmed(axis, threshold_nm);
    }
    void reset_torque(uint8_t axis) { torque_confirm_reset(axis); }
    uint8_t torque_count(uint8_t axis) const { return _torque_cnt[axis]; }

    // the leashed ramp, and the knobs it reads
    void set_posvel_homing(bool on) { _homing_posvel_mode = on; }
    bool posvel_homing(void) const { return homing_posvel(); }
    void set_homing_vel(float degs) { _homing_vel_rads = radians(degs); }
    void ramp_reset(uint8_t axis) { homing_ramp_reset(axis); }
    void ramp(uint8_t axis, bool positive) { homing_ramp(axis, positive); }
    float ramp_cmd_deg(void) const { return degrees(_homing_ramp_rad); }

    // A30 : the directional travel gate and the endpoint plausibility bounds.  Both are
    // pure - no GCS, no transmit - so unlike homing_endpoint_reached() they run here.
    void set_phase_start_deg(float deg) { _phase_start_angle_rad = radians(deg); }
    void set_reconfirm_tol_deg(float deg) { _homing_reconfirm_tol_rad = radians(deg); }
    void set_range_tol_deg(float deg) { _homing_range_tol_rad = radians(deg); }
    void set_stall_ms(uint32_t ms) { _homing_stall_ms = ms; }
    void set_mech_limit_deg(uint8_t axis, float deg) { _mech_limit_rad[axis] = radians(deg); }
    void set_margin_deg(float deg) { _operating_margin_rad = radians(deg); }
    void clear_travel_seen(void) { _homing_travel_seen = false; }
    bool travel_seen(void) const { return homing_travel_seen(); }
    void update_travel(uint8_t axis, bool positive) { homing_update_travel(axis, positive); }
    uint32_t start_timeout_ms(void) const { return homing_start_timeout_ms(); }
    uint32_t stall_ref_ms(void) const { return _stall_ref_ms; }
    float stall_ref_deg(void) const { return degrees(_stall_ref_angle_rad); }
    void set_stall_ref(float deg, uint32_t ms) { _stall_ref_angle_rad = radians(deg); _stall_ref_ms = ms; }
    bool plausible(uint8_t axis, float sep_deg, float &min_deg, float &max_deg) const
    {
        float min_rad = 0.0f;
        float max_rad = 0.0f;
        const bool ok = homing_travel_plausible(axis, radians(sep_deg), min_rad, max_rad);
        min_deg = degrees(min_rad);
        max_deg = degrees(max_rad);
        return ok;
    }
    float cmd_vel_degs(uint8_t axis) const
    {
        return degrees(_axis[axis].commanded.velocity_rads);
    }

    // trim
    void set_trim_rad(uint8_t axis, float deg) { _trim_rad[axis] = radians(deg); }
    float trim_deg(uint8_t axis) const { return degrees(_trim_rad[axis]); }

    bool fresh(uint32_t now_ms, const char *&reason) const
    {
        return align_fresh(now_ms, reason);
    }
    void seed_hold(void) { hold_seed_targets(); }

    float commanded_deg(uint8_t axis) const
    {
        return degrees(_axis[axis].commanded.position_rad);
    }
    bool target_is_valid(uint8_t axis) const { return commanded_valid(axis); }

    bool motion_allowed(void) const { return allow_motion(); }
    bool transmit_allowed(void) const { return allow_transmit(); }
    bool probe_allowed(uint8_t axis) const { return probe_due(axis); }
    void arm_probe(uint8_t axis) { _probe_due[axis] = true; }

    void open_window(uint8_t phase) { rate_open(AP_HAL::millis(), phase); }
    void note_rx(uint8_t axis) { note_feedback_received(axis); }
    uint32_t gap_us(uint8_t axis) const { return rate_max_gap_us(axis); }
    bool window_open(void) const { return rate_is_active(); }

    // GHLD's MxD, and the hold angle it is measured from.  THE HOLD ANGLE IS SET THE WAY
    // PRODUCTION SETS IT - set the feedback, then seed_hold() - so these tests cannot
    // agree with a seeding bug by writing _hold_rad behind its back.
    float max_dev_deg(uint8_t axis) const { return degrees(rate_max_dev_rad(axis)); }
    float hold_deg(uint8_t axis) const { return degrees(hold_rad(axis)); }
    // What GHLD's Mov column would carry right now - the displacement AT THIS INSTANT,
    // which is the quantity MxD exists beside rather than replaces.
    float mov_deg(uint8_t axis) const
    {
        return degrees(_axis[axis].feedback.position_rad - hold_rad(axis));
    }

    // ONE AP_PNU_CAN EXISTS IN THIS BINARY and therefore one backend, so a test that
    // leaves state behind changes what the next one sees.  Everything the C2-A tests
    // touch is put back here, at the top of each of them.
    void reset_c2(void)
    {
        _state = State::INIT;
        _run_probe_enabled = false;
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            _axis[axis] = AxisState{};
            _probe_due[axis] = false;
        }
    }
};

static TestBackend &gimbal(void)
{
    static AP_PNU_CAN can;
    static TestBackend backend(can);
    return backend;
}

static float command_deg(uint8_t axis, float mount_deg)
{
    AP_PNUGimbal_Target t;
    t.position_rad = radians(mount_deg);
    gimbal().set_target(axis, t);
    return gimbal().motor_target_deg(axis);
}

static float feedback_deg(uint8_t axis, float motor_deg)
{
    gimbal().set_feedback(axis, motor_deg);
    AP_PNUGimbal_Feedback fb;
    gimbal().get_feedback(axis, fb);
    return degrees(fb.position_rad);
}

// ---------------------------------------------------------------------------
// M1, M2 : with no midpoint, stage 4 must be invisible
// ---------------------------------------------------------------------------

TEST(PNUGimbalBackend, M2_InvalidOffsetIsTheOldBehaviour)
{
    gimbal().configure(0, 30.0f, 1.0f);
    EXPECT_FALSE(gimbal().offset_valid(0));
    EXPECT_NEAR(command_deg(0, 12.0f), 12.0f, 1e-3);
    EXPECT_NEAR(command_deg(0, 45.0f), 30.0f, 1e-3);
    EXPECT_NEAR(feedback_deg(0, -7.0f), -7.0f, 1e-3);
}

TEST(PNUGimbalBackend, M1_ZeroOffsetIsTheOldBehaviour)
{
    gimbal().configure(0, 30.0f, 1.0f);
    gimbal().inject_offset(0, 0.0f);
    EXPECT_TRUE(gimbal().offset_valid(0)) << "0.0 is a legitimate midpoint, not 'unset'";
    EXPECT_NEAR(command_deg(0, 12.0f), 12.0f, 1e-3);
    EXPECT_NEAR(feedback_deg(0, -7.0f), -7.0f, 1e-3);
}

// ---------------------------------------------------------------------------
// M3-M6 : the permitted motor interval travels with the midpoint
// ---------------------------------------------------------------------------

TEST(PNUGimbalBackend, M3_PositiveOffsetMovesTheInterval)
{
    gimbal().configure(0, 30.0f, 1.0f);
    gimbal().inject_offset(0, 12.0f);
    EXPECT_NEAR(command_deg(0,   0.0f),  12.0f, 1e-3);
    EXPECT_NEAR(command_deg(0,  30.0f),  42.0f, 1e-3);
    EXPECT_NEAR(command_deg(0, -30.0f), -18.0f, 1e-3);
}

TEST(PNUGimbalBackend, M4_NegativeOffsetMovesTheInterval)
{
    gimbal().configure(2, 20.0f, 1.0f);
    gimbal().inject_offset(2, -8.0f);
    EXPECT_NEAR(command_deg(2,  20.0f),  12.0f, 1e-3);
    EXPECT_NEAR(command_deg(2, -20.0f), -28.0f, 1e-3);
}

TEST(PNUGimbalBackend, M5_ReversedDirectionSwapsTheEndpoints)
{
    gimbal().configure(1, 30.0f, -1.0f);
    gimbal().inject_offset(1, 12.0f);
    EXPECT_NEAR(command_deg(1,  30.0f), -18.0f, 1e-3);
    EXPECT_NEAR(command_deg(1, -30.0f),  42.0f, 1e-3);
}

TEST(PNUGimbalBackend, M6_AnUpstreamBugCannotLeaveTheInterval)
{
    // the whole reason the clamp is applied again in this layer
    for (float dir : {1.0f, -1.0f}) {
        for (float off : {0.0f, 12.0f, -8.0f}) {
            gimbal().configure(0, 30.0f, dir);
            gimbal().inject_offset(0, off);
            for (float demand : {45.0f, -45.0f, 1000.0f, -1000.0f}) {
                const float motor = command_deg(0, demand);
                EXPECT_GE(motor, off - 30.0f - 1e-3) << dir << " " << off << " " << demand;
                EXPECT_LE(motor, off + 30.0f + 1e-3) << dir << " " << off << " " << demand;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// M7 : the transforms are exact inverses, and only position carries the midpoint
// ---------------------------------------------------------------------------

TEST(PNUGimbalBackend, M7_RoundTrip)
{
    for (float dir : {1.0f, -1.0f}) {
        for (float off : {0.0f, 12.0f, -8.0f, 42.0f}) {
            for (float x : {0.0f, 5.0f, -5.0f, 29.9f, -29.9f}) {
                EXPECT_NEAR(TestBackend::rev(TestBackend::fwd(x, dir, off, 30.0f), dir, off),
                            x, 1e-3) << dir << " " << off << " " << x;
            }
        }
    }
}

TEST(PNUGimbalBackend, M7_OffsetTouchesPositionOnly)
{
    gimbal().configure(0, 30.0f, -1.0f);
    gimbal().inject_offset(0, 12.0f);

    AP_PNUGimbal_Target t;
    t.position_rad = radians(10.0f);
    t.velocity_rads = radians(7.0f);
    t.torque_nm = 0.5f;
    gimbal().set_target(0, t);

    EXPECT_NEAR(gimbal().motor_target_deg(0), 2.0f, 1e-3);        // 12 + (-1)(10)
    EXPECT_NEAR(gimbal().motor_target_vel_degs(0), -7.0f, 1e-3);  // sign only
    EXPECT_NEAR(gimbal().motor_target_torque(0), -0.5f, 1e-6);    // sign only
}

// A non-finite demand must not produce a command outside the permitted interval.
//
// set_target() rejects non-finite values before the transform ever sees one, so this is
// defence in depth - and the behaviour is better than "it comes out NaN".  AP_Math's
// constrain_value() converts NaN to the MIDDLE of the range deliberately, to stop float
// errors propagating, so a NaN demand lands on the midpoint and an infinite one on the
// nearer stop.  Both are finite and both are inside the interval.
TEST(PNUGimbalBackend, NonFiniteDemandStaysInsideTheInterval)
{
    for (float off : {0.0f, 12.0f, -8.0f}) {
        for (float bad : {nanf(""), INFINITY, -INFINITY}) {
            const float motor = TestBackend::fwd(bad, 1.0f, off, 30.0f);
            EXPECT_TRUE(isfinite(motor)) << off;
            EXPECT_GE(motor, off - 30.0f - 1e-3) << off;
            EXPECT_LE(motor, off + 30.0f + 1e-3) << off;
        }
    }
    // and NaN specifically lands on the midpoint, which is the offset itself
    EXPECT_NEAR(TestBackend::fwd(nanf(""), 1.0f, 12.0f, 30.0f), 12.0f, 1e-3);
}

// ---------------------------------------------------------------------------
// M8-M10 : the latch contract
// ---------------------------------------------------------------------------

TEST(PNUGimbalBackend, M9_LatchOnlyInHoming)
{
    const char *why = nullptr;
    EXPECT_TRUE(TestBackend::acceptable(AP_PNUGimbal_Backend::State::HOMING,
                                        true, true, 12.0f, 30.0f, 12.5f, why));
    for (auto st : {AP_PNUGimbal_Backend::State::INIT, AP_PNUGimbal_Backend::State::ALIGN,
                    AP_PNUGimbal_Backend::State::RUN, AP_PNUGimbal_Backend::State::FAULT,
                    AP_PNUGimbal_Backend::State::MAINTENANCE,
                    AP_PNUGimbal_Backend::State::STANDBY}) {
        why = nullptr;
        EXPECT_FALSE(TestBackend::acceptable(st, true, true, 12.0f, 30.0f, 12.5f, why));
        EXPECT_STREQ(why, "not homing");
    }
}

TEST(PNUGimbalBackend, M8_PmaxReachability)
{
    const char *why = nullptr;
    const AP_PNUGimbal_Backend::State homing = AP_PNUGimbal_Backend::State::HOMING;

    // |offset| + mech must fit inside +-PNU_PMAX, because feedback is packed over it
    EXPECT_TRUE(TestBackend::acceptable(homing, true, true, 30.0f, 30.0f,
                                        radians(61.0f), why));
    why = nullptr;
    EXPECT_FALSE(TestBackend::acceptable(homing, true, true, 32.0f, 30.0f,
                                         radians(61.0f), why));
    EXPECT_STREQ(why, "offset+limit exceeds PNU_PMAX");
    why = nullptr;
    EXPECT_FALSE(TestBackend::acceptable(homing, true, true, -32.0f, 30.0f,
                                         radians(61.0f), why));
    EXPECT_STREQ(why, "offset+limit exceeds PNU_PMAX") << "the bound is on |offset|";
}

TEST(PNUGimbalBackend, M9_EveryOtherRefusal)
{
    const char *why = nullptr;
    const AP_PNUGimbal_Backend::State homing = AP_PNUGimbal_Backend::State::HOMING;

    EXPECT_FALSE(TestBackend::acceptable(homing, false, true, 1.0f, 30.0f, 12.5f, why));
    EXPECT_STREQ(why, "feedback stale");
    EXPECT_FALSE(TestBackend::acceptable(homing, true, false, 1.0f, 30.0f, 12.5f, why));
    EXPECT_STREQ(why, "axis not enabled");
    EXPECT_FALSE(TestBackend::acceptable(homing, true, true, nanf(""), 30.0f, 12.5f, why));
    EXPECT_STREQ(why, "offset not finite");
    EXPECT_FALSE(TestBackend::acceptable(homing, true, true, 1.0f, 0.0f, 12.5f, why));
    EXPECT_STREQ(why, "mech limit invalid");
    EXPECT_FALSE(TestBackend::acceptable(homing, true, true, 1.0f, 30.0f, 0.0f, why));
    EXPECT_STREQ(why, "PNU_PMAX invalid");
}

TEST(PNUGimbalBackend, M9_ARefusedLatchChangesNothing)
{
    gimbal().configure(0, 30.0f, 1.0f);
    gimbal().inject_offset(0, 5.0f);
    gimbal().set_feedback(0, 5.0f);

    // SAID, not assumed.  This used to rely on the shared fixture happening not to be in
    // HOMING, which is true in file order and false under --gtest_shuffle - a test whose
    // precondition is whatever the previous test left is not testing what it claims.
    gimbal().force_state(AP_PNUGimbal_Backend::State::RUN);

    const char *why = nullptr;
    EXPECT_FALSE(gimbal().try_latch(0, 17.0f, why));
    EXPECT_STREQ(why, "not homing");

    EXPECT_TRUE(gimbal().offset_valid(0)) << "a refusal must not clear what was there";
    EXPECT_NEAR(gimbal().offset_deg(0), 5.0f, 1e-3) << "nor half-apply the new value";
}

TEST(PNUGimbalBackend, M10_InvalidateOriginClearsEveryAxis)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        gimbal().configure(axis, 30.0f, 1.0f);
        gimbal().inject_offset(axis, 9.0f);
    }
    EXPECT_TRUE(gimbal().force_clear()) << "something was valid, so it was cleared";
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        EXPECT_FALSE(gimbal().offset_valid(axis)) << "axis " << int(axis);
    }
    // and the transform falls back to the pre-stage-4 identity
    EXPECT_NEAR(command_deg(0, 12.0f), 12.0f, 1e-3);

    // THE DEFECT THIS TEST FOUND: clearing used to be gated on _homed_this_boot, which
    // is not set until all three axes have homed.  A midpoint latched for roll and then
    // abandoned mid-run would have survived.
    gimbal().inject_offset(1, 9.0f);
    EXPECT_TRUE(gimbal().force_clear()) << "a midpoint alone must still count";
    EXPECT_FALSE(gimbal().offset_valid(1));

    // idempotent: with nothing left to discard there is nothing to announce
    EXPECT_FALSE(gimbal().force_clear());
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C2-B, STAGE 1 : structure, reference validity, target semantics.
//
// Stage 1 implements no supervision and therefore permits no movement.  Several tests
// below exist to prove that absence rather than any behaviour - an absence is exactly
// what stops being true by accident.
// ---------------------------------------------------------------------------

// gimbal() IS ONE OBJECT FOR THE WHOLE BINARY - AP_PNU_CAN's constructor panics on a
// second instance - so a test that sets C2-B state must put it back.  Leaving
// _zero_diag_done set leaks into the C2-A hold tests, where it changes the seed from the
// measured angle to 0.0 rad and fails six of them.  Found by doing exactly that.
static void c2b_reset(void)
{
    gimbal().set_gmov(false);
    gimbal().set_grun(false);
    gimbal().set_zero_done(false);
    gimbal().c2b_clear();
    gimbal().set_state_for_test(AP_PNUGimbal_Backend::State::INIT);
}

TEST(PNUGimbalC2B, S1_TheGateIsAConstantAndNothingOpensIt)
{
    // THE WHOLE OF THE MOVEMENT PROTECTION, in one line.  It is a static with no input,
    // so no parameter, no state, no feedback value and no test hook can make it true.
    // Stage 3 gave it one compile-time term - PNU_GIMBAL_BENCH_OUTPUT - and that term is
    // derived from the board, cannot be defined externally without a compile error, and
    // is zero on every board that is not SITL.
    EXPECT_EQ(PNU_GIMBAL_BENCH_OUTPUT != 0, TestBackend::c2b_movement_permitted());
#if CONFIG_HAL_BOARD != HAL_BOARD_SITL
    EXPECT_FALSE(TestBackend::c2b_movement_permitted()) << "never on real hardware";
#endif
}

TEST(PNUGimbalC2B, S2_GmovDefaultsToZero)
{
    // the parameter, not the member: a default taken from AP_Param, as the frontend
    // actually supplies it
    EXPECT_EQ(0, int(gimbal().frontend().get_gimbal_move()));
}

TEST(PNUGimbalC2B, S3_NoReferenceMeansNoC2BEntry)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().set_gmov(true);
    gimbal().set_zero_done(true);
    gimbal().set_state_for_test(AP_PNUGimbal_Backend::State::RUN);
    EXPECT_FALSE(gimbal().ready_allowed()) << "an invalid reference must refuse C2-B";

    // and with it, entry is allowed - so the refusal above is the reference and not
    // something else
    EXPECT_TRUE(gimbal().c2b_establish());
    EXPECT_TRUE(gimbal().ready_allowed());
    c2b_reset();
}

TEST(PNUGimbalC2B, S4_EveryReadyPrerequisiteIsRequired)
{
    c2b_reset();
    gimbal().set_gmov(true);
    gimbal().set_zero_done(true);
    gimbal().c2b_clear();
    EXPECT_TRUE(gimbal().c2b_establish());
    EXPECT_TRUE(gimbal().ready_allowed()) << "baseline";

    gimbal().set_gmov(false);
    EXPECT_FALSE(gimbal().ready_allowed()) << "GMOV alone";
    gimbal().set_gmov(true);

    gimbal().set_zero_done(false);
    EXPECT_FALSE(gimbal().ready_allowed()) << "the GZRO sequence must have completed";
    gimbal().set_zero_done(true);

    EXPECT_TRUE(gimbal().c2b_clear());
    EXPECT_FALSE(gimbal().ready_allowed()) << "the reference";
    c2b_reset();
}

TEST(PNUGimbalC2B, S5_TheReferenceStartsAtTheSessionZeroAndSoDoesTheTarget)
{
    c2b_reset();
    gimbal().c2b_clear();
    EXPECT_TRUE(gimbal().c2b_establish());
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        EXPECT_FLOAT_EQ(0.0f, gimbal().c2b_zero_deg(axis)) << "axis " << int(axis);
        // THE REASON ENTERING C2B_READY CANNOT MOVE ANYTHING: the approved target is
        // already what the GZRO hold is commanding, so commanding it again is a no-op.
        EXPECT_FLOAT_EQ(0.0f, gimbal().c2b_target_deg(axis)) << "axis " << int(axis);
    }
    c2b_reset();
}

TEST(PNUGimbalC2B, S6_EstablishingIsOncePerSession)
{
    c2b_reset();
    gimbal().c2b_clear();
    EXPECT_TRUE(gimbal().c2b_establish());
    EXPECT_FALSE(gimbal().c2b_establish()) << "a second call must change nothing";
    c2b_reset();
}

TEST(PNUGimbalC2B, S7_AllFiveConditionsAreRequiredToAdvanceTheTarget)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().c2b_establish();

    // each of the five, failed alone, with the other four satisfied
    EXPECT_FALSE(gimbal().c2b_advance(0, 1.0f, false, true,  true,  true,  true))  << "authorised";
    EXPECT_FALSE(gimbal().c2b_advance(0, 1.0f, true,  false, true,  true,  true))  << "arrived";
    EXPECT_FALSE(gimbal().c2b_advance(0, 1.0f, true,  true,  false, true,  true))  << "settled";
    EXPECT_FALSE(gimbal().c2b_advance(0, 1.0f, true,  true,  true,  false, true))  << "supervision";
    EXPECT_FALSE(gimbal().c2b_advance(0, 1.0f, true,  true,  true,  true,  false)) << "freshness";

    // and after five refusals the approved target has not moved an inch
    EXPECT_FLOAT_EQ(0.0f, gimbal().c2b_target_deg(0));

    // all five together is the only accepting case
    EXPECT_TRUE(gimbal().c2b_advance(0, 1.0f, true, true, true, true, true));
    EXPECT_FLOAT_EQ(1.0f, gimbal().c2b_target_deg(0));
    c2b_reset();
}

TEST(PNUGimbalC2B, S8_TheNewTargetIsTheRequestedOneNotTheMeasuredOne)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().c2b_establish();
    // a request for 1.0 deg that physically settled 0.3 deg short.  Position KI = 0 and
    // the gimbal is only approximately balanced, so a residual IS EXPECTED.
    gimbal().set_feedback(0, 0.7f);
    EXPECT_TRUE(gimbal().c2b_advance(0, 1.0f, true, true, true, true, true));

    // THE DEFECT THIS TEST EXISTS FOR: taking the measured 0.7 would make the error zero
    // by definition and hide the residual, and a drifting axis would redefine "correct"
    // one completed movement at a time.
    EXPECT_FLOAT_EQ(1.0f, gimbal().c2b_target_deg(0)) << "requested, never measured";
    c2b_reset();
}

TEST(PNUGimbalC2B, S9_TheEnvelopeIsMeasuredFromTheSessionZero)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().c2b_establish();
    const float env = gimbal().frontend().get_gimbal_move_env_deg();

    EXPECT_FALSE(gimbal().c2b_advance(1, env + 0.5f, true, true, true, true, true))
        << "outside the envelope";
    EXPECT_FLOAT_EQ(0.0f, gimbal().c2b_target_deg(1));
    EXPECT_TRUE(gimbal().c2b_advance(1, env - 0.5f, true, true, true, true, true));

    // and the bound is two-sided
    EXPECT_FALSE(gimbal().c2b_advance(1, -(env + 0.5f), true, true, true, true, true));
    EXPECT_FLOAT_EQ(env - 0.5f, gimbal().c2b_target_deg(1));
    c2b_reset();
}

TEST(PNUGimbalC2B, S10_AnInvalidReferenceRefusesEveryAdvance)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().c2b_establish();
    EXPECT_TRUE(gimbal().c2b_advance(2, 1.0f, true, true, true, true, true));
    EXPECT_TRUE(gimbal().c2b_clear());
    EXPECT_FALSE(gimbal().c2b_advance(2, 1.0f, true, true, true, true, true))
        << "nothing to express a target against";
    c2b_reset();
}

TEST(PNUGimbalC2B, S11_ClearingTakesTheApprovedTargetWithIt)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().c2b_establish();
    EXPECT_TRUE(gimbal().c2b_advance(0, 1.5f, true, true, true, true, true));
    EXPECT_FLOAT_EQ(1.5f, gimbal().c2b_target_deg(0));

    EXPECT_TRUE(gimbal().c2b_clear());
    // a target expressed in a frame the driver has stopped believing in must not survive
    EXPECT_FLOAT_EQ(0.0f, gimbal().c2b_target_deg(0));
    EXPECT_FALSE(gimbal().c2b_ref_valid());
    EXPECT_FALSE(gimbal().c2b_clear()) << "idempotent";
    c2b_reset();
}

TEST(PNUGimbalC2B, S12_AMountTargetIsStillRefusedInAC2BState)
{
    c2b_reset();
    gimbal().c2b_clear();
    gimbal().c2b_establish();
    gimbal().set_gmov(true);
    gimbal().set_grun(true);            // GMOV requires it, so it is always true under C2-B
    gimbal().set_state_for_test(AP_PNUGimbal_Backend::State::C2B_READY);
    gimbal().prime_refusal_limiter();

    const float before = gimbal().motor_target_deg(0);
    const uint32_t refusals_before = gimbal().refusals();
    gimbal().offer_mount_target(0, 7.0f);

    EXPECT_GT(gimbal().refusals(), refusals_before) << "it was refused, not accepted";
    EXPECT_FLOAT_EQ(before, gimbal().motor_target_deg(0))
        << "refused AT THE BOUNDARY - no stale mount angle is left in the target";
    c2b_reset();
}

TEST(PNUGimbalC2B, S15_FeedbackRecoveryCannotRestoreTheReference)
{
    c2b_reset();
    gimbal().set_gmov(true);
    gimbal().set_zero_done(true);
    gimbal().c2b_establish();
    EXPECT_TRUE(gimbal().ready_allowed());

    // whatever took the reference away - a fault, a disable, feedback loss - went
    // through invalidate_origin(), which calls the same clear
    EXPECT_TRUE(gimbal().c2b_clear());
    EXPECT_FALSE(gimbal().ready_allowed());

    // NOW THE LINK COMES BACK.  Every axis reports fresh, enabled, plausible feedback -
    // which is exactly the condition that makes an automatic retry tempting.
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        gimbal().set_feedback(axis, 0.0f, 1);
    }
    EXPECT_FALSE(gimbal().c2b_ref_valid())
        << "recovered feedback is not a reference - nothing re-establishes it";
    EXPECT_FALSE(gimbal().ready_allowed()) << "and C2-B stays unauthorised";

    // In production the sole establishing call sits behind zero_diag_run()'s
    // _zero_diag_done short circuit, which is boot scoped and never cleared - so the
    // confirmation point cannot be reached twice and there is no retry to suppress.
    // _zero_diag_done surviving the invalidation is what proves it here: the zero is
    // still recorded as done, and the reference is still gone.
    c2b_reset();
}

TEST(PNUGimbalC2B, S16_RevokingDoesNotChangeTheTransmittedTarget)
{
    c2b_reset();
    // THE PRODUCTION ORDER, and the order matters.  The session reference is established
    // at the instant _zero_diag_done becomes true, and enter_hold() seeds the C2-A target
    // AFTER that - so under GZRO the hold target is 0.0 rad and the C2-B session zero is
    // 0.0 rad, and they agree by construction.  A C2-B reference alongside a nonzero C2-A
    // hold target is not a reachable state: there is no path to one without the zero
    // sequence, and the zero sequence is what makes the hold target 0.0.
    gimbal().set_gzro(true);
    gimbal().set_zero_done(true);
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        gimbal().set_feedback(axis, 4.0f);      // a measured angle that is NOT the target
    }
    gimbal().seed_hold();

    float before[AP_PNUGIMBAL_NUM_AXES];
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        before[axis] = gimbal().motor_target_deg(axis);
        EXPECT_NEAR(0.0f, before[axis], 1e-6)
            << "the C2-A hold commands 0.0, not the measured 4.0";
    }

    gimbal().set_gmov(true);
    gimbal().c2b_establish();
    EXPECT_TRUE(gimbal().ready_allowed());
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        // THE REASON REVOCATION IS FREE: the approved C2-B target and the C2-A hold
        // target are the same number, so RUN and C2B_READY transmit the same thing.
        EXPECT_NEAR(gimbal().c2b_target_deg(axis), before[axis], 1e-6) << "axis " << int(axis);
    }

    // losing authorisation must cost the C2-B bookkeeping and NOTHING ELSE.  RUN commands
    // the same stationary angle, so the drives see no change on the wire.
    EXPECT_TRUE(gimbal().c2b_clear());
    EXPECT_FALSE(gimbal().ready_allowed());
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        EXPECT_NEAR(before[axis], gimbal().motor_target_deg(axis), 1e-6)
            << "axis " << int(axis) << ": revocation must not move the target";
    }
    gimbal().set_gzro(false);
    c2b_reset();
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C2-B, STAGE 2 : the supervision helpers.
//
// Every threshold below is SUPPLIED BY THE TEST, not taken from the production
// constants - those are provisional and simulation-only, and a test that asserted them
// would be pinning a number nobody has justified.  What is pinned here is behaviour.
// ---------------------------------------------------------------------------

static const float TOL = radians(1.0f);

// ---- 2A tracking error ----------------------------------------------------
//
// The frame counter argument is feedback.frame_cnt.  Most tests below pass the
// timestamp as the counter, because in those tests a new instant IS a new sample; the
// ones that matter pass it explicitly to separate the two.

TEST(PNUGimbalC2BTrack, T1_InsideToleranceNeverFaults)
{
    TestBackend::TrackState st;
    for (uint32_t t = 0; t < 5000; t += 10) {
        EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(0.9f), true, t, TOL,
                                                     200, t, st));
    }
    EXPECT_EQ(0u, st.accum_ms);
}

TEST(PNUGimbalC2BTrack, T2_SustainedErrorFaultsAfterTheDwellAndNotBefore)
{
    TestBackend::TrackState st;
    // the first violating sample starts the interval and cannot itself fault: there is
    // no elapsed time to measure yet
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 1, TOL, 200,
                                                 1000, st));
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 2, TOL, 200,
                                                 1100, st));
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 3, TOL, 200,
                                                 1190, st))
        << "190 ms accumulated, still under the 200 ms dwell";
    EXPECT_TRUE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 4, TOL, 200,
                                                1210, st));
    EXPECT_GE(st.accum_ms, 200u);
}

TEST(PNUGimbalC2BTrack, T3_TheDwellIsRealTimeNotSampleCount)
{
    // SAME ELAPSED TIME, TEN TIMES THE RATE, a new sample every tick in both.  A
    // sample-counting dwell would fault ten times sooner here; this one must not.
    TestBackend::TrackState slow, fast;
    bool slow_fault = false, fast_fault = false;
    for (uint32_t t = 0; t <= 150; t += 50) {
        slow_fault |= TestBackend::track_error_fault(0.0f, radians(5.0f), true, t, TOL,
                                                      200, t, slow);
    }
    for (uint32_t t = 0; t <= 150; t += 5) {
        fast_fault |= TestBackend::track_error_fault(0.0f, radians(5.0f), true, t, TOL,
                                                      200, t, fast);
    }
    EXPECT_FALSE(slow_fault);
    EXPECT_FALSE(fast_fault) << "150 ms is 150 ms whatever the update rate";
    EXPECT_EQ(slow.accum_ms, fast.accum_ms);
}

TEST(PNUGimbalC2BTrack, T4_AnIntermittentExcursionNeverAccumulates)
{
    TestBackend::TrackState st;
    bool faulted = false;
    for (uint32_t t = 0; t < 4000; t += 100) {
        faulted |= TestBackend::track_error_fault(0.0f, radians(5.0f), true, t, TOL, 200,
                                                   t, st);
        faulted |= TestBackend::track_error_fault(0.0f, radians(0.1f), true, t + 10, TOL,
                                                   200, t + 10, st);
    }
    EXPECT_FALSE(faulted) << "a transient that keeps clearing is not a sustained error";
    EXPECT_EQ(0u, st.accum_ms);
}

TEST(PNUGimbalC2BTrack, T5_StaleFeedbackCannotCompleteTheDwell)
{
    TestBackend::TrackState st;
    TestBackend::track_error_fault(0.0f, radians(5.0f), true, 1, TOL, 200, 1000, st);
    TestBackend::track_error_fault(0.0f, radians(5.0f), true, 2, TOL, 200, 1050, st);
    EXPECT_EQ(50u, st.accum_ms);

    // A LONG GAP WITH NOTHING OBSERVED.  Ten seconds of it must add nothing, because
    // the axis was not being watched - that is the whole rule.
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), false, 2, TOL, 200,
                                                 11000, st));
    EXPECT_EQ(50u, st.accum_ms) << "unobserved time must not count";

    // and the first fresh sample after the gap restarts the interval rather than
    // charging the whole gap to it
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 3, TOL, 200,
                                                 11010, st));
    EXPECT_EQ(50u, st.accum_ms);
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 4, TOL, 200,
                                                 11060, st));
    EXPECT_EQ(100u, st.accum_ms);
}

TEST(PNUGimbalC2BTrack, T6_AGapDoesNotEraseARealSustainedError)
{
    TestBackend::TrackState st;
    uint32_t cnt = 0;
    for (uint32_t t = 1000; t <= 1150; t += 50) {
        TestBackend::track_error_fault(0.0f, radians(5.0f), true, ++cnt, TOL, 200, t, st);
    }
    EXPECT_EQ(150u, st.accum_ms);
    TestBackend::track_error_fault(0.0f, radians(5.0f), false, cnt, TOL, 200, 1200, st);
    TestBackend::track_error_fault(0.0f, radians(5.0f), true, ++cnt, TOL, 200, 1250, st);
    EXPECT_TRUE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, ++cnt, TOL, 200,
                                                1310, st))
        << "the error was there before the gap and after it";
}

TEST(PNUGimbalC2BTrack, T7_BothDirectionsAndTheBoundaryItself)
{
    TestBackend::TrackState pos, neg, edge;
    bool pf = false, nf = false, ef = false;
    for (uint32_t t = 0; t <= 400; t += 50) {
        pf |= TestBackend::track_error_fault(0.0f, radians(5.0f), true, t, TOL, 200, t, pos);
        nf |= TestBackend::track_error_fault(0.0f, radians(-5.0f), true, t, TOL, 200, t, neg);
        // EXACTLY at tolerance is inside it - the comparison is <=, so a boundary sample
        // is not a violation
        ef |= TestBackend::track_error_fault(0.0f, TOL, true, t, TOL, 200, t, edge);
    }
    EXPECT_TRUE(pf);
    EXPECT_TRUE(nf) << "a negative error is the same magnitude of failure";
    EXPECT_FALSE(ef) << "exactly at tolerance is in tolerance";
}

// ---- the 2026-12-17 split of the one tracking tolerance ---------------------
//
// It was ONE constant applied to all three axes alike: to the axis under a trajectory
// and to the two sitting at their stationary targets.  Raising it for bench tuning
// would therefore have raised the held axes' sustained-offset bound at the same time,
// which is exactly what must not happen.

TEST(PNUGimbalC2BTrack, T9_TheHeldAxisBoundIsUnchangedAtOneDegree)
{
    EXPECT_FLOAT_EQ(1.0f, AP_PNUGIMBAL_C2B_TRACK_TOL_DEG)
        << "the stationary bound is not part of the bench relaxation";
    EXPECT_FLOAT_EQ(3.0f, AP_PNUGIMBAL_C2B_MOVE_TOL_DEG);
    EXPECT_GT(AP_PNUGIMBAL_C2B_MOVE_TOL_DEG, AP_PNUGIMBAL_C2B_TRACK_TOL_DEG);
    // the DWELL is shared on purpose and is NOT relaxed: how far out of tolerance
    // counts has changed, how long it may stay there has not
    EXPECT_EQ(200U, AP_PNUGIMBAL_C2B_TRACK_DWELL_MS);
}

TEST(PNUGimbalC2BTrack, T10_TwoDegreesFaultsAHeldAxisAndNotAMovingOne)
{
    // 2.0 deg is between the two bounds, so it separates them in one comparison.
    const float held = radians(AP_PNUGIMBAL_C2B_TRACK_TOL_DEG);
    const float move = radians(AP_PNUGIMBAL_C2B_MOVE_TOL_DEG);
    TestBackend::TrackState a, b;
    bool held_fault = false, move_fault = false;
    for (uint32_t t = 0; t <= 600; t += 50) {
        held_fault |= TestBackend::track_error_fault(0.0f, radians(2.0f), true, t,
                                                     held, 200, t, a);
        move_fault |= TestBackend::track_error_fault(0.0f, radians(2.0f), true, t,
                                                     move, 200, t, b);
    }
    EXPECT_TRUE(held_fault)  << "a held axis 2 deg off target still faults";
    EXPECT_FALSE(move_fault) << "an axis following a trajectory does not";
}

TEST(PNUGimbalC2BTrack, T11_TheMovingBoundStillFaultsAboveItWithTheSameDwell)
{
    const float move = radians(AP_PNUGIMBAL_C2B_MOVE_TOL_DEG);
    // just inside 3.0 deg never faults, however long it lasts
    TestBackend::TrackState in;
    bool f_in = false;
    for (uint32_t t = 0; t <= 5000; t += 50) {
        f_in |= TestBackend::track_error_fault(0.0f, radians(2.95f), true, t, move,
                                               200, t, in);
    }
    EXPECT_FALSE(f_in);

    // exactly at it is inside it, as everywhere else in this helper
    TestBackend::TrackState edge;
    bool f_edge = false;
    for (uint32_t t = 0; t <= 1000; t += 50) {
        f_edge |= TestBackend::track_error_fault(0.0f, move, true, t, move, 200, t, edge);
    }
    EXPECT_FALSE(f_edge);

    // past it, the dwell is still 200 ms and not one tick longer
    TestBackend::TrackState out;
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(3.5f), true, 1, move,
                                                200, 1000, out));
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(3.5f), true, 2, move,
                                                200, 1100, out));
    EXPECT_TRUE(TestBackend::track_error_fault(0.0f, radians(3.5f), true, 3, move,
                                               200, 1200, out));

    // and a transient that clears inside the dwell still does not fault
    TestBackend::TrackState tr;
    bool f_tr = false;
    for (uint32_t t = 0; t <= 2000; t += 50) {
        const float err = ((t % 500) < 100) ? radians(4.0f) : radians(0.1f);
        f_tr |= TestBackend::track_error_fault(0.0f, err, true, t, move, 200, t, tr);
    }
    EXPECT_FALSE(f_tr);
}

TEST(PNUGimbalC2BTrack, T8_NonFiniteInputIsNotATrackingError)
{
    TestBackend::TrackState st;
    const float nan_f = NAN;
    for (uint32_t t = 0; t <= 2000; t += 50) {
        EXPECT_FALSE(TestBackend::track_error_fault(0.0f, nan_f, true, t, TOL, 200, t, st));
    }
    EXPECT_EQ(0u, st.accum_ms) << "a broken input must not fault the axis";
}

TEST(PNUGimbalC2BTrack, T9_TheMillisecondCounterWrapping)
{
    TestBackend::TrackState st;
    const uint32_t near_top = 0xFFFFFF00UL;        // 256 ms before the uint32 wrap
    TestBackend::track_error_fault(0.0f, radians(5.0f), true, 1, TOL, 200, near_top, st);
    TestBackend::track_error_fault(0.0f, radians(5.0f), true, 2, TOL, 200, near_top + 100,
                                   st);
    EXPECT_EQ(100u, st.accum_ms);
    // ACROSS THE WRAP.  Unsigned subtraction is exact modulo 2^32, so this needs no
    // special case - but it needs a test, because a signed or float clock would give a
    // 49-day interval here and fault the axis instantly.
    EXPECT_TRUE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 3, TOL, 200,
                                               near_top + 350, st));
    EXPECT_EQ(350u, st.accum_ms) << "250 ms more, not 4.29e9";
}

TEST(PNUGimbalC2BTrack, T10_TheSameInstantTwiceAddsNothing)
{
    TestBackend::TrackState st;
    TestBackend::track_error_fault(0.0f, radians(5.0f), true, 1, TOL, 200, 1000, st);
    for (uint8_t i = 0; i < 50; i++) {
        // the driver can tick more than once inside one millisecond
        EXPECT_FALSE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 1, TOL,
                                                     200, 1000, st));
    }
    EXPECT_EQ(0u, st.accum_ms) << "no time passed, so no time may be charged";
}

// ---------------------------------------------------------------------------
// A28.7.  WHICH INTERVAL THE RELAXED BOUND BELONGS TO.
//
// The first cut selected it with the same flag that suppresses the dwell-free hold
// check.  That flag covers the settle window as well as the move - it has to, because
// the command snaps to zero while the axis is still travelling - and it is set from the
// profile phase without consulting the output gate, so a DRY RUN got the wider bound
// while commanding its "moving" axis to hold exactly zero.  The two intervals are now
// separate: moving[] is the trajectory-or-settle interval, relaxed[] is the interval in
// which a trajectory is ACTUALLY EXECUTING, and only the latter widens the bound.

TEST(PNUGimbalC2BTrack, T17_ChangingTheBoundRestartsTheDwellRatherThanInheritingIt)
{
    // Crossing from the wide bound to the narrow one with a standing error must not
    // complete a dwell that was never served at the narrow bound.
    const float held = radians(AP_PNUGIMBAL_C2B_TRACK_TOL_DEG);
    const float move = radians(AP_PNUGIMBAL_C2B_MOVE_TOL_DEG);
    const float err  = radians(2.0f);          // between the two bounds
    TestBackend::TrackState st;

    // 1 s inside the wide bound: nothing accumulates, because 2.0 <= 3.0
    for (uint32_t t = 0; t <= 1000; t += 50) {
        ASSERT_FALSE(TestBackend::track_error_fault(0.0f, err, true, t, move, 200, t, st));
    }
    EXPECT_EQ(0U, st.accum_ms);

    // now the bound narrows with the SAME error standing: it must serve a fresh dwell
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, err, true, 100, held, 200, 1050, st))
        << "the first narrow-bound sample arms, it does not fault";
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, err, true, 101, held, 200, 1150, st));
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, err, true, 102, held, 200, 1240, st));
    EXPECT_TRUE(TestBackend::track_error_fault(0.0f, err, true, 103, held, 200, 1260, st))
        << "and then it faults, 200 ms after the bound narrowed";

    // and the other way: a partial dwell at the narrow bound is cleared by widening it
    TestBackend::TrackState st2;
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, err, true, 1, held, 200, 0, st2));
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, err, true, 2, held, 200, 150, st2));
    EXPECT_GT(st2.accum_ms, 0U);
    EXPECT_FALSE(TestBackend::track_error_fault(0.0f, err, true, 3, move, 200, 200, st2));
    EXPECT_EQ(0U, st2.accum_ms) << "inside the wider bound, the partial dwell is gone";
}

TEST(PNUGimbalC2BTrack, T11_OneSampleCannotCompleteADwellHoweverOftenItIsRead)
{
    // THE STAGE 2 LIMITATION, NOW CLOSED.  A sample stays fresh for as long as the
    // freshness bound allows, so the driver re-reads it on several consecutive ticks.
    // Until the frame counter was passed in, each of those ticks was charged, and ONE
    // measurement could complete any dwell shorter than the freshness bound.
    //
    // Here the clock advances through a 30 ms dwell while frame_cnt never does.
    TestBackend::TrackState st;
    bool faulted = false;
    for (uint32_t t = 0; t <= 500; t += 10) {
        faulted |= TestBackend::track_error_fault(0.0f, radians(5.0f), true, 7, TOL, 30,
                                                   t, st);
    }
    EXPECT_FALSE(faulted) << "half a second of ticks, one measurement, no evidence";
    EXPECT_EQ(0u, st.accum_ms);

    // the very next DISTINCT sample is what lets the interval close
    EXPECT_TRUE(TestBackend::track_error_fault(0.0f, radians(5.0f), true, 8, TOL, 30,
                                               510, st));
}

TEST(PNUGimbalC2BTrack, T12_SlowFeedbackUnderAFastTickAccumulatesOnlyRealEvidence)
{
    // 400 Hz of supervision over 100 Hz of feedback: four ticks per sample.  What
    // accumulates is the elapsed time between DISTINCT samples, so the dwell completes
    // on the same wall clock as it would at any other tick rate.
    TestBackend::TrackState st;
    bool faulted = false;
    uint32_t fault_at = 0;
    for (uint32_t t = 0; t <= 400; t += 2.5f) {
        const uint32_t cnt = t / 10;            // a new sample every 10 ms
        if (TestBackend::track_error_fault(0.0f, radians(5.0f), true, cnt, TOL, 200, t,
                                           st) && !faulted) {
            faulted = true;
            fault_at = t;
        }
    }
    ASSERT_TRUE(faulted);
    EXPECT_GE(fault_at, 200u) << "the dwell may not complete early";
    EXPECT_LE(fault_at, 225u) << "nor unreasonably late";
}

// ---- 2B unexpected movement ------------------------------------------------

TEST(PNUGimbalC2BMove, U1_MovingWhileHoldingAStationaryTarget)
{
    const float hold = radians(0.5f), dir = radians(0.25f), over = radians(0.5f);
    // THE TARGET IS NONZERO, which is the case the C2-A watchdog cannot serve: it
    // measures absolute displacement from 0.0, so a correctly held 5 deg target would
    // read as a 5 deg fault.
    EXPECT_EQ(TestBackend::MoveVerdict::OK,
              TestBackend::move_judge(radians(5.0f), radians(5.0f), radians(5.1f),
                                      radians(5.1f), radians(5.0f), true, false,
                                      hold, dir, over));
    EXPECT_EQ(TestBackend::MoveVerdict::HOLD_MOVED,
              TestBackend::move_judge(radians(5.0f), radians(5.0f), radians(6.0f),
                                      radians(5.1f), radians(5.0f), true, false,
                                      hold, dir, over));
}

TEST(PNUGimbalC2BMove, U2_MovementAgainstTheCommandedDirection)
{
    const float hold = radians(0.5f), dir = radians(0.25f), over = radians(10.0f);
    // commanded forward, measured went backward
    EXPECT_EQ(TestBackend::MoveVerdict::WRONG_WAY,
              TestBackend::move_judge(radians(2.0f), radians(1.0f), radians(0.0f),
                                      radians(1.0f), radians(5.0f), true, true,
                                      hold, dir, over));
    // commanded backward, measured went forward
    EXPECT_EQ(TestBackend::MoveVerdict::WRONG_WAY,
              TestBackend::move_judge(radians(1.0f), radians(2.0f), radians(2.0f),
                                      radians(1.0f), radians(-5.0f), true, true,
                                      hold, dir, over));
}

TEST(PNUGimbalC2BMove, U3_LagIsNotAWrongDirectionFault)
{
    const float hold = radians(0.5f), dir = radians(0.25f), over = radians(10.0f);
    // commanded forward, measured barely moved - a big lag, and 2A's business, not this
    // one's.  Collapsing the two would make every slow axis look like a runaway.
    EXPECT_EQ(TestBackend::MoveVerdict::OK,
              TestBackend::move_judge(radians(2.0f), radians(1.0f), radians(0.2f),
                                      radians(0.19f), radians(5.0f), true, true,
                                      hold, dir, over));
}

TEST(PNUGimbalC2BMove, U4_PastTheRequestedTarget)
{
    const float hold = radians(0.5f), dir = radians(0.25f), over = radians(0.5f);
    EXPECT_EQ(TestBackend::MoveVerdict::OK,
              TestBackend::move_judge(radians(5.0f), radians(4.0f), radians(5.3f),
                                      radians(4.9f), radians(5.0f), true, true,
                                      hold, dir, over))
        << "inside the overshoot margin";
    EXPECT_EQ(TestBackend::MoveVerdict::OVERRUN,
              TestBackend::move_judge(radians(5.0f), radians(4.0f), radians(6.0f),
                                      radians(4.9f), radians(5.0f), true, true,
                                      hold, dir, over));
}

TEST(PNUGimbalC2BMove, U5_StaleOrBrokenInputJudgesNothing)
{
    const float hold = radians(0.5f), dir = radians(0.25f), over = radians(0.5f);
    EXPECT_EQ(TestBackend::MoveVerdict::OK,
              TestBackend::move_judge(0.0f, 0.0f, radians(90.0f), 0.0f, 0.0f, false,
                                      false, hold, dir, over))
        << "a stale sample is the freshness rule's business, not this one's";
    EXPECT_EQ(TestBackend::MoveVerdict::OK,
              TestBackend::move_judge(0.0f, 0.0f, NAN, 0.0f, 0.0f, true, false,
                                      hold, dir, over));
}

// ---- 2C feedback freshness -------------------------------------------------

TEST(PNUGimbalC2BFresh, F1_AllThreeConditionsAreRequired)
{
    EXPECT_TRUE(TestBackend::fb_fresh_enough(true, true, 10, 50));
    EXPECT_FALSE(TestBackend::fb_fresh_enough(false, true, 10, 50)) << "link";
    EXPECT_FALSE(TestBackend::fb_fresh_enough(true, false, 10, 50)) << "drive says disabled";
    EXPECT_FALSE(TestBackend::fb_fresh_enough(true, true, 51, 50)) << "too old";
    EXPECT_TRUE(TestBackend::fb_fresh_enough(true, true, 50, 50)) << "exactly at the bound";
}

TEST(PNUGimbalC2BFresh, F2_TheC2BBoundIsNotAttFresh)
{
    // The two are different quantities at different interfaces and neither may be set
    // from the other.  Pinned so a future edit that unifies them has to argue for it.
    EXPECT_NE(40u, (unsigned)AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS);
    // And Yaw's worst measured P4 gap does not pass it - which is the open question,
    // recorded rather than tuned away.
    EXPECT_FALSE(TestBackend::fb_fresh_enough(true, true, 110, AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS));
}

// ---- 2D envelope -----------------------------------------------------------

TEST(PNUGimbalC2BEnv, E1_InsideOutsideAndBothBoundaries)
{
    const float z = 0.0f, env = radians(2.0f);
    EXPECT_TRUE(TestBackend::envelope_ok(radians(1.0f), z, env));
    EXPECT_TRUE(TestBackend::envelope_ok(radians(-1.0f), z, env));
    EXPECT_TRUE(TestBackend::envelope_ok(radians(2.0f), z, env)) << "the boundary is inside";
    EXPECT_TRUE(TestBackend::envelope_ok(radians(-2.0f), z, env));
    EXPECT_FALSE(TestBackend::envelope_ok(radians(2.1f), z, env));
    EXPECT_FALSE(TestBackend::envelope_ok(radians(-2.1f), z, env));
}

TEST(PNUGimbalC2BEnv, E2_MeasuredFromTheSessionZeroNotFromAbsoluteZero)
{
    const float z = radians(10.0f), env = radians(2.0f);
    EXPECT_TRUE(TestBackend::envelope_ok(radians(11.0f), z, env));
    EXPECT_FALSE(TestBackend::envelope_ok(radians(0.0f), z, env))
        << "absolute zero is 10 deg away from this session's reference";
}

TEST(PNUGimbalC2BEnv, E3_NonFiniteIsRejectedBeforeComparing)
{
    EXPECT_FALSE(TestBackend::envelope_ok(NAN, 0.0f, radians(2.0f)));
    EXPECT_FALSE(TestBackend::envelope_ok(INFINITY, 0.0f, radians(2.0f)));
    EXPECT_FALSE(TestBackend::envelope_ok(0.0f, NAN, radians(2.0f)));
    EXPECT_FALSE(TestBackend::envelope_ok(0.0f, 0.0f, NAN));
}

// ---- 2E oscillation --------------------------------------------------------

namespace {
// Feed a scripted error sequence and return the worst verdict seen.
TestBackend::OscVerdict run_osc(const float *err_deg, unsigned n, uint32_t step_ms = 20,
                                bool fresh = true)
{
    TestBackend::OscState st;
    TestBackend::OscVerdict worst = TestBackend::OscVerdict::QUIET;
    for (unsigned i = 0; i < n; i++) {
        const TestBackend::OscVerdict v =
            TestBackend::osc_judge(radians(err_deg[i]), fresh, radians(0.05f), 4, 2000,
                                   1.2f, 3, i * step_ms, st);
        if (v > worst) {
            worst = v;
        }
    }
    return worst;
}
}  // namespace

TEST(PNUGimbalC2BOsc, O1_StationaryWithNoiseIsQuiet)
{
    // the P4 noise floor: worst-axis RMS 0.012713 deg, well inside a 0.05 deg deadband
    float seq[200];
    for (unsigned i = 0; i < 200; i++) {
        seq[i] = (i % 2) ? 0.013f : -0.013f;     // every sample reverses, and none counts
    }
    EXPECT_EQ(TestBackend::OscVerdict::QUIET, run_osc(seq, 200))
        << "quantisation must not manufacture reversals";
}

TEST(PNUGimbalC2BOsc, O2_OneTransientIsNotOscillation)
{
    const float seq[] = {0.0f, 0.0f, 3.0f, 3.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    EXPECT_EQ(TestBackend::OscVerdict::QUIET, run_osc(seq, 10))
        << "one excursion is one half cycle";
}

TEST(PNUGimbalC2BOsc, O3_ADampedResponseIsNotGrowing)
{
    const float seq[] = {2.0f, -1.6f, 1.2f, -0.9f, 0.6f, -0.4f, 0.3f, -0.2f};
    const TestBackend::OscVerdict v = run_osc(seq, 8);
    EXPECT_EQ(TestBackend::OscVerdict::OSCILLATING, v)
        << "it IS oscillating - and it is decaying, which is the distinction that matters";
}

TEST(PNUGimbalC2BOsc, O4_SustainedOscillationIsSeenAndNotCalledGrowing)
{
    float seq[40];
    for (unsigned i = 0; i < 40; i++) {
        seq[i] = (i % 2) ? 1.0f : -1.0f;
    }
    EXPECT_EQ(TestBackend::OscVerdict::OSCILLATING, run_osc(seq, 40));
}

TEST(PNUGimbalC2BOsc, O5_GrowingOscillationIsDistinguished)
{
    // THE 2026-12-14 SHAPE: it starts small enough to look settled and grows.  A
    // peak-error threshold answers "no" until the amplitude is already a problem.
    float seq[24];
    float amp = 0.2f;
    for (unsigned i = 0; i < 24; i++) {
        seq[i] = (i % 2) ? amp : -amp;
        amp *= 1.35f;
    }
    EXPECT_EQ(TestBackend::OscVerdict::GROWING, run_osc(seq, 24));
}

TEST(PNUGimbalC2BOsc, O6_SlowIntendedMovementIsQuiet)
{
    // a steady lag during a commanded move: large, one-signed, no reversals at all
    float seq[100];
    for (unsigned i = 0; i < 100; i++) {
        seq[i] = 0.5f + (float)i * 0.01f;
    }
    EXPECT_EQ(TestBackend::OscVerdict::QUIET, run_osc(seq, 100))
        << "a one-signed error is not oscillation however large it gets";
}

TEST(PNUGimbalC2BOsc, O7_StaleSamplesAreSkippedNotCounted)
{
    float seq[40];
    for (unsigned i = 0; i < 40; i++) {
        seq[i] = (i % 2) ? 1.0f : -1.0f;
    }
    EXPECT_EQ(TestBackend::OscVerdict::QUIET, run_osc(seq, 40, 20, false))
        << "a gap is not a reversal";
}

TEST(PNUGimbalC2BOsc, O8_TheWindowIsTimeBasedSoSparseReversalsDoNotAccumulate)
{
    TestBackend::OscState st;
    TestBackend::OscVerdict worst = TestBackend::OscVerdict::QUIET;
    // four reversals, but spread over 12 s with a 2 s window - each one lands in a fresh
    // window and the count never builds
    for (unsigned i = 0; i < 12; i++) {
        const TestBackend::OscVerdict v =
            TestBackend::osc_judge(radians((i % 2) ? 1.0f : -1.0f), true, radians(0.05f),
                                   4, 2000, 1.2f, 3, i * 3000, st);
        if (v > worst) {
            worst = v;
        }
    }
    EXPECT_EQ(TestBackend::OscVerdict::QUIET, worst);
}

// ---- 2F effort against motion ----------------------------------------------

TEST(PNUGimbalC2BEffort, X1_EffortWithMotionIsNormal)
{
    TestBackend::EffortState st;
    bool f = false;
    for (uint32_t t = 0; t <= 5000; t += 20) {
        f |= TestBackend::effort_stall(0.5f, radians(0.5f), true, 0.1f, radians(0.01f),
                                       500, t, st);
    }
    EXPECT_FALSE(f) << "an axis doing work and moving is an axis working";
}

TEST(PNUGimbalC2BEffort, X2_MotionWithoutEffortIsNormal)
{
    TestBackend::EffortState st;
    bool f = false;
    for (uint32_t t = 0; t <= 5000; t += 20) {
        f |= TestBackend::effort_stall(0.0f, radians(0.0f), true, 0.1f, radians(0.01f),
                                       500, t, st);
    }
    EXPECT_FALSE(f) << "a still axis reporting no torque is holding nothing";
}

TEST(PNUGimbalC2BEffort, X3_SustainedEffortWithoutMotionIsTheStallShape)
{
    TestBackend::EffortState st;
    bool f = false;
    for (uint32_t t = 0; t <= 600; t += 20) {
        f |= TestBackend::effort_stall(0.5f, 0.0f, true, 0.1f, radians(0.01f), 500, t, st);
    }
    EXPECT_TRUE(f);
}

TEST(PNUGimbalC2BEffort, X4_TheDwellRejectsABriefStall)
{
    TestBackend::EffortState st;
    bool f = false;
    for (uint32_t t = 0; t <= 300; t += 20) {
        f |= TestBackend::effort_stall(0.5f, 0.0f, true, 0.1f, radians(0.01f), 500, t, st);
    }
    EXPECT_FALSE(f) << "300 ms of effort against a stop is deceleration, not a stall";
}

TEST(PNUGimbalC2BEffort, X5_StaleFeedbackCannotCompleteIt)
{
    TestBackend::EffortState st;
    TestBackend::effort_stall(0.5f, 0.0f, true, 0.1f, radians(0.01f), 500, 0, st);
    TestBackend::effort_stall(0.5f, 0.0f, true, 0.1f, radians(0.01f), 500, 20, st);
    EXPECT_FALSE(TestBackend::effort_stall(0.5f, 0.0f, false, 0.1f, radians(0.01f),
                                           500, 10000, st));
    EXPECT_FALSE(TestBackend::effort_stall(0.5f, 0.0f, true, 0.1f, radians(0.01f),
                                           500, 10020, st))
        << "the unobserved interval must not count";
}

TEST(PNUGimbalC2BEffort, X6_NothingCallsIt)
{
    // THE POINT OF THIS TEST IS THE ABSENCE.  effort_stall() is detection, it is tested,
    // and it is deliberately NOT wired into any production path, because choosing a
    // torque floor would mean inventing one: TMAX is a feedback encoding range and no
    // bench measurement of reported torque exists.  GIMBAL-006 stays open.
    //
    // There is no production constant for either floor, and that absence is the
    // mechanism - a wired-in check would need one.
#ifdef AP_PNUGIMBAL_C2B_TORQUE_FLOOR_NM
    FAIL() << "a torque floor was defined - that is a hardware number nobody has measured";
#endif
    SUCCEED();
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C2-B : the TEMPORARY fixed bench profile.
//
// The generator is a clock-driven function from (time, SLEW) to three angles and holds
// no reference to the backend, so all of this runs without a bench build.
// ---------------------------------------------------------------------------

using Bench = AP_PNUGimbal_BenchProfile;

namespace {
// Run a profile to completion at `step_ms` and collect what it commanded.
struct Trace {
    float    peak[AP_PNUGIMBAL_NUM_AXES] = {};
    float    trough[AP_PNUGIMBAL_NUM_AXES] = {};
    float    last[AP_PNUGIMBAL_NUM_AXES] = {};
    uint8_t  order[AP_PNUGIMBAL_NUM_AXES] = {255, 255, 255};
    uint8_t  moved = 0;         // how many axes were ever commanded nonzero
    uint8_t  simultaneous = 0;  // ticks with more than one axis nonzero
    uint32_t move_ms[AP_PNUGIMBAL_NUM_AXES] = {};
    uint32_t total_ms = 0;
    uint16_t crossings[AP_PNUGIMBAL_NUM_AXES] = {};   // rising |cmd| through A/2: one per cycle
    float    worst_rate[AP_PNUGIMBAL_NUM_AXES] = {};  // deg/s, discrete
    bool     done = false;
};

Trace run_profile(float slew_degs, float env_deg, uint32_t step_ms = 10,
                  uint32_t limit_ms = 900000)
{
    Trace tr;
    Bench b;
    const char *why = nullptr;
    if (!b.start(0, slew_degs, env_deg, why)) {
        return tr;
    }
    float prev[AP_PNUGIMBAL_NUM_AXES] = {};
    const float dt = (float)step_ms * 1.0e-3f;
    for (uint32_t t = 0; t < limit_ms; t += step_ms) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        const Bench::Phase p = b.update(t, cmd, true);
        uint8_t nonzero = 0;
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            tr.last[a] = cmd[a];
            if (cmd[a] > tr.peak[a]) { tr.peak[a] = cmd[a]; }
            if (cmd[a] < tr.trough[a]) { tr.trough[a] = cmd[a]; }
            if (!is_zero(cmd[a])) {
                nonzero++;
                tr.move_ms[a] += step_ms;
                bool seen = false;
                for (uint8_t i = 0; i < AP_PNUGIMBAL_NUM_AXES; i++) {
                    if (tr.order[i] == a) { seen = true; }
                }
                if (!seen) { tr.order[tr.moved++] = a; }
            }
            // ONE PER CYCLE.  The offset cosine never changes sign, so counting sign
            // crossings - which is what this did for the centred sine - would count
            // nothing at all.  A rising crossing of half amplitude happens exactly
            // once per cycle and is just as sharp a test of the cycle count.
            if ((fabsf(prev[a]) < Bench::HALF_AMP_DEG) &&
                (fabsf(cmd[a]) >= Bench::HALF_AMP_DEG)) { tr.crossings[a]++; }
            const float rate = (cmd[a] - prev[a]) / dt;
            if (fabsf(rate) > tr.worst_rate[a]) { tr.worst_rate[a] = fabsf(rate); }
            prev[a] = cmd[a];
        }
        if (nonzero > 1) { tr.simultaneous++; }
        if (p == Bench::Phase::DONE) {
            tr.done = true;
            tr.total_ms = t;
            break;
        }
    }
    return tr;
}
}  // namespace

TEST(PNUGimbalC2BTrack, T15_TheSettleWindowIsInsideMovingAndOutsideRelaxed)
{
    // The profile distinguishes them, and this is the fact the split rests on:
    // axis_under_trajectory() is true in SETTLING, and Phase::MOVING is not.
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 5.0f, 12.0f, why)) << (why ? why : "");

    float cmd[AP_PNUGIMBAL_NUM_AXES];
    uint32_t moving_ms = 0, settling_ms = 0;
    bool saw_settling_under_trajectory = false;
    // the MOVE is CYCLES periods long, not one - this must cover the whole of it and
    // then the settle window that follows, in whichever profile is compiled
    const uint32_t move_ms = (uint32_t)(Bench::period_s(5.0f) * 1000.0f) * Bench::CYCLES;

    for (uint32_t t = 0; t <= move_ms + Bench::SETTLE_MS + 500; t += 10) {
        const Bench::Phase p = b.update(t, cmd, true);
        if (p == Bench::Phase::MOVING)   { moving_ms += 10; }
        if (p == Bench::Phase::SETTLING) {
            settling_ms += 10;
            // the axis is STILL under trajectory supervision here - the hold check must
            // stay suppressed - but a trajectory is no longer executing on it
            if (b.axis_under_trajectory()) { saw_settling_under_trajectory = true; }
        }
    }
    EXPECT_GT(moving_ms, 0U);
    EXPECT_GT(settling_ms, 0U);
    EXPECT_TRUE(saw_settling_under_trajectory)
        << "settling must remain under trajectory supervision";
    // the relaxed interval is a STRICT subset: it excludes every millisecond of settling
    EXPECT_LT(moving_ms, moving_ms + settling_ms);
}

TEST(PNUGimbalC2BTrack, T16_AReversalInsideTheMoveIsStillInsideTheRelaxedInterval)
{
    // THE REASON THE SELECTOR READS THE STATE AND NOT THE COMMANDED RATE.  The offset
    // cosine is momentarily stationary at its reversal, which is the moment a lagging
    // axis is furthest behind - precisely where the allowance must not evaporate.
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 5.0f, 12.0f, why)) << (why ? why : "");
    const float T = Bench::period_s(5.0f);
    const uint32_t half_ms = (uint32_t)(T * 500.0f);

    float cmd[AP_PNUGIMBAL_NUM_AXES];
    Bench::Phase at_reversal = Bench::Phase::IDLE;
    for (uint32_t t = 0; t <= half_ms; t += 10) {
        at_reversal = b.update(t, cmd, true);
    }
    // the command is at its extreme and momentarily stationary ...
    const float v = (Bench::command_deg(T * 0.5f + 0.001f, T, Bench::DIRECTION) -
                     Bench::command_deg(T * 0.5f, T, Bench::DIRECTION)) / 0.001f;
    EXPECT_NEAR(0.0f, v, 0.05f);
    EXPECT_NEAR(Bench::DIRECTION * Bench::AMPLITUDE_DEG,
                Bench::command_deg(T * 0.5f, T, Bench::DIRECTION), 0.01f);
    // ... and the phase is still MOVING, so relaxed[] is still set
    EXPECT_EQ(Bench::Phase::MOVING, at_reversal)
        << "a zero-velocity reversal is not the end of the trajectory";
}

TEST(PNUGimbalBench, B1_ThePeriodIsSetByTheExistingSlewParameter)
{
    // T = 2*pi*sqrt(A_pk*A_half)/SLEW = 0.70710678*T_old.  The reference values are the
    // operator's, from the 2026-12-17 revision.
    EXPECT_NEAR(22.214415f, Bench::period_s(2.0f),  1e-3f);
    EXPECT_NEAR(14.809610f, Bench::period_s(3.0f),  1e-3f);
    EXPECT_NEAR(8.885766f,  Bench::period_s(5.0f),  1e-4f);
    EXPECT_NEAR(4.442883f,  Bench::period_s(10.0f), 1e-4f);
    EXPECT_NEAR(2.221441f,  Bench::period_s(20.0f), 1e-4f);
    EXPECT_NEAR(1.480961f,  Bench::period_s(30.0f), 1e-4f);

    // and it is exactly 1/sqrt(2) of the old centred-sine period at every rate
    for (float slew : {2.0f, 3.0f, 5.0f, 10.0f, 20.0f, 30.0f}) {
        const float t_old = (float)M_2PI * Bench::AMPLITUDE_DEG / slew;
        EXPECT_NEAR(0.70710678f, Bench::period_s(slew) / t_old, 1e-5f) << "slew " << slew;
    }

    // a SLEW that cannot define a period yields 0, and start() refuses it
    EXPECT_FLOAT_EQ(0.0f, Bench::period_s(0.0f));
    EXPECT_FLOAT_EQ(0.0f, Bench::period_s(-5.0f));
    EXPECT_FLOAT_EQ(0.0f, Bench::period_s(NAN));
}

TEST(PNUGimbalBench, B1a_PeakAccelerationIsUnchangedFromTheOldWaveform)
{
    // THE WHOLE POINT OF THE PERIOD CHOICE.  alpha_new = A_half*w_new^2 must equal
    // alpha_old = SLEW^2/A_pk, which is what the drives were shown to follow.
    for (float slew : {2.0f, 3.0f, 5.0f, 10.0f, 20.0f, 30.0f}) {
        const float w_new = (float)M_2PI / Bench::period_s(slew);
        const float alpha_new = Bench::HALF_AMP_DEG * w_new * w_new;
        const float alpha_old = slew * slew / Bench::AMPLITUDE_DEG;
        EXPECT_NEAR(alpha_old, alpha_new, alpha_old * 1e-4f) << "slew " << slew;
        // and the peak RATE is 0.7071*SLEW, not SLEW - the sweep is gentler in rate
        const float v_new = Bench::HALF_AMP_DEG * w_new;
        EXPECT_NEAR(slew * 0.70710678f, v_new, slew * 1e-4f) << "slew " << slew;
    }
    // the operator's reference table
    EXPECT_NEAR(0.4f,  2.0f * 2.0f / 10.0f,   1e-5f);
    EXPECT_NEAR(2.5f,  5.0f * 5.0f / 10.0f,   1e-5f);
    EXPECT_NEAR(10.0f, 10.0f * 10.0f / 10.0f, 1e-5f);
}

TEST(PNUGimbalBench, B1b_TheWaveformIsTheOffsetCosineInBothDirections)
{
    const float T = Bench::period_s(5.0f);
    for (int8_t dir : {(int8_t)+1, (int8_t)-1}) {
        // starts at zero, and starts STATIONARY - which the centred sine did not
        EXPECT_FLOAT_EQ(0.0f, Bench::command_deg(0.0f, T, dir));
        const float v0 = (Bench::command_deg(0.001f, T, dir) -
                          Bench::command_deg(0.0f, T, dir)) / 0.001f;
        EXPECT_NEAR(0.0f, v0, 0.02f) << "dir " << (int)dir;
        // peak travel of exactly A at the half period, with the right sign
        EXPECT_NEAR((float)dir * Bench::AMPLITUDE_DEG,
                    Bench::command_deg(T * 0.5f, T, dir), 1e-3f);
        // back to zero, stationary again, at the end of each cycle
        for (uint8_t c = 1; c <= Bench::CYCLES; c++) {
            const float t = (float)c * T;
            EXPECT_NEAR(0.0f, Bench::command_deg(t, T, dir), 1e-3f);
            const float v = (Bench::command_deg(t + 0.001f, T, dir) -
                             Bench::command_deg(t - 0.001f, T, dir)) / 0.002f;
            EXPECT_NEAR(0.0f, v, 0.02f) << "dir " << (int)dir << " cycle " << (unsigned)c;
        }
        // and it NEVER crosses the far side of zero
        for (uint32_t i = 0; i <= 2000; i++) {
            const float v = Bench::command_deg(T * (float)i / 2000.0f, T, dir);
            if (dir > 0) {
                EXPECT_GE(v, -1e-4f);
                EXPECT_LE(v, Bench::AMPLITUDE_DEG + 1e-3f);
            } else {
                EXPECT_LE(v, 1e-4f);
                EXPECT_GE(v, -Bench::AMPLITUDE_DEG - 1e-3f);
            }
        }
    }
    // a period that cannot be used commands nothing rather than a NaN
    EXPECT_FLOAT_EQ(0.0f, Bench::command_deg(1.0f, 0.0f, +1));
    EXPECT_FLOAT_EQ(0.0f, Bench::command_deg(1.0f, NAN, +1));
    EXPECT_FLOAT_EQ(0.0f, Bench::command_deg(NAN, 1.0f, +1));
}

TEST(PNUGimbalBench, B2_PeakCommandRateAndAccelerationMatchTheTheory)
{
    const float rates[] = {2.0f, 5.0f, 10.0f, 20.0f, 30.0f};
    for (float slew : rates) {
        // 1 ms so the discrete difference reads the true peaks closely
        const Trace tr = run_profile(slew, 12.0f, 1);
        ASSERT_TRUE(tr.done) << "slew " << slew;
        const uint8_t a = Bench::order(0);
        EXPECT_NEAR(slew * 0.70710678f, tr.worst_rate[a], slew * 0.02f)
            << "peak command rate at SLEW " << slew;
        // THE ACCELERATION IS MEASURED OFF THE WAVEFORM, NOT OFF THE COMMAND STREAM.
        // A second difference of float32 positions at a 1 ms tick is dominated by
        // rounding - about 1e-6 deg of position error becomes order 1 deg/s/s - so
        // differencing the emitted commands measures the arithmetic, not the profile.
        // A central second difference in double does measure the profile, PROVIDED the
        // spacing is wide enough that float32 noise divided by h^2 stays small: at
        // T/2000 that quotient was still 4 % of the answer.  T/100 costs 8e-5 of
        // truncation error and suppresses the noise term a hundredfold.
        const double T = (double)Bench::period_s(slew);
        const double h = T / 100.0;
        double worst_acc = 0.0;
        for (uint32_t i = 10; i <= 1990; i++) {
            const double t = T * (double)i / 2000.0;
            const double a0 = ((double)Bench::command_deg((float)(t - h), (float)T, Bench::DIRECTION)
                               - 2.0 * (double)Bench::command_deg((float)t, (float)T, Bench::DIRECTION)
                               + (double)Bench::command_deg((float)(t + h), (float)T, Bench::DIRECTION))
                              / (h * h);
            if (fabs(a0) > worst_acc) { worst_acc = fabs(a0); }
        }
        const float alpha = slew * slew / Bench::AMPLITUDE_DEG;
        EXPECT_NEAR((double)alpha, worst_acc, (double)alpha * 0.01)
            << "peak command acceleration at SLEW " << slew;
    }
}

TEST(PNUGimbalBench, B3_StartsAtZeroReachesTenOneWayAndEndsExactlyAtZero)
{
    const Trace tr = run_profile(10.0f, 12.0f);
    ASSERT_TRUE(tr.done);
    // OVER THE SLOTS THE BUILT PROFILE RUNS, not over three axes.  Written this way so
    // the same assertions hold for the Roll-only variant without a second copy of them.
    for (uint8_t i = 0; i < Bench::SLOTS; i++) {
        const uint8_t a = Bench::order(i);
        // ONE SIDE OF ZERO ONLY.  The old centred sine went to both; this one travels
        // 0 -> +10 -> 0, or 0 -> -10 -> 0, and never reaches the other side at all.
        if (Bench::DIRECTION > 0) {
            EXPECT_NEAR(10.0f, tr.peak[a], 0.05f) << "axis " << (unsigned)a;
            EXPECT_FLOAT_EQ(0.0f, tr.trough[a])   << "axis " << (unsigned)a;
        } else {
            EXPECT_NEAR(-10.0f, tr.trough[a], 0.05f) << "axis " << (unsigned)a;
            EXPECT_FLOAT_EQ(0.0f, tr.peak[a])        << "axis " << (unsigned)a;
        }
        // EXACTLY zero, not nearly zero.  1-cos(2*pi*CYCLES) is not 0.0f in float
        // arithmetic, so the end of the profile is written rather than evaluated.
        EXPECT_FLOAT_EQ(0.0f, tr.last[a]) << "axis " << (unsigned)a;
    }
    // every axis ends at exactly zero, including any the profile never moved
    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        EXPECT_FLOAT_EQ(0.0f, tr.last[a]) << "axis " << (unsigned)a;
    }
}

TEST(PNUGimbalBench, B4_ExactlyTwoCyclesAndNoExtraOne)
{
    const Trace tr = run_profile(10.0f, 12.0f, 5);
    ASSERT_TRUE(tr.done);
    // N full cycles of the offset cosine rise through half amplitude exactly N times.
    // One more cycle would add one more.
    const int expect_crossings = (int)Bench::CYCLES;
    const float expect_ms = (float)Bench::CYCLES * Bench::period_s(10.0f) * 1000.0f;
    for (uint8_t i = 0; i < Bench::SLOTS; i++) {
        const uint8_t a = Bench::order(i);
        EXPECT_EQ(expect_crossings, tr.crossings[a]) << "axis " << (unsigned)a;
        EXPECT_NEAR(expect_ms, (float)tr.move_ms[a], 60.0f) << "axis " << (unsigned)a;
    }
}

TEST(PNUGimbalBench, B5_RollThenYawThenPitchOneAtATime)
{
    const Trace tr = run_profile(10.0f, 12.0f);
    ASSERT_TRUE(tr.done);
    EXPECT_EQ((int)Bench::SLOTS, tr.moved);
    for (uint8_t i = 0; i < Bench::SLOTS; i++) {
        EXPECT_EQ(Bench::order(i), tr.order[i]) << "slot " << (unsigned)i;
    }
    // THE FIRST SLOT IS WHAT THE BUILT PROFILE SAYS IT IS.  In the three-axis and
    // Roll-only builds that is Roll - the Roll-only variant being this same table stopped
    // after one slot rather than a second ordering - and in a Yaw-only or Pitch-only
    // build it is that axis.  Asserting against order(0) is what makes this one test
    // cover every profile instead of only the two that start with Roll.
    EXPECT_EQ(Bench::order(0), tr.order[0]);
    EXPECT_EQ(0, tr.simultaneous) << "no tick may command two axes away from zero";
}

TEST(PNUGimbalBench, B6_InactiveAxesAreHeldAtExactlyZeroThroughout)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 10.0f, 12.0f, why));
    for (uint32_t t = 0; t < 60000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        const Bench::Phase p = b.update(t, cmd, true);
        const uint8_t active = b.active_axis();
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            if ((a != active) || (p != Bench::Phase::MOVING)) {
                ASSERT_FLOAT_EQ(0.0f, cmd[a])
                    << "axis " << (unsigned)a << " at " << t << " ms";
            }
        }
        if (p == Bench::Phase::DONE) { break; }
    }
}

TEST(PNUGimbalBench, B7_SchedulerJitterDoesNotDistortTheWaveform)
{
    // The command is a function of ABSOLUTE elapsed time, not an integration of steps,
    // so an irregular tick changes when it is sampled and not what it is.
    Bench even, jittery;
    const char *why = nullptr;
    ASSERT_TRUE(even.start(0, 10.0f, 12.0f, why));
    ASSERT_TRUE(jittery.start(0, 10.0f, 12.0f, why));
    uint32_t t = 0;
    uint32_t seed = 12345;
    for (uint8_t i = 0; i < 200; i++) {
        seed = seed * 1103515245u + 12345u;
        t += 2 + (seed >> 24) % 40;         // 2 to 41 ms, wildly uneven
        float a[AP_PNUGIMBAL_NUM_AXES], b[AP_PNUGIMBAL_NUM_AXES];
        even.update(t, a, true);
        jittery.update(t, b, true);
        for (uint8_t ax = 0; ax < AP_PNUGIMBAL_NUM_AXES; ax++) {
            ASSERT_FLOAT_EQ(a[ax], b[ax]);
        }
        // and it matches the closed form at that instant
        if (t < (uint32_t)(2.0f * even.period() * 1000.0f)) {
            const float want = Bench::command_deg((float)t * 1.0e-3f, even.period(),
                                                  Bench::DIRECTION);
            ASSERT_NEAR(want, a[Bench::order(0)], 1e-4f) << "at " << t << " ms";
        }
    }
}

TEST(PNUGimbalBench, B8_SequenceDurationIsThreeAxesOfTwoCyclesPlusSettling)
{
    const float rates[] = {2.0f, 5.0f, 10.0f, 20.0f, 30.0f};
    for (float slew : rates) {
        const Trace tr = run_profile(slew, 12.0f, 10);
        ASSERT_TRUE(tr.done) << "slew " << slew;
        const float per_axis = (float)Bench::CYCLES * Bench::period_s(slew) * 1000.0f
                               + Bench::SETTLE_MS;
        EXPECT_NEAR((float)Bench::SLOTS * per_axis, (float)tr.total_ms, 100.0f)
            << "slew " << slew;
    }
}

TEST(PNUGimbalBench, B9_CompletionIsFinalAndNothingRestartsIt)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    uint32_t t = 0;
    for (; t < 200000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        if (b.update(t, cmd, true) == Bench::Phase::DONE) { break; }
    }
    ASSERT_EQ(Bench::Phase::DONE, b.phase());

    // a long time later, still done and still commanding exactly zero
    for (uint32_t u = t; u < t + 600000; u += 1000) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        ASSERT_EQ(Bench::Phase::DONE, b.update(u, cmd, true));
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            ASSERT_FLOAT_EQ(0.0f, cmd[a]);
        }
    }
    // and it cannot be re-armed
    EXPECT_FALSE(b.start(t + 700000, 30.0f, 12.0f, why));
    EXPECT_STREQ("already run this session", why);
}

// ---------------------------------------------------------------------------
// settle_dwell_ok() - the verdict the gate reads.  Continuous, fresh, distinct samples.
// ---------------------------------------------------------------------------

using TS = TestBackend::TrackState;
using Settle = TestBackend::Settle;

static const float  SETTLE_TOL  = radians(AP_PNUGIMBAL_C2B_HOLD_TOL_DEG);
static const uint32_t SETTLE_DW = AP_PNUGIMBAL_C2B_TRACK_DWELL_MS;
static const uint32_t SETTLE_WIN = 2000U;      // AP_PNUGimbal_BenchProfile::SETTLE_MS

// in the band, fresh, distinct samples: settled once the dwell has elapsed and not before
TEST(PNUGimbalSettle, S1_ContinuousInBandSettlesAfterTheDwell)
{
    TS st;
    uint32_t cnt = 0;
    Settle v = Settle::WAITING;
    for (uint32_t t = 1000; t <= 1000 + SETTLE_DW + 50; t += 10) {
        v = TestBackend::settle_judge(0.0f, 0.0f, true, ++cnt, SETTLE_TOL, SETTLE_DW, t, st);
        if (t < 1000 + SETTLE_DW) {
            EXPECT_EQ(Settle::WAITING, v) << "settled early at t=" << t;
        }
    }
    EXPECT_EQ(Settle::SETTLED, v);
}

// (c) A TRANSIENT CROSSING IS NOT SETTLING.  A sine returning to zero passes through its
// target at speed, so a momentary in-band reading is what an UNSETTLED axis looks like.
TEST(PNUGimbalSettle, S2_ATransientCrossingNeverSettles)
{
    TS st;
    uint32_t cnt = 0;
    const float out = radians(2.0f);     // well outside the band
    for (uint32_t t = 1000; t < 5000; t += 10) {
        // 50 ms inside the band, then 50 ms outside, repeatedly - never a continuous run
        const bool inside = (((t - 1000) / 50) % 2) == 0;
        const Settle v = TestBackend::settle_judge(inside ? 0.0f : out, 0.0f, true, ++cnt,
                                                   SETTLE_TOL, SETTLE_DW, t, st);
        ASSERT_NE(Settle::SETTLED, v) << "an interrupted run settled at t=" << t;
    }
}

// and one single in-band sample among violations certainly does not
TEST(PNUGimbalSettle, S3_OneInBandSampleDoesNotSettle)
{
    TS st;
    uint32_t cnt = 0;
    const float out = radians(2.0f);
    for (uint32_t t = 1000; t < 3000; t += 10) {
        const bool inside = (t == 2000);
        EXPECT_NE(Settle::SETTLED,
                  TestBackend::settle_judge(inside ? 0.0f : out, 0.0f, true, ++cnt,
                                            SETTLE_TOL, SETTLE_DW, t, st));
    }
}

// (d) A FEEDBACK BREAK CLEARS THE DWELL.  Continuous settling cannot be assembled from
// fragments separated by intervals in which the axis was not observed, so an almost
// complete run that is interrupted must start again - it does not resume.
TEST(PNUGimbalSettle, S4_AStaleGapClearsTheDwellRatherThanPausingIt)
{
    TS st;
    uint32_t cnt = 0;
    // run the dwell to one sample short of complete
    for (uint32_t t = 1000; t < 1000 + SETTLE_DW; t += 10) {
        ASSERT_EQ(Settle::WAITING,
                  TestBackend::settle_judge(0.0f, 0.0f, true, ++cnt, SETTLE_TOL,
                                            SETTLE_DW, t, st));
    }
    ASSERT_GT(st.accum_ms, 0U);
    // ONE stale sample is enough to discard it
    EXPECT_EQ(Settle::NOT_FRESH,
              TestBackend::settle_judge(0.0f, 0.0f, false, cnt, SETTLE_TOL, SETTLE_DW,
                                        1200, st));
    EXPECT_EQ(0U, st.accum_ms) << "the interrupted run survived the gap";
    // and the axis must now earn a FULL dwell again, perfectly in the band throughout
    for (uint32_t t = 1210; t < 1210 + SETTLE_DW; t += 10) {
        EXPECT_EQ(Settle::WAITING,
                  TestBackend::settle_judge(0.0f, 0.0f, true, ++cnt, SETTLE_TOL,
                                            SETTLE_DW, t, st))
            << "the dwell resumed instead of restarting, at t=" << t;
    }
    EXPECT_EQ(Settle::SETTLED,
              TestBackend::settle_judge(0.0f, 0.0f, true, ++cnt, SETTLE_TOL, SETTLE_DW,
                                        1210 + SETTLE_DW, st));
}

// a gap no shorter than the window itself can never settle, however still the axis is
TEST(PNUGimbalSettle, S5_SustainedStalenessNeverSettles)
{
    TS st;
    uint32_t cnt = 0;
    for (uint32_t t = 1000; t < 1000 + SETTLE_WIN; t += 10) {
        ASSERT_EQ(Settle::NOT_FRESH,
                  TestBackend::settle_judge(0.0f, 0.0f, false, cnt, SETTLE_TOL,
                                            SETTLE_DW, t, st));
    }
    EXPECT_EQ(0U, st.accum_ms);
}

// the two failures are DISTINCT: off target is a measurement, stale is the lack of one
TEST(PNUGimbalSettle, S6_TheTwoFailuresAreReportedSeparately)
{
    TS st;
    EXPECT_EQ(Settle::OUT_OF_BAND,
              TestBackend::settle_judge(radians(2.0f), 0.0f, true, 1, SETTLE_TOL,
                                        SETTLE_DW, 1000, st));
    EXPECT_EQ(Settle::NOT_FRESH,
              TestBackend::settle_judge(radians(2.0f), 0.0f, false, 2, SETTLE_TOL,
                                        SETTLE_DW, 1010, st));
    // a stale sample is NOT_FRESH whatever the measurement says - it has not been judged
    EXPECT_EQ(Settle::NOT_FRESH,
              TestBackend::settle_judge(0.0f, 0.0f, false, 3, SETTLE_TOL, SETTLE_DW,
                                        1020, st));
}

// a single measurement re-read on many ticks cannot complete the dwell by itself
TEST(PNUGimbalSettle, S7_OneSampleReadRepeatedlyDoesNotSettle)
{
    TS st;
    for (uint32_t t = 1000; t < 3000; t += 10) {
        EXPECT_NE(Settle::SETTLED,
                  TestBackend::settle_judge(0.0f, 0.0f, true, 7U, SETTLE_TOL, SETTLE_DW,
                                            t, st))
            << "one sample settled at t=" << t;
    }
}

// a non-finite measurement is not evidence of settling, and clears what came before
TEST(PNUGimbalSettle, S8_NonFiniteClearsTheDwell)
{
    TS st;
    uint32_t cnt = 0;
    for (uint32_t t = 1000; t < 1000 + SETTLE_DW; t += 10) {
        TestBackend::settle_judge(0.0f, 0.0f, true, ++cnt, SETTLE_TOL, SETTLE_DW, t, st);
    }
    EXPECT_EQ(Settle::NOT_FRESH,
              TestBackend::settle_judge(nanf(""), 0.0f, true, ++cnt, SETTLE_TOL,
                                        SETTLE_DW, 1300, st));
    EXPECT_EQ(0U, st.accum_ms);
}

// the band is the existing stationary tolerance, and it is a BAND - just outside fails
TEST(PNUGimbalSettle, S9_JustOutsideTheToleranceDoesNotSettle)
{
    TS st;
    uint32_t cnt = 0;
    const float just_out = radians(AP_PNUGIMBAL_C2B_HOLD_TOL_DEG + 0.01f);
    for (uint32_t t = 1000; t < 3000; t += 10) {
        EXPECT_EQ(Settle::OUT_OF_BAND,
                  TestBackend::settle_judge(just_out, 0.0f, true, ++cnt, SETTLE_TOL,
                                            SETTLE_DW, t, st));
    }
}


// ---------------------------------------------------------------------------
// The settling gate.  Before this, the slot advanced on SETTLE_MS alone and the settling
// result only changed the wording of a message, so a NOT-settled axis started the next
// one anyway.  B20-B24 pin the gate; S1-S5 pin the dwell that produces the verdict.
// ---------------------------------------------------------------------------

// (a) normal settling advances, and the sequence still completes unchanged
TEST(PNUGimbalBench, B20_SettledAdvancesAndCompletesAsBefore)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    uint32_t t = 0;
    uint8_t starts = 0;
    Bench::Phase prev = Bench::Phase::IDLE;
    for (; t < 200000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        const Bench::Phase p = b.update(t, cmd, true);
        if ((p == Bench::Phase::MOVING) && (prev != Bench::Phase::MOVING)) { starts++; }
        prev = p;
        if (p == Bench::Phase::DONE) { break; }
    }
    EXPECT_EQ(Bench::Phase::DONE, b.phase());
    EXPECT_EQ((int)Bench::SLOTS, (int)starts) << "every slot of the built profile ran";
}

// THE ROLL-ONLY VARIANT, pinned wherever it is the profile that was built.  It is a
// compile-time selection, so these assertions are the only place that records which of
// the two a given binary carries - and in a default build they record that too.
TEST(PNUGimbalBench, B25_TheBuiltProfileIsTheOneItClaimsToBe)
{
#if PNU_GIMBAL_BENCH_ROLL_ONLY
    EXPECT_EQ(1, (int)Bench::SLOTS);
    EXPECT_EQ(1, (int)Bench::CYCLES);
    EXPECT_STREQ("roll only, PRELIMINARY", Bench::order_str());
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_ROLL, Bench::order(0));
#elif PNU_GIMBAL_BENCH_YAW_ONLY
    EXPECT_EQ(1, (int)Bench::SLOTS);
    EXPECT_EQ(1, (int)Bench::CYCLES);
    EXPECT_STREQ("yaw only, TUNING", Bench::order_str());
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_YAW, Bench::order(0));
#elif PNU_GIMBAL_BENCH_PITCH_ONLY
    EXPECT_EQ(1, (int)Bench::SLOTS);
    EXPECT_EQ(1, (int)Bench::CYCLES);
    EXPECT_STREQ("pitch only, TUNING", Bench::order_str());
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_PITCH, Bench::order(0));
#else
    EXPECT_EQ((int)AP_PNUGIMBAL_NUM_AXES, (int)Bench::SLOTS);
    EXPECT_EQ(2, (int)Bench::CYCLES);
    EXPECT_STREQ("roll-yaw-pitch", Bench::order_str());
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_ROLL, Bench::order(0));
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_YAW,   Bench::order(1));
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_PITCH, Bench::order(2));
#endif
    // INVARIANT ACROSS ALL FOUR: the amplitude is 10 deg and the settle interval is 2 s.
    // A selector changes WHICH axis runs and how many slots and cycles; it changes
    // nothing about the trajectory arithmetic.
    EXPECT_FLOAT_EQ(10.0f, Bench::AMPLITUDE_DEG);
    EXPECT_FLOAT_EQ(5.0f, Bench::HALF_AMP_DEG);
    EXPECT_EQ(2000U, +Bench::SETTLE_MS);   // unary + : gtest binds by reference
    // and the period arithmetic is untouched by the selection
    EXPECT_NEAR(22.2144f, Bench::period_s(2.0f), 0.001f);
}

// THE OUTPUT GATE'S DERIVATION, pinned.  After the 2026-12-16 authorisation change a
// hardware board can reach output, but only through PNU_GIMBAL_BENCH_HW_MOVE.  These
// unit tests build for SITL, so what they can assert is the invariant that holds
// everywhere: output NEVER exists without the profile, and in SITL it follows the
// profile macro alone - which is what keeps every existing SITL result valid.
TEST(PNUGimbalBench, B27_OutputIsNeverAuthorisedWithoutTheProfile)
{
    // output implies the bench profile is compiled in - true on every board
    EXPECT_TRUE((PNU_GIMBAL_BENCH_OUTPUT == 0) || (PNU_GIMBAL_BENCH_MOVE != 0));
    // HW_MOVE without MOVE is a compile error, so it cannot be reached here
    EXPECT_TRUE((PNU_GIMBAL_BENCH_HW_MOVE == 0) || (PNU_GIMBAL_BENCH_MOVE != 0));
    // in SITL the board authorises on its own, unchanged by the hardware macro
    EXPECT_EQ(PNU_GIMBAL_BENCH_MOVE ? 1 : 0, PNU_GIMBAL_BENCH_OUTPUT);
}

// IN A ROLL-ONLY BUILD, PITCH AND YAW ARE NEVER COMMANDED AWAY FROM ZERO - the property
// the preliminary run exists to rely on.  In a three-axis build this asserts the
// complement: every axis is commanded in its turn.
TEST(PNUGimbalBench, B26_OnlyTheBuiltSlotsAreEverCommanded)
{
    const Trace tr = run_profile(10.0f, 12.0f);
    ASSERT_TRUE(tr.done);
    bool runs[AP_PNUGIMBAL_NUM_AXES] = {};
    for (uint8_t i = 0; i < Bench::SLOTS; i++) {
        runs[Bench::order(i)] = true;
    }
    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        if (runs[a]) {
            EXPECT_GT(tr.move_ms[a], 0U) << "axis " << (unsigned)a << " never moved";
        } else {
            EXPECT_EQ(0U, tr.move_ms[a]) << "axis " << (unsigned)a << " moved and should "
                                            "not have in this build";
            EXPECT_FLOAT_EQ(0.0f, tr.peak[a]);
            EXPECT_FLOAT_EQ(0.0f, tr.trough[a]);
        }
    }
}

// WHAT THIS EXECUTABLE WAS ACTUALLY COMPILED AS, printed.
//
// A test executable cannot be identified by its strings the way a firmware can: it
// contains EVERY profile label as a literal, because B25 compares against all of them.
// So the only honest way to tell a fresh executable from a stale one left behind by a
// profile change is to make it SAY what it was compiled as and check that against what
// was asked for.  Tools/pnu/bench_build.sh greps this line.
TEST(PNUGimbalBench, B30_ReportTheCompiledProfile)
{
    printf("COMPILED_PROFILE=%s|MOVE=%d|HW=%d|OUT=%d\n",
           Bench::order_str(),
           (int)PNU_GIMBAL_BENCH_MOVE,
           (int)PNU_GIMBAL_BENCH_HW_MOVE,
           (int)PNU_GIMBAL_BENCH_OUTPUT);
    SUCCEED();
}

// THE SELECTOR AND THE AXIS AGREE.  A single-axis build that moved the wrong axis would
// still pass every test above, because they all assert against order(0) - which is the
// same function the profile uses.  This is the one test that checks order(0) against the
// MACRO rather than against itself, so a mis-wired selector cannot hide behind it.
TEST(PNUGimbalBench, B28_TheSelectorMacroPicksTheAxisItNames)
{
#if PNU_GIMBAL_BENCH_ROLL_ONLY
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_ROLL,  Bench::order(0));
#elif PNU_GIMBAL_BENCH_YAW_ONLY
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_YAW,   Bench::order(0));
#elif PNU_GIMBAL_BENCH_PITCH_ONLY
    EXPECT_EQ(AP_PNUGIMBAL_AXIS_PITCH, Bench::order(0));
#else
    EXPECT_EQ(3, (int)Bench::SLOTS);
#endif
    // at most one selector is ever set - the build stops otherwise, so this can only
    // ever be 0 or 1 and the single-axis shape follows from it
    EXPECT_GE(1, PNU_GIMBAL_BENCH_SINGLE);
    EXPECT_EQ(PNU_GIMBAL_BENCH_SINGLE ? 1 : (int)AP_PNUGIMBAL_NUM_AXES, (int)Bench::SLOTS);
    EXPECT_EQ(PNU_GIMBAL_BENCH_SINGLE ? 1 : 2, (int)Bench::CYCLES);
}

// THE SUPERVISION MASK AND THE SETTLING AXIS FOLLOW THE SELECTOR.  The backend reads
// active_axis() in three places - the moving mask, the settling verdict and the start
// message - so what this pins is that active_axis() names the moving axis throughout
// BOTH phases, MOVING and SETTLING, and never names an axis that is being held.
TEST(PNUGimbalBench, B29_ActiveAxisTracksTheMovingAxisThroughMovingAndSettling)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    bool saw_moving = false, saw_settling = false;
    for (uint32_t t = 0; t < 300000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        const Bench::Phase p = b.update(t, cmd, true);
        const uint8_t active = b.active_axis();
        ASSERT_EQ(Bench::order(b.slot()), active) << "at " << t << " ms";
        if (p == Bench::Phase::MOVING) {
            saw_moving = true;
            // the axis the mask names is the only one that may be away from zero
            for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
                if (a != active) { ASSERT_FLOAT_EQ(0.0f, cmd[a]); }
            }
        } else if (p == Bench::Phase::SETTLING) {
            saw_settling = true;
            // SETTLING still names the axis that just moved, which is what makes the
            // settling verdict judge the right axis, and every axis is commanded zero
            for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
                ASSERT_FLOAT_EQ(0.0f, cmd[a]);
            }
        }
        if (p == Bench::Phase::DONE) { break; }
    }
    EXPECT_TRUE(saw_moving);
    EXPECT_TRUE(saw_settling);
}

// (b) a persistent offset does not advance - the sequence stops instead
TEST(PNUGimbalBench, B21_NotSettledStopsTheSequence)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    uint32_t t = 0;
    for (; t < 200000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        if (b.update(t, cmd, false) == Bench::Phase::FAILED) { break; }
    }
    ASSERT_EQ(Bench::Phase::FAILED, b.phase());
    EXPECT_EQ(0, (int)b.slot()) << "it stopped on the FIRST axis, roll";
}

// (e) after a settling failure NO further axis is commanded to move, ever
TEST(PNUGimbalBench, B22_NothingMovesAfterASettlingFailure)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    uint32_t t = 0;
    for (; t < 200000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        if (b.update(t, cmd, false) == Bench::Phase::FAILED) { break; }
    }
    ASSERT_EQ(Bench::Phase::FAILED, b.phase());

    // a long time afterwards: still FAILED, still exactly zero on every axis, and
    // axis_under_trajectory() false so supervision treats them all as stationary
    for (uint32_t u = t; u < t + 600000; u += 100) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        ASSERT_EQ(Bench::Phase::FAILED, b.update(u, cmd, true))
            << "a later true verdict must not revive the sequence";
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            ASSERT_FLOAT_EQ(0.0f, cmd[a]);
        }
        ASSERT_FALSE(b.axis_under_trajectory());
    }
}

// (f) a failure is terminal: no restart and no retry, exactly as DONE
TEST(PNUGimbalBench, B23_ASettlingFailureIsNotRetried)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    for (uint32_t t = 0; t < 200000; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        if (b.update(t, cmd, false) == Bench::Phase::FAILED) { break; }
    }
    ASSERT_EQ(Bench::Phase::FAILED, b.phase());
    EXPECT_FALSE(b.start(300000, 30.0f, 12.0f, why)) << "no automatic retry";
    EXPECT_STREQ("already run this session", why);
}

// the verdict is read ONLY at the end of the settle window: a false reading during the
// sweep must not stop an axis that is still legitimately moving
TEST(PNUGimbalBench, B24_TheVerdictIsIgnoredWhileMoving)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 30.0f, 12.0f, why));
    // the whole of roll's first profile, with the verdict false throughout
    const float period = Bench::period_s(30.0f);
    const uint32_t moving_ms = (uint32_t)(period * (float)Bench::CYCLES * 1000.0f) - 50;
    for (uint32_t t = 0; t < moving_ms; t += 10) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        ASSERT_EQ(Bench::Phase::MOVING, b.update(t, cmd, false))
            << "still MOVING at t=" << t;
    }
}

TEST(PNUGimbalBench, B10_AnInterruptedSequenceIsNotRetried)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_TRUE(b.start(0, 5.0f, 12.0f, why));
    float cmd[AP_PNUGIMBAL_NUM_AXES];
    b.update(3000, cmd, true);
    ASSERT_EQ(Bench::Phase::MOVING, b.phase());
    // the session is torn down mid-profile, as a fault would do
    EXPECT_FALSE(b.start(4000, 5.0f, 12.0f, why)) << "no automatic retry";
}

TEST(PNUGimbalBench, B11_ConfigurationIsRefusedRatherThanAdjusted)
{
    const char *why = nullptr;
    Bench a;
    EXPECT_FALSE(a.start(0, 0.0f, 12.0f, why));
    EXPECT_STREQ("PNU_SLEW must be > 0", why);
    Bench b;
    EXPECT_FALSE(b.start(0, -5.0f, 12.0f, why));
    Bench c;
    EXPECT_FALSE(c.start(0, NAN, 12.0f, why));

    // MVENV smaller than the profile is a conflict, NOT a reason to widen MVENV and NOT
    // a reason to shrink the profile.  The default MVENV is 2 deg against a 10 deg
    // amplitude, so the default configuration refuses - deliberately.
    Bench d;
    EXPECT_FALSE(d.start(0, 5.0f, 2.0f, why));
    EXPECT_STREQ("PNU_MVENV too small for the 10 deg profile", why);
    Bench e;
    EXPECT_TRUE(e.start(0, 5.0f, 10.0f, why)) << "exactly the amplitude is enough";
    Bench f;
    EXPECT_FALSE(f.start(0, 5.0f, 9.99f, why));
}

TEST(PNUGimbalBench, B12_RefusedStaysRefusedAndCommandsNothing)
{
    Bench b;
    const char *why = nullptr;
    ASSERT_FALSE(b.start(0, 5.0f, 2.0f, why));
    b.refuse();
    for (uint32_t t = 0; t < 60000; t += 100) {
        float cmd[AP_PNUGIMBAL_NUM_AXES];
        ASSERT_EQ(Bench::Phase::REFUSED, b.update(t, cmd, true));
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            ASSERT_FLOAT_EQ(0.0f, cmd[a]);
        }
    }
}

TEST(PNUGimbalBench, B13_TheProductionBuildHasNoBenchOutput)
{
    // The two macros are separate, and the one that matters is ANDed with SITL.  This
    // test runs in a build with neither set, which is what a production build is.
    // THE PROPERTY THAT MATTERS HOLDS IN EVERY BUILD: output is authorised only where
    // the board is SITL.  This file is compiled both ways - plain, and with
    // PNU_GIMBAL_BENCH_MOVE=1 - and the assertion is the same one in both.
    EXPECT_EQ(PNU_GIMBAL_BENCH_MOVE && (CONFIG_HAL_BOARD == HAL_BOARD_SITL),
              PNU_GIMBAL_BENCH_OUTPUT != 0);
    EXPECT_EQ(PNU_GIMBAL_BENCH_OUTPUT != 0, TestBackend::c2b_movement_permitted());
#if !PNU_GIMBAL_BENCH_MOVE
    EXPECT_FALSE(TestBackend::c2b_movement_permitted()) << "a production build";
#endif
}

TEST(PNUGimbalC2B, S17_InvalidatingTheReferenceClearsEverySupervisionAccumulator)
{
    c2b_reset();
    TestBackend &b = gimbal();
    b.set_gmov(1);
    b.set_grun(1);
    b.set_zero_done(true);
    ASSERT_TRUE(b.c2b_establish());

    b.c2b_track_poke(0, 150);
    b.c2b_track_poke(1, 199);
    ASSERT_EQ(150u, b.c2b_track_accum(0));

    ASSERT_TRUE(b.c2b_clear());
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        EXPECT_EQ(0u, b.c2b_track_accum(axis))
            << "a part-built verdict must not survive into the next session, on axis "
            << (unsigned)axis;
    }
    c2b_reset();
}

TEST(PNUGimbalC2B, S13_TheNewStatesAreAppendedAndNamed)
{
    // GIMB's St column logs the raw value and 0-8 are fixed by every log recorded on
    // hardware, the seven P4 runs included.  These two may only ever be added at the end.
    EXPECT_EQ(0, int(AP_PNUGimbal_Backend::State::INIT));
    EXPECT_EQ(3, int(AP_PNUGimbal_Backend::State::RUN));
    EXPECT_EQ(5, int(AP_PNUGimbal_Backend::State::FAULT));
    EXPECT_EQ(6, int(AP_PNUGimbal_Backend::State::STANDBY));
    EXPECT_EQ(7, int(AP_PNUGimbal_Backend::State::COMMISSION));
    EXPECT_EQ(8, int(AP_PNUGimbal_Backend::State::HOLD));
    EXPECT_EQ(9, int(AP_PNUGimbal_Backend::State::C2B_READY));
    EXPECT_EQ(10, int(AP_PNUGimbal_Backend::State::C2B_MOVING));
    EXPECT_STREQ("C2B_READY", AP_PNUGimbal_Backend::state_str(AP_PNUGimbal_Backend::State::C2B_READY));
    EXPECT_STREQ("C2B_MOVING", AP_PNUGimbal_Backend::state_str(AP_PNUGimbal_Backend::State::C2B_MOVING));
}

TEST(PNUGimbalC2B, S14_ZeroSettingIsNoMorePermissiveInTheNewStates)
{
    // C2-B must not be a route to a second zero.  The existing lockout decides this, and
    // the new states must simply not be on its allow list.
    const char *reason = nullptr;
    EXPECT_FALSE(TestBackend::zero_ok(AP_PNUGimbal_Backend::State::C2B_READY, false, reason));
    EXPECT_FALSE(TestBackend::zero_ok(AP_PNUGimbal_Backend::State::C2B_MOVING, false, reason));
}

AP_GTEST_MAIN()

// ---------------------------------------------------------------------------
// GIMBAL-001 stage B : when the repeated-ENABLE probe must give up.
//
// The numbers below are deltas measured from the probe's own baseline, not absolute
// interface counters - run_probe() samples that baseline on its first tick so the six
// frames enter_init() already queued are never charged to the probe.
// ---------------------------------------------------------------------------

TEST(PNUGimbalProbe, P1_AHealthyBusKeepsProbing)
{
    // frames are going out and being acknowledged: carry on, however long INIT lasts
    EXPECT_EQ(TestBackend::probe_stop(false, false, 30, 0), nullptr);
}

TEST(PNUGimbalProbe, P2_ArmedStopsItWhateverTheBusIsDoing)
{
    EXPECT_STREQ(TestBackend::probe_stop(true, false, 30, 0), "armed");
    EXPECT_STREQ(TestBackend::probe_stop(true, true, 0, 1000), "armed");
}

TEST(PNUGimbalProbe, P3_BusOffStopsIt)
{
    EXPECT_STREQ(TestBackend::probe_stop(false, true, 30, 0), "bus off");
}

TEST(PNUGimbalProbe, P4_NoAcknowledgementAtAllStopsIt)
{
    // THE BENCH CASE.  tx_success never moves, tx_timedout climbs with every frame.
    EXPECT_EQ(TestBackend::probe_stop(false, false, 0,
                                      AP_PNUGIMBAL_PROBE_MAX_TX_FAILS - 1), nullptr);
    EXPECT_STREQ(TestBackend::probe_stop(false, false, 0,
                                         AP_PNUGIMBAL_PROBE_MAX_TX_FAILS), "no CAN TX");
    EXPECT_STREQ(TestBackend::probe_stop(false, false, 0, 10000), "no CAN TX");
}

TEST(PNUGimbalProbe, P5_FailuresAlongsideSuccessesAreNotThisProbesBusiness)
{
    // a shared bus losing arbitration, or a momentarily full mailbox, is congestion.  One
    // acknowledged frame is proof that there is something out there to talk to, which is
    // the only thing this rule is asking.
    EXPECT_EQ(TestBackend::probe_stop(false, false, 1, 10000), nullptr);
}

TEST(PNUGimbalProbe, P6_TheBoundIsBelowOneSecondOfProbing)
{
    // three axes, one universal per axis per tick, re-queued every PROBE_PERIOD_MS.  The
    // budget must be small enough that a dead bus is abandoned quickly and large enough
    // that a slow drive is not abandoned before it can answer.
    EXPECT_LE(AP_PNUGIMBAL_PROBE_MAX_TX_FAILS, 90U);
    EXPECT_GE(AP_PNUGIMBAL_PROBE_MAX_TX_FAILS, 3U);
    // and the probe must be able to hold an axis valid on its own
    EXPECT_LT(AP_PNUGIMBAL_PROBE_PERIOD_MS, AP_PNUGIMBAL_FB_TIMEOUT_MS);
    // a whole INIT window must fit several probes, or the instrument proves nothing
    EXPECT_GE(AP_PNUGIMBAL_INIT_TIMEOUT_MS / AP_PNUGIMBAL_PROBE_PERIOD_MS, 10U);
}

TEST(PNUGimbalProbe, P7_StandbyIsAppendedNotInserted)
{
    // GIMB's St column logs the raw value; 0..5 are fixed by every log already recorded
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::INIT, 0);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::HOMING, 1);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::ALIGN, 2);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::RUN, 3);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::MAINTENANCE, 4);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::FAULT, 5);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::STANDBY, 6);
    EXPECT_STREQ(AP_PNUGimbal_Backend::state_str(AP_PNUGimbal_Backend::State::STANDBY),
                 "STANDBY");
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C1 : what one commissioning tick decides, and why.
// ---------------------------------------------------------------------------

using Verdict = AP_PNUGimbal_Backend::CommVerdict;

TEST(PNUGimbalCommission, C1_AFrameAloneIsNotAPass)
{
    // Q1, 2026-12-07: this drive answers a Pos-Vel command whether or not it was ever
    // enabled.  So a frame proves the wire and says nothing about control mode.
    EXPECT_EQ(TestBackend::judge(true, true, false, false, true, 0, 1000),
              Verdict::WAIT);
    EXPECT_EQ(TestBackend::judge(true, true, true, false, true, 0, 1000),
              Verdict::DETECTED);
}

TEST(PNUGimbalCommission, C1_BothHalvesAreRequired)
{
    // enabled but no new frame: nothing has answered yet
    EXPECT_EQ(TestBackend::judge(true, false, true, false, false, 0, 1000),
              Verdict::WAIT);
    // a new frame on an axis whose feedback is not valid cannot pass either
    EXPECT_EQ(TestBackend::judge(false, true, true, false, true, 0, 1000),
              Verdict::WAIT);
}

TEST(PNUGimbalCommission, C1_AFaultCodeAbortsImmediately)
{
    // Appendix 1 item 6, and it outranks everything - even a frame that would otherwise
    // have passed on the same tick
    EXPECT_EQ(TestBackend::judge(true, true, true, true, true, 0, 1000),
              Verdict::FAILED_FAULT);
    EXPECT_EQ(TestBackend::judge(true, false, false, true, false, 0, 1000),
              Verdict::FAILED_FAULT);
}

TEST(PNUGimbalCommission, C1_SilenceAndWrongStatusAreDifferentFailures)
{
    // nothing ever arrived: a wiring, id or bitrate problem
    EXPECT_EQ(TestBackend::judge(false, false, false, false, false, 1000, 1000),
              Verdict::FAILED_SILENT);
    // frames arrived but never said ENABLED: a drive that talks but is not in control
    // mode.  Reporting these as one failure would send an operator to the wrong place.
    EXPECT_EQ(TestBackend::judge(true, false, false, false, true, 1000, 1000),
              Verdict::FAILED_STATUS);
}

TEST(PNUGimbalCommission, C1_TheBudgetIsAFloorNotACeiling)
{
    EXPECT_EQ(TestBackend::judge(false, false, false, false, false, 999, 1000),
              Verdict::WAIT);
    EXPECT_EQ(TestBackend::judge(false, false, false, false, false, 1000, 1000),
              Verdict::FAILED_SILENT);
    // and a pass still wins on the very tick the budget expires
    EXPECT_EQ(TestBackend::judge(true, true, true, false, true, 5000, 1000),
              Verdict::DETECTED);
}

TEST(PNUGimbalCommission, C1_ThreeAxesFitInsideTheInitTimeout)
{
    // the budget is per axis and three of them run in sequence
    EXPECT_LE(AP_PNUGIMBAL_NUM_AXES * AP_PNUGIMBAL_COMM_AXIS_MS,
              AP_PNUGIMBAL_INIT_TIMEOUT_MS);
    // ten probe attempts per axis, and the probe IS the retry
    EXPECT_GE(AP_PNUGIMBAL_COMM_AXIS_MS / AP_PNUGIMBAL_PROBE_PERIOD_MS, 10U);
    // one answered probe must hold an axis valid on its own
    EXPECT_LT(AP_PNUGIMBAL_PROBE_PERIOD_MS, AP_PNUGIMBAL_FB_TIMEOUT_MS);
}

TEST(PNUGimbalCommission, C1_CommissionIsAppendedAndNamed)
{
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::State::COMMISSION, 7);
    EXPECT_STREQ(AP_PNUGimbal_Backend::state_str(AP_PNUGimbal_Backend::State::COMMISSION),
                 "COMMISSION");
    // GCMI logs CSt as the raw value, so these are a wire format
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::CommState::IDLE, 0);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::CommState::DETECTED, 4);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::CommState::FAILED, 5);
}

TEST(PNUGimbalCommission, C1_LatchingAMidpointIsStillRefusedHere)
{
    // commissioning measures nothing mechanical, so it must not be able to establish an
    // origin either - GIMBAL-007
    const char *why = nullptr;
    EXPECT_FALSE(TestBackend::acceptable(AP_PNUGimbal_Backend::State::COMMISSION,
                                         true, true, 12.0f, 30.0f, 12.5f, why));
    EXPECT_STREQ(why, "not homing");
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C1, D1 : detection is not verification.
// ---------------------------------------------------------------------------

using Verify = AP_PNUGimbal_Backend::VerifyVerdict;

// what the 2026-12-07 cold-start bench run actually produced, per axis
static const uint32_t COLD_START_ANSWERS = 1;

TEST(PNUGimbalVerify, D1_TheColdStartEvidenceWouldNotPassNow)
{
    // One answered probe is what every axis gave on hardware, and it is exactly the
    // evidence a drive that answers once and dies would leave behind.
    EXPECT_EQ(TestBackend::verify(true, true, false, COLD_START_ANSWERS, 0, 0),
              Verify::WAIT);
    EXPECT_LT(COLD_START_ANSWERS, AP_PNUGIMBAL_COMM_MIN_ANSWERS);
}

TEST(PNUGimbalVerify, D1_BothTheCountAndTheWindowAreRequired)
{
    // enough answers, too soon: a drive answering faster than the probe period must not
    // be able to shorten the window
    EXPECT_EQ(TestBackend::verify(true, true, false, 50,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS - 1, 0), Verify::WAIT);
    // long enough, too few: and a slow one must not pass on duration alone
    EXPECT_EQ(TestBackend::verify(true, true, false, AP_PNUGIMBAL_COMM_MIN_ANSWERS - 1,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS, 0), Verify::WAIT);
    // both
    EXPECT_EQ(TestBackend::verify(true, true, false, AP_PNUGIMBAL_COMM_MIN_ANSWERS,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS, 0), Verify::VERIFIED);
}

TEST(PNUGimbalVerify, D1_AGapInsideAHealthyWindowFails)
{
    // THE POINT OF TRACKING THE WORST AGE.  This axis is answering on the tick it is
    // judged, has more answers than it needs and has been at it long enough - and it was
    // silent for longer than the bound at some point inside the window.
    EXPECT_EQ(TestBackend::verify(true, true, false, 20,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS,
                                  AP_PNUGIMBAL_COMM_MAX_AGE_MS + 1), Verify::FAILED_GAP);
    // exactly at the bound is still acceptable
    EXPECT_EQ(TestBackend::verify(true, true, false, 20,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS,
                                  AP_PNUGIMBAL_COMM_MAX_AGE_MS), Verify::VERIFIED);
}

TEST(PNUGimbalVerify, D1_QuietAndWrongStatusAreDistinctFromAGap)
{
    // feedback.valid gone: the 500 ms timeout won outright
    EXPECT_EQ(TestBackend::verify(false, true, false, 20,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS, 0), Verify::FAILED_QUIET);
    // answering, but no longer enabled
    EXPECT_EQ(TestBackend::verify(true, false, false, 20,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS, 0), Verify::FAILED_STATUS);
    // answering, enabled, but reporting a fault code
    EXPECT_EQ(TestBackend::verify(true, true, true, 20,
                                  AP_PNUGIMBAL_COMM_VERIFY_MS, 0), Verify::FAILED_STATUS);
    // and losing validity outranks a gap, because the two describe different drives
    EXPECT_EQ(TestBackend::verify(false, true, false, 20, AP_PNUGIMBAL_COMM_VERIFY_MS,
                                  AP_PNUGIMBAL_COMM_MAX_AGE_MS + 1), Verify::FAILED_QUIET);
}

TEST(PNUGimbalVerify, D1_TheWindowGivesUp)
{
    EXPECT_EQ(TestBackend::verify(true, true, false, AP_PNUGIMBAL_COMM_MIN_ANSWERS - 1,
                                  AP_PNUGIMBAL_COMM_VERIFY_MAX_MS - 1, 0), Verify::WAIT);
    EXPECT_EQ(TestBackend::verify(true, true, false, AP_PNUGIMBAL_COMM_MIN_ANSWERS - 1,
                                  AP_PNUGIMBAL_COMM_VERIFY_MAX_MS, 0), Verify::FAILED_SLOW);
    // but a pass still wins on the tick the window expires
    EXPECT_EQ(TestBackend::verify(true, true, false, AP_PNUGIMBAL_COMM_MIN_ANSWERS,
                                  AP_PNUGIMBAL_COMM_VERIFY_MAX_MS, 0), Verify::VERIFIED);
}

TEST(PNUGimbalVerify, D1_TheThresholdsHangTogether)
{
    // an axis must survive at least one feedback timeout, or the window proves nothing
    // that check_feedback_timeout() was not going to find out anyway
    EXPECT_GE(AP_PNUGIMBAL_COMM_VERIFY_MS, AP_PNUGIMBAL_FB_TIMEOUT_MS);
    // the gap bound has to be TIGHTER than the timeout, or it can never be the thing that
    // fires - losing validity would always get there first
    EXPECT_LT(AP_PNUGIMBAL_COMM_MAX_AGE_MS, AP_PNUGIMBAL_FB_TIMEOUT_MS);
    // the window must hold enough probe periods to produce the answers it demands
    EXPECT_GE(AP_PNUGIMBAL_COMM_VERIFY_MS / AP_PNUGIMBAL_PROBE_PERIOD_MS,
              AP_PNUGIMBAL_COMM_MIN_ANSWERS - 1);
    // and the whole run must be bounded by the worst arrangement of its parts
    EXPECT_GE(AP_PNUGIMBAL_COMM_TOTAL_MS,
              AP_PNUGIMBAL_NUM_AXES * AP_PNUGIMBAL_COMM_AXIS_MS +
              AP_PNUGIMBAL_COMM_VERIFY_MAX_MS);
}

TEST(PNUGimbalVerify, D1_VerifiedIsAppendedAndNamed)
{
    // GCMI's CSt is a wire format: 0-5 are fixed by logs already recorded on hardware
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::CommState::DETECTED, 4);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::CommState::FAILED, 5);
    EXPECT_EQ((uint8_t)AP_PNUGimbal_Backend::CommState::VERIFIED, 6);
    EXPECT_STREQ(AP_PNUGimbal_Backend::comm_state_str(
                     AP_PNUGimbal_Backend::CommState::VERIFIED), "VERIFIED");
    EXPECT_STREQ(AP_PNUGimbal_Backend::comm_state_str(
                     AP_PNUGimbal_Backend::CommState::DETECTED), "detected");
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C1, D2 : the zero-setting gate.
//
// request_zero() has no caller anywhere in the tree (GIMBAL-008), so these are the only
// thing that exercises the policy at all - it cannot be reached from SITL or a GCS.
// ---------------------------------------------------------------------------

using Gimbal = AP_PNUGimbal_Backend;

TEST(PNUGimbalZero, D2_OnlyMaintenanceAndFaultEverAllowIt)
{
    const char *why = nullptr;
    EXPECT_TRUE(TestBackend::zero_ok(Gimbal::State::MAINTENANCE, false, why));
    EXPECT_TRUE(TestBackend::zero_ok(Gimbal::State::FAULT, false, why));

    const Gimbal::State refused[] = {
        Gimbal::State::INIT, Gimbal::State::HOMING, Gimbal::State::ALIGN,
        Gimbal::State::RUN, Gimbal::State::STANDBY, Gimbal::State::COMMISSION,
        // GIMBAL-001 stage C2-A, verification case 12: the hold window is not a state
        // where an operator may redefine the drive's coordinate reference either.
        Gimbal::State::HOLD,
    };
    for (const Gimbal::State state : refused) {
        why = nullptr;
        EXPECT_FALSE(TestBackend::zero_ok(state, false, why));
        EXPECT_STREQ(why, "not MAINTENANCE or FAULT");
    }
}

TEST(PNUGimbalZero, D2_AFaultThatCameFromCommissioningIsLockedOut)
{
    const char *why = nullptr;
    EXPECT_FALSE(TestBackend::zero_ok(Gimbal::State::FAULT, true, why));
    EXPECT_STREQ(why, "FAULT came from commissioning, reboot first");

    // MAINTENANCE is the state where zeroing is MEANT to happen, and the lock must not
    // reach it - otherwise a commissioning run would take away the only sanctioned way to
    // set the zero for the rest of the boot.
    why = nullptr;
    EXPECT_TRUE(TestBackend::zero_ok(Gimbal::State::MAINTENANCE, true, why));
}

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C2-A : the normal startup path, without intentional movement.
//
// WHAT THESE CAN AND CANNOT REACH.  enter_hold(), run_hold() and the INIT and ALIGN arms
// all report to a ground station, and GCS::_singleton is nullptr here - so the tests below
// take the GCS-free halves that the production paths call: hold_seed_targets() for what
// gets commanded, align_fresh() for what may be seeded, and the gates themselves.  The
// sequencing is proved in SITL, where there is a GCS and a drive to answer.
// ---------------------------------------------------------------------------

TEST(PNUGimbalC2A, HoldIsAppendedAndNamed)
{
    // Same rule as STANDBY, COMMISSION and CommState::VERIFIED before it: GIMB's St column
    // logs the raw value, so 0 to 7 are fixed by every log already recorded on hardware and
    // a new state goes on the end.
    EXPECT_EQ((uint8_t)Gimbal::State::INIT, 0);
    EXPECT_EQ((uint8_t)Gimbal::State::RUN, 3);
    EXPECT_EQ((uint8_t)Gimbal::State::COMMISSION, 7);
    EXPECT_EQ((uint8_t)Gimbal::State::HOLD, 8);
    EXPECT_STREQ(Gimbal::state_str(Gimbal::State::HOLD), "HOLD");
}

TEST(PNUGimbalC2A, TheHoldTargetIsTheMeasuredAngleAndIsNotClamped)
{
    // Verification case 8.  Roll measured at -31.1 degrees on the 2026-12-07 bench, against
    // a 30 degree mechanical bound centred on an encoder zero that no homing run has ever
    // established.  Pushing that through set_target()'s clamp would command -30 - a 1.1
    // degree correction sweep on the first frame of the hold, for a reading that is not a
    // fault but an uncalibrated coordinate system.
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.configure(AP_PNUGIMBAL_AXIS_ROLL, 30.0f, 1.0f);
    backend.configure(AP_PNUGIMBAL_AXIS_PITCH, 30.0f, 1.0f);
    backend.configure(AP_PNUGIMBAL_AXIS_YAW, 20.0f, 1.0f);

    backend.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, -31.1f, 1, 1000);
    backend.set_feedback_at(AP_PNUGIMBAL_AXIS_PITCH, 17.2f, 1, 1000);
    backend.set_feedback_at(AP_PNUGIMBAL_AXIS_YAW, 35.4f, 1, 1000);

    backend.seed_hold();

    // the measured angle, to the encoder, on every axis - including the two outside their
    // bounds
    EXPECT_NEAR(backend.motor_target_deg(AP_PNUGIMBAL_AXIS_ROLL), -31.1f, 1e-3f);
    EXPECT_NEAR(backend.motor_target_deg(AP_PNUGIMBAL_AXIS_PITCH), 17.2f, 1e-3f);
    EXPECT_NEAR(backend.motor_target_deg(AP_PNUGIMBAL_AXIS_YAW), 35.4f, 1e-3f);

    // commanded == target, so the first slew step out of the window is zero
    EXPECT_NEAR(backend.commanded_deg(AP_PNUGIMBAL_AXIS_ROLL), -31.1f, 1e-3f);
    EXPECT_NEAR(backend.commanded_deg(AP_PNUGIMBAL_AXIS_YAW), 35.4f, 1e-3f);
    EXPECT_TRUE(backend.target_is_valid(AP_PNUGIMBAL_AXIS_YAW));

    // and the clamp this deliberately bypasses is real: the ordinary path WOULD have moved
    // yaw by more than fifteen degrees
    EXPECT_NEAR(TestBackend::fwd(35.4f, 1.0f, 0.0f, 20.0f), 20.0f, 1e-3f);
    EXPECT_NEAR(TestBackend::fwd(-31.1f, 1.0f, 0.0f, 30.0f), -30.0f, 1e-3f);

    // no commanded rate either, whatever mode the protocol backend is in
    EXPECT_NEAR(backend.motor_target_vel_degs(AP_PNUGIMBAL_AXIS_ROLL), 0.0f, 1e-6f);
}

TEST(PNUGimbalC2A, OnlyAFreshEnabledSampleMayBeSeeded)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    const char *why = nullptr;

    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        backend.set_feedback_at(axis, 0.0f, 1, 1000);
    }
    EXPECT_TRUE(backend.fresh(1000 + AP_PNUGIMBAL_SEED_MAX_AGE_MS, why));

    // one millisecond past the bound is not seedable, and says so
    why = nullptr;
    EXPECT_FALSE(backend.fresh(1000 + AP_PNUGIMBAL_SEED_MAX_AGE_MS + 1, why));
    EXPECT_STREQ(why, "measurement stale");

    // ONE stale axis is enough: the hold commands all three or none
    backend.set_feedback_at(AP_PNUGIMBAL_AXIS_YAW, 0.0f, 1, 900);
    why = nullptr;
    EXPECT_FALSE(backend.fresh(1000, why));
    EXPECT_STREQ(why, "measurement stale");

    backend.set_feedback_at(AP_PNUGIMBAL_AXIS_YAW, 0.0f, 0, 1000);
    why = nullptr;
    EXPECT_FALSE(backend.fresh(1000, why));
    EXPECT_STREQ(why, "not enabled");

    backend.clear_feedback(AP_PNUGIMBAL_AXIS_PITCH);
    why = nullptr;
    EXPECT_FALSE(backend.fresh(1000, why));
    EXPECT_STREQ(why, "no feedback");
}

TEST(PNUGimbalC2A, TheSeedBoundHangsTogetherWithTheOtherTimings)
{
    // The seed has to be fresher than an axis that has merely not timed out, or "fresh"
    // would mean nothing the 500 ms validity rule does not already mean.
    EXPECT_LT(AP_PNUGIMBAL_SEED_MAX_AGE_MS, AP_PNUGIMBAL_FB_TIMEOUT_MS);
    // and fresher than one probe period, so it cannot be satisfied by a sample that
    // arrived a whole period ago
    EXPECT_LT(AP_PNUGIMBAL_SEED_MAX_AGE_MS, AP_PNUGIMBAL_PROBE_PERIOD_MS);
    // ALIGN must get several probe periods to produce one
    EXPECT_GT(AP_PNUGIMBAL_ALIGN_FRESH_MS, 2U * AP_PNUGIMBAL_PROBE_PERIOD_MS);
    // and the hold window must outlast the feedback timeout, so an axis that goes quiet
    // inside it is caught by the window rather than after it
    EXPECT_GT(AP_PNUGIMBAL_HOLD_MS, AP_PNUGIMBAL_FB_TIMEOUT_MS);
}

TEST(PNUGimbalC2A, MotionIsAllowedInHoldAndInNoNewStateBesides)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();

    const Gimbal::State moving[] = {
        Gimbal::State::RUN, Gimbal::State::HOMING, Gimbal::State::HOLD,
    };
    for (const Gimbal::State state : moving) {
        backend.force_state(state);
        EXPECT_TRUE(backend.motion_allowed()) << (unsigned)state;
        EXPECT_TRUE(backend.transmit_allowed()) << (unsigned)state;
    }

    const Gimbal::State still[] = {
        Gimbal::State::INIT, Gimbal::State::ALIGN, Gimbal::State::COMMISSION,
        Gimbal::State::STANDBY, Gimbal::State::MAINTENANCE, Gimbal::State::FAULT,
    };
    for (const Gimbal::State state : still) {
        backend.force_state(state);
        EXPECT_FALSE(backend.motion_allowed()) << (unsigned)state;
    }
}

TEST(PNUGimbalC2A, ProbingStaysInsideTheTwoPathsThatOwnIt)
{
    // Verification case 1: C1 remains isolated from RUN, and C2 cannot borrow C1's probe
    // in a build where CAN_Dn_PNU_GRUN is clear - which is every production build.
    TestBackend &backend = gimbal();
    backend.reset_c2();
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        backend.arm_probe(axis);
    }

    backend.set_run_probe(false);
    backend.force_state(Gimbal::State::COMMISSION);
    EXPECT_TRUE(backend.probe_allowed(AP_PNUGIMBAL_AXIS_ROLL));
    backend.force_state(Gimbal::State::INIT);
    EXPECT_FALSE(backend.probe_allowed(AP_PNUGIMBAL_AXIS_ROLL));
    backend.force_state(Gimbal::State::ALIGN);
    EXPECT_FALSE(backend.probe_allowed(AP_PNUGIMBAL_AXIS_ROLL));

    backend.set_run_probe(true);
    backend.force_state(Gimbal::State::INIT);
    EXPECT_TRUE(backend.probe_allowed(AP_PNUGIMBAL_AXIS_ROLL));
    backend.force_state(Gimbal::State::ALIGN);
    EXPECT_TRUE(backend.probe_allowed(AP_PNUGIMBAL_AXIS_ROLL));

    // NEVER once the hold has the command.  A probe is Pos-Vel(0, 0) - a zero POSITION -
    // and one escaping into HOLD or RUN would be the one frame in this design that could
    // ask a motor to go somewhere it is not.
    const Gimbal::State never[] = {
        Gimbal::State::HOLD, Gimbal::State::RUN, Gimbal::State::HOMING,
        Gimbal::State::MAINTENANCE, Gimbal::State::FAULT, Gimbal::State::STANDBY,
    };
    for (const Gimbal::State state : never) {
        backend.force_state(state);
        EXPECT_FALSE(backend.probe_allowed(AP_PNUGIMBAL_AXIS_ROLL)) << (unsigned)state;
    }
}

TEST(PNUGimbalC2A, ABenchSessionNeverReportsHealthy)
{
    // AP_Mount_PNUGimbal::healthy() feeds the pre-arm check, so this is what stops a
    // vehicle arming on a mount that is holding one angle and refusing every target.
    TestBackend &backend = gimbal();
    backend.reset_c2();
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        backend.set_feedback_at(axis, 0.0f, 1, 1000);
    }

    backend.force_state(Gimbal::State::RUN);
    EXPECT_TRUE(backend.healthy());

    backend.set_run_probe(true);
    EXPECT_FALSE(backend.healthy());

    backend.force_state(Gimbal::State::HOLD);
    EXPECT_FALSE(backend.healthy());
}

// Spin until the microsecond clock has advanced.  A busy wait rather than a sleep: the
// quantity under test is read from AP_HAL::micros() inside the driver, so the test has to
// move that same clock and not a scheduler the driver never consults.
static void burn_us(uint32_t us)
{
    const uint32_t start_us = AP_HAL::micros();
    while ((AP_HAL::micros() - start_us) < us) {
    }
}

// THE DEFECT THIS PINS.  Until 2026-12-07 the "worst gap" was the worst feedback AGE
// sampled once per driver tick, and the tick runs immediately after the RX drain that
// stamped the frame - so a 100 Hz stream reported a worst gap of 1 ms.  The gap has to be
// measured where the frame arrives.
TEST(PNUGimbalC2A, TheGapIsMeasuredBetweenArrivalsAndNotAtTheTick)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);
    EXPECT_TRUE(backend.window_open());

    // ONE ARRIVAL IS NOT A GAP.  There is nothing to measure an interval from, and
    // inventing one from the window's start would report the acquisition delay as a gap.
    backend.note_rx(0);
    EXPECT_EQ(0U, backend.gap_us(0));

    burn_us(2000);
    backend.note_rx(0);
    EXPECT_GE(backend.gap_us(0), 1500U);

    // PER AXIS.  Axis 0 has now seen a gap; the axes that received nothing report none.
    EXPECT_EQ(0U, backend.gap_us(1));
    EXPECT_EQ(0U, backend.gap_us(2));

    // THE WORST, not the last: a shorter interval afterwards does not lower it.
    const uint32_t worst_us = backend.gap_us(0);
    backend.note_rx(0);
    EXPECT_EQ(worst_us, backend.gap_us(0));
}

// A window boundary must not manufacture a figure.  rate_open() deliberately forgets the
// previous arrival, so the first frame of a new window is measured from the second one and
// never from however long the gap to the old window happened to be.
TEST(PNUGimbalC2A, AWindowBoundaryCannotManufactureAGap)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    backend.note_rx(1);
    burn_us(3000);
    backend.note_rx(1);
    EXPECT_GE(backend.gap_us(1), 2500U);

    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_RUN);
    EXPECT_EQ(0U, backend.gap_us(1));

    burn_us(1000);
    backend.note_rx(1);
    EXPECT_EQ(0U, backend.gap_us(1));

    burn_us(1000);
    backend.note_rx(1);
    EXPECT_GE(backend.gap_us(1), 500U);
    EXPECT_LT(backend.gap_us(1), 2500U);
}


// ---------------------------------------------------------------------------
// GHLD MxD - the largest excursion in a window, not the last one
// ---------------------------------------------------------------------------
// THE DEFECT THIS PINS.  Mov is read once, when the window closes, so an axis that drifts
// out under gravity and is pulled back by the hold reads 0.00 deg - the excursion is
// invisible in the one row the operator looks at.  A8's movement criterion had to be met
// by exporting GIMB at 50 Hz and computing the maximum by hand afterwards.  MxD is that
// maximum, computed where the frames land.
//
// A note on the fixture: note_rx() is note_feedback_received(), which reads the feedback
// the caller has ALREADY stored, so these tests set the position first and then announce
// the arrival - the same order AP_PNUGimbal_CubeMars::handle_frame() uses.

TEST(PNUGimbalC2A, MaxDeviationTakesThePositivePeak)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(0, 10.0f);
    backend.seed_hold();                     // _hold_rad = the measured angle, as production does
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);
    EXPECT_FLOAT_EQ(0.0f, backend.max_dev_deg(0));

    backend.set_feedback(0, 10.5f);
    backend.note_rx(0);
    EXPECT_NEAR(0.5f, backend.max_dev_deg(0), 1e-3f);

    backend.set_feedback(0, 12.0f);
    backend.note_rx(0);
    EXPECT_NEAR(2.0f, backend.max_dev_deg(0), 1e-3f);

    // THE WORST, NOT THE LAST.  Coming back must not lower it.
    backend.set_feedback(0, 10.1f);
    backend.note_rx(0);
    EXPECT_NEAR(2.0f, backend.max_dev_deg(0), 1e-3f);
}

TEST(PNUGimbalC2A, MaxDeviationTakesTheNegativePeakAndKeepsItsSign)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(1, -5.0f);
    backend.seed_hold();
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    backend.set_feedback(1, -8.0f);
    backend.note_rx(1);
    // SIGNED.  An axis sagging under gravity and one driven the other way are different
    // events, and a magnitude alone cannot tell them apart.
    EXPECT_NEAR(-3.0f, backend.max_dev_deg(1), 1e-3f);
}

// The case a magnitude-blind implementation gets wrong: the largest EXCURSION is negative
// while a positive one came first and is smaller.
TEST(PNUGimbalC2A, TheLargestAbsoluteDeviationWinsEvenWhenNegative)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(0, 0.0f);
    backend.set_feedback(1, 0.0f);
    backend.set_feedback(2, 0.0f);
    backend.seed_hold();                     // every hold reference is now 0
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    backend.set_feedback(2, 1.5f);
    backend.note_rx(2);
    EXPECT_NEAR(1.5f, backend.max_dev_deg(2), 1e-3f);

    backend.set_feedback(2, -4.0f);          // bigger in magnitude, other direction
    backend.note_rx(2);
    EXPECT_NEAR(-4.0f, backend.max_dev_deg(2), 1e-3f);

    backend.set_feedback(2, 2.5f);           // positive again, but smaller than 4
    backend.note_rx(2);
    EXPECT_NEAR(-4.0f, backend.max_dev_deg(2), 1e-3f);
}

// THE WHOLE POINT, stated as the comparison: an excursion that returns before the window
// closes is 0.00 in Mov and present in MxD.
TEST(PNUGimbalC2A, AnExcursionThatReturnsIsInvisibleToMovAndNotToMxD)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(0, 20.0f);
    backend.seed_hold();
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    backend.set_feedback(0, 20.0f);
    backend.note_rx(0);
    backend.set_feedback(0, 23.75f);         // out
    backend.note_rx(0);
    backend.set_feedback(0, 20.0f);          // and back, exactly
    backend.note_rx(0);

    EXPECT_NEAR(0.0f, backend.mov_deg(0), 1e-3f);        // what GHLD.Mov would carry
    EXPECT_NEAR(3.75f, backend.max_dev_deg(0), 1e-3f);   // what GHLD.MxD carries
}

TEST(PNUGimbalC2A, EachWindowGetsItsOwnMaximum)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(0, 0.0f);
    backend.set_feedback(1, 0.0f);
    backend.set_feedback(2, 0.0f);
    backend.seed_hold();                     // every hold reference is now 0
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    backend.set_feedback(0, 6.0f);
    backend.note_rx(0);
    EXPECT_NEAR(6.0f, backend.max_dev_deg(0), 1e-3f);

    // A new window must not inherit the old window's peak, exactly as it does not inherit
    // its gap - otherwise the first RUN report would restate the hold's worst excursion
    // for ever.
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_RUN);
    EXPECT_FLOAT_EQ(0.0f, backend.max_dev_deg(0));

    backend.set_feedback(0, 1.0f);
    backend.note_rx(0);
    EXPECT_NEAR(1.0f, backend.max_dev_deg(0), 1e-3f);
}

// The reference is the HOLD-entry angle and it survives every window boundary.  If
// rate_open() re-based it, each RUN window would report drift from the start of that
// window and a slow walk away from the hold would never show up at all.
TEST(PNUGimbalC2A, TheHoldReferenceSurvivesRunWindows)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(1, 30.0f);
    backend.seed_hold();
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);
    EXPECT_NEAR(30.0f, backend.hold_deg(1), 1e-3f);

    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_RUN);
    EXPECT_NEAR(30.0f, backend.hold_deg(1), 1e-3f);
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_RUN);
    EXPECT_NEAR(30.0f, backend.hold_deg(1), 1e-3f);

    // and the deviation is still measured from 30, not from wherever RUN began
    backend.set_feedback(1, 32.0f);
    backend.note_rx(1);
    EXPECT_NEAR(2.0f, backend.max_dev_deg(1), 1e-3f);
}

TEST(PNUGimbalC2A, InvalidFeedbackCannotEnterTheMaximum)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(0, 0.0f);
    backend.set_feedback(1, 0.0f);
    backend.set_feedback(2, 0.0f);
    backend.seed_hold();                     // every hold reference is now 0
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    // A slot that has never been filled holds position 0 and valid == false.  Announcing
    // an arrival against it must contribute nothing - the reading is not a measurement.
    backend.clear_feedback(2);
    backend.note_rx(2);
    EXPECT_FLOAT_EQ(0.0f, backend.max_dev_deg(2));

    backend.set_feedback(2, 9.0f);
    backend.note_rx(2);
    EXPECT_NEAR(9.0f, backend.max_dev_deg(2), 1e-3f);
}

// NOT TESTED HERE, DELIBERATELY: that nothing accumulates before the first window opens.
// The guard is real - note_feedback_received() returns on !_rate_active, which is what
// keeps INIT and ALIGN out of a figure describing the hold - but _rate_active is NEVER
// CLEARED in production.  enter_hold() opens the window and RUN only re-baselines it, so
// "no window" is reachable only before the first hold, and these tests share one backend
// for the whole binary.  Pinning it would mean adding a rate_close() that production
// never calls, which is a worse trade than leaving it to the gap path that shares it.

// GHLD's four descriptor strings against each other and against the argument list.  A
// record whose format string is one character short of its labels still builds and still
// logs; it just writes garbage, and it is read months later.  These are the strings the
// logger itself uses, not a copy of them.
TEST(PNUGimbalC2A, TheGhldRecordDescribesItselfConsistently)
{
    const size_t fields = 13;            // TimeUS + 12, and the Write() call passes 13

    EXPECT_EQ(fields, strlen(TestBackend::GHLD_UNITS));
    EXPECT_EQ(fields, strlen(TestBackend::GHLD_MULTS));
    EXPECT_EQ(fields, strlen(TestBackend::GHLD_FMT));

    size_t labels = 1;
    for (const char *p = TestBackend::GHLD_LABELS; *p != '\0'; p++) {
        if (*p == ',') {
            labels++;
        }
    }
    EXPECT_EQ(fields, labels);

    // Mov and MxD are the same quantity measured two ways, so they must be the same TYPE,
    // the same UNIT and the same MULTIPLIER - and they are adjacent, Mov then MxD.
    EXPECT_EQ('f', TestBackend::GHLD_FMT[10]);
    EXPECT_EQ('f', TestBackend::GHLD_FMT[11]);
    EXPECT_EQ('d', TestBackend::GHLD_UNITS[10]);     // degrees
    EXPECT_EQ('d', TestBackend::GHLD_UNITS[11]);
    EXPECT_EQ('0', TestBackend::GHLD_MULTS[10]);     // x1
    EXPECT_EQ('0', TestBackend::GHLD_MULTS[11]);
    EXPECT_NE(nullptr, strstr(TestBackend::GHLD_LABELS, "Mov,MxD,TxF"));

    // The row has to fit a dataflash message: 3 bytes of header plus the payload.
    const size_t payload = 8 + 1 + 1 + 4 + 4 + 4 + 4 + 2 + 4 + 4 + 4 + 4 + 4;
    EXPECT_EQ(size_t(51), payload + 3);
    EXPECT_LT(payload + 3, size_t(256));
}


// The hold summary line that carries both numbers.  It cannot be sent from a test binary -
// GCS::_singleton is nullptr - so what is checked here is the format string itself: that it
// takes the three arguments rate_report() passes, and how long the result gets.
//
// LENGTH MATTERS BUT IS NOT FATAL.  MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN is 50; over that
// GCS_Common.cpp splits the text across chunks sharing one id, which a current GCS
// reassembles.  The C2 gap line is already 53 characters and arrives whole.  This test
// records the real figure rather than asserting a limit the codebase does not keep.
TEST(PNUGimbalC2A, TheHoldSummaryLineCarriesBothNumbersAndIsMeasured)
{
    char buf[128];

    // what the bench actually sees: an axis that held, and the case the line exists for -
    // an axis that came back to its seed after a 3 degree excursion
    const int held = snprintf(buf, sizeof(buf), TestBackend::C2_MOVED_FMT,
                              "roll", 0.0, 0.0);
    EXPECT_STREQ("PNUGimbal: C2 roll final +0.00 deg, max +0.00 deg", buf);
    EXPECT_EQ(49, held);

    const int sagged = snprintf(buf, sizeof(buf), TestBackend::C2_MOVED_FMT,
                                "pitch", 0.0, -3.14);
    EXPECT_STREQ("PNUGimbal: C2 pitch final +0.00 deg, max -3.14 deg", buf);
    EXPECT_EQ(50, sagged);                 // exactly one chunk

    // SIGNS ARE ALWAYS SHOWN, on both numbers, so a sag and a push are never confused
    snprintf(buf, sizeof(buf), TestBackend::C2_MOVED_FMT, "yaw", 1.5, 2.25);
    EXPECT_STREQ("PNUGimbal: C2 yaw final +1.50 deg, max +2.25 deg", buf);

    // the worst case a mechanical limit allows, two characters past one chunk
    const int wide = snprintf(buf, sizeof(buf), TestBackend::C2_MOVED_FMT,
                              "pitch", -25.0, -25.0);
    EXPECT_EQ(52, wide);
    EXPECT_LT(wide, (int)sizeof(buf));
}

// The GCS line and the GHLD row describe the same window, so they must carry the same two
// numbers.  Both are computed from fb.position_rad - _hold_rad[axis] and from
// _rate_max_dev_rad[axis]; this pins the pair of values the fixture can see, which is what
// rate_report() and log_rate() each read.
TEST(PNUGimbalC2A, TheSummaryAndTheLogRowAgreeOnTheSameWindow)
{
    TestBackend &backend = gimbal();
    backend.reset_c2();
    backend.set_feedback(0, 12.0f);
    backend.seed_hold();
    backend.open_window(AP_PNUGIMBAL_RATE_PHASE_HOLD);

    backend.set_feedback(0, 15.5f);        // out
    backend.note_rx(0);
    backend.set_feedback(0, 12.0f);        // and back to the seed
    backend.note_rx(0);

    // "final" and Mov are one expression; "max" and MxD are one member.
    EXPECT_NEAR(0.0f, backend.mov_deg(0), 1e-3f);
    EXPECT_NEAR(3.5f, backend.max_dev_deg(0), 1e-3f);

    char buf[128];
    snprintf(buf, sizeof(buf), TestBackend::C2_MOVED_FMT, "roll",
             (double)backend.mov_deg(0), (double)backend.max_dev_deg(0));
    EXPECT_STREQ("PNUGimbal: C2 roll final +0.00 deg, max +3.50 deg", buf);
}

#endif  // AP_PNUGIMBAL_ENABLED

// ---------------------------------------------------------------------------
// GIMBAL-001 stage C2-A diagnostic Zero Setting, CAN_Dn_PNU_GZRO.
//
// WHAT IS AND IS NOT COVERED HERE, so the gap is visible rather than assumed.  The
// sequence itself - request, transmit acceptance, the post-acceptance baseline, the
// confirmation window, the latch and the movement abort - lives in zero_diag_run() and
// zero_diag_watch(), which GCS_SEND_TEXT on every branch.  GCS::_singleton is nullptr in
// this binary, so calling either one SEGFAULTS, for the reason recorded at the top of this
// file.  Those cases are covered in SITL, where a GCS exists, and the division is recorded
// in ISSUES.md A19.
//
// What IS reachable is the part that decides whether the sequence can run at all, and the
// part that decides what the hold commands once it has - which between them carry the two
// safety properties: nothing moves before every axis has confirmed, and the production
// zero lockout is untouched by any of it.

// GZRO and GRUN are both opt-in, and C2-A is not something a production build can wander
// into.  Defaults come from AP_Param::setup_object_defaults() on the one frontend.
TEST(PNUGimbalGzro, Z1_DefaultsAreOff)
{
    EXPECT_EQ(0U, unsigned(gimbal().frontend().get_gimbal_zero_diag()))
        << "CAN_Dn_PNU_GZRO must default to 0";
    EXPECT_EQ(0U, unsigned(gimbal().frontend().get_gimbal_run_probe()))
        << "CAN_Dn_PNU_GRUN must default to 0";
    EXPECT_EQ(0U, unsigned(gimbal().frontend().get_gimbal_commission()))
        << "CAN_Dn_PNU_GCMI must default to 0";
}

// The two state gates need no new test either.  allow_motion() excluding ALIGN is THE
// safety property the whole sequence rests on - no positive speed limit can leave the FC
// while any axis is still unconfirmed, because the zero phase runs in a state that cannot
// command motion at all - and allow_transmit() returning any_pending() in FAULT is what
// stops a motion command following an abort.  Both are already covered, across every
// state, by MotionIsAllowedInHoldAndInNoNewStateBesides above.  GZRO changes neither, and
// those tests continuing to pass is the evidence.

// The production lockout needs no new test: zero_allowed() is unchanged by this feature
// and is already covered above - zero_diag_send() bypasses it from one call site rather
// than relaxing it, so those tests continuing to pass IS the evidence that it still
// refuses everywhere it refused before, the commissioning FAULT included.

// GZRO = 0 PRESERVES THE PREVIOUS BEHAVIOUR.  With the diagnostic off, the hold still seeds
// its target from the measured angle, which is what shipped and what every earlier test and
// SITL run exercised.  The 0.0 rad target is reachable only through the zero path.
TEST(PNUGimbalGzro, Z5_HoldSeedsFromFeedbackWhenGzroOff)
{
    TestBackend &b = gimbal();
    b.set_gzro(false);
    b.set_feedback(0, 7.5f);
    b.set_feedback(1, -3.25f);
    b.set_feedback(2, 11.0f);

    b.seed_hold();

    EXPECT_NEAR(7.5f, b.motor_target_deg(0), 1e-3)
        << "with GZRO off the hold must command the measured angle, as before";
    EXPECT_NEAR(-3.25f, b.motor_target_deg(1), 1e-3);
    EXPECT_NEAR(11.0f, b.motor_target_deg(2), 1e-3);

    // and the hold opens the command on every axis, which is what lets the speed limit out
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        EXPECT_TRUE(b.target_is_valid(axis));
        EXPECT_NEAR(0.0f, b.motor_target_vel_degs(axis), 1e-6)
            << "Pos-Vel takes its speed from PVEL; this field must stay zero";
    }
}

// ---------------------------------------------------------------------------
// GIMBAL-005a stage 5: Pos-Vel homing, torque supervision and operator trim
//
// WHAT IS REACHABLE HERE, and it is the same boundary the rest of this file works to:
// torque_confirmed() and homing_ramp() are pure, so they run.  homing_endpoint_reached(),
// run_torque_watch() and the phase machine all report to a GCS that does not exist in this
// binary, so they do NOT run here and are exercised in SITL instead.  A helper passing is
// not the integration passing - see ISSUES.md.
// ---------------------------------------------------------------------------

// The backend is the file's shared instance - it needs a frontend and there is one - so
// SetUp() puts every piece of state this suite touches back to a known value rather than
// relying on a fresh object.
class PNUGimbalStage5 : public ::testing::Test {
protected:
    void SetUp(void) override
    {
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            b.configure(axis, 30.0f, 1.0f);
            b.set_fb_torque(axis, 0.0f, 1);
            b.reset_torque(axis);
            b.set_trim_rad(axis, 0.0f);
        }
        b.set_posvel_homing(true);
        b.set_homing_vel(2.0f);
        b.set_run_probe(false);
    }
    TestBackend &b = gimbal();
};

// ---- the five-sample torque confirmation ---------------------------------------------

TEST_F(PNUGimbalStage5, S5_1_FourQualifyingSamplesDoNotConfirmAndTheFifthDoes)
{
    for (uint32_t i = 1; i <= 4; i++) {
        b.set_fb_torque(0, 0.25f, i);
        EXPECT_FALSE(b.confirm_torque(0, 0.2f))
            << "sample " << i << " of 5 must not confirm - four is not five";
    }
    EXPECT_EQ(4, b.torque_count(0));

    b.set_fb_torque(0, 0.25f, 5);
    EXPECT_TRUE(b.confirm_torque(0, 0.2f)) << "the fifth distinct qualifying sample confirms";
}

TEST_F(PNUGimbalStage5, S5_2_ARepeatedFrameIsNotASecondSample)
{
    // one frame, read ten times.  If ticks counted rather than frames this would confirm
    // twice over, which is the bias homing_stalled() was written to avoid.
    for (int i = 0; i < 10; i++) {
        b.set_fb_torque(0, 0.9f, 7);
        EXPECT_FALSE(b.confirm_torque(0, 0.2f)) << "re-reading frame 7 is not new evidence";
    }
    EXPECT_EQ(1, b.torque_count(0)) << "ten ticks, one frame, one sample";
}

TEST_F(PNUGimbalStage5, S5_3_ASampleUnderThresholdResetsTheRun)
{
    for (uint32_t i = 1; i <= 4; i++) {
        b.set_fb_torque(0, 0.25f, i);
        b.confirm_torque(0, 0.2f);
    }
    EXPECT_EQ(4, b.torque_count(0));

    b.set_fb_torque(0, 0.05f, 5);     // one sample back under
    EXPECT_FALSE(b.confirm_torque(0, 0.2f));
    EXPECT_EQ(0, b.torque_count(0)) << "consecutive, not cumulative";

    // and the run has to start again from one
    for (uint32_t i = 6; i <= 9; i++) {
        b.set_fb_torque(0, 0.25f, i);
        EXPECT_FALSE(b.confirm_torque(0, 0.2f));
    }
    b.set_fb_torque(0, 0.25f, 10);
    EXPECT_TRUE(b.confirm_torque(0, 0.2f));
}

TEST_F(PNUGimbalStage5, S5_4_StaleAndInvalidSamplesDoNotContribute)
{
    for (uint32_t i = 1; i <= 4; i++) {
        b.set_fb_torque(0, 0.25f, i);
        b.confirm_torque(0, 0.2f);
    }

    // a stale sample: over threshold, but older than the freshness bound
    b.set_fb_torque(0, 0.9f, 5, AP_PNUGIMBAL_C2B_FB_MAX_AGE_MS + 50);
    EXPECT_FALSE(b.confirm_torque(0, 0.2f));
    EXPECT_EQ(0, b.torque_count(0)) << "an axis nobody can see is not an axis under load";

    // an invalid one does the same
    for (uint32_t i = 6; i <= 9; i++) {
        b.set_fb_torque(0, 0.25f, i);
        b.confirm_torque(0, 0.2f);
    }
    b.set_fb_torque(0, 0.9f, 10, 0, false);
    EXPECT_FALSE(b.confirm_torque(0, 0.2f));
    EXPECT_EQ(0, b.torque_count(0));
}

TEST_F(PNUGimbalStage5, S5_5_ADisabledThresholdNeverConfirmsAndHoldsNoEvidence)
{
    for (uint32_t i = 1; i <= 9; i++) {
        b.set_fb_torque(0, 5.0f, i);
        EXPECT_FALSE(b.confirm_torque(0, 0.0f)) << "RTRQ 0 disables the check outright";
    }
    EXPECT_EQ(0, b.torque_count(0))
        << "a disabled check must not sit at four waiting to be re-enabled";
}

TEST_F(PNUGimbalStage5, S5_6_AxesAreSupervisedIndependently)
{
    for (uint32_t i = 1; i <= 5; i++) {
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_ROLL, 0.25f, i);
        b.confirm_torque(AP_PNUGIMBAL_AXIS_ROLL, 0.2f);
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.01f, i);
        b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f);
    }
    EXPECT_EQ(5, b.torque_count(AP_PNUGIMBAL_AXIS_ROLL));
    EXPECT_EQ(0, b.torque_count(AP_PNUGIMBAL_AXIS_PITCH))
        << "a loaded roll must not confirm anything about pitch";
}

TEST_F(PNUGimbalStage5, S5_7_TheMagnitudeIsWhatCountsNotTheSign)
{
    for (uint32_t i = 1; i <= 5; i++) {
        b.set_fb_torque(0, -0.25f, i);    // pushing the other way
        b.confirm_torque(0, 0.2f);
    }
    EXPECT_EQ(5, b.torque_count(0)) << "a stop reached CCW loads the drive just as hard";
}

// ---- the leash ------------------------------------------------------------------------

TEST_F(PNUGimbalStage5, S5_8_TheCommandNeverLeadsTheMeasurementByMoreThanTheLeash)
{
    b.set_fb_torque(0, 0.0f, 1);
    b.ramp_reset(0);

    // the axis is jammed: feedback keeps arriving, the angle never changes
    for (uint32_t i = 2; i <= 200; i++) {
        b.set_fb_torque(0, 0.3f, i);
        b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
        b.set_fb_torque(0, 0.3f, i);
        b.ramp(0, true);
        EXPECT_LE(b.ramp_cmd_deg(), AP_PNUGIMBAL_HOMING_LEAD_DEG + 1e-3)
            << "frame " << i << ": a blocked axis must not drag the command away with it";
    }
    EXPECT_NEAR(AP_PNUGIMBAL_HOMING_LEAD_DEG, b.ramp_cmd_deg(), 1e-3)
        << "it should settle exactly one leash ahead, which is what bounds the torque";
}

TEST_F(PNUGimbalStage5, S5_9_TheRampAdvancesOnNewFramesAndNotOnTicks)
{
    b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
    b.set_fb_torque(0, 0.0f, 1);
    b.ramp_reset(0);

    for (int i = 0; i < 50; i++) {
        b.ramp(0, true);                        // same frame, fifty ticks
    }
    EXPECT_NEAR(0.0f, b.ramp_cmd_deg(), 1e-6)
        << "with no new feedback the command must not move at all";
}

TEST_F(PNUGimbalStage5, S5_10_AMovingAxisIsFollowedRatherThanOutrun)
{
    b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
    b.set_fb_torque(0, 0.0f, 1);
    b.ramp_reset(0);

    // the axis tracks nicely: each new frame it has moved most of a leash
    float measured = 0.0f;
    for (uint32_t i = 2; i <= 60; i++) {
        measured += AP_PNUGIMBAL_HOMING_LEAD_DEG * 0.9f;
        b.set_feedback_at(0, measured, 1, AP_HAL::millis());
        b.set_fb_torque(0, 0.02f, i);
        b.ramp(0, true);
        EXPECT_LE(b.ramp_cmd_deg() - measured, AP_PNUGIMBAL_HOMING_LEAD_DEG + 1e-3);
    }
    EXPECT_GT(b.ramp_cmd_deg(), 40.0f) << "a moving axis must actually get somewhere";
}

TEST_F(PNUGimbalStage5, S5_11_AnOverrunReSeatsTheCommandRatherThanFightingIt)
{
    b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
    b.set_fb_torque(0, 0.0f, 1);
    b.ramp_reset(0);

    // gravity takes the axis well past the command
    b.set_feedback_at(0, 20.0f, 1, AP_HAL::millis());
    b.set_fb_torque(0, 0.0f, 2);
    b.ramp(0, true);

    EXPECT_NEAR(20.0f, b.ramp_cmd_deg(), AP_PNUGIMBAL_HOMING_LEAD_DEG + 1e-3)
        << "the command must re-seat on the measurement, not drag back against the payload";
}

TEST_F(PNUGimbalStage5, S5_12_TheLeashWorksInBothDirections)
{
    b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
    b.set_fb_torque(0, 0.0f, 1);
    b.ramp_reset(0);

    for (uint32_t i = 2; i <= 200; i++) {
        b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
        b.set_fb_torque(0, 0.3f, i);
        b.ramp(0, false);
        EXPECT_GE(b.ramp_cmd_deg(), -AP_PNUGIMBAL_HOMING_LEAD_DEG - 1e-3);
    }
    EXPECT_NEAR(-AP_PNUGIMBAL_HOMING_LEAD_DEG, b.ramp_cmd_deg(), 1e-3);
}

TEST_F(PNUGimbalStage5, S5_13_TheRampCarriesTheApproachSpeedAsItsLimit)
{
    b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
    b.set_fb_torque(0, 0.0f, 2);
    b.ramp_reset(0);
    b.ramp(0, true);

    EXPECT_NEAR(2.0f, b.cmd_vel_degs(0), 1e-3)
        << "Pos-Vel reads the velocity field as the speed limit; HVEL is what belongs there";
}

TEST_F(PNUGimbalStage5, S5_19_TheSpeedLimitFollowsHVELAndIsNotAConstant)
{
    // A29.12.  The ramp must put the CONFIGURED approach speed in the velocity field, not a
    // fixed number: send_motion() now forwards a positive field as the Pos-Vel speed limit,
    // so a constant here would silently pin every homing run to one speed - which is exactly
    // the defect this test exists to catch.
    for (const float hvel_degs : {1.0f, 2.0f, 7.5f}) {
        b.set_homing_vel(hvel_degs);
        b.set_feedback_at(0, 0.0f, 1, AP_HAL::millis());
        b.set_fb_torque(0, 0.0f, 2);
        b.ramp_reset(0);
        b.ramp(0, true);

        EXPECT_NEAR(hvel_degs, b.cmd_vel_degs(0), 1e-3)
            << "the speed limit on the wire must be HVEL, here " << hvel_degs << " deg/s";
    }
}


// ---------------------------------------------------------------------------------------
// GIMBAL-005a stage 5, A29.14: DIRECTION ACROSS ALL EIGHT COMBINATIONS.
//
// DRLL/DPIT/DYAW are 0:Normal and 1:Reversed, and AP_PNU_CAN::get_axis_direction() turns
// that into the +-1 this layer multiplies by.  The reversed case is the one nobody can
// check by eye, and the mount is still undergoing mechanical change - so every axis is
// exercised in both senses, together, with an ASYMMETRIC non-zero midpoint offset per axis
// so that a transform which only happens to work at offset 0 cannot pass.
// ---------------------------------------------------------------------------------------

class PNUGimbalDirection : public ::testing::Test
{
protected:
    TestBackend &b = gimbal();

    static float offset_deg_for(uint8_t axis)
    {
        // deliberately different per axis, none zero, not symmetric about zero
        const float v[AP_PNUGIMBAL_NUM_AXES] = {7.5f, -4.25f, 11.0f};
        return v[axis];
    }
    static constexpr float MECH_DEG = 30.0f;

    void setup_combo(uint8_t combo)
    {
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            b.configure(axis, MECH_DEG, (combo & (1U << axis)) ? -1.0f : 1.0f);
            b.inject_offset(axis, offset_deg_for(axis));
            b.set_trim_rad(axis, 0.0f);
        }
    }
};

TEST_F(PNUGimbalDirection, D1_RoundTripIsIdentityInAllEightCombinations)
{
    for (uint8_t combo = 0; combo < 8; combo++) {
        setup_combo(combo);
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            const float dir = (combo & (1U << axis)) ? -1.0f : 1.0f;
            const float off = radians(offset_deg_for(axis));

            for (const float mount_deg : {-29.0f, -12.5f, 0.0f, 3.75f, 28.0f}) {
                const float motor = TestBackend::m2motor(
                    radians(mount_deg), dir, off, radians(MECH_DEG));
                const float back = TestBackend::m2mount(motor, dir, off);
                EXPECT_NEAR(mount_deg, degrees(back), 1e-3)
                    << "combo " << int(combo) << " axis " << int(axis)
                    << ": the two frames must be exact inverses";
            }
        }
    }
}

TEST_F(PNUGimbalDirection, D2_ReversedInvertsAboutTheMidpointNotAboutZero)
{
    const float off = radians(offset_deg_for(0));
    const float fwd = TestBackend::m2motor(radians(10.0f), 1.0f, off,
                                                           radians(MECH_DEG));
    const float rev = TestBackend::m2motor(radians(10.0f), -1.0f, off,
                                                           radians(MECH_DEG));
    EXPECT_NEAR(10.0f, degrees(fwd - off), 1e-3);
    EXPECT_NEAR(-10.0f, degrees(rev - off), 1e-3);
    EXPECT_NEAR(degrees(off), degrees((fwd + rev) * 0.5f), 1e-3)
        << "the two senses straddle the MIDPOINT; straddling zero would mean the offset "
           "was lost";
}

TEST_F(PNUGimbalDirection, D3_TheMotorIntervalTravelsWithTheOffsetInBothSenses)
{
    for (const float dir : {1.0f, -1.0f}) {
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            const float off = radians(offset_deg_for(axis));
            const float hi = TestBackend::m2motor(radians(500.0f), dir, off,
                                                                  radians(MECH_DEG));
            const float lo = TestBackend::m2motor(radians(-500.0f), dir, off,
                                                                  radians(MECH_DEG));
            EXPECT_NEAR(offset_deg_for(axis) + dir * MECH_DEG, degrees(hi), 1e-3);
            EXPECT_NEAR(offset_deg_for(axis) - dir * MECH_DEG, degrees(lo), 1e-3);
            EXPECT_NEAR(offset_deg_for(axis), degrees((hi + lo) * 0.5f), 1e-3)
                << "the permitted motor interval is centred on the midpoint either way";
        }
    }
}

TEST_F(PNUGimbalDirection, D4_RateAndTorqueCarryTheSignButNeverTheOffset)
{
    for (uint8_t combo = 0; combo < 8; combo++) {
        setup_combo(combo);
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            const float dir = (combo & (1U << axis)) ? -1.0f : 1.0f;

            b.set_feedback(axis, 0.0f, 1);
            b.set_fb_vel(axis, radians(4.0f));
            b.set_fb_torque(axis, 0.25f, axis + 1);

            AP_PNUGimbal_Feedback fb{};
            ASSERT_TRUE(b.get_feedback(axis, fb));

            EXPECT_NEAR(4.0f * dir, degrees(fb.velocity_rads), 1e-3)
                << "combo " << int(combo) << ": a rate is translation invariant";
            EXPECT_NEAR(0.25f * dir, fb.torque_nm, 1e-4)
                << "combo " << int(combo) << ": so is a torque";
        }
    }
}

TEST_F(PNUGimbalDirection, D5_FeedbackPositionBacksOutTheMidpointInBothSenses)
{
    for (uint8_t combo = 0; combo < 8; combo++) {
        setup_combo(combo);
        for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
            const float dir = (combo & (1U << axis)) ? -1.0f : 1.0f;
            const float off = offset_deg_for(axis);

            // an encoder sitting exactly on the measured midpoint is 0 deg of MOUNT angle,
            // whichever way the axis is wired
            b.set_feedback(axis, off, 1);
            AP_PNUGimbal_Feedback fb{};
            ASSERT_TRUE(b.get_feedback(axis, fb));
            EXPECT_NEAR(0.0f, degrees(fb.position_rad), 1e-3)
                << "combo " << int(combo) << ": the midpoint IS mount zero";

            // and 6 deg of motor travel off the midpoint is +-6 deg of mount angle
            b.set_feedback(axis, off + 6.0f, 1);
            ASSERT_TRUE(b.get_feedback(axis, fb));
            EXPECT_NEAR(6.0f * dir, degrees(fb.position_rad), 1e-3);
        }
    }
}

TEST_F(PNUGimbalDirection, D6_TrimIsAMountAngleAppliedOnceInBothSenses)
{
    // +2 deg of trim must move the PAYLOAD the same way however the motor is wired, which
    // means the motor target moves the opposite way on a reversed axis.
    for (const float dir : {1.0f, -1.0f}) {
        b.configure(AP_PNUGIMBAL_AXIS_ROLL, MECH_DEG, dir);
        b.inject_offset(AP_PNUGIMBAL_AXIS_ROLL, offset_deg_for(0));
        b.set_trim_rad(AP_PNUGIMBAL_AXIS_ROLL, 2.0f);   // the setter takes DEGREES

        AP_PNUGimbal_Target t{};
        t.position_rad = radians(5.0f);
        b.set_target(AP_PNUGIMBAL_AXIS_ROLL, t);

        EXPECT_NEAR(offset_deg_for(0) + dir * 7.0f,
                    b.motor_target_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-3)
            << "5 + 2 deg of mount angle, rotated and translated - applied exactly once";
    }
}

TEST_F(PNUGimbalDirection, D7_TrimCannotPushTheTargetPastTheMechanicalLimit)
{
    for (const float dir : {1.0f, -1.0f}) {
        b.configure(AP_PNUGIMBAL_AXIS_ROLL, MECH_DEG, dir);
        b.inject_offset(AP_PNUGIMBAL_AXIS_ROLL, offset_deg_for(0));
        b.set_trim_rad(AP_PNUGIMBAL_AXIS_ROLL, 25.0f);  // the setter takes DEGREES

        AP_PNUGimbal_Target t{};
        t.position_rad = radians(20.0f);   // 45 deg of demand against a 30 deg limit
        b.set_target(AP_PNUGIMBAL_AXIS_ROLL, t);

        EXPECT_NEAR(offset_deg_for(0) + dir * MECH_DEG,
                    b.motor_target_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-3)
            << "the clamp is DOWNSTREAM of trim, so no trim value can command past a stop";
    }
}

TEST_F(PNUGimbalDirection, D8_TheMidpointIsEncoderFrameAndTheSearchIgnoresDirection)
{
    // Homing measures PHYSICAL stops through the encoder, so the midpoint of the two
    // measured endpoints is the same MOTOR angle whichever way the axis is wired.
    // Direction enters only afterwards, mapping mount targets onto that midpoint.
    for (const float dir : {1.0f, -1.0f}) {
        b.configure(AP_PNUGIMBAL_AXIS_ROLL, MECH_DEG, dir);
        b.force_state(AP_PNUGimbal_Backend::State::HOMING);
        b.set_feedback(AP_PNUGIMBAL_AXIS_ROLL, 1.0f, 1);
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_ROLL, 0.0f, 9, 0);

        const char *reason = nullptr;
        ASSERT_TRUE(b.try_latch(AP_PNUGIMBAL_AXIS_ROLL, 1.0f, reason)) << reason;
        EXPECT_NEAR(1.0f, b.offset_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-3)
            << "the latched midpoint is an encoder-frame quantity; dir must not touch it";
        EXPECT_TRUE(b.offset_valid(AP_PNUGIMBAL_AXIS_ROLL));
    }
}

TEST_F(PNUGimbalDirection, D9_TheMidpointLatchRefusesOutsideHomingInEitherSense)
{
    // the guards are not direction-dependent either, and a midpoint latched from the wrong
    // state or a stale frame is a midpoint measured from nothing
    for (const float dir : {1.0f, -1.0f}) {
        b.configure(AP_PNUGIMBAL_AXIS_ROLL, MECH_DEG, dir);
        b.force_state(AP_PNUGimbal_Backend::State::RUN);
        b.set_feedback(AP_PNUGIMBAL_AXIS_ROLL, 1.0f, 1);
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_ROLL, 0.0f, 9, 0);

        const char *reason = nullptr;
        EXPECT_FALSE(b.try_latch(AP_PNUGIMBAL_AXIS_ROLL, 1.0f, reason))
            << "a midpoint must only be latched by the search that measured it";
        EXPECT_FALSE(b.offset_valid(AP_PNUGIMBAL_AXIS_ROLL))
            << "a refused latch must leave the offset untouched, not half-applied";

        // and INVALID feedback is refused in HOMING too.  Invalid rather than stale on
        // purpose: an age is measured against AP_HAL::millis(), which is only a few
        // hundred ms into a test binary, so subtracting a large age UNDERFLOWS and the
        // frame reads as fresh - the same trap the stage 5 torque tests hit.
        b.force_state(AP_PNUGimbal_Backend::State::HOMING);
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_ROLL, 0.0f, 10, 0, /*valid=*/false);
        EXPECT_FALSE(b.try_latch(AP_PNUGIMBAL_AXIS_ROLL, 1.0f, reason))
            << "a midpoint cannot be measured from a frame that never arrived";
    }
}

// ---- trim ------------------------------------------------------------------------------

TEST_F(PNUGimbalStage5, S5_14_TrimOffsetsTheTargetExactlyOnce)
{
    b.set_trim_rad(AP_PNUGIMBAL_AXIS_ROLL, 2.5f);

    AP_PNUGimbal_Target t;
    t.position_rad = radians(10.0f);
    b.set_target(AP_PNUGIMBAL_AXIS_ROLL, t);

    EXPECT_NEAR(12.5f, b.motor_target_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-3)
        << "once, not twice and not never";
}

TEST_F(PNUGimbalStage5, S5_15_TrimCannotCommandPastTheMechanicalStop)
{
    b.set_trim_rad(AP_PNUGIMBAL_AXIS_ROLL, 25.0f);

    AP_PNUGimbal_Target t;
    t.position_rad = radians(28.0f);            // 28 + 25 is well outside +-30
    b.set_target(AP_PNUGIMBAL_AXIS_ROLL, t);

    EXPECT_NEAR(30.0f, b.motor_target_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-3)
        << "the mechanical clamp is downstream of the trim, and that is the point";
}

TEST_F(PNUGimbalStage5, S5_16_TrimDoesNotTouchTheMidpointOffset)
{
    b.inject_offset(AP_PNUGIMBAL_AXIS_ROLL, 4.0f);
    const float before = b.offset_deg(AP_PNUGIMBAL_AXIS_ROLL);

    b.set_trim_rad(AP_PNUGIMBAL_AXIS_ROLL, 3.0f);
    AP_PNUGimbal_Target t;
    t.position_rad = radians(5.0f);
    b.set_target(AP_PNUGIMBAL_AXIS_ROLL, t);

    EXPECT_NEAR(before, b.offset_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-6)
        << "a pointing trim is not a mechanical midpoint and must never become one";
    EXPECT_TRUE(b.offset_valid(AP_PNUGIMBAL_AXIS_ROLL));
}

TEST_F(PNUGimbalStage5, S5_17_TrimIsPerAxis)
{
    b.set_trim_rad(AP_PNUGIMBAL_AXIS_ROLL, 1.0f);
    b.set_trim_rad(AP_PNUGIMBAL_AXIS_PITCH, -2.0f);
    b.set_trim_rad(AP_PNUGIMBAL_AXIS_YAW, 3.0f);

    AP_PNUGimbal_Target t;
    t.position_rad = 0.0f;
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        b.set_target(axis, t);
    }
    EXPECT_NEAR(1.0f, b.motor_target_deg(AP_PNUGIMBAL_AXIS_ROLL), 1e-3);
    EXPECT_NEAR(-2.0f, b.motor_target_deg(AP_PNUGIMBAL_AXIS_PITCH), 1e-3);
    EXPECT_NEAR(3.0f, b.motor_target_deg(AP_PNUGIMBAL_AXIS_YAW), 1e-3);
}

TEST_F(PNUGimbalStage5, S5_18_MITHomingStillUsesTheAngleOnlyTestAlone)
{
    b.set_posvel_homing(false);
    EXPECT_FALSE(b.posvel_homing()) << "MIT must keep Appendix 1 item 4 unchanged";
    b.set_posvel_homing(true);
    EXPECT_TRUE(b.posvel_homing());
}

// ---------------------------------------------------------------------------------------
// A30 : the directional travel gate, and the endpoint plausibility bounds.
//
// The 2026-12-18 hardware run is the subject.  Roll entered SEEK_CCW resting on the CW stop
// at +34.583 deg, moved 0.049 deg in 1000 ms - the whole HSTL dwell - with torque at a fifth
// of HTRQ, and the dwell called it the opposite endpoint.  BACKOFF_CCW then pushed back into
// the stop it had never left and the contact-release check faulted at 0.2027 Nm.
//
// REACHABILITY, as A29.11 drew it.  homing_endpoint_reached() and the phase machine call
// GCS_SEND_TEXT and cannot link here; these tests cover the two pure halves the gate is
// built from, and SITL covers their integration.  A helper passing is not the gate passing.
// ---------------------------------------------------------------------------------------

TEST_F(PNUGimbalStage5, S5_19_TravelGateRejectsTheHardwareFalseEndpoint)
{
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.clear_travel_seen();

    // the phase began on the CW stop, and SEEK_CCW asks for the negative direction
    b.set_phase_start_deg(34.583f);
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 34.534f, 1, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, false);
    EXPECT_FALSE(b.travel_seen())
        << "0.049 deg is a tenth of HRTOL and must not satisfy the gate";
}

TEST_F(PNUGimbalStage5, S5_20_TravelGateIsSignedNotAbsolute)
{
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.clear_travel_seen();
    b.set_phase_start_deg(34.583f);

    // THE WRONG WAY, and further than the threshold.  A drive unwinding against the stop it
    // leans on creeps like this; it is not an approach to the opposite stop.
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 36.583f, 1, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, false);
    EXPECT_FALSE(b.travel_seen()) << "2 deg the wrong way is not 2 deg of approach";

    // and the same distance the right way does satisfy it
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 32.583f, 2, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, false);
    EXPECT_TRUE(b.travel_seen());
}

TEST_F(PNUGimbalStage5, S5_21_TravelGateOpensExactlyAtHRTOL)
{
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);

    // just short
    b.clear_travel_seen();
    b.set_phase_start_deg(0.0f);
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 0.49f, 1, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, true);
    EXPECT_FALSE(b.travel_seen());

    // at the threshold
    b.clear_travel_seen();
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 0.5f, 2, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, true);
    EXPECT_TRUE(b.travel_seen());
}

TEST_F(PNUGimbalStage5, S5_22_TheReseekBackoffAlwaysSatisfiesTheGate)
{
    // init() refuses a configuration where HRTOL is not smaller than the backoff distance,
    // so the shortest legitimate seek - a RESEEK, which travels one backoff - can always
    // open the gate.  Yaw is the tight case: 2% of 40 deg is 0.8 deg against 0.5 deg.
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.configure(AP_PNUGIMBAL_AXIS_YAW, 20.0f, 1.0f);

    const float backoff_deg = 2.0f * 20.0f * AP_PNUGIMBAL_HOMING_BACKOFF_FRAC;
    EXPECT_GT(backoff_deg, 0.5f) << "init() guarantees this; if it fails the gate is wrong";

    b.clear_travel_seen();
    b.set_phase_start_deg(0.0f);
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_YAW, backoff_deg, 1, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_YAW, true);
    EXPECT_TRUE(b.travel_seen());
}

TEST_F(PNUGimbalStage5, S5_23_TravelGateArmsTheDwellWhereTheAxisSetOff)
{
    // the dwell must not count time spent stationary BEFORE the axis started moving
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.clear_travel_seen();
    b.set_phase_start_deg(10.0f);
    b.set_stall_ref(10.0f, 1u);                   // a stale, long-running dwell

    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 9.0f, 1, AP_HAL::millis());

    // BRACKETED, not "greater than 1".  The old assertion read EXPECT_GT(.., 1u), which is
    // a statement about how long this PROCESS has been running: shuffled into the first
    // millisecond of the binary it fails, and it never did say the dwell restarted NOW.
    const uint32_t t0 = AP_HAL::millis();
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, false);
    const uint32_t t1 = AP_HAL::millis();

    ASSERT_TRUE(b.travel_seen());
    EXPECT_NEAR(9.0f, b.stall_ref_deg(), 1e-3) << "dwell reference moves to where we are";
    EXPECT_GE(b.stall_ref_ms(), t0) << "and the dwell clock restarts at the moment it set off";
    EXPECT_LE(b.stall_ref_ms(), t1);
}

TEST_F(PNUGimbalStage5, S5_24_TravelGateIgnoresInvalidFeedback)
{
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.clear_travel_seen();
    b.set_phase_start_deg(0.0f);
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_ROLL, 10.0f, 1, AP_HAL::millis());
    b.clear_feedback(AP_PNUGIMBAL_AXIS_ROLL);
    b.update_travel(AP_PNUGIMBAL_AXIS_ROLL, true);
    EXPECT_FALSE(b.travel_seen()) << "a stale reading is not evidence of travel";
}

TEST_F(PNUGimbalStage5, S5_25_StartTimeoutIsBoundedAndBuiltFromExistingQuantities)
{
    // lead/HVEL + 2 x HSTL + SLACK.  At the shipped defaults: 500 + 2000 + 2000.
    b.set_homing_vel(2.0f);
    b.set_stall_ms(1000);
    EXPECT_EQ(4500u, b.start_timeout_ms());

    // it scales with the operator's own HVEL rather than fixing a number that suits one
    b.set_homing_vel(10.0f);
    EXPECT_EQ(4100u, b.start_timeout_ms());

    // ...and with HSTL, because it exists to be comfortably longer than the dwell
    b.set_homing_vel(2.0f);
    b.set_stall_ms(2000);
    EXPECT_EQ(6500u, b.start_timeout_ms());

    // far below the sweep timeout it replaces for this question: 60 deg at HVEL 2 is 62 s
    b.set_stall_ms(1000);
    EXPECT_LT(b.start_timeout_ms(), 62000u);
}

TEST_F(PNUGimbalStage5, S5_26_StartTimeoutSurvivesAZeroApproachSpeed)
{
    // init() refuses HVEL <= 0, but the helper must not divide by it regardless
    b.set_homing_vel(0.0f);
    b.set_stall_ms(1000);
    EXPECT_EQ(4000u, b.start_timeout_ms());
}

TEST_F(PNUGimbalStage5, S5_27_EndpointSeparationBounds)
{
    b.configure(AP_PNUGIMBAL_AXIS_ROLL, 30.0f, 1.0f);
    b.set_margin_deg(5.0f);
    b.set_reconfirm_tol_deg(0.5f);
    b.set_range_tol_deg(3.0f);

    float min_deg = 0.0f;
    float max_deg = 0.0f;

    // the bounds themselves: 2 x (30 - 5) = 50, and 60 + HTOL
    EXPECT_TRUE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 58.0f, min_deg, max_deg));
    EXPECT_NEAR(50.0f, min_deg, 1e-3);
    EXPECT_NEAR(63.0f, max_deg, 1e-3);

    // THE HARDWARE CASE.  A CCW "endpoint" 0.05 deg from the CW one is not an endpoint,
    // and this is caught when it is proposed rather than four phases later.
    EXPECT_FALSE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 0.05f, min_deg, max_deg));

    // and the PNU_PMAX signature the check was written for, at about twice nominal
    EXPECT_FALSE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 120.0f, min_deg, max_deg));

    // Just inside each boundary, NOT exactly on it.  2 x (radians(30) - radians(5)) and
    // radians(50) are not bit-identical, so an exactly-on-the-bound assertion would be
    // testing float rounding rather than the rule.  The same fuzz existed in VALIDATE
    // before this helper was extracted from it; a tenth of a degree is far below HTOL.
    EXPECT_TRUE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 50.01f, min_deg, max_deg));
    EXPECT_TRUE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 62.99f, min_deg, max_deg));
    EXPECT_FALSE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 49.9f, min_deg, max_deg));
    EXPECT_FALSE(b.plausible(AP_PNUGIMBAL_AXIS_ROLL, 63.1f, min_deg, max_deg));
}

TEST_F(PNUGimbalStage5, S5_28_EndpointSeparationBoundsArePerAxis)
{
    b.set_margin_deg(5.0f);
    b.set_range_tol_deg(3.0f);
    b.configure(AP_PNUGIMBAL_AXIS_YAW, 20.0f, 1.0f);

    float min_deg = 0.0f;
    float max_deg = 0.0f;
    EXPECT_TRUE(b.plausible(AP_PNUGIMBAL_AXIS_YAW, 39.0f, min_deg, max_deg));
    EXPECT_NEAR(30.0f, min_deg, 1e-3);
    EXPECT_NEAR(43.0f, max_deg, 1e-3);

    // a roll-sized separation on the yaw axis is the PNU_PMAX signature again
    EXPECT_FALSE(b.plausible(AP_PNUGIMBAL_AXIS_YAW, 60.0f, min_deg, max_deg));
}

// ---------------------------------------------------------------------------------------
// A31 : the travel prerequisite covers the TORQUE path too.
//
// 2026-12-18, pitch, firmware c6ccf9e9.  RESEEK_CW ended pressed against the CW stop at
// 0.2076 Nm.  SEEK_CCW began, the axis did not move, and five FRESH samples of that
// residual contact confirmed HTRQ about 50 ms later - the counters ARE reset at the phase
// change, so these were new readings.  The stationary test passed because the axis really
// was stationary, and the CW stop was accepted as the CCW endpoint.
//
// homing_endpoint_reached() cannot link here (A29.11), so these cover the pure halves: that
// the counter is reset when the gate opens, and that residual samples alone cannot fill it.
// ---------------------------------------------------------------------------------------

TEST_F(PNUGimbalStage5, S5_29_ResidualTorqueAloneFillsTheCounterInFiveFrames)
{
    // the defect's precondition, stated as a measurement: 0.2076 Nm against HTRQ 0.2 fills
    // the confirmation in five distinct frames and nothing about position is consulted
    b.reset_torque(AP_PNUGIMBAL_AXIS_PITCH);
    for (uint32_t f = 1; f <= 4; f++) {
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2076f, f);
        EXPECT_FALSE(b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f)) << "frame " << f;
    }
    b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2076f, 5);
    EXPECT_TRUE(b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f))
        << "five frames of residual contact confirm HTRQ - which is why the gate must "
           "come first, not why the threshold is wrong";
}

TEST_F(PNUGimbalStage5, S5_30_OpeningTheGateDropsTorqueGatheredBeforeDeparture)
{
    // Four samples of residual contact accumulated while still on the old stop, then the
    // axis sets off.  Those four must not survive: one more sample after departure must
    // NOT complete a confirmation.
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.clear_travel_seen();
    b.set_phase_start_deg(33.5f);
    b.reset_torque(AP_PNUGIMBAL_AXIS_PITCH);

    for (uint32_t f = 1; f <= 4; f++) {
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2076f, f);
        b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f);
    }
    EXPECT_EQ(4u, b.torque_count(AP_PNUGIMBAL_AXIS_PITCH));

    // departure: this is what homing_endpoint_reached() does on the opening tick
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_PITCH, 32.9f, 1, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_PITCH, false);
    ASSERT_TRUE(b.travel_seen());
    b.reset_torque(AP_PNUGIMBAL_AXIS_PITCH);
    EXPECT_EQ(0u, b.torque_count(AP_PNUGIMBAL_AXIS_PITCH));

    b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2076f, 5);
    EXPECT_FALSE(b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f))
        << "evidence from the stop being left must not confirm the stop being sought";
}

TEST_F(PNUGimbalStage5, S5_31_TheGateIsShutAtTheHardwarePitchDisplacement)
{
    // GIMB, 110.414 -> 110.454 : the axis moved 0.023 deg while the command reversed.  Far
    // below HRTOL, so neither path may accept whatever the torque reads.
    b.set_posvel_homing(true);
    b.set_reconfirm_tol_deg(0.5f);
    b.clear_travel_seen();
    b.set_phase_start_deg(33.517f);
    b.set_feedback_at(AP_PNUGIMBAL_AXIS_PITCH, 33.494f, 1, AP_HAL::millis());
    b.update_travel(AP_PNUGIMBAL_AXIS_PITCH, false);
    EXPECT_FALSE(b.travel_seen());

    // and the torque that was present is real, and still not evidence about this stop
    b.reset_torque(AP_PNUGIMBAL_AXIS_PITCH);
    for (uint32_t f = 1; f <= 5; f++) {
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2125f, f);
        b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f);
    }
    EXPECT_FALSE(b.travel_seen()) << "a confirmed torque does not open the travel gate";
}

TEST_F(PNUGimbalStage5, S5_32_RTRQSupervisionIsNotTheGateAndIsUnchanged)
{
    // The gate is about ACCEPTING AN ENDPOINT.  It must not be read as a torque limit, and
    // the independent supervision that bounds the push is a different threshold entirely.
    b.set_posvel_homing(true);
    b.reset_torque(AP_PNUGIMBAL_AXIS_PITCH);
    for (uint32_t f = 1; f <= 5; f++) {
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2076f, f);
        b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2f);
    }
    // the same samples against RTRQ, which is what supervision uses outside a seek
    b.reset_torque(AP_PNUGIMBAL_AXIS_PITCH);
    for (uint32_t f = 10; f <= 14; f++) {
        b.set_fb_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.2076f, f);
        EXPECT_FALSE(b.confirm_torque(AP_PNUGIMBAL_AXIS_PITCH, 0.6f))
            << "0.2076 Nm is nowhere near RTRQ and must not read as an abnormal load";
    }
}

// ---------------------------------------------------------------------------------------
// GIMBAL-012 : the RUN soft limit comes from what the mount MEASURED.
//
// 2026-12-18, Homing02.  All three axes homed.  Pitch measured 59.26 deg stop to stop, so
// its real half-travel is 29.63 - but MPIT is 30, so RUN was free to command 30.000 and
// hold 0.37 deg inside the stop until torque reached RTRQ and faulted the vehicle.
// ---------------------------------------------------------------------------------------

TEST_F(PNUGimbalStage5, S5_33_MeasuredTravelWinsWhenItIsTighterThanNominal)
{
    float limit = 0.0f;
    // the three hardware axes, with MARG 5
    ASSERT_TRUE(b.compute_run_limit(30.0f, 29.63f, 5.0f, limit));   // pitch
    EXPECT_NEAR(24.63f, limit, 0.01f);
    ASSERT_TRUE(b.compute_run_limit(30.0f, 29.80f, 5.0f, limit));   // roll
    EXPECT_NEAR(24.80f, limit, 0.01f);
    ASSERT_TRUE(b.compute_run_limit(20.0f, 20.20f, 5.0f, limit));   // yaw: nominal tighter
    EXPECT_NEAR(15.00f, limit, 0.01f);
}

TEST_F(PNUGimbalStage5, S5_34_NominalWinsWhenTheMountMeasuredMoreThanItClaims)
{
    // An axis that measures MORE than nominal does not get to use the extra: MRLL/MPIT/
    // MYAW are the operator's statement of what the structure may do, and a measurement
    // cannot widen it.
    float limit = 0.0f;
    ASSERT_TRUE(b.compute_run_limit(30.0f, 45.0f, 5.0f, limit));
    EXPECT_NEAR(25.0f, limit, 0.01f) << "min(nominal, measured) - MARG, nominal side";
}

TEST_F(PNUGimbalStage5, S5_35_TheMarginIsAppliedExactlyOnce)
{
    // MARG is also read by homing_travel_plausible() to judge a sweep.  The two uses must
    // not compound: 30 nominal with 5 of margin is 25 of operating range, not 20.
    float limit = 0.0f;
    ASSERT_TRUE(b.compute_run_limit(30.0f, 30.0f, 5.0f, limit));
    EXPECT_NEAR(25.0f, limit, 0.01f);
    // and the sweep bound that shares MARG is unchanged by any of this
    float min_deg = 0.0f, max_deg = 0.0f;
    b.set_mech_limit_deg(AP_PNUGIMBAL_AXIS_PITCH, 30.0f);
    b.set_margin_deg(5.0f);
    EXPECT_TRUE(b.plausible(AP_PNUGIMBAL_AXIS_PITCH, 59.26f, min_deg, max_deg));
    EXPECT_NEAR(50.0f, min_deg, 0.01f) << "2 * (30 - 5), the sweep rule";
}

TEST_F(PNUGimbalStage5, S5_36_NoOperatingRangeLeftIsRefusedNotZeroed)
{
    float limit = 123.0f;
    EXPECT_FALSE(b.compute_run_limit(30.0f, 4.0f, 5.0f, limit)) << "margin exceeds travel";
    EXPECT_FALSE(b.compute_run_limit(30.0f, 5.0f, 5.0f, limit)) << "exactly zero width";
    EXPECT_FALSE(b.compute_run_limit(0.0f, 29.6f, 5.0f, limit));
    EXPECT_FALSE(b.compute_run_limit(30.0f, nanf(""), 5.0f, limit));
}

TEST_F(PNUGimbalStage5, S5_37_LatchUsesHalfTheMeasuredTravelEitherWayRound)
{
    const char *reason = "";
    b.configure(AP_PNUGIMBAL_AXIS_PITCH, 30.0f, -1.0f);
    b.set_margin_deg(5.0f);
    // the hardware endpoints, pre-re-zero
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_PITCH, 33.49f, -25.77f, reason));
    EXPECT_NEAR(24.63f, b.run_limit_deg(AP_PNUGIMBAL_AXIS_PITCH), 0.01f);
    // swapping the endpoints is the same measurement
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_PITCH, -25.77f, 33.49f, reason));
    EXPECT_NEAR(24.63f, b.run_limit_deg(AP_PNUGIMBAL_AXIS_PITCH), 0.01f);
}

TEST_F(PNUGimbalStage5, S5_38_TheClampIsRunOnlyAndSymmetricAboutTheRezeroedOrigin)
{
    const char *reason = "";
    b.configure(AP_PNUGIMBAL_AXIS_PITCH, 30.0f, -1.0f);
    b.set_margin_deg(5.0f);
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_PITCH, 33.49f, -25.77f, reason));

    b.set_state_for_test(AP_PNUGimbal_Backend::State::RUN);
    EXPECT_NEAR(24.63f, b.soft_limit_deg(AP_PNUGIMBAL_AXIS_PITCH, 30.0f), 0.01f)
        << "the 2026-12-18 command, now bounded inside the measured stop";
    EXPECT_NEAR(-24.63f, b.soft_limit_deg(AP_PNUGIMBAL_AXIS_PITCH, -30.0f), 0.01f);
    EXPECT_NEAR(10.0f, b.soft_limit_deg(AP_PNUGIMBAL_AXIS_PITCH, 10.0f), 0.01f);

    // HOMING must reach the stops; clamping it would destroy the measurement
    b.set_state_for_test(AP_PNUGimbal_Backend::State::HOMING);
    EXPECT_NEAR(33.0f, b.soft_limit_deg(AP_PNUGIMBAL_AXIS_PITCH, 33.0f), 0.01f);
}

TEST_F(PNUGimbalStage5, S5_39_NoSilentFallbackToNominalWhenHomingWasRequired)
{
    b.configure(AP_PNUGIMBAL_AXIS_PITCH, 30.0f, -1.0f);
    b.set_homing_enabled(true);
    EXPECT_TRUE(b.limit_missing(AP_PNUGIMBAL_AXIS_PITCH))
        << "homing required and nothing measured: RUN must refuse, not use MPIT";

    const char *reason = "";
    b.set_margin_deg(5.0f);
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_PITCH, 33.49f, -25.77f, reason));
    EXPECT_FALSE(b.limit_missing(AP_PNUGIMBAL_AXIS_PITCH));

    // a mount that never homes has no measurement to wait for
    b.set_homing_enabled(false);
    b.configure(AP_PNUGIMBAL_AXIS_ROLL, 30.0f, 1.0f);
    EXPECT_FALSE(b.limit_missing(AP_PNUGIMBAL_AXIS_ROLL));
}

TEST_F(PNUGimbalStage5, S5_40_TheLimitDiesWithTheOriginItWasMeasuredFrom)
{
    const char *reason = "";
    b.configure(AP_PNUGIMBAL_AXIS_PITCH, 30.0f, -1.0f);
    b.set_margin_deg(5.0f);
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_PITCH, 33.49f, -25.77f, reason));
    ASSERT_TRUE(b.run_limit_ok(AP_PNUGIMBAL_AXIS_PITCH));
    b.set_homing_enabled(true);

    b.clear_origin_for_test();

    EXPECT_FALSE(b.run_limit_ok(AP_PNUGIMBAL_AXIS_PITCH));
    EXPECT_TRUE(b.limit_missing(AP_PNUGIMBAL_AXIS_PITCH))
        << "a bound centred on a zero that no longer exists is worse than none";
    b.set_state_for_test(AP_PNUGimbal_Backend::State::RUN);
    EXPECT_NEAR(30.0f, b.soft_limit_deg(AP_PNUGIMBAL_AXIS_PITCH, 30.0f), 0.01f)
        << "nothing to clamp with; the refusal is what protects the axis";
}

TEST_F(PNUGimbalStage5, S5_41_TheRefusalIsAnnouncedOnceAndRearmsWithANewLimit)
{
    b.configure(AP_PNUGIMBAL_AXIS_YAW, 20.0f, 1.0f);
    EXPECT_TRUE(b.refusal_due(AP_PNUGIMBAL_AXIS_YAW));
    EXPECT_FALSE(b.refusal_due(AP_PNUGIMBAL_AXIS_YAW)) << "every tick refuses; one says so";

    const char *reason = "";
    b.set_margin_deg(5.0f);
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_YAW, 20.2f, -20.2f, reason));
    EXPECT_TRUE(b.refusal_due(AP_PNUGIMBAL_AXIS_YAW))
        << "a fresh measurement re-arms the message for the next time it is lost";
}

TEST_F(PNUGimbalStage5, S5_42_TheTargetPathIsBoundedByTheMeasuredLimit)
{
    // end to end through set_target(): the exact 2026-12-18 case, DPIT = 1 so dir = -1,
    // mount -30 deg, which used to become motor +30.000.
    const char *reason = "";
    b.configure(AP_PNUGIMBAL_AXIS_PITCH, 30.0f, -1.0f);
    b.set_margin_deg(5.0f);
    ASSERT_TRUE(b.try_run_limit(AP_PNUGIMBAL_AXIS_PITCH, 33.49f, -25.77f, reason));
    b.set_state_for_test(AP_PNUGimbal_Backend::State::RUN);

    AP_PNUGimbal_Target t{};
    t.position_rad = radians(-30.0f);
    b.set_target(AP_PNUGIMBAL_AXIS_PITCH, t);
    EXPECT_NEAR(24.63f, b.motor_target_deg(AP_PNUGIMBAL_AXIS_PITCH), 0.01f)
        << "was +30.000, which is 0.37 deg past the measured stop";
}
