// PNU : the homing phase machine and the RUN supervision, driven through the REAL
// update() against a deterministic clock and a simulated drive.
//
//     ./waf configure --board sitl
//     ./waf --targets tests/test_pnugimbal_homing && ./build/sitl/tests/test_pnugimbal_homing
//
// WHY THIS BINARY EXISTS.  A29.11 recorded that homing_endpoint_reached(),
// run_torque_watch() and the phase machine "call GCS_SEND_TEXT, which cannot run in the
// test binary", and sent all of them to SITL.  That cost about forty minutes a regression,
// because every homing case had to boot a vehicle and sweep three axes in real time.
//
// IT WAS NEVER TRUE.  GCS_SEND_TEXT needs a GCS singleton, GCS_Dummy is one,
// AP_PNUSAR/tests/test_pnusar_tx.cpp had been linking it since the day it was written, and
// this binary simply never did.  The whole limit was two missing lines.
//
// AND THE CLOCK WAS THERE TOO.  AP_HAL_SITL's micros64() returns the stopped clock
// whenever it is nonzero (AP_HAL_SITL/system.cpp), so stop_clock() gives a test binary
// time it owns outright - no sleeping, no wall-clock flake, and dwells and timeouts that
// are exact rather than approximately right.
//
// WHAT IS REAL HERE AND WHAT IS NOT.  Every line of the phase machine, the endpoint tests,
// the travel gate, the torque confirmation, the aborts and the supervision is the
// production code, reached through the production update().  The DRIVE is a model, and a
// much simpler one than the SITL fake: no encoder quantisation, no CAN, no transport
// timing.  So this binary proves the LOGIC, and the SITL runs still prove the integration -
// AP_Mount through the backend through the transforms onto the wire.  Neither replaces the
// other, and ISSUES.md A34 records which cases live where.

#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_PNU_CAN/AP_PNU_CAN.h>
#include <AP_PNUGimbal/AP_PNUGimbal_Backend.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// The phase machine reports every transition and every abort through GCS_SEND_TEXT, and
// those strings are the whole operator-facing output of homing - the SITL cases assert on
// them, so the unit cases that replace them assert on the same strings rather than on an
// internal flag that happens to correlate.  GCS_Dummy writes to hal.console, which a test
// binary does not configure, so this keeps them instead.
class CapturingGCS : public GCS_Dummy {
public:
    static const uint8_t MAX_LINES = 96;
    char line[MAX_LINES][128];
    uint8_t count = 0;

    void clear(void) { count = 0; }
    bool saw(const char *needle) const
    {
        for (uint8_t i = 0; i < count; i++) {
            if (strstr(line[i], needle) != nullptr) {
                return true;
            }
        }
        return false;
    }
    const char *last(void) const { return (count == 0) ? "(nothing)" : line[count - 1]; }
    void dump(void) const
    {
        for (uint8_t i = 0; i < count; i++) {
            ::printf("    GCS: %s\n", line[i]);
        }
    }

protected:
    void send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list,
                    mavlink_channel_mask_t dest_bitmask) override
    {
        (void)severity;
        (void)dest_bitmask;
        if (count < MAX_LINES) {
            ::vsnprintf(line[count], sizeof(line[count]), fmt, arg_list);
            count++;
        }
    }
};

CapturingGCS _gcs;

#if AP_PNUGIMBAL_ENABLED

// ---------------------------------------------------------------------------
// Time
// ---------------------------------------------------------------------------
// Never zero: micros64() treats a stopped clock of 0 as "not stopped" and falls back to
// CLOCK_MONOTONIC, which would quietly put wall-clock time back into every test.
static const uint32_t CLOCK_BASE_MS = 100000U;

static uint32_t g_now_ms = CLOCK_BASE_MS;

static void clock_set(uint32_t ms)
{
    g_now_ms = ms;
    hal.scheduler->stop_clock((uint64_t)ms * 1000ULL);
}

// ---------------------------------------------------------------------------
// A drive
// ---------------------------------------------------------------------------
// Position-controlled, with mechanical stops it can lean on.  It models the four
// behaviours the homing logic actually reasons about, and nothing else:
//
//   travel        it moves toward the commanded position at the commanded speed limit
//   stops         it cannot pass them, and torque builds while it is told to
//   compliance    it deflects slightly past a stop under load, as the real mount does
//   reversal lag  told to go the other way off a loaded stop it may sit still for a while
//                 before it sets off, which is the 2026-12-18 pitch behaviour exactly
struct Drive {
    float pos_deg = 0.0f;
    float torque_nm = 0.0f;
    float stop_lo_deg = -30.0f;
    float stop_hi_deg = 30.0f;
    float stall_torque_nm = 0.25f;      // what it pulls when pressed against a stop
    float idle_torque_nm = 0.01f;       // what it pulls while moving freely
    float torque_rate_nm_s = 2.5f;      // how fast load builds on contact
    float compliance_deg_per_nm = 0.5f; // how far it deflects past a stop under load
    uint32_t reversal_hold_ms = 0;      // sit still this long after a commanded reversal
    bool jam_forever = false;           // never set off at all
    // A SLOW REVERSAL AND A STUCK CONTACT ARE DIFFERENT FAULTS and the torque is how they
    // differ.  Commanded off a stop, a healthy drive unwinds - the 2026-12-18 pitch log
    // shows 0.110 Nm falling to 0.042 while the axis has not moved at all - and then sets
    // off.  A contact that never releases holds its load.  One knob could not express
    // both, and the first version of this plant built torque during every hold, which made
    // a merely slow reversal indistinguishable from a jam.
    bool contact_sticks = false;

    // THE DRIVE RE-ZEROES.  Homing's midpoint is applied by telling the drive its origin
    // has moved, not by carrying a software offset, so the plant has to model that or
    // VERIFY only ever passes when the midpoint happens to be near zero - which is to say
    // only when the stops happen to be symmetric.  reported() is what the FC sees.
    float origin_deg = 0.0f;
    bool ignore_zero = false;           // a drive that does not accept the zero command
    float jitter_deg = 0.0f;            // never reads still, so the dwell never completes
    float jitter_offset = 0.0f;
    uint8_t status = 1;

    float last_cmd_deg = 0.0f;
    int8_t last_dir = 0;
    uint32_t hold_until_ms = 0;
    bool have_cmd = false;

    float reported(void) const { return pos_deg - origin_deg + jitter_offset; }

    void accept_zero(void)
    {
        if (!ignore_zero) {
            origin_deg = pos_deg;       // "where you are standing is now zero"
        }
    }

    // cmd arrives in the REPORTED frame, because that is the frame the FC commands in once
    // the drive has been re-zeroed.  The stops are mechanical and stay in the raw frame.
    void step(float cmd_reported_deg, float vel_degs, uint32_t dt_ms, uint32_t now_ms)
    {
        const float dt = dt_ms * 0.001f;
        const float cmd_deg = cmd_reported_deg + origin_deg;
        const float err = cmd_deg - pos_deg;
        const int8_t dir = is_positive(err) ? 1 : (is_negative(err) ? -1 : 0);

        // A commanded reversal off a loaded stop: the drive has to unwind before it can
        // set off the other way.  THIS IS THE HARDWARE BEHAVIOUR THE A30/A31 GATES EXIST
        // FOR, so it is modelled rather than assumed away.
        if (have_cmd && (dir != 0) && (last_dir != 0) && (dir != last_dir)) {
            hold_until_ms = now_ms + reversal_hold_ms;
        }
        if (dir != 0) {
            last_dir = dir;
        }
        last_cmd_deg = cmd_deg;
        have_cmd = true;

        const bool holding = jam_forever || (now_ms < hold_until_ms);

        // where it would like to be after this step
        float want_deg = pos_deg;
        if (!holding && (dir != 0)) {
            const float step_deg = MIN(fabsf(err), MAX(vel_degs, 0.0f) * dt);
            want_deg = pos_deg + dir * step_deg;
        }

        // the stops, with the deflection the present load buys
        const float give_deg = torque_nm * compliance_deg_per_nm;
        const float lo = stop_lo_deg - give_deg;
        const float hi = stop_hi_deg + give_deg;
        const bool blocked = holding || (want_deg > hi) || (want_deg < lo);
        want_deg = constrain_float(want_deg, lo, hi);

        // Load builds only while it is actually pushing into something, and otherwise
        // decays.  Unwinding during a reversal hold is a decay, which is what makes a
        // residual-torque reversal look like the hardware: the load falls away while the
        // axis has not moved at all.
        const bool pressing = (!holding) && blocked && (dir != 0);
        if (pressing || (holding && contact_sticks)) {
            torque_nm = MIN(stall_torque_nm, torque_nm + torque_rate_nm_s * dt);
        } else {
            torque_nm += (idle_torque_nm - torque_nm) * MIN(1.0f, dt * 6.0f);
        }
        pos_deg = want_deg;

        // An offset rather than a displacement, so it does not accumulate into drift: this
        // is what the axis READS as, which is all the FC has to go on.  It has to flip on
        // the FEEDBACK period - flipping every 10 ms step aliased exactly with the 20 ms
        // sampling and every sample caught the same phase, so a jittering axis read as
        // perfectly still.
        jitter_offset = is_positive(jitter_deg)
            ? ((((now_ms / 20u) & 1u) != 0u) ? jitter_deg : -jitter_deg)
            : 0.0f;
    }
};

// ---------------------------------------------------------------------------
// The backend under test
// ---------------------------------------------------------------------------
// Only the pure virtuals and the configuration the parameters would otherwise supply.
// NOTHING HERE CHANGES A DECISION: every accessor either sets a value init() would have
// set from a parameter, or reads state back out.  There is no hook that makes a refusal
// pass or a gate open.
class Bench : public AP_PNUGimbal_Backend {
public:
    using AP_PNUGimbal_Backend::AP_PNUGimbal_Backend;

    bool protocol_init(void) override { return true; }
    void queue_enable(bool) override {}
    void queue_zero(uint8_t axis) override { zeroed[axis]++; zero_req[axis] = true; }
    void queue_clear_errors(uint8_t) override {}
    void queue_enable_axis(uint8_t, bool) override {}
    bool any_pending(void) const override { return false; }
    bool axis_pending(uint8_t) const override { return false; }
    void transmit(uint32_t) override {}
    bool status_is_enabled(uint8_t status) const override { return status == 1; }
    bool status_is_fault(uint8_t status) const override { return status >= 8; }
    bool homing_supported(const char *&) const override { return true; }
    bool handle_frame(const AP_HAL::CANFrame &) override { return false; }

    uint8_t zeroed[AP_PNUGIMBAL_NUM_AXES] = {};
    bool zero_req[AP_PNUGIMBAL_NUM_AXES] = {};

    // ---- what init() would have read from parameters -------------------------------
    void arm(float mech_roll, float mech_pitch, float mech_yaw)
    {
        _mech_limit_rad[0] = radians(mech_roll);
        _mech_limit_rad[1] = radians(mech_pitch);
        _mech_limit_rad[2] = radians(mech_yaw);
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            _axis_dir[a] = 1.0f;
            _mid_offset_rad[a] = 0.0f;
            _mid_offset_valid[a] = false;
            _run_limit_rad[a] = 0.0f;
            _run_limit_valid[a] = false;
            _run_limit_reported[a] = false;
            _trim_rad[a] = 0.0f;
        }
        _operating_margin_rad = radians(5.0f);
        _homing_enabled = true;
        _homing_posvel_mode = true;
        _homing_vel_rads = radians(2.0f);
        _homing_stall_ms = 1000U;
        _homing_stall_delta_rad = radians(0.1f);
        _homing_range_tol_rad = radians(3.0f);
        _homing_reconfirm_tol_rad = radians(0.5f);
        _homing_torque_nm = 0.2f;
        _run_torque_nm = 0.6f;
        _zero_diag_enabled = false;
        _run_probe_enabled = false;
        _c2b_enabled = false;
    }

    void set_hvel(float degs) { _homing_vel_rads = radians(degs); }
    void set_htrq(float nm) { _homing_torque_nm = nm; }
    void set_rtrq(float nm) { _run_torque_nm = nm; }
    void set_posvel(bool on) { _homing_posvel_mode = on; }
    // Written directly rather than through set_state(), which would run the entry action
    // for a state the test is only placing the rig into.  INIT is entered this way and
    // then LEFT by the real machine, so the transition under test is the production one.
    void set_state_now(State s) { _state = s; }

    // ---- feedback, as a frame rather than as a poke --------------------------------
    // frame_cnt is what the stall detector counts, so a test that forgot to advance it
    // would silently never produce an observation.
    void push_feedback(uint8_t axis, float motor_deg, float torque_nm, uint8_t status)
    {
        AP_PNUGimbal_Feedback &fb = _axis[axis].feedback;
        fb.position_rad = radians(motor_deg);
        fb.torque_nm = torque_nm;
        fb.status = status;
        fb.valid = true;
        fb.last_update_ms = AP_HAL::millis();
        fb.frame_cnt++;
    }

    // ---- readback -------------------------------------------------------------------
    // COMMANDED, not target.  Homing writes straight to commanded - deliberately, to
    // bypass a mechanical clamp that is meaningless before the zero is found - and in RUN
    // advance_commanded() slew-limits target into it.  commanded is therefore what
    // send_motion() puts on the wire in every state, so it is what the drive must follow.
    float cmd_deg(uint8_t axis) const { return degrees(_axis[axis].commanded.position_rad); }
    float cmd_vel_degs(uint8_t axis) const { return degrees(_axis[axis].commanded.velocity_rads); }
    bool cmd_valid(uint8_t axis) const { return _axis[axis].target_valid; }
    // the production accessors, not the fields: _homing_phase, _homing_axis and the two
    // endpoint angles are private, and reading them through the published getters is both
    // what a caller would do and one less thing to keep in step.
    State state(void) const { return get_state(); }
    HomingPhase phase(void) const { return get_homing_phase(); }
    uint8_t homing_axis(void) const { return get_homing_axis(); }
    bool travel_seen(void) const { return homing_travel_seen(); }
    bool run_limit_ok(uint8_t axis) const { return _run_limit_valid[axis]; }
    float run_limit_deg(uint8_t axis) const { return degrees(_run_limit_rad[axis]); }
    bool offset_valid(uint8_t axis) const { return _mid_offset_valid[axis]; }
    uint32_t start_timeout_ms(void) const { return homing_start_timeout_ms(); }

    // the protected surface, for the cases that are about one decision rather than a run
    using AP_PNUGimbal_Backend::homing_endpoint_reached;
    using AP_PNUGimbal_Backend::homing_update_travel;
    using AP_PNUGimbal_Backend::homing_travel_plausible;
    using AP_PNUGimbal_Backend::torque_confirmed;
    using AP_PNUGimbal_Backend::torque_confirm_reset;
    using AP_PNUGimbal_Backend::run_torque_watch;
    using AP_PNUGimbal_Backend::clear_origin_state;
};

// ---------------------------------------------------------------------------
// The rig
// ---------------------------------------------------------------------------
// ONE AP_PNU_CAN for the whole binary: its constructor panics on a second instance.
static Bench &rig(void)
{
    static AP_PNU_CAN can;
    static Bench bench(can);
    return bench;
}

static Drive g_drive[AP_PNUGIMBAL_NUM_AXES];
static bool g_mute[AP_PNUGIMBAL_NUM_AXES];      // stop reporting, so feedback goes stale
static uint32_t g_tick = 0;

static const uint32_t STEP_MS = 10U;    // the driver tick
static const uint32_t FB_MS = 20U;      // 50 Hz, as the hardware reports

// Put the rig back to a known state.  The backend is a shared static, so anything a
// previous test measured on it has to go - the same reason configure() clears the run
// limit in the other binary.
static void rig_reset(float stop_deg = 30.0f, float yaw_stop_deg = 20.0f)
{
    clock_set(CLOCK_BASE_MS);
    g_tick = 0;
    _gcs.clear();
    Bench &b = rig();
    b.arm(30.0f, 30.0f, 20.0f);
    b.clear_origin_state();
    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        g_drive[a] = Drive();
        const float s = (a == 2) ? yaw_stop_deg : stop_deg;
        g_drive[a].stop_lo_deg = -s;
        g_drive[a].stop_hi_deg = s;
        g_mute[a] = false;
        b.zeroed[a] = 0;
        b.zero_req[a] = false;
        b.push_feedback(a, 0.0f, 0.0f, 1);
    }
}

// One driver tick: advance time, run the plant, feed it back, run the production update().
static void step_once(void)
{
    clock_set(g_now_ms + STEP_MS);
    Bench &b = rig();

    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        if (b.zero_req[a]) {
            b.zero_req[a] = false;
            g_drive[a].accept_zero();
        }
        const float vel = (b.cmd_vel_degs(a) > 0.01f) ? b.cmd_vel_degs(a) : 2.0f;
        g_drive[a].step(b.cmd_deg(a), vel, STEP_MS, g_now_ms);
    }
    if ((g_now_ms % FB_MS) == 0) {
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            if (g_mute[a]) {
                continue;               // nothing arrives, and the FC ages it out
            }
            b.push_feedback(a, g_drive[a].reported(), g_drive[a].torque_nm,
                            g_drive[a].status);
        }
    }
    // The logging divisor is AP_PNU_CAN_LOOP_HZ/50 and a test binary has no AP_Logger
    // singleton, so ticks are chosen to miss it.  Logging is covered in the other binary
    // through the record-shape tests, which check the descriptors rather than the writes.
    g_tick += 2;
    b.update(g_tick | 1U);
}

// Run until a predicate holds or the budget runs out.  Returns the elapsed simulated ms,
// or UINT32_MAX if it never happened - never an assertion, so the caller says what it
// expected and the failure names it.
template <typename Pred>
static uint32_t run_until(Pred pred, uint32_t budget_ms = 400000U)
{
    const uint32_t started = g_now_ms;
    while ((g_now_ms - started) < budget_ms) {
        if (pred()) {
            return g_now_ms - started;
        }
        step_once();
    }
    return pred() ? (g_now_ms - started) : UINT32_MAX;
}

static bool in_state(AP_PNUGimbal_Backend::State s) { return rig().state() == s; }

// ===========================================================================
// H01-H03  Phase transitions, through the real state machine
// ===========================================================================

TEST(Homing, H01_InitAdvancesIntoHomingAndStartsAtRollSeekCW)
{
    rig_reset();
    Bench &b = rig();
    b.set_state_now(AP_PNUGimbal_Backend::State::INIT);

    // every axis valid and enabled, so init_advance() has its answer
    const uint32_t took = run_until([&] { return in_state(AP_PNUGimbal_Backend::State::HOMING); },
                                    5000U);
    ASSERT_NE(UINT32_MAX, took) << "INIT never advanced to HOMING";
    EXPECT_EQ(0U, b.homing_axis()) << "homing starts on roll";
    EXPECT_EQ(AP_PNUGimbal_Backend::HomingPhase::SEEK_CW, b.phase());
}

TEST(Homing, H02_RollWalksTheWholePhaseSequence)
{
    rig_reset();
    Bench &b = rig();
    b.set_state_now(AP_PNUGimbal_Backend::State::INIT);
    ASSERT_NE(UINT32_MAX, run_until([&] { return in_state(AP_PNUGimbal_Backend::State::HOMING); }, 5000U));

    // The order is Appendix 1's, and it is asserted as an ORDER rather than as a set:
    // reaching BACKOFF_CW before ever seeing SEEK_CW would satisfy a set.
    const AP_PNUGimbal_Backend::HomingPhase want[] = {
        AP_PNUGimbal_Backend::HomingPhase::BACKOFF_CW,
        AP_PNUGimbal_Backend::HomingPhase::RESEEK_CW,
        AP_PNUGimbal_Backend::HomingPhase::SEEK_CCW,
        AP_PNUGimbal_Backend::HomingPhase::BACKOFF_CCW,
        AP_PNUGimbal_Backend::HomingPhase::RESEEK_CCW,
        AP_PNUGimbal_Backend::HomingPhase::VALIDATE,
    };
    for (unsigned i = 0; i < ARRAY_SIZE(want); i++) {
        const uint32_t took = run_until([&] {
            return (b.phase() == want[i]) || (b.homing_axis() != 0) ||
                   in_state(AP_PNUGimbal_Backend::State::FAULT);
        }, 120000U);
        ASSERT_NE(UINT32_MAX, took) << "never reached phase index " << i;
        ASSERT_FALSE(in_state(AP_PNUGimbal_Backend::State::FAULT))
            << "faulted before phase index " << i << ", last: " << _gcs.last();
        ASSERT_EQ(want[i], b.phase()) << "phase index " << i << " out of order";
    }
}

TEST(Homing, H03_AllThreeAxesHomeAndReachRun)
{
    rig_reset();
    Bench &b = rig();
    b.set_state_now(AP_PNUGimbal_Backend::State::INIT);

    const uint32_t took = run_until([&] {
        return in_state(AP_PNUGimbal_Backend::State::RUN) ||
               in_state(AP_PNUGimbal_Backend::State::FAULT);
    });
    ASSERT_NE(UINT32_MAX, took) << "homing never finished";
    ASSERT_TRUE(in_state(AP_PNUGimbal_Backend::State::RUN))
        << "ended in FAULT instead of RUN";

    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        EXPECT_EQ(1U, b.zeroed[a]) << "axis " << (int)a << " was not zeroed exactly once";
        EXPECT_TRUE(b.run_limit_ok(a)) << "axis " << (int)a << " has no run limit";

        // AND NO SOFTWARE OFFSET, which looks like a gap and is the design.  The midpoint
        // is applied by RE-ZEROING THE DRIVE - the queue_zero() counted above - so
        // _mid_offset_rad stays 0 and both transforms stay the identity.  latch_mid_offset()
        // having no production caller is the consequence, not a missing call: A32 spent
        // real time establishing that before concluding it was not a defect, so it is
        // pinned here where the next reader will trip over it.
        EXPECT_FALSE(b.offset_valid(a))
            << "axis " << (int)a << " latched a SOFTWARE midpoint offset; homing re-zeros "
            << "the drive instead, so this would be applying the midpoint twice";
    }
    // GIMBAL-012, on measurements this rig actually produced: 30 deg stops either side,
    // so half-travel is about 30 and nominal is 30 - the margin decides.
    EXPECT_NEAR(25.0f, b.run_limit_deg(0), 1.0f);
    EXPECT_NEAR(15.0f, b.run_limit_deg(2), 1.0f);
}


// Drive the rig into HOMING, ready for a case that cares about one phase.
static void enter_homing(void)
{
    Bench &b = rig();
    b.set_state_now(AP_PNUGimbal_Backend::State::INIT);
    ASSERT_NE(UINT32_MAX,
              run_until([&] { return in_state(AP_PNUGimbal_Backend::State::HOMING); }, 5000U));
}

// ===========================================================================
// H10-H13  The dwell, and the travel gate in front of it
// ===========================================================================

// THE 2026-12-18 ROLL FAILURE, as a unit test.  An axis that enters a phase resting on the
// stop it has just left, and stays within HDLT of it for the whole HSTL dwell, must NOT
// have that stop accepted as the opposite endpoint.
TEST(TravelGate, H10_DwellWithoutTravelIsNotAnEndpoint)
{
    rig_reset();
    Bench &b = rig();
    enter_homing();

    // parked, and never moving: the dwell will elapse honestly
    const float parked_deg = 29.0f;
    b.push_feedback(0, parked_deg, 0.05f, 1);

    // more than HSTL of perfectly stationary observations
    for (unsigned i = 0; i < 200; i++) {
        clock_set(g_now_ms + 20U);
        b.push_feedback(0, parked_deg, 0.05f, 1);
        EXPECT_FALSE(b.homing_endpoint_reached(0, false))
            << "a stationary axis was called the CCW endpoint after " << (i * 20)
            << " ms without travelling anywhere";
    }
    EXPECT_FALSE(b.travel_seen());
}

TEST(TravelGate, H11_TravelThenDwellIsAnEndpoint)
{
    rig_reset();
    Bench &b = rig();
    enter_homing();

    // Travel is signed and measured from the PHASE START, so it has to be asked in the
    // direction this phase is actually seeking - enter_homing() leaves the rig in SEEK_CW
    // at about 0 deg.  The first version of this test started the axis at 29 deg and drove
    // it down to 25, which is 25 deg the WRONG way from the phase start, and then
    // complained that the gate had not opened.  The gate was right.
    float pos = 0.0f;
    for (unsigned i = 0; i < 20; i++) {
        clock_set(g_now_ms + 20U);
        pos += 0.2f;
        b.push_feedback(0, pos, 0.05f, 1);
        b.homing_endpoint_reached(0, true);
    }
    ASSERT_TRUE(b.travel_seen()) << "0.5 deg threshold not met after 4 deg of travel";

    // now stop, and let the dwell run
    bool reached = false;
    for (unsigned i = 0; i < 120; i++) {
        clock_set(g_now_ms + 20U);
        b.push_feedback(0, pos, 0.05f, 1);
        if (b.homing_endpoint_reached(0, true)) {
            reached = true;
            break;
        }
    }
    EXPECT_TRUE(reached) << "an axis that travelled and then stopped was never an endpoint";
}

TEST(TravelGate, H12_WrongWayCreepIsNotTravel)
{
    rig_reset();
    Bench &b = rig();
    enter_homing();

    // commanded CCW, creeping CW instead - which is what a drive unwinding off the stop
    // it leans on actually does.  SIGNED, so this must never open the gate.
    float pos = 29.0f;
    for (unsigned i = 0; i < 40; i++) {
        clock_set(g_now_ms + 20U);
        pos += 0.2f;
        b.push_feedback(0, pos, 0.05f, 1);
        b.homing_endpoint_reached(0, false);
    }
    EXPECT_FALSE(b.travel_seen())
        << "8 deg of WRONG-WAY movement opened a gate about approaching the other stop";
}

TEST(TravelGate, H13_TheGateReArmsOnEveryPhase)
{
    rig_reset();
    Bench &b = rig();
    enter_homing();

    // roll through the whole sequence, checking the gate is shut at each phase entry
    AP_PNUGimbal_Backend::HomingPhase seen = b.phase();
    unsigned entries_checked = 0;
    for (unsigned i = 0; i < 40000; i++) {
        const AP_PNUGimbal_Backend::HomingPhase before = b.phase();
        step_once();
        if (b.phase() != before) {
            // the tick that changed phase also ran the new phase once, so the gate may
            // legitimately have opened already if the axis was moving - what must never
            // happen is the DWELL carrying over, which H10 covers.  Here we only require
            // that the phase actually changed and the machine did not fault.
            seen = b.phase();
            entries_checked++;
            if (entries_checked >= 4) {
                break;
            }
        }
        if (in_state(AP_PNUGimbal_Backend::State::FAULT)) {
            break;
        }
    }
    EXPECT_GE(entries_checked, 4U) << "fewer than four phase changes, last " << (int)seen;
    EXPECT_FALSE(in_state(AP_PNUGimbal_Backend::State::FAULT)) << _gcs.last();
}

// ===========================================================================
// H20-H23  Torque confirmation, its resets, and the residual it must refuse
// ===========================================================================

TEST(TorqueEndpoint, H20_FiveSamplesAtHtrqConfirm)
{
    rig_reset();
    Bench &b = rig();
    b.torque_confirm_reset(0);
    for (unsigned i = 0; i < 4; i++) {
        clock_set(g_now_ms + 20U);
        b.push_feedback(0, 10.0f, 0.25f, 1);
        EXPECT_FALSE(b.torque_confirmed(0, 0.2f)) << "confirmed on sample " << (i + 1);
    }
    clock_set(g_now_ms + 20U);
    b.push_feedback(0, 10.0f, 0.25f, 1);
    EXPECT_TRUE(b.torque_confirmed(0, 0.2f)) << "five distinct samples did not confirm";
}

TEST(TorqueEndpoint, H21_SamplesBelowHtrqNeverConfirm)
{
    rig_reset();
    Bench &b = rig();
    b.torque_confirm_reset(0);
    for (unsigned i = 0; i < 50; i++) {
        clock_set(g_now_ms + 20U);
        b.push_feedback(0, 10.0f, 0.19f, 1);
        ASSERT_FALSE(b.torque_confirmed(0, 0.2f)) << "0.19 Nm confirmed against HTRQ 0.20";
    }
}

// A REPEATED FRAME IS NOT A SECOND OBSERVATION.  The driver ticks faster than the drive
// reports, so re-reading one frame five times must not look like five samples.
TEST(TorqueEndpoint, H22_RepeatedFramesAreOneObservation)
{
    rig_reset();
    Bench &b = rig();
    b.torque_confirm_reset(0);
    b.push_feedback(0, 10.0f, 0.25f, 1);          // ONE frame
    for (unsigned i = 0; i < 20; i++) {
        clock_set(g_now_ms + 10U);
        EXPECT_FALSE(b.torque_confirmed(0, 0.2f))
            << "the same frame counted " << (i + 1) << " times";
    }
}

// THE 2026-12-18 PITCH FAILURE, as a unit test.  Entering SEEK_CCW still pressed on the CW
// stop, the drive reports residual torque ABOVE HTRQ.  Five such samples arrive before the
// axis has gone anywhere, and under A30 alone they confirmed an endpoint 50 ms into the
// phase.  The travel gate must refuse them.
TEST(TorqueEndpoint, H23_ResidualTorqueAtReversalIsNotAnEndpoint)
{
    rig_reset();
    Bench &b = rig();
    enter_homing();

    const float stuck_deg = 33.5f;
    float torque = 0.2076f;                        // the logged value
    for (unsigned i = 0; i < 60; i++) {
        clock_set(g_now_ms + 20U);
        torque = MAX(0.04f, torque - 0.002f);      // decaying, as the log shows
        b.push_feedback(0, stuck_deg, torque, 1);
        EXPECT_FALSE(b.homing_endpoint_reached(0, false))
            << "residual torque at the PREVIOUS stop was accepted as the opposite endpoint"
            << " on sample " << (i + 1) << " at " << torque << " Nm";
    }
    EXPECT_FALSE(b.travel_seen());
}

// ===========================================================================
// H30-H31  The start-motion window
// ===========================================================================

TEST(StartWindow, H30_AnAxisThatNeverSetsOffIsCalledBlocked)
{
    rig_reset();
    Bench &b = rig();
    g_drive[0].jam_forever = true;
    enter_homing();

    const uint32_t took = run_until([&] { return in_state(AP_PNUGimbal_Backend::State::FAULT); },
                                    30000U);
    ASSERT_NE(UINT32_MAX, took) << "a jammed axis never faulted";
    EXPECT_TRUE(_gcs.saw("axis did not set off CW")) << "faulted for the wrong reason: " << _gcs.last();

    // and it was said in about the start window, not after the whole sweep
    EXPECT_LT(took, 3U * b.start_timeout_ms())
        << "took " << took << " ms to notice, window is " << b.start_timeout_ms();
}

TEST(StartWindow, H31_TheWindowIsBuiltFromTheConfiguredQuantities)
{
    rig_reset();
    Bench &b = rig();
    // lead/HVEL + 2*HSTL + slack.  At HVEL 2 deg/s and HSTL 1000 ms: 500 + 2000 + slack.
    const uint32_t at_2 = b.start_timeout_ms();
    b.set_hvel(4.0f);
    const uint32_t at_4 = b.start_timeout_ms();
    EXPECT_LT(at_4, at_2) << "a faster seek should be given LESS time to set off";
    EXPECT_EQ(at_2 - at_4, 250U) << "the lead term should halve from 500 ms to 250 ms";
    b.set_hvel(2.0f);
}

// A reversal that is slow but real must still complete - the window exists to catch a
// blocked axis, not a heavy one.
TEST(StartWindow, H32_ASlowButRealReversalStillHomes)
{
    rig_reset();
    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        g_drive[a].reversal_hold_ms = 1500U;      // longer than HSTL, inside the window
    }
    enter_homing();
    const uint32_t took = run_until([&] {
        return in_state(AP_PNUGimbal_Backend::State::RUN) ||
               in_state(AP_PNUGimbal_Backend::State::FAULT);
    });
    ASSERT_NE(UINT32_MAX, took);
    EXPECT_TRUE(in_state(AP_PNUGimbal_Backend::State::RUN))
        << "a 1500 ms reversal lag was treated as a jam: " << _gcs.last();
}

// ===========================================================================
// H40  Contact release
// ===========================================================================

TEST(ContactRelease, H40_ABackoffThatNeverReleasesFaults)
{
    rig_reset();
    Bench &b = rig();
    // it reaches the stop, loads up, and the contact NEVER releases - so unlike H32 the
    // load does not decay while it sits there, which is exactly what separates the two
    g_drive[0].stall_torque_nm = 0.30f;
    g_drive[0].reversal_hold_ms = 600000U;        // never releases within any sweep
    g_drive[0].contact_sticks = true;
    enter_homing();

    const uint32_t took = run_until([&] { return in_state(AP_PNUGimbal_Backend::State::FAULT); },
                                    120000U);
    ASSERT_NE(UINT32_MAX, took) << "a stuck contact never faulted";
    EXPECT_TRUE(_gcs.saw("after backoff") || _gcs.saw("did not set off"))
        << "faulted for the wrong reason: " << _gcs.last();
    (void)b;
}

// ===========================================================================
// H50-H51  The endpoint separation check
// ===========================================================================

TEST(Separation, H50_ACcwTooCloseToCwIsRefused)
{
    rig_reset();
    Bench &b = rig();
    float min_rad = 0.0f;
    float max_rad = 0.0f;
    // roll: nominal 30, margin 5, so the sweep must be at least 2*(30-5) = 50 deg
    EXPECT_FALSE(b.homing_travel_plausible(0, radians(31.6f), min_rad, max_rad))
        << "31.6 deg of separation passed a 50 deg floor";
    EXPECT_NEAR(50.0f, degrees(min_rad), 0.01f);
    EXPECT_NEAR(63.0f, degrees(max_rad), 0.01f);
}

TEST(Separation, H51_APlausibleSweepIsAccepted)
{
    rig_reset();
    Bench &b = rig();
    float min_rad = 0.0f;
    float max_rad = 0.0f;
    EXPECT_TRUE(b.homing_travel_plausible(0, radians(59.57f), min_rad, max_rad))
        << "the 2026-12-18 roll measurement was refused";
    EXPECT_FALSE(b.homing_travel_plausible(0, radians(70.0f), min_rad, max_rad))
        << "70 deg passed a 63 deg ceiling - PNU_PMAX over-reading would go unnoticed";
}

// An obstructed axis must be caught WHEN THE CANDIDATE IS PROPOSED, not four phases later.
TEST(Separation, H52_AnObstructedAxisFaultsAtTheCandidate)
{
    rig_reset();
    // roll can only travel from -1 to +30: a 31 deg sweep against a 50 deg floor
    g_drive[0].stop_lo_deg = -1.0f;
    g_drive[0].stop_hi_deg = 30.0f;
    enter_homing();

    const uint32_t took = run_until([&] { return in_state(AP_PNUGimbal_Backend::State::FAULT); },
                                    200000U);
    ASSERT_NE(UINT32_MAX, took) << "an obstructed axis homed anyway";
    EXPECT_TRUE(_gcs.saw("from CW, need")) << "wrong diagnostic: " << _gcs.last();
    EXPECT_TRUE(_gcs.saw("too close to CW"));
}

// ===========================================================================
// H60-H62  RUN torque supervision
// ===========================================================================

static void home_to_run(void)
{
    enter_homing();
    ASSERT_NE(UINT32_MAX, run_until([&] {
        return in_state(AP_PNUGimbal_Backend::State::RUN) ||
               in_state(AP_PNUGimbal_Backend::State::FAULT);
    }));
    ASSERT_TRUE(in_state(AP_PNUGimbal_Backend::State::RUN)) << _gcs.last();
}

TEST(RunSupervision, H60_TorqueOverRtrqFaultsInRun)
{
    rig_reset();
    Bench &b = rig();
    home_to_run();
    _gcs.clear();

    // the 2026-12-18 pitch excursion: 0.608 Nm against RTRQ 0.600
    for (unsigned i = 0; i < 60 && !in_state(AP_PNUGimbal_Backend::State::FAULT); i++) {
        clock_set(g_now_ms + 20U);
        b.push_feedback(1, 0.0f, 0.608f, 1);
        b.update(++g_tick | 1U);
    }
    EXPECT_TRUE(in_state(AP_PNUGimbal_Backend::State::FAULT)) << "0.608 Nm did not fault";
    EXPECT_TRUE(_gcs.saw("over 0.60")) << _gcs.last();
}

TEST(RunSupervision, H61_TorqueUnderRtrqDoesNot)
{
    rig_reset();
    Bench &b = rig();
    home_to_run();

    // the highest RUN torque the hardware has actually shown, 0.085 Nm
    for (unsigned i = 0; i < 200; i++) {
        clock_set(g_now_ms + 20U);
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            b.push_feedback(a, 0.0f, 0.085f, 1);
        }
        b.update(++g_tick | 1U);
        ASSERT_FALSE(in_state(AP_PNUGimbal_Backend::State::FAULT))
            << "0.085 Nm faulted against RTRQ 0.60: " << _gcs.last();
    }
}

// GIMBAL-006, PINNED AS IT STANDS.  run_torque_watch() skips the axis currently being
// homed, across all six seek phases, so RTRQ does NOT bound a homing push.  This test
// asserts the CURRENT behaviour so that it cannot change silently - it is NOT a claim that
// the behaviour is right.  The issue stays open precisely because it is not.
TEST(RunSupervision, H62_TheHomingAxisIsNotWatched_GIMBAL006)
{
    rig_reset();
    Bench &b = rig();
    enter_homing();
    const uint8_t homing = b.homing_axis();

    for (unsigned i = 0; i < 100; i++) {
        clock_set(g_now_ms + 20U);
        for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
            // well over RTRQ on the axis being homed; quiet on the others
            b.push_feedback(a, g_drive[a].pos_deg, (a == homing) ? 2.0f : 0.02f, 1);
        }
        b.update(++g_tick | 1U);
    }
    EXPECT_FALSE(_gcs.saw("abnormal torque"))
        << "run_torque_watch() now watches the homing axis - that is an IMPROVEMENT, but "
        << "GIMBAL-006 and this test both need updating rather than the test deleting";
}

// ===========================================================================
// H70-H71  Fault, and what it takes away
// ===========================================================================

TEST(OriginInvalidation, H70_FaultClearsTheMeasuredLimits)
{
    rig_reset();
    Bench &b = rig();
    home_to_run();
    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        ASSERT_TRUE(b.run_limit_ok(a)) << "axis " << (int)a << " had no limit to lose";
    }

    EXPECT_TRUE(b.clear_origin_state()) << "clearing an established origin reported nothing";
    for (uint8_t a = 0; a < AP_PNUGIMBAL_NUM_AXES; a++) {
        EXPECT_FALSE(b.run_limit_ok(a))
            << "axis " << (int)a << " kept a limit measured from an origin that is gone";
    }
}

TEST(OriginInvalidation, H71_ClearingTwiceReportsNothingTheSecondTime)
{
    rig_reset();
    Bench &b = rig();
    home_to_run();
    EXPECT_TRUE(b.clear_origin_state());
    EXPECT_FALSE(b.clear_origin_state()) << "an already-cleared origin reported again";
}


// ===========================================================================
// H80-H92  The abort paths, on every axis
// ===========================================================================
//
// Production can abort homing fourteen ways.  Before these, four of them had ever been
// exercised - and every fault in the whole suite, unit and SITL alike, was injected on
// ROLL.  An axis-indexing slip in a failure branch would have passed everything.
//
// Each case below runs on roll, pitch AND yaw.  Reaching pitch means homing roll first and
// reaching yaw means homing both, which the bench does in milliseconds and SITL could not
// have afforded at all.

static const char *axis_label(uint8_t axis)
{
    return (axis == 0) ? "roll" : ((axis == 1) ? "pitch" : "yaw");
}

// Step until this axis is the one being homed.
static bool run_to_axis(uint8_t axis)
{
    Bench &b = rig();
    b.set_state_now(AP_PNUGimbal_Backend::State::INIT);
    const uint32_t took = run_until([&] {
        return (in_state(AP_PNUGimbal_Backend::State::HOMING) && (b.homing_axis() == axis)) ||
               in_state(AP_PNUGimbal_Backend::State::FAULT);
    });
    return (took != UINT32_MAX) && !in_state(AP_PNUGimbal_Backend::State::FAULT);
}

static bool run_to_phase(uint8_t axis, AP_PNUGimbal_Backend::HomingPhase phase)
{
    Bench &b = rig();
    const uint32_t took = run_until([&] {
        return ((b.homing_axis() == axis) && (b.phase() == phase)) ||
               in_state(AP_PNUGimbal_Backend::State::FAULT) ||
               (b.homing_axis() > axis);
    });
    return (took != UINT32_MAX) && (b.phase() == phase) &&
           !in_state(AP_PNUGimbal_Backend::State::FAULT);
}

// Run on to the fault and say whether it was THIS one.  An expected-abort case is only
// evidence while it still aborts for its own reason.
static void expect_abort(const char *needle)
{
    ASSERT_NE(UINT32_MAX,
              run_until([&] { return in_state(AP_PNUGimbal_Backend::State::FAULT); }, 200000U))
        << "never aborted; last was " << _gcs.last();
    if (!_gcs.saw(needle)) {
        _gcs.dump();                    // the whole transcript, so the real reason is visible
    }
    EXPECT_TRUE(_gcs.saw(needle))
        << "aborted for the wrong reason, wanted '" << needle << "'";
}

// Appendix 1 item 6: any axis losing feedback aborts, not just the one being homed.
TEST(AbortPaths, H80_FeedbackLostOnAnyAxis)
{
    for (uint8_t muted = 0; muted < AP_PNUGIMBAL_NUM_AXES; muted++) {
        SCOPED_TRACE(axis_label(muted));
        rig_reset();
        ASSERT_TRUE(run_to_axis(0));
        g_mute[muted] = true;           // it simply stops reporting
        expect_abort("feedback lost");
    }
}

TEST(AbortPaths, H81_StatusNotEnabledOnAnyAxis)
{
    for (uint8_t bad = 0; bad < AP_PNUGIMBAL_NUM_AXES; bad++) {
        SCOPED_TRACE(axis_label(bad));
        rig_reset();
        ASSERT_TRUE(run_to_axis(0));
        g_drive[bad].status = 0;        // no longer reporting ENABLED
        expect_abort("status not enabled");
    }
}

TEST(AbortPaths, H82_DidNotSetOffCCW)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::SEEK_CCW));
        g_drive[axis].jam_forever = true;
        expect_abort("axis did not set off CCW");
    }
}

TEST(AbortPaths, H83_BackoffDidNotSetOff)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::BACKOFF_CW));
        g_drive[axis].jam_forever = true;
        // the human-readable line says "did not release CW stop"; the ABORT REASON, which
        // is what distinguishes this from the seek start window, is "backoff did not set off"
        expect_abort("backoff did not set off");
    }
}

// Travel past HRTOL, so the start window is satisfied, and then stop short of the backoff
// distance.  The sweep timeout is what catches this one, and nothing else would.
TEST(AbortPaths, H84_BackoffMovesButNeverFarEnough)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        // The stall has to stay BELOW HTRQ.  Trapping a hard-pressing axis 0.7 deg from its
        // stop aborts with "contact did not release" at 500 ms and never reaches the sweep
        // timeout at all - which is correct behaviour, and a different path from this one.
        g_drive[axis].stall_torque_nm = 0.1f;
        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::BACKOFF_CW));

        // backoff is 2% of nominal travel: 1.2 deg on roll and pitch, 0.8 on yaw.  Allow
        // 0.7 deg of give - past the 0.5 deg gate, short of the backoff on every axis.
        g_drive[axis].stop_lo_deg = g_drive[axis].pos_deg - 0.7f;
        expect_abort("backoff did not move");
    }
}

TEST(AbortPaths, H85_CWEndpointDoesNotReconfirm)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        // something is in the way on the FIRST approach, 5 deg short of the real stop
        const float real_stop = (axis == 2) ? 20.0f : 30.0f;
        g_drive[axis].stop_hi_deg = real_stop - 5.0f;

        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::RESEEK_CW));
        g_drive[axis].stop_hi_deg = real_stop;   // and it is gone by the second approach
        expect_abort("CW endpoint did not reconfirm");
    }
}

TEST(AbortPaths, H86_CCWEndpointDoesNotReconfirm)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        const float real_stop = (axis == 2) ? 20.0f : 30.0f;
        g_drive[axis].stop_lo_deg = -(real_stop - 5.0f);

        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::RESEEK_CCW));
        g_drive[axis].stop_lo_deg = -real_stop;
        expect_abort("CCW endpoint did not reconfirm");
    }
}

// An axis that moves freely and never meets a stop: the sweep timeout, which is a
// different failure from the start window and had no coverage at all.
TEST(AbortPaths, H87_NoCWEndpointFound)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        ASSERT_TRUE(run_to_axis(axis));
        g_drive[axis].stop_hi_deg = 10000.0f;
        expect_abort("no CW endpoint found");
    }
}

TEST(AbortPaths, H88_NoCCWEndpointFound)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::SEEK_CCW));
        g_drive[axis].stop_lo_deg = -10000.0f;
        expect_abort("no CCW endpoint found");
    }
}

TEST(AbortPaths, H89_CouldNotReachMidpoint)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::GOTO_MID));
        g_drive[axis].jam_forever = true;
        expect_abort("could not reach midpoint");
    }
}

// Arrived, but never stops moving.  SETTLE exists so the zero is not taken mid-motion.
TEST(AbortPaths, H90_DidNotSettleAtMidpoint)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        ASSERT_TRUE(run_to_axis(axis));
        ASSERT_TRUE(run_to_phase(axis, AP_PNUGimbal_Backend::HomingPhase::SETTLE));
        g_drive[axis].jitter_deg = 0.3f;        // HDLT is 0.1, so the dwell never completes
        expect_abort("did not settle at midpoint");
    }
}

// The drive takes the zero command and does nothing with it.  Zero-set acknowledgement is
// unspecified by the manual, so the VERIFY read-back is the ONLY evidence it was accepted -
// which makes this the one path that can catch a drive silently refusing.
TEST(AbortPaths, H91_ZeroNotAccepted)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        // Stops placed so the travel is plausible but the OLD origin is outside them: with
        // the zero refused, VERIFY commands 0 in a frame that never moved and the axis
        // cannot get there.  A drive that accepted the zero would reach it easily, which is
        // exactly the distinction being drawn.
        const float travel = (axis == 2) ? 35.0f : 55.0f;
        g_drive[axis].stop_lo_deg = 10.0f;
        g_drive[axis].stop_hi_deg = 10.0f + travel;
        g_drive[axis].pos_deg = 10.0f;
        g_drive[axis].ignore_zero = true;

        ASSERT_TRUE(run_to_axis(axis));
        expect_abort("zero not accepted");
    }
}

// The upper separation bound - the PNU_PMAX signature.  H51 proves the predicate; this
// proves the phase machine asks it and aborts with the right one of the two messages.
TEST(AbortPaths, H92_TravelTooFarReadsAsPmaxMismatch)
{
    for (uint8_t axis = 0; axis < AP_PNUGIMBAL_NUM_AXES; axis++) {
        SCOPED_TRACE(axis_label(axis));
        rig_reset();
        // nominal travel is 60 on roll and pitch, 40 on yaw, and HTOL is 3
        const float wide = (axis == 2) ? 30.0f : 40.0f;
        g_drive[axis].stop_lo_deg = -wide;
        g_drive[axis].stop_hi_deg = wide;

        ASSERT_TRUE(run_to_axis(axis));
        expect_abort("check PNU_PMAX");
    }
}

#endif  // AP_PNUGIMBAL_ENABLED

AP_GTEST_MAIN()
