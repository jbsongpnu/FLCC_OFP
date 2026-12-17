#pragma once

#include "AP_PNU_CAN_config.h"

#if AP_PNU_CAN_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_CANManager/AP_CANDriver.h>
#include <AP_HAL/CANIface.h>
#include <AP_HAL/Semaphores.h>
#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

#include "AP_PNU_CAN_Backend.h"
#include <AP_PNUSAR/AP_PNUSAR_config.h>
#if AP_PNUSAR_ENABLED
class AP_PNUSAR;
#endif
#include <AP_PNUGimbal/AP_PNUGimbal_config.h>
#if AP_PNUGIMBAL_ENABLED
#include <AP_PNUGimbal/AP_PNUGimbal_Backend.h>
#endif

// PNU : CAN driver for PNU's own devices.
//
// A private CAN protocol, NOT DroneCAN.  Like AP_PMUCAN it owns its own thread, created
// in init(), and does all CAN work there - nothing here runs on the vehicle scheduler.
//
// WHY ONE DRIVER FOR THREE DEVICES.  The PMU, the gimbal (three CubeMars GL60 II KV28
// motors, one per axis) and the SAR payload share one 1 Mbit/s bus.  AP_CANManager binds
// each interface to exactly ONE driver - many interfaces to one driver is supported, one
// interface to many drivers is not, and a driver with no interface is never allocated at
// all, so it fails silently.  CAN_Dn_PROTOCOL2 does not help either: it is a
// DroneCAN-hosted auxiliary slot, it accepts one aux driver, and that driver must be a
// CANSensor with no thread.  So three protocols on one wire means one driver with three
// backends.
//
// The demux is nearly free.  The PMU is 29-bit extended throughout; the gimbal and the
// SAR are 11-bit standard and are told apart by id - see the CAN id allocation in
// README.md, which reserves 0x000-0x2FF for the gimbal and 0x400-0x7FF for the SAR.
//
// WHICH DEVICES ARE PRESENT is CAN_Dn_PNU_OPTS, a bitmask.  It exists because "no PMU"
// used to mean not setting CAN_Dn_PROTOCOL, and one driver carrying all three protocols
// takes that away - an aircraft with a gimbal and a SAR but no PMU is a configuration
// that will fly.
//
// WHAT THIS LAYER DOES NOT DO:
//   - it closes no stabilisation loop.  The gimbal backend's set_target() is the entry
//     point a control layer will call; nothing in the tree calls it yet, so the gimbal
//     transmits nothing until something does.
//   - it is not an AP_Mount backend.  Whether the gimbal becomes one - which would give
//     targeting, mount modes, RC and MAVLink control for free, as AP_Mount_Servo shows a
//     camera-less mount can - is still open, and is the decision that should come before
//     the loop rather than after it.
//   - AP_PNU_CAN_LOOP_HZ is still 100.  That is the skeleton's figure and it has not been
//     checked against what the chosen CubeMars mode wants; the manual specifies no
//     command period at all, so it needs measuring.

#define AP_PNU_CAN_SELECT_TIMEOUT_US   (2000U)    // RX select(), well inside one tick
#define AP_PNU_CAN_SEND_TIMEOUT_US     (2000U)    // TX deadline handed to the interface
#define AP_PNU_CAN_SEND_MAX_ATTEMPTS   (16U)      // hard cap on send retries, per frame
#define AP_PNU_CAN_RX_MAX_FRAMES       (24U)      // drain budget, frames per tick
#define AP_PNU_CAN_RX_MAX_TIME_US      (1500U)    // drain budget, microseconds per tick
#define AP_PNU_CAN_SHORT_FRAME_WARN_MS (10000U)   // rate limit, short-frame warning
#define AP_PNU_CAN_TX_ERR_WARN_MS      (10000U)   // rate limit, send-failure warning
#define AP_PNU_CAN_UNCLAIMED_WARN_MS   (10000U)   // rate limit, unclaimed-frame warning
#define AP_PNU_CAN_MAX_BACKENDS        (3U)

class AP_PNU_CAN : public AP_CANDriver {
public:
    AP_PNU_CAN();
    ~AP_PNU_CAN();

    CLASS_NO_COPY(AP_PNU_CAN);

    static const struct AP_Param::GroupInfo var_info[];

    // CAN_Dn_PNU_OPTS bits.  A device that is not selected is not constructed at all,
    // so it costs no RAM and reports nothing.
    enum Device : uint8_t {
        DEVICE_PMU    = (1U << 0),
        DEVICE_GIMBAL = (1U << 1),
        DEVICE_SAR    = (1U << 2),
    };

    // AP_CANDriver
    void init(uint8_t driver_index) override;
    bool add_interface(AP_HAL::CANIface* can_iface) override;

    // return the driver registered on @driver_index, or nullptr
    static AP_PNU_CAN *get_pnu_can(uint8_t driver_index);

    static AP_PNU_CAN *get_singleton() { return _singleton; }

    // The gimbal backend, or nullptr when CAN_Dn_PNU_OPTS bit 1 is clear.  A control
    // layer takes this once and drives it through the AP_PNUGimbal_Backend interface,
    // which names no motor protocol.  Callers must hold get_semaphore() across any call,
    // because the driver thread writes the same state.
#if AP_PNUGIMBAL_ENABLED
    AP_PNUGimbal_Backend *get_gimbal(void) const { return _gimbal; }
#endif

    // The SAR backend, or nullptr when CAN_Dn_PNU_OPTS bit 2 is clear.  Used by the
    // vehicle's 10 Hz navigation snapshot task; callers must hold get_semaphore(),
    // because the driver thread transmits from the same state.
#if AP_PNUSAR_ENABLED
    AP_PNUSAR *get_sar(void) const { return _sar; }
#endif

    // guards every backend's state.  The driver thread writes it from its own loop; a
    // control layer reads and writes it from the vehicle thread.
    HAL_Semaphore &get_semaphore(void) { return _sem; }

    // ---- used by backends ---------------------------------------------------------
    // Write one frame.  @can_id is the full 32-bit id including FlagEFF / FlagRTR where
    // the protocol needs them.  True if the interface accepted it; a false return is
    // already counted and reported here, so a backend only decides whether to retry.
    bool send_frame(uint32_t can_id, const uint8_t *data, uint8_t dlc);

    // As send_frame(), but when the interface is momentarily FULL it waits for space and
    // retries the same frame until @deadline_us, an absolute AP_HAL::micros64() value.
    //
    // THE HARDWARE TX QUEUE CAN BE SMALLER THAN A MESSAGE.  On STM32H7 the FDCAN Tx
    // FIFO holds seven elements (AP_HAL_ChibiOS/CANFDIface.cpp: FDCAN_TX_FIFO_BUFFER_SIZE
    // is 126 words, FDCAN_FRAME_BUFFER_SIZE 18), so a backend with more than seven frames
    // to submit back to back cannot do it in one pass however healthy the bus is - the
    // submissions are microseconds apart and a frame takes about 111 us to clear at
    // 1 Mbit/s.  This is for those backends.  Everything else should keep using
    // send_frame(), which is this with a zero budget.
    //
    // A false return is counted and reported exactly as send_frame()'s is: once, for the
    // frame that finally could not go, not once per retry.
    bool send_frame_wait(uint32_t can_id, const uint8_t *data, uint8_t dlc,
                         uint64_t deadline_us);

    // The transport underneath send_frame_wait(), with no counting and no reporting, so
    // that it can be driven from a test binary that has no GCS singleton to send to.
    //   1 : the interface accepted the frame
    //   0 : no TX space became available before @deadline_us
    //  -1 : interface error, or arguments this driver will not send
    int16_t send_frame_until(uint32_t can_id, const uint8_t *data, uint8_t dlc,
                             uint64_t deadline_us);

    // The result of the most recent FAILED send, as CANIface::send() reported it:
    // 0 is a full TX queue and negative is an interface error, and the difference
    // matters - one is congestion, the other is a sick bus.  send_frame() deliberately
    // still returns bool, because that is all a backend needs in order to decide what
    // to do; this is for diagnostics that want to say WHY afterwards.
    //
    // IT IS BUS-WIDE, NOT PER BACKEND.  All three backends share this one send path, so
    // a failed PMU RTR poll or gimbal command sets it just as a failed SAR frame does.
    // A backend that wants ITS OWN last error must read this IMMEDIATELY after its own
    // send_frame() returned false: every backend runs sequentially on the one driver
    // thread, so nothing can interleave between the two calls.  Reading it later, or
    // from another thread, gets whichever backend failed most recently.
    //
    // Before any failure it reads 0, which is also a real result ("TX queue full"), so
    // it means nothing on its own - pair it with a failure count.
    int16_t get_last_tx_error(void) const { return _last_tx_err_res; }

    // Report a frame rejected for a short DLC, rate limited, first always reported.
    void report_short_frame(uint32_t frame_id, uint8_t dlc);

    // Record why a backend could not start.  Reported once from the thread rather than
    // immediately, because init() runs during boot and a statustext sent then is lost
    // before any GCS is listening.
    void set_init_error(const char *fmt, ...) FMT_PRINTF(2, 3);

    // parameter accessors for backends
    uint8_t  get_opts(void) const       { return uint8_t(_opts.get()); }
    uint8_t  get_gimbal_type(void) const{ return uint8_t(_gimbal_type.get()); }
    uint8_t  get_gimbal_mode(void) const{ return uint8_t(_gimbal_mode.get()); }
    uint16_t get_master_id(void) const  { return uint16_t(_master_id.get()); }
    uint8_t  get_motor_id(uint8_t axis) const;
    float    get_mech_limit_rad(uint8_t axis) const;
    float    get_slew_rate_degs(void) const { return _slew_rate_degs.get(); }
    float    get_posvel_speed_degs(void) const { return _posvel_speed_degs.get(); }
    bool     get_maintenance(void) const;
    float    get_axis_direction(uint8_t axis) const;
    float    get_operating_margin_degs(void) const { return _operating_margin_degs.get(); }
    bool     get_homing_enabled(void) const    { return _homing_enabled.get() != 0; }
    float    get_homing_vel_degs(void) const   { return _homing_vel_degs.get(); }
    float    get_homing_kd(void) const         { return _homing_kd.get(); }
    float    get_homing_kp(void) const         { return _homing_kp.get(); }
    uint32_t get_homing_stall_ms(void) const   { const int32_t v = _homing_stall_ms.get(); return (v > 0) ? uint32_t(v) : 0U; }
    float    get_homing_stall_delta_degs(void) const    { return _homing_stall_delta_degs.get(); }
    float    get_homing_range_tol_degs(void) const      { return _homing_range_tol_degs.get(); }
    float    get_homing_reconfirm_tol_degs(void) const  { return _homing_reconfirm_tol_degs.get(); }
    float    get_p_max(void) const      { return _p_max.get(); }
    float    get_v_max(void) const      { return _v_max.get(); }
    float    get_kp_max(void) const     { return _kp_max.get(); }
    float    get_kd_max(void) const     { return _kd_max.get(); }
    float    get_t_max(void) const      { return _t_max.get(); }
    uint8_t  get_sar_start_checks(void) const { return uint8_t(_sar_start_checks.get()); }

    // GIMBAL-001 stage B commissioning aids.  Both default to the production behaviour
    // and neither is read anywhere but AP_PNUGimbal_Backend::init().
    uint32_t get_gimbal_startup_delay_ms(void) const {
        const int32_t v = _gimbal_startup_delay_ms.get();
        return (v > 0) ? uint32_t(v) : 0U;
    }
    uint8_t  get_gimbal_probe(void) const { return uint8_t(_gimbal_probe.get()); }
    uint8_t  get_gimbal_commission(void) const { return uint8_t(_gimbal_commission.get()); }
    // GIMBAL-001 stage C2-A : probe inside normal INIT, then hold the measured position
    uint8_t  get_gimbal_run_probe(void) const { return uint8_t(_gimbal_run_probe.get()); }
    // GIMBAL-001 stage C2-A : one diagnostic Zero Setting per axis before the hold opens
    uint8_t  get_gimbal_zero_diag(void) const { return uint8_t(_gimbal_zero_diag.get()); }

    // GIMBAL-001 stage C2-B, structure only.  Returning 1 says the state machine may
    // build its C2-B bookkeeping; it does NOT say movement is permitted, and stage 1
    // accepts no movement request from any source.
    uint8_t  get_gimbal_move(void) const { return uint8_t(_gimbal_move.get()); }

    // The provisional C2-B envelope in degrees from the session-local zero.  NOT
    // mechanical range protection - see the parameter description.
    float    get_gimbal_move_env_deg(void) const { return _gimbal_move_env_deg.get(); }

    // GIMBAL-005a stage 5.  Torque supervision thresholds, in Nm.  DETECTION, NOT LIMITS -
    // see the parameter documentation and GIMBAL-006.
    float    get_homing_torque_nm(void) const { return _homing_torque_nm.get(); }
    float    get_run_torque_nm(void) const { return _run_torque_nm.get(); }

    // GIMBAL-005a stage 5.  Operator pointing trim, in degrees, per axis.  Read live so a
    // change takes effect without a reboot; the backend re-reads at about 2 Hz.
    float    get_trim_deg(uint8_t axis) const {
        return (axis < AP_PNUGIMBAL_NUM_AXES) ? _trim_deg[axis].get() : 0.0f;
    }

    // ---- CAN interface health, for backends that must stop when the bus is not working -
    // How many times send_frame() has been refused by the interface, bus-wide.  Pairs with
    // get_last_tx_error(): that says WHY the most recent one failed, this says how many.
    uint32_t get_tx_error_count(void) const { return _tx_err_cnt; }

    // The interface's own counters, or nullptr when the HAL does not keep any.
    //
    // THESE ARE DEFERRED RESULTS AND send_frame() CANNOT SEE THEM.  send_frame() returns
    // true once the interface has ACCEPTED a frame into a TX mailbox; whether that frame
    // was ever acknowledged on the wire is settled milliseconds later and shows up only
    // here, as tx_success or tx_timedout.  A backend that needs to know whether it is
    // talking to anything at all has to read these - see the probe in AP_PNUGimbal_Backend.
    const AP_HAL::CANIface::bus_stats_t *get_can_statistics(void) const {
        return (_can_iface != nullptr) ? _can_iface->get_statistics() : nullptr;
    }

    // True while the interface is in bus-off and has not yet been recovered.  Momentary:
    // CANIface::clearErrors() clears it on the next select(), and the CUMULATIVE count is
    // bus_stats_t::num_busoff_err.  Read both.
    bool can_is_busoff(void) const {
        return (_can_iface != nullptr) && _can_iface->is_busoff();
    }

private:

    void loop(void);                // thread entry
    void rx_spin(void);             // drain the interface and dispatch to the backends
    void tx_spin(void);             // let each backend send whatever it has pending

    void create_backends(void);     // allocate and validate the selected backends
    bool add_backend(AP_PNU_CAN_Backend *backend);
    void report_startup(void);      // the one-shot line described at set_init_error()
    void report_tx_error(uint32_t can_id, int result);
    void report_unclaimed(uint32_t can_id);

    static AP_PNU_CAN *_singleton;

    // PNU-ISSUE(D1/D10) lesson: every member carries an initialiser.  Drivers are
    // allocated with NEW_NOTHROW, which resolves to calloc, so this is hygiene rather
    // than a bug fix - but it removes a dependency on allocator behaviour that nothing
    // states as a contract, and it keeps working if an instance is ever placed
    // differently.
    char _thread_name[10] = {};
    bool _initialized = false;
    uint8_t _driver_index = 0;
    AP_HAL::CANIface *_can_iface = nullptr;

    AP_PNU_CAN_Backend *_backends[AP_PNU_CAN_MAX_BACKENDS] = {};
    uint8_t _num_backends = 0;

#if AP_PNUGIMBAL_ENABLED
    // typed alias into _backends, so a control layer does not have to search
    AP_PNUGimbal_Backend *_gimbal = nullptr;
#endif

#if AP_PNUSAR_ENABLED
    AP_PNUSAR *_sar = nullptr;
#endif

    HAL_Semaphore _sem;

    // the interface signals this when a frame arrives; handed to set_event_handle() in
    // add_interface(), same as AP_PMUCAN
    HAL_BinarySemaphore sem_handle;

    char _init_error[58] = {};              // empty means "no failure recorded"
    bool _startup_reported = false;

    uint32_t _loop_cnt = 0;

    // PNU-ISSUE(D6) note: AP_PMUCAN accumulated five counters that were incremented and
    // never read anywhere in the tree.  Every counter here is read by the message that
    // reports it; do not add one without a reader.  One rate limiter per cause, too -
    // sharing a limiter lets a permanent condition crowd out a genuine fault, which is
    // the 2026-10-14 lesson from the camera path.
    uint32_t _short_frame_cnt = 0;
    uint32_t _last_short_frame_warn_ms = 0;
    uint32_t _tx_err_cnt = 0;
    int16_t  _last_tx_err_res = 0;      // CANIface::send() result of the last failure
    uint32_t _last_tx_err_warn_ms = 0;
    uint32_t _unclaimed_cnt = 0;
    uint32_t _last_unclaimed_warn_ms = 0;

    AP_Int8  _opts;
    AP_Int8  _gimbal_type;
    AP_Int8  _gimbal_mode;
    AP_Int16 _master_id;
    AP_Int8  _motor_id[AP_PNUGIMBAL_NUM_AXES];
    AP_Float _p_max;
    AP_Float _v_max;
    AP_Float _kp_max;
    AP_Float _kd_max;
    AP_Float _t_max;
    AP_Float _mech_limit_deg[AP_PNUGIMBAL_NUM_AXES];
    AP_Float _slew_rate_degs;
    AP_Float _posvel_speed_degs;
    AP_Int8  _maintenance;
    AP_Int8  _homing_enabled;
    AP_Float _homing_vel_degs;
    AP_Float _homing_kd;
    AP_Float _homing_kp;
    AP_Int32 _homing_stall_ms;
    AP_Float _homing_stall_delta_degs;
    AP_Float _homing_range_tol_degs;
    AP_Float _homing_reconfirm_tol_degs;
    AP_Float _operating_margin_degs;
    AP_Int8  _axis_reversed[AP_PNUGIMBAL_NUM_AXES];
    AP_Int8  _sar_start_checks;
    AP_Int32 _gimbal_startup_delay_ms;
    AP_Int8  _gimbal_probe;
    AP_Int8  _gimbal_commission;
    AP_Int8  _gimbal_run_probe;
    AP_Int8  _gimbal_zero_diag;
    AP_Int8  _gimbal_move;
    AP_Float _gimbal_move_env_deg;
    AP_Float _homing_torque_nm;
    AP_Float _run_torque_nm;
    AP_Float _trim_deg[AP_PNUGIMBAL_NUM_AXES];
};

namespace AP {
    AP_PNU_CAN *pnu_can();
};

#endif  // AP_PNU_CAN_ENABLED
