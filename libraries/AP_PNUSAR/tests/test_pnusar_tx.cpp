// PNU : the nine-frame navigation bundle against a TX queue SMALLER THAN THE BUNDLE.
//
//     ./waf configure --board sitl
//     ./waf --targets tests/test_pnusar_tx && ./build/sitl/tests/test_pnusar_tx
//
// WHY A FAKE INTERFACE AND NOT SITL.  The STM32H7 FDCAN Tx FIFO holds seven elements
// (AP_HAL_ChibiOS/CANFDIface.cpp: FDCAN_TX_FIFO_BUFFER_SIZE 126 words, 18 words each)
// and ICD 7.3's bundle is nine frames, so the eighth submission is refused on a
// perfectly healthy bus.  Nothing in SITL reproduces that: AP_HAL_SITL's CANIface
// carries a 100-element software queue (CANSocketIface.h) and its select() sets
// write_select unconditionally with the comment "Write queue is infinite"
// (CANSocketIface.cpp).  A SITL run therefore PASSES whether or not this bug is fixed,
// which is exactly how it reached hardware.  The fake below is the only place the real
// constraint exists.

#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/CANIface.h>
#include <AP_Math/AP_Math.h>
#include <AP_PNU_CAN/AP_PNU_CAN.h>
#include <AP_PNUSAR/AP_PNUSAR.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// send_bundle() reports a drop through GCS_SEND_TEXT, so the singleton has to exist.
GCS_Dummy _gcs;

#if AP_PNUSAR_ENABLED && AP_PNU_CAN_ENABLED

// -------------------------------------------------------------------------
// A CAN interface with a TX queue of a size WE choose
// -------------------------------------------------------------------------
// It models the one behaviour that matters and nothing else: send() takes a slot or
// refuses, and select() is the only thing that frees one.  @drain_per_select is the
// stand-in for bus time - one call to select() is "one frame finished on the wire".
class FakeCANIface : public AP_HAL::CANIface
{
public:
    uint8_t  capacity = 7;              // the STM32H7 figure, unless a test says otherwise
    uint8_t  occupied = 0;
    uint8_t  drain_per_select = 1;      // 0 means the bus never drains
    bool     select_lies = false;       // reports space it does not have
    int16_t  forced_result = 1;         // 1 = behave normally, negative = interface error

    uint32_t sent_ids[64] = {};
    uint8_t  sent_cnt = 0;
    uint32_t send_calls = 0;
    uint32_t select_calls = 0;

    void reset(uint8_t cap, uint8_t pre_occupied = 0)
    {
        capacity = cap;
        occupied = pre_occupied;
        drain_per_select = 1;
        select_lies = false;
        forced_result = 1;
        sent_cnt = 0;
        send_calls = 0;
        select_calls = 0;
        memset(sent_ids, 0, sizeof(sent_ids));
    }

    int16_t send(const AP_HAL::CANFrame &frame, uint64_t tx_deadline,
                 CanIOFlags flags) override
    {
        (void)tx_deadline;
        (void)flags;
        send_calls++;
        if (forced_result < 0) {
            return forced_result;
        }
        if (occupied >= capacity) {
            return 0;                   // CANFDIface.cpp: the TFQF branch, nothing queued
        }
        occupied++;
        if (sent_cnt < ARRAY_SIZE(sent_ids)) {
            sent_ids[sent_cnt++] = frame.id;
        }
        return 1;
    }

    bool select(bool &read_select, bool &write_select,
                const AP_HAL::CANFrame *const pending_tx, uint64_t timeout) override
    {
        (void)pending_tx;
        (void)timeout;
        select_calls++;
        read_select = false;
        if (select_lies) {
            write_select = true;        // claims space without freeing any
            return true;
        }
        if (drain_per_select == 0) {
            write_select = false;
            return false;               // the bus is not moving; no space before the deadline
        }
        occupied = (occupied > drain_per_select) ? (occupied - drain_per_select) : 0;
        write_select = true;
        return true;
    }

    bool init(const uint32_t bitrate) override { (void)bitrate; return true; }
    bool is_initialized() const override { return true; }
    bool set_event_handle(AP_HAL::BinarySemaphore *h) override { (void)h; return true; }
    int8_t get_iface_num() const override { return 0; }
    bool add_to_rx_queue(const CanRxItem &rx_item) override { (void)rx_item; return true; }
};

// -------------------------------------------------------------------------
// ONE AP_PNU_CAN PER BINARY - its constructor panics on a second.
// -------------------------------------------------------------------------
class TestSAR : public AP_PNUSAR
{
public:
    using AP_PNUSAR::AP_PNUSAR;
    using AP_PNUSAR::test_arm_bundle;
    using AP_PNUSAR::test_send_bundle;
    using AP_PNUSAR::test_bundle_tx_cnt;
    using AP_PNUSAR::test_bundle_drop_cnt;
    using AP_PNUSAR::test_last_drop_reason;
};

static FakeCANIface &iface(void)
{
    static FakeCANIface f;
    return f;
}

static AP_PNU_CAN &driver(void)
{
    static AP_PNU_CAN can;
    static bool added = can.add_interface(&iface());
    (void)added;
    return can;
}

static TestSAR &sar(void)
{
    static TestSAR backend(driver());
    return backend;
}

// Submit the nine ids the bundle submits, through the driver, with the real budget.
static bool submit_nine(void)
{
    const uint64_t deadline = AP_HAL::micros64() + AP_PNUSAR_TX_WAIT_BUDGET_US;
    for (uint8_t i = 0; i < AP_PNUSAR_NAV_FRAMES; i++) {
        const uint8_t data[8] = {};
        if (driver().send_frame_until(AP_PNUSAR_ID_NAV_FIRST + i, data,
                                      AP_PNUSAR_NAV_DLC, deadline) != 1) {
            return false;
        }
    }
    return true;
}

static void expect_ascending_bundle(const FakeCANIface &f)
{
    ASSERT_EQ(AP_PNUSAR_NAV_FRAMES, f.sent_cnt);
    for (uint8_t i = 0; i < AP_PNUSAR_NAV_FRAMES; i++) {
        EXPECT_EQ(AP_PNUSAR_ID_NAV_FIRST + i, f.sent_ids[i]) << "frame " << int(i);
    }
}

// TEST 1 : the real STM32H7 shape.  Seven slots, nine frames - the case that failed on
// the bench at 0x407, 402 bundles out of 402.
TEST(PNUSARTx, CapacitySevenSendsAllNine)
{
    iface().reset(7);
    EXPECT_TRUE(submit_nine());
    expect_ascending_bundle(iface());
    EXPECT_GT(iface().select_calls, 0U);        // it really did have to wait
}

// TEST 2 : six slots.
TEST(PNUSARTx, CapacitySixSendsAllNine)
{
    iface().reset(6);
    EXPECT_TRUE(submit_nine());
    expect_ascending_bundle(iface());
}

// TEST 3 : three free slots, the production shape - PMU and gimbal are registered ahead
// of SAR (AP_PNU_CAN.cpp) and submit up to four frames into the same FIFO first.
TEST(PNUSARTx, CapacityThreeSendsAllNine)
{
    iface().reset(3);
    EXPECT_TRUE(submit_nine());
    expect_ascending_bundle(iface());
}

// Same thing said the other way: a queue that is already part full when we arrive.
TEST(PNUSARTx, PreOccupiedQueueStillSendsAllNine)
{
    iface().reset(7, 4);                        // 7 deep, 4 already taken
    EXPECT_TRUE(submit_nine());
    expect_ascending_bundle(iface());
}

// TEST 4 : full now, space in a moment.
TEST(PNUSARTx, TemporaryFullThenAvailable)
{
    iface().reset(1);                           // one slot, so every frame but the first waits
    EXPECT_TRUE(submit_nine());
    expect_ascending_bundle(iface());
}

// TEST 5 : the bus is not draining.  Bounded failure, and the SAME failure the code had
// before the budget existed - not a hang.
TEST(PNUSARTx, PersistentFullFailsBounded)
{
    iface().reset(2);
    iface().drain_per_select = 0;
    const uint64_t deadline = AP_HAL::micros64() + AP_PNUSAR_TX_WAIT_BUDGET_US;
    const uint8_t data[8] = {};
    EXPECT_EQ(1, driver().send_frame_until(0x400, data, 8, deadline));
    EXPECT_EQ(1, driver().send_frame_until(0x401, data, 8, deadline));
    EXPECT_EQ(0, driver().send_frame_until(0x402, data, 8, deadline));
    EXPECT_EQ(2, iface().sent_cnt);
}

// TEST 6 : an interface error is not congestion, so it must not be waited out.
TEST(PNUSARTx, InterfaceErrorIsNotRetried)
{
    iface().reset(7);
    iface().forced_result = -1;
    const uint64_t deadline = AP_HAL::micros64() + AP_PNUSAR_TX_WAIT_BUDGET_US;
    const uint8_t data[8] = {};
    EXPECT_EQ(-1, driver().send_frame_until(0x400, data, 8, deadline));
    EXPECT_EQ(1U, iface().send_calls);          // exactly one attempt
    EXPECT_EQ(0U, iface().select_calls);        // and no waiting
}

// TEST 7 : a refused frame is never queued, so a retry cannot duplicate it.  This is the
// contract CANFDIface::send() keeps - it returns at the TFQF test before it writes a byte
// of message RAM - and the fake keeps it too.
TEST(PNUSARTx, NoDuplicateAfterRetry)
{
    iface().reset(2);
    EXPECT_TRUE(submit_nine());
    ASSERT_EQ(AP_PNUSAR_NAV_FRAMES, iface().sent_cnt);
    for (uint8_t i = 0; i < iface().sent_cnt; i++) {
        for (uint8_t j = uint8_t(i + 1); j < iface().sent_cnt; j++) {
            EXPECT_NE(iface().sent_ids[i], iface().sent_ids[j]) << "duplicate at " << int(j);
        }
    }
}

// TEST 8 : order, which ICD 7.3 requires and the receiver enforces by discarding.
TEST(PNUSARTx, OrderIsAscendingUnderWaiting)
{
    iface().reset(1);
    EXPECT_TRUE(submit_nine());
    expect_ascending_bundle(iface());
}

// A select() that reports space it does not have must not spin for ever.
TEST(PNUSARTx, AttemptCapBoundsAPathologicalSelect)
{
    iface().reset(0);                           // no slot will ever be free
    iface().select_lies = true;
    const uint64_t deadline = AP_HAL::micros64() + 1000000U;   // a budget it cannot reach
    const uint8_t data[8] = {};
    EXPECT_EQ(0, driver().send_frame_until(0x400, data, 8, deadline));
    EXPECT_LE(iface().send_calls, uint32_t(AP_PNU_CAN_SEND_MAX_ATTEMPTS));
}

// TEST 12, the half of it a unit test can carry: send_frame() is send_frame_wait() with a
// zero budget, so PMU and PNUGimbal still make ONE attempt and never wait.  Their timing
// is unchanged by construction rather than by measurement.
TEST(PNUSARTx, ZeroBudgetMakesOneAttemptAndNeverWaits)
{
    iface().reset(0);                           // full from the start
    const uint8_t data[8] = {};
    EXPECT_EQ(0, driver().send_frame_until(0x200, data, 8, 0));
    EXPECT_EQ(1U, iface().send_calls);
    EXPECT_EQ(0U, iface().select_calls);
}

// TEST 9 : a bundle counts as sent only when all nine frames were accepted.
TEST(PNUSARTx, BundleCountsOnlyAfterAllNineAreAccepted)
{
    iface().reset(7);
    const uint32_t tx0 = sar().test_bundle_tx_cnt();
    const uint32_t drop0 = sar().test_bundle_drop_cnt();

    sar().test_arm_bundle(AP_HAL::micros64());
    sar().test_send_bundle();

    EXPECT_EQ(tx0 + 1, sar().test_bundle_tx_cnt());
    EXPECT_EQ(drop0, sar().test_bundle_drop_cnt());
    expect_ascending_bundle(iface());
}

// TEST 10 : and an incomplete one counts as a drop, with the TX reason, exactly as before.
TEST(PNUSARTx, IncompleteBundleCountsAsATxDrop)
{
    iface().reset(4);
    iface().drain_per_select = 0;               // four frames fit, nothing drains
    const uint32_t tx0 = sar().test_bundle_tx_cnt();
    const uint32_t drop0 = sar().test_bundle_drop_cnt();

    sar().test_arm_bundle(AP_HAL::micros64());
    sar().test_send_bundle();

    EXPECT_EQ(tx0, sar().test_bundle_tx_cnt());
    EXPECT_EQ(drop0 + 1, sar().test_bundle_drop_cnt());
    EXPECT_EQ(AP_PNUSAR_DROP_TX, sar().test_last_drop_reason());
    EXPECT_EQ(4, iface().sent_cnt);             // 0x400..0x403, then abandoned
    EXPECT_EQ(AP_PNUSAR_ID_NAV_FIRST + 3, iface().sent_ids[3]);
}

// The budget is a ceiling, and it has to stay below the per-frame deadline: CANIface::
// select() discards expired TX mailboxes when it is entered, so a budget that outlived
// AP_PNU_CAN_SEND_TIMEOUT_US would let the wait cancel frames the same bundle queued.
TEST(PNUSARTx, BudgetStaysBelowThePerFrameDeadline)
{
    EXPECT_LT(AP_PNUSAR_TX_WAIT_BUDGET_US, AP_PNU_CAN_SEND_TIMEOUT_US);
}

#endif  // AP_PNUSAR_ENABLED && AP_PNU_CAN_ENABLED

AP_GTEST_MAIN()
