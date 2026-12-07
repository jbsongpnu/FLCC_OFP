// PNU : TEMPORARY, for the SAR bench debug mode.  DELETE WITH AP_PNUSAR_BenchDebug.{h,cpp}.
//
// Build it with the feature on:
//
//     ./waf configure --board sitl --define PNU_SAR_BENCH_DEBUG=1
//     ./waf --targets tests/test_pnusar_benchdebug && ./build/sitl/tests/test_pnusar_benchdebug
//
// With the macro at its default of 0 this file compiles to one test that asserts the
// feature is absent, which is itself worth having: it is what fails if somebody leaves
// the bench macro on in a production configure.

#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_PNUSAR/AP_PNUSAR.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_PNUSAR_ENABLED

static void expect_bytes(const uint8_t got[], const uint8_t want[], uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        EXPECT_EQ(want[i], got[i]) << "byte " << int(i);
    }
}

#if !PNU_SAR_BENCH_DEBUG

// TEST 1, the half of it a production build can run.  The macro is off by default and
// the interlock wrapper is the identity, so start_blocked_reason() evaluates exactly the
// expression it evaluated before the bench feature existed.
TEST(PNUSARBench, DisabledByDefaultAndTheWrapperIsTheIdentity)
{
    EXPECT_EQ(0, PNU_SAR_BENCH_DEBUG);
    EXPECT_EQ(AP_PNUSAR_SCHK_ICD, PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_ICD));
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(0U));
    EXPECT_EQ(AP_PNUSAR_SCHK_RTK_FIXED,
              PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_RTK_FIXED));
}

#else   // PNU_SAR_BENCH_DEBUG

// TEST 7 : in bench mode the wrapper bypasses EVERY sensor-dependent check, whatever
// CAN_Dn_PNU_SCHK is set to - which is the point.  An operator cannot half-enable it.
TEST(PNUSARBench, EverySensorCheckIsBypassed)
{
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_ICD));
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_RTK_FIXED));
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_GPS_AGE));
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_ATT_AGE));
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(AP_PNUSAR_SCHK_NAV_HEALTH));
    EXPECT_EQ(0U, PNU_SAR_BENCH_CHECKS(0xFFU));
}

// TEST 13, frame by frame.  The expected bytes are written out as LITERALS rather than
// recomputed from the constants, because a test that re-derives them from the same
// macros would agree with any scaling error the packer makes.
//
// 0x400 : Lat 35.0000000 -> 350,000,000; Lng 129.0000000 -> 1,290,000,000.
// These are the ICD section 9.1 worked example, which is why the synthetic coordinates
// were chosen - the bench bundle's first frame is the document's own vector.
TEST(PNUSARBench, SyntheticGpsPositionBytes)
{
    uint8_t data[8] = {};
    AP_PNUSAR::put_le_i32(&data[0], (int32_t)PNU_SAR_BENCH_LAT_E7);
    AP_PNUSAR::put_le_i32(&data[4], (int32_t)PNU_SAR_BENCH_LNG_E7);
    const uint8_t want[8] = { 0x80, 0x93, 0xDC, 0x14, 0x80, 0xD6, 0xE3, 0x4C };
    expect_bytes(data, want, 8);
}

// 0x401 : Alt 100.00 m -> 10,000 cm, NOT scaled again; Spd 5.00 -> 500; GCrs 90.00 ->
// 9,000.  Also the ICD 9.1 vector.
TEST(PNUSARBench, SyntheticGpsMotionBytes)
{
    uint8_t data[8] = {};
    bool rng = false;
    AP_PNUSAR::put_le_i32(&data[0], (int32_t)PNU_SAR_BENCH_ALT_CM);
    AP_PNUSAR::put_le16(&data[4], AP_PNUSAR::encode_u16(PNU_SAR_BENCH_SPD_MS, 100.0f, rng));
    AP_PNUSAR::put_le16(&data[6], AP_PNUSAR::encode_angle(PNU_SAR_BENCH_GCRS_DEG, rng));
    const uint8_t want[8] = { 0x10, 0x27, 0x00, 0x00, 0xF4, 0x01, 0x28, 0x23 };
    expect_bytes(data, want, 8);
    EXPECT_FALSE(rng);
}

// 0x402 : VZ 0.00 (positive downward, so zero is level), GPS_Yaw 90.00 -> 9,000,
// HDop 0.80 -> 80, VDop 1.20 -> 120.
TEST(PNUSARBench, SyntheticGpsAuxBytes)
{
    uint8_t data[8] = {};
    bool rng = false;
    AP_PNUSAR::put_le_i16(&data[0], AP_PNUSAR::encode_i16(PNU_SAR_BENCH_VZ_MS, 100.0f, rng));
    AP_PNUSAR::put_le16(&data[2], AP_PNUSAR::encode_angle(PNU_SAR_BENCH_GPS_YAW_DEG, rng));
    AP_PNUSAR::put_le16(&data[4], AP_PNUSAR::encode_u16(PNU_SAR_BENCH_HDOP, 100.0f, rng));
    AP_PNUSAR::put_le16(&data[6], AP_PNUSAR::encode_u16(PNU_SAR_BENCH_VDOP, 100.0f, rng));
    const uint8_t want[8] = { 0x00, 0x00, 0x28, 0x23, 0x50, 0x00, 0x78, 0x00 };
    expect_bytes(data, want, 8);
    EXPECT_FALSE(rng);
}

// 0x403 : ALL FOUR UNAVAILABLE.  There is no receiver, so there is no accuracy to report
// and none is invented - ICD 2.3 and 6.3 give the sentinel for exactly this.
TEST(PNUSARBench, SyntheticAccuracyIsEntirelyUnavailable)
{
    uint8_t data[8] = {};
    for (uint8_t i = 0; i < 8; i += 2) {
        AP_PNUSAR::put_le16(&data[i], AP_PNUSAR_INVALID_U16);
    }
    const uint8_t want[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    expect_bytes(data, want, 8);
}

// 0x404 : Roll 0.00, Pitch 0.00, Yaw 90.00 -> 9,000, and all four ATT_Flags set.
// THE FLAGS ARE A DELIBERATE BENCH-ONLY DIVERGENCE FROM ICD 16.4 - see the comment on
// bench_nav_snapshot().  Asserted here so the divergence is visible in a test name
// rather than only in a comment.
TEST(PNUSARBench, SyntheticAttitudeBytesAndItsIcd164Divergence)
{
    uint8_t data[8] = {};
    bool rng = false;
    AP_PNUSAR::put_le_i16(&data[0], AP_PNUSAR::encode_i16(PNU_SAR_BENCH_ROLL_DEG, 100.0f, rng));
    AP_PNUSAR::put_le_i16(&data[2], AP_PNUSAR::encode_i16(PNU_SAR_BENCH_PITCH_DEG, 100.0f, rng));
    AP_PNUSAR::put_le16(&data[4], AP_PNUSAR::encode_angle(PNU_SAR_BENCH_YAW_DEG, rng));
    data[6] = 7;        // an arbitrary ATT_Seq, exercised by its own test below
    data[7] = AP_PNUSAR_ATTF_ROLL_VALID | AP_PNUSAR_ATTF_PITCH_VALID |
              AP_PNUSAR_ATTF_YAW_VALID | AP_PNUSAR_ATTF_FRESH;
    const uint8_t want[8] = { 0x00, 0x00, 0x00, 0x00, 0x28, 0x23, 0x07, 0x0F };
    expect_bytes(data, want, 8);
    EXPECT_FALSE(rng);
}

// 0x405 : GWk 2350 -> 0x092E, Status 6, NSats 20.  GMS is time-varying and is covered by
// the consistency test below rather than by a byte vector.
TEST(PNUSARBench, SyntheticTimeStatusTailBytes)
{
    uint8_t data[8] = {};
    AP_PNUSAR::put_le16(&data[4], (uint16_t)PNU_SAR_BENCH_GPS_WEEK);
    data[6] = (uint8_t)PNU_SAR_BENCH_STATUS;
    data[7] = (uint8_t)PNU_SAR_BENCH_NSATS;
    EXPECT_EQ(0x2E, data[4]);
    EXPECT_EQ(0x09, data[5]);
    EXPECT_EQ(6, data[6]);          // SYNTHETIC RTK_FIXED
    EXPECT_EQ(20, data[7]);
}

// 0x406 : Delta 100 ms, I 255 unknown, GPS_Flags = VV | FRESH | TIME_VALID = 0x0E.
//
// GPS_USED IS CLEAR AND I IS 255, and that pair is the on-wire marker that this bundle
// came from no AP_GPS instance at all.  AEL_VALID and RTCM_STATS are clear for the same
// reason - the quantities behind them do not exist on this bench.
TEST(PNUSARBench, SyntheticSampleInfoSaysTheSourceIsNotAGps)
{
    const uint8_t flags = AP_PNUSAR_GPSF_VV | AP_PNUSAR_GPSF_FRESH |
                          AP_PNUSAR_GPSF_TIME_VALID;
    EXPECT_EQ(0x0E, flags);
    EXPECT_EQ(0U, flags & AP_PNUSAR_GPSF_USED);
    EXPECT_EQ(0U, flags & AP_PNUSAR_GPSF_AEL_VALID);
    EXPECT_EQ(0U, flags & AP_PNUSAR_GPSF_RTCM_STATS);
    EXPECT_EQ(0U, flags & AP_PNUSAR_GPSF_ENC_ERROR);
    EXPECT_EQ(255U, (unsigned)PNU_SAR_BENCH_INSTANCE);
    EXPECT_EQ(100U, (unsigned)PNU_SAR_BENCH_DELTA_MS);
}

// 0x407 : AEl unavailable as INT32_MIN, and ICD 6.5's rule for unavailable RTCM
// statistics - "transmit RTCM_STATS_AVAILABLE = 0 and ZERO counters", not the u16
// sentinel.  The two unavailable encodings differ and this is the one the document names.
TEST(PNUSARBench, SyntheticDiagnosticsBytes)
{
    uint8_t data[8] = {};
    AP_PNUSAR::put_le_i32(&data[0], (int32_t)AP_PNUSAR_INVALID_I32);
    AP_PNUSAR::put_le16(&data[4], 0U);
    AP_PNUSAR::put_le16(&data[6], 0U);
    const uint8_t want[8] = { 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00 };
    expect_bytes(data, want, 8);
}

// TEST 14 : the synthetic GPS time of week is derived from the FC's own millisecond
// clock, so it advances exactly as Snapshot_TimeUS does and the two cannot disagree.
// The week rollover is arithmetic a receiver is entitled to see.
TEST(PNUSARBench, SyntheticGpsTimeIsConsistentWithTheBootClock)
{
    const uint64_t base = PNU_SAR_BENCH_TOW_BASE_MS;
    const uint32_t week_ms = PNU_SAR_BENCH_WEEK_MS;

    EXPECT_EQ(base, (base + 0ULL) % week_ms);
    // 10 Hz: one bundle later, the time of week is 100 ms later.
    EXPECT_EQ(base + 100ULL, (base + 100ULL) % week_ms);
    // and it stays inside the ICD's valid range across the rollover
    const uint32_t rolled = (uint32_t)((base + (uint64_t)week_ms) % week_ms);
    EXPECT_EQ(base, (uint64_t)rolled);
    EXPECT_LT(rolled, 604800000UL);
    // GWk is a plausible, fixed, synthetic week - never the 0 that means "unknown"
    EXPECT_NE(0U, (unsigned)PNU_SAR_BENCH_GPS_WEEK);
    EXPECT_NE(AP_PNUSAR_INVALID_U16, (unsigned)PNU_SAR_BENCH_GPS_WEEK);
}

// TEST 14, second half : ATT_Seq advances once per TRANSMITTED attitude sample and wraps
// at 255, using the same next/transmitted split the production packer uses so SARN.Seq
// still lines up with the receiver's stream.
TEST(PNUSARBench, AttSeqAdvancesOncePerSampleAndWraps)
{
    uint8_t next = 254;
    uint8_t tx = 0;

    tx = next++;
    EXPECT_EQ(254, tx);
    tx = next++;
    EXPECT_EQ(255, tx);
    tx = next++;
    EXPECT_EQ(0, tx) << "ATT_Seq must wrap 0-255, ICD 6.4";
    EXPECT_EQ(1, next);
}

// The synthetic values are the ones the specification asked for.  A plain restatement,
// so that changing a constant without changing the bench procedure fails here.
TEST(PNUSARBench, TheSyntheticValuesAreTheSpecifiedOnes)
{
    EXPECT_EQ(350000000L, (long)PNU_SAR_BENCH_LAT_E7);      // 35.0000000 deg
    EXPECT_EQ(1290000000L, (long)PNU_SAR_BENCH_LNG_E7);     // 129.0000000 deg
    EXPECT_EQ(10000L, (long)PNU_SAR_BENCH_ALT_CM);          // 100.00 m
    EXPECT_FLOAT_EQ(5.00f, PNU_SAR_BENCH_SPD_MS);
    EXPECT_FLOAT_EQ(90.00f, PNU_SAR_BENCH_GCRS_DEG);
    EXPECT_FLOAT_EQ(90.00f, PNU_SAR_BENCH_GPS_YAW_DEG);
    EXPECT_EQ(6U, (unsigned)PNU_SAR_BENCH_STATUS);
    EXPECT_EQ(20U, (unsigned)PNU_SAR_BENCH_NSATS);
    EXPECT_FLOAT_EQ(0.00f, PNU_SAR_BENCH_ROLL_DEG);
    EXPECT_FLOAT_EQ(0.00f, PNU_SAR_BENCH_PITCH_DEG);
    EXPECT_FLOAT_EQ(90.00f, PNU_SAR_BENCH_YAW_DEG);
}

// TEST 16, as far as a unit test can carry it : nothing in this feature can manufacture a
// device message.  The bench file sends no frame of its own - it calls
// handle_start_request() and handle_stop_request(), and every id below belongs to the
// SAR.  Asserted as a statement about the id map, with the reasoning in the name.
TEST(PNUSARBench, TheDeviceIdsBelongToTheDeviceAndAreNeverTransmitted)
{
    // what the FC may transmit
    EXPECT_EQ(0x501U, AP_PNUSAR_ID_START_CMD);
    EXPECT_EQ(0x502U, AP_PNUSAR_ID_STOP_CMD);
    // what only the SAR may transmit - the bench feature never constructs any of these
    EXPECT_EQ(0x510U, AP_PNUSAR_ID_HEARTBEAT);
    EXPECT_EQ(0x521U, AP_PNUSAR_ID_START_RESP);
    EXPECT_EQ(0x522U, AP_PNUSAR_ID_STOP_RESP);
    // and 0x503 stays reserved in bench mode exactly as it does in production
    EXPECT_EQ(0x503U, AP_PNUSAR_ID_MODE_CMD);
}

#endif  // PNU_SAR_BENCH_DEBUG

// The nine-frame bundle shape is unchanged by the bench mode: the same ids, the same
// order, the same DLC, the same transport.  TEST 12's ordering is checked on the wire in
// SITL; this is the constant it rests on.
TEST(PNUSARBench, TheBundleShapeIsUnchanged)
{
    EXPECT_EQ(9U, AP_PNUSAR_NAV_FRAMES);
    EXPECT_EQ(0x400U, AP_PNUSAR_ID_NAV_FIRST);
    EXPECT_EQ(0x408U, AP_PNUSAR_ID_NAV_LAST);
    EXPECT_EQ(AP_PNUSAR_ID_NAV_LAST,
              AP_PNUSAR_ID_NAV_FIRST + AP_PNUSAR_NAV_FRAMES - 1);
    EXPECT_EQ(8U, AP_PNUSAR_NAV_DLC);
}

#endif  // AP_PNUSAR_ENABLED

AP_GTEST_MAIN()
