/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// PNU : TEMPORARY SAR BENCH DEBUG MODE.  DELETE THIS FILE AFTER THE BENCH TEST.
//
// HOW TO REMOVE THE WHOLE FEATURE.  Delete this file and AP_PNUSAR_BenchDebug.h, then
// remove the five hooks - each is a single `#if PNU_SAR_BENCH_DEBUG` block and each says
// BENCH DEBUG in its first line:
//
//   1. AP_PNUSAR.h          the include, the four method declarations and the member block
//   2. AP_PNUSAR.cpp        init()                 - one call to bench_init()
//   3. AP_PNUSAR.cpp        update()               - one call to bench_update()
//   4. AP_PNUSAR.cpp        start_blocked_reason() - the PNU_SAR_BENCH_CHECKS() wrapper
//   5. AP_PNUSAR_Nav.cpp    nav_snapshot()         - the early branch to bench_nav_snapshot()
//
// Nothing else in the tree refers to it.  With the macro at its default of 0 the hooks
// compile to nothing and the production path is byte-for-byte what it was.
//
// WHAT IS REAL AND WHAT IS SYNTHETIC, stated once so it cannot be misread:
//
//   REAL       the 0x510 heartbeat and the Live_Counter, the 0x521 and 0x522 responses,
//              the 2 s response window, the 3 s heartbeat timeout, every SAR_STATUS
//              transition, the pending-command machinery, the 0x501/0x502 frames and the
//              whole MAVLink TM 51050 path.  NOTHING ON THE SAR SIDE IS EVER FABRICATED.
//   SYNTHETIC  the navigation bundle's contents, because no GPS is fitted, and the
//              Start/Stop trigger, which comes from the arming switch because no custom
//              GCS is attached.

#include "AP_PNUSAR.h"

#if AP_PNUSAR_ENABLED && PNU_SAR_BENCH_DEBUG

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;


// -------------------------------------------------------------------------
// bench_init : say what this build is, once, at the top of the boot
// -------------------------------------------------------------------------
void AP_PNUSAR::bench_init(void)
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SARDBG: bench mode active, synthetic navigation");
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SARDBG: SAR BENCH DEBUG build - not airworthy");
}


// -------------------------------------------------------------------------
// bench_update : the arm/disarm trigger and the debug narration
// -------------------------------------------------------------------------
// Called at the END of update(), after check_pending(), so every edge it reports is the
// state this tick actually reached.
//
// THE ARM EDGE IS AN INTERNAL EVENT, NOT A FAKE TC.  It calls the same
// handle_start_request() and handle_stop_request() a real TC 50050 reaches, so the
// interlock, the 0x501/0x502 send, the 2 s window and the state machine are the
// production ones.  No MAVLink packet is constructed, gcs().SAR_Ctrl is never written and
// gcs().SAR_Ctrl_Seq is never touched - a real TC arriving during a bench session is
// still handled exactly as it would be in a production build.
// -------------------------------------------------------------------------
void AP_PNUSAR::bench_update(void)
{
    // ---- the first REAL heartbeat ------------------------------------------------
    // _ever_connected is set only by handle_heartbeat() on a validated 0x510, so this
    // line cannot appear without a device on the bus.
    if (_ever_connected && !_bench_hb_seen) {
        _bench_hb_seen = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: real heartbeat received");
    }

    // ---- the arm/disarm edge -------------------------------------------------------
    // _bench_armed_prev starts false, so a boot into the normal disarmed state produces
    // NO edge and therefore no Stop.  One event per transition and none while the state
    // is unchanged.
    const bool armed = hal.util->get_soft_armed();
    if (armed != _bench_armed_prev) {
        _bench_armed_prev = armed;

        if (armed) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: ARM -> START request");
            handle_start_request();
            if (_pending == PNUSAR_Pending::START) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: CAN 0x501 requested");
            }
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: DISARM -> STOP request");
            handle_stop_request();
            if (_pending == PNUSAR_Pending::STOP) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: CAN 0x502 requested");
            }
        }
    }

    // ---- what the real device did with it ------------------------------------------
    // Polled rather than hooked into handle_response() and check_pending(), so that the
    // production command path has no bench code in it at all.  A window that closes is
    // either a confirmation or a timeout, and _not_responding is what tells them apart.
    if (_bench_pending_prev != PNUSAR_Pending::NONE &&
        _pending == PNUSAR_Pending::NONE) {
        const bool was_start = (_bench_pending_prev == PNUSAR_Pending::START);
        if (_not_responding) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SARDBG: response timeout (%s)",
                          was_start ? "Start" : "Stop");
        } else if (was_start) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: START response confirmed");
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: STOP response confirmed");
        }
    }
    _bench_pending_prev = _pending;

    // ---- the navigation gate --------------------------------------------------------
    if (_nav_tx_enabled != _bench_nav_prev) {
        _bench_nav_prev = _nav_tx_enabled;
        if (_nav_tx_enabled) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: synthetic NAV 10Hz active");
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                          "SARDBG: SYNTH lat %.4f lng %.4f alt %.1fm st %u sats %u",
                          (double)(PNU_SAR_BENCH_LAT_E7 * 1.0e-7),
                          (double)(PNU_SAR_BENCH_LNG_E7 * 1.0e-7),
                          (double)(PNU_SAR_BENCH_ALT_CM * 0.01),
                          (unsigned)PNU_SAR_BENCH_STATUS, (unsigned)PNU_SAR_BENCH_NSATS);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "SARDBG: synthetic NAV stopped");
        }
    }
}


// -------------------------------------------------------------------------
// bench_nav_snapshot : one synthetic bundle, on the VEHICLE thread
// -------------------------------------------------------------------------
// Packs the SAME nine frames into the SAME _bundle that the production path fills, using
// the SAME codec helpers - encode_u16(), encode_i16(), encode_angle(), put_le*() - so
// there is one implementation of the ICD's scaling and byte order in this tree and this
// file does not become a second one.  The CAN thread's send_bundle() then transmits it
// with no idea that the values came from anywhere unusual, which is what keeps the frame
// order, the bundle gate, the staleness check, the drop accounting and the transport
// queue identical to production.
//
// WHAT IS DELIBERATELY ABSENT.  ICD 14.7's automatic-termination checks are every one of
// them a statement about a GPS that is not fitted, and the EKF failsafe a statement about
// a navigation solution with no sensors to build it from.  Both are skipped HERE, inside
// the SAR path, for the SAR path only.  The vehicle's own EKF failsafe is untouched and
// acts exactly as it would in a production build.
// -------------------------------------------------------------------------
void AP_PNUSAR::bench_nav_snapshot(void)
{
    // The overrun case is production's, and it is kept: a snapshot still sitting here
    // means the CAN thread did not reach the last one, and that is a dropped bundle
    // whatever built it.
    if (_bundle.ready) {
        note_bundle_drop(AP_PNUSAR_DROP_OVERRUN, "overrun");
    }

    memset(_bundle.data, 0, sizeof(_bundle.data));
    uint8_t (&f)[AP_PNUSAR_NAV_FRAMES][8] = _bundle.data;
    bool rng = false;

    const uint32_t now_ms = AP_HAL::millis();
    const uint64_t snapshot_us = AP_HAL::micros64();

    // 0x400 GPS_POSITION : B0-3 Lat i32 *1e7, B4-7 Lng i32 *1e7.
    // Written as integers, never through a float: 1e-7 deg does not survive float32 and
    // ICD 2.1 calls that out by name.  The synthetic constants are already scaled.
    put_le_i32(&f[0][0], (int32_t)PNU_SAR_BENCH_LAT_E7);
    put_le_i32(&f[0][4], (int32_t)PNU_SAR_BENCH_LNG_E7);

    // 0x401 GPS_MOTION : Alt i32 *100 (already centimetres), Spd u16 *100, GCrs u16 *100.
    put_le_i32(&f[1][0], (int32_t)PNU_SAR_BENCH_ALT_CM);
    put_le16(&f[1][4], encode_u16(PNU_SAR_BENCH_SPD_MS, 100.0f, rng));
    put_le16(&f[1][6], encode_angle(PNU_SAR_BENCH_GCRS_DEG, rng));

    // 0x402 GPS_AUX : VZ i16 *100 POSITIVE DOWNWARD, GPS_Yaw u16 *100, HDop, VDop.
    put_le_i16(&f[2][0], encode_i16(PNU_SAR_BENCH_VZ_MS, 100.0f, rng));
    put_le16(&f[2][2], encode_angle(PNU_SAR_BENCH_GPS_YAW_DEG, rng));
    put_le16(&f[2][4], encode_u16(PNU_SAR_BENCH_HDOP, 100.0f, rng));
    put_le16(&f[2][6], encode_u16(PNU_SAR_BENCH_VDOP, 100.0f, rng));

    // 0x403 GPS_ACCURACY : ALL FOUR UNAVAILABLE, and that is the honest encoding.
    // HAcc, VAcc, SAcc and YAcc are receiver-reported accuracy measurements.  There is no
    // receiver, so there is no accuracy to report, and inventing four plausible numbers
    // would put values on the bus that a post-processing chain would weight its solution
    // by.  ICD 2.3 and 6.3 give the sentinel for exactly this case.  Note that they take
    // the sentinel WITHOUT setting ENCODING_ERROR - unavailable is not a range error.
    put_le16(&f[3][0], AP_PNUSAR_INVALID_U16);
    put_le16(&f[3][2], AP_PNUSAR_INVALID_U16);
    put_le16(&f[3][4], AP_PNUSAR_INVALID_U16);
    put_le16(&f[3][6], AP_PNUSAR_INVALID_U16);

    // 0x404 ATTITUDE : the synthetic attitude, MARKED VALID.
    //
    // A DELIBERATE BENCH-ONLY DIVERGENCE FROM ICD 16.4, which says an unavailable
    // attitude must take its sentinels and leave the flags clear rather than have a
    // substitute marked valid.  That rule protects a flight log from a level, north-
    // facing SAR that was never measured.  Here the point of the exercise is to watch a
    // receiver decode 0x404, and sentinels with empty flags would test nothing - so the
    // values go out marked valid and the ENTIRE BUILD is labelled SAR BENCH DEBUG
    // instead, on the GCS at boot and again whenever navigation starts.
    //
    // The production path is unchanged and still sends sentinels with empty flags until
    // step 3f supplies a measured attitude.  NOTHING HERE TOUCHES THE GIMBAL.
    put_le_i16(&f[4][0], encode_i16(PNU_SAR_BENCH_ROLL_DEG, 100.0f, rng));
    put_le_i16(&f[4][2], encode_i16(PNU_SAR_BENCH_PITCH_DEG, 100.0f, rng));
    put_le16(&f[4][4], encode_angle(PNU_SAR_BENCH_YAW_DEG, rng));
    // _att_seq is the next value to use, _att_seq_tx the one that goes out - the same
    // split production uses, so SARN.Seq still lines up with the receiver's stream.
    _att_seq_tx = _att_seq++;
    f[4][6] = _att_seq_tx;
    _att_flags = AP_PNUSAR_ATTF_ROLL_VALID | AP_PNUSAR_ATTF_PITCH_VALID |
                 AP_PNUSAR_ATTF_YAW_VALID | AP_PNUSAR_ATTF_FRESH;
    f[4][7] = _att_flags;

    // 0x405 GPS_TIME_STATUS : GMS u32, GWk u16, Status u8, NSats u8.
    // GMS runs off the FC's own millisecond clock from a fixed base, so it advances in
    // step with Snapshot_TimeUS below and the two are consistent by construction.  The
    // modulo is the week rollover, which a receiver is entitled to see happen.
    const uint32_t gms = (uint32_t)((PNU_SAR_BENCH_TOW_BASE_MS + (uint64_t)now_ms) %
                                    PNU_SAR_BENCH_WEEK_MS);
    put_le32(&f[5][0], gms);
    put_le16(&f[5][4], (uint16_t)PNU_SAR_BENCH_GPS_WEEK);
    f[5][6] = (uint8_t)PNU_SAR_BENCH_STATUS;
    f[5][7] = (uint8_t)PNU_SAR_BENCH_NSATS;

    // 0x406 GPS_SAMPLE_INFO : SMS u32, Delta u16, I u8, GPS_Flags u8.
    // SMS is "FC reception time of the most recent GPS message".  The synthetic sample is
    // produced here, now, so now_ms is literally that - and it is on the same clock the
    // real field would be.
    put_le32(&f[6][0], now_ms);
    put_le16(&f[6][4], (uint16_t)PNU_SAR_BENCH_DELTA_MS);
    f[6][6] = (uint8_t)PNU_SAR_BENCH_INSTANCE;

    // 0x407 GPS_DIAGNOSTICS : AEl i32 *100, RTCMFU u16, RTCMFD u16.
    // AEl UNAVAILABLE - there is no geoid separation to subtract and ICD 6.1 forbids
    // copying Alt into it.  RTCM statistics UNAVAILABLE - ICD 6.5 says exactly how to say
    // so: "transmit RTCM_STATS_AVAILABLE = 0 and zero counters", which is zeroes here and
    // a clear bit 6 below.  Neither is invented.
    put_le_i32(&f[7][0], (int32_t)AP_PNUSAR_INVALID_I32);
    put_le16(&f[7][4], 0U);
    put_le16(&f[7][6], 0U);

    // 0x408 SNAPSHOT_TIME_US : u64 microseconds since FC boot, the same axis as the
    // dataflash TimeUS, and the same value send_bundle() ages this bundle against.
    put_le64(&f[8][0], snapshot_us);

    // GPS_Flags last, because ENCODING_ERROR is only known once everything is encoded.
    //
    //   GPS_USED        CLEAR - there is no AP_GPS primary, and the bit means exactly that
    //   VV              set   - a vertical velocity is provided
    //   GPS_FRESH       set   - the sample was produced this instant, age 0
    //   GPS_TIME_VALID  set   - GMS and GWk are the synthetic pair above
    //   ENCODING_ERROR  from the codec, and it should never fire on fixed constants
    //   AEL_VALID       CLEAR - AEl is the sentinel
    //   RTCM_STATS      CLEAR - the counters are zero and unavailable
    uint8_t gps_flags = AP_PNUSAR_GPSF_VV | AP_PNUSAR_GPSF_FRESH |
                        AP_PNUSAR_GPSF_TIME_VALID;
    if (rng) {
        gps_flags |= AP_PNUSAR_GPSF_ENC_ERROR;
    }
    f[6][7] = gps_flags;

    _bundle.time_us = snapshot_us;
    _bundle.ready = true;

    // The production SARN record, unchanged, so the existing counters and the ATT_Seq
    // trail read exactly as they do in a flight log.
    log_nav();
    // And the bench record beside it, which is where the synthetic content is marked.
    bench_log_nav();
}


// -------------------------------------------------------------------------
// bench_log_nav : SARD, one row per synthetic bundle
// -------------------------------------------------------------------------
// SARN says a bundle was built; this says WHAT WAS IN IT AND THAT IT WAS NOT MEASURED.
// Syn is 1 in every row this file can write, which is the point: a log containing SARD at
// all was produced by a bench debug build, and no row of it is sensor data.
// -------------------------------------------------------------------------
void AP_PNUSAR::bench_log_nav(void)
{
#if HAL_LOGGING_ENABLED
    AP::logger().Write("SARD",
                       "TimeUS,Syn,Lat,Lng,Alt,Spd,Crs,Yaw,Stat,NSat,Seq",
                       "s#ddmnhh--#",
                       "F-00B000--0",
                       "QBiiifffBBB",
                       AP_HAL::micros64(),
                       (uint8_t)1,
                       (int32_t)PNU_SAR_BENCH_LAT_E7,
                       (int32_t)PNU_SAR_BENCH_LNG_E7,
                       (int32_t)PNU_SAR_BENCH_ALT_CM,
                       (float)PNU_SAR_BENCH_SPD_MS,
                       (float)PNU_SAR_BENCH_GCRS_DEG,
                       (float)PNU_SAR_BENCH_YAW_DEG,
                       (uint8_t)PNU_SAR_BENCH_STATUS,
                       (uint8_t)PNU_SAR_BENCH_NSATS,
                       _att_seq_tx);
#endif
}

#endif  // AP_PNUSAR_ENABLED && PNU_SAR_BENCH_DEBUG
