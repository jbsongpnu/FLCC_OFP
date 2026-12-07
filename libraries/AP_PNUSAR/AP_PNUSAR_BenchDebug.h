#pragma once

// PNU : TEMPORARY SAR BENCH DEBUG MODE.  DELETE THIS FILE AFTER THE BENCH TEST.
//
// It exists for one purpose: to exercise a real SAR device's CAN interface, its
// command/response sequence, the FC's navigation packing and MAVLink TM 51050 on a bench
// that has NO GPS, NO gimbal, NO modem and NO propulsion.  Everything the SAR itself does
// stays real - the 0x510 heartbeat, the 0x521 and 0x522 responses, the 2 s response
// window, the 3 s heartbeat timeout and every SAR_STATUS transition.  Nothing on the SAR
// side of the connector is ever fabricated.
//
// What IS synthetic is the navigation source, because there is no GPS on the bench, and
// the Start/Stop trigger, because there is no custom GCS to send TC 50050.
//
// HOW TO BUILD IT:
//
//     ./waf configure --board CubeOrangePlus --define PNU_SAR_BENCH_DEBUG=1
//     ./waf copter
//
// HOW TO REMOVE IT: see AP_PNUSAR_BenchDebug.cpp, which lists the five hooks.

#include "AP_PNUSAR_config.h"

// DEFAULT 0, AND THE WHOLE FEATURE IS BEHIND IT.  With it clear this header defines one
// pass-through macro and nothing else is compiled anywhere - the production path is not
// merely unused, it is absent.
#ifndef PNU_SAR_BENCH_DEBUG
#define PNU_SAR_BENCH_DEBUG 0
#endif

#if PNU_SAR_BENCH_DEBUG

// ---------------------------------------------------------------------------
// The sensor-interlock bypass
// ---------------------------------------------------------------------------
// CAN_Dn_PNU_SCHK already exists to relax ICD 14.3.3's Start interlock, and setting it to
// 0 bypasses exactly the four checks this bench cannot satisfy - RTK Fixed, GPS age, SAR
// attitude age and navigation health.  The macro forces that rather than trusting an
// operator to set the parameter, because a bench session that silently kept one check
// enabled would fail at the Start and look like a SAR fault.
//
// IT BYPASSES ONLY SAR-SPECIFIC CHECKS.  AP_GPS and the EKF are not touched, no global
// data is altered, and the vehicle's own arming, failsafe and flight-control behaviour is
// exactly what a production build does.
#define PNU_SAR_BENCH_CHECKS(checks) (0U)

// ---------------------------------------------------------------------------
// The synthetic navigation source, SAR_ICD_PNU.md sections 6 and 9.1
// ---------------------------------------------------------------------------
// Fixed, deterministic and obviously artificial, so that a receiver log can be compared
// against the expected bytes by hand.  The scaling in each comment is the ICD's.
#define PNU_SAR_BENCH_LAT_E7        (350000000L)    // 35.0000000 deg, i32 * 1e7
#define PNU_SAR_BENCH_LNG_E7        (1290000000L)   // 129.0000000 deg, i32 * 1e7
#define PNU_SAR_BENCH_ALT_CM        (10000L)        // 100.00 m AMSL, i32 * 100
#define PNU_SAR_BENCH_SPD_MS        (5.00f)         // horizontal ground speed, u16 * 100
#define PNU_SAR_BENCH_GCRS_DEG      (90.00f)        // ground course, u16 * 100
#define PNU_SAR_BENCH_VZ_MS         (0.00f)         // NED down, POSITIVE DOWNWARD, i16 * 100
#define PNU_SAR_BENCH_GPS_YAW_DEG   (90.00f)        // u16 * 100
#define PNU_SAR_BENCH_HDOP          (0.80f)         // u16 * 100
#define PNU_SAR_BENCH_VDOP          (1.20f)         // u16 * 100
#define PNU_SAR_BENCH_STATUS        (6U)            // SYNTHETIC RTK_FIXED - no GPS is fitted
#define PNU_SAR_BENCH_NSATS         (20U)
#define PNU_SAR_BENCH_ROLL_DEG      (0.00f)         // i16 * 100
#define PNU_SAR_BENCH_PITCH_DEG     (0.00f)         // i16 * 100
#define PNU_SAR_BENCH_YAW_DEG       (90.00f)        // u16 * 100

// THE SAMPLE IS NOT AN AP_GPS INSTANCE, so 0x406 says so: I takes the ICD's "unknown"
// value and GPS_USED stays clear.  Bit 0 is defined as "the selected GPS is the AP_GPS
// primary" (ICD 6.5) and there is no AP_GPS primary on this bench - claiming one would be
// the single most misleading byte in the bundle.  These two are the on-wire marker that
// says the bundle is synthetic; change them only if Lumir's receiver needs it, and say so
// when you do.
#define PNU_SAR_BENCH_INSTANCE      (255U)

// The synthetic GPS time axis.  A fixed week plus the FC's own millisecond clock, so GMS
// advances exactly as Snapshot_TimeUS does and the two are consistent by construction.
// Nothing here is written back into AP_GPS.
#define PNU_SAR_BENCH_GPS_WEEK      (2350U)
#define PNU_SAR_BENCH_TOW_BASE_MS   (259200000UL)   // Wednesday 00:00:00 of that week
#define PNU_SAR_BENCH_WEEK_MS       (604800000UL)

// The synthetic inter-sample interval reported in 0x406 Delta.  The bundle really is
// produced every 100 ms by the vehicle thread's 10 Hz task, so this is a description of
// the synthetic source rather than an invention.
#define PNU_SAR_BENCH_DELTA_MS      (100U)

#else   // !PNU_SAR_BENCH_DEBUG

// THE IDENTITY, so the one call site in start_blocked_reason() compiles to exactly the
// expression it had before this feature existed.  It is the only thing this header
// contributes to a production build.
#define PNU_SAR_BENCH_CHECKS(checks) (checks)

#endif  // PNU_SAR_BENCH_DEBUG
