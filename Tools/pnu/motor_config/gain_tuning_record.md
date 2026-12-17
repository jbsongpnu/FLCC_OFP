# CubeMars GL60 II per-axis gain tuning record

**One row per powered trial.** Copy the block below for each run and fill it in at the
bench, not afterwards from memory.

> **WHY THIS IS SEPARATE FROM THE FC PARAMETER RECORD.** The FC logs prove what the FC
> commanded. **They do not prove the drive-side gains** - no gain is transmitted over CAN
> and none is echoed in any log. A trial whose gains were only ever typed into the CubeMars
> utility and never written down is **unrepeatable**, and a tuning campaign made of
> unrepeatable trials cannot converge. The DataFlash log and this record are two halves of
> one result; neither stands alone.

## Trial block

```
Axis                 :            (roll / yaw / pitch)
Trial                :            (axis + number, e.g. YAW-004)
Date / operator      :
Log file             :            (DataFlash .bin name)

FIRMWARE
  Git hash           :            (as stamped in the log, not as intended)
  Profile built      :            (yaw only, TUNING / pitch only, TUNING / ...)
  APJ SHA-256        :
  Archive path       :

FC PARAMETERS
  SLEW  /  PVEL      :      /     (deg/s)
  MVENV              :            (deg)
  GDLY               :
  PMAX / VMAX / TMAX :      /     /
  Other changed      :

DRIVE SETTINGS - the half the FC log cannot prove
  Speed KP / KI      :      /
  Position KP / KI   :      /
  Damping Factor     :
  SpeedLimit         :
  Acc / Dec          :      /     (units UNCONFIRMED)
  Overcurrent        :            (units and semantics UNCONFIRMED)
  CurrentBW          :
  Other changed      :
  Read back after?   :            (yes/no - a value typed is not a value stored)

MOVING AXIS RESPONSE          (tracking error = GIMB.Pos - GIMB.Cmd, nothing else)
  RMS tracking error :            (deg)
  Peak tracking error:            (deg)
  Fitted amplitude   :            (deg, against 10.0 commanded)
  Amplitude ratio    :
  Phase lag          :            (deg) / equivalent lag (ms)
  Cycles completed   :
  Max post-stop dev. :            (deg)
  Settled?           :            (settled / NOT settled / not verified - feedback)
  Settling time      :            (ms to enter and hold the band)

INACTIVE AXES                 (GHLD.MxD is displacement from the hold angle - NOT error)
  Roll  RMS / peak   :      /     (deg)   torque min/max:
  Pitch RMS / peak   :      /     (deg)   torque min/max:
  Yaw   RMS / peak   :      /     (deg)   torque min/max:
  Any frozen feedback with an advancing frame count?   (see A26 - test 09)
  Any monotonic torque ramp on a held axis?

OSCILLATION / WARNINGS / FAULTS
  Oscillation warnings       :
  Staleness warnings         :
  Worst feedback gap per axis:
  FAULT?                     :     (reason, and the state it came from)

TEMPERATURE                   (GTMP, 1 Hz)
  TMos  start / end  :      /     (deg C)
  TRot               :            (0x00 on these drives as of 2026-12-16 - NOT a
                                   validated winding temperature)

OPERATOR REMARKS
  Audible / visible behaviour, structural movement, anything the logs cannot see:
```

## Notes that apply to every trial

- **Change one thing per trial.** Two changes and a better result identify nothing.
- **Read the gains back from the drive after writing them.** A value typed into the utility
  is not a value stored in the drive.
- **`SLEW` and `PVEL` are FC parameters and need no rebuild.** The same profile firmware
  serves every rate; only the axis selection is compiled in.
- **Keep `PVEL` above `SLEW`.** Below it the drive's own limiter becomes the binding
  constraint and the axis lags. That lag is visible as tracking error but does not announce
  its cause, so excluding it in advance is worth more than diagnosing it afterwards.
- **A transient excursion past the bound is not automatically a failure.** Roll test 09 did
  it at 1.0 deg and completed; the 200 ms dwell exists for exactly that. **Do not widen a
  threshold to make a trial pass** - the measured error at that rate IS the result. The
  moving-axis bound was raised to 3.0 deg on 2026-12-17 as an authorised bench tuning
  allowance, **not** as an acceptance criterion: a trial that merely avoids faulting has
  not thereby tracked well, so record RMS and peak error whatever the verdict.
- **Record a fault as a result.** A faulted trial at a known gain set is data; an unrecorded
  one is a gap.

## Rate ladder

`SLEW` / `PVEL`: **2/5**, 5/10, 10/20, 20/30, 30/40. The operator chooses the rate per
trial from the current gains, the previous response and observed mechanical behaviour.
**There is no automatic progression**, by design.

On the offset cosine of 2026-12-17 each rung means:

| `SLEW` | `T` (s) | per axis, 1 cycle | peak rate (deg/s) | peak accel (deg/s2) |
|---:|---:|---:|---:|---:|
| 2 | 22.214 | 22.21 | 1.414 | 0.4 |
| 5 | 8.886 | 8.89 | 3.536 | 2.5 |
| 10 | 4.443 | 4.44 | 7.071 | 10.0 |
| 20 | 2.221 | 2.22 | 14.142 | 40.0 |
| 30 | 1.481 | 1.48 | 21.213 | 90.0 |

**Peak rate is `0.7071*SLEW`, not `SLEW`** - `SLEW` sets the period, and the period is
chosen to hold peak acceleration at `SLEW^2/10`, which is what the old centred sine
produced at the same setting.

For an axis whose equivalent lag is `tau`, expect a peak tracking error of roughly
`tau * 0.7071 * SLEW`. At Yaw's measured `tau` of about 325 ms that is 0.46 deg at
`SLEW 2`, 1.15 at 5 and 2.30 at 10.

**But the tracking bound is not what stops you first.** The **overrun** rule, unchanged at
0.5 deg, fires at the command reversal, where lag error has collapsed to zero and what
remains is the acceleration residual of roughly `tau^2 * alpha`. Setting that below
0.5 deg gives a ceiling of `sqrt(0.5 * 10) / tau` in `SLEW`:

| axis | measured `tau` | overrun ceiling | tracking ceiling at 3.0 deg | **binds first** |
|---|---:|---:|---:|---|
| Roll | 34.4 ms | `SLEW` 65 | `SLEW` 123 | overrun, far above the ladder |
| Yaw at the tuning gains | 325 ms | **`SLEW` 6.9** | `SLEW` 13.1 | **overrun** |

So at those Yaw gains **`SLEW 5` is the top of the ladder, not 10** - and the next rung
needs **less lag**, not a wider bound. `tau^2 * alpha` is a first-order estimate; check it
against the measured error at the turning point of the last good run before trusting it
for a rate you have not yet tried.

## Sequence

1. Roll-only - **COMPLETE**, 2026-12-16, nine runs, section 18 of the readiness document.
2. **Yaw-only** - gain tuning and dynamic response. **NOT STARTED.**
3. **Pitch-only** - gain tuning and dynamic response. **NOT STARTED.**
4. Final gains for all three.
5. All-Axes sequential.
6. Attitude stabilisation development.

Roll's gains are the current baseline and are **not** to be changed while Yaw and Pitch are
tuned. No gain is ever set by firmware.
