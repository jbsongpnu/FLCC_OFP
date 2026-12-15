# Drive configuration - C2-A stationary holding PASS, 2026-12-15

The configuration in force for DataFlash log `2026-12-15 16-59-05.bin`, in which all three axes held
the local zero within 0.05 deg for 53.4 s of RUN. Recorded so that the one combination known to hold
this gimbal can be restored. See `ISSUES.md` GIMBAL-001 A18.

- **Hardware**: 3x CubeMars GL60 II, installed in the KAL three-axis gimbal
- **Utility**: CubeMars PC utility V1.6.8.5
- **FC firmware at test**: `PNU_OFP V5.1.31`, githash stamp `3f8a4422`, baseline now committed as
  `4610d97110`
- **Control mode**: `2:Pos` on all three drives

## CONFIRMED - the tuned gain set

Stated by the operator for this configuration. Pitch and Yaw were tuned on 2026-12-15; **Roll was
not touched.**

| Setting | Roll | Pitch | Yaw |
|---|---|---|---|
| CAN ID | 3 | 2 | 1 |
| Speed KP | 0.004 | 0.010 | 0.010 |
| Speed KI | 0.004 | 0.003 | 0.003 |
| Position KP | 53.6 | 8.04 | 8.04 |
| Position KI | 0 | 0 | 0 |
| Damping Factor | 4 | 10 | 10 |

Damping Factor 10 is the maximum the utility offers, per the operator.

### The superseded set, for contrast only - DO NOT RESTORE

Used in `2026-12-15 13-33-37.bin`, where Yaw developed a growing oscillation after about 16 s and the
2 deg movement abort fired.

| Setting | Roll | Pitch | Yaw |
|---|---|---|---|
| Speed KP | 0.004 | 0.008 | 0.006 |
| Speed KI | 0.004 | 0.004 | 0.004 |
| Position KP | 53.6 | 26.8 | 13.4 |
| Damping Factor | 4 | 4 | 4 |

> **This is an empirically successful combination, not a diagnosis.** Four values changed per axis at
> once. **Nothing establishes that the Damping Factor alone fixed the oscillation** - Position KP fell
> 3.3x on Pitch and 1.7x on Yaw, which is at least as plausible a cause. No single-variable test was
> run, and none is currently planned.

## RECORDED 2026-12-14 - not re-confirmed after the tuning session

Read from the utility on 2026-12-14 and reported then as **identical across all three drives except
the CAN ID**. See `ISSUES.md` A13.

> **These values are NOT confirmed for the 2026-12-15 configuration.** The tuning session between the
> two dates is only reported to have changed the four gains above, but the drives were not re-read
> afterwards. **Treat anything in this section as needing verification before it is relied on.**

| Setting | Value, all three | Notes |
|---|---|---|
| ControlMode | `2:Pos` | maps to command id `0x100 + id`; the FC's `CAN_Dn_PNU_MODE = 1` |
| PMAX | 1.2 | rad. Matches `CAN_D1_PNU_PMAX`. Feedback range +/-68.7549 deg, LSB 2.0983 mdeg |
| VMAX | 3.0 | rad/s. **A feedback encoding range, not a speed limit** - A13 |
| TMAX | 10 | N.m. **An encoding range, not a verified torque limiter** - A13, GIMBAL-006 |
| SpeedLimit | 53.46648 | the drive's actual speed limiter, 17.8x `VMAX` |
| Overcurrent | 0.8 | **semantics unexplained** - GIMBAL-006, pending manufacturer clarification |
| CAN Timeout | 0 | believed to disable the motor-side watchdog; **not confirmed by the vendor** |
| Acc / Dec | 2 / -2 | |
| NPP | 14 | |
| GR | 1 | |
| Gear factor | 1 | |
| KT_OUT | 0 | |
| CurrentBW | 1000 | |
| Master ID | 0x00 | matches `CAN_D1_PNU_MSTID = 0` |
| UV / OV / OT | 15 / 32 / 100 | |

## UNCONFIRMED

- **Drive firmware revision** - never read on any of the three, and never compared against the spare
  fourth motor. If the three differ from each other, nothing above is guaranteed to be per-drive.
- **Stored encoder zero / origin offset** - whether the utility exposes it numerically at all is
  unestablished. The C2-A diagnostic overwrote the origin on all three on 2026-12-15.
- **Whether any setting outside the four tuned gains changed on 2026-12-15.**
- **Utility export files** - none collected. Everything here is transcription.

## FC parameters at the same test

Confirmed from the log's `PARM` records. Recorded here only so the drive settings can be read in
context; the FC side is version-controlled and needs no preservation.

```
CAN_D1_PNU_OPTS  2        CAN_D1_PNU_ROLID 3        CAN_D1_PNU_PVEL  5.0
CAN_D1_PNU_TYPE  1        CAN_D1_PNU_PITID 2        CAN_D1_PNU_SLEW  5.0
CAN_D1_PNU_MODE  1        CAN_D1_PNU_YAWID 1        CAN_D1_PNU_MRLL  30
CAN_D1_PNU_MSTID 0                                  CAN_D1_PNU_MPIT  30
CAN_D1_PNU_PMAX  1.2      CAN_D1_PNU_HOME  0        CAN_D1_PNU_MYAW  20
CAN_D1_PNU_VMAX  3.0      CAN_D1_PNU_GCMI  0
CAN_D1_PNU_TMAX  10.0     CAN_D1_PNU_GRUN  1        CAN_P1_BITRATE   1000000
                          CAN_D1_PNU_GZRO  1        CAN_D1_PROTOCOL  15
CAN_D1_PNU_GDLY  12000    CAN_D1_PNU_GPRB  1        MNT1_TYPE        0
                                                    LOG_DISARMED     1
```

## Provenance

| Item | SHA-256 |
|---|---|
| `2026-12-15 16-59-05.bin` | `c32540f1fd841346d9de60df01acf8cd7dbcadcb3858c6a43a689a85a8cf305c` |
| `arducopter.apj` as tested | `da34cac976b3a35636c0ac0ec93c0520378d200324d9f3987dab5b0462757415` |
| `arducopter.bin` as tested | `e83d4e6e2fd36619158d2c4eb1b98c6683f8bdce326b2ea942f19701430a1cb5` |

The comparison log `2026-12-15 13-33-37.bin` is **not held locally**; everything attributed to it is
operator-reported.
