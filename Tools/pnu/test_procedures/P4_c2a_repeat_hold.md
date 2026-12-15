# P4 - C2-A repeat and endurance hold, bench procedure

**Purpose.** Establish whether the 2026-12-15 C2-A stationary-hold result **reproduces across power
cycles** and **holds for longer than the 53.41 s of RUN it achieved**. Nothing here tunes anything.

**Status. EXECUTED 2026-12-15. PASSED.** Seven runs, 2250.17 s of RUN in total: six repeats plus
one continuous 1812.16 s hold. **Results are recorded in `ISSUES.md` A20, which is the record of what
happened; this file remains the record of what was asked for.** Deviations between the two are listed
in A20.11 - six repetitions rather than five, test 3 at 58.66 s rather than 70 s, P4.2 and P4.3
consolidated into one run, and **drive temperature not captured** despite section 8 requiring it.

> **Evidence provenance:** hardware logs externally analyzed by ChatGPT; extracted results provided
> by the operator. Original BIN files were not supplied to Claude for this review.

**Prerequisite reading:** `ISSUES.md` A18 (hardware history), A19 (SITL matrix), A20 (P4 results),
`GIMBAL-010`.

> **Re-running this procedure is not currently indicated.** A20.10 lists what P4 left open, and
> **none of it is addressable by further stationary holding** - the gaps are thermal capture,
> mechanical reference, torque bound, Yaw timing and shutdown, not more hold time. The one thing a
> repeat would add is drive temperature, and that should be attached to a run that has another
> purpose rather than motivating one of its own.

> **This procedure has no clean stop.** `GIMBAL-010`: there is no operator-accessible normal DISABLE
> from a healthy RUN. A successful run is ended by **removing motor power**, with the payload
> mechanically supported first. **Do not end a successful run by provoking a FAULT.** A FAULT is a
> failure report; using it as an off switch corrupts the record this test exists to produce, and
> removes holding torque just the same.

---

## 1. Firmware and build identification

| | |
|---|---|
| Source commit | `4610d97110` - the preserved hardware-tested baseline |
| Version string | `PNU_OFP V5.1.31` (unchanged) |
| Build target | `CubeOrangePlus` |
| Reference artifacts | `~/Code_Project/KAL/TestArtifacts/PNUGimbal/2026-12-15_C2A_Hold_PASS/` |

**Record before flashing:** the SHA-256 of the `.apj` actually uploaded, the uploader's own success
message, and the `githash` the firmware reports at boot.

> **The 2026-12-15 flashed binary was never independently verified** - see that directory's README.
> P4 is the opportunity to close that gap. **Capture the upload record this time.** Do not carry the
> old hashes forward as if they described what was flashed.

## 2. Motor configuration - verify, do not change

**No gain tuning is requested.** Confirm each drive still holds the set the passing run used:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| Speed KP | 0.004 | 0.010 | 0.010 |
| Speed KI | 0.004 | 0.003 | 0.003 |
| Position KP | 53.6 | 8.04 | 8.04 |
| **Position KI** | **0** | **0** | **0** |
| Damping Factor | 4 | 10 | 10 |

Read all five back per axis and **record the readings**, including any that differ. A difference is a
finding, not something to correct silently. `Tools/pnu/motor_config/` holds the reference, and warns
that the 2026-12-14 drive settings outside these five were **not re-read after tuning** - so treat
anything else the utility shows as newly observed.

**Do not write to any drive. Do not involve the spare fourth motor in any part of this procedure.**

## 3. FC parameters

From the passing run's own `PARM` records:

```
CAN_D1_PROTOCOL  15     CAN_D1_PNU_TYPE  1      CAN_D1_PNU_MODE  1     (Pos-Vel)
CAN_D1_PNU_GRUN  1      CAN_D1_PNU_GZRO  1      CAN_D1_PNU_GPRB  1
CAN_D1_PNU_GDLY  12000  CAN_D1_PNU_GCMI  0      CAN_D1_PNU_HOME  0
CAN_D1_PNU_PVEL  5      CAN_D1_PNU_SLEW  5      CAN_D1_PNU_MARG  5
CAN_D1_PNU_PMAX  1.2    CAN_D1_PNU_VMAX  3      CAN_D1_PNU_TMAX  10
CAN_D1_PNU_MRLL  30     CAN_D1_PNU_MPIT  30     CAN_D1_PNU_MYAW  20
CAN_D1_PNU_ROLID 3      CAN_D1_PNU_PITID 2      CAN_D1_PNU_YAWID 1
CAN_D1_PNU_MSTID 0      CAN_D1_PNU_OPTS  2      CAN_D1_PNU_MAINT 0
MNT1_TYPE        15     LOG_DISARMED     1
```

Keep `PVEL >= SLEW`. At 5 and 5 the drive limit is not the binding one; lowering `PVEL` below `SLEW`
makes the motor the limit and it lags without saying so.

> **`GZRO = 1` re-zeroes all three drives on every boot.** That is intended here, since each
> repetition must start from a fresh zero. **Clear it to 0 at the end** - section 11.

## 4. Mechanical and safety prerequisites

**Mandatory, every repetition:**

1. **Mechanical support under the payload**, able to hold it with **no motor torque at all**. Torque
   vanishes at every disable, every fault, and every power removal.
2. **An independent motor power disconnect**, reachable without leaning over the gimbal, and
   **verified to work before the first energisation**.
3. Nobody within the swept volume while the drives are live.
4. The FC powered separately from the motors, so the log survives a motor-power cut.
5. Eye protection if the payload or fixturing can shed anything.

**Before each repetition:** confirm the support is in place and the disconnect is verified. **Do not
skip this on later repetitions because earlier ones were uneventful.**

## 5. Expected initialisation

`GDLY = 12000`, so nothing happens on the bus for the first 12 s. Expect, in order:

```
STANDBY -> INIT (startup delay elapsed)
C2 startup probe, 5 answers over 500 ms per axis
C2 <axis>: CLEAR+ENABLE requested (id N)
C2 <axis> detected st 0x1 pos ... deg, verifying
C2 <axis> VERIFIED NN answers in ~500 ms, worst gap NN ms
C2 all axes verified in NNN ms
PNU_HOME=0, zero not found - limits are relative
position UNCALIBRATED, stops not protected
INIT -> ALIGN (all axes enabled, homing skipped)
C2 GZRO set - ZEROING ALL 3 DRIVES NOW
C2 zero <axis> req at ... deg
C2 zero <axis> sent, base fNNN
C2 zero <axis> post ... deg fNNN+1
C2 zero <axis> confirmed ... deg
C2 all 3 axes zero-confirmed
ALIGN -> HOLD (zero-confirmed, holding 0.0 deg)
C2 speed limit opening to 5.0 deg/s, target 0.0 deg
```

**Check two things specifically.** The `post` frame counter must be **strictly greater** than the
`base` - equal means confirmation read a pre-zero frame. And `speed limit opening` must come **after**
`all 3 axes zero-confirmed`; SITL showed 596 us, but statustext ordering at that resolution is
relay-stamped and not reliable, so treat gross inversion as the signal, not microseconds.

**`position UNCALIBRATED` is expected** with `HOME = 0` and is not a fault.

## 6. Expected HOLD and RUN behaviour

- HOLD for 1000 ms, then `HOLD -> RUN (initial hold complete)`.
- `GIMB.Cmd` **exactly 0.0** on every sample, every axis, for the whole run.
- Status `0x1` throughout. Any other code faults the session (`GIMBAL-009`).
- Mount commands refused all session: `C2 bench mode, <axis> target refused (N)`.
- A per-axis report every 5 s with gap, age, unanswered and txfail counts.

**Abort immediately if** any axis exceeds **2.0 deg** from zero (the firmware does this itself), if
status leaves `0x1`, if torque climbs steadily while the axis is stationary, or if anything is heard
or felt that was not present on 2026-12-15.

## 7. Duration and repetitions

> **Every duration below is RUN duration, measured from the `HOLD -> RUN` transition**, not from
> power-on and not from the start of the log. The two differ by the pre-RUN overhead in the table
> that follows, and conflating them is how a repeat test ends up re-measuring what is already known.

| Phase | **RUN duration** | Approx. log span | Repetitions | Purpose |
|---|---|---|---|---|
| **P4.1 reproducibility** | **70 s** | ~84 s | **5**, each a full power cycle | does the result repeat, and does it beat 53.41 s? |
| **P4.2 endurance** | **10 min** | ~10 min 14 s | 1 | does it hold far past 53.41 s? |
| **P4.3 extended** | **30 min** | ~30 min 14 s | 1, **only if P4.1 and P4.2 are clean, and subject to thermal and continuous-operation limits** | thermal and slow drift |

**Pre-RUN overhead, measured on the 2026-12-15 run at `GDLY = 12000`:**

| Log time | Event |
|---|---|
| `12.426 s` | `STANDBY -> INIT` - the `GDLY` startup delay elapses |
| `13.044 s` | `INIT -> ALIGN` - probe and verify complete |
| `13.184 s` | all three axes zero-confirmed; `ALIGN -> HOLD`; speed limit opens |
| `14.194 s` | **`HOLD -> RUN`** - the 1000 ms initial hold completes |

**Overhead is about 14.2 s**, of which 12 s is `GDLY` alone. Add it to each RUN duration above to get
the wall-clock the bench must stay energised. **Start the holding clock at `HOLD -> RUN`**, and
record that timestamp explicitly for every repetition.

> **P4.1 at 70 s of RUN is deliberately longer than the 53.41 s already achieved.** Run as 70 s of
> *log* time it would yield only about 56 s of RUN and would establish almost nothing new.

**Full power cycle between repetitions** - both FC and motors - so each run re-zeroes from cold.
**Stop the campaign on the first failure** and preserve the log; do not retry to get a clean set.

**Watch temperature in P4.2 and P4.3.** The 2026-12-15 run held for 53.41 s of RUN and says nothing about thermal
behaviour. Rising drive temperature with a stationary payload is a finding.

## 8. Required data

Per run, preserve the `.bin` and record its SHA-256.

| Source | What to extract |
|---|---|
| **`GIMB`** | per axis: `Cmd` (must be 0.0), `Pos`, `Vel`, `Trq`, `Stat`, `Age` |
| **`GCMI`** | the C1/verify figures: answers, worst gap |
| **`GHLD`** | per window, per axis: `Mov`, `MxD`, `Ph` |
| **CAN stats** | tx/rx counts and rates per axis, `late`, `unans`, `txfail`, worst `gap` |

**Also record**, since they are what 2026-12-15 could not:
- drive temperature at start, mid and end of P4.2/P4.3;
- the upload record from section 1;
- the gain read-back from section 2.

## 9. Oscillation and displacement analysis

For each axis compute: peak absolute error, RMS error, mean (static offset, mostly CoG), peak
torque, and the torque trend over the run. Then look for oscillation in the position and torque
series - the 2026-12-14 failure's signature was **torque climbing while position did not move**, so
plot torque against time, not only position.

**Compare across the 5 repetitions**, not just within one. Reproducibility is the question: a run
that is clean but unlike the other four is a finding.

> **Quantisation floor.** Position LSB is **0.0020983 deg** at `PMAX 1.2`, torque LSB **0.0048840
> N.m** at `TMAX 10`. Values below those are encoding, not measurement.

## 10. Gap, Age and what they are not

Record per axis: **feedback inter-arrival gap** (wire), **FC-side age** at use, worst case of each,
and the counts of late and unanswered frames.

> **These are three different quantities and must not be merged.** Inter-arrival gap is a bus
> property. FC-side age is how stale the datum was when used. Neither is wire latency, and **neither
> is end-to-end SAR attitude-source freshness.** On 2026-12-15 Yaw ran at 89.30 Hz against Roll's
> 99.04, with worst gap 100.001 ms and worst age 90 ms, and **73 of its 101 worst answers fell in the
> initial HOLD window** - a startup effect. Check whether that pattern repeats; it is unexplained.

## 11. Termination and restoration

**For a successful run - the only clean path available:**

1. Confirm the mechanical support is bearing the payload.
2. Stand clear.
3. **Remove motor power at the independent disconnect**, with the FC still in RUN.
4. Let the FC run a few seconds so the log closes cleanly, then power it down.
5. Download the `.bin` **before** the next repetition.

**Do not** attempt a software shutdown, and **do not** provoke a FAULT to stop. `GIMBAL-010` records
why: an emergency disable accepts gravity-driven movement because the alternative is worse; a
deliberate one at the end of a good run has no such excuse, and it would also write a FAULT into the
record of a successful test.

**For an aborted run:** the firmware has already disabled the drives and the payload is already on its
support. Remove motor power anyway before approaching, then download the log.

**After the campaign:**

- **Set `CAN_D1_PNU_GZRO = 0`.** Left at 1 it re-zeroes all three drives on every subsequent boot.
- Set `CAN_D1_PNU_GRUN = 0` to leave the bench mode.
- Confirm both read back as 0 after a reboot.
- Leave motor gains **as they are**.

## 12. What would count as success

**P4 has no formal acceptance threshold, and this procedure does not create one.**

The 2026-12-15 worst error of **0.049314 deg** (Pitch, 2722 samples/axis) is **an observed
measurement from a single short run on a supported bench**. Its measurement window was **about
54.42 s of HOLD and RUN combined** - 2722 samples at 50 Hz, counted from `ALIGN -> HOLD` at 13.184 s
to the last sample at 67.604 s - **of which 53.41 s was RUN**. It is **not** derived from the
67.604 s log span, which includes 14.194 s before the axes were ever commanded to hold.
It is **not** an acceptance requirement,
**not** a verified SAR pointing accuracy, and **not** a specification to test against. Quoting it as
a pass criterion would convert one observation into a requirement nothing has justified.

What P4 can establish:

1. **Reproducibility** - 5 power cycles behave alike.
2. **Endurance** - the hold survives well past 53.41 s of RUN without drift, oscillation or thermal
   trouble.
3. **Zero-setting reliability** - confirmation succeeds on the first attempt every time.
4. **A verified flashed binary** - closing the P1 gap.

Anything beyond that, including a pointing-accuracy figure, needs a defined measurement method and an
external reference, neither of which this bench has.
