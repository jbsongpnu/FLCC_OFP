# C2-B first powered bench movement - readiness checklist

**2026-12-16, revised twice.** The `VMAX` analysis in the first draft was **wrong and is
withdrawn** - see section 3. Roll's missing start message is **fixed**. **The drive readback is
done** - section 12 - and with it the `SpeedLimit` claim in an earlier draft is withdrawn too.
Section 13 reviews the newly confirmed fault codes and temperature bytes against the source.

**NOT AN AUTHORISATION.** Everything below is what the test would need. The
hardware output gate is closed, `GIMBAL-006` is open, and the decisions in section 9 have
not been made. Nothing here says the test may run.

Firmware `PNU_OFP V5.1.31`, branch `A1_KAL_HD_FC_Based4.7.1`, head `ac533b7699`.


**The candidate configuration has been run end to end in SITL.** Run `H02`: `GMOV 1`,
`MVENV 12`, `SLEW 2`, `PVEL 5`. All three axes completed two cycles and settled at zero,
**194.59 s against 194.50 predicted**; commanded extrema exactly -10.00 / +10.00, measured
-10.00 / +9.98, three sign crossings per axis, error RMS 0.151-0.155 deg and peak
0.244-0.303 deg against the simulated plant. **No fault, no wrong-way, no oscillation, no
envelope violation.** That is a simulated drive and says nothing about this hardware.

---

## 1. The profile

> **REVISED 2026-12-17.** The centred sine is replaced by an offset cosine, and the
> moving-axis tracking bound by a separate 3.0 deg. See section 19; the figures in this
> section are the revised ones.

| | |
|---|---|
| Waveform | `theta(t) = DIR * 5.0 * (1 - cos(2*pi*t/T))`, travelling `0 -> +/-10 -> 0` |
| Travel | **+/-10 deg** peak, one side of zero only, fixed in `AP_PNUGimbal_BenchMove.h` |
| Cycles | **2** per axis (**1** in a single-axis build) |
| Order | **Roll -> Yaw -> Pitch**, one axis at a time, the other two held at zero |
| `SLEW` | **2 deg/s** -> `T = 2*pi*sqrt(10*5)/SLEW` = **22.2144 s**, per axis **44.43 s** |
| `PVEL` | **5 deg/s** candidate - see section 3, it is not free of constraints |
| Inter-axis | **2000 ms** stationary settle, fixed, not a parameter |
| Sequence | 3 x (44.43 + 2.00) = **139.29 s** of C2-B, plus **~16.1 s** pre-RUN at `GDLY 14000` |
| End state | all three axes stationary at the session-local zero, `C2B_READY`, no restart |

Peak commanded rate is **`0.70710678 * SLEW`** = 1.414 deg/s at `SLEW 2`. Peak commanded
acceleration is `SLEW^2/10` = **0.4 deg/s2**, which is **identical to the old waveform's**
at the same `SLEW` - that is what fixes the period.

**The waveform is stationary at both ends.** The old centred sine was at its fastest
wherever it was at zero, so it started at full commanded rate and ended with a step from
`SLEW` to nothing. This one starts and finishes with the axis already at rest, so the
handover to the stationary zero command is continuous in position **and** in rate.

---

## 2. Firmware build

```
./waf configure --board CubeOrangePlus --define PNU_GIMBAL_BENCH_MOVE=1
./waf copter
```

**This build still cannot move a motor.** `PNU_GIMBAL_BENCH_OUTPUT` is derived as
`PNU_GIMBAL_BENCH_MOVE && (CONFIG_HAL_BOARD == HAL_BOARD_SITL)`; on CubeOrangePlus it is 0,
`c2b_movement_permitted()` folds to a compile-time false, and every commanded angle stays at
the session zero. Verified: the authorisation string is **absent from the binary**.

> **A separate, reviewed change to that derivation is the one remaining software step.** It is
> not made, and it is not a build flag. Until it is made this build is a dry run: the profile
> sequences, reports and supervises, and the wire carries zero.

Flash with the macro on: **1 758 868 used, 207 208 free**. Production: **1 757 520 / 208 552**,
byte-identical to the build before the Roll-start fix, which lives inside the macro.

---

## 3. FC parameters

Carried unchanged from the P4 configuration except the four marked **TEST**.

| Parameter | Value | Note |
|---|---|---|
| `CAN_P1_DRIVER` | 1 | |
| `CAN_P1_BITRATE` | 1000000 | |
| `CAN_D1_PROTOCOL` | 15 | |
| `CAN_D1_PNU_OPTS` | 2 | gimbal only, no PMU |
| `CAN_D1_PNU_TYPE` | 1 | CubeMars |
| `CAN_D1_PNU_MODE` | 1 | Pos-Vel: position and speed limit are **float32**, see below |
| `CAN_D1_PNU_MSTID` | 0 | |
| `CAN_D1_PNU_ROLLID` / `PITID` / `YAWID` | 3 / 2 / 1 | as P4 |
| `CAN_D1_PNU_PMAX` | **1.2** | position encoding range, **+/-68.75 deg**; quantum **0.0021 deg** |
| `CAN_D1_PNU_VMAX` | **3.0** | as P4. Sets **feedback** velocity resolution only - **not** the commanded speed limit |
| `CAN_D1_PNU_TMAX` | 10.0 | encoding range, **not** a torque limit |
| `CAN_D1_PNU_KDMAX` | 5.0 | default |
| `CAN_D1_PNU_HOME` | 0 | |
| `CAN_D1_PNU_GCMI` | 0 | |
| `CAN_D1_PNU_GRUN` | 1 | |
| `CAN_D1_PNU_GZRO` | 1 | establishes the session-local zero |
| `CAN_D1_PNU_GDLY` | **14000** | **~16.1 s to RUN** - raised from the P4 value of 12000 |
| `CAN_D1_PNU_GPRB` | 1 | |
| `CAN_D1_PNU_MRLL` / `MPIT` / `MYAW` | 30 / 30 / 20 | mechanical limits - **they only warn** |
| `CAN_D1_PNU_SLEW` | **2.0** | **TEST** - confirmed set, was 5 in P4 |
| `CAN_D1_PNU_PVEL` | **5.0** | **TEST** |
| `CAN_D1_PNU_GMOV` | **1** | **TEST** - authorises C2-B entry, does not start movement by itself |
| `CAN_D1_PNU_MVENV` | **12.0** | **TEST** - see below |
| `MNT1_TYPE` | 0 | mount targets stay refused |
| `LOG_DISARMED` | 1 | |

### `VMAX` does NOT affect the commanded speed limit - a correction

**An earlier draft of this document claimed it did. That was wrong and is withdrawn.**

In Pos-Vel mode the command carries **two little-endian float32 values** - position in
radians, then the speed limit in rad/s - with no quantisation and no reference to `VMAX`:

```cpp
void AP_PNUGimbal_CubeMars::encode_pos_vel(float position_rad, float speed_limit_rads,
                                           uint8_t data[8])
{
    put_float_le(&data[0], position_rad);
    put_float_le(&data[4], speed_limit_rads);
}
```

`send_motion()` reaches that function only in `Mode::POS_VEL`, and passes
`_posvel_speed_rads`, which is `radians(PVEL)`. The **12-bit** `encode_unsigned(...,
limits.v_max, 12)` that the earlier draft quoted lives in `encode_mit()` - the MIT path,
which `PNU_MODE = 1` never takes.

**Verified on the wire.** Captured `v_des` values are exact float32 round-trips of
`radians(PVEL)`:

| Run | `PVEL` | `v_des` on the bus | float32 of `radians(PVEL)` |
|---|---|---|---|
| `G01` | 5 | `0.087266460` | `0.087266460` |
| `H02` | **5** | `0.087266460` | `0.087266460` |
| `F02` | 10 | `0.174532920` | `0.174532920` |
| `F05` | 15 | `0.261799395` | `0.261799395` |

Round-trip error at `PVEL` = 2 and 5 deg/s is **~3e-6 %**. The fake's decoder reads the same
`<ff`. **`PVEL = 2` and `PVEL = 5` are both encoded correctly and independently of `VMAX`.**

### What `VMAX` does affect: reading `GIMB.Vel`

`decode_feedback()` **does** use the 12-bit path against `VMAX`, so `VMAX` sets the resolution
of **reported** velocity. At `VMAX = 3.0`:

- range **+/-171.9 deg/s**, quantum **6/4095 rad/s = 0.0839 deg/s**.

> This bears on the unexplained P4 reading. **11.879 deg/s is feedback code 2189** - about
> **141 quanta** from the zero code, not one or two. **Velocity-field quantisation therefore
> does not explain it**, which strengthens rather than settles the question. It stays an open
> vendor item and no mechanism is claimed.

**Keep `VMAX = 3.0`, matching the P4 hardware configuration.** It must also match the range
configured in each drive, or reported velocity is decoded against the wrong span - a drive
configuration fact the FC cannot check.

### `MVENV`

The profile is refused unless `|MVENV| >= 10.0`. **12.0 is recommended**: 10.0 passes but
leaves the commanded peak exactly on the envelope edge. The measured-side bound is
`MVENV + 0.5 deg`. `MVENV` is **provisional software supervision of a relative angle and is
not mechanical-stop protection** - `GIMBAL-007` is open.

### `PVEL` against `SLEW`

`PVEL` must stay **above** `SLEW`, or the motor becomes the binding limit and lags the command.
At `SLEW = 2` the candidate `PVEL = 5` gives 2.5x headroom. **Neither is a verified physical
shaft-speed bound.**

> **The FC is not blind to this, and an earlier draft said it was.** What the FC cannot observe
> is **the cause** - nothing in the feedback says whether the drive's internal velocity limiter
> is active. What it **can** observe is **the consequence**: a speed-limited axis falls behind
> its commanded angle, and that shows up directly in **`GIMB.Pos - GIMB.Cmd`**, the same
> tracking error section 8 faults on.
>
> So the failure is **visible but not self-identifying.** A sustained lag could be `PVEL` below
> `SLEW`, gains too soft for a moving command, or a genuine mechanical obstruction, and the
> tracking error alone does not separate them. **Checking `PVEL` against `SLEW` before the run
> is what removes one of those explanations in advance** - which is worth more than diagnosing
> it afterwards from a lag that has already faulted the session.

---

## 4. Motor gains - unchanged from P4

| | Roll | Pitch | Yaw |
|---|---|---|---|
| CAN id | 3 | 2 | 1 |
| Speed KP | 0.004 | 0.010 | 0.010 |
| Speed KI | 0.004 | 0.003 | 0.003 |
| Position KP | **53.6** | **8.04** | **8.04** |
| Position KI | 0 | 0 | 0 |
| Damping | 4 | 10 | 10 |

> **Roll is 6.7x stiffer in position than Pitch and Yaw.** These gains were tuned for
> stationary holding and have never followed a moving command. Nothing in P4 or in SITL
> predicts how much the softer axes will lag at 2 deg/s - the simulated plant is one
> proportional velocity loop and is not this drive.

---

## 5. Expected GCS message order

Source-derived, with the planned values substituted. **Observed end to end in SITL run `H02`,
which used the exact candidate configuration** - `GMOV 1`, `MVENV 12`, `SLEW 2`, `PVEL 5` -
differing from the bench only in `GDLY` (3000 rather than 12000) and in running against the
simulated drive.

```
  0.0   PNU_CAN: CAN_D1 Gimbal ready, no PMU
  0.0   roll / pitch / yaw enabled (0x1)
  14.4   STANDBY -> INIT (startup delay elapsed)
  14.4   C2 startup probe, 5 answers over 500 ms per axis
  14.4   C2 holds the measured angle 1000 ms, no mount targets
  14.4   C2 <axis>: CLEAR+ENABLE requested          x3
  14.4   C2 <axis> detected st 0x1 pos ... verifying x3
  15.0   C2 <axis> VERIFIED nn answers in nnn ms     x3
  15.0   C2 all axes verified in nnn ms
  15.0   PNU_HOME=0, zero not found - limits are relative      (WARN)
  15.0   position UNCALIBRATED, stops not protected            (WARN)
  15.0   INIT -> ALIGN (all axes enabled, homing skipped)
  15.0   C2 GZRO set - ZEROING ALL 3 DRIVES NOW                (WARN)
  15.0   C2 set GZRO 0 or every boot re-zeroes                 (WARN)
  15.0   C2 tol 0.5 deg, window 1000 ms
  15.0   C2 zero <axis> req / sent / post / confirmed          x3 each
  15.1   C2 all 3 axes zero-confirmed
  15.1   C2B session reference set, envelope 12.0 deg
  15.1   C2B BENCH BUILD - nonzero commands are authorised     (WARN)
  15.1   ALIGN -> HOLD (zero-confirmed, holding 0.0 deg)
  15.1   C2 speed limit opening to 5.0 deg/s, target 0.0 deg
  15.1   C2 hold 1000 ms at r0.0 p0.0 y0.0 deg, PVEL 5.0 deg/s
  16.2   C2 hold <axis> tx/rx, gap, age, final, max            x3
  16.2   HOLD -> RUN (initial hold complete)
  16.2   RUN -> C2B_READY (C2B reference valid)
  16.2   C2B bench cos 0..+10 deg x2, SLEW 2.0, T 22.21 s
  16.2   C2B bench PVEL 5, MVENV 12, order roll-yaw-pitch
  16.2   C2B bench roll start
  16.2   C2B_READY -> C2B_MOVING (C2B trajectory start)
  60.6   C2B_MOVING -> C2B_READY (C2B trajectory complete)
  62.6   C2B bench roll profile complete, settled at zero
  62.6   C2B bench yaw start               <- ONLY IF ROLL SETTLED, see 13.5
  62.6   C2B_READY -> C2B_MOVING (C2B trajectory start)
 107.1   C2B_MOVING -> C2B_READY (C2B trajectory complete)
 109.1   C2B bench yaw profile complete, ... at zero
 145.9   C2B bench pitch start
 145.9   C2B_READY -> C2B_MOVING (C2B trajectory start)
 208.7   C2B_MOVING -> C2B_READY (C2B trajectory complete)
 210.7   C2B bench pitch profile complete, ... at zero
 210.7   C2B bench sequence complete, all axes holding zero
```

Throughout, `C2 run 5005 ms, worst <axis> gap nn ms, unans n, txfail n` every 5 s.

### Roll's start line - FIXED

`start()` already sets the phase to `MOVING`, so the first `bench_tick()` compared against
the profile's own pre-update phase, saw no transition, and returned before the reporting
switch. **Roll ran correctly and never announced itself**; Yaw and Pitch did, because their
starts happen inside `update()`.

The comparison now runs against `_bench_said` - what the operator was last actually told -
with a matching `_bench_said_slot`. That member already existed and was written but never
read. **Each axis now announces its start exactly once, the first included.** Verified in
SITL runs `H05` and `H02`: three `C2B bench <axis> start` lines, one per axis, in order.

No trajectory timing, control logic or gain changed, and the change is inside
`#if PNU_GIMBAL_BENCH_MOVE` - **the production binary is byte-identical**, 1 757 520 used
before and after.

### Warnings that are expected and are not faults

`C2B <axis> feedback nn ms old, n ticks unsupervised` fires when a sample exceeds the
provisional 50 ms freshness bound. It appeared 3-6 times per SITL run from host jitter. **On
hardware, Yaw is the axis to watch** - P4 measured a worst Yaw gap of 110 ms and 180 of 362
windows above 40 ms. This warns, it does not fault, and it reports **coverage not obtained**,
not a hazard.

---

## 6. What GIMB and GHLD mean during `C2B_MOVING`

Both keep logging through the C2-B states. `rate_sample()` and `rate_report()` are in the
shared branch, so the 5 s windows continue and `Ph` stays **1**, the RUN phase. **`GHLD` does
not distinguish moving from stationary** - correlate with `GIMB.St`: **9 = `C2B_READY`,
10 = `C2B_MOVING`**.

### `GHLD.Mov` and `GHLD.MxD` are NOT tracking error

Both are computed as `fb.position_rad - _hold_rad[axis]`, and `_hold_rad` is the **C2-A hold
angle**, frozen at HOLD entry - approximately the session zero after a successful `GZRO`.
It is never updated by C2-B.

- **`Mov`** = instantaneous displacement from that hold angle, at the moment the row is written.
- **`MxD`** = the largest such displacement anywhere in the window, signed.

**During its own sweep an axis therefore reads `MxD` ~ +/-10 deg - the commanded amplitude.**
Measured in SITL run `F05`: `MxD` reached exactly **-10.000 deg** on each of the three axes, in
its own turn, while the two inactive axes stayed at **-0.011 deg**.

> **Reading `MxD` as a tracking error during a sweep would be wrong by the full amplitude.**
> Tracking error is `GIMB.Pos - GIMB.Cmd` and nothing else.

> **`MxD` remains exactly the right detector for the two axes that are NOT moving.** In a
> one-axis-at-a-time test, their `MxD` is still unintended displacement from the hold angle,
> and that is the reading to watch.

### Fields available

`GIMB` at **50 Hz** per axis: `TimeUS,I,Pos,Cmd,Vel,Trq,Stat,Age,TxA,FCnt,New,Val,St,HPh,HAx`.
`GHLD` per 5 s window per axis: `TimeUS,I,Ph,TX,RX,El,Gap,Age,Late,Uns,Mov,MxD,TxF`.
`Gap` is microseconds, `Age` milliseconds; they are different quantities.

Commands go out at **100 Hz**; `GIMB` logs at 50 Hz, so **the log sees every second command**.
That is adequate for a 0.0318 Hz sinusoid but is not a full-rate record.

### Analysis, all from existing fields

Tracking error `Pos - Cmd` per sample; its RMS and peak within each axis's own window; measured
amplitude from `max(Pos) - min(Pos)`; phase lag by cross-correlating `Pos` against `Cmd` - **at
`SLEW = 2` a full period is 31.4 s, so lag is well resolved at 50 Hz**; `Vel` and `Trq` as
reported by the drive, neither independently verified; `Gap` and `Age` from `GHLD`; oscillation
from sign reversals of `Pos - Cmd` outside a 0.05 deg deadband.

---

## 7. Rate progression - each step gated on the previous hardware result

Only **`SLEW = 2`** is a candidate for a first run. The rest are in the plan so the sequence
is known, **not so they can be worked through on the day.**

| Step | `SLEW` | `PVEL` | `T` | per axis | 3-axis sequence | Gate before running it |
|---|---|---|---|---|---|---|
| 1 | **2** | 5 | 22.214 s | 44.43 s | **139.3 s** | section 9 resolved; Roll-only first, section 11 |
| 2 | 5 | 10 | 8.886 s | 17.77 s | 59.3 s | step 1 complete on all three axes, peak tracking error **and its margin to 3.0 deg** measured and accepted |
| 3 | 10 | 20 | 4.443 s | 8.89 s | 32.7 s | step 2 as above, **and** the measured error has been shown to scale no worse than linearly with rate |
| 4 | 20 | 30 | 2.221 s | 4.44 s | 19.3 s | step 3 as above; **thermal behaviour observed**, which nothing has yet measured |
| 5 | 30 | 40 | 1.481 s | 2.96 s | 14.9 s | step 4 as above |

Peak commanded rate at each step is `0.7071*SLEW`, not `SLEW`; peak commanded acceleration
is `SLEW^2/10`, unchanged from the waveform these gates were originally written against.

**`PVEL` must stay above `SLEW`.** Below it the motor becomes the binding limit and lags the
command. **The lag is observable** as `GIMB.Pos - GIMB.Cmd`; what is not observable is that
`PVEL` rather than the gains or an obstruction caused it. Each step's `PVEL` above is set with
headroom so that this explanation is excluded in advance - see section 3.

> **In SITL the simulated plant failed steps 3, 4 and 5** on the 1.0 deg tracking rule, at
> -1.03, -1.78 and -2.48 deg. That is one proportional velocity loop meeting a provisional
> threshold, and it predicts nothing about this drive - but it does say the threshold and the
> rate interact, and that is the quantity each step above is gated on.

**A step that faults is a result, not a failure to be retried at a looser threshold.** If a
rate cannot be held within the tracking bound, the finding is the measured error at that rate.
Widening the bound to pass is forbidden.

---

## 8. What will fault, and on what evidence

All provisional. **None is a hardware acceptance criterion and P4 cannot supply one - it was
stationary, so no tracking lag was ever exercised.**

| Rule | Threshold | Response |
|---|---|---|
| Tracking error, **axis executing a trajectory, powered build** | **3.0 deg sustained 200 ms** (was 1.0; see section 19) | **FAULT** |
| Tracking error, **every other case** - held axis, non-driven axis, settle window, **and every axis of a dry run** | **1.0 deg sustained 200 ms** - unchanged | **FAULT** |
| Stationary displacement, C2-B | 0.5 deg from the approved target, no dwell | **FAULT** |
| Wrong-way | 0.25 deg against a moving command, with error increasing | **FAULT** |
| Overrun | 0.5 deg past the requested angle | **FAULT** |
| Measured envelope | `MVENV + 0.5 deg` | **FAULT** |
| Feedback staleness | 50 ms | warning |
| Oscillation | 4 reversals in 2 s outside 0.05 deg | warning |
| Effort / stall | - | **not connected to anything** |

> **The tracking rule is the one that decides whether this test completes.** Pitch and Yaw
> carry a position KP of 8.04 and have never tracked a moving command at their original gains.
> If either lags more than the moving-axis bound for 200 ms, the session faults - and a C2-B
> fault **disables all three drives**. The bound was raised to 3.0 deg on 2026-12-17 because
> at Yaw's measured 325 ms lag the 1.0 deg bound was aborting the trial that was meant to
> measure the lag; **3.0 deg is an authorised bench tuning bound and not a tracking acceptance
> criterion.** A run that merely avoids faulting has not thereby tracked well - read the
> measured RMS and peak error, which section 19 requires to be reported separately.

---

## 9. The five unresolved requirements

### 9.1 Independently verifiable torque / stall protection - `GIMBAL-006`, OPEN

There is none. `TMAX` is a feedback **encoding range**; `PVEL` is a speed-limit field, neither
verified as a physical bound; overcurrent semantics are unknown and the vendor inquiry is
deferred unanswered. The effort/stall helper is **detection, not limitation**, is not wired to
the fault path, and cannot by itself distinguish a stall from the sustained torque a
gravity-offset Roll or Pitch needs just to hold still - the discriminator is the command, which
is why it only becomes meaningful once an axis is moving.

**Operator risk acceptance does not close this.** What would: a drive-side continuous current
or torque limit confirmed by configuration readback and demonstrated, **or** an independently
validated FC-side strategy. Neither exists.

### 9.2 FAULT versus warning - UNRESOLVED

Faulting on an unvalidated threshold was defensible while movement was impossible. It is not
obviously right once a drive can move.

**What a moving-supervision FAULT actually does.** It is not a stop. `report_axis_fault()`
takes the state to FAULT, and FAULT **disables all three drives** - not the offending axis, all
of them. The axes then hold nothing. On this gimbal:

- **Roll and Pitch are gravity-loaded** and only approximately counterweighted. Unpowered, they
  move under whatever imbalance remains, from wherever the trajectory had put them - **which
  during a sweep can be 10 deg from the zero**, with the payload already off-centre. The
  disable is simultaneous, so a fault on Pitch drops Roll too.
- **Yaw is near-vertical** and not gravity-driven, but is not immune to cable forces, friction
  release or installation inclination.
- **It is indistinguishable, mechanically, from the emergency disconnect.** The protection and
  the emergency have the same physical outcome: torque removed, axes free.

So the failure directions are not symmetric in the way they were during C2-A:

| | Consequence |
|---|---|
| **False positive** - a healthy axis trips a provisional threshold | three drives disabled mid-sweep; two gravity-loaded axes released at an arbitrary angle |
| **False negative** - a real excursion is not caught | the excursion continues to the envelope rule, the mechanical stop, or the operator |

**Neither is obviously the safer error**, and the thresholds deciding between them are Level B
values chosen to make the structure testable. The candidates are:

1. **Keep FAULT** for tracking, wrong-way, overrun and envelope. Simple, and the response is
   the one the emergency would produce anyway - which is the argument for it: if the condition
   is real, torque removal is what you want, and the mechanical support has to be good enough
   for that in any case.
2. **Warn on tracking error, FAULT on the rest.** Tracking error is the rule most likely to
   false-positive on gains never tuned for movement, and a sustained lag is not itself an
   excursion. **But a lag that keeps growing becomes one**, and warning alone would let it.
3. **Stop the trajectory and hold, rather than disable** - send a Pos-Vel frame with a **zero
   speed limit**, arresting motion while **retaining holding torque**, so a gravity-loaded axis
   is not released. This is better founded than an earlier draft of this document said, and
   worse plumbed:

   - **The frame form is already exercised at every boot.** `send_probe()` emits
     `encode_pos_vel(0.0f, 0.0f)` on all three axes during INIT and ALIGN, and did so in all
     seven P4 runs. The driver's own comment records the behaviour: *"a motor that receives it
     does not move - the fake reproduces exactly that."*
   - **But it has only ever been sent to a stationary axis.** That it does not *start* motion
     is established; that it *arrests* motion is not. `ISSUES.md` A13 lists exactly this frame
     as the only abort candidate that both stops motion and keeps torque, and marks it
     **"Expected yes ... Not yet confirmed on these three drives."**
   - **The plumbing is absent.** `_posvel_speed_rads` is computed once at init from `PVEL` and
     used for every motion frame; there is **no per-frame speed-limit override**, and
     `send_probe()` hardcodes position 0.0, not the measured angle. Wiring this to a
     supervision verdict is new code.

   **It is also already on record as a proposal** - `ISSUES.md` A13, *"PROPOSED, NOT
   IMPLEMENTED, and offered for review rather than adoption"*, for the C2-A abort path. Nothing
   here adopts it, and no threshold is proposed.

   **It is an investigation candidate, and none of the following may be assumed of it:**

   - that it **arrests an already moving axis** - it has only ever been sent to a stationary
     one, and momentum, load and the drive's own deceleration behaviour are all unverified;
   - that it **holds position** once motion stops;
   - that it **clears accumulated integrator torque** - speed KI is nonzero on all three axes,
     and what a zero speed limit does to an integrator that has already wound up is unknown;
   - that it **limits torque** in any way. It constrains a commanded speed, which is not a
     force, and `GIMBAL-006` is untouched by it;
   - that it **remains effective after feedback loss or FC failure**. It is a frame the FC must
     be alive to send, and a latched setpoint afterwards like any other.

   **No implementation is requested or proposed at this stage.**

**This is a decision for the operator and it must be made before the run.** It cannot be made
by widening a threshold, and option 3 is not available without new code that nobody has
reviewed. **My reading**: option 1 for a first supported, one-axis, 10 deg, 2 deg/s run with a
hand on the disconnect - because the mechanical support must already be capable of catching an
unpowered axis before the test starts, and if it is not, the test should not start.

### 9.3 Gravity-induced movement after DISABLE - `GIMBAL-010`, OPEN

Roll and Pitch are counterweighted only approximately. On DISABLE they are **unpowered and
free**, and any residual imbalance moves them. This is true of every path that removes torque:
a supervision FAULT, the emergency disconnect, and the end of the test. **Mechanical support
must be able to catch an unpowered axis**, and it must be in place before power, not added
after a fault.

### 9.4 Normal bench-test termination - NO SOFTWARE PATH

A healthy RUN or `C2B_READY` has **no operator-accessible normal shutdown**. The sequence ends
holding zero and holds indefinitely. The only ways out are a fault, a reboot, or removing motor
power at the independent disconnect.

**Deliberately triggering a FAULT to end a successful run is forbidden** - it removes torque
exactly as 8.3 describes and writes a failure into the record of a success. The termination is
therefore: confirm support, stand clear, **remove motor power at the disconnect with the FC
still running**, then power down the FC.

### 9.5 Physical clearance - NOT ESTABLISHED

The profile needs **+/-10 deg from wherever the session zero lands**, plus margin for overshoot
and for the fact that the zero is wherever the axis happened to be at power-on. The operator's
intent is 15-25 deg available either way, set by hand before power-on.

**No clearance evidence exists.** `MVENV` does not supply it - it measures from a session-local
reference with no established relationship to the structure. `MRLL`/`MPIT`/`MYAW` **only warn**.
Yaw is the tightest: nominal travel **+/-20 deg**, so a 10 deg sweep plus an arbitrary startup
offset can approach a stop with little to spare.

---

## 10. Recommendation

**Do not open the gate for the full profile first.**

1. ~~Confirm `VMAX = 3.0` on the FC and the matching range in each drive.~~ **DONE** - the
   2026-12-16 readback confirms `VMAX 3.0` in all three drives, matching the FC. `PMAX`, `TMAX`,
   `Master ID` and the CAN IDs match as well, so feedback decodes against the right ranges.
2. ~~Fix the Roll start line.~~ **Done** - see section 5.
3. **Decide 9.2 explicitly** - which rules fault and which warn for a supervised, supported,
   bench-only movement with a human at the disconnect. Record the decision and the reasoning.
   **Do not resolve it by weakening a threshold.**
4. **Establish clearance by non-contact means for Yaw first**, since it is tightest, and record
   the figure. Approximate is fine; absent is not.
5. **For `GIMBAL-006`, the honest options are**: find a drive-side limit and verify it by
   readback and demonstration, **or** record an explicit decision that the first movement runs
   without a verified continuous torque bound, with the issue **staying open** and the
   compensating measures - supported axes, one axis at a time, 10 deg, 2 deg/s, a hand on the
   disconnect - named as what they are: **mitigation of consequence, not limitation of torque.**
   A human observer and an emergency disconnect bound how long a bad condition lasts. They do
   not bound the force during it.
6. **Then run a reduced first movement rather than the full profile** - see section 11.

**Nothing in the SITL results authorises any of this.** Two rates completed against a simulated
plant that is not this drive, and the three faster ones did not complete at all.

---

## 11. The Roll-only preliminary run: what it would take

**Recommended, and it needs a temporary compiled variant.** There is no parameter that selects
an axis or a cycle count, and none should be added - a runtime selector for which axis moves is
exactly the operator movement-request interface this architecture was built to avoid.

### It does not need new parameters, and it does not change the shipped profile

The two constants live in `AP_PNUGimbal_BenchMove.h`, inside `#if PNU_GIMBAL_BENCH_MOVE`:

```cpp
static constexpr float   AMPLITUDE_DEG = 10.0f;
static constexpr uint8_t CYCLES        = 2;
static uint8_t order(uint8_t slot);     // ROLL, YAW, PITCH over 3 slots
```

A Roll-only single-cycle variant is `CYCLES = 1` and a slot count of 1. That is:

- **no new parameter**, no MAVLink command, no operator request interface;
- **no change to the three-axis profile as committed** - the variant is a temporary edit to a
  file that is already temporary, compiled only under a macro that is off by default, and
  **removed entirely with that macro**;
- **no change to trajectory shape, timing arithmetic, control logic, supervision or gains** -
  `T = 2*pi*A/SLEW` and everything below it is untouched.

**It should ride in the same reviewed change that opens the output gate**, since that change
has to happen anyway and must be reviewed anyway, and it should be reverted before the
three-axis run. Both are one-line edits with no behavioural reach beyond the profile.

### The alternative, and why it is thinner

The operator could run the full profile and cut motor power in the gap between
`C2B_MOVING -> C2B_READY (C2B trajectory complete)` and `C2B bench yaw start`. **That gap is
exactly 2000 ms**, and it is announced. But it depends on a human reaction inside a two-second
window and on the GCS link being timely at that moment, and if it is missed the Yaw sweep has
already begun. **A compiled variant is deterministic; this is not.**

### Why Roll

Position KP **53.6** against 8.04, so it is the axis most likely to track; it is the
best-balanced of the two gravity-loaded axes; and it is first in the existing order, so no
reordering is involved. **Its result is what tells you whether the 1.0 deg tracking bound is
appropriate for this hardware at all** - which is the one thing nothing currently knows, and
the thing that decides whether the softer Pitch and Yaw should be commanded to move.

---

## 12. The drive readback - DONE, 2026-12-16

**Completed read-only on all three installed drives**, spare fourth excluded. Full record:
`Tools/pnu/motor_config/2026-12-16_readback.md`. No parameter changed, no movement commanded,
no zero-setting performed.

### 12.1 What it confirmed

- **The P4 gains are in the drives.** Section 4 is now confirmed against utility screenshots,
  not assumed from what was entered.
- **`PMAX 1.2`, `VMAX 3.0`, `TMAX 10.0`, `Master ID 0`, CAN IDs 3/2/1 match section 3**, so
  feedback decodes against the right ranges and commands reach the right drives.
- **The seven fault codes `0x8`-`0xE` match `status_str()` exactly** - the driver's table is
  confirmed from the utility rather than inferred.
- **`Data[6]` = T_MOS and `Data[7]` = T_Rotor**, confirming the byte assignment the decoder
  already uses.
- **Motor model parameters are newly available**: phase resistance, inductance, flux linkage,
  friction coefficient, inertia.

### 12.2 What it changed

**`SpeedLimit` is not common across the drives.** Roll 53.4674, Pitch 52.23703, Yaw 53.63339.
The single `53.46648` on file was never true of all three.

> An earlier draft of this document said `SpeedLimit` was *"far above any `PVEL` in use, so it
> will not bind"*. **That assumed a unit and is withdrawn.** The units are not established, so
> whether it binds cannot be stated at all.

**`GDLY` is 14000**, not the P4 value of 12000, so boot to RUN is **~16.1 s** and the full
sequence ends near **210.6 s**. `SLEW` is already 2, `GMOV` 1 and `MVENV` 12 - the parameter
file is set for the candidate configuration.

### 12.3 What it did not supply

**Firmware revision was not displayed by the utility** on any of the three. It was the first
item on the list; it is still never read, and the three still cannot be compared on it. Whether
the utility can export rather than be screenshotted is also unresolved - **a transcription
cannot be flashed.**

### 12.4 Confirmed as numbers, unresolved as quantities

| Setting | Value | Unresolved |
|---|---|---|
| `Overcurrent` | 0.8 | units, trip-versus-continuous, peak-versus-RMS, per-phase-versus-bus |
| `CAN Timeout` | 0 | the convention that 0 disables is **not evidence** (A13) |
| `Acc` / `Dec` | 2 / -2 | **not rad/s2** - A12 measured 300-400 ms to travel speed, 7-10x too slow for that. Units undetermined |
| `SpeedLimit` | per-drive | units, and therefore whether it binds |
| `OT` | 100 | thermal response, sensor location, trip behaviour, rise rate |

**`GIMBAL-006` remains OPEN.** The existence of `0xA` Overcurrent and `0xE` Overload codes
establishes that the drive **reports** those categories. It establishes **no trigger criterion,
no continuous current or torque limitation, and no stall protection performance.** A fault code
is a report, not a bound.

> **One hypothesis, recorded as a hypothesis and not used here.** `Kt = 1.5 * NPP * lambda`
> gives about 0.347 N.m/A from the new flux linkage, so `Overcurrent = 0.8` **if it were amps
> in the matching convention** would imply roughly 0.28 N.m against a `TMAX` encoding range of
> 10 N.m. **Every link is unverified** and `KT_OUT = 0` raises a further question about the
> drive's torque scale. It is the first numerical path to a torque estimate this project has
> had, and nothing contradicts it - P4's peak reported torque was 0.0122 N.m. **It authorises
> nothing.** See the readback record for the full qualification.

### 12.5 What it resolved, and what it left

| Item | After the readback |
|---|---|
| Drive configuration baseline | **RESOLVED** - per drive, dated, with the gains confirmed |
| FC/drive encoding agreement | **RESOLVED** - `PMAX`/`VMAX`/`TMAX`/IDs all match section 3 |
| Fault-code table | **RESOLVED** - matches `status_str()` exactly |
| Temperature byte positions | **RESOLVED** - `Data[6]`/`Data[7]` as the decoder assumes |
| Firmware revision | **STILL UNCONFIRMED** - not displayed |
| `Overcurrent` semantics | **STILL UNRESOLVED** - number confirmed, meaning not |
| **`GIMBAL-006`** | **STILL OPEN** |
| 9.2 fault-versus-warn | **Still an operator decision** |
| 9.3 gravity after disable | **Unchanged** - mechanical |
| 9.4 normal termination | **Unchanged** - no software path |
| 9.5 clearance | **Unchanged** - needs the measurement |

**The readback removed the state of not knowing what the drives contain.** That was a
precondition for the rest and is not a substitute for any of it: four of the five section 9
requirements are exactly where they were.

### 12.6 One number for the 9.2 decision, and what it is not

At `SLEW = 2` the **commanded** position advances at most **0.4 deg during the 200 ms tracking
dwell**, scaling as `SLEW/5` at the other rates.

> **That is not a bound on the tracking error at the FAULT transition, and an earlier draft of
> this section wrongly presented 1.4 deg as one.** The error moves at
>
> ```
> error_dot = commanded_velocity - measured_velocity
> ```
>
> and only the first term is bounded by `SLEW`. **The measured term is whatever the axis is
> actually doing**: a drive moving the wrong way, oscillating, decelerating against a load, or
> not moving at all adds to the error at a rate nothing in the FC constrains. A feedback gap
> adds to it blindly - Yaw's worst P4 gap was 110 ms - because the dwell counts distinct fresh
> samples and the error keeps developing between them.
>
> **So the error at the FAULT transition is at least 1.0 deg and has no established upper
> bound.** How far past 1.0 deg it actually goes is a hardware measurement nobody has.

What the 0.4 deg does say is narrower: **the command's own motion cannot by itself carry the
error through the dwell** - a fault needs the axis to be genuinely failing to follow, not
merely the setpoint moving. **It says nothing about whether this hardware will stay inside
1.0 deg.** Only Roll, run first, says that.

---

## 13. Source review of the newly confirmed feedback, 2026-12-16

Read-only. **No production change is proposed in this section except where marked, and none is
implemented.**

### 13.1 The error nibble is decoded correctly and logged completely

```cpp
status        = data[0] >> 4;
motor_id_low4 = data[0] & 0x0F;
```

**Correct.** `GIMB.Stat` writes `fb.status` as a `uint8_t`, so the full code survives into
DataFlash: `0x0` disabled, `0x1` enabled, and `0x8`-`0xE` each distinct. **No code is lost to
encoding.**

> **That is not the same as every transition appearing in `GIMB`, and an earlier draft ran the
> two together.** Feedback arrives at roughly 100 Hz and `GIMB` logs at 50, so **`GIMB` samples
> every second frame.** A status that appears and clears between two logged rows leaves no trace
> in `GIMB` at all. Preserving the nibble guarantees fidelity **per row**, not **coverage of
> transitions**.

**The coverage exists, through a different path.** `report_status_change()` is called from
`handle_frame()` - the frame handler, not the logging tick - on **every accepted feedback
frame**, guarded only by `status != prev_status`:

```cpp
if (status != prev_status) {
    report_status_change(axis, status);
}
```

So **every transition the drive reports produces a statustext**, at the full feedback rate, and
statustexts are written to DataFlash as `MSG` records. `prev_status` is forced to `0xFF` - an
unreachable nibble value - whenever feedback is invalid, so **the first frame after boot or
after a gap always reports whatever it found** rather than silently matching a stale value.

**No coverage gap, so no new fault-logging mechanism is proposed.** The limit that remains is
the drive's own: a condition that arises and clears **between two feedback frames** is never
reported by the drive and is therefore invisible to both paths. That is a property of a ~100 Hz
reporting link, not of this logging.

> **Reading a log correctly follows from this.** `GIMB.Stat` is a **sampled** status - good for
> "what state was this axis in around now". **The `MSG` lines are the authoritative record of
> transitions.** A fault that appears in `MSG` and in no `GIMB` row is not an inconsistency.

### 13.2 All seven faults are reported distinguishably and handled identically

**Reported distinguishably.** `report_status_change()` is edge-triggered - deliberately, since
*"a motor flapping between two states is itself the thing worth seeing"* - and prints the name
and the hex:

```
PNUGimbal: yaw comms loss (0xd)
PNUGimbal: yaw overload (0xe)
```

So **communication loss and overload are distinguishable in GCS messages and in the log.**

**Handled identically.** `status_is_fault()` returns true for all seven, and every one reaches
`report_axis_fault()` -> FAULT -> **all three drives disabled**. There is no per-code response.

> Whether that should change is a real question and **not one to answer from a fault-code list.**
> `0xD` communication loss and `0xB`/`0xC` overtemperature plausibly warrant different responses
> - but each would need its trigger criterion established first, and the utility supplied names,
> not criteria. **No change proposed.**

### 13.3 Both temperatures are decoded and then discarded

```cpp
feedback.driver_temp_c = int8_t(data[6]);   // T_MOS
feedback.motor_temp_c  = int8_t(data[7]);   // T_Rotor
```

The byte positions are **confirmed correct** by the utility diagram. The values are stored in
`AP_PNUGimbal_Feedback` and **read by nothing**: no protection, no status handling, no GCS
message, no log record. `GIMB`'s fifteen fields contain neither, and no other record carries
them. **They are decoded and dropped.**

> **The sign convention is RESOLVED: signed, confirmed by the official manual.** The cast is
> `int8_t` and that is correct, so sub-zero ambient reads properly and the reportable range is
> -128 to +127 C. A winding above +127 C would still wrap, but `OT` is configured at 100 C and
> `0xC` is a fault code, so that is a condition the drive is meant to act on well before this
> could misreport it. **An earlier draft left this open; it is now closed.**

### 13.4 `GTMP` - IMPLEMENTED

**Not new `GIMB` columns.** That record's fifteen fields are a stated verification property of
this driver, every existing analysis assumes them, and the codebase already set the precedent
for this exact situation by adding `GCMI` as a separate record rather than widening `GIMB`.

**A separate low-rate record**, following that precedent:

```
GTMP : TimeUS, I, TMos, TRot
```

- **1 Hz per axis**, not 50 - temperatures are a slow quantity and 50 Hz buys nothing.
- **Three int8 fields beyond the timestamp.** Negligible flash and log bandwidth.
- **No new parameter.** No threshold, no comparison, no protection behaviour.
- **Records what the drive reports**, with the sign convention of 13.3 unresolved and noted in
  the record's own comment, so an analyst is not misled by a negative reading.

**Implemented and verified.** `log_temps()` writes `GTMP` at `AP_PNUGIMBAL_TEMP_LOG_DIVISOR`,
which is `AP_PNU_CAN_LOOP_HZ / 1` = **every 100th tick of the 100 Hz CAN loop, so exactly 1 Hz**.
Measured in SITL run `GT1`: **66 rows, 22 per axis over 22 s, interval 0.995-1.090 s** - the
spread is host scheduling jitter, not the divisor.

**A stale temperature is not logged as if it were fresh.** The row is gated on `fb.valid`, which
is the driver's existing freshness semantics and nothing new: `check_feedback_timeout()` clears
it once a sample is older than `AP_PNUGIMBAL_FB_TIMEOUT_MS` (**500 ms**), and that runs **before**
logging in the same tick. So an axis that stops reporting stops producing rows, rather than
repeating its last reading once a second indefinitely.

> **Verified in SITL run `GT2`**, feedback cut mid-run: the last `GTMP` row is at **14.79 s**,
> `roll/pitch/yaw feedback lost` at **15.50 s**, and **no row of any axis after that**.
> **The bound is the existing one**: a logged row is at most `FB_TIMEOUT_MS` = 500 ms old. For a
> thermal quantity sampled at 1 Hz that is immaterial, and no new threshold was introduced to
> achieve it.

**Signed decoding verified end to end**, not only in unit tests. SITL run `GT3` scripted the
drive to report 100 / -1 and then 127 / -128; `GTMP` recorded exactly those values through the
fake's encoder, `decode_feedback()`, and DataFlash.

Rows are skipped for an axis whose feedback has never been valid, so an absent axis produces
none.

**Nothing else changed.** `GIMB` keeps its fifteen fields, no parameter was added, no threshold
exists, and nothing reads `TMos` or `TRot`. **It observes; it does not protect.**

> **This was worth having before the rate progression, not after.** Step 4 of section 7 is
> gated on thermal behaviour that nothing measured, while the data sat on the wire being
> decoded and discarded. **No temperature threshold is proposed and none should be added
> without evidence.**

### 13.5 A NOT-settled axis does not stop the sequence - FINDING

**It does not.** The slot advance in `AP_PNUGimbal_BenchProfile::update()` is **purely
time-based** and never consults the settle result:

```cpp
case Phase::SETTLING:
    if ((now_ms - _phase_ms) >= SETTLE_MS) {
        _slot++;
        ...
```

`_bench_settled` lives in the **backend**, is computed in `bench_tick()`, and changes only the
**severity and wording of one statustext** - `INFO ... settled at zero` versus
`WARNING ... NOT settled at zero`. **The next axis starts either way.**

**What the flag actually means** is also narrower than its name: it latches true if the axis was
**ever** within `C2B_HOLD_TOL_DEG` (0.5 deg) at **any instant** during the 2000 ms window. It is
*reached zero at some point*, not *is at zero now*. Both directions are possible - an axis that
touches zero early and drifts out reports "settled"; one that arrives at 2001 ms reports "NOT
settled".

### Why this has not caused a failure yet, and why that is not reassurance

**The settle check and the C2-B stationary rule use the same 0.5 deg constant.** The moment the
settle window closes, the finished axis leaves `axis_under_trajectory()` coverage and the
stationary rule applies to it - with **no dwell**. So an axis that genuinely failed to return
faults on the next supervision tick anyway.

> **That is an accident of two thresholds happening to be equal, not a designed interlock.**
> The sequence's own completion check does not gate anything; a separate rule catches the
> consequence one tick later. If either constant were ever changed independently, the gap would
> open silently - and the failure mode it opens is **starting a new axis moving while a previous
> one is parked away from its target.**

### Recommendation - NOT IMPLEMENTED

**The settle verdict should gate the advance.** A NOT-settled axis should hold the sequence
rather than hand off, so that a failed completion check is never read as a successful one. The
minimal form needs no new parameter and no trajectory change: `update()` would take the settle
result as an argument and enter a terminal refused/held phase instead of incrementing `_slot`.

**Not done here**, because it changes sequencing behaviour and belongs in a reviewed change of
its own rather than arriving inside a documentation correction. **The existing behaviour is
recorded above so that nobody reads the message order in section 5 as implying the sequence
stops on a NOT settled line. It does not.**

### 13.6 `Acc` / `Dec` and the commanded accelerations

For the fixed profile, peak commanded acceleration has a clean closed form. With
`theta = A sin(2 pi t / T)` and `T = 2 pi A / SLEW`:

```
theta_ddot_max = A (2 pi / T)^2 = SLEW^2 / A
```

| `SLEW` | peak commanded acceleration |
|---|---|
| 2 | 0.4 deg/s2 |
| 5 | 2.5 deg/s2 |
| 10 | 10 deg/s2 |
| 20 | 40 deg/s2 |
| 30 | 90 deg/s2 |

**Whether the drive's `Acc = 2` binds against any of these cannot be stated.** `ISSUES.md` A13
already established that `Acc` is **not in rad/s2**: during A12 both axes took 300-400 ms to
reach travel speed, 7-10x longer than 2 rad/s2 would allow, so it is in other units, is not
applied to this path, or something slower dominates. **Not determined, and not determinable
from the displayed value.**

> The comparison is therefore **unavailable, not favourable.** It must not be read as "90 deg/s2
> is below 2 rad/s2 = 114.6 deg/s2, so we are safe" - that arithmetic assumes exactly the unit
> A13 refuted.

---

## 14. The stopping transient and the 1 deg tracking rule, 2026-12-16

Raised by the operator: the profile ends at zero position while its commanded
velocity is at its maximum, so switching to a stationary zero command steps the
commanded velocity from SLEW to zero.  The trajectory is NOT changed - no ramp,
no taper.  The transient is data worth having.  This section records what is
measured, what is not, and which rule is in force when it happens.

### 14.0 Four quantities, kept apart

They are produced by the same profile and are routinely conflated.  Nothing below
mixes them:

| | Quantity | What it is |
|---|---|---|
| A | Command velocity discontinuity | A STEP in the commanded rate, at `t = 0` (0 -> SLEW) and `t = 2T` (SLEW -> 0). A property of the trajectory alone, present whatever the drive does. |
| B | Tracking lag at interior crossings | The error while following the fastest part of the sine at `t = T/2, T, 3T/2`. Continuous command, no step. A property of the plant. |
| C | The stopping transient | What the AXIS does after discontinuity A at `t = 2T` - the response, including any overshoot. A property of the plant and its inertia. |
| D | Completion of the settling dwell | When the axis is observed within 0.5 deg of its target continuously for 200 ms. A property of the supervision reading the axis. |

A is arithmetic and is known exactly.  B is measured in SITL at every rate the
run survives.  **C is measured only at SLEW 2 and 5, and the SITL value carries
no overshoot information at all.**  D is measured wherever C is.

### 14.1 The stop is the fifth of five equally fast crossings, not a unique one

For `theta = A sin(2*pi*t/T)` the speed `|theta_dot|` reaches its maximum, SLEW,
at EVERY zero crossing: `t = 0, T/2, T, 3T/2, 2T`.  Five instants per axis.  The
stop is the last of them, not a worse one.

What is unique to `t = 0` and `t = 2T` is the DISCONTINUITY.  At the three
interior crossings the commanded velocity is continuous and merely at its peak;
at the start it steps 0 -> SLEW and at the stop SLEW -> 0.  The start and the
stop are therefore the same event mirrored, and the start comes first.

That matters for the question asked, because a rate whose lag exceeds the
tracking tolerance fails at the FIRST crossing it cannot follow, which is never
the stop.

### 14.2 At 10, 20 and 30 deg/s the stopping transient is never reached

Measured, SITL, bench build, fresh runs `R10`, `R20`, `R30`:

| SLEW | T (s) | fault at, after roll start | which crossing | reported error |
|---|---|---|---|---|
| 10 | 6.283 | 6.405 s | `t ~ T`, the third | -1.02 deg for 205 ms |
| 20 | 3.142 | 0.302 s | `t = 0`, the START | -2.19 deg for 238 ms |
| 30 | 2.094 | 0.240 s | `t = 0`, the START | -2.52 deg for 210 ms |

**The 1 deg tracking rule never meets the stopping transient at any of these
three rates.**  At 20 and 30 it stops the run on the STARTING discontinuity
within a third of a second; at 10 it stops it at the first full-cycle crossing.
The interaction the question asks about is, in this simulator, unobservable at
these rates - the run has already ended.

**Quantity C is therefore UNMEASURED at 10, 20 and 30 deg/s** - not small, not
acceptable, not bounded: unmeasured.  Every one of those runs ended on quantity
A at the start or quantity B at an interior crossing, before the axis was ever
asked to stop.  Nothing in this section says anything about what those rates do
at `t = 2T`, and no later section may treat them as characterised.

This is plant behaviour meeting a provisional threshold.  It is NOT an
algorithmic defect and NOT a reason to change either one.  The SITL plant is a
first-order velocity loop, `vel = clamp((cmd - meas) * 10, +/-PVEL)`, whose
steady lag following a ramp at rate SLEW is `SLEW/10` deg:

| SLEW | predicted lag | measured at fault | tolerance |
|---|---|---|---|
| 10 | 1.00 | 1.02 | 1.0 |
| 20 | 2.00 | 2.19 | 1.0 |
| 30 | 3.00 | 2.52 (faulted before the peak) | 1.0 |

The agreement is the simulator reproducing its own model.  It says nothing
about the drive, whose position loop runs KP 53.6 on Roll and 8.04 on the other
two and is not a 100 ms first-order lag.  **Hardware may complete rates that
SITL refuses, or refuse rates SITL completes.  Simulation cannot decide it.**

### 14.3 At the rates that complete, the stop is measured and is not the worst moment

Measured, runs `R2` (SLEW 2, PVEL 5) and `S02` (SLEW 5, PVEL 10), decoded from
the CAN capture at the SITL full scale `PMAX = 12.5`:

| SLEW | axis | peak err over the sweep | err at the stop | settle dwell completes |
|---|---|---|---|---|
| 2 | roll | 0.2274 | 0.2095 | +0.216 s |
| 2 | yaw | 0.2551 | 0.1877 | +0.216 s |
| 2 | pitch | 0.2478 | 0.1957 | +0.218 s |
| 5 | roll | 0.5261 | 0.4618 | +0.219 s |
| 5 | yaw | 0.8489 | 0.5037 | +0.233 s |
| 5 | pitch | 0.5395 | 0.4842 | +0.240 s |

Degrees; the settle window is 2.000 s.  In every case the peak over the sweep
is at or ABOVE the error at the stop, so in this plant the stop is not the
worst moment of the profile.  The dwell completes about 0.22 s after the stop,
leaving roughly 1.78 s of the window unused - **a margin belonging to a
simulated plant with a 100 ms time constant, not a hardware settling time.**

### 14.4 Overshoot is NOT measured, and the SITL zero means nothing

In all six completed axes the measurement decays monotonically to the target
and never crosses it.  **This is a property of the simulator, not evidence
about the drive.**  The SITL plant commands velocity proportional to position
error with no inertia term, so it cannot overshoot - a zero here is structural,
not an observation.

The real axis has rotor inertia 0.000133 kg*m2 plus payload, a drive-side
position and speed loop, and Damping Factor 4 (Roll) or 10 (Pitch, Yaw).  It
can overshoot at the stop and the amount is unknown.  Evaluation 3 below is
therefore open, and the first powered run is the first evidence about it.

### 14.5 Which rule is in force at the stop

`axis_under_trajectory()` is true for `MOVING` AND `SETTLING`, so across the
stop the axis stays under the moving rules: tracking error at 1.0 deg with a
200 ms dwell, plus envelope and freshness.  The dwell-free 0.5 deg hold rule
takes over only once the settle window ends and the verdict has been taken.

This is not incidental.  Measured above, the error at the stop reaches
0.50 deg at SLEW 5 - at the hold rule's threshold, with no dwell to absorb it.
Were the hold rule in force at the stop it would fault an axis for being where
the trajectory had just told it to be.

A consequence to carry into the hardware run: the stop transient is judged
against 1.0 deg, but SETTLING requires the axis within **0.5 deg** of zero
continuously for 200 ms before the next axis starts.  An axis whose stop
transient sits between 0.5 and 1.0 deg for the whole window does not fault -
it fails to settle, and the sequence stops and says so.

### 14.6 Failing to settle is not a new fault

Confirmed by source and by run `S04`: `Phase::FAILED` is terminal and commands
exactly what `DONE` commands - every axis at its approved stationary target.
It stops sequence progression and reports; it raises no fault of its own.  Any
fault that follows comes from the existing supervision, unchanged.  The 2 s
window is provisional and is not a hardware-validated settling requirement.

### 14.7 What the operator can and cannot measure from the logs

**`GHLD.MxD` is useless for the transient and will look alarming.**  Measured
over run `R2`: max `MxD` 9.9996 deg on all three axes.  That is the commanded
amplitude, not an error - `MxD` is displacement from the hold reference frozen
at HOLD entry, and the profile deliberately moves 10 deg from it.  **A 10 deg
`MxD` during a bench sweep is the profile working.**

Tracking error is `GIMB.Pos - GIMB.Cmd`, logged at 50 Hz.  Measured over `R2`:
max 0.2643 (Roll), 0.3347 (Pitch), 0.2770 (Yaw) deg, 9266 MOVING samples per
axis at a median interval of 20.0 ms.  In SITL that resolves a 100 ms transient
to about five samples per time constant.  **If the hardware transient is
faster, 50 Hz may undersample its peak, and no existing record captures
tracking error at the 100 Hz feedback rate.**  Nothing is proposed here: the
first run will show whether the sampling is adequate.

### 14.8 The five evaluations, kept separate

| | Evaluation | Status |
|---|---|---|
| 1 | Sinusoidal tracking performance | SITL only, plant-dependent; hardware unmeasured |
| 2 | Stopping transient after the final zero crossing | measured at SLEW 2 and 5; **not reachable at 10, 20, 30 in SITL** |
| 3 | Overshoot after commanding stationary zero | **NOT MEASURED** - the simulator cannot produce it |
| 4 | Actual settling time | 0.216-0.240 s in SITL; hardware unknown |
| 5 | Final stationary stability | the existing hold rule, after the window |

None of this changes the trajectory, a threshold, a parameter or the movement
gate.

### 14.9 SITL and the hardware use different PMAX, deliberately noted

The SITL runs used `PMAX = 12.5` on BOTH sides - the firmware default, which
`Tools/pnu/sitl_can/fake_gimbal.py` also defaults to - so the FC and the fake
drive agree and the runs are internally consistent.  The hardware configuration
uses `PMAX = 1.2`, confirmed on all three drives by the 2026-12-16 readback and
set as `CAN_D1_PNU_PMAX` on the FC.

Commands are unaffected either way: Pos-Vel carries two float32 fields and no
`PMAX` scaling, as section 12.4 records.  What differs is FEEDBACK
QUANTISATION, since the 16-bit position field spans `+/-PMAX`:

| | PMAX | one LSB |
|---|---|---|
| SITL runs | 12.5 rad | 0.0219 deg |
| Hardware | 1.2 rad | 0.0021 deg |

**The SITL position feedback is about 10x coarser than the hardware's.**  Two
consequences worth carrying, neither requiring the matrix to be rerun:

- The oscillation deadband is 0.05 deg, only about 2.3 SITL LSBs but about 24
  hardware LSBs.  **This does NOT make SITL the more conservative environment**
  - corrected 2026-12-16, an earlier draft of this section claimed it did.
  Coarse quantisation cuts both ways: it can MANUFACTURE direction reversals
  out of LSB dither that no physical motion produced, and it can MASK a real
  oscillation whose amplitude sits below a few LSBs.  SITL's quiet result is
  therefore evidence about SITL, in neither direction a bound on hardware.
- Small measured displacements resolve ten times more finely on hardware.  A
  settling or tracking figure reported from SITL is quantised at 0.022 deg and
  should not be quoted to more precision than that.

No SITL case is invalidated by the difference and none is being repeated for it.

### 14.10 Settling requires CONTINUOUS observed stillness

Operator decision, 2026-12-16, implemented: the settling dwell now CLEARS when
feedback continuity is lost under the existing 50 ms freshness criterion,
rather than pausing and retaining what it had accumulated.  A claim of
continuous settling cannot be assembled from fragments separated by intervals
in which the axis was not observed.

This differs deliberately from the tracking-error dwell, which still pauses.
The two ask opposite questions: tracking error asks whether a FAULT has been
proven, and must not convict an axis over an interval nobody watched; settling
asks whether STABILITY has been proven, and an unobserved gap is not evidence
of stillness.

**The two failures are now reported separately, because they are not the same
finding:**

| Condition | Message | Fault? |
|---|---|---|
| Measured off target at the end of the window | `... NOT settled at zero` / `SEQUENCE STOPPED, <axis> settling failed` | the existing stationary supervision faults it |
| Feedback too broken to judge | `... settling NOT VERIFIED, feedback broken` / `SEQUENCE STOPPED, <axis> settling unverified` | **no** - nothing was measured, so nothing is convicted |

Both stop the sequence.  Neither starts the next axis.  Verified in SITL runs
`N3` (0.75 deg offset injected into Roll's settle window) and `N4` (feedback
degraded to 18 Hz against the 50 ms bound): `N3` reported `settling failed` and
then faulted on the existing hold rule; `N4` reported `settling unverified` and
raised **no fault at all**; both emitted zero non-zero `p_des` on Yaw and Pitch
for the entire run.

**A prediction, recorded before the hardware run:** P4 measured a worst Yaw gap
of 110 ms against this 50 ms bound, and 180 of 362 Yaw windows had a gap over
40 ms.  **Yaw may therefore report `settling unverified` on hardware while
sitting mechanically still.**  That is the honest outcome - the link was too
broken to judge the axis - and it is exactly why the two reasons are reported
apart.  If it happens, the finding is about the link, not the mechanism, and
the response is to fix the link, not to loosen the criterion.

The tolerance (0.5 deg), dwell (200 ms), freshness bound (50 ms) and window
(2000 ms) are all pre-existing constants.  No parameter was added.

---

## 15. Readiness checklist for the first powered dynamic-response test

The five outstanding prerequisites, each classified by what actually resolves
it.  Nothing here is a design proposal: no parameter, no algorithm, no feature.

| # | Prerequisite | Resolved by | Status |
|---|---|---|---|
| 1 | Torque / stall protection | operator decision; measurement or vendor answer if ever available | **OPEN** - `GIMBAL-006` |
| 2 | Mechanical clearance, all three axes | physical measurement, non-contact | **NOT ESTABLISHED** |
| 3 | Behaviour and support after all-axis DISABLE | operator action, mechanical | **NOT CONFIRMED** |
| 4 | Roll-only preliminary profile | software change, two constants | **NOT MADE** |
| 5 | Production / bench firmware distinction | software change - the gate | **gate CLOSED, by design** |

### 1. Torque and stall protection - OPERATOR DECISION

**No software change is available that would constitute protection, and none is
proposed.**  `TMAX` is a feedback encoding range; `PVEL` is a speed-limit field;
the drive's `Overcurrent = 0.8` and `OT = 100` are recorded numbers whose units
and semantics are unconfirmed; the effort/stall helper is DETECTION, is not
wired to the fault path, and cannot separate a stall from the gravity-induced
holding effort a counterweighted Roll or Pitch needs anyway.  The vendor inquiry
is written and **deferred, not sent**.

**Corrected 2026-12-16.** An earlier draft of this section implied that
proceeding on an operator decision was effectively the only route left.  It is
not, and presenting it that way makes an unverified state look settled.

Vendor documentation is unavailable - the inquiry is deferred, not sent - but
that closes only one of several doors.  Two technical routes remain OPEN:

- **An independently validated measurement.** The drive's own `Overcurrent` and
  current-limiting behaviour can in principle be CHARACTERISED on a bench
  without vendor cooperation - a stall against a fixture with current and
  torque measured by instruments this project trusts, separately from anything
  the drive reports about itself.  Nobody has done it; nothing prevents it.
- **An independently validated protection strategy.** A bound established and
  demonstrated outside the drive's unverified mechanisms - a supply current
  limit, a measured mechanical slip or compliance limit, an instrumented cutout
  - verified to act before damage.  None is designed; none is ruled out.

A third possibility is **an explicitly recorded operator decision to proceed
without verified protection**.  That is a risk acceptance, **not a technical
verification**: it does not close `GIMBAL-006`, does not make the protection
exist, and must be written down as what it is - who decided, on what evidence,
and what the compensating measures are.  Supported axes, one axis at a time,
10 deg, a low rate and a hand on the disconnect are **mitigation of
consequence, not limitation of torque.**

`GIMBAL-006` stays OPEN under all three.

### 2. Mechanical clearance - PHYSICAL MEASUREMENT

Needed before any powered movement, established **without contacting the
stops**.  The profile commands `+/-10 deg` from wherever the session-local zero
lands at power-on, plus whatever overshoot the drive adds - **which is unmeasured
(section 14.4)**, so the margin must cover an unknown.

| Axis | Nominal range | Needed each way | Margin on nominal |
|---|---|---|---|
| Roll | +/-30 deg | 10 deg + overshoot | widest |
| Pitch | +/-30 deg | 10 deg + overshoot | widest |
| Yaw | **+/-20 deg** | 10 deg + overshoot | **tightest** |

Nominal ranges are design figures, not verified software limits, and they say
nothing about the clearance remaining from an arbitrary startup pose.  The
operator's stated intent is to set the gimbal near mechanical neutral and ensure
15-25 deg of travel each way where geometry permits; **that intent is not
evidence until measured.**  `MVENV = 12` is a software bound on the commanded
angle and is **not** mechanical-stop protection.

### Three different clearance questions - corrected 2026-12-16

An earlier draft said the Roll-only run needs clearance on Roll alone.  **That
was wrong.**  The Roll-only profile removes the commanded SWEEP from Pitch and
Yaw; it does not remove those axes from the test.  They are **powered and
actively held at the session zero for the whole run**, and a fault disables all
three.  Three questions, none of which substitutes for another:

| | Question | Applies to | Bounded by |
|---|---|---|---|
| A | Commanded sweep clearance | the axis whose profile is running - Roll alone in the preliminary run | 10 deg commanded, **plus an unmeasured overshoot** |
| B | Unexpected-motion clearance | **all three axes, every run** | **nothing** - see below |
| C | Release behaviour after DISABLE | **all three axes, simultaneously** | **nothing** - see item 3 |

**B is the one the earlier draft lost.**  A held axis is not a stationary
object: it is a powered axis whose stillness depends on the supervision
catching a drive-side reference error, a tracking failure or a fault in time.
The whole reason `GIMBAL-001` exists is that on 2026-12-14 two axes travelled
about 30 deg to their mechanical stops while the FC commanded no movement at
all and `GIMB.Cmd` never changed.  **Pitch and Yaw being commanded to zero is
not evidence that they will stay there.**

So the mechanical safety assessment covers **all three axes in every run**,
including the Roll-only one.  What the Roll-only variant reduces is the
COMMANDED excursion on two axes, which is worth having - it is not an
exemption from assessing them.

If clearance cannot be established for an axis, that axis is not authorised to
be **commanded**; it is still present, still powered and still part of the
mechanical assessment.

### The 10 deg figure is a COMMAND, not a displacement bound

`+/-10 deg` is the commanded amplitude.  **It is not a verified upper bound on
where the axis actually goes**, and clearance and support must not be sized as
though it were:

- **Overshoot at the stop is UNMEASURED** (section 14.4). The simulator cannot
  produce it; the real axis has rotor inertia 0.000133 kg*m2 plus payload and a
  drive-side loop with Damping Factor 4 or 10.
- **Tracking error adds to it.** The supervision faults at 1.0 deg sustained
  200 ms, but as section 12.6 records, **the error at the FAULT transition is
  at least 1.0 deg with no established upper bound** - `error_dot` is
  commanded velocity minus MEASURED velocity, and the measured term is whatever
  the axis is actually doing.
- **A drive-side reference error is bounded by the mechanical stops and
  nothing else**, which is exactly what A11-A14 demonstrated.

**Size clearance and support for an axis that may end up well past 10 deg, not
for one that stops there.**  No number is offered here, because none is
justified - the margin is a mechanical judgement the operator makes against the
installed geometry, with the knowledge that the commanded figure is a floor.

### 3. After an all-axis DISABLE - OPERATOR ACTION

Every fault path disables **all three drives**, so a Pitch fault releases Roll
too.  Roll and Pitch are only approximately counterweighted and will move under
gravity when torque is removed; Yaw's axis is near vertical and is not
gravity-driven, but is not thereby immune to cable force or installation tilt.

What must be true before the run:

- Mechanical support able to **catch an axis released at up to 10 deg from
  zero**, not merely at zero, since a fault can land anywhere in the sweep.
- The independent motor-power disconnect verified reachable and working.
- Everyone clear of the travel envelope for the whole run.

**This is also how a SUCCESSFUL run ends.**  `GIMBAL-010` is open: there is no
operator-accessible normal shutdown from a healthy RUN, so the exit is removing
motor power at the disconnect with the FC still running - mechanically identical
to the fault case.  **Provoking a FAULT to end a good run remains forbidden**: it
removes torque the same way and writes a failure into the record of a success.

### 4. Roll-only preliminary profile - PREPARED, 2026-12-16

**Implemented and verified, independently of the movement gate.**  It is a
compile-time selection, `PNU_GIMBAL_BENCH_ROLL_ONLY`, default 0:

```
./waf configure --board <board> --define PNU_GIMBAL_BENCH_MOVE=1
                                --define PNU_GIMBAL_BENCH_ROLL_ONLY=1
```

| | Three-axis, default | Roll-only |
|---|---|---|
| `SLOTS` | 3 | **1** |
| `CYCLES` | 2 | **1** |
| Sequence | Roll, Yaw, Pitch | **Roll** |
| Amplitude | 10 deg | 10 deg, unchanged |
| `SLEW`, `PVEL`, settle, supervision | existing | existing, unchanged |
| At `SLEW 2` | 194.50 s | **33.42 s** |

`order()` is one table and slot 0 is Roll, so the variant is that table stopped
after one slot - no reordering and no second code path.  **No runtime
parameter, no movement-request interface, no trajectory arithmetic change.**
The committed three-axis profile is what any build produces unless the second
define is given.

**It authorises nothing.**  Which profile runs and whether it reaches a motor
are independent: `PNU_GIMBAL_BENCH_OUTPUT` is still derived from the board and
is still 0 on every hardware build.  That separation is why this could be
prepared now, with the gate shut, rather than bundled into the gate change.

Verified: 141 backend tests pass in **all three configurations** - production,
bench, bench-plus-Roll-only - with `B25` pinning which profile a binary carries
and `B26` asserting that axes outside the built slots are **never commanded
away from zero**.  SITL run `R1`, `SLEW 2 PVEL 5`: `sine A=10 deg x1`, `order
roll only, PRELIMINARY`, Roll swept once, settled at zero, sequence complete at
38.15 s, **no Yaw or Pitch start line**.  SITL run `T3` confirms the default
three-axis profile is unchanged - 86.1 s, all three settled.

CubeOrangePlus: production **1 757 680 / 208 392, byte-identical**; bench
1 759 524; bench with Roll-only 1 759 528.  The authorisation string is absent
from **all three** hardware binaries.

Why it is a prerequisite and not a nicety: **nothing currently knows whether the
1.0 deg tracking bound suits this hardware**, because P4 was stationary and the
SITL figures belong to a simulated plant.  Roll carries position KP 53.6 against
8.04 and is the best balanced of the two gravity-loaded axes, so it is the axis
most likely to track.  Its result is what decides whether the softer Pitch and
Yaw should be commanded to move at all.

### 5. Production firmware versus bench firmware - EXACT DISTINCTION

| | Production | Bench, today | Bench, after the gate change |
|---|---|---|---|
| Configure | `./waf configure --board CubeOrangePlus` | `... --define PNU_GIMBAL_BENCH_MOVE=1` | same, plus the reviewed edit |
| `PNU_GIMBAL_BENCH_MOVE` | 0 | 1 | 1 |
| `PNU_GIMBAL_BENCH_OUTPUT` | 0 | **0 on any hardware board** | 1 |
| Trajectory source | absent from the binary | present, runs, reports | present, runs, reports |
| Commanded angle | session zero | **session zero - unchanged** | the sinusoid |
| Flash | 1 757 680 | 1 759 516 | to be measured |

Three properties hold **today** and are what keep the gate shut:

1. `PNU_GIMBAL_BENCH_OUTPUT` is **derived**, never accepted from the build -
   defining it externally is an `#error`, so no waf flag, define or board-file
   edit authorises output.
2. It is ANDed with `CONFIG_HAL_BOARD == HAL_BOARD_SITL`, with a second `#error`
   if that arithmetic ever lets a non-SITL board reach 1.
3. Confirmed by inspection of the built binaries: the authorisation string is
   **absent from both CubeOrangePlus images**, because the gate folds to a
   compile-time constant false.

**The remaining software change is therefore exactly one thing** - making
`PNU_GIMBAL_BENCH_OUTPUT` reachable on CubeOrangePlus - and it is the only
change that can authorise physical movement.  It is deliberately not a flag.

Removal after the test is in the header: unset the macro, or delete the file and
the four `#if PNU_GIMBAL_BENCH_MOVE` blocks in `AP_PNUGimbal_Backend.cpp`.  The
bench firmware is replaced by the normal firmware when the test is done.

### What is NOT on this list

Not prerequisites for the first run, and nothing here proposes changing them:
hardware-validated supervision thresholds (the first run is how they are
obtained), `GIMBAL-007` mechanical calibration, `GIMBAL-011` reference validity,
`GIMBAL-001a`, Yaw feedback timing, SAR `ATT_FRESH`, thermal qualification, and
`S3` / `S12`, which remain **NOT RUN**.

### Order

Items 1, 2 and 3 are independent and can proceed in parallel; 4 and 5 are one
reviewed change and come last, after the first three are resolved.  **Opening
the gate is a separate decision and is not implied by completing this list.**

---

## 16. First Roll-only hardware run - 2026-12-16, A DRY RUN

`01_S1_RollOnly.bin`, firmware `V5.1.31` githash `56669cc4`.  **Operator-supplied
and independently analysed; no BIN file was read here.**  Full record in
`ISSUES.md` A25.

**The gate was closed, so no sinusoid was commanded and none was performed.**
`GIMB.Cmd` was exactly 0.0 on all 24,495 `C2B_READY` records and there were
**zero `St = 10` records** - both by construction, not by luck, and both are the
designed signature of a closed gate.  Position RMS 0.012-0.013 deg and worst
excursion 0.041-0.049 deg are stationary-hold figures.

**What it verified:** the C2-B state machine, profile generator, sequencer,
settling verdict, reporting and supervision all ran on real hardware against
three real drives for the first time, and the output stage transmitted zero.
Profile timing matched to **6 ms** - 33.410 s measured against 33.4159 s
predicted.  The Roll-only variant announced `x1`, ran one slot, and did not
start Yaw or Pitch.

**What it did not touch:** tracking performance, phase lag, overshoot, settling
under load, thermal behaviour under movement, and the 1.0 deg tracking bound.
`GIMBAL-006` is untouched.  **A completed dry run is not evidence that movement
is safe.**

### The five prerequisites after this run

| # | Prerequisite | Status |
|---|---|---|
| 1 | Torque / stall protection | **OPEN, unchanged** - `GIMBAL-006` |
| 2 | Clearance - sweep, unexpected-motion, release | **NOT ESTABLISHED, unchanged** |
| 3 | Support after all-axis DISABLE | **NOT CONFIRMED, unchanged** |
| 4 | Roll-only preliminary profile | **DONE, and now exercised on hardware** |
| 5 | Gate | **CLOSED** - the one remaining software change |

**Only item 4 moved.**  The dry run cannot advance 1, 2 or 3: none of them is a
software question, and a run in which nothing moved produces no evidence about
torque, clearance or release behaviour.

### Two things this run added that are worth carrying

**`TRot` is unusable.**  The drives transmitted `0x00` in byte 7 on every record
on all three axes.  The decode is not in doubt.  **This is not a validated
winding temperature and must not be recorded as one** - what is established is
only that the field carries zero.  `TMos` at 27-31 C is plausible, with Yaw
consistently 2-3 C warmer, but 164 s of stationary holding characterises
nothing about movement.  Finding this out is precisely why `GTMP` was added.

**Yaw's feedback deficit reproduced**: 91.52 % response and a 100.027 ms worst
gap, against P4's 89.78 % and 110.009 ms.  Third independent observation, still
unexplained.  It bears on the settling rule, which clears its dwell above the
50 ms freshness bound - **Yaw may report `settling unverified` while sitting
mechanically still**, a finding about the link rather than the mechanism.

### A property of closed-gate dry runs

`axis_moving[]` is set from the profile phase **without consulting the gate**, so
Roll was supervised as a moving axis - 1.0 deg with a 200 ms dwell - while
commanded to hold at zero.  It cost nothing here (worst excursion 0.04091 deg,
24x below even the 0.5 deg hold rule), but **a long dry run should not be read as
evidence of stationary-grade supervision.**  No change made: the behaviour is
correct for the open-gate case it was written for.

> **A DRY RUN IS UNAFFECTED BY THE 2026-12-17 BOUND CHANGE.** The wider 3.0 deg bound
> was briefly selected by the profile phase, which would have applied it to a dry run's
> nominally-moving axis; that was corrected the same day. It is now selected by
> `_state == State::C2B_MOVING`, a state a dry run never enters because its output gate
> is shut, so **every axis of a dry run is supervised at 1.0 deg exactly as before.**
> The caveat above still stands on its own terms: read a dry run for sequencing, timing
> and reporting rather than as stationary-grade supervision.

---

## 17. Final physical-test readiness - the three remaining items

**Scope: the Roll-only preliminary run and nothing else.**  Roll, one cycle,
`SLEW 2`, `PVEL 5`, existing gains and supervision, **24.21 s** of profile
(22.214 s of trajectory plus the 2 s settle; it was 33.41 s on the centred sine
this replaces - see section 19).
Software preparation is complete and closed.  What follows is the minimum
practical evidence for the three physical items - deliberately scoped to this
test, not to general operation.

**Nothing in this section requires `GIMBAL-007`, `GIMBAL-010`, `GIMBAL-011`,
`GIMBAL-001a`, Yaw feedback timing, SAR `ATT_FRESH`, thermal qualification or
`S3`/`S12` to be resolved first.**  None of them bears on whether one supported
axis may be swept 10 deg at 2 deg/s with a human on the disconnect.

### 17.0 What this hardware has already survived - existing evidence, not a new test

On **2026-12-14** (A11, A13), with **`PVEL = 5`** - the same ceiling proposed
here - Roll and Pitch each travelled roughly **30 deg** from their targets into
their mechanical stops, against a position command that never changed.  **It
happened twice that day.**  The operator removed motor power.  The next day the
same three drives, with the same gains, passed P4 and held within **0.05 deg**
for 53.4 s, then for 1812 s.

Read carefully, that is useful and limited:

- **It bounds the CONSEQUENCE of the worst-case unexpected-motion event for this
  test**, because that event has already occurred on this hardware at this
  `PVEL`, and the machine afterwards performed to 0.05 deg.
- **The proposed test is less severe than what already happened**: one axis
  rather than two, 10 deg commanded rather than 30 deg uncommanded, and a
  commanded rate of 2 deg/s against the same 5 deg/s ceiling.
- **It is NOT protection and does NOT close `GIMBAL-006`.**  It bounds one
  outcome, not torque.  No instrumentation recorded the contact.  No damage
  assessment was ever made - "survived" is inferred from P4 passing, not from an
  inspection.  Two events are not a fatigue basis, and stop contact accumulates.

### 17.1 Mechanical clearance and interference - all three axes

| What | Axis | Method | Pass condition |
|---|---|---|---|
| **Sweep clearance** | **Roll only** | unpowered, from the startup pose, angle available each direction **without contacting a stop** | **>= 10 deg each way, plus margin** |
| **Interference survey** | **all three** | visual and by hand, unpowered: what is hit FIRST in each direction - the stop, or a cable, connector, payload corner, or the support fixture | the **stop** is the first thing reached on every axis |
| **Cable and loom** | **all three** | walk Roll by hand through its intended range | no bind, stretch, snag or connector strain anywhere in it |

**Why Pitch and Yaw are in this table even though neither is commanded.**  They
are powered and actively held for the whole run, and `GIMBAL-001` exists
precisely because two axes once travelled 30 deg while the FC commanded nothing.
For them the question is not sweep clearance but **what an unexpected excursion
reaches first.**  If that is the mechanical stop, the consequence is the already
observed one; if it is a connector or the payload, it is not.

**On margin.**  The commanded 10 deg is a floor, not a bound: overshoot is
unmeasured, the tracking error at the fault transition has no established upper
bound, and a reference error is limited only by the stop.  **No specific margin
is prescribed here** - it is a mechanical judgement against the installed
geometry.  What matters is that whatever Roll reaches at the extreme is
understood, and that the first thing it can reach is a stop and not a cable.

`PMAX` is not a factor at this amplitude: 1.2 rad is **68.75 deg** against a
10 deg sweep, so the A11 `N6` saturation question stays untouched.

### 17.2 Mechanical safety after simultaneous DISABLE and power removal

**This needs no firmware, no CAN and no power.**  A fault disables all three
drives at once and the independent disconnect does the same thing, so both are
one test:

1. Motor power **off**, gimbal on its support.
2. Place **Roll by hand at +10 deg**, release, observe.  Repeat at **-10 deg**.
3. Place **Pitch and Yaw at their held position** (zero), release, observe.
4. For each: does it hold, drift, or fall?  How far and how fast?  Does it reach
   a stop?  Does anything contact?

**Pass condition: nothing reaches anything that is not a mechanical stop, and the
support catches whatever moves.**  Record what the unpowered detent torque
actually does - if cogging holds the axes, that is part of the answer and worth
having written down.

Then confirm, once, before the run:

- the **independent motor-power disconnect** is reachable from where the operator
  will stand, and cuts motor power **while leaving the FC running** - the P4
  termination procedure already relies on exactly this;
- the support is positioned for an axis released **anywhere in the sweep**, not
  only at zero;
- the travel envelope is clear of hands and instruments for the whole 24.21 s.

**This is also how the run ends.**  `GIMBAL-010` is open: there is no operator
shutdown from a healthy RUN, so the exit is removing motor power with the FC
still running.  **Provoking a FAULT to end a good run remains forbidden.**

### 17.3 Protection appropriate to a low-speed, single-axis, 33 s test

**A current-limited supply is the only independently verifiable protection
practically available, and it is a bound on SUSTAINED EFFORT, not a torque
limiter.**  That is the honest description, and it is proportionate to the
hazard this particular test presents - an axis pushing against something it
cannot move, for as long as nobody intervenes.

Minimum practical evidence, in order:

1. **Verify the supply's current limit actually acts** - that it enters constant
   current rather than tripping off or sagging - as a bench check on the supply
   alone, **before** it is connected to the gimbal.  A limit nobody has seen work
   is not protection.
2. **Measure the holding current** of all three drives at the stationary hold on
   power-up, which every boot already produces.  This is the baseline.
3. **Set the limit from that measurement**, with enough headroom for the sweep
   not to trip it, and record the value set.
4. **Write the abort rule before power-on** - what the operator watches, what
   makes them pull the disconnect, and who calls it.  This project already
   specified exactly that discipline for the A15/A16 diagnostic; it applies here.

What the limit does **not** give, stated so nobody over-reads it:

- **Not a per-axis bound** if all three drives share one rail - it bounds total
  current.  For this test the other two axes are merely holding, so the
  distinction is weak, but it is not zero.
- **Not an instantaneous bound.**  Supply capacitance and drive-side energy
  storage sit between the limit and the winding.  It bounds sustained effort.
- **Not a verified torque.**  Converting current to torque needs `Kt`.  From the
  2026-12-16 readback, `1.5 * NPP * flux_linkage` = `1.5 * 14 * 0.01653106`
  gives **about 0.347 N.m/A** - a plausible estimate from numbers whose
  definitions are **unconfirmed**, and a hypothesis, not a constant.  For scale,
  if it held, P4's peak reported torque of 0.012210 N.m is about **0.035 A**, and
  the `TMAX` encoding range of 10 N.m would be about **28.8 A** - which is one
  more reason `TMAX` is not a limit.

**`GIMBAL-006` stays OPEN.**  None of the above establishes continuous torque
limiting.  It establishes a bounded, instrumented, attended condition for one
33-second single-axis test, which is a different and much smaller claim.

### 17.4 The gate, afterwards

The next software change is the separate, explicit hardware-output
authorisation, made only after the three items above are established and
reviewed.  When it is approved: **clean build** - not incremental - and preserve
the configure line, git hash, binary and **SHA-256** together with the test
record.  An incremental build has already produced a stale binary that reported
success in this project; a test whose firmware provenance is uncertain settles
nothing.

**Until then the gate stays closed.**

---

## 18. Roll powered dynamic results - nine runs, 2026-12-16

**PROVENANCE: hardware logs externally analysed; extracted results supplied by the
operator. The original BIN files were not supplied to Claude and were not reprocessed
here.** Firmware `PNU_OFP V5.1.31`, githash `a9c6bf698c`, CubeOrangePlus, Roll-only
hardware bench build. One dry run preceded these and **is not counted as a powered test.**

Common parameters: `GMOV 1`, `GRUN 1`, `GZRO 1`, `GDLY 14000`, `MVENV 12`, `PMAX 1.2`,
`VMAX 3.0`, `TMAX 10.0`, `MODE 1`, `HOME 0`, `MNT1_TYPE 0`. Only `SLEW` and `PVEL` changed
between runs.

### 18.1 Tracking

| `SLEW` | `PVEL` | runs | mean RMS | worst peak | mean lag |
|---|---|---|---|---|---|
| 2 | 5 | 1 | 0.0514 | 0.2014 | 34.67 ms |
| 5 | 10 | 2 | 0.1238 | 0.3124 | 34.50 ms |
| 10 | 20 | 2 | 0.2438 | 0.5410 | 34.14 ms |
| 20 | 30 | 2 | 0.4919 | 0.9174 | 34.47 ms |
| 30 | 40 | 2 | 0.7374 | **1.3738** | 34.46 ms |

Degrees. **All nine completed the full cycle, entered and left `C2B_MOVING`, returned to
zero, passed settling, did not restart, and produced NO FAULT.** Pitch and Yaw `GIMB.Cmd`
were exactly zero in every logged record.

**The lag is flat at about 34.4 ms across a 15x range of rate, and RMS error is
proportional to `SLEW`** - together, `RMS ~= SLEW * 0.0345 / sqrt(2)`.

> **That is an empirical description of the tested response and NOT an identified physical
> model.** The 34.4 ms is a fitted equivalent lag: it is **not** a measured CAN transport
> delay and **not** an identified motor time constant. Fitted amplitude stayed close to
> 10 deg at every rate, 30 deg/s included, and the repeats at 5, 10, 20 and 30 were
> closely reproducible.

**The real Roll drive outperformed the first-order SITL plant substantially** - SITL faulted
at 10, 20 and 30 deg/s and the hardware did not. **Do not retune the fake gimbal to match
this without a separate modelling task**; a simulator tuned to one axis's measured answer
stops being an independent check on the next.

### 18.2 Stopping

Maximum deviation immediately after trajectory termination: **0.0808** (SLEW 2), 0.1605 /
0.1605 (5), 0.2801 / 0.3200 (10), 0.3389 / 0.4795 (20), **0.9180 / 0.5382** (30) deg.
All passed the verified-settling criterion. Test 09 around termination:

| ms | Roll |
|---|---|
| -20 | -1.4552 |
| 0 | -0.9180 |
| +20 | -0.2591 |
| +40 | +0.0388 |
| +60 | +0.0178 |

**No large or sustained post-stop oscillation.** This does **not** establish the
continuous-time peak between 50 Hz samples.

**The 30 deg/s runs exceeded the provisional 1.0 deg tracking threshold transiently and
still completed without FAULT**, because the excursion was short: in test 09 the longest
consecutive run **of 50 Hz GIMB records** above 1 deg spanned about **80 ms**, against the
200 ms dwell.

> **That 80 ms is measured from consecutive logged records. It is NOT an independently
> reconstructed duration from every 100 Hz supervision sample** - supervision ran at twice
> the rate the log captured, so the per-tick history is not in the log at all. What the
> result establishes is that **it is consistent with the 200 ms dwell policy**, which is
> why no fault occurred.

**The criteria are NOT being changed because a transient exceeded them** - that is what the
dwell is for.

### 18.3 Structural flexibility - operator-observed

The operator saw apparent Pitch movement during the first 30 deg/s Roll run, examined the
assembly, repeated the test, and identified **flexible portions of the mechanical structure**
as the source. The operator's assessment is that Roll reaction torque can deform the
structure transiently and so excite cross-axis response, more at higher rates.

**Recorded as an operator mechanical finding. Deflection, stiffness, natural frequency and
cross-axis transfer functions have NOT been quantitatively measured.**

> **What the encoder can and cannot see, stated precisely.** It measures RELATIVE MOTOR
> ANGLE. It cannot independently observe structural deformation **outside its measurement
> reference, including movement of the supporting reference structure itself** - deflection
> there changes where the payload points without changing the measured angle. That is a
> limit of what the measurement is, not a claim that the encoder registers no structural
> effect whatever. **The operator observed structural flexibility; its magnitude and
> dynamic characteristics were not measured.** This is the distinction that will decide
> attitude stabilisation and SAR pointing accuracy.

**First 30 deg/s run (09)** - Pitch and Yaw commands exactly zero; **Pitch feedback frozen at
+0.024131 deg for 22.24 s while its frame count kept advancing**; Pitch reported torque rose
approximately linearly to **-0.2711 N.m**, beginning *before* Roll moved and continuing
*after* Roll stopped; Yaw peak deviation 0.0871 deg; one Yaw oscillation warning.

**Repeated 30 deg/s run (10)** - Pitch feedback varied normally; Pitch torque stayed within
+/-0.00244 N.m, **a factor of about 111 smaller**; no oscillation warning; no FAULT.

| phase | Pitch RMS | Pitch peak | Yaw RMS | Yaw peak |
|---|---|---|---|---|
| HOLD | 0.0128 | 0.0262 | 0.0114 | 0.0220 |
| MOVING | 0.0143 | 0.0262 | **0.0306** | **0.0871** |
| SETTLING | 0.0125 | 0.0262 | 0.0283 | 0.0661 |
| POST-TEST | 0.0125 | 0.0262 | 0.0114 | 0.0451 |

One-cycle fits at the 0.4775 Hz Roll excitation: Roll **10.0204**, Pitch **0.00205**, Yaw
**0.00633** deg. **One-cycle fits, not identified cross-axis transfer functions.**

**What this does and does not settle.** No sustained Pitch motor oscillation; no sustained
Yaw oscillation in the repeat; small transient Yaw disturbance remains; the observed motion
is consistent with structural flexibility rather than commanded Pitch movement. But the
**frozen feedback with an advancing frame count, and a torque ramp bracketing Roll's motion
on both sides, is an unresolved intermittent observation** - it is neither a proven
structural effect nor proven integral windup. **A successful repeat does not erase an
anomaly; it only establishes that it is intermittent.**

### 18.4 What is still not established

Yaw and Pitch dynamic performance are **unmeasured**. `GIMBAL-006` is untouched: **successful
Roll movement establishes no continuous torque or stall protection** - nine runs that never
met an obstruction say nothing about the case where one is met. Production flight readiness
is **not** established.

---

## 19. The offset cosine and the moving-axis tracking bound - 2026-12-17

**Why.** During Yaw gain tuning a trial at `SLEW 5` / `PVEL 10` faulted 0.44 s into the
movement on `C2B tracking error`, reported error -1.23 deg, and **all three drives were
disabled.** The same gain set had completed at `SLEW 2`. Yaw's equivalent lag at those
gains is about **325 ms**.

**The fault was the threshold measuring the lag, not detecting a defect.** For an
equivalent lag `tau`, a sine of peak rate `v` produces a tracking error of about
`tau*v`, rising as `tau*v*(1 - exp(-t/tau))` from rest. At `tau = 325 ms` and the old
waveform's peak rate of `SLEW`:

| | predicted | observed |
|---|---|---|
| error crosses 1.0 deg | 0.311 s | - |
| **+ 200 ms dwell -> FAULT** | **0.511 s** | **0.44 s** |
| **error at 0.44 s** | **1.205 deg** | **-1.23 deg** |

The same model reproduces the nine Roll hardware runs' RMS to within 1-6 % across a 15x
range of rate. **A 325 ms lag at `SLEW 5` could not have done anything else.**

### 19.1 Two changes, and what each is for

**The waveform**, `theta(t) = DIR*5*(1 - cos(2*pi*t/T))`, `T = 2*pi*sqrt(50)/SLEW`.

Peak rate falls to `0.7071*SLEW` while **peak acceleration is held at `SLEW^2/10`,
identical to the old waveform at the same setting** - acceleration is what the position
loop must find torque for, so it is the quantity worth holding fixed. The sweep is 29 %
quicker and 29 % gentler in rate.

**It is stationary at both ends**, which is the larger change. The centred sine was at
its fastest wherever it was at zero, so every profile started at full commanded rate and
ended with a step from `SLEW` to nothing - the source of the stopping transient measured
on Roll at up to 0.918 deg.

**The tracking bound**, split into two constants. It was **one** constant applied to all
three axes alike, so raising it for tuning would have raised the held axes' bound too.
Now: **moving axis 3.0 deg, held axis 1.0 deg unchanged, dwell 200 ms unchanged for
both.**

The 3.0 deg bound applies **only while a trajectory is actually executing on that axis**
- selected by `_state == State::C2B_MOVING`, which is reachable only on a build whose
output gate is open. Everything else keeps 1.0 deg:

| situation | tracking bound |
|---|---|
| **dry run**, whatever the profile is doing | **1.0 deg** |
| powered, executing trajectory, **active axis** | **3.0 deg** |
| powered, executing trajectory, other two axes | 1.0 deg |
| powered, **settle window** | 1.0 deg |
| READY before and after the sequence | 1.0 deg |
| production build | 1.0 deg (C2-B not entered at all) |

It reads the **state**, not the commanded rate, so the allowance does not evaporate at the
trajectory's momentarily-stationary reversal - which is where a lagging axis is furthest
behind. A change of bound **re-arms the 200 ms dwell** rather than inheriting it.

> **3.0 deg is an authorised bench tuning bound. It is not a tracking acceptance
> criterion.** A trial that merely avoids faulting has not thereby tracked well. Record
> measured RMS and peak error whatever the verdict.

Nothing else moved: stationary displacement 0.5 deg, wrong-way 0.25 deg, overrun
0.5 deg, measured envelope `MVENV + 0.5`, freshness 50 ms, oscillation, the C2-A
watchdog, and **the settling interlock at 0.5 deg with a continuous 200 ms dwell** are
all exactly as they were.

### 19.2 SITL, five rates, three axes, `MVENV 12`, `PMAX 12.5`

| `SLEW` | `PVEL` | Outcome | per-axis window vs 2T | err RMS R/P/Y | err peak R/P/Y | lag |
|---|---|---|---|---|---|---|
| **2** | 5 | **COMPLETE**, all 3 settled | 44.44 / 44.64 / 44.45 vs 44.429 | 0.114 / 0.115 / 0.115 | 0.250 / 0.226 / 0.298 | 110 ms |
| **5** | 10 | **COMPLETE**, all 3 settled | 17.80 / 17.78 / 17.84 vs 17.772 | 0.286 / 0.286 / 0.287 | 0.524 / 0.580 / 0.607 | 110 ms |
| **10** | 20 | **COMPLETE**, all 3 settled | 8.87 / 8.88 / 8.87 vs 8.886 | 0.563 / 0.572 / 0.584 | 1.166 / 1.011 / 1.533 | 110 ms |
| **20** | 30 | **COMPLETE**, all 3 settled | 4.42 / 4.43 / 4.43 vs 4.443 | 1.102 / 1.108 / 1.099 | 1.890 / 1.837 / 1.851 | 110 ms |
| **30** | 40 | **INTERRUPTED** - `roll overran, err -0.75 deg`, 0.739 s in | 0.73 of 1.481 | *1.596* | *2.316* | *80* |

Against the same five rates on the old waveform (A24.11): `SLEW 2` RMS 0.150/0.155/0.155,
`SLEW 5` RMS 0.376/0.384/0.384, and **10, 20 and 30 all interrupted by the 1.0 deg
tracking rule** at 6.34 s, 0.25 s and 0.24 s. The new waveform's RMS is about **25 %
lower at the same `SLEW`** on the same plant - the 0.7071 rate factor acting on an
unchanged lag.

**The stopping transient is gone.** Maximum measured excursion after the command reached
zero, every axis, every window from +0.1 s to +2.0 s, at both `SLEW 2` and `SLEW 5`:
**0.0109 deg**, which is the resting noise floor. The last nonzero command before the
snap to zero was 0.00000-0.00069 deg.

**Only the selected axis moved.** Measured excursion of an axis while its own command was
exactly zero: 0.0109 deg at `SLEW 2` and `5`, 0.0984 at `10`, 0.4044 at `20`.

**Waveform fit.** Residual of the emitted samples against `5*(1-cos(w*t))` with the
theoretical `w`: RMS 0.006-0.125 deg on a 10 deg sweep. Rising crossings of half
amplitude: **2 per axis**, the configured cycle count, at every rate.

> **Discrete sampling, measured not assumed.** The per-axis command interval in SITL is
> **bimodal - about 6-7 ms and 12-13 ms, mean 10.36 ms** - so a single-tick difference
> divided by its own timestamp gap reads anywhere from half to double the true rate, and
> **peak commanded velocity and acceleration cannot be measured from the capture.**
> Windowed over 0.5 s the peak rate comes out 1.01-1.20x theory, the spread being
> timestamp jitter. The exact verification is in the unit tests, where the clock is
> exact: `B1a` holds peak acceleration to 1e-4 of `SLEW^2/10` at six rates, and `B2`
> holds the generated peak rate to 2 % of `0.7071*SLEW` at five.

### 19.3 The `SLEW 30` interruption is the overrun rule working, not a false positive

`C2B roll overran, err -0.75 deg` fired at **t = 0.739 s = T/2**, the command peak.

A lagging axis is behind a *rising* command, and the overrun branch for a rising command
asks whether the measurement is **past** it - it is not, so nothing fires on the way up.
The rule can only fire after the command **reverses**. And **lag alone does not survive a
reversal**: the error is proportional to command velocity, which goes to zero at the
turning point, so a purely lagging axis has caught up by the time the command turns. What
remains there is the **acceleration**-following residual, about `tau^2 * alpha`:

| `SLEW` | `alpha` | `tau^2*alpha` at 110 ms | vs 0.5 deg | SITL observed at the turn |
|---:|---:|---:|---|---|
| 10 | 10 | 0.121 | ok | - |
| 20 | 40 | **0.484** | ok, barely | -0.34 to -0.41 |
| 30 | 90 | **1.089** | **OVERRUN** | **-0.85** |

**So the overrun rule bounds `tau^2*alpha < 0.5 deg`, and that is the binding constraint
on every axis - not the tracking bound.**

| axis | `tau` | overrun ceiling | tracking ceiling at 3.0 deg | binds first |
|---|---|---|---|---|
| Roll, hardware | 34.4 ms | `SLEW` **65** | `SLEW` 123 | overrun, far above the ladder |
| SITL plant | 110 ms | `SLEW` **20.3** | `SLEW` 38.6 | overrun - and 30 duly failed |
| Yaw, hardware at the tuning gains | 325 ms | `SLEW` **6.9** | `SLEW` 13.1 | **overrun** |

> **Raising the tracking bound to 3.0 does NOT open the ladder to `SLEW 10` for Yaw.**
> The tracking arithmetic alone says 13; the overrun rule says **6.9**, so at those gains
> `SLEW 5` is the top of Yaw's ladder and the next rung needs **less lag**, not a wider
> bound. `tau^2*alpha` is a first-order-plant estimate, checkable against the measured
> error at the turning point - it is not an identified model of these drives.

This also answers the obvious worry about widening a bound: **the 3.0 deg tracking rule
is not the only thing standing between a badly-following axis and a completed run.** An
independent rule, untouched by this change, binds first on all three axes.

### 19.4 `GMOV = 0` regression, in the same binary

`STANDBY -> INIT -> ALIGN -> HOLD -> RUN`, and it stops at RUN. **Zero** C2-B or bench
statustexts. **11519 Pos-Vel commands, every one at `p_des` exactly 0.0**; 9 universals,
being CLEAR, ENABLE and SET_ZERO per axis; measured excursion 0.0109 deg. The C2-A path
is unchanged by a binary that contains the whole bench facility.

### 19.5 What this does not establish

**No hardware has run this waveform.** Every number in 19.2 and 19.3 is a simulated
first-order plant that is **not** these drives - it lags 110 ms where Roll lags 34. The
hardware predictions in 19.3 are arithmetic from the measured Roll and Yaw lags, not
measurements. `GIMBAL-006` is untouched: **nothing here establishes a continuous torque
or stall limit**, and a wider tracking bound permits a larger position error, which a
position loop converts into a larger torque demand. The 3.0 deg bound is authorised for
supervised bench tuning and is not an acceptance criterion.
