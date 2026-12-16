# C2-B first powered bench movement - readiness checklist

**2026-12-16, revised.** The `VMAX` analysis in the first draft was **wrong and is withdrawn** -
see section 3. Roll's missing start message is **fixed**.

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

| | |
|---|---|
| Amplitude | **+/-10 deg**, fixed in `AP_PNUGimbal_BenchMove.h`, not a parameter |
| Cycles | **2** per axis |
| Order | **Roll -> Yaw -> Pitch**, one axis at a time, the other two held at zero |
| `SLEW` | **2 deg/s** -> `T = 2*pi*A/SLEW` = **31.4159 s**, per axis **62.83 s** |
| `PVEL` | **5 deg/s** candidate - see section 3, it is not free of constraints |
| Inter-axis | **2000 ms** stationary settle, fixed, not a parameter |
| Sequence | 3 x (62.83 + 2.00) = **194.50 s** of C2-B, plus **~14.2 s** pre-RUN at `GDLY 12000` |
| End state | all three axes stationary at the session-local zero, `C2B_READY`, no restart |

Peak commanded rate is `SLEW` itself, by construction of `T`. Mean absolute rate is
`2*SLEW/pi` = **1.27 deg/s**.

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
| `CAN_D1_PNU_GDLY` | 12000 | ~14.2 s to RUN |
| `CAN_D1_PNU_GPRB` | 1 | |
| `CAN_D1_PNU_MRLL` / `MPIT` / `MYAW` | 30 / 30 / 20 | mechanical limits - **they only warn** |
| `CAN_D1_PNU_SLEW` | **2.0** | **TEST** |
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

`PVEL` must stay **above** `SLEW`, or the motor becomes the binding limit and lags the command
with no symptom the FC can see. At `SLEW = 2` the candidate `PVEL = 5` gives 2.5x headroom.
**Neither is a verified physical shaft-speed bound.**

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
 12.4   STANDBY -> INIT (startup delay elapsed)
 12.4   C2 startup probe, 5 answers over 500 ms per axis
 12.4   C2 holds the measured angle 1000 ms, no mount targets
 12.4   C2 <axis>: CLEAR+ENABLE requested          x3
 12.4   C2 <axis> detected st 0x1 pos ... verifying x3
 13.0   C2 <axis> VERIFIED nn answers in nnn ms     x3
 13.0   C2 all axes verified in nnn ms
 13.0   PNU_HOME=0, zero not found - limits are relative      (WARN)
 13.0   position UNCALIBRATED, stops not protected            (WARN)
 13.0   INIT -> ALIGN (all axes enabled, homing skipped)
 13.0   C2 GZRO set - ZEROING ALL 3 DRIVES NOW                (WARN)
 13.0   C2 set GZRO 0 or every boot re-zeroes                 (WARN)
 13.0   C2 tol 0.5 deg, window 1000 ms
 13.0   C2 zero <axis> req / sent / post / confirmed          x3 each
 13.1   C2 all 3 axes zero-confirmed
 13.1   C2B session reference set, envelope 12.0 deg
 13.1   C2B BENCH BUILD - nonzero commands are authorised     (WARN)
 13.1   ALIGN -> HOLD (zero-confirmed, holding 0.0 deg)
 13.1   C2 speed limit opening to 5.0 deg/s, target 0.0 deg
 13.1   C2 hold 1000 ms at r0.0 p0.0 y0.0 deg, PVEL 5.0 deg/s
 14.2   C2 hold <axis> tx/rx, gap, age, final, max            x3
 14.2   HOLD -> RUN (initial hold complete)
 14.2   RUN -> C2B_READY (C2B reference valid)
 14.2   C2B bench sine A=10 deg x2, SLEW 2, T 31.42 s
 14.2   C2B bench PVEL 5, MVENV 12, order roll-yaw-pitch
 14.2   C2B bench roll start
 14.2   C2B_READY -> C2B_MOVING (C2B trajectory start)
 77.0   C2B_MOVING -> C2B_READY (C2B trajectory complete)
 79.0   C2B bench roll profile complete, settled|NOT settled at zero
 79.0   C2B bench yaw start
 79.0   C2B_READY -> C2B_MOVING (C2B trajectory start)
141.9   C2B_MOVING -> C2B_READY (C2B trajectory complete)
143.9   C2B bench yaw profile complete, ... at zero
143.9   C2B bench pitch start
143.9   C2B_READY -> C2B_MOVING (C2B trajectory start)
206.7   C2B_MOVING -> C2B_READY (C2B trajectory complete)
208.7   C2B bench pitch profile complete, ... at zero
208.7   C2B bench sequence complete, all axes holding zero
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
| 1 | **2** | 5 | 31.416 s | 62.83 s | **194.5 s** | section 9 resolved; Roll-only first, section 11 |
| 2 | 5 | 10 | 12.566 s | 25.13 s | 81.4 s | step 1 complete on all three axes, peak tracking error **and its margin to 1.0 deg** measured and accepted |
| 3 | 10 | 20 | 6.283 s | 12.57 s | 43.7 s | step 2 as above, **and** the measured error has been shown to scale no worse than linearly with rate |
| 4 | 20 | 30 | 3.142 s | 6.28 s | 24.8 s | step 3 as above; **thermal behaviour observed**, which nothing has yet measured |
| 5 | 30 | 40 | 2.094 s | 4.19 s | 18.6 s | step 4 as above |

**`PVEL` must stay above `SLEW`.** Below it the motor becomes the binding limit and lags the
command with no symptom the FC can see.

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
| Tracking error | **1.0 deg sustained 200 ms** | **FAULT** |
| Stationary displacement, C2-B | 0.5 deg from the approved target, no dwell | **FAULT** |
| Wrong-way | 0.25 deg against a moving command, with error increasing | **FAULT** |
| Overrun | 0.5 deg past the requested angle | **FAULT** |
| Measured envelope | `MVENV + 0.5 deg` | **FAULT** |
| Feedback staleness | 50 ms | warning |
| Oscillation | 4 reversals in 2 s outside 0.05 deg | warning |
| Effort / stall | - | **not connected to anything** |

> **The tracking rule is the one that decides whether this test completes.** Pitch and Yaw
> carry a position KP of 8.04 and have never tracked a moving command. If either lags more than
> 1.0 deg for 200 ms, the session faults - and a C2-B fault **disables all three drives**.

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

1. **Confirm `VMAX = 3.0` on the FC and the matching range in each drive.** Not for the
   commanded speed limit - that is float32 and `VMAX` does not touch it - but because reported
   velocity is decoded against it, and `GIMB.Vel` is one of the few windows into what the drive
   thinks it is doing.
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

## 12. Advancing the requirements without moving anything

Four of the five open items in section 9 need a decision or a measurement from the operator.
**One of them can be advanced right now by reading the drives**, and that same session would
settle a question nobody has been asking.

### 12.1 The configuration record says it is not valid for the current build

`Tools/pnu/motor_config/2026-12-15_c2a_hold_pass.md` holds the drive settings, and it says of
itself:

> **These values are NOT confirmed for the 2026-12-15 configuration.** The tuning session
> between the two dates is only reported to have changed the four gains above, but the drives
> were not re-read afterwards.

and

> **Utility export files** - none collected. Everything here is transcription.

So **the drive-side configuration that P4 actually ran under has never been read back**, the
drive firmware revision has never been read on any of the three, and the three have never been
compared with each other. The gains in section 4 of this document are what the operator
**entered**, not what has been **confirmed to be in the drives.**

### 12.2 `CAN Timeout = 0` - already recorded, and recorded more carefully

**This is not a new finding.** `ISSUES.md` A13 covers it, and refuses an assumption an earlier
draft of this section made:

> A value of 0 conventionally disables a timeout, **but that is a convention and not this
> vendor's documented behaviour**, and this project does not invent it [...] The log cannot
> settle it either: `TxF = 0` on every row means the FC never left a gap.

So **"set a nonzero CAN timeout" is not an available fix** - it assumes the setting means what
the convention says, which is the thing that is unestablished. What the readback can do is
collect the **utility's own label, units and documented behaviour** for it. That is evidence;
the convention is not.

**What holds regardless of the watchdog**, and A13 states it: a Pos-Vel frame is a **latched
setpoint, not a continuously refreshed rate.** The drive holds `p_des` after the frames stop.
An FC that has crashed, reset or lost the bus sends nothing, `queue_enable(false)` never runs,
and the axis is left at a latched target **anywhere in +/-10 deg during a C2-B sweep**, with
nothing watching. No FC-side protection covers it, because every FC-side protection needs the
FC.

**This bears on `GIMBAL-006` without closing any part of it**, and it is the reason section 9.2
option 3 matters: an arrest that retains torque and an abort that drops it behave differently
here, and neither is confirmed on these drives.

### 12.3 What the drives already have, and what it is worth

From the same record, read 2026-12-14 and **not re-confirmed**:

| Setting | Value | What it is, and is not |
|---|---|---|
| `Overcurrent` | **0.8** | **semantics unexplained** - trip or continuous limit, and in what units, is unknown. **Not usable as a torque bound until that is established** |
| `OT` | **100** | an over-temperature protection setting. **A recorded number, not a characterised behaviour** |
| `UV` / `OV` | 15 / 32 | under/over voltage |
| `SpeedLimit` | 53.46648 | the drive's own limiter, far above any `PVEL` in use, so it will not bind |
| `Acc` / `Dec` | 2 / -2 | the drive has acceleration limits; units unknown |
| `CurrentBW` | 1000 | |

**`OT = 100` does not establish a maximum stall duration, and an earlier draft of this section
said it did.** It is a recorded setting, and that is all that is known about it:

- **the thermal response is unverified** - how fast temperature rises under a stall, at what
  current, from what starting point;
- **the measurement location is unknown** - winding, case, board or estimate, and a sensor far
  from the heat reaches 100 long after the winding does, if it reaches it at all;
- **the protection behaviour is unverified** - trip, fold back, warn or latch, and whether it
  recovers;
- **the rise rate is unmeasured**, so the time from stall to protection is not bounded in
  either direction.

So it bounds neither the **force** during a stall nor the **time** one can continue. **It does
not close any part of `GIMBAL-006`.**

`Overcurrent = 0.8` might be a continuous current limit, which **would** bear directly on
`GIMBAL-006`. Nobody knows. **The utility's own label and units are evidence that costs one
readback session to collect**, and the vendor inquiry is deferred unanswered.

### 12.4 The readback session

**No movement, no gate change, no new parameter, no new interface.** The mechanism already
exists: `CAN_D1_PNU_MAINT = 1` takes the FC completely off the bus so a PC can be connected to
a motor's UART. Leaving it **requires a reboot** by design, because the utility can change the
CAN ID, the control mode and the encoding ranges.

**What a mismatch does, stated precisely for Pos-Vel, consistent with the `VMAX` correction in
section 3.** `PMAX`, `VMAX` and `TMAX` **do not rescale the commanded fields** - position and
speed limit go out as float32 and are unaffected. A mismatch corrupts **feedback decoding**,
and therefore every supervision rule that reads decoded position, velocity or torque:

| Mismatched | Effect in Pos-Vel |
|---|---|
| `PMAX` | **decoded position** wrong - so tracking error, envelope and displacement rules all read a wrong angle |
| `VMAX` | **decoded velocity** wrong - `GIMB.Vel` only |
| `TMAX` | **decoded torque** wrong - `GIMB.Trq` only |
| `ControlMode` | **worse than rescaling** - the drive listens on a different command id, so the commands may not be acted on at all |
| CAN ID / `Master ID` | **worse than rescaling** - commands reach the wrong drive, or feedback is not matched to the axis |

### READ ONLY

**Change nothing. Command no movement. Do no zero-setting.** The session's entire purpose is to
record what is in the drives; a value altered during it destroys the baseline it was convened
to establish, and the C2-A origin on all three drives is the session-local zero the whole
architecture rests on.

> **Maintenance mode does not guarantee a mechanically safe or torque-free motor.** It takes
> the **FC** off the bus; it says nothing about what the drive does next, nor about what the
> vendor utility may energise once it is connected. **Roll and Pitch are gravity-loaded and
> only approximately counterweighted**, so an axis that loses torque moves. Keep the gimbal
> mechanically supported and motor power under the operator's independent control throughout,
> exactly as during a movement test.

**Per drive, all three, the spare fourth motor excluded:**

| # | Item | Why |
|---|---|---|
| 1 | **Firmware revision** | never read on any of the three; if they differ, nothing else transfers between them |
| 2 | **Complete exported configuration**, or screenshots if the utility cannot export | the record's own weakest point: *"none collected. Everything here is transcription"* |
| 3 | **Speed KP, Speed KI** | confirm what is actually in the drive against section 4 |
| 4 | **Position KP, Position KI** | as above - these are what P4 is believed to have run |
| 5 | **Damping Factor** | as above |
| 6 | **`Overcurrent`** - label, value, **units** and the utility's own description | the one unknown that could bear on `GIMBAL-006` |
| 7 | **`CAN Timeout`** - label, value, **units** and description | the convention that 0 disables it is **not** evidence (A13) |
| 8 | **`OT`, `UV`, `OV`** | recorded but uncharacterised; capture how the utility describes them |
| 9 | **`SpeedLimit`, `Acc`, `Dec`** - with units | `SpeedLimit` is the drive's own limiter; `Acc`/`Dec` units are unknown |
| 10 | **`CurrentBW`** | recorded without interpretation |
| 11 | **`PMAX`, `VMAX`, `TMAX`** | must match section 3, or **feedback decoding** and every supervision rule reading it are wrong |
| 12 | **`ControlMode`, `Master ID`, CAN ID** | must match section 3, or commands do not reliably reach the intended drive |

**Record per drive, not once.** The 2026-12-14 reading was reported as identical across all
three except the CAN ID; that is the claim being checked, not an assumption to carry forward.

### 12.5 What this would and would not resolve

| Item | After the readback |
|---|---|
| Drive configuration baseline | **Resolved** - the current build's actual settings, exported |
| FC/drive encoding agreement | **Resolved** - section 3 checked against the drives |
| `CAN Timeout` semantics | **Evidence collectable** - the utility's own label and units. **The convention that 0 disables it is not evidence** (A13) |
| **`GIMBAL-006`** | **STILL OPEN** unless `Overcurrent` turns out to be a documented continuous limit **and** is demonstrated. A label is not a demonstration |
| 9.2 fault-versus-warn | **Still an operator decision** |
| 9.3 gravity after disable | **Unchanged** - mechanical |
| 9.4 normal termination | **Unchanged** - no software path exists |
| 9.5 clearance | **Unchanged** - needs the measurement |

**This is the only one of the five that moves without hardware movement, an operator decision,
or a vendor reply.** It is cheap, it is **read-only**, and the configuration record asks for it
in its own words.

**It does not advance the powered test by itself.** Even with every value exported and every
label captured, `GIMBAL-006` can still be open, 9.2 is still an operator decision, and 9.3,
9.4 and 9.5 are untouched. What it removes is the state of not knowing what the drives contain
- which is a precondition for the rest, not a substitute for any of it.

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
