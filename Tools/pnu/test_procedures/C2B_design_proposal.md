# C2-B - controlled movement: design proposal

**STATUS: PLANNING ONLY. NOTHING IS IMPLEMENTED. NO PARAMETER IS ADDED. NO SOURCE IS CHANGED.**

**Reading:** `ISSUES.md` A17 (C2-A design), A20 (P4 results), A21 (blocking matrix),
`P5_temporary_mechanical_center.md` - especially section 6, the `GZRO = 0` startup trace, and
section 11, common-mode assumptions. Also `GIMBAL-006`, `GIMBAL-007`, `GIMBAL-010`.

> **C2-A is the hardware-verified stationary baseline and is not modified by this design.** C2-B is a
> **separate, explicitly gated** bench architecture built beside it. The P4 motor gains and the
> hardware-tested C2-A production baseline stay unchanged.

---

## 1. The one structural change from C2-A

**C2-A's commanded position is always zero, so every displacement is unintended by definition.** That
single fact is what lets one 2 deg threshold serve as the whole motion supervision.

**C2-B commands a changing position on purpose.** The same threshold cannot survive the change: a
legitimate 5 deg move produces 5 deg of displacement from the start point and trips it immediately.

> **The existing fixed-zero 2 deg stationary abort must NOT be reused as the general C2-B
> tracking-error criterion.** Widened enough to permit movement it stops catching runaway; left as it
> is it forbids movement. **Both are worse than no check**, because the name would still imply
> protection.
>
> **It stays for stationary holds**, where command is static and the two questions collapse into one.

## 2. Eight functions, deliberately separated

| | Function | Measured against | Exists today? |
|---|---|---|---|
| **A** | Session-local reference validity | that a zero was established this session | **partial** - `GZRO` proves it was set; nothing re-checks |
| **B** | Allowed relative command envelope | the session zero | **NO** - `enter_hold()` warns only, `.cpp:1620+` |
| **C** | Intended command generation and trajectory | the commanded path | **partial** - `advance_commanded()`, `SLEW`, RUN only |
| **D** | Tracking-error monitoring | commanded minus measured | **NO** |
| **E** | Unexpected-movement monitoring | measured motion vs commanded motion | **NO** |
| **F** | Feedback freshness and validity | staleness | **PARTIAL** - Age logged, faults on loss, no verified bound |
| **G** | Torque / stall protection | force into an obstruction | **NO** - `GIMBAL-006` |
| **H** | Normal termination and emergency abort | - | **PARTIAL** - FAULT disables; no normal shutdown, `GIMBAL-010` |

## 3. Eight conditions the supervision must tell apart

| Condition | Signature | Function |
|---|---|---|
| Intended movement following a changing command | measured follows commanded within a lag that scales with rate | C, D |
| **Movement while the command is stationary** | commanded static, measured changing | **E** |
| **Movement inconsistent with the command direction** | sign of measured rate opposes sign of commanded rate | **E** |
| Excessive tracking error | `abs(measured - commanded)` beyond bound, past a dwell | **D** |
| **Oscillation** | repeated sign reversals of tracking error, or energy at a frequency, without net progress | **separate from D** - the error magnitude can stay small while the axis buzzes |
| Unexpected or stale feedback | Age beyond bound, or no answer | **F** |
| Mechanical-range violation | command or measured beyond envelope | **B** |
| **Excessive effort with little or no measured movement** | reported torque rising while measured position does not change | **G-adjacent** - the 2026-12-14 signature. Detection only, see section 7 |

> **Oscillation needs its own detector.** A tracking-error bound is a magnitude test and an axis can
> oscillate inside it indefinitely - which is what Roll and Pitch did before the gain tuning. Sign
> reversals per window is the cheap form.
>
> **The dwell on D is not optional.** A commanded move at `SLEW` produces legitimate lag that grows
> with rate. A bound without a dwell, or tighter than the lag the chosen `SLEW` produces, faults
> every normal move. **The bound must be derived from commanded rate**, not chosen as a constant.

## 4. Common-mode sensing - correcting an earlier overstatement

**An earlier draft of this document claimed that unexpected-movement monitoring (E) would detect a
drive running away in its own reference frame. That was overstated.**

The correction matters, so it is stated plainly:

**D and E compare the command against the feedback. Both read the same feedback stream.** They detect
**inconsistency** between the two. **They cannot detect an error that both share.**

| Shared assumption | If it fails |
|---|---|
| Reported position corresponds to physical shaft position | **every displacement check is wrong together** - commanded, measured, envelope and tracking error all live in a frame that does not match reality |
| Command and feedback share an origin | the FC's view is self-consistent while the shaft sits elsewhere. **This is vendor question 7 and it is not established** |
| Reported torque corresponds to physical torque | effort-versus-motion supervision is blind |
| Reported velocity is meaningful | A20.6's 11.879 deg/s peak against `PVEL = 5.0` is unexplained |

> **Where E does work:** the 2026-12-14 event was logged - `GIMB.Pos` recorded roughly 30 deg of
> travel - so the feedback **did** report the motion. **For that failure mode E is effective**, and it
> would have caught it in the first few degrees.
>
> **Where E does not work:** a *consistent* offset between the FC's frame and physical reality. The
> FC sees a perfectly tracked move while the payload travels somewhere else. **Mechanical stops are
> in physical reality, not in the FC's frame.**
>
> **The honest consequence: no amount of FC-side monitoring establishes where the payload physically
> is.** Only external observation does. For the first powered test that is a human watching, with a
> hand on the disconnect, and a **conservative envelope sized so that being wrong is survivable.**

**P5 section 3's hand clearance sweep is the one measurement that survives this**, because it reads
the stops through the same feedback path the commands use, so a shared *constant* offset cancels. A
non-constant one still defeats it.

## 5. Five quantities that must never be collapsed

**An earlier draft of this document said C2B_READY "commands position 0". That is a latent bug**, and
it is worth stating exactly why before the state machine:

```
READY holding 0  ->  MOVING to +5 deg  ->  arrives  ->  READY
                                                         |
                                     if READY commands 0, entering READY
                                     COMMANDS A MOVE BACK TO 0.
```

**Entering a state must never itself cause motion.** The fix is to stop treating "the reference" as
one thing.

| Quantity | Changes when | Used for |
|---|---|---|
| **Session-local zero** | **once, at `GZRO` confirmation. IMMUTABLE for the session** | the frame everything else is expressed in; envelope is measured from it |
| **Approved stationary target** | only on a **successful, authorised** movement completion, or an explicit return-to-zero | **what the stationary watchdog compares against** |
| **Trajectory command** | every tick while MOVING, rate-limited by `SLEW`, clamped by the envelope | what is actually transmitted |
| **Final requested target** | when a movement request is accepted | the endpoint MOVING is driving towards |
| **Measured feedback position** | every feedback frame | compared against the other four; **never assigned to any of them** |

> **The stationary watchdog must never be silently rebased to the measured position.** Rebasing makes
> the error zero by definition: a drifting axis would redefine "correct" every tick, and both
> unintended movement and accumulated tracking error would become undetectable. **The watchdog
> compares measured against the approved stationary target**, which is a value the FC decided, not
> one the drive reported.

**When a completed movement may establish a new stationary target - all of these:**

1. the movement was explicitly authorised and accepted;
2. the trajectory reached the final requested target;
3. measured converged within the arrival tolerance and stayed there for a settle time;
4. **no supervision check tripped during the move**;
5. feedback was fresh throughout.

**The new stationary target is then the FINAL REQUESTED TARGET, not the measured position.** That
distinction preserves the residual error as a visible quantity instead of absorbing it - and with
`Position KI = 0` and imperfect balance there will be a residual, exactly as C2-A tolerates one
today.

> **If any condition fails, the stationary target does not advance.** The axis is wherever it is, the
> watchdog still refers to the last approved target, and the discrepancy stays visible. **That is the
> desired behaviour**: a move that went wrong should leave evidence, not quietly redefine success.

**Returning to the session-local zero is a movement request like any other.** It is not implicit in
any state transition.

## 6. Proposed state machine

**C2-A's states and behaviour are unchanged.** C2-B adds a gated branch.

```
STANDBY -> INIT -> ALIGN -> HOLD -> RUN            (C2-A, unchanged, hardware-verified)
                                     |
                                     +-> C2B_READY <--> C2B_MOVING
                                              |              |
                                              +---> FAULT <--+
```

| State | Commands | Stationary watchdog | Moving supervision |
|---|---|---|---|
| **RUN** | position 0, `PVEL` positive | **active, against 0** - C2-A, unchanged | - |
| **C2B_READY** | **the approved stationary target** - initially the session zero, later whatever the last successful move established | **active, against the approved stationary target** | - |
| **C2B_MOVING** | the trajectory, rate-limited and clamped | **suspended** | D, E, oscillation, F, effort-vs-motion |
| **FAULT** | nothing; all-axis DISABLE | - | - |

> **Entering C2B_READY commands the target already in force.** On first entry that is the session
> zero, which is where the axis already is, so **nothing moves.** After a completed move it is the
> target just reached, so **again nothing moves.** The state transition is never a motion command.
>
> **Returning to READY re-arms the stationary watchdog**, which matters because most of a bench
> session is spent not moving, and the stronger check should be live then.

## 7. Movement authorisation - thirteen separable things

**`GMOV` enabled must not, by itself, initiate movement.** Nothing in this architecture moves without
an explicit request, and the request is the last of several independent gates.

| # | Concern | Proposed |
|---|---|---|
| 1 | **C2-B mode authorisation** | `GMOV` parameter, **default 0**, bench-only, refused in flight configurations |
| 2 | **Session reference establishment** | the existing `GZRO` sequence, unchanged |
| 3 | **Reference validity** | a validity state, set at confirmation, **cleared by fault, feedback loss, or disable** - `GIMBAL-011` |
| 4 | **READY entry conditions** | mode authorised **and** reference valid **and** feedback fresh **and** envelope configured |
| 5 | **Explicit movement request** | an operator action carrying axis and target. **Never automatic** |
| 6 | **Acceptance or rejection** | target inside envelope, reference valid, feedback fresh, state is READY, **not armed** |
| 7 | **Trajectory generation** | `advance_commanded()` with `SLEW`, clamped to envelope |
| 8 | **Movement completion** | arrival tolerance plus settle time |
| 9 | **Stationary hold at the completed target** | section 5's five conditions |
| 10 | **Explicit return to zero** | **a movement request like any other**, never implicit |
| 11 | **Reference invalidation** | on fault, feedback loss, disable, or any unexpected zero |
| 12 | **Fault and emergency abort** | existing all-axis DISABLE, unchanged |
| 13 | **Normal test termination** | **does not exist** - `GIMBAL-010`. A session ends by removing motor power, as P4's did |

### 7.1 Where a movement request could come from

**Reviewed, none selected, none implemented.**

| Route | Assessment |
|---|---|
| **Normal mount targets** (`MNT1_TYPE`, `AP_Mount`) | **rejected.** This is the path C2-A deliberately refuses - `C2 bench mode, target refused`. Opening it would expose bench movement to ordinary flight commands and auto-startup motion |
| **A dedicated parameter written from the GCS** | simple, needs no new protocol, auditable in the parameter log. **Awkward as a command channel** - no acknowledgement, no rejection reason |
| **MAVLink command** | proper acknowledgement and rejection. **Touches `GCS_MAVLink`**, which is out of scope for now |
| **A scripted bench-only path** | flexible, but another surface to secure |

> **Whatever is chosen, three constraints hold.** It must be **bench-only and default-off**; it must
> **not be reachable from normal mount command flow**; and it must **preserve the existing arming
> restrictions** - C2-A faults if armed, and C2-B must not be gentler.
>
> **The interface is not implemented in the first stage**, and the architecture must not depend on
> which route is eventually chosen.

## 8. Files affected, and what changes

**No file is modified by this document.** This is the expected shape.

| File | Change |
|---|---|
| `AP_PNUGimbal_Backend.h` | the two new states; the five quantities of section 5 per axis; reference-validity state; new constants |
| `AP_PNUGimbal_Backend.cpp` | the C2B branch; D, E, oscillation, effort-vs-motion; envelope clamp in `advance_commanded()`; **reference-validity gate at or before `hold_seed_targets()`, `.cpp:1584`** |
| `AP_PNUGimbal_CubeMars.cpp` | **expected unchanged** - the frame format does not change |
| `AP_PNU_CAN.{h,cpp}` | parameters, as and when section 10 justifies each |
| `tests/test_pnugimbal_backend.cpp` | unit tests for state transitions and target semantics |
| `Tools/pnu/sitl_can/` | commanded-move stimulus for the fake gimbal |

**Reusable unchanged:** the state machine and its gates (`allow_motion()`, `.h:541`), Pos-Vel framing
and codec, startup probe/verify/enable/freshness, the `GZRO` sequence as a still-default-off
diagnostic, feedback decode, Age/Gap, `GHLD`/`GIMB` logging, the all-axis DISABLE on FAULT, and
`rate_open()`/`comm_stop()`.

> **`GHLD.MxD` is essential and must be kept.** A20.6 showed it catching a 0.059805 deg Roll peak
> that the 50 Hz `GIMB` record missed entirely - a 46 % underestimate. **Under movement that gap
> widens**, so per-feedback maximum tracking matters more in C2-B than in C2-A.

> **The hardware-tested C2-A path must stay isolated.** Every C2-B behaviour sits behind `GMOV`, and
> with `GMOV = 0` the executed path should be **identical** to what P4 ran. That is testable, and
> SITL case M1 tests it.

## 9. Tracking-error thresholds - four evidence levels, and none of them is a number yet

> **A bound must NOT be derived from `SLEW` alone.** An earlier draft implied it could be. `SLEW` is
> the commanded rate; the lag it produces depends on everything the drive and the mechanics do with
> that command.

**What actually determines tracking lag:**

| | |
|---|---|
| `SLEW` | FC-side commanded rate |
| `PVEL` | drive-side speed limit - **unverified as a physical bound** |
| Position-controller dynamics | Position KP per axis; **`Position KI = 0`, so steady-state error does not integrate out** |
| Speed-controller dynamics | Speed KP, Speed KI per axis |
| Damping factor | per axis - 4 on Roll, 10 on Pitch and Yaw |
| Motor response delay | **unmeasured** |
| Feedback age and update timing | worst 11 ms Roll/Pitch, **100 ms Yaw** (A20.8) |
| Position quantisation and noise | LSB 0.0020983 deg; stationary RMS 0.0105 to 0.0127 deg (A20.6) |
| Axis inertia | differs per axis; **unmeasured** |
| Gravity torque and imperfect balance | Roll and Pitch; CoG offset may remain |
| Acceleration and deceleration | trajectory endpoints, where lag is largest |
| Settling behaviour | **unmeasured** |

**Four levels, never to be conflated:**

| Level | What it is | Status |
|---|---|---|
| **A. Model** | analytical or simulated tracking-error prediction | **not built.** Would need motor dynamics constants we do not have |
| **B. Provisional SITL settings** | numbers chosen to make SITL cases meaningful against the fake gimbal's model | **the only level available now** |
| **C. Candidate hardware settings** | values proposed for a first powered test, derived from B and from measured clearance | **after SITL** |
| **D. Hardware-validated acceptance criteria** | thresholds justified by measured moving-axis behaviour | **after powered testing** |

> **P4 establishes nothing at level C or D.** It was stationary: the commanded position never
> changed, so no tracking lag was ever exercised. **Stationary RMS is a noise floor, not a tracking
> bound.**
>
> **No motor-dynamics constant is invented in this design.** Where a value is unknown it is listed as
> unknown, and the architecture is built so the value can be supplied later.

**The architecture must not depend on knowing the final numbers.** Thresholds are parameters, checks
are structure. **Implementing the structure does not require the thresholds** - it requires only that
they exist and are configurable, which is why the first implementation stage can proceed now.

## 10. Parameter review - fewer than seven, and most deferred

**Reviewed against: is configuration necessary, does something existing already do it, which states
it applies in, can an initial value be justified yet, is per-axis eventually needed, defer?**

> **A monitoring function does not earn a parameter.** Several of these should be compile-time
> constants in the first stage, exactly as C2-A's thresholds are - `AP_PNUGIMBAL_ZERODIAG_TOL_DEG`
> and its siblings were constants, and that was the right call for a first iteration.

| Draft | Function | Units | Needed as a parameter? | Existing cover? | States | Initial value justifiable? | Per-axis? | Verdict |
|---|---|---|---|---|---|---|---|---|
| **`GMOV`** | authorise C2-B | enum | **YES** - must be operator-visible and default 0 | none | all | **yes** - 0 | no | **STAGE 1** |
| **`MVENV`** | relative command envelope from session zero | deg | **YES** - it is the safety bound and must be set per session | **no.** `MRLL`/`MPIT`/`MYAW` are absolute mechanical bounds from a different reference, and are warning-only | READY, MOVING | **provisional only** - +/-2 deg as a design candidate | **eventually yes** - Yaw differs | **STAGE 1, provisional value** |
| **`MVTERR`** | tracking-error bound | deg | **not yet** - constant in stage 1 | none | MOVING | **no** - section 9 level B at best | **likely yes** | **DEFER to stage 2** |
| **`MVTDWL`** | tracking-error dwell | ms | **not yet** - constant in stage 1 | none | MOVING | **no** | probably not | **DEFER to stage 2** |
| **`MVUNEX`** | unexpected-movement rate threshold | deg/s | **not yet** | none | MOVING | **no** | possibly | **DEFER to stage 2** |
| **`MVOSC`** | oscillation criterion | **undefined** | **NO - not until the algorithm exists** | none | MOVING, maybe READY | **no** | unknown | **DEFER - see below** |
| **`MVAGE`** | max feedback age while moving | ms | **probably not** | **partially** - freshness bounds and the feedback-loss fault already exist | MOVING | **no** | **yes, Yaw differs** | **DEFER to stage 2, after reviewing existing timeouts** |

**Three specific findings:**

**`MVOSC` has no meaning yet, so it cannot have units.** The algorithm must be defined first. Two
candidates: **sign reversals of tracking error per window** (cheap, needs a count and a window, and
would false-trip on quantisation noise near zero error unless deadbanded); or **energy at frequency**
(better discrimination, needs filter state per axis, more code and more CPU). **Until one is chosen,
`MVOSC` is a placeholder and must not be added.**

**`MVAGE` must be reviewed against what already exists**, not added beside it. The driver already has
feedback-freshness bounds, an age measure used in `align_fresh()`, and a feedback-loss fault that
calls `invalidate_origin("feedback lost")`, `.cpp:2252`. **The moving case may need a stricter bound
than the stationary one, or it may only need the existing one applied in a new state.** That is a
code review, not a parameter decision.

> **`MVAGE` is NOT SAR ICD `ATT_FRESH`.** `MVAGE` would bound how stale a datum may be when C2-B's
> own supervision acts on it. `ATT_FRESH` is an end-to-end freshness requirement at the SAR
> interface, on a different path, for a different consumer. **Satisfying one says nothing about the
> other**, and they must never be set from each other.

**So stage 1 adds at most two parameters** - `GMOV` and `MVENV` - and `MVENV`'s value is provisional.
**Everything else starts as a compile-time constant** and is promoted only when a measurement
justifies a number worth configuring.

**Motor gains stay exactly as they are**, the set in `Tools/pnu/motor_config/`. **`GZRO` stays
default 0** and is not expanded into normal flight operation.

## 11. Yaw feedback timing under movement

**Yaw stays in C2-B architecture and SITL.** It is not excluded, and certainly not for the reason the
first P5 draft gave.

**But the stationary P4 result does not transfer.** Five quantities, kept apart:

| Quantity | P4 value (Yaw) | Meaning |
|---|---|---|
| **Control-command transmission period** | 10 ms, 100 Hz, `TxF 0` | how often the FC sends. **Not in question** |
| **Feedback inter-arrival gap** | **worst 110.009 ms**, RX 90.17 Hz | bus-side spacing between answers |
| **FC-side feedback age** | **worst 100 ms** | how stale the datum was when used |
| **Actual source-data age** | **unknown** | when the drive sampled it - adds the drive's own latency, which is unmeasured |
| **SAR ICD 14.7 `ATT_FRESH`** | **NOT VERIFIED** | end-to-end freshness at the SAR interface. A different path and a different question |

> **A stationary axis tolerates stale feedback far better than a moving one**, because the datum it
> missed had not changed. Under movement at `SLEW`, a 110 ms gap is 110 ms during which supervision
> acts on a position the shaft has left - at 5 deg/s that is **0.55 deg of unobserved travel**, which
> is a quarter of the provisional envelope.

**What must be verified before Yaw is commanded to move:**

1. Worst-case feedback age **while the axis is moving**, which P4 did not measure.
2. That the supervision dwell (D) exceeds worst-case age, or the check fires on stale data.
3. Whether the gap clustering is still a startup effect - A18.6 found 73 of 101 worst answers in the
   initial HOLD window - or whether it persists during movement.
4. An explicit decision on `MVAGE` for Yaw, which may need to be looser than Roll and Pitch while the
   envelope is correspondingly tighter.

**None of this needs hardware yet.** Items 1 to 3 are measurements to take during the first powered
session; item 4 is a design decision informed by them.

## 12. GCS messages and logging

**Follow the C2-A pattern**: say what changed, once, with the number that justified it.

| Event | Proposed message |
|---|---|
| C2-B armed | `C2B ready, envelope +/-%.1f deg from session zero` |
| Reference gate refused | `C2B refused - no session reference` |
| Move accepted | `C2B %s move to %.2f deg, slew %.1f deg/s` |
| Move clamped | `C2B %s clamped %.2f -> %.2f deg at envelope` |
| Move complete | `C2B %s arrived %.2f deg, peak err %.3f deg` |
| Tracking error | `C2B %s tracking err %.2f deg for %u ms, aborting` |
| Unexpected movement | `C2B %s moved %.2f deg with static command, aborting` |
| Wrong direction | `C2B %s moving against command, aborting` |
| Oscillation | `C2B %s oscillating, %u reversals in %u ms` |
| Effort without motion | `C2B %s torque %.3f N.m with %.3f deg motion` |
| Stale while moving | `C2B %s feedback age %u ms while moving, aborting` |

**Logging:** extend `GHLD` or add a sibling carrying, per axis per window: commanded position, peak
tracking error, peak |measured rate|, sign-reversal count, peak torque, and worst age **while
moving**. **Keep `GHLD.MxD`.**

> **Every abort message must carry the measured value that caused it.** C2-A's do, and that is why
> A20 could be written from the logs at all.

## 13. SITL test matrix

All with `GZRO` default off and `GMOV` default off unless the case sets them.

| # | Case | Expected |
|---|---|---|
| M1 | `GMOV = 0` leaves C2-A untouched | no C2B state entered; A19 S1-S16 unchanged |
| M2 | `GMOV = 1` without a session reference | **refused**, `C2B refused` |
| M3 | Commanded move completes | measured converges; **D does not trip on legitimate lag** |
| M4 | M3 repeated at several `SLEW` values | **D still does not trip** - lag scales with rate |
| M5 | Fake frozen mid-move | **D trips** after the dwell |
| M6 | Fake moves, command static | **E trips** |
| M7 | Fake moves opposite the command | **E trips** - the wrong-direction form |
| M8 | Command beyond envelope | **clamped or refused**; never wraps |
| M9 | Envelope boundary from both directions | symmetric |
| M10 | Feedback stale during a move | **refused or aborted** on `MVAGE` |
| M11 | Fake oscillates within the error bound | **oscillation detector trips**; D alone would not |
| M12 | Fake stalls with rising torque | **effort-vs-motion trips**; records that this is detection, not prevention |
| M13 | Abort mid-move | defined state; **DISABLE transmitted**; no pending ZERO survives |
| M14 | Move completes, return to C2B_READY | **stationary abort re-armed** |
| M15 | Full existing matrix | **C1, C2-A, `GZRO` S1-S16 all unchanged** |
| M16 | Reference-validity gate | positive `PVEL` refused without a valid session reference |

**Fake gimbal work needed:** M5 (freeze mid-move - `freeze` exists), M6/M7 (**move independently of
command** - new), M11 (**oscillation injection** - new), M12 (stall with torque rise - `stall-torque`
exists). **Two new behaviours, both opt-in and default-off**, in the manner of A19.7's post-zero bias.

## 14. Staged implementation plan

| Stage | Content | Gated on |
|---|---|---|
| **1. Offline architecture** | this document, P5, parameter naming, threshold derivation | **nothing - can start now** |
| **2. Implementation and SITL** | states, A-F supervision, envelope, parameters, unit tests, M1-M16, fake-gimbal stimulus | stage 1 review |
| **3. Limited powered bench movement** | first commanded moves, narrow envelope, attended | **stage 2 complete + P5 section 9 prerequisites + `GIMBAL-006`** |
| **4. Mechanically referenced and loaded** | calibrated zero, loaded stabilisation | `GIMBAL-007` calibration, thermal, `GIMBAL-010` |
| **5. SAR integration and operation** | absolute pointing, `ATT_FRESH` | stage 4, SAR path verification |

> **Stages 1 and 2 are blocked by nothing** - not by a mechanical centre, not by a vendor response.
> **Stage 3 is where the physical and protection prerequisites bite**, and they are listed in P5
> section 9 rather than here so there is one copy.

## 15. What this design cannot supply

**Torque protection is not solvable in the FC.** Every check above is displacement- or rate-based,
and **a blocked shaft winding up effort without moving is invisible to all of them** - the
2026-12-14 Roll and Pitch failure exactly. Effort-versus-motion supervision (section 3) notices the
*consequence* once torque has already been applied; it does not bound the force.

> **`GIMBAL-006` is not addressed by this design and must not appear to be.** The protection must
> come from the drive's own verified limiting, or from a separately validated strategy - P5 section
> 10 lists candidates. **Nothing here is that strategy**, and no combination of envelope, `SLEW`,
> `PVEL`, small angles and displacement checks adds up to one.
>
> **A vendor response being unavailable is not a reason to authorise powered movement.**
