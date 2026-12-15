# P5 - a session-local reference for C2-B development

**STATUS: DESIGN PROPOSAL. NOT APPROVED FOR EXECUTION. NOTHING HERE IS IMPLEMENTED.**

> **REVISED 2026-12-15. The strategy changed.** The first version of this document set out to
> establish a **precisely measured mechanical centre** and reproduce it at every boot, with five
> precision establishments per axis before anything else could start. **That is withdrawn.** It made
> offline software work wait on a physical measurement campaign, and it is not practical for the
> operator to reproduce an exact mechanical midpoint before every boot.
>
> **This version separates two references that the first version ran together**, and lets C2-B
> development proceed against the cheaper one. The filename still says "mechanical center"; the
> document no longer does.

**Reading:** `ISSUES.md` A20 (P4 results), A21 (blocking matrix), `C2B_design_proposal.md`,
`GIMBAL-006`, `GIMBAL-007`, `GIMBAL-010`.

---

## 1. Two references, and only one of them gates C2-B development

| | **A. Session-local zero** | **B. Calibrated mechanical zero** |
|---|---|---|
| **What it is** | a temporary motor reference established for one explicitly authorised bench session | a reference tied to the mechanical structure, airframe, or payload coordinate system |
| **How it is made** | the existing, hardware-verified `GZRO` sequence, at whatever angle the gimbal starts from | commissioning, homing, or another validated calibration method |
| **Reproduces the same absolute angle each boot?** | **No, and it does not need to** | **Yes - that is the point of it** |
| **Good for** | relative movement development, tracking-error work, SITL, the first powered bench movement | mechanically referenced operation, absolute pointing, SAR integration |
| **Status** | **available today** - P4 proved it works, 21 of 21 confirmations from starts displaced up to 12.68 deg | **not started.** `GIMBAL-007`, deferred |

> **A is not a calibrated mechanical centre and must never be described as one.** It is a known
> starting point, nothing more. It carries **no** absolute attitude meaning, and **must not** be used
> as a SAR attitude reference.

**C2-B software development and SITL need only A.** Relative movement, tracking error, envelope
clamping and unexpected-movement detection are all expressible against a session-local zero. **None
of them needs to know where that zero sits in the airframe.**

## 2. What the motors actually do about feedback - and what my last draft got wrong

> **WITHDRAWN: the manual mechanical-stop sweep.** The previous revision of this document asked the
> operator to move each axis to both stops **by hand, drives unpowered**, and **read the reported
> position from the GCS** at each one. **Those two things cannot both be true.** An unpowered drive
> does not answer on CAN, so there is no reading to take. The procedure was incoherent, and the
> clearance-measurement argument built on it is withdrawn with it.

**The driver's founding assumption was already known to be wrong** - `GIMBAL-001` is titled *"the
driver assumes the motors feed back autonomously"*. **They do not. They answer commands.**

### 2.1 Evidence levels, kept apart

**Source-confirmed:**

- `send_probe()` in Pos-Vel mode transmits `encode_pos_vel(0.0f, 0.0f, ...)` -
  `AP_PNUGimbal_CubeMars.cpp` - **position 0 and speed limit 0, sent for the express purpose of
  eliciting feedback without commanding movement.** The whole C1 and C2-A startup is built on it.
- `UNIVERSAL_DISABLE = 0xFD`, `AP_PNUGimbal_CubeMars.h:141`.

**Hardware-observed, in the P4 and earlier bench runs:**

- Applying motor power alone **did not** produce continuous CAN position feedback.
- A Pos-Vel command **had to be transmitted** before position feedback became available.
- Pos-Vel with position 0 and speed limit 0 produced feedback **without commanded movement**.

**Operator-observed, NOT independently characterised - recorded as recollection, not as protocol
guarantee:**

- DISABLE is understood to be implemented through **EXIT MOTOR CONTROL MODE**.
- After that command, CAN feedback **appeared** to stop.
- While reading parameters over UART with the CubeMars utility, the motor **appeared** to leave its
  motor-control state, and the utility's position graph **stopped updating**.

> **The third group is not verified and is not treated as verified anywhere in this document.** It is
> written down because it is the only evidence available, and because **it is already sufficient to
> reject a procedure that assumes CAN position feedback while a motor is unpowered or disabled.**
> Rejecting that procedure does not require the observations to be exact.

### 2.2 Four things not to assume

1. **CAN feedback remains available after DISABLE.** It appears not to.
2. **UART parameter access provides a simultaneous continuous CAN position channel.** It appears to
   do the opposite.
3. **ENABLE with speed limit 0 is equivalent to a mechanically free or independently safe shaft.**
   It is not. **Pos-Vel(0,0) is an energised state holding a position**, and the stationary P4
   behaviour establishes that it holds still - **not that the shaft is free, back-driveable, or safe
   to move by hand.**
4. **An axis can be hand-swept while maintaining a usable, valid CAN position reference.** Either the
   drive is enabled, in which case it is energised and resisting, or it is not, in which case there
   is no reference to read.

> **Point 3 is the one that makes the whole sweep idea unsalvageable.** There is no mode in which the
> shaft is both freely movable by hand and reporting a valid position the FC can use.

## 3. Five concepts, and why clearance is the only one that gates a powered test

| | Concept | What it is | Status |
|---|---|---|---|
| **A** | **Nominal mechanical travel** | Roll +/-30, Pitch +/-30, Yaw +/-20 deg | **design figures.** Not verified software command limits, and they say nothing about an arbitrary starting pose |
| **B** | **Actual physical clearance** | how much room remains from where this session actually started, to each stop | **UNKNOWN, and this is the one a powered test needs** |
| **C** | **Calibrated mechanical centre** | a reference tied to structure, airframe or payload frame | **not started.** `GIMBAL-007`, deferred |
| **D** | **Session-local motor zero** | the `GZRO` origin, valid for one session | **available today**, P4-verified |
| **E** | **Relative software command envelope** | how far C2-B is permitted to command from D | **a design parameter**, bounded by B |

> **A is not B.** An axis that boots 25 deg from centre has 5 deg of clearance on one side whatever
> the nominal range says. **Nominal travel describes the axis; clearance describes the pose.**
>
> **And physical stops are not mechanical range protection.** A stop is metal that halts the payload
> by being hit. Range protection is software that stops the command getting there. **The gimbal has
> the first and not the second** - `enter_hold()`'s check is warning-only, `.cpp:1620+`. Relying on
> the stop *as* the protection is relying on the collision.

### 3.1 Establishing clearance without touching the stops

**No method below is implemented or validated. They are candidates for assessment.** The requirement
is a **defensible lower bound** on clearance - not a precise endpoint location.

| Candidate | What it would give | Open questions |
|---|---|---|
| **Mechanical design geometry** | clearance derived from drawings plus an observed starting pose | needs the as-built to match the drawing, and the starting pose to be observed somehow |
| **External observation** | a human or camera judging remaining travel against a scale or marked limit | resolution; whether a conservative bound is enough - it probably is |
| **Non-contact measurement** | a gauge, optical or proximity measurement of the gap to the stop | fixturing; whether access exists on all three axes |
| **A test fixture** | a temporary mechanical limiter at a known angle, **well inside** the real stops | the cleanest option if it can be made - the envelope becomes a property of the fixture rather than of a measurement, and **the real stops are never approached**. Adds hardware |

> **The fixture is the most promising**, because it converts an unknown measurement into a known
> constraint and removes the stops from the test entirely. **It is also the only one that does not
> depend on knowing where the axis started.**

**The constraint on all of them:**

- **No contact with the mechanical stops**, by hand or under power.
- **No need to locate the mechanical endpoints precisely.**
- **No dependence on CAN feedback in the disabled state** - section 2.
- **No requirement for reproducible absolute positioning at every boot.**
- **No automatic homing** at this stage.

> **If adequate clearance cannot be established, that powered movement test is simply not
> authorised.** That is an acceptable outcome. **It does not block C2-B software design,
> implementation or SITL**, which is the point of keeping B separate from D.

## 4. The mechanical characteristics this has to live with

**Roll and Pitch are counterweight-balanced, approximately.** Some centre-of-gravity offset may
remain in the final configuration, so:

- gravity-induced torque on those axes **should be expected, not assumed absent**;
- **initial position may differ between boots**, which is precisely why a reproducible mechanical
  centre is impractical and why section 1's option A exists;
- **some offset or movement after initialisation is normal.** C2-A already tolerates this: the zero
  confirmation accepts "near zero" rather than exactly zero, and a later small offset does not revoke
  the latch. **That tolerance was a design decision and it carries over to C2-B unchanged.**

**Yaw rotates about an approximately vertical axis**, so a small CoG offset does **not** normally
produce significant gravity torque about it.

> **That is not immunity.** Yaw remains subject to cable forces, inertia, friction, installation
> inclination, and cross-axis coupling. **Yaw stays fully in scope for C2-B**, and nothing here
> treats it as the easy axis.

## 5. What this means for the first envelope

The **+/-2 deg** figure **remains a provisional design candidate only. It is not an approved hardware
command limit.** It is a number to write SITL cases against, nothing more.

Its eventual value must come from the clearance bound established by section 3.1, less margin for:

- the uncertainty in where the session zero actually sits;
- tracking error and overshoot during a commanded move;
- feedback staleness - what the supervision did not see in time;
- the possibility that command and feedback frames do not share an origin.

**It will be whichever is smaller: the provisional candidate, or the established clearance bound
minus those margins.** And if no clearance bound can be established, there is no envelope and no
powered test - section 3.1.
## 6. What the firmware actually does when `GZRO = 0` - traced, and it is a gap

**Source-confirmed, read from the committed baseline. No hardware was involved and none is proposed
to establish it.**

The question P5 raises is direct: after establishing a mechanical centre, clearing `GZRO` and
rebooting, **does the firmware return to the measured-position seed path that preceded the
2026-12-14 unintended movement?**

**It does.**

| Step | File and line | Behaviour with `GZRO = 0` |
|---|---|---|
| ALIGN requires fresh feedback | `AP_PNUGimbal_Backend.cpp:555-564` | `align_fresh()`; otherwise FAULT `"stale seed"` after `ALIGN_FRESH_MS` |
| Zero sequence | `.cpp:566-578` | `_zero_diag_enabled` is false, so the whole block is **skipped - no `SET_ZERO` is transmitted** |
| Re-seed | `.cpp:575` | `seed_commanded_from_feedback()` |
| Transition | `.cpp:576` | `set_state(HOLD, "seeded from fresh measurement")` |
| **Seed the hold target** | **`.cpp:1584`** | `measured_rad = _zero_diag_done ? 0.0f : state.feedback.position_rad;` - **`_zero_diag_done` is false, so the target IS the measured position** |
| Target armed | `.cpp:1596-1599` | `target_valid = true`, `_hold_rad[axis] = measured_rad` |
| **Speed limit opens** | `enter_hold()`, `.cpp:1605+` | `allow_motion()` is `RUN \|\| HOMING \|\| HOLD` (`.h:541`), so **the first positive `PVEL` leaves on the very next `transmit()` tick** |

**`_zero_diag_done` cannot survive a reboot.** It is a plain member, `= false` at
`AP_PNUGimbal_Backend.h:889`, written `true` at exactly one place, `.cpp:1531`, inside the `GZRO`
sequence. **Nothing persists it**, and no `AP_Param` stores an origin - `AP_PNU_CAN.cpp` has `HOME`
(18) and `GZRO` (36) and no origin parameter at all.

### 6.1 What is checked before the speed limit opens - and what is not

| Check | Exists? | Effect |
|---|---|---|
| Feedback is fresh | **yes** | FAULT on stale, `.cpp:557-563` |
| All axes enabled and verified | **yes** | INIT will not advance otherwise |
| Angle inside the configured mechanical bound | **yes, but WARNING ONLY** | `enter_hold()` prints `"outside its %.1f deg limit"` and **proceeds**. Its own comment: *"it changes nothing here"* |
| Position is calibrated | **announced, not enforced** | with `PNU_HOME = 0` the firmware prints `"position UNCALIBRATED, stops not protected"` and goes **straight to ALIGN**, `.cpp:662-675` |
| **The retained drive origin is still valid** | **NO. Nothing checks this** | - |

> **That last row is the design gap.** There is no state, parameter or test in the firmware that
> asks whether the origin established in a previous session is still the one the drive is using. The
> FC seeds from whatever the drive reports and opens the speed limit on the next tick.

### 6.2 Why that is dangerous, stated precisely

**Commanding the measured position is only safe if the drive's command frame and its report frame
coincide.** On 2026-12-14 they did not - that is hypothesis H2, the surviving explanation - and
commanding "the angle you just reported" drove Roll and Pitch about 30 deg into their stops. `GZRO`
fixed it by forcing both frames to meet at 0.

**With `GZRO = 0`, the firmware is back to trusting that they coincide, and it cannot check.**

> **One real mitigation now exists that did not then.** The **2 deg movement abort applies in HOLD** -
> demonstrated in SITL (`HOLD -> FAULT (C2 movement abort)`) and on hardware in the aborted
> 2026-12-15 13:33 run. A repeat would be arrested at roughly 2 deg rather than 30 deg.
>
> **It is an abort, not a prevention.** The axis still moves under power before it is caught, and the
> abort then removes holding torque. That is a far better outcome than 2026-12-14 and it is **not**
> the same thing as establishing that the origin survived.

### 6.3 Five cases, as traced

**FC-source-confirmed** unless a row says otherwise. **What the drive does internally cannot be
determined from FC source** and is marked accordingly.

| | A: `GZRO=1` | B: `GZRO=0`, prior zero good | C: `GZRO=0`, origin unknown | D: motor power cycled, FC not | E: FC power cycled, motors not |
|---|---|---|---|---|---|
| `SET_ZERO` sent? | **yes, once per axis** | **no** | **no** | no | no |
| Initial target | **literal 0.0 rad** | **measured position** | **measured position** | measured, after re-verify | **measured position** |
| First position command | 0.0 | the measured angle | **the measured angle, meaning unknown** | the measured angle | the measured angle |
| First speed-limit command | 0.0 until all 3 confirm | **positive on the first HOLD tick** | **positive on the first HOLD tick** | positive once HOLD is reached | **positive on the first HOLD tick** |
| Positive `PVEL` possible from | after 3/3 confirmations | **immediately on entering HOLD** | **immediately on entering HOLD** | on entering HOLD | **immediately on entering HOLD** |
| Reference validity checked? | **n/a - it is being created** | **NO** | **NO** | **NO** | **NO** |
| 2 deg movement abort applies? | yes | **yes** | **yes** | yes | **yes** |
| Stale/absent feedback | FAULT `"stale seed"`; axis loss -> FAULT -> disable -> `invalidate_origin("feedback lost")` `.cpp:2252` | same | same | **feedback stops; FAULT and disable; `invalidate_origin`** | same |
| Reference lost or silently replaced? | **replaced BY DESIGN, every boot** | not by the FC; **drive side UNKNOWN** | **already lost - and nothing says so** | **drive side UNKNOWN - the main vendor question** | not by the FC; **drive side UNKNOWN** |

> **Case C is the quiet one.** An invalid origin produces **no error, no warning and no visible
> difference from case B.** The sequence succeeds identically. The operator cannot tell the two apart
> from the GCS, and neither can the firmware.
>
> **Case D is the one only the vendor can answer.** Whether `SET_ZERO` writes volatile or
> non-volatile storage, and whether it survives a motor power cycle, is not determinable from FC
> source - it is question 6 of the vendor inquiry.

### 6.4 The gap, stated as a gap

**There is no existing safe way to validate a retained mechanical reference before positive `PVEL`
motion becomes possible.** The only validation available today is the one in section 7.1, which is
procedural, performed by a human reading a number, and not enforced by anything.

**No fix is proposed here, and none is implemented.** Recording it is the deliverable.

> **And no powered test is proposed to determine whether the origin survived a reboot.** The obvious
> experiment - boot, command the measured position, see whether it moves - **is exactly the
> 2026-12-14 event performed deliberately.** It must not be used as a diagnostic.


## 7. Establishing the session-local zero, and keeping it for one session

**Proposed sequence, once per authorised session:**

1. Motors unpowered. Payload supported. Axes left approximately where they rest.
2. Boot with **`GZRO = 1`**. The existing, hardware-verified sequence zeroes all three drives and
   confirms each from fresh post-zero feedback.
3. **Record the confirmed post-zero positions** for all three axes from the GCS.
4. **Set `GZRO = 0` and verify it reads back as 0**, so a later boot in this session cannot silently
   re-zero at a different angle.
5. Confirm the clearance evidence required by section 3.1 is in place **for this pose**, by whatever
   method was selected and validated.
6. Derive the session envelope from section 5.

> **Steps 1 to 4 are the hardware-verified C2-A sequence and need no hardware work to adopt** - they
> are what P4 ran, seven times. **Step 5 is the one with no method yet**, and it is what gates a
> powered test rather than the software.

> **The session ends when power is removed, and so does the reference.** Nothing is carried to the
> next session, nothing is stored, and **no claim is made that the zero survives anything.** That is
> the deliberate simplification: a reference that is not expected to persist cannot be invalidated by
> a persistence failure nobody can detect.

### 7.1 Why this architecture sidesteps the startup gap

Section 6 shows that with `GZRO = 0` the firmware seeds from the measured position with **no check
that any retained origin is still valid**, and that an invalid origin is indistinguishable from a
valid one.

**A session-local architecture does not depend on a stored origin surviving anything.** Each
authorised session establishes its own zero at the start, in the sequence P4 verified. There is no
"previously stored motor origin" to be wrong about.

> **This narrows the gap. It does not close it.** The firmware still has no reference-validity state,
> and anyone who runs with `GZRO = 0` after a prior zero is still on the path of section 6. **The gap
> is a property of the firmware, not of the procedure**, and it stays open until something in the
> code checks. See the recommendation to register it separately.

## 8. Eight concerns, which are eight different things

Conflating these is how an unprotected configuration comes to look protected. Detail is in
`C2B_design_proposal.md` section 2; this is the summary.

| Concern | Bounds | Status |
|---|---|---|
| **A** session-local reference validity | that a zero was established this session | **partial** - the `GZRO` confirmation proves it was set; nothing re-checks it later |
| **B** allowed relative command envelope | command and measured against the session zero | **DOES NOT EXIST** - `enter_hold()`'s check is warning-only |
| **C** intended command and trajectory | the commanded path | partial - `advance_commanded()` and `SLEW`, RUN only |
| **D** tracking error | commanded minus measured | **DOES NOT EXIST** |
| **E** unexpected movement | measured motion against commanded motion | **DOES NOT EXIST** |
| **F** feedback freshness and validity | staleness | **PARTIAL** - Age measured and logged; faults on loss; no verified bound |
| **G** torque / stall protection | force into an obstruction | **DOES NOT EXIST** - `GIMBAL-006` |
| **H** normal termination and emergency abort | - | **PARTIAL** - FAULT disables; **no normal shutdown**, `GIMBAL-010` |

> **The C2-A 2 deg stationary abort covers a special case of D and E together**, the one where the
> command never changes so the two questions collapse into one. **It stays, for stationary holds. It
> is not the general C2-B criterion** - see `C2B_design_proposal.md` section 3.
>
> **And none of A to F substitutes for G.** A blocked shaft winding up effort without moving is
> invisible to every displacement- and rate-based check, which is the 2026-12-14 Roll and Pitch
> failure exactly.

## 9. Minimum prerequisites for powered C2-B movement

**Software, all SITL-verified:**

1. Session-local reference validity state (A), gating positive `PVEL`.
2. Envelope enforcement that **refuses or clamps**, not warns (B).
3. Tracking-error supervision with a dwell derived from commanded rate (D).
4. Unexpected-movement supervision (E), including the static-command and wrong-direction cases.
5. Feedback-freshness gating for a **moving** axis (F) - a stricter question than the stationary one.
6. The existing C1, C2-A and `GZRO` matrix still passing unchanged.

**Physical, per session:**

7. **A defensible lower bound on physical clearance for the actual starting pose**, established by
   a selected and validated method from section 3.1, **without contacting the stops**.
8. An envelope derived from it, per section 5.
9. Mechanical support and an independent motor power disconnect.
10. An agreed termination procedure, bearing `GIMBAL-010` in mind - a session ends by removing motor
    power, as P4's did.

**Protection:**

11. **A resolution of `GIMBAL-006` by technical verification** - either the drive's own limiting
    function established and verified, or a **separately validated protection strategy**. See
    section 10.

> **`GIMBAL-006` closure and hardware-test authorisation are two different decisions.** An operator
> may choose to accept a documented risk and authorise a specific test - that is a scope decision and
> it is theirs. **It is not technical verification and it does not close the issue**, which stays
> OPEN until the required protection performance is established and verified. Closing a technical
> issue by deciding not to mind it would leave the next reader believing a bound exists.
>
> **Nothing already present establishes that bound.** Not `TMAX`, a feedback encoding range. Not a
> low `PVEL`, an unverified commanded limit. Not a small envelope, which bounds intended motion and
> says nothing about force into an obstruction. Not the stationary displacement abort, which bounds
> travel rather than torque.

## 10. Protection concepts that do not need a vendor answer

**The manufacturer inquiry is deferred and must not gate development.** Options that are
independently verifiable, listed for assessment, **none selected and none implemented**:

| Concept | What it would give | What it costs |
|---|---|---|
| **Effort-versus-motion supervision** | detects the 2026-12-14 signature directly: reported torque rising while measured position does not change. **Uses only data already logged** | a threshold and a dwell, both needing bench characterisation. **Detects, does not prevent** |
| **Commanded-rate plausibility** | measured rate persistently far below commanded implies obstruction | shares the common-mode weakness of section 11 |
| **External current measurement** | a genuinely independent bound, outside the drive's own reporting | bench instrumentation; not a flight solution |
| **Mechanical means** | slip device, compliant mount, or reduced supply current limit | hardware change, outside this scope |
| **Strictly bounded exposure** | short commanded moves, low `SLEW`, attended operation, immediate power cut | **not a protection** - a way of limiting how long an unprotected condition can persist. Must be described as such |

> **The first is the most promising and is the one worth characterising**, because the data already
> exists in `GIMB.Trq` and the failure it targets is the one actually observed. **It is detection,
> not limitation**, and it would not close `GIMBAL-006` on its own.

## 11. Common-mode assumptions - what FC-side supervision cannot see

**This qualifies everything above, and an earlier draft of the C2-B proposal overstated what
monitoring can achieve.**

Every check in section 8 reads the **same feedback stream**. So they share its assumptions:

| Assumption | If it fails |
|---|---|
| Reported position corresponds to physical shaft position | **every displacement check is wrong together.** Commanded, measured, envelope and tracking error are all expressed in a frame that does not match reality |
| Command and feedback share an origin | the FC's view is self-consistent while the shaft sits somewhere else |
| Reported torque corresponds to physical torque | effort-versus-motion supervision is blind |

> **D and E detect inconsistency between command and feedback. They cannot detect a consistent error
> shared by both.** If the drive reports and acts in the same wrong frame, the FC sees a perfectly
> tracked movement while the payload travels somewhere else entirely - and **mechanical stops are in
> physical reality, not in the FC's frame.**
>
> **An earlier draft argued that a hand sweep would cancel a shared constant offset**, by measuring
> the stops through the same feedback path the commands use. **That argument is withdrawn with the
> sweep** - section 2 shows the measurement was never available. **Nothing currently proposed cancels
> a common-mode reference error.**
>
> **The honest consequence: no amount of FC-side monitoring establishes where the payload physically
> is.** Only an external observation does, and the clearance methods of section 3.1 are external for
> exactly that reason - a fixture or a non-contact measurement is evidence the feedback path cannot
> corrupt.
>
> **A human observer and an emergency disconnect are not a substitute for a verified continuous
> torque limit.** They bound how long a bad condition lasts. They do not bound the force applied
> during it, and they should never be listed as protection.

## 12. The minimum physical information eventually required

**Not needed to start C2-B development or SITL. Needed before powered movement.**

| # | What | When |
|---|---|---|
| 1 | **A selected and validated method for bounding clearance without touching the stops** - section 3.1 | once, before the first powered session. **This is the open item** |
| 2 | Clearance evidence for the actual starting pose, by that method | before each powered session |
| 3 | A decision on the session envelope, from section 5 | before the first powered move |
| 4 | Confirmation that mechanical support and the independent disconnect are in place and verified | before each powered session |
| 5 | Whether Yaw's feedback timing is acceptable for a moving axis | before Yaw is commanded to move - see `C2B_design_proposal.md` section 8 |

**Not required**: a precisely calibrated mechanical centre, a reproducible absolute angle, an
inclinometer campaign, a witness-mark survey, any repeatability measurement, **any hand sweep to the
mechanical stops, or any powered movement to them.** Those belong to reference B and to
`GIMBAL-007`, and they are needed for absolute pointing and SAR integration - **not for relative
bench movement.**

**Also not required**: further stationary holding tests. P4 answered that question seven times, and
nothing outstanding is addressable by another one.
