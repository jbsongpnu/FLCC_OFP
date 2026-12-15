# P5 - a temporary, externally measured mechanical centre

**STATUS: DESIGN PROPOSAL. NOT APPROVED FOR EXECUTION. NOTHING HERE IS IMPLEMENTED.**

**Purpose.** Give C2-B a reference it can bound movement against, **without** first implementing
automatic Pos-Vel homing. Automatic homing stays deferred (`GIMBAL-002`, `GIMBAL-007`).

**Reading:** `ISSUES.md` A20 (P4 results), `GIMBAL-006`, `GIMBAL-007`, `GIMBAL-010`.

> **Nothing in this document authorises powered movement.** P5 establishes a reference. Whether C2-B
> may then move under power is a **separate decision** gated on section 11, and in particular on
> `GIMBAL-006`, which is open.

---

## 1. Why a temporary centre, and not homing

The drive's `SET_ZERO` writes an origin **wherever the shaft happens to be**. P4 proved that works
reliably - 21 of 21 confirmations, including from starts displaced up to 12.68 deg - but **every one
of those origins was arbitrary.** A20.4 is explicit: reproducible *local* zero, no mechanical centre.

C2-B must command the shaft **away** from its origin. Without knowing where that origin sits relative
to the mechanical stops, no commanded angle can be shown to be safe. **That is the whole blocker**,
and it does not require homing to solve - only a known starting point.

| Approach | Verdict |
|---|---|
| **Externally measured temporary centre** (this proposal) | **recommended** - no new firmware, no powered search, reversible, and enough to bound a first envelope |
| Automatic Pos-Vel homing first | **deferred** - larger, unimplemented, and stop detection implies approaching stops under power, which section 4 forbids at this stage |
| No centre; move relative to whatever origin a boot produces | **rejected** - travel cannot be bounded against stops, which is how 2026-12-14 ended at the stops |
| Add an absolute external encoder | **out of scope** - a hardware change, and unnecessary for a bench envelope |

## 2. Defining the mechanical centre for each axis

**Definition.** The centre is the **midpoint of the usable travel the operator measures**, not the
stop-to-stop midpoint and not a design nominal. Nominal ranges are Roll +/-30 deg, Pitch +/-30 deg,
Yaw +/-20 deg.

> **Those nominal figures are NOT approved C2-B command limits** and must not be used as one. They
> describe mechanical capability. Section 9 derives the command envelope separately and far inside
> them.

The centre must be defined **per axis**, measured **with that axis's own reference**, and recorded
with the method and the instrument used. A centre without a recorded method cannot be re-established.

## 3. External reference and measurement

Drives **unpowered** throughout. The axis is positioned **by hand**.

| Axis | Suggested reference | Note |
|---|---|---|
| **Roll** | gravity, via a digital inclinometer on a machined face | gravity-referenced, so repeatable without fixturing |
| **Pitch** | gravity, same method | as above |
| **Yaw** | **no gravity reference exists** - needs a mechanical or optical datum: a fixture mark, a square to the airframe datum, or a reference pin | **Yaw is the hard one and should be expected to be the least repeatable** |

Record for each axis: instrument, resolution, the surface measured against, and the airframe datum
used. **If Yaw cannot be given a defensible datum, say so rather than inventing one** - a Yaw centre
nobody can reproduce is worse than an acknowledged gap, because later work will trust it.

## 4. What must not be done to find the centre

- **No deliberate powered contact with a hard stop**, at any speed, on any axis.
- **No powered search** of any kind at this stage.
- **No use of the separate fourth motor.**
- No writing to any drive beyond the `SET_ZERO` of section 6.

## 5. Repeatability - measure it before trusting it

The centre is only as good as the operator's ability to re-establish it. **Before it is used for
anything, measure that.**

Proposed: **5 independent establishments per axis**, each a full teardown of the setup - position by
hand, measure, boot, zero, read back the confirmed position - and record the spread.

**The spread is an input to section 9.** A centre repeatable to 0.5 deg and one repeatable to 3 deg
do not justify the same envelope. If repeatability is not measured, the envelope has no basis.

## 6. Three reference frames, and the offsets between them

These are **distinct** and conflating them is the main hazard in this work.

| Frame | Where it lives | Lost when? |
|---|---|---|
| **Drive encoder origin** | the drive's own non-volatile memory, written by `SET_ZERO` | persists across power cycles until re-zeroed |
| **Mechanical centre** | physical, measured externally | never - it is a property of the hardware |
| **FC mount reference** | **does not currently exist** - `MNT1_TYPE = 0` and `PNU_HOME = 0` on every hardware run to date | n/a |

**P5's goal is to make the first coincide with the second**, within the repeatability of section 5,
and to record the residual offset rather than assume it is zero.

> **The FC-side reference remains absent after P5.** `GIMBAL-007` - the origin is lost on reboot and
> an armed FC can reach RUN without one - is **not closed by this work.** P5 gives C2-B a bench
> reference; it does not give the vehicle an operational one.

## 7. Establishing and preserving the temporary zero

**Proposed sequence, per establishment:**

1. Motors unpowered. Payload supported.
2. Position the axis by hand to the measured centre (section 3).
3. Confirm with the external instrument. **Record the reading.**
4. Boot with **`GZRO = 1`**. The existing confirmed zero-setting sequence runs and writes the origin
   at the measured centre.
5. **Record the confirmed post-zero position** from the GCS messages for all three axes.
6. **Immediately set `GZRO = 0` and verify it reads back as 0 after a reboot.**

**Step 6 is the critical control, and it is the question you raised.** `GZRO = 1` re-zeroes all three
drives **on every subsequent boot**, at whatever angle the payload has sagged to. Left set, the next
power-up silently destroys the mechanical reference just established and replaces it with an
arbitrary one - **and nothing in the firmware will report that anything was lost**, because the zero
sequence will succeed exactly as it always does. The parameter's own description already warns of
this; P5 makes clearing it a required, verified step rather than an afterthought.

> **Cross-check before every C2-B session**: with the drives unpowered and the axis at the measured
> centre, boot with `GZRO = 0` and confirm the reported position is near 0. **If it is not, the
> reference has been lost and must be re-established before any movement is commanded.** This check
> costs one boot and is the only thing standing between a lost origin and a commanded movement
> measured from the wrong place.

## 8. Five protections, which are five different things

Conflating these is how an unprotected configuration comes to look protected.

| Protection | Bounds | Status today |
|---|---|---|
| **Stationary displacement abort** | travel from a **constant** commanded zero | **EXISTS** (C2-A, 2.0 deg). Verified in SITL and on hardware |
| **Tracking-error monitoring** | the gap between a **changing** command and the measured position | **DOES NOT EXIST.** C2-B's core new requirement |
| **Mechanical range protection** | absolute position against the stops | **DOES NOT EXIST** - needs section 2's centre to be meaningful |
| **Feedback freshness protection** | staleness of the datum being acted on | **PARTIAL** - Age is measured and logged; Yaw reached 100 ms (A20.8). Not a verified bound, and **not** SAR `ATT_FRESH` |
| **Torque protection** | force into an obstruction | **DOES NOT EXIST.** `TMAX` is a feedback encoding range, **not** a verified continuous limiter - `GIMBAL-006`, A20.12 |

> **The first does not substitute for the second.** C2-A's abort assumes any displacement is
> unintended, because the command never changes. **C2-B commands movement on purpose**, so its
> supervision must separate intended movement from unintended displacement and from excessive
> tracking error - three cases that collapse into one only while stationary.
>
> **And none of the first four substitutes for the fifth.** A blocked shaft winding up effort without
> moving is invisible to every displacement-based check, which is precisely the 2026-12-14 Roll and
> Pitch failure.

## 9. A conservative movement envelope, validated separately

**Derived, not assumed.** Inputs: the measured centre, its repeatability spread (section 5), and the
nominal mechanical range.

Proposed starting point for the **first** powered C2-B movement, subject to section 5's results:

| Axis | Nominal range | **Proposed first envelope** | Margin to nominal |
|---|---|---|---|
| Roll | +/-30 deg | **+/-2 deg** | 28 deg |
| Pitch | +/-30 deg | **+/-2 deg** | 28 deg |
| Yaw | +/-20 deg | **+/-2 deg**, or less if the datum is weak | 18 deg |

**Rationale**: the envelope should be dominated by the centre's uncertainty, not by mechanical
capability. At +/-2 deg a centre error of even several degrees cannot reach a stop. Widening is a
later, separate decision backed by evidence from the narrow runs.

> **Do not assume the full nominal travel is safe for a first test.** Nothing has demonstrated travel
> under command on this assembly. The only time an axis moved 30 deg under this firmware, it was
> unintended and ended at the stops.

## 10. SITL coverage required before any hardware motion

To be defined in detail as part of C2-B design, but at minimum, and all with `GZRO` default off:

- tracking-error supervision trips at its threshold, and **tolerates legitimate lag** during a
  commanded move - both directions of that test matter;
- envelope clamping refuses commands beyond the configured limit, and clamps rather than wrapping;
- movement with stale feedback is refused or aborted;
- the existing C1, C2-A and `GZRO` regression matrix **still passes unchanged** (A19 S16);
- a commanded move completes with the measured position converging, under the fake gimbal's
  compliance and stall models;
- abort behaviour mid-move leaves the axis in a defined state.

**The fake gimbal already models compliance, travel limits, stiffness and stall torque**, so most of
this is reachable without new simulation infrastructure.

## 11. Prerequisites for powered C2-B movement

**All of these, before any axis is commanded to move under power:**

1. Mechanical centre established and its repeatability measured (sections 3, 5).
2. `GZRO = 0` verified across a reboot; the section 7 cross-check passes.
3. A conservative envelope configured and justified from section 5's spread.
4. **Tracking-error supervision implemented and SITL-verified** - it does not exist today.
5. **Mechanical range protection implemented and SITL-verified** - it does not exist today.
6. The SITL matrix of section 10 passing, with no regression in C1, C2-A or `GZRO`.
7. **A resolution of `GIMBAL-006`** - either a verified continuous torque limit, or an explicit,
   documented, accepted decision to proceed without one, taken by the operator and not by default.
8. Mechanical support and an independent motor power disconnect, as in P4 section 4.
9. An agreed abort and termination procedure, bearing in mind `GIMBAL-010` - there is still **no
   normal shutdown from RUN**, so a C2-B session ends the way P4's did, by removing motor power.

> **Items 4, 5 and 7 are not design work. They are the gate.** P5 design, C2-B software design and
> SITL planning proceed in parallel with the torque investigation - but **powered movement is
> authorised separately**, and progress on the first three does not imply the fourth.
