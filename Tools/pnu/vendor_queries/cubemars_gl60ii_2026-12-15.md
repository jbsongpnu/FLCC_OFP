# CubeMars GL60 II - technical inquiry

**STATUS: NOT SENT. DEFERRED BY DECISION, 2026-12-15.**

> **This inquiry will not be sent in the current development timeframe.** A useful manufacturer
> response is not expected soon enough to be worth waiting for, so **no answer here is a prerequisite
> for offline software development or SITL.**
>
> **The document is retained as the record of what remains unresolved.** The questions are not
> withdrawn and must not be deleted because the inquiry was deferred - each one is a thing we do not
> know, and several of them gate powered hardware movement whether or not anyone answers them.
>
> **Deferring the inquiry does not license assuming the answers.** In particular it remains the case
> that `TMAX` is **not** a verified torque limit, `PVEL` does **not** guarantee shaft-speed
> limitation, overcurrent protection is **not** known to be a continuous torque limiter, `SET_ZERO`
> persistence is **unknown**, a small position envelope does **not** prevent excessive torque, and a
> stationary displacement abort does **not** provide stall protection. **`GIMBAL-006` stays OPEN.**

**Context for the vendor.** Three GL60 II drives on one 1 Mbit/s CAN bus in **position-velocity
mode**, commanded at 100 Hz by a flight controller, holding a stationary zero position. Encoding
limits in use: position +/-1.2 rad, velocity +/-3.0 rad/s, torque +/-10 N.m. Speed limit field
set to 5 deg/s. Behaviour has been stable for 2250 s of operation across seven runs; the questions
below are about **specified behaviour we cannot determine from the manual**, not about a fault.

---

## 1. Overcurrent: a trip, or a limit?

Status code `0xA` is documented as overcurrent. **Is it a protective trip threshold that disables
the output, or the annunciation of an active current limit that continues to drive?**

Specifically:
- Is there a **continuous** current limit distinct from the trip threshold?
- If so, what is it, and is it configurable?
- At the trip, does the drive disable, fold back, or latch?

**Why we ask.** Our controller treats any non-enabled status as a fault and disables all three axes.
If `0xA` can appear transiently while the drive continues working normally, that policy is wrong.

## 2. Continuous torque limiting in position-velocity mode

In position-velocity mode, **what bounds the output torque?**

- The torque value in the command frame applies to MIT mode. **Does any field in the
  position-velocity command bound output torque, or is torque bounded only by internal limits?**
- Is the +/-10 N.m figure we use for encoding **also an output limit**, or purely the scaling range
  of the 12-bit feedback field?
- Is there a configurable continuous torque or current limit, and a separate peak limit?
- **Is there a stall-time or I2t protection?** If a shaft is mechanically blocked while a position
  target is commanded, what bounds sustained current, and after how long does anything intervene?

> **This is our most important question.** We currently have **no verified protection against a
> blocked shaft** in this mode, and we are not willing to command movement on the assumption that
> one exists.

## 3. The physical meaning of the speed limit field

The second float in the position-velocity frame is documented as a speed limit.

- **Is it a hard bound on shaft velocity, a setpoint for an internal trajectory generator, or an
  input to a velocity loop whose output may exceed it?**
- Under what conditions can actual shaft speed exceed it?
- How does it interact with the position loop gains (Position KP, Damping Factor) and with Speed KP
  and Speed KI?

## 4. Velocity feedback: estimation, filtering, update rate

- **How is the reported velocity derived?** Differentiated encoder position, an observer, or a
  separate sensor?
- **What filtering is applied**, and what is its bandwidth?
- At what rate is it updated internally, as distinct from the rate at which it is reported?
- What is its expected noise floor with the shaft stationary?

## 5. A specific observation we cannot explain

Holding a stationary position with the speed limit field set to **5 deg/s**, over a continuous
1812 s run in which measured position never left **+/-0.066 deg**:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| **Peak reported velocity** | **11.879 deg/s** | 10.284 deg/s | 7.597 deg/s |
| Peak reported torque | 0.012210 N.m | 0.007326 N.m | 0.002442 N.m |
| Position RMS | 0.012713 deg | 0.011637 deg | 0.010557 deg |

**The reported velocity peak is 2.4x the commanded speed limit, on a shaft that demonstrably did not
move.** Position stayed within 0.066 deg for the whole run, so sustained motion at 11.9 deg/s is
excluded by the position record itself.

**Our working hypothesis - which we have not established - is quantisation.** One position LSB at our
encoding range is 0.0020983 deg, and differentiating a single LSB over roughly 0.18 ms yields about
11.9 deg/s. All three peaks land on exact half-integer multiples of the velocity LSB (141.5, 122.5
and 90.5), which is consistent with quantised values but does not identify the mechanism.

**Questions:**
- Is this expected behaviour for a stationary shaft in this mode?
- Does the reported velocity reflect an internal estimate used by the control loop, or is it a
  reporting-only quantity?
- **If the control loop acts on this estimate, what prevents noise of this magnitude from injecting
  torque transients?**
- Is additional filtering available or advisable?

## 6. Zero setting: what `SET_ZERO` writes, and whether it survives

We use the `SET_ZERO` universal command to establish a local origin, and we intend to establish that
origin at a **mechanically measured centre** and then rely on it across sessions. That makes its
persistence a safety question for us, not a convenience.

- **Does `SET_ZERO` change a volatile offset, or does it write to non-volatile storage?**
- **Does the zero survive a motor power cycle** (drive power removed and restored, controller
  untouched)?
- **Does it survive a controller reset** that is not a power cycle?
- **Are there NVM write-endurance implications?** If the zero is written to flash or EEPROM, what is
  the rated write count, and is there a recommended limit on how often it should be set?
- **How can a host determine, after a reboot, whether the stored reference is still valid?** Is there
  any readable status, counter or register that distinguishes "origin as previously set" from
  "origin reset or never set"?

> **The last question is the one we cannot work around.** Our controller currently has no way to tell
> a valid retained origin from a lost one - both look identical in the feedback - and we would rather
> read a status than infer it from behaviour.

## 7. Command and feedback origin in position-velocity mode

- **Are the reported position and the commanded position guaranteed to share the same origin in
  position-velocity mode?** We ask because our controller may command a position taken from the
  drive's own reported feedback, and that is only safe if the two frames coincide.
- Is there any circumstance in which they do not - for example after a reset, a mode change, a fault
  recovery, or a `SET_ZERO` issued while the drive is enabled?

## 8. Narrow position encoding ranges

We encode position over **+/-1.2 rad**, which is much narrower than the preset range, in order to get
finer resolution over the travel we actually use.

- **Does a narrow position range affect the command path, or only the encoding of the command and
  feedback fields?**
- **What happens to a commanded position outside the encoded range - is it clipped, does it wrap, or
  is the frame rejected?**
- **What does the drive report when the actual shaft position lies outside the encoded range?** Does
  the feedback clip at the endpoint, wrap, or become undefined?
- Is the internally used command position transformed in any way by this range setting, as distinct
  from the wire encoding?

## Disposition of each question, now that the inquiry is deferred

**Four categories.** The point is to find what can be worked around and what genuinely cannot.

| # | Question | Category | Reasoning |
|---|---|---|---|
| 1 | Overcurrent: trip or limit? | **Potentially answerable from existing source or documentation** | affects our fault policy, not movement safety. Our driver treats any non-enabled status as a fault; `GIMBAL-009` already tracks whether that is right |
| 2 | **Continuous torque limiting, stall and I2t** | **UNRESOLVED PROTECTION LIMITATION** | **not avoidable, not answerable from source, and not safely answerable by our own verification** - testing it means deliberately stalling a loaded axis. `GIMBAL-006` |
| 3 | `PVEL` semantics | **Potentially answerable through future controlled verification** | a commanded move at known `SLEW` with measured rate recorded would characterise it empirically, within a narrow envelope. Does not gate the first test |
| 4 | Velocity estimation and filtering | **Potentially answerable through future controlled verification** | characterisable from logged data during movement. **Architecturally avoidable too**: do not use reported velocity in any supervision decision |
| 5 | The 11.879 deg/s observation | **Potentially answerable through future controlled verification** | more data during movement would discriminate quantisation noise from real transients. **Remains unexplained** |
| 6a | `SET_ZERO` volatile or NVM; survives power cycle; survives reset | **AVOIDABLE THROUGH ARCHITECTURE** | **P5's session-local design removes the dependency entirely** - each session establishes its own zero and nothing is expected to persist |
| 6b | NVM write endurance | **Potentially answerable from existing documentation** | if the zero is written per session, write count is low either way. **Worth noting that a `GZRO = 1` left set writes on every boot** |
| 6c | **How to determine whether a stored reference is still valid** | **AVOIDABLE THROUGH ARCHITECTURE**, for now | the session-local design does not rely on a stored reference. **It becomes unavoidable again for calibrated mechanical zero** - `GIMBAL-007`, reference B |
| 7 | **Do command and feedback share an origin in Pos-Vel?** | **UNRESOLVED PROTECTION LIMITATION** | **not avoidable.** P5 section 11 shows this is the common-mode assumption every FC-side check rests on. `SET_ZERO` is *believed* to force it; P4 is *consistent* with it; neither verifies it |
| 8 | Narrow `PMAX`: clip, wrap, or transform | **Potentially answerable through future controlled verification** | observable in SITL against the real encoding, and on hardware within a narrow envelope. **Partly avoidable**: keep commands well inside the encoded range, which the conservative envelope does anyway |

**Summary: two unresolved protection limitations, two avoidable by architecture, one partly so, five
answerable by our own future work.**

> **The two that remain are question 2 and question 7**, and they are the two that matter most.
> Question 2 is `GIMBAL-006` - no verified torque bound. Question 7 is the common-mode reference
> assumption underneath every displacement check we have.
>
> **Neither is a reason to stop offline development, and neither is dissolved by the inquiry being
> deferred.** They are prerequisites for powered movement, carried forward explicitly rather than
> allowed to lapse because nobody is going to answer them.

**Protection concepts that avoid needing question 2 answered** are assessed in
`P5_temporary_mechanical_center.md` section 10. The most promising is **effort-versus-motion
supervision** - reported torque rising while measured position does not change - because it uses data
already logged and targets the failure actually observed. **It is detection, not limitation, and it
would not close `GIMBAL-006` on its own.**

---

## Notes for internal review, retained

- The quantisation explanation is **a hypothesis**, stated as one. Do not present it as a finding.
- No gain values are disclosed; add them only if the vendor asks and the operator agrees.
- No log files, airframe details, programme names or personal details are included. **Keep it that
  way** unless the operator decides otherwise.
- **Required before powered movement**: question 2 and question 7. Question 6's persistence items
  were also on this list; **the P5 session-local architecture removed that dependency**, which is the
  one place where a design decision retired a vendor question rather than waiting on it.
- **Can be addressed later**: question 1 (overcurrent semantics - it affects fault policy, not
  movement safety), question 4 (velocity estimation), question 5 (the 11.879 deg/s observation), and
  question 8's reporting behaviour. **Question 3 sits between**: `PVEL` semantics do not gate the
  first narrow-envelope test, but do gate any widening of it.
- The 11.879 deg/s observation is **not** presented as a defect report. It is an unexplained
  measurement on an otherwise stable system, and the inquiry says so.
