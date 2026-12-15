# CubeMars GL60 II - technical inquiry

**STATUS: PREPARED, NOT SENT.** For review before any contact with the vendor.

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

---

## Notes for internal review before sending

- The quantisation explanation is **a hypothesis**, stated as one. Do not present it as a finding.
- No gain values are disclosed; add them only if the vendor asks and the operator agrees.
- No log files, airframe details, programme names or personal details are included. **Keep it that
  way** unless the operator decides otherwise.
- Question 2 is the one that gates powered movement (`GIMBAL-006`). If the vendor answers nothing
  else, it should be this.
