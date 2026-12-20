# CHANGELOG - PNU-KAL FLCC OFP

Version history and verification record for the PNU-KAL FLCC OFP development branch,
newest first. The active status and plan are in `README.md`; the issue register is in
`ISSUES.md`.

## Docs, 2026-12-20 - HVEL 2/3/4/5 on hardware, and the yaw ceiling is the leash

Four bench runs on CubeOrangePlus, all four completing three-axis homing and entering RUN.
**Operator-supplied analysis; the BIN files are not in this workspace and were not
reprocessed here.** `A35` stays the SITL record and is kept separate.

Total homing **200.44 -> 139.79 -> 113.20 -> 98.64 s**, a **50.8%** reduction at HVEL 5.
Travel repeats to 0.1 deg and the measured RUN limits to 0.02 deg at every speed; worst
reconfirmation 0.03 deg against `HRTOL` 0.5. Peak torque steps once between HVEL 2 and 3 and
then rises 0.005 Nm in total from 3 to 5. **`GIMBAL-012` confirmed on hardware at four
speeds, and the pre-Rev4 pitch overshoot did not recur.**

**Comparability, resolved rather than assumed.** HVEL 2 ran firmware `1329c944` and 3/4/5
ran `b0f21f22`, but the tree hash of everything that compiles - `libraries`, `ArduCopter`,
`modules`, less `tests/` - is `9d223b434df96c5c` at both. The runs were NOT otherwise
identical though: HVEL 2 used `SLEW 2`/`PVEL 5` and the rest `SLEW 5`/`PVEL 10`. For homing
that is immaterial and the source says why - `homing_command_posvel()` writes `commanded`
directly, `advance_commanded()` runs in RUN only, and `send_motion()` consults `PVEL` only
when the caller supplies no limit. **The homing comparison is sound; the RUN comparison is
not.**

**Yaw saturates and the firmware side of it is the leash.** `homing_ramp()` advances only
when a new feedback frame arrives, by a FIXED one-lead step, and is then clamped to
`measured + 1.0 deg` - so during a steady seek the command sits exactly one lead ahead and
**HVEL never shapes the trajectory at all**. It is transmitted as the drive's speed cap and
nothing else, so the achievable rate is whatever the drive does with a standing 1 deg error
and HVEL governs only while below that. **No gain or leash change is proposed; the yaw gains
were bought with vibration suppression and 0.011 deg RMS holding.**

> **CORRECTED 2026-12-20**, against a second operator analysis of the same four logs. Three
> figures above were superseded within the day and are kept only to date this entry:
>
> - **Yaw's steady ceiling is 3.042 deg/s, not 2.76.** The 2.76 was a whole-segment average
>   including endpoint detection and reversal dwell - a correct number for a different
>   window, not the axis' moving speed.
> - **The predicted tracking errors (0.08 / 0.57 / 0.86 deg) were WRONG.** Measured:
>   **1.0 deg on all three axes at all four speeds**. The prediction modelled a decaying
>   lead and inverted `v = KP x error` for axes whose speed is set by the transmitted cap,
>   not by their own loop.
> - **The ~25 Hz yaw feedback rate was WRONG**, inferred from a 40 ms worst-case age.
>   Measured means are 98-100 Hz on roll and pitch and 88-93 Hz on yaw, so the feedback
>   interval explains none of the saturation.
>
> The mechanism survived; those numbers did not. **The ceiling is a measurement; a
> `Position KP` read out of it is not** - the drive's internal law is undocumented. See
> `A36.7`, which supersedes this paragraph.

Two things recorded as open rather than settled. The HVEL 2 log's `RUN -> FAULT (feedback
lost)` on all three axes 158 s into RUN is **neither classified as a defect nor dismissed as
a power-down** - whether the bench was switched off is unconfirmed. And **the yaw gains the
aircraft is running are not written down anywhere in this repository**: `A18.2` still records
8.04, the C2-B tuning that took it to ~3.216 was never captured, and `A18.2` itself warned
that these live only in the drives' memory.

`HVEL 5` adopted as the development baseline and maximum intended homing speed, with the
commissioning parameter set recorded at `A36.10` as hardware-tested reference values -
**no firmware default changed.** `GIMBAL-006` stays OPEN: `HTRQ` detects endpoints rather
than limiting torque, the homing axis is excluded from `RTRQ` supervision during its seek,
and the leash bounds position error, not torque.

---

## Docs, 2026-12-20 - HVEL 3, 4 and 5 verified in SITL; the impact question is untouched

Seven end-to-end homing runs against the **Rev4 production source, unmodified**
(`1329c944`, only test files changed since). Nothing rebuilt, no parameter default
touched, nothing flashed. `SPEEDUP 1`, `GDLY 1000`, `PMAX 1.2`, `VMAX 3`, `TMAX 10`, the
committed commissioning set otherwise, one line different per sweep file.

Seven rather than three because the first baseline was not comparable: the initial runs
used the fake's default 0.10 Nm stall while the recorded `HVEL` 2 baseline passes 0.25, and
that is the difference between an endpoint found by the **dwell** path and one found by the
**torque** path. Four matched controls gave both paths a complete series - which also
mirrors the aircraft, where roll is dwell-detected at 0.105 Nm and pitch and yaw are
torque-detected at 0.212.

| HVEL | dwell path | torque path |
|---|---|---|
| 2 | 184.07 s | 175.84 s |
| 3 | 128.00 s  (x1.44) | 119.10 s  (x1.48) |
| 4 | 100.40 s  (x1.83) | 90.60 s  (x1.94) |
| 5 | 83.36 s  (x2.21) | 73.52 s  (x2.39) |

**Travel, midpoint, reconfirmation error and RUN limits are identical across all four
speeds in both sets** - 60.6/60.6/40.6 and 61.4/61.4/41.4, midpoint -0.00, reconfirm 0.000,
limits +-25/+-25/+-15. All six search phases on all three axes in all seven runs, no FAULT.
Speedup is sub-linear because the `HSTL` dwells and the backoffs do not scale, so most of
the saving arrives at the first step: 2 -> 3 is -31%, 4 -> 5 only a further -13%.

`vcan0` was sniffed and the Pos-Vel payload decoded directly: the speed-limit field reads
**exactly the configured HVEL during homing and switches to PVEL at RUN entry**, which is
the `send_motion()` caller-carries-its-own-limit path confirmed on the wire rather than
inferred. The capture also caught ENABLE/CLEAR/ZERO sharing the Pos-Vel arbitration id,
identified by action byte and landing exactly where they should.

**None of this says anything about mechanical impact.** Every endpoint here is a model
stalling against a modelled stop. Approach energy goes as the SQUARE of the speed, so
`HVEL` 5 carries roughly 6x the impact energy of `HVEL` 2 into a real stop; the dwell is
time-based, so a faster axis still presses for the same 1000 ms having arrived harder; and
pitch and yaw cleared `HTRQ` by only 6% on hardware. **`GIMBAL-006` stays OPEN** - it is
open for precisely this.

For the hardware comparison: change `HVEL` only, leave **`SLEW = 2` and `PVEL = 5`
unchanged** along with the gains and every homing threshold, and **step to 3 first** -
largest single gain, 2.25x the impact energy rather than 6x. Recorded as `A35`.

---

## Tools, 2026-12-18 - the unit-test limit that was never there

`A29.11` said the homing phase machine, `homing_endpoint_reached()` and
`run_torque_watch()` could not run in a test binary because they call `GCS_SEND_TEXT`, and
sent every homing case to SITL - about **190 s per case** and some **40 minutes** a
regression. The observation was real; the conclusion was not. A null `GCS::_singleton` is a
missing singleton, not an unreachable path, `GCS_Dummy` is that singleton, and
`AP_PNUSAR/tests/test_pnusar_tx.cpp` had been linking it all along. **The entire limit was
two lines, with a working example one directory away.**

The stopped clock was there too: `AP_HAL_SITL`'s `micros64()` returns it whenever it is
nonzero, so a test binary can own time outright - no sleeping, no wall-clock flake, dwells
and timeouts exact rather than approximately right.

`tests/test_pnugimbal_homing` now runs **23 tests in 7 ms** through the production
`update()`: phase transitions, the travel gate, the torque path and its resets, residual
torque at a reversal, the start window, contact release, separation, RUN torque
supervision, origin invalidation. The logic is the real code; the DRIVE is a model, so this
proves the logic and the SITL runs still prove the integration.

Two things that look like defects are now pinned as deliberate: homing latches **no**
software midpoint offset, because it re-zeros the drive instead, and `run_torque_watch()`
**does not watch the axis being homed**. The second is asserted as current behaviour so it
cannot change silently - not as a claim that it is right. `GIMBAL-006` stays open.

Also two SITL profiles - `fast` for iterating, `hwequiv` as the regression of record - with
speedup pinned at 1, because the fake integrates wall-clock dt over a bus that carries no
clock. **Correction to the first analysis:** at 10x a 300 ms wall-clock reversal delay
spans **3000 ms of simulated time, not 30** - the direction was inverted, and the
conclusion is if anything stronger for it.

**Measured, not estimated.** The `A32`/`A31` campaign took **3539 s (59 min)**: one case
per boot, each sitting out its full duration. `hwequiv` covers the same ground in
**1774 s (29.6 min)**, `fast` in **762 s (12.7 min)**. Most of it is batching - six RUN
cases that each paid ~190 s of homing now pay it once, 1286.6 s -> 390 s - and ending at
the verdict instead of the budget, which is where the abort cases collapse: `J_C`
151 -> 42 s, `J_E` 151 -> 37 s, `J_H` 121 -> 25 s. `GDLY` 1000 is worth far less than it
looks, 13 s a boot against homing's 190.

Two discrepancies settled from source and the kept run artefacts, without rerunning
anything. **`PMAX`** was genuinely mismatched in 99 older runs, which used the 12.5
firmware default on both sides against the aircraft's 1.2 - a 0.0219 deg feedback step
instead of 0.0021 - and is closed in all 62 runs from `A31` onward, which `profiles.sh`
now hard-codes. **`HVEL` 10 for the RUN batch was specified and is NOT implemented**: every
parameter file carries `HVEL` 2. It would save roughly another 150 s, against the 897 s
batching already saved, and it would shrink the homing start window from 4500 to 4100 ms -
which is precisely why `fast` must not be the regression of record.

Batching the cases found three harness defects, recorded in `A34.5`.

**All fourteen homing abort paths now run, on all three axes** - ten had never been
exercised, and every fault in the campaign had been injected on roll alone. 36 tests in
35 ms, in any order. The needles are the abort reasons rather than the friendlier line
above them, because two paths print "did not set off CW" and only one aborts with it. One of them,
`G012_CASE=H` naming a branch that does not exist and reporting PASS having executed
nothing, is the reason an unknown case now fails loudly.

---

## Docs, 2026-12-18 - Rev4 on hardware: the overshoot is gone and both limit branches fired

Firmware `PNU_OFP V5.1.31 (1329c944)`, log `Homing03_good`. All three axes homed - travel
59.57 / ~59.3 / 40.38 deg, reconfirmation within 0.00-0.02 deg, no FAULT, RUN held for the
remaining ~37.4 s. **The unintended pitch movement after RUN entry did not recur.**

**The measured RUN limits were computed on real measurements and both branches of the `MIN`
fired in one run.** Roll and pitch measured slightly under nominal, so the measured side
won - +-24.78 and +-24.64. Yaw measured marginally over its nominal 20, so nominal won and
gave exactly +-15.00.

**Both endpoint paths fired too.** Roll peaked at 0.105 Nm, below `HTRQ`, so the
travel-gated dwell carried it alone; pitch and yaw reached 0.212, above `HTRQ`, so the
torque path was available for the first time on hardware - and only after travel, as the
gate requires.

**Yaw demonstrated the RC fix a second time, by accident.** The log was not running the
intended commissioning parameters: `MNT1_YAW_MIN/MAX` was `-20/+15`, asymmetric. Stock
mid-stick on that range is -2.5 deg, so pre-Rev4 firmware would have driven yaw there.
Rev4 commanded exactly 0.

Stabilisation, hand-rotated: roll and pitch oppose the aircraft correctly; tracking RMS
0.105 and 0.279 deg, settling to **0.0116 / 0.0130 / 0.0117 deg** stationary. The larger
earth-frame residual is `SLEW` = 2 deg/s outrun by a hand rotation, **not** controller
error. Yaw holds **body-frame zero** - the command stayed exactly 0 through a 5.6 deg
heading change - which is the intended behaviour and is not earth-frame heading hold.

All figures are GIMB feedback against time-aligned ATT records, not an independent pointing
measurement. **Not** verified: extreme-command enforcement of the soft limits (nothing
commanded near them), live trim, full-bandwidth stabilisation, flight, and overtorque
protection on the active homing axis. `GIMBAL-006` stays open. See `A33`.

---

## AP_PNUGimbal, 2026-12-18 - the operating limit comes from what the mount measured

**All three axes homed on hardware for the first time** - roll, pitch and yaw, 59.59 /
59.26 / 40.39 deg of travel, endpoint reconfirmations within about 0.02 deg, midpoint
re-zeroing accepted on all three, `HOMING -> ALIGN -> RUN`. Pitch's mechanical centre is
+3.863 deg from where it powers up, which is the offset the search exists to find.

**Then RUN drove pitch into its stop**, and two separate things had to be wrong for that.

`MNT1_DEFLT_MODE` 3 with no RC channel assigned: `get_rc_input()` returns zero for an
unassigned axis, and **that zero is mid-stick, not "no input"**. Stock RC targeting maps
mid-stick to the midpoint of `MNT1_*_MIN/MAX`, which for the default pitch range of
`-90/+30` is **-30 deg**. Roll and yaw sat still through the same flight only because
their ranges were symmetric. For this mount an unassigned axis now means zero - roll and
pitch earth-frame, yaw body-frame - per axis, with stabilisation untouched, and explicitly
not `NEUTRAL`, which would switch stabilisation off.

And the clamp was nominal. Pitch measured 29.63 deg of half-travel but `MPIT` says 30, so
RUN was free to command 0.37 deg **past the stop** and hold there until torque reached
`RTRQ`. Roll was 0.20 deg out the same way and escaped only because its target was zero.
The operating limit is now `MIN(nominal, measured_half) - MARG`, latched per axis at
homing, cleared with the origin, applied after stabilisation, trim and the frame
transform, and enforced again in the only function that builds a motion frame. Homing is
exempt - it has to reach the stops. When homing was required and nothing was measured,
RUN transmits nothing rather than falling back to nominal.

`MARG` is reused, not duplicated, and applied exactly once: the sweep-plausibility rule
that shares it asks a different question at a different time.

**`RTRQ` protection is hardware-verified** - 0.608 Nm against 0.600, `RUN -> FAULT`, all
three disabled, re-homing required. It fired in RUN, where every axis is supervised; it
would not have fired during a homing seek. `GIMBAL-006` stays open. PNU_OFP V5.1.31
unchanged. See `A32`.

---

## AP_PNUGimbal, 2026-12-18 - the travel gate now covers the torque path too

**Roll homed on hardware, which validates the previous entry's correction on real drives:** CW
+34.58, CCW -25.01, travel 59.59 deg, midpoint +4.78, peak torque 0.105 Nm, complete at 90.054 s,
and the post-homing hold stayed within about +/-0.04 deg throughout.

**Pitch then found the half of the gate that was missing.** The previous change gated the
angle-only dwell and left the torque confirmation open, on the reasoning that torque is
independent evidence of contact. It is - but not about the stop an axis is heading for while it
is still pressed against the one behind it. Pitch entered SEEK_CCW at 0.2076 Nm on the CW stop,
and five FRESH samples of that residual contact confirmed `HTRQ` about 50 ms later with 0.023 deg
of movement. The confirmation counters ARE reset at the phase change, so nothing was inherited;
the readings were new, and the stationary test passed because the axis really was stationary.

The separation check added in the previous entry rejected the candidate - zero degrees from the
CW endpoint - so the aircraft faulted safely rather than backing off into its own stop.

**Neither path may now accept an endpoint before the axis has travelled `HRTOL` in the commanded
direction, and the torque evidence is dropped when the gate opens** - every sample in the counter
was taken while leaning on the stop just left.

**This is not a torque protection, and nothing about what bounds a push has changed.** During a
seek the pushing axis is supervised by the 4500 ms start window and nothing else - `RTRQ` has
never watched the homing axis during its own homing, which is pre-existing and deliberate because
contact is the point of a seek. A backoff adds the contact-release check; the other two axes are
supervised by `RTRQ` throughout. So a blocked axis now fails in 4.5 s instead of after a 62 s
sweep, which is an improvement and NOT the verified torque protection `GIMBAL-006` wants.
`HTRQ`, `RTRQ`, `HVEL`, `HRTOL`, the 4500 ms window, the plausibility bounds, MIT and the GCS work
are all unchanged.

The defect reproduces against the previous binary - SEEK_CCW accepting the same position
RESEEK_CW had just accepted, 86 ms later - and the same plant now completes homing on all three
axes with genuine endpoints still found by the torque path. PNU_OFP V5.1.31 unchanged. See `A31`.

---

## AP_PNUGimbal, 2026-12-18 - a stop is not an endpoint until the axis has left the last one

**The first two hardware boots with homing enabled found two faults, and neither was in the
homing algorithm.**

**`PNU_GZRO = 1` with `PNU_GRUN = 0` refused the whole gimbal backend.** `init()` returns false,
`_gimbal` stays null, and `AP_Mount_PNUGimbal` reports `no gimbal on CAN, check
CAN_Dn_PNU_OPTS bit 1` - naming the wrong parameter, because it cannot see the real reason. The
chain is `GMOV` -> `GZRO` -> `GRUN`, and `GRUN = 1` is itself refused when `HOME = 1`, so turning
homing on made a retained C2-B `GZRO = 1` unsatisfiable. **Fixed by a parameter change,
`GZRO = 0`, confirmed on hardware** - no code change. For production homing: `GRUN 0`, `GZRO 0`,
`GMOV 0`, `GCMI 0`.

**Production INIT then worked on hardware** - feedback from all three axes 18 ms after INIT,
before any motion command - so the proposed Pos-Vel wake frame is **withdrawn** as unnecessary.

**Then roll accepted the stop it was standing on as the opposite endpoint.** SEEK_CCW ran for
exactly 1.000 s - exactly `HSTL` - travelled 0.049 deg and advanced with torque at a fifth of
`HTRQ`. In Pos-Vel the angle-only dwell was an INDEPENDENT acceptance path: it asks whether the
axis has stopped, never whether it started, and an axis resting on the stop it was told to leave
satisfies it perfectly. The leash makes that stationary period normal - it caps position error at
1.0 deg, which caps the drive's restoring effort, so reversing off a loaded stop is slow by
design. The overtorque protection caught the consequence two phases later and worked correctly.

**The dwell now needs travel.** In Pos-Vel it may accept a stop only once the axis has moved
`HRTOL` in the COMMANDED direction since the phase began - signed, so creeping the wrong way
proves nothing - and the dwell starts where the axis set off rather than at the phase boundary.
No new parameter: `init()` already guarantees `HRTOL` is smaller than the backoff. **MIT is
untouched.** A bounded start window, `lead/HVEL + 2 x HSTL + SLACK` (4500 ms at the defaults),
replaces the 62 s sweep timeout for a blocked axis, on the backoffs as well as the seeks.
Appendix 1 item 5's travel bounds are now asked of a CCW candidate when it is proposed rather
than four phases later, whichever path produced it. And the dwell path announces itself - it used
to accept an endpoint in silence, which is why the hardware false endpoint left no trace.

`HTRQ` was NOT raised. Torque never reached it at a real stop on this hardware - 0.105 and
0.110 Nm against 0.2 - so the designed primary evidence is not being produced and the travel gate
is the only evidence left, not a second opinion. Recorded in `GIMBAL-006`.

**A fault in the test rig, found while verifying this.** `run_all3.sh` never passed `PMAX`/`VMAX`/
`TMAX` to the fake, so a parameter file setting the hardware's `PMAX = 1.2` left the fake on 12.5
and the FC read every position through a factor of ten with nothing reporting a problem. Two
reproduction runs were void and were discarded. The three ranges now come from one place, as the
mode bits already did.

**Verified in SITL over eight cases, each run alone in its own directory**, every one using the
aircraft's parameter set. The defect reproduces against a pre-fix binary - roll accepts a false
endpoint at the CW stop and then spends 62 s backing off into it. After the fix: normal homing
completes (RUN at 189.7 s), **an axis stationary for longer than `HSTL` at every reversal still
completes** (216.1 s), a genuine endpoint below `HTRQ` completes (198.3 s), reconfirmation after
a backoff completes (205.6 s) - and the four failure cases each fail fast with an accurate
diagnostic: blocked after reversal at 4.5 s, a contact that never releases at 30.1 s, an
obstruction short of the real stop caught in `seek CCW` at 49.3 s, and an axis booted on its own
stop at 4.5 s. 191 C++ and 153 Python tests pass.

PNU_OFP V5.1.31 unchanged. See `A30`.

---

## GCS_PNU, 2026-12-18 - TM5 follows AVOID_ENABLE; PNU_GCS_COMPAT gains a standard-GCS mode

**The problem was never malformed frames.** Mission Planner read 63% link quality against this
firmware and 99% against stock 4.7.3 on the same hardware, with unknown-packet reports, CRC
failures and a dataflash download that timed out. A tap that validates against the **PNU
dialect's own CRC_EXTRA** read **145 PNU frames with zero CRC failures**. A receiver without the
dialect cannot look up CRC_EXTRA, so it cannot validate the frame and counts the packet as
**lost** rather than skipping it: link quality becomes `1 - (PNU share of the packet rate)`.
That is why switching messages off raised the figure step by step - 63 to 75 on TM2, 75 to 85 on
TM50. Corruption does not improve in proportion to how many message types you disable.

**TM5 51005 now follows `AVOID_ENABLE`**, read live, no reboot, at every compat setting. It had
been transmitting at 10 Hz regardless, reporting that a switched-off function had found nothing.

**`PNU_GCS_COMPAT = 2` suppresses all seven PNU messages** - TM1, TM2, TM3, TM5, TM50, TM60,
TM61 - for a standard MAVLink ground station. Default stays **0**; 3 and above still transmit
normally, so an undefined value never silently costs telemetry. Decided once at the top of
`try_send_message()`, which catches `SET_MESSAGE_INTERVAL` as well as the scheduler hooks.

**Transmission only.** CAN polling, ECU decode, engine commands, the start interlock, ENERGYCFG,
gimbal homing, Pos-Vel RUN, AP_Mount stabilization, PNU trim and every dataflash record are
unchanged at every setting.

Verified in SITL with CRC checking, each run in its own directory. At `COMPAT = 2` a **stock
`ardupilotmega`** client saw **0 BAD_DATA events**, 28 standard message types, parameter read
and write, and `LOG_ENTRY` (1,110,016 bytes) and `LOG_DATA` both succeeding - the operation that
failed on hardware. See `GCS-006`. PNU_OFP V5.1.31 unchanged.

**HARDWARE VERIFIED 2026-12-18, firmware `5628408800`, CubeOrangePlus and Mission Planner.**
`COMPAT = 1` read ~90%; changing it to **2 with no reboot** took the link to **~99%**
immediately. The BAD CRC errors disappeared and **dataflash log download worked normally**.
Standard-GCS compatibility, the runtime transition and log download are hardware verified; the
CRC errors are resolved in this test configuration, which is a result rather than an identified
mechanism - **no serial capture was taken**. Stage 5 Pos-Vel homing remains unverified on
hardware and is unrelated to this fix. See `GCS-006c`.

---

## AP_PNUGimbal, 2026-12-17 - GIMBAL-005a stage 5: Pos-Vel homing, torque supervision, trim

**Verification pass, 2026-12-17.** 221 C++ tests and 146 Python tests pass (367). Four SITL runs,
each in its own output directory and run one at a time:

| run | result |
|---|---|
| all three axes **reversed** (`DRLL`/`DPIT`/`DYAW` = 1) | travel 62.0 / 62.0 / 42.0, mid -0.0, RUN at 176.9 s, no faults - identical to normal direction, as an encoder-frame search should be |
| trim and stock-neutral exclusion | `MNT1_NEUTRAL_*` = 20 deg moved nothing, NEUTRAL mode moved nothing, `TRRL` = 4.0 moved roll to 3.92 deg without a reboot |
| `RTRQ` fault injection | -0.90 N.m on roll -> `roll torque 0.901 Nm over 0.600 in RUN`, FAULT, all three disabled, origin invalidated, no restart |
| target ownership | +12 deg commanded mid-search left travel at 62.0 / -0.0 on both axes, then took effect at RUN entry; a later -8 deg followed |

Nine unit tests cover all eight direction combinations with asymmetric non-zero midpoint
offsets. **Stabilization direction is verified from source only** - identical to stock
`AP_Mount_Servo`, subtraction sign confirmed - and not against a moving vehicle; see A29.18.
`GIMBAL-006` stays open: `RTRQ` bounds how long the FC keeps asking, not what the drive applies.

**Correction during stage 5 verification.** Pos-Vel homing transmitted `PVEL` as its speed limit
instead of `HVEL`, so the approach-speed parameter had no effect and homing ran at ~8.9 deg/s
whatever `HVEL` said. `send_motion()` now forwards a positive velocity field as the Pos-Vel speed
limit and keeps zero meaning `PVEL`, so mount targets are unchanged. Measured at 1.91-1.92 deg/s
against `HVEL = 2.00`. See A29.10, which also withdraws an earlier wrong diagnosis blaming the
`HDLT`/`HSTL` stall detector.

**Pos-Vel homing.** `homing_supported()` accepted MIT alone, because MIT bounds the push into a
stop from the CAN frame itself - `kp = 0` makes the seek velocity-style, so at stall the torque
settles at `HKD * HVEL` whatever happens next. Pos-Vel has no such bound, so it needed its own
before it could home: **the leashed ramp**, which never commands more than
`AP_PNUGIMBAL_HOMING_LEAD_DEG` beyond the measured angle and advances only on a NEW feedback
frame. Blocked, the command stops one lead ahead and the torque settles with the position error
instead of ramping until something inside the drive saturates.

The phase machine is untouched - same sweeps, same backoff, same independent reconfirm, same
`HTOL` travel validation, same midpoint latch. The endpoint test gains a second half in Pos-Vel:
`HTRQ` confirmed on five distinct samples AND the axis stationary. Both are required, because a
ramp dragging a payload up against gravity loads up without having hit anything.

**Five distinct samples, never a timer.** The counter moves only when `frame_cnt` moves, and
anything under threshold, stale or invalid returns it to zero. About 50 ms at 100 Hz, against the
1000 ms `HSTL` dwell this deliberately does not use.

**`RTRQ` supervision** faults the mount on confirmed abnormal torque in every state but an
endpoint seek. **It is detection, not limitation** - nothing here bounds what the drive applies,
and the fault it raises disables every motor, which releases a gravity-loaded axis rather than
holding it. `GIMBAL-006` stays open.

**Trim.** `TRRL`/`TRPT`/`TRYW`, added once in the mount frame ahead of the mechanical clamp and
the slew limiter, re-read at 2 Hz. Homing never sees them. **The stock `MNT1_NEUTRAL_X/Y/Z` no
longer reach this backend at all** - they are an angle target in stock AP_Mount and a trim is an
offset, and one parameter cannot honestly be both.

**Verified in SITL and unit test only. No hardware has run any of it.** 171 unit tests, 146
Python, Pos-Vel homing complete on three axes in 35.0 s with every endpoint found by torque, MIT
homing unchanged against its 2026-12-06 reference. **`HVEL = 2` faults in BOTH modes** on the
pre-existing stall detector - see ISSUES A29.10 before any powered attempt at that speed.

---

## AP_PNUGimbal, 2026-12-17 - the C2-B bench waveform is an offset cosine; the moving-axis tracking bound is its own constant

A Yaw gain-tuning trial at SLEW 5 faulted 0.44 s into the movement on C2B tracking error at
-1.23 deg and disabled all three drives, having completed at SLEW 2 on the same gains. The
threshold was measuring the lag, not detecting a defect: at Yaw's 325 ms equivalent lag the
arithmetic predicts the fault at 0.511 s with an error of 1.205 deg, against 0.44 s and
-1.23 observed, and the same model reproduces the nine Roll hardware runs' RMS to within
1-6 % across a 15x range of rate.

The bench trajectory is now theta = DIR*5*(1 - cos(2*pi*t/T)) with T = 2*pi*sqrt(50)/SLEW,
travelling 0 -> +/-10 -> 0 on one side of zero. Peak rate falls to 0.7071*SLEW while peak
acceleration is held at SLEW^2/10, identical to the centred sine it replaces, because
acceleration is what the position loop must find torque for. The larger change is the
endpoints: a centred sine is fastest where it is at zero, so every profile used to begin at
full commanded rate and end with a step from SLEW to nothing, which is where the stopping
transient measured on Roll at up to 0.918 deg came from. In SITL that transient is now gone -
0.0109 deg, the resting noise floor, on every axis at every window from +0.1 s to +2.0 s.
PNU_GIMBAL_BENCH_NEGATIVE, default 0, selects the negative sweep at compile time.

The one tracking tolerance became two, and that split is the whole of the relaxation. The
1.0 deg bound was applied to all three axes alike - to the axis under a trajectory and to the
two holding their stationary targets - so widening it for tuning would have widened the held
axes' bound too. The moving axis now has its own 3.0 deg; held axes keep 1.0 deg; the 200 ms
dwell is unchanged for both. The new constant is read only where a trajectory is actually
executing on the axis - selected by _state == State::C2B_MOVING, which is reachable only
inside #if PNU_GIMBAL_BENCH_MOVE and only on a build whose output gate is open. So it is
unreachable in a production build, and a dry run keeps 1.0 deg on every axis, as does the
settle window and every axis not currently being driven. The selector reads the state
rather than the commanded rate on purpose: an offset cosine is momentarily stationary at
its reversal, which is where a lagging axis is furthest behind. A change of bound re-arms
the 200 ms dwell rather than inheriting it.
3.0 deg is an authorised bench tuning bound and not a tracking acceptance criterion. Nothing
else moved: stationary displacement, wrong-way, overrun, measured envelope, freshness,
oscillation, the C2-A watchdog and the 0.5 deg settling interlock are all as they were.

Five rates in SITL: 2, 5, 10 and 20 deg/s now complete all three axes and settle, where the
old waveform interrupted at 10, 20 and 30. RMS error is about 25 % lower at the same SLEW.
SLEW 30 is INTERRUPTED, and the cause is worth more than the result - the overrun rule fired
at exactly T/2, the command reversal. That rule cannot fire while the command rises, and lag
does not survive a reversal because tracking error is proportional to command velocity, which
is zero at the turning point. What remains there is the acceleration residual, about
tau^2*alpha, which predicts 0.484 deg at SLEW 20 against a 0.5 deg bound and 1.089 at SLEW 30:
passes barely, then fails, exactly as observed. The overrun rule therefore bounds
tau^2*alpha < 0.5 deg and IT, not the tracking bound, is the binding constraint on every axis.
Yaw's ceiling at the tuning gains is SLEW 6.9, not the 13.1 the tracking arithmetic alone
suggests, so raising the tracking bound does not open SLEW 10 for Yaw - the next rung needs
less lag, not a wider bound. An independent rule, untouched by this change, binds first on all
three axes.

GMOV = 0 in the same binary still gives STANDBY -> INIT -> ALIGN -> HOLD -> RUN, stopping at
RUN, with zero C2-B statustexts and all 11519 Pos-Vel commands at p_des exactly 0.0. 153 unit
tests pass on all six profiles, each built fresh and verified from the artifact.

No hardware has run this waveform. The SITL plant lags 110 ms where Roll lags 34, so the
hardware ceilings above are arithmetic from measured lags rather than measurements.
GIMBAL-006 remains OPEN: nothing here establishes a continuous torque or stall limit, and a
wider tracking bound permits a larger position error, which a position loop turns into a
larger torque demand. The wider bound was briefly selected by the profile phase, which
would have applied it to a dry run's nominally-moving axis; that was corrected before
commit and is recorded as A28.7.

---

## AP_PNUGimbal, 2026-12-16 - Yaw-only and Pitch-only bench profiles; the facility is now RETAINED

Roll powered dynamic response is COMPLETE and PASSED - nine runs, operator-supplied and
externally analysed, recorded as A26. Every run completed its cycle and produced no fault.
The equivalent lag is flat at about 34.4 ms across a 15x range of rate while RMS error
scales with SLEW, giving RMS ~= SLEW * 0.0345 / sqrt(2) - an empirical description of the
tested response, not an identified physical model. The real drive substantially outperformed
the first-order SITL plant, which faults at 10, 20 and 30 deg/s where the hardware did not;
the fake gimbal is deliberately NOT retuned to match.

Two operator-observed findings are recorded without being overstated. Structural flexibility
excites cross-axis response at higher rates, which matters because the encoder is blind to
it: motor feedback measures motion relative to the motor's own reference structure, so when
that structure deforms the encoder reads zero while the payload has moved. And a Pitch torque
ramp to -0.2711 N.m with feedback frozen at +0.024131 deg for 22.24 s while the frame count
advanced, which did not recur on the repeat - intermittent, not erased.

Yaw-only and Pitch-only single-axis profiles are added for per-axis gain tuning, selected by
PNU_GIMBAL_BENCH_YAW_ONLY and PNU_GIMBAL_BENCH_PITCH_ONLY. They share one trajectory
generator and one sequencer with the existing profiles - the selector changes what order(0)
returns, and the moving mask, the settling verdict and the start message all follow because
all three already read active_axis(). No duplicated trajectory code exists. The three
selectors default to 0 and are mutually exclusive: asking for two stops the build, verified
for all four combinations. With none set the three-axis profile is unchanged.

The bench movement facility changes status from a temporary campaign fixture scheduled for
deletion to a maintained, compile-time-gated engineering facility, following the SAR
BenchDebug precedent. Rebuilding a deleted fixture from a changelog entry is how a tuning
campaign loses its baseline. Tools/pnu/test_procedures/C2B_bench_builds.md documents the six
supported configurations, and Tools/pnu/motor_config/gain_tuning_record.md is the per-trial
record - kept separate from the FC parameter record because no drive-side gain is transmitted
over CAN or echoed in any log, so a trial whose gains were never written down is
unrepeatable.

The roll only, PRELIMINARY label is deliberately not retitled now that Roll is complete: that
exact string is in the hardware-tested firmware of 2026-12-16 and rebuilding that build must
still reproduce that binary.

Production is unchanged and verified: 1 757 680 bytes, identical to before, with every bench
string absent. Unit tests 144 in each of the six configurations; C++ 184 and Python 146 for
330 total. Yaw-only, Pitch-only and the All-Axes default were each run in SITL and behaved as
specified, with both inactive axes commanded exactly zero on every frame.

The recurring stale-artifact problem is diagnosed and defended against as A27. Root cause is
upstream and already known - wscript:31 carries ArduPilot's own TODO that --define changes do
not reliably force recompilation - so Tools/pnu/bench_build.sh now deletes the artifact,
builds, and proves from the artifact itself which profile it contains before anything is run
or flashed. A firmware is identified by its strings; a test executable cannot be, because it
contains every profile label as a literal, so B30 makes it print what it was compiled as. That
is the only check whose expectation does not come from inside the binary, and so the only one
that can catch staleness: a planted Yaw-only executable reports PASSED 145 tests under a
Pitch-only request because its own macros are stale too and it agrees with itself. Verified by
negative control. Two further findings are recorded: a pre-existing flaky timing test in
PNUGimbalC2A that fails only under CPU load, not fixed here, and check_c2b_no_movement.py
counting universals by a pattern the capture no longer uses, which is fixed.

Nothing here establishes torque or stall protection. GIMBAL-006 stays OPEN, and the Yaw and
Pitch builds are NOT hardware-verified until the operator supplies physical results.

---

## Docs, 2026-12-16 - first Roll-only hardware run recorded as a DRY RUN

`01_S1_RollOnly.bin`, `V5.1.31` githash `56669cc4`. Operator-supplied and independently
analysed; no BIN file was read here. Recorded as `ISSUES.md` A25 and section 16 of the
readiness checklist.

**It is not a dynamic-response test and must never be cited as one.** The gate was closed, so
no sinusoid was commanded. The operator reports the motion was "not sinusoidal"; the data says
something stronger - there was no commanded movement and no measured movement beyond the
holding noise floor. The worst excursions, 0.04091 / 0.04931 / 0.04511 deg, are **identical to
P4's to five figures**: the same quantised extremes of an axis dithering over the same few
position codes.

**Zero `GIMB.Cmd` and zero `St = 10` are by construction**, confirmed against source rather
than assumed. With the gate closed `bench_deg[]` is overwritten with zeros before use, so the
trajectory is computed, reported and discarded; and the `set_state(C2B_MOVING)` call lives in
the `else` branch of that same gate test, so there is **no path to the state at all**. The
absence of `St = 10` is therefore the designed signature of a closed gate, and its presence in
a future log is the signature of an open one.

**What the run did verify**, which is not nothing: the whole C2-B state machine, profile
generator, sequencer, settling verdict, reporting and supervision ran on real hardware against
three real drives for the first time, and the output stage transmitted zero. Profile timing
matched to **6 ms** - 33.410 s measured against 33.4159 s predicted from `T = 2*pi*A/SLEW`
plus the 2 s settle. The Roll-only variant announced `x1`, ran one slot, started neither Yaw
nor Pitch, and did not restart.

**GTMP on hardware, the first drive temperatures this project has had.** `TMos` 27-28 / 27-29
/ 29-31 C, Yaw consistently 2-3 C warmer. **`TRot` was 0 on every record on all three axes.**
That is **not a validated winding temperature** and is not recorded as one - what is
established is only that the drives transmitted `0x00` in byte 7. The decode is not in doubt,
with unit tests pinning all five boundary values and a separate test proving bytes 6 and 7 are
not swapped. A drive genuinely at 0 C while its MOS reads 28 C is not credible, so the field
is either unpopulated in this firmware or populated only under conditions not met here. Which,
nobody knows - a vendor question on a deferred inquiry. **Finding this out before anyone
depended on it is exactly why GTMP was added.**

**Yaw's feedback deficit reproduced**: 91.52 % response, 100.027 ms worst gap, against P4's
89.78 % and 110.009 ms. Third independent observation, still unexplained. It bears on the
settling rule, which clears its dwell above the 50 ms freshness bound.

**One property recorded, no change made.** `axis_moving[]` is set from the profile phase
without consulting the gate, so Roll was supervised as a moving axis - 1.0 deg with a 200 ms
dwell - while commanded to hold at zero. It cost nothing here, Roll's worst excursion being
24x below even the stricter 0.5 deg hold rule, but a long dry run should not be read as
evidence of stationary-grade supervision. The behaviour is correct for the open-gate case it
was written for.

**Prerequisites: only item 4 moved.** The Roll-only profile is now exercised on hardware.
Torque/stall protection, clearance and release behaviour after DISABLE are untouched - none is
a software question, and a run in which nothing moved produces no evidence about any of them.
`GIMBAL-006` OPEN, gate closed, `PNU_OFP V5.1.31` unchanged.

---

## AP_PNUGimbal, 2026-12-16 - the Roll-only preliminary profile, prepared with the gate shut

Nothing yet knows whether the 1.0 deg tracking bound suits this hardware: P4 was stationary,
so no moving lag was ever exercised, and the SITL figures belong to a simulated plant that is
not this drive. Roll carries position KP 53.6 against 8.04 and is the best balanced of the
two gravity-loaded axes, so it is the axis most likely to track - and its result is what
decides whether the softer Pitch and Yaw should be commanded to move at all.

`PNU_GIMBAL_BENCH_ROLL_ONLY`, compile-time, default 0: `SLOTS` 3 -> 1 and `CYCLES` 2 -> 1.
`order()` is one table and slot 0 is Roll, so the variant is that table stopped after one
slot - no reordering, no second code path. Amplitude, `SLEW`, `PVEL`, the settle interval,
supervision and the trajectory arithmetic are untouched. **No runtime parameter and no
movement-request interface**: an operator choosing at runtime which axis moves is the thing
this architecture exists to avoid. The committed three-axis profile is what any build
produces unless the second define is given.

**It authorises nothing.** Which profile runs and whether it reaches a motor are independent
- `PNU_GIMBAL_BENCH_OUTPUT` is still derived from the board and still 0 on every hardware
build. That separation is why this could be prepared now rather than bundled into the gate
change, which stays a separate reviewed decision after the physical prerequisites.

**Verified.** 141 backend tests in **all three configurations** - production, bench, and
bench plus Roll-only. `B25` pins which profile a binary carries, in both directions; `B26`
asserts that axes outside the built slots are never commanded away from zero. `B3`, `B4`,
`B5`, `B8`, `B20` and `B24` were rewritten against `CYCLES` and `SLOTS` rather than hardcoded
2 and 3, so they now assert whatever profile was built instead of only the default one.
SITL `R1` at `SLEW 2 PVEL 5`: `sine A=10 deg x1`, `order roll only, PRELIMINARY`, Roll swept
once, settled, complete at 38.15 s, **no Yaw or Pitch start line**. SITL `T3` confirms the
default profile unchanged at 86.1 s, three axes settled.

Regression C++ 181 (backend 141, cubemars 12, pnusar 28), Python 146. CubeOrangePlus
production **1 757 680 / 208 392, byte-identical**; bench 1 759 524; bench plus Roll-only
1 759 528; the authorisation string absent from all three. `PNU_OFP V5.1.31` unchanged.

One defect caught in the process and fixed before commit: a line-continuation backslash
ending a `//` comment, which `-Werror=comment` rejects on the ChibiOS build but SITL does
not. The hardware builds above were forced to relink to catch it.

---

## Docs, 2026-12-16 - readiness checklist for the first powered run, and three corrections

Section 15 lists the five outstanding prerequisites and classifies each by what resolves it:
`GIMBAL-006` torque/stall (open), mechanical clearance (physical measurement), behaviour
after an all-axis DISABLE (operator action), the Roll-only preliminary profile (software),
and the production/bench firmware distinction (the one remaining software change).

**Three corrections to the first draft of that section, all operator-raised.**

`GIMBAL-006`: the draft implied that proceeding on an operator decision was effectively the
only route left. It is not. The vendor inquiry being deferred closes one door, not all of
them - an independently validated MEASUREMENT (characterising the drive's current limiting
on a bench with instruments this project trusts) and an independently validated protection
STRATEGY (a bound established outside the drive's unverified mechanisms) both remain open,
undesigned but not ruled out. Risk acceptance is not technical verification and closes
nothing. `GIMBAL-006` stays open under all three.

Clearance: the draft said the Roll-only run needs clearance on Roll alone. **Wrong.** The
variant removes the commanded SWEEP from Pitch and Yaw; it does not remove those axes from
the test - they stay powered and actively held, and a fault disables all three. Three
questions now kept apart: commanded sweep clearance (the running axis), unexpected-motion
clearance (**all three, every run**), and release behaviour after DISABLE (all three,
simultaneously). The second is the one the draft lost, and `GIMBAL-001` exists precisely
because on 2026-12-14 two axes travelled about 30 deg to their stops while the FC commanded
no movement at all.

The 10 deg figure: it is a COMMANDED amplitude, not a verified bound on displacement.
Overshoot at the stop is unmeasured; tracking error at the fault transition has no
established upper bound; a drive-side reference error is bounded by the stops and nothing
else. Clearance and support are to be sized for an axis that may end up well past 10 deg.
No replacement number is offered, because none is justified.

Also corrected, section 14.9: the claim that SITL's coarser position quantisation makes it
the more conservative environment for oscillation detection. It cuts both ways - coarse LSBs
can manufacture direction reversals from dither no physical motion produced, and can mask an
oscillation below a few LSBs. SITL's quiet result is evidence about SITL and a bound in
neither direction.

No parameter, algorithm, gain, trajectory, control-rate or GTMP change.

---

## AP_PNUGimbal, 2026-12-16 - the C2-B bench sequence requires VERIFIED continuous settling

Before this, the bench profile advanced from one axis to the next when `SETTLE_MS` elapsed,
full stop. `_bench_settled` existed but only chose a word in a status message - a Roll that
ended its sweep parked off target still started Yaw moving. It was caught one tick later by
the stationary rule only because that rule and the settle tolerance happen to share the
0.5 deg constant: an accident of two equal numbers, not an interlock.

The slot now advances only on a verdict taken from current feedback. `settle_judge()` is the
dual of `track_error_fault()` and reuses its `TrackState`: the axis must be within
`C2B_HOLD_TOL_DEG` (0.5) of its approved stationary target CONTINUOUSLY for
`C2B_TRACK_DWELL_MS` (200), over DISTINCT samples no older than `C2B_FB_MAX_AGE_MS` (50).
No new constant, no new parameter. Because the accumulator clears on any out-of-tolerance
sample, a non-zero accumulator is always an unbroken run ending at the latest sample, so
testing it at the end of the window asks the right question with no latch.

**Stale feedback CLEARS the accumulator** - operator decision, and the opposite of what the
tracking dwell does. The two ask opposite questions: tracking error asks whether a fault has
been PROVEN and must not convict an axis over an interval nobody watched, so it pauses;
settling asks whether stability has been proven, and an unobserved gap is not evidence of
stillness. The two failures are reported apart, because an axis measured off target and an
axis whose link was too broken to judge are not the same finding - and only the first is a
statement about the mechanism.

On failure the profile enters a terminal `FAILED` phase that commands exactly what `DONE`
commands: every axis at its approved stationary target, nothing moving, no restart. It adds
a reason to stop and no new hold behaviour, and raises no fault of its own - any fault that
follows comes from the existing supervision, unchanged.

**Verified.** 139 backend tests, up from 125; the nine `PNUGimbalSettle` cases pin the dwell
and the twenty before them the gate. SITL, bench build: `N1` normal - three axes settle,
sequence completes in 86.1 s, unchanged; `N3` 0.75 deg injected into Roll's settle window
(above the 0.5 settling band, below the 1.0 tracking tolerance - exactly the gap that used to
advance silently) - `settling failed`, then the existing hold rule faulted it; `N4` feedback
degraded to 18 Hz against the 50 ms bound - `settling unverified`, and **no fault at all**,
which is correct because nothing was measured. In both, Yaw and Pitch carried zero non-zero
`p_des` for the entire run and no next-axis start line was emitted.

**A prediction recorded before the hardware run:** P4 measured a worst Yaw gap of 110 ms
against this 50 ms bound, so Yaw may report `settling unverified` on hardware while sitting
mechanically still. That is the honest outcome, and the reason the two reasons are separate.

Regression: C++ 179 (backend 139, cubemars 12, pnusar 28), Python 146. A19 `S1` and `S10`
with `GMOV = 0` unchanged - zero `C2B` lines, 3 `SET_ZERO`, the C2-A abort message identical.
CubeOrangePlus production **1 757 680 / 208 392, byte-identical** - the change lives inside
`PNU_GIMBAL_BENCH_MOVE`. Bench-on-hardware 1 759 516. The movement gate is untouched and
still folds to a compile-time false on every non-SITL board. `PNU_OFP V5.1.31` unchanged.

---

## Docs, 2026-12-16 - the C2-B stopping transient, measured where it could be

The profile ends at zero position with its commanded velocity at maximum, so the switch to a
stationary command steps the commanded rate from `SLEW` to zero. The operator asked how the
1 deg tracking rule meets that. Section 14 of the readiness checklist answers it and keeps
four routinely-conflated quantities apart: the command velocity DISCONTINUITY at start and
stop, the tracking LAG at interior crossings, the stopping TRANSIENT itself, and completion
of the settling DWELL.

**The answer is that at 10, 20 and 30 deg/s it never meets it.** `|theta_dot|` reaches `SLEW`
at every zero crossing - `t = 0, T/2, T, 3T/2, 2T` - so the stop is the fifth of five equally
fast crossings, not a worse one. What is unique to `t = 0` and `t = 2T` is the discontinuity,
which makes the START the same event mirrored, and it comes first. Measured: at SLEW 20 and
30 the run faults on the STARTING discontinuity after 0.302 s and 0.240 s; at SLEW 10 at the
first full-cycle crossing, 6.405 s in. **The stopping transient at those three rates is
therefore UNMEASURED** - not small, not bounded: unmeasured.

Where the run survives, the stop is measured and is not the worst moment: peak error over the
sweep is at or above the error at the stop in all six completed axes (SLEW 2: 0.21-0.26 deg;
SLEW 5: 0.46-0.85 deg), and the settle dwell completes 0.216-0.240 s into a 2.000 s window.

**Overshoot is NOT measured and the SITL zero means nothing.** All six axes decay
monotonically and never cross the target - but the simulator commands velocity proportional
to position error with no inertia term, so it CANNOT overshoot. A zero there is structural,
not an observation. The real axis has rotor inertia 0.000133 kg*m2 plus payload and a
drive-side loop with Damping Factor 4 or 10.

Two operator-facing findings. **`GHLD.MxD` is useless for this and will look alarming**:
measured 9.9996 deg on all three axes during a SLEW 2 run, which is the commanded amplitude,
not an error - `MxD` is displacement from the hold reference frozen at HOLD entry. Tracking
error is `GIMB.Pos - GIMB.Cmd` at 50 Hz, max 0.2643/0.3347/0.2770 deg over 9266 MOVING
samples per axis. If the hardware transient is faster than the simulator's 100 ms, 50 Hz may
undersample its peak; nothing is proposed, the first run will show it.

Also recorded: SITL used `PMAX = 12.5` on both sides - the firmware default, which the fake
drive shares - while the hardware uses 1.2. Commands are unaffected (Pos-Vel carries float32
and no `PMAX` scaling); feedback quantisation differs, 0.0219 deg per LSB in SITL against
0.0021 on hardware. SITL is thus the HARSHER environment for the 0.05 deg oscillation
deadband, and no SITL case is invalidated or being rerun for the difference.

An earlier pass of this analysis decoded the capture at `PMAX = 1.2`; the figures above use
12.5. Nothing previously reported depended on the wrong value.

No trajectory, threshold, parameter, gain or gate change. The 2 s settling window stays
provisional. `PNU_OFP V5.1.31` unchanged.

---

## AP_PNUGimbal, 2026-12-16 - GTMP records the drive temperatures the driver was discarding

`decode_feedback()` has always read `Data[6]` and `Data[7]` into `driver_temp_c` and
`motor_temp_c`. The 2026-12-16 utility readback confirms both byte positions and the official
manual confirms the values are signed, so the existing `int8_t` cast is correct. **Nothing read
either value** - no protection, no status handling, no log - so the data arrived at 100 Hz and
was dropped.

`GTMP : TimeUS, I, TMos, TRot`, **1 Hz per axis**, a separate record rather than more `GIMB`
columns: `GIMB`'s fifteen fields are a stated verification property and every existing analysis
assumes them, and `GCMI` already set the precedent for exactly this situation. Temperature is a
far slower quantity than anything in `GIMB`, so sharing 50 Hz would cost fifty times the rows to
say the same thing.

**Observation only.** No parameter, no threshold, nothing reads `TMos` or `TRot`, and
`GIMBAL-006` is untouched - the drive has its own `OT` setting and its own `0xB`/`0xC` fault
codes. This records what they would otherwise be the only evidence of. Sensor location, response
and accuracy are unestablished: the rows are what the drive said, not a validated measurement.

Rows are gated on the driver's existing `fb.valid`, so an axis that stops reporting stops
producing rows rather than repeating a stale reading once a second. Verified in SITL: `GT1` 1 Hz
on three axes; `GT2` last row 0.7 s before `feedback lost` and none after; `GT3` signed values
100/-1 then 127/-128 recorded exactly. Two unit tests cover the signed boundaries 0x19, 0x64,
0x7F, 0x80, 0xFF and that the two bytes are not swapped.

CubeOrangePlus 1 757 680 B, +160 B. No gains, no parameters, no `GIMB` change, movement gate
still closed, `PNU_OFP V5.1.31` unchanged.

---

## Docs, 2026-12-16 - drive readback, and three corrections to the readiness checklist

All three installed drives read with the vendor utility, read-only, spare fourth excluded.
`Tools/pnu/motor_config/2026-12-16_readback.md`. **The P4 gains are confirmed to be in the
drives**, `PMAX`/`VMAX`/`TMAX`/IDs match the FC, the seven fault codes match `status_str()`
exactly, and the temperature byte positions match what the decoder already assumed. Motor model
parameters are newly on file. **`SpeedLimit` is not common across the three** - 53.4674 /
52.23703 / 53.63339 - so the single value previously recorded was never true of all of them.
**Firmware revision was not displayed and remains unread.**

`Overcurrent`, `CAN Timeout`, `Acc`/`Dec`, `SpeedLimit` and `OT` are confirmed as numbers and
remain unresolved as quantities. **`GIMBAL-006` stays OPEN**: the existence of `0xA` Overcurrent
and `0xE` Overload codes establishes that the drive reports those categories, not any trigger
criterion or protection performance. A fault code is a report, not a bound.

Three corrections to claims the checklist made. **`PVEL` below `SLEW` is not invisible to the
FC** - the resulting lag shows up directly in `GIMB.Pos - GIMB.Cmd`; what is unobservable is
that `PVEL` rather than the gains or an obstruction caused it. **Preserving the status nibble is
not coverage of transitions** - `GIMB` samples at 50 Hz against ~100 Hz feedback, so a transient
can leave no trace there; the coverage comes from `report_status_change()`, which runs in the
frame handler on every accepted frame, making `MSG` the authoritative record. And **`SpeedLimit`
"will not bind"** is withdrawn, because it assumed a unit.

Also records a finding: **a NOT-settled axis does not stop the bench sequence.** The slot
advance is purely time-based and never consults the settle result, which itself only latches
whether the axis was ever within tolerance at any instant. It is caught one tick later by the
stationary rule, but only because both happen to use the same 0.5 deg constant - an accident,
not an interlock. Correction proposed, not made.

---

## How to read the verification entries

Verification is labelled by the strongest evidence that actually exists. These are not
interchangeable and must never be promoted:

| Label | Means |
|---|---|
| **Build** | compiles, including the optional-feature guards. No execution |
| **Unit test** | C++ gtest or Python test, offline, no vehicle |
| **SITL** | executed in simulation, usually against the fake CAN devices in `Tools/pnu/sitl_can/` |
| **Bench** | executed against real hardware on the ground |
| **Flight** | executed in the air |

A feature exercised only in SITL is **not** hardware-verified. Entries say so explicitly.

---

## Docs, 2026-12-15 - P5 revised to a session-local reference, and the stop sweep withdrawn

`PNU_OFP V5.1.31` unchanged. **Design proposal only. Nothing implemented, nothing authorised.**

**Two withdrawals, the second more serious than the first.**

**The precise mechanical centre is withdrawn.** The original P5 required five precision
establishments per axis, reproduced at every boot, before anything else could start. It made offline
software work wait on a measurement campaign, and reproducing an exact mechanical midpoint before
every boot is not practical. **P5 now separates a session-local motor zero - established by the
hardware-verified `GZRO` sequence, valid for one session, carrying no absolute meaning - from a
calibrated mechanical zero, which stays with `GIMBAL-007`.** C2-B development and SITL need only the
first.

**The manual mechanical-stop sweep is withdrawn as incoherent.** The previous revision asked the
operator to move each axis to both stops **by hand with the drives unpowered** and **read the
reported position from the GCS**. **Those two things cannot both be true.** An unpowered drive does
not answer on CAN, so there was no reading to take - and the clearance argument built on it, that a
shared constant offset would cancel, is withdrawn with it.

**The driver's founding assumption was already known to be wrong**: `GIMBAL-001` is titled *"the
driver assumes the motors feed back autonomously"*. They do not; they answer commands.
Source-confirmed, `send_probe()` in Pos-Vel mode sends position 0 and speed limit 0 **for the express
purpose of eliciting feedback without commanding movement**. Hardware-observed in P4 and earlier:
motor power alone did not produce continuous feedback, and a Pos-Vel command had to be transmitted
first. **Operator-observed and NOT independently characterised**, recorded as recollection rather
than protocol guarantee: DISABLE is understood to be EXIT MOTOR CONTROL MODE, after which feedback
appeared to stop, and UART parameter access appeared to take the motor out of control state. **That
last group is not treated as verified anywhere** - but it is already sufficient to reject a procedure
assuming feedback from an unpowered or disabled motor.

> **`ENABLE` with speed limit 0 is not a free shaft.** Pos-Vel(0,0) is an **energised state holding a
> position**. P4 establishes that it holds still; it does not establish that the shaft is free,
> back-driveable, or safe to move by hand. **There is no mode in which an axis is both freely movable
> and reporting a usable position.**

**Five concepts are separated**: nominal mechanical travel (Roll +/-30, Pitch +/-30, Yaw +/-20 deg -
**design figures, not verified command limits**), actual physical clearance, calibrated mechanical
centre, session-local motor zero, and relative command envelope. **Nominal travel describes the axis;
clearance describes the pose** - an axis booting 25 deg off-centre has 5 deg on one side whatever the
range says. **And physical stops are not mechanical range protection**: a stop halts the payload by
being hit, while range protection stops the command getting there, and `enter_hold()`'s check is
warning-only.

**Clearance is now to be established without touching the stops.** Four candidate methods - design
geometry, external observation, non-contact measurement, and a **test fixture at a known angle well
inside the real stops**, which is the most promising because it converts an unknown measurement into
a known constraint and removes the stops from the test entirely. **None is implemented or
validated.** No contact by hand or under power, no precise endpoint location, no dependence on
feedback in the disabled state, no reproducible absolute positioning, no automatic homing.

> **If adequate clearance cannot be established, that powered test is not authorised - and that is an
> acceptable outcome.** It does not block C2-B software design, implementation or SITL.

The **+/-2 deg** envelope remains **a provisional design candidate only, not an approved hardware
command limit**. Roll and Pitch may carry gravity torque from imperfect balance, so **their initial
positions are not required to match between boots** - which is exactly why a reproducible centre is
impractical. Yaw is approximately vertical and less affected, **which is not immunity** to cable
forces, inertia, friction, installation inclination or cross-axis coupling. **All three axes stay in
C2-B scope.**

The hardware-verified C2-A initialisation is preserved unchanged and is the basis for the
session-local architecture: communication verification, Pos-Vel(0,0), one explicit `SET_ZERO` per
axis, fresh post-zero confirmation, **near-zero rather than exactly zero**, tolerance of later small
offsets, **no positive speed limit before all three confirm**, the stationary HOLD phase, and the
stationary movement watchdog. **`GZRO` stays default 0** and is not expanded into normal flight
operation.

> **A human observer and an emergency disconnect are not a substitute for a verified continuous
> torque limit.** They bound how long a bad condition lasts, not the force applied during it, and
> must never be listed as protection.

Files: `Tools/pnu/test_procedures/P5_temporary_mechanical_center.md`, `CHANGELOG.md`.

**Verification: Source review only**, for the `GZRO = 0` startup trace and the probe behaviour. **The
proposal has not been executed**, no reference has been established, and no hardware was involved.

---

## Docs, 2026-12-15 - the C2-B controlled-movement architecture proposed

`PNU_OFP V5.1.31` unchanged. **Planning only. Nothing is implemented, no parameter is added, no
source is changed.** C2-A remains the hardware-verified stationary baseline and is not modified; the
P4 motor gains are unchanged.

**A latent bug in the previous draft is fixed.** That draft said `C2B_READY` commands position 0.
Consider READY at 0, a move to +5 deg, arrival, then READY again - **entering READY would command a
move back to 0.** Entering a state must never itself cause motion.

The fix is to stop treating "the reference" as one thing. **Five quantities, never collapsed:** the
**immutable session-local zero**; the **approved stationary target**; the **trajectory command**; the
**final requested target**; and the **measured feedback position**, which is compared against the
others and **never assigned to any of them**.

> **The stationary watchdog must never be silently rebased to the measured position.** Rebasing makes
> the error zero by definition - a drifting axis would redefine "correct" every tick, and both
> unintended movement and accumulated tracking error would become undetectable.

A completed movement may advance the stationary target only if it was authorised and accepted,
reached the requested target, converged and settled, **tripped no supervision check**, and had fresh
feedback throughout. **The new target is then the FINAL REQUESTED TARGET, not the measured
position** - which preserves residual error as a visible quantity rather than absorbing it, and with
`Position KI = 0` and imperfect balance there will be a residual. **Returning to zero is a movement
request like any other**, never implicit in a transition.

**Thirteen separable concerns** govern authorisation, from `GMOV` (default 0) through reference
validity, READY entry, explicit request, acceptance, trajectory, completion, hold, explicit
return-to-zero, invalidation, abort, and termination - **which does not exist**, `GIMBAL-010`.
**`GMOV` being enabled must not by itself initiate movement.** Command-source routes are reviewed and
**none selected**; normal mount targets are **rejected**, since that is the path C2-A deliberately
refuses. Existing arming restrictions are preserved.

**An earlier overstatement is corrected.** That draft claimed unexpected-movement monitoring would
detect a drive running away in its own reference frame. **D and E read the same feedback stream, so
they detect inconsistency between command and feedback and cannot detect an error both share.** For
the 2026-12-14 failure E is effective, because the feedback did report the travel. For a *consistent*
frame offset it is blind: the FC sees a perfectly tracked move while the payload travels elsewhere,
and **mechanical stops are in physical reality, not in the FC's frame.**

**Tracking-error thresholds must not be derived from `SLEW` alone.** Twelve contributors are listed,
most unmeasured, and four evidence levels are kept apart - model, provisional SITL settings,
candidate hardware settings, hardware-validated criteria. **P4 establishes nothing at the last two:
it was stationary, so no tracking lag was ever exercised, and stationary RMS is a noise floor rather
than a tracking bound.** No motor-dynamics constant is invented. **The architecture does not depend
on knowing the final numbers** - thresholds are parameters, checks are structure.

**The seven draft parameters are reduced to two for stage 1.** `GMOV` and a provisional `MVENV`;
everything else starts as a compile-time constant, as C2-A's thresholds did. **`MVOSC` is not added
at all** until the oscillation algorithm is defined, since an undefined criterion cannot have units.
**`MVAGE` is deferred pending review against the existing freshness bounds**, and is explicitly
**not** SAR ICD `ATT_FRESH` - different path, different consumer, and neither may be set from the
other.

Files: `Tools/pnu/test_procedures/C2B_design_proposal.md` (new), `CHANGELOG.md`.

**Verification: None, and none applies.** A design proposal. **Not implemented**, no hardware
involved, and its thresholds are explicitly unvalidated.

---

## Docs, 2026-12-15 - the CubeMars inquiry deferred, and its questions classified

`PNU_OFP V5.1.31` unchanged. **Documentation only. Nothing has been sent to the vendor and nothing
will be.**

A useful manufacturer response is not expected within the development timeframe, so **no answer is a
prerequisite for offline software development or SITL.** The document is retained as the record of
what remains unresolved, marked **NOT SENT, DEFERRED**.

> **Deferring the inquiry does not license assuming the answers.** It remains the case that `TMAX` is
> **not** a verified torque limit, `PVEL` does **not** guarantee shaft-speed limitation, overcurrent
> protection is **not** known to be a continuous torque limiter, `SET_ZERO` persistence is
> **unknown**, a small envelope does **not** prevent excessive torque, and a stationary displacement
> abort does **not** provide stall protection. Nor is feedback availability after EXIT MOTOR CONTROL
> MODE established. **`GIMBAL-006` stays OPEN.**

Each question is classified: **two are unresolved protection limitations**, two are **avoidable
through architecture**, one partly so, and five are answerable by our own future controlled
verification.

**The two that remain are question 2** - continuous torque limiting, stall and I2t, which is
`GIMBAL-006` - **and question 7**, whether command and feedback share an origin in position-velocity
mode, which is the common-mode assumption underneath every displacement check the FC has.

**The P5 session-local design retired the zero-persistence questions outright**, which is the one
place a design decision eliminated a vendor dependency instead of waiting on it. Those questions
become unavoidable again for calibrated mechanical zero, under `GIMBAL-007`.

Protection concepts that avoid needing question 2 answered are assessed in P5. **The most promising
is effort-versus-motion supervision** - reported torque rising while measured position does not
change - because it uses data already logged and targets the failure actually observed. **It is
detection, not limitation, and would not close `GIMBAL-006` on its own.**

> **A vendor response being unavailable is not a reason to authorise powered movement.**

Files: `Tools/pnu/vendor_queries/cubemars_gl60ii_2026-12-15.md`, `CHANGELOG.md`.

**Verification: None, and none applies.** A list of questions and their disposition. **Not sent**, no
answer received or assumed.

---

## AP_PNUGimbal, 2026-12-16 - C2-B stage 3 offline: the bench profile, run at five rates

`PNU_OFP V5.1.31` unchanged. **Implemented, built, unit tested and run in SITL through the
production CAN path at all five requested rates.** No hardware ran, no gain changed, no parameter
was added, and the movement gate is false on every board that can reach a drive.

A temporary bench trajectory source behind `PNU_GIMBAL_BENCH_MOVE`, default 0, following the
precedent of `AP_PNUSAR_BenchDebug`. **Two macros, not one**: the output authorisation
`PNU_GIMBAL_BENCH_OUTPUT` is derived as `PNU_GIMBAL_BENCH_MOVE && (CONFIG_HAL_BOARD ==
HAL_BOARD_SITL)`, **cannot be defined externally** - that is now an `#error` - and a second `#error`
fires if it could ever be 1 on a non-SITL board. **Measured: a CubeOrangePlus build with
`PNU_GIMBAL_BENCH_MOVE=1` contains zero occurrences of the authorisation string**, because
`c2b_movement_permitted()` folds to a constant false and the branch is discarded.

The profile is fixed and takes no parameter of its own: `A = 10 deg`, two cycles, Roll then Yaw then
Pitch one axis at a time, a 2000 ms inter-axis settle window, exact zero assigned at each endpoint
rather than trusted from `sinf`, and the period from the existing `SLEW` as **`T = 2*pi*A/SLEW`** -
the **peak** command rate, not `4A/SLEW`, which would give the mean. It runs once per session and
never restarts or retries.

**The C2-A watchdog conflict was resolved by state semantics, not by excluding a check.** The moving
phase now runs in `C2B_MOVING`, the state that already existed for it, and the shared
`zero_diag_watch()` call is scoped to the states it was designed for. **The function itself is
unchanged**; in `HOLD` and `RUN` it runs exactly as it did on the hardware that passed P4. In the
C2-B states `c2b_supervise()` owns the axis and is **stricter while stationary** - 0.5 deg against
C2-A's 2 deg - with measured-side envelope enforcement added. **With `GMOV = 0`, case `G10` still
gives `C2 roll moved 3.99 deg, aborting` and `RUN -> FAULT`, with zero `C2B` lines in the run.**

**Three defects found and corrected, all one mistake:** asking a single tick's arithmetic a question
only the state can answer.

- `is_zero(cmd_step)` meant "the command is stationary" - but a sinusoid's rate passes through zero
  at **every extremum**, so a healthy lagging axis was judged against the hold tolerance.
  Measured: `left its hold, err 0.92 deg, cmd step 0.000 deg`.
- The hold rule is the **one check with no dwell**, and it fired the instant a profile ended, while
  the axis was still 0.53 deg behind a command that had just snapped to zero. The settle window now
  keeps that axis under trajectory supervision, where lag is the tracking rule's business with its
  200 ms dwell.
- The settle verdict was read after the next axis had cleared it, so every axis but the last
  reported *NOT settled*.

**No threshold was retuned.** In each case the number was right and the question was wrong.

**A fourth was caught by the hardware compiler**: a stray `return;` left by removing the old
`C2B_MOVING` stub compiled silently under SITL's gcc and was rejected by the ChibiOS build's
`-Werror=switch-unreachable`.

**Results at the five rates** - `A = 10 deg`, `MVENV = 12`, periodic feedback at 100 Hz:

| `SLEW` | `PVEL` | `T` | Outcome | err RMS | err max | lag |
|---|---|---|---|---|---|---|
| 2 | 10 | 31.416 s | **COMPLETE**, 3 axes, all settled | 0.150-0.155 | 0.280-0.401 | 103 ms |
| 5 | 15 | 12.566 s | **COMPLETE**, 3 axes, all settled | 0.376-0.384 | 0.617-0.685 | 103 ms |
| 10 | 20 | 6.283 s | interrupted, tracking error -1.03 deg | *0.729* | *1.132* | 101 ms |
| 20 | 30 | 3.142 s | interrupted, tracking error -1.78 deg | *1.488* | *1.866* | not measurable |
| 30 | 40 | 2.094 s | interrupted, tracking error -2.48 deg | *2.113* | *2.622* | not measurable |

**The italicised figures are not comparable with the two complete runs**: an interrupted run covers
only the opening quarter-cycle, where the lag is worst, and stops at the moment the error faulted,
so they are biased upward by construction. **Phase lag was measurable only at 2, 5 and 10 deg/s** -
the faster runs ended 0.22 s in, far short of a period, and no lag is claimed for them.

Sequence durations **81.46 s** at `SLEW = 5` and **194.6 s** at `SLEW = 2`, against 81.4 and 194.5
predicted. In both complete runs the commanded extrema are exactly **-10.00 and +10.00**, the
measured **-10.00 to +9.98**, there are **3 sign crossings per axis** - two cycles, no extra - and
every axis ends settled at zero with the final state holding zero on all three.

**The three interruptions are kept as the result.** The prediction was written down before the runs:
the SITL plant is a proportional velocity loop that lags `SLEW/10` deg at peak rate. Where it could
be measured the equivalent time lag is **101-103 ms** - the reciprocal of that loop's gain, a
first-order lag a faster command outruns proportionally, **not a fixed 100 ms transport delay**.
**That is simulated plant behaviour meeting a provisional threshold, not an algorithmic defect, and
no threshold was moved to make a rate finish.**

> **The simulator is not a CubeMars drive.** `gimbal_model.py` is one proportional velocity loop
> written to exercise the FC; the real drive has cascaded loops, the P4 gains, its own filtering and
> its own feedback timing. **Nothing here measures or predicts hardware tracking performance.**

**Rate audit, confirming the P4 hardware measurement.** The CAN thread runs at a compile-time
**100 Hz** (`AP_PNU_CAN_LOOP_HZ`) on its own thread - `SCHED_LOOP_RATE` has no effect, and **no
existing parameter sets the gimbal command period.** Pos-Vel TX is 100 Hz per axis, `GIMB` logging
50 Hz, INIT/ALIGN probes 10 Hz. **Nothing was changed.** Within each axis's moving window the
encoded `p_des` differs from the previous frame on **98.3-100% of transmissions**, so these are
100 Hz newly calculated commands, not repeats of a slower update. The trajectory uses elapsed
`millis()`, not a tick count, and `advance_commanded()` deliberately does not run in the C2-B states,
so the sinusoid is not slew limited twice.

> SITL's host-clock TX interval has a **median of 11.1-11.6 ms** and occasional 100-200 ms gaps,
> because the loop re-bases its deadline after an overrun rather than catching up. **That is the
> simulator, not the firmware** - P4 measured 181000 TX in 1810 s, exactly 100.0 Hz on hardware - **an average over 362
> five-second windows, which establishes the nominal rate and not an upper bound on hardware
> scheduling jitter.**

**Verification:** 125 backend tests pass **in both builds**, plain and bench; 163 C++ and 146 Python,
**309 in all**; **all 14 executable A19 cases** rerun with `GMOV = 0`, all PASS with **zero `C2B`
lines** in every run; `SET_ZERO` exactly 3 per run with `GZRO = 1` and 0 without; S4 re-established
in its strong form at **+29.2 ms after the last of the three post-zero answers**. **S3 and S12
remain NOT RUN** and neither was converted to PASS by inspection.

**Wrong-way and measured-side overrun never fired in any run.** No stimulus in this stage drives an
axis against or past its command, so both rules remain **unit tested only, with no fault-injection
integration test**. CubeOrangePlus production **1 757 520 used,
208 552 free, +444 B**.

**Every threshold here is provisional and none is a hardware acceptance criterion.** P4 cannot
supply any of them - it was stationary, so no tracking lag was ever exercised. `GIMBAL-006`,
`GIMBAL-007`, `GIMBAL-010`, `GIMBAL-011` and `GIMBAL-001a` remain open, **S3 and S12 remain NOT
RUN**, and the response policy question from stage 2 is still unresolved.

## AP_PNUGimbal, 2026-12-16 - C2-B stage 2: supervision, and still no movement

`PNU_OFP V5.1.31` unchanged. **Implemented, built and tested. NOT hardware verified.
`c2b_movement_permitted()` is still a false constant and stage 2 did not open it.**

Every supervision rule is a **pure static function** taking its thresholds as arguments and carrying
no hidden state beyond an accumulator passed by reference. That is what makes stage 2 testable at
all: a rule buried in a state transition could only be exercised by producing the movement it
supervises, and stage 2 is not allowed to produce any.

**Tracking error** accumulates real time between consecutive **fresh violating** samples, so a
change of update rate does not change the dwell's meaning and a feedback gap can neither complete a
dwell - nothing was observed during it - nor erase a sustained error that straddles it. Any
in-tolerance sample clears the accumulator outright, because a transient that keeps clearing is not
a sustained error.

**Unexpected movement** is kept separate from tracking error, since a large lag and travel in the
wrong direction are different failures and collapsing them makes every slow axis look like a
runaway. With a stationary command it measures distance from the **approved stationary target** -
not the immutable session zero, which would read a correctly held nonzero target as a fault. **The
C2-A watchdog is untouched**: it still measures absolute displacement from 0.0 against its own 2 deg
threshold, and that threshold is not reused here.

**Oscillation** counts reversals of the tracking error outside a deadband and keeps each half
cycle's peak, so growth is distinguishable from decay. A peak-error threshold would answer "no"
until the amplitude is already a problem, and **the 2026-12-14 Yaw event grew out of a period that
looked settled**. A filter or an FFT needs per-axis state and per-sample arithmetic this driver has
no budget for. The 0.05 deg deadband is the one constant with a measurement behind it: above P4's
worst-axis RMS of 0.012713 deg and far above the 0.0020983 deg position LSB.

**Effort against motion is written, tested, and deliberately not called.** `arm-none-eabi-nm` finds
no `effort_stall` symbol in the CubeOrangePlus binary - it costs zero flash. Choosing a torque floor
would mean inventing one: `TMAX` is a feedback encoding range, reported torque is not an
independently verified quantity, and no bench measurement of either exists. **Detecting a stall is
not limiting the torque that produced it, so `GIMBAL-006` stays open and the powered-movement
prerequisites are not reduced by one item.**

**No parameter was added.** `MVTERR`, `MVTDWL`, `MVUNEX`, `MVOSC` and `MVAGE` each fail the same
test - the value is unjustified, so offering it as a setting would dress a guess up as a
configuration choice. **Every threshold is provisional and simulation-only**; P4 cannot supply a
hardware number for any of them, because it was stationary and its RMS is a noise floor rather than
a tracking bound.

**Two defects were found and fixed, both in stage 2's own code.** `TrackState` used `last_ms == 0`
to mean "no previous sample", and `AP_HAL::millis()` really is 0 for the first millisecond after
boot - a test whose clock starts at 0 loses its first interval, which is how it was found. And the
staleness warning originally required **continuously** stale feedback: at 10 Hz the age cycles
fresh-stale-fresh every 100 ms, so the run never reached the warning interval and **half the
supervision ticks were being skipped in silence**. Found by SITL case M21.

**`GIMBAL-001a` is registered**, a pre-existing sub-issue found while reproducing A19 case S8.
`ALIGN_FRESH_MS` and `ZERODIAG_WAIT_MS` are both 1000 ms, measured from different instants, and the
stale-seed check runs on exactly the ticks the zero timeout cannot. With **per-command feedback -
what the installed drives do** - `align_fresh()` is false on about 80 % of ticks, so the stale-seed
fault wins and **the per-axis zero diagnostic never prints**. Measured both ways: per-command faults
at ALIGN + 1023 ms as `measurement stale`; periodic faults at zero start + 1002 ms as
`zero confirmation timeout`. **A19.5's S8 PASS was obtained under periodic feedback and is annotated
as not evidence about per-command behaviour.** The consequence is lost diagnostic detail, not lost
protection - both routes disable all three axes. **No correction is made**: this is
hardware-verified C2-A timing, and a fix would need the A19 matrix rerun plus a hardware repeat.

Files: `AP_PNUGimbal_Backend.{h,cpp}`, `tests/test_pnugimbal_backend.cpp`, `ISSUES.md`,
`CHANGELOG.md`.

**The two faulting rules fault because movement is impossible, not because their numbers are
right.** Tracking error and unexpected movement disable the axis; staleness and oscillation only
report. All four thresholds are equally provisional, so the split rests on consequence rather than
confidence: a spurious warning costs a line of text, while a spurious FAULT disables three drives -
and with Roll and Pitch only approximately balanced, that means the payload moves under gravity.
**A false FAULT is not a free failure direction.** It is defensible here only because the command is
always the approved stationary target, so no legitimate lag could trip it. **Before stage 3, where
the same threshold would meet a moving axis with real tracking lag, both the value and the response
policy have to be re-decided.** This is a provisional software-verification policy, not an approved
hardware protection criterion.

**Effort-against-motion needs a discriminator it cannot have yet.** Normal stationary holding of a
gravity-offset Roll or Pitch axis is, to that helper, indistinguishable from a stall - sustained
torque, no position change, the same two observations. The separator is the **command**: sustained
effort with no motion is unremarkable while the command is stationary and anomalous only while it is
changing. So the helper belongs in a state stage 2 cannot enter, and **with a stationary command
there is no torque floor that separates holding from stalling.**

**Offline replay against the two hardware logs already on disk** - the seven P4 logs were never
supplied and were not requested. The successful 2026-12-15 hold replays **QUIET on all three axes**,
no false positives; the 2026-12-14 incident replays **OSCILLATING on Yaw for 187 of 462 rows**, with
Roll and Pitch correctly QUIET at 33.6 and 30.2 deg of one-signed runaway. **Two findings.** The
deadband has almost no margin - Pitch peaked at 0.0493 deg against a 0.05 deg deadband, so the
detector was barely exercised, and P4's reported 0.066096 deg excursions sit above it. And **the
GROWING branch could not fire on the only real growing oscillation available**: the event ran at
~3.1 Hz with a median consecutive half-cycle growth of **1.109** and a longest qualifying run of
**2** where `GROW_CYCLES` demands 3. Real divergence grows on average, not monotonically.
**Nothing was retuned** - fitting those constants to one 9.2 s sample is the trap this stage exists
to avoid. `GIMB` logs at 50 Hz against roughly 100 Hz of supervised feedback, so **this is not
full-rate hardware validation.**

**Verification: unit tests, SITL, offline replay and build. NO HARDWARE RAN.**
`test_pnugimbal_backend` **111 passed** (75 before, +36); all C++ PNU suites 149; all Python 146;
**295 in all**, flake8 clean. SITL **M20** - a 0.79 deg displacement in `C2B_READY` faulted as
`C2B unexpected movement`, **well under C2-A's 2 deg**, so the two checks are demonstrably distinct;
**M21** freshness reporting, rerun successfully after the defect was corrected; **M22** a clean 30 s
run with 0 faults and **8576 Pos-Vel commands all at `p_des` exactly 0.0**. A19 with `GMOV = 0`:
**all 14 executable cases pass** - S4 and S15 were missing from the first report and have since been
run, S4 in its strong form with a **+109.3 ms** margin. **Zero `C2B` lines emitted**, and S10 still
produces the **C2-A** message in both HOLD and RUN. CubeOrangePlus **1 757 076 used, 209 000 free**,
+1 564 B on stage 1.

**Gap, stale duration and age at a supervision tick are three different numbers**, and an earlier
draft ran them together. Measured across M22's 10 297 intervals: **18 gap exceedances produced 3
stale supervision ticks and 1 warning**, with accumulated staleness around 0.3 % of the run. A gap of
G ms leaves the age above the bound for only `G - 50` ms. **The claim that the bound would warn
constantly on hardware is withdrawn** - P4's own figures show the same separation, 180 of 362 windows
over 40 ms of gap against 9 of 362 over 40 ms of age, so no warning rate follows from Yaw's 110 ms
worst gap.

> **The command in `C2B_READY` is always stationary**, so the integration path exercises only the
> stationary branches. **The moving branches of `move_judge()` and the dwell under a changing
> command are covered by unit tests and by no integration path** - helper tests passing is not the
> same as the integration being exercised. **S3 and S12 remain NOT RUN.** `GIMBAL-006`, `-007`,
> `-010`, `-011` and `-001a` all remain open.

---

## AP_PNUGimbal, 2026-12-15 - C2-B stage 1: structure, no movement

`PNU_OFP V5.1.31` unchanged. **Implemented, built and tested. NOT hardware verified, and it
authorises no movement.**

> **A new build is not hardware verified because the baseline it came from was.** P4 verified
> `4610d97110` on hardware; this is different code, and no drive has run it.

Stage 1 implements the C2-B state structure, the session-local reference bookkeeping and the
five-quantity target semantics. **It implements no supervision** - no tracking-error check, no
unexpected-movement check, no oscillation detector, no moving-axis freshness bound, no torque
protection. `GIMBAL-006` is untouched and stays open.

**So movement is refused at the source.** `c2b_movement_permitted()` is a `static bool` returning a
false constant, with no parameter, build flag or test hook that changes it, which makes `C2B_MOVING`
unreachable; `run_state_machine()` faults if it is ever entered anyway. **The constant is the
protection**: leaving a path callable because its checks are scheduled for stage 2 is how an
unsupervised movement reaches hardware, and a test-only bypass would be the same hole with a
different name. The unit tests drive the bookkeeping helpers directly and none can open the gate.

Seven independent things keep movement impossible: `GMOV` defaults to 0; `GMOV = 1` initiates
nothing; entering `C2B_READY` commands the target already in force so the transition cannot move an
axis; mount targets stay refused by the existing `_run_probe_enabled` check, which `GMOV` requires;
**there is no external movement-request path to refuse, because none is implemented**; an invalid
reference blocks C2-B entry; and so does arming.

The five quantities are kept apart - immutable session zero, approved stationary target, trajectory
command, final requested target, and a measured position that is **compared and never assigned**. A
completed movement advances the approved target only on all five of authorised, arrived, settled,
supervision-clean and feedback-fresh, and **the new target is the requested value, not the measured
one**, which keeps the residual visible rather than absorbing it. Stage 1 can never satisfy those
conditions.

`_c2b_ref_valid` says the `GZRO` sequence confirmed all three axes against fresh post-zero feedback,
and dies with the origin from inside `invalidate_origin()` so the two cannot disagree. **It does not
say the physical motor reference is correct and cannot**: a fresh reading in a wrong frame is not
stale. **`GIMBAL-011` is unaffected.**

Two parameters, at **unused indices 37 and 38**, nothing renumbered: `GMOV` (default 0, refused at
init without `GRUN = 1` and `GZRO = 1`) and a **provisional** `MVENV`, which is **not mechanical
range protection**. `MVTERR`, `MVTDWL`, `MVUNEX`, `MVOSC` and `MVAGE` were not added.
`C2B_READY = 9` and `C2B_MOVING = 10` are **appended**; 0 to 8 are unchanged and unit-tested,
because `GIMB`'s `St` column logs the raw value and every hardware log depends on them.

**A false pass is corrected.** The six tests A19.7 added to `test_fake_gimbal.py` sat below its
`if __name__ == '__main__':` block, which collects by iterating `globals()` - so they were defined,
never collected, and **had never executed once**, including when A19.4 recorded them as passing. The
collector now sits at the end of the file and all 38 run. **Both earlier totals were wrong about
something**: the challenged 237 was the figure that matched what actually executed, and the 243 that
replaced it counted six tests that did not run.

Files: `AP_PNUGimbal_Backend.{h,cpp}`, `AP_PNU_CAN.{h,cpp}`, `tests/test_pnugimbal_backend.cpp`,
`Tools/pnu/sitl_can/test_fake_gimbal.py` (collector), `Tools/pnu/sitl_can/check_c2b_no_movement.py`
(new), `ISSUES.md`, `CHANGELOG.md`.

**Verification: unit tests, SITL and build. NO HARDWARE.** `test_pnugimbal_backend` 75 passed (59
before, +16); all C++ PNU suites 113 passed; all Python suites 146 passed, flake8 clean. **All 14
executable A19 cases were rerun against stage 1 with `GMOV = 0`, and all 14 pass** - S1, S2, S4 to
S11 and S13 to S16 - against the results recorded for baseline `4610d97110`. **S3 and S12 remain NOT
RUN and the matrix is not fully verified.** An earlier claim that the `GMOV = 0` statustext was
"identical to `GMOV = 1`" is **withdrawn**: it compared stage 1 against stage 1, which is the wrong
axis, and `GMOV = 1` necessarily emits `RUN -> C2B_READY`. **M2**
`GMOV = 1, GZRO = 0` - refused at init with **0 CAN frames transmitted**; **M16** `GMOV = 1,
GZRO = 1` - `RUN -> C2B_READY`, run continued normally. Reference validity reviewed: **feedback
recovery cannot restore it**, because the sole establishing call sits below `zero_diag_run()`'s
boot-scoped `_zero_diag_done` short circuit, so there is no second attempt and no retry to suppress;
and **revoking C2-B changes nothing on the wire**, because the approved C2-B target and the C2-A
hold target are the same number. No-movement check: **7908 Pos-Vel commands,
every `p_des` exactly 0.0**, 9 universals. CubeOrangePlus builds, 1 755 512 used, 210 560 free - **+848 B against the P3 build**, 1 754 664
used and 211 408 free.
**SITL is not hardware**, the no-movement result is an absence proven over one 32 s run, and **S3
and S12 remain NOT RUN**.

---

## Docs, 2026-12-15 - the blocking matrix restated by stage, and GIMBAL-011 registered

`PNU_OFP V5.1.31` unchanged. **Documentation only.**

**`GIMBAL-011` is registered**: nothing checks whether the reference currently in use is still valid.
It is **separate from `GIMBAL-007`** and that separation is the reason it exists. `GIMBAL-007` asks
how to establish a calibrated mechanical reference; **this one asks whether the reference in use is
still the one we think it is.** Homing would close the first and leave the second untouched - it
produces a better origin, it adds no check that the origin is still valid at the next boot. **A good
reference and a trusted reference are different problems.**

Source-confirmed: with `GZRO = 0` the firmware seeds the hold target from the measured position,
`.cpp:1584`, and `allow_motion()` is true in HOLD, `.h:541`, so positive `PVEL` leaves on the next
tick. Nothing persists - `_zero_diag_done` is `= false` at `.h:889`, written true only at
`.cpp:1531`; `_homed_this_boot` and `_mid_offset_valid[]` are volatile; **no `AP_Param` stores an
origin.** The mechanical-bound check is **warning only** and `"position UNCALIBRATED"` is
**announced, not enforced**.

> **The quiet case is the dangerous one.** An invalid origin produces no error, no warning and no
> difference from a valid one - the zero sequence succeeds identically, and neither the operator nor
> the firmware can tell them apart.

The session-local C2-B strategy **narrows the exposure without closing the issue**: a reference not
expected to persist cannot be invalidated by an undetected persistence failure, but **the firmware
still has no validity state**, and that is a property of the code rather than of the procedure.

**A21 is restated by development stage** - offline design, implementation and SITL, limited powered
bench movement, mechanically referenced and loaded, SAR integration. **Stages 1 and 2 are blocked by
nothing**: not a mechanical centre, not a vendor response, not any open issue. **Seven items block
stage 3**, of which four are software that does not yet exist, two are physical facts, and one is
`GIMBAL-006`.

Yaw's stage-3 entry is marked **conditional and flagged as the weakest judgement in the table**: at
`SLEW = 5 deg/s` its 110.009 ms worst Gap is 0.55 deg of unobserved travel, a quarter of the
provisional envelope. **Yaw stays in C2-B architecture and SITL unconditionally**; what is
conditional is commanding it to move on hardware.

**Neither `GIMBAL-006`, `GIMBAL-007` nor `GIMBAL-011` is closed**, and C2-A is not flight-ready.

Files: `ISSUES.md` (**`GIMBAL-011`** added, **A21** restated), `CHANGELOG.md`.

**Verification: Source review only.** Line references read from the committed baseline. No hardware,
no execution.

---

## Docs, 2026-12-15 - P5 proposed: a temporary externally measured mechanical centre

`PNU_OFP V5.1.31` unchanged. **Design proposal only. Nothing is implemented and nothing is
authorised.** No source, parameter, gain or version change.

P4 proved the drives zero reliably from wherever the shaft happens to rest - 21 of 21 confirmations,
including from starts displaced up to 12.68 deg - but **every one of those origins was arbitrary**.
C2-B must command the shaft away from its origin, and without knowing where that origin sits relative
to the mechanical stops, no commanded angle can be shown to be safe. **That is the whole blocker, and
it does not require homing to solve** - only a known starting point. Automatic Pos-Vel homing stays
deferred, since stop detection implies approaching stops under power, which this proposal forbids.

`Tools/pnu/test_procedures/P5_temporary_mechanical_center.md` defines the centre as the midpoint of
**measured usable travel**, per axis, with the method and instrument recorded, because a centre
without a recorded method cannot be re-established. Roll and Pitch are gravity-referenced.
**Yaw has no gravity reference** and needs a mechanical or optical datum; the proposal says that if
one cannot be defended, that should be stated rather than invented, since an unreproducible Yaw
centre is worse than an acknowledged gap - later work will trust it.

**Repeatability is measured before the centre is used for anything**: five independent
establishments per axis, full teardown each time, and the spread feeds the envelope.

**The `GZRO` hazard is the critical control.** Left at 1, the next boot re-zeroes all three drives at
whatever angle the payload has sagged to, **and nothing in the firmware reports that anything was
lost**, because the zero sequence succeeds exactly as it always does. P5 makes clearing it to 0, and
verifying that across a reboot, a required step, plus a one-boot cross-check before every C2-B
session.

**Five protections are separated, because conflating them is how an unprotected configuration comes
to look protected**: stationary displacement abort **exists**; tracking-error monitoring **does
not**; mechanical range protection **does not**; feedback freshness is **partial**; torque protection
**does not exist** (`GIMBAL-006`). The first does not substitute for the second, since C2-A's abort
assumes the command never changes, and **none of the first four substitutes for the fifth**, since a
blocked shaft winding up effort without moving is invisible to every displacement-based check.

**The proposed first envelope is +/-2 deg on each axis**, against nominal mechanical ranges of
Roll +/-30, Pitch +/-30 and Yaw +/-20 deg. Those nominal figures are recorded as **mechanical
capability and explicitly not approved command limits**. The envelope should be dominated by the
centre's uncertainty rather than by what the hardware can reach: at +/-2 deg a centre error of
several degrees still cannot reach a stop. The only time an axis moved 30 deg under this firmware it
was unintended and ended at the stops.

Nine prerequisites gate powered movement, of which three are not design work but the gate itself:
tracking-error supervision implemented and SITL-verified, mechanical range protection implemented and
SITL-verified, and **a resolution of `GIMBAL-006` - either a verified continuous torque limit, or an
explicit documented decision to proceed without one.** That choice is deliberately left visible and
to the operator, rather than being made by default when no answer arrives.

> **This proposal authorises nothing.** P5 establishes a reference. Whether C2-B may then move under
> power is a separate decision, and progress on design does not imply it. `GIMBAL-007` is **not
> closed** by this work either: P5 gives C2-B a bench reference, not the vehicle an operational one.

Files: `Tools/pnu/test_procedures/P5_temporary_mechanical_center.md` (new), `CHANGELOG.md`.

**Verification: None, and none applies.** A design proposal. **It has not been executed**, no
mechanical centre has been established, and no hardware was involved.

---

## Docs, 2026-12-15 - a CubeMars inquiry, prepared and deliberately not sent

`PNU_OFP V5.1.31` unchanged. **Documentation only.** Nothing has been sent to the vendor.

`Tools/pnu/vendor_queries/cubemars_gl60ii_2026-12-15.md` asks the five things about the GL60 II that
the manual does not answer and that bench testing cannot settle: whether the overcurrent code `0xA`
is a protective trip or an active-limit annunciation; **what bounds output torque in position-velocity
mode, and whether any stall-time or I2t protection exists**; whether the speed-limit field is a hard
bound or a trajectory input; how velocity feedback is derived, filtered and updated; and an
explanation for one specific observation.

**The torque question is the one that gates powered movement.** `GIMBAL-006` is open precisely
because `TMAX` is a feedback encoding range rather than a verified continuous limiter, and we are not
willing to command movement on the assumption that a limiter exists. The document says so to the
vendor in those terms, and the internal notes say that if only one question is answered, it should be
this one.

The specific observation is A20.6's: **a peak reported velocity of 11.879 deg/s on Roll against a
commanded 5.0 deg/s speed limit, on a shaft whose measured position never left +/-0.066 deg over
1812 s.** Sustained motion at that rate is excluded by the position record itself.

> **The quantisation explanation is presented as a hypothesis and must stay one.** One position LSB
> differentiated over roughly 0.18 ms yields about 11.9 deg/s, and all three axis peaks land on exact
> half-integer multiples of the velocity LSB - **consistent with quantised values, but that does not
> identify the mechanism.** The inquiry asks whether this is expected, whether the control loop acts
> on the estimate, and if so what stops noise of that size injecting torque transients.

No gain values, log files, airframe details, programme names or personal details are included, and an
internal note says to keep it that way unless the operator decides otherwise.

Files: `Tools/pnu/vendor_queries/cubemars_gl60ii_2026-12-15.md` (new), `CHANGELOG.md`.

**Verification: None, and none applies.** A list of questions. **It has not been sent**, and no answer
has been received or assumed.

---

## Docs, 2026-12-15 - P4 hardware verification PASSED, seven runs, 2250 s of RUN

`PNU_OFP V5.1.31` unchanged. **Documentation only.** No source, parameter, gain or version change.

> **Provenance.** Hardware logs externally analyzed by ChatGPT; extracted results provided by the
> operator. Original BIN files were not supplied to Claude for this review. **Nothing here is a
> reprocessing of the logs**, and none was requested.

**Seven runs, all passed**: six repeats of 78.27, 69.97, 58.66, 82.50, 72.33 and 76.28 s of RUN, plus
one continuous **1812.16 s** hold. **Total 2250.17 s.** The long run is **one** run - its first 600 s
represent P4.2 and its first 1800 s P4.3, and those intervals are not independent hardware runs.

All seven completed startup verification, confirmed zero on all three axes, entered HOLD then RUN,
held station, and **ended with their last valid records still in RUN**, with no unexpected FAULT and
no movement abort. `GIMB.Cmd` was exactly 0.0 deg on all 338,600 HOLD/RUN records and `Stat` was
`0x1` throughout. All three axes stayed **within 0.07 deg** of the local zero.

**21 of 21 zero confirmations succeeded**, including runs deliberately started from displaced
positions - up to **12.68 deg** on Roll - which zeroed and held exactly as the undisplaced runs did.
That demonstrates reproducible establishment of a **local** zero from the positions actually tested.
It validates **no** mechanical centre, absolute reference or travel envelope.

**The A18.8 traceability defect is closed for P4.** All seven logs stamp githash `0b2dcbd8`, which
resolves to a real commit whose **production source is identical to the hardware-tested baseline
`4610d97110`** - ten files differ and none is production source. The 2026-12-15 16:59 run stamped
`3f8a4422`, a commit containing **zero** occurrences of the feature it was testing. The P4 binary is
reconstructible from its own hash; that one was not. **Still missing** is the uploaded `.apj`
SHA-256, so the chain is githash-complete but not upload-complete.

**The 2026-12-14 failure signature did not reappear.** No growing displacement envelope, no sustained
torque ramp, and the divergent Yaw oscillation did not recur - Yaw RMS *fell* across the long run,
0.011200 to 0.009674 deg.

**`GHLD.MxD` earned its place.** Roll's 0.059805 deg peak was invisible to the ~50 Hz GIMB position
record, whose Roll maximum was 0.040913 deg. Analysis using GIMB alone would have understated peak
excursion by 46 %.

**Yaw communication remains the outlier and is still unresolved.** Across all seven runs its RX rate
was **90.17 Hz** against 100 Hz commanded, with a **110.009 ms** worst Gap and 100 ms worst Age,
against roughly 99 Hz and 21 ms for Roll and Pitch. TxF was 0 on every axis. **SAR ICD 14.7
`ATT_FRESH` <= 40 ms remains NOT VERIFIED.** Gap, sampled Age, wire latency and end-to-end SAR
freshness stay four distinct quantities, and TX minus RX is not a proven packet-loss count.

**`MNT1_TYPE` was 0 on every hardware run.** An earlier draft of this entry claimed the A18 run used
`MNT1_TYPE 15` against P4's 0 and called the sessions configuration-different. **That was wrong** -
the 15 was read off `Tools/pnu/sitl_can/run_all3.sh:215`, the SITL harness, and attributed to
hardware, while the correct value sat in the preserved `fc_parameters.txt` already extracted from the
16:59 log. One consequence survives: with no mount frontend on any hardware run, **the bench-mode
target-refusal path has never been exercised on hardware** - SITL case S15 is its only evidence, and
the two must not be conflated.

**C2-A's protections do not carry over to C2-B.** A suggestion during review that the 2 deg movement
abort plus `TMAX` would be adequate for small, slow C2-B movements is **withdrawn**. `TMAX` in the
current Pos-Vel path is a **feedback encoding range**, never verified as a continuous torque limiter
(`GIMBAL-006`, which stays **OPEN**); `PVEL` is not a verified physical shaft-speed guarantee; and
the movement abort bounds **travel, not torque**, so a blocked shaft winding up effort without moving
is invisible to it - the 2026-12-14 failure exactly. The abort also does not transfer in principle,
because C2-B commands a *changing* position and its supervision must separate intended movement from
unintended displacement and from excessive tracking error. **Small commanded angles do not make an
unverified torque-protection configuration adequate.** P5 design, C2-B software design and SITL
planning may proceed in parallel with the torque investigation; **authorising powered C2-B movement
is a separate decision.**

**One local check was performed on the supplied numbers, and it is arithmetic, not verification.**
All 16 distinct physical values are exact half-integer multiples of their quantisation step; TX
matches an exact 100 Hz to the frame; GIMB counts match an exact 50 Hz; the durations reconcile to
0.01 s; and Yaw's unanswered count equals its RX shortfall exactly. This raises confidence that the
figures are genuine and correctly decoded. **It does not independently verify hardware behaviour.**

**Deviations from the written procedure** are recorded in A20.11: six repetitions rather than five,
test 3 at 58.66 s rather than 70 s, P4.2 and P4.3 consolidated, and **drive temperature not
captured** although section 8 required it. A 30-minute continuous hold was exactly the run that would
have characterised thermal behaviour.

**S3 and S12 remain NOT RUN.** So do normal shutdown from RUN (`GIMBAL-010` - all seven logs end in
RUN), mechanical centre (`GIMBAL-007`), continuous torque limiting (`GIMBAL-006`), Yaw feedback
timing, SAR `ATT_FRESH`, controlled position changes, loaded stabilisation and absolute pointing
accuracy. **C2-A success is not flight-readiness qualification**: this is a stationary, supported,
unloaded bench result for a mount that cannot yet be moved under command, cannot be stopped cleanly,
and has no established mechanical reference.

Files: `ISSUES.md` (**A20** added, `GIMBAL-001` status rewritten, A19 subsections reordered to
numeric order), `Tools/pnu/test_procedures/P4_c2a_repeat_hold.md` (marked EXECUTED),
`CHANGELOG.md`.

**Verification: Hardware, externally analyzed.** Seven runs on CubeOrangePlus at githash `0b2dcbd8`.
**Not verified here:** everything in A20.10, and the hardware behaviour itself, which would need the
BIN files that were deliberately not supplied.

---

## Docs, 2026-12-15 - P4 durations restated from RUN entry, not from power-on

`PNU_OFP V5.1.31` unchanged. **Documentation only.** No source, parameter, gain or firmware change.

The P4 procedure stated phase P4.1 as "~70 s, matching 2026-12-15" without saying which clock, and
that was ambiguous in the worst direction. **The 67.6 s figure quoted for the successful run is the
log span, not holding time.** Read from the log itself:

| Log time | Event |
|---|---|
| `12.426 s` | `STANDBY -> INIT`, the `GDLY = 12000` delay elapses |
| `13.044 s` | `INIT -> ALIGN` |
| `13.184 s` | all three axes zero-confirmed, `ALIGN -> HOLD`, speed limit opens |
| `14.194 s` | **`HOLD -> RUN`** |
| `67.604 s` | last `GIMB` sample |

**Pre-RUN overhead is about 14.2 s and actual RUN duration was 53.410 s.** Run as 70 s of *log* time,
P4.1 would have yielded about 56 s of RUN - barely past the 53.41 s already achieved - and the
reproducibility phase would have re-measured what is already known instead of extending it.

**Every P4 duration is now RUN duration, measured from `HOLD -> RUN`:** P4.1 70 s per repetition,
P4.2 10 minutes, P4.3 30 minutes subject to the preceding results and to applicable thermal and
continuous-operation limits. The approximate log span is given beside each so the bench knows how
long to stay energised, and the procedure now requires the `HOLD -> RUN` timestamp to be recorded for
every repetition.

**The 0.049314 deg figure is relabelled.** Its measurement window was **about 54.42 s of HOLD and RUN
combined** - 2722 samples at 50 Hz from `ALIGN -> HOLD` at 13.184 s to the last sample at 67.604 s -
**of which 53.41 s was RUN**. It was never derived from the 67.604 s log span, which includes 14.194 s
before the axes were commanded to hold. It remains **one observation from one short supported-bench
run**, not an acceptance requirement and not a verified SAR pointing accuracy.

**S3 and S12 remain NOT RUN** and the 16-case matrix is still not fully verified.

Files: `Tools/pnu/test_procedures/P4_c2a_repeat_hold.md`, `CHANGELOG.md`.

**Verification: None required.** Durations and transition timestamps read directly from
`2026-12-15 16-59-05.bin`. The procedure has still not been executed.

---

## Tools, 2026-12-15 - a bench procedure for the C2-A repeat and endurance test

`PNU_OFP V5.1.31` unchanged. **Documentation only.** No source, parameter or motor change. **Not yet
executed** - the procedure is a draft awaiting approval, and nothing in it is a test result.

`Tools/pnu/test_procedures/P4_c2a_repeat_hold.md` asks two questions the single successful run could
not answer: does the result **reproduce across power cycles**, and does it hold **past 67 s**. Five
full power cycles at about 70 s, then 10 minutes, then 30 minutes only if the first two phases are
clean, stopping the campaign on the first failure rather than retrying for a clean set.

**No gain tuning is requested.** The five values per axis are listed to be read back and recorded, and
a difference is to be reported rather than corrected. Nothing is written to any drive and the spare
fourth motor appears nowhere in the procedure.

**Termination is the part with no good option.** `GIMBAL-010` says there is no operator-accessible
normal DISABLE from a healthy RUN, so a successful run ends by confirming the mechanical support,
standing clear, and removing motor power at the independent disconnect with the FC still in RUN. The
procedure forbids provoking a FAULT to stop: it removes holding torque just the same, and it writes a
failure into the record of a success. **No shutdown path is assumed to exist and none is proposed.**

Three gaps the earlier run left open are made explicit requirements: **capture the upload record**,
since the 2026-12-15 flashed binary was never independently verified; **record drive temperature**,
about which 67 s says nothing; and **check whether Yaw's startup clustering repeats**, since 73 of its
101 worst answers fell in the initial HOLD window and that is still unexplained.

> **The procedure deliberately defines no acceptance threshold.** The 0.049314 deg worst error is
> recorded as one observation from one 67 s supported-bench run - not a requirement, not a verified
> SAR pointing accuracy, and not a criterion to test against. A pointing-accuracy figure would need a
> defined measurement method and an external reference, and this bench has neither.

Files: `Tools/pnu/test_procedures/P4_c2a_repeat_hold.md` (new), `CHANGELOG.md`.

**Verification: None, and none is possible.** A written procedure. It has not been executed, and its
expected messages are quoted from the 2026-12-15 log and the SITL runs rather than predicted.

---

## Docs, 2026-12-15 - the P3 test count corrected, and S4 and S10 re-established

`PNU_OFP V5.1.31` unchanged. **Documentation only** - no source change. Prompted by review of the
committed P3 results, which found one arithmetic error and two results that proved less than claimed.

**The regression total was wrong: 243, not 237.** 237 was correct *before* the six
`test_fake_gimbal.py` additions. The component figures were updated to post-enhancement values and
the total was not. Every suite was re-run: C++ 97 (59 + 10 + 2 + 12 + 14), Python 146
(38 + 17 + 47 + 29 + 15). The error is recorded in A19.4 rather than quietly overwritten.

**S4 proved the weaker claim.** "Every Pos-Vel frame *before* the last `SET_ZERO` carried
`v_des = 0.0`" is nearly tautological; the requirement is that no positive speed limit goes out until
all three axes confirm **using post-zero feedback**. The original capture could not establish it,
because all three drives answer on one arbitration id with the axis in **D0's low nibble**, and the
capture discarded the payload - every answer logged as an anonymous `id=0x000`. Re-captured with the
nibble decoded, the limit opens **596 us after the last of three post-zero answers**, 19.8 ms after
the last `SET_ZERO`, and on the command tick immediately after one that still carried zero. Exactly
one round of feedback from all three axes sits in between.

**Statustext timestamps are relay-stamped** and cannot order events at sub-tick resolution: the
`zero confirmed` lines read 997.019, *after* the 997.015 frame they logically precede. The bus
capture is the authority for frame order. Noted so the hardware analysis does not repeat the mistake.

**S10's headline numbers measure the stimulus, not the threshold.** `pos AXIS DEG` teleports, so the
axis never passed through 2 deg - 4.92 and 3.98 are the injected step as first seen, short of the
commanded 5.00 and 4.00 only because the model had begun driving back at PVEL 5 deg/s. A staircase
ramp measures it properly: **1.95 deg held 606 ms with no abort, 2.05 deg aborted within 15 ms**
reporting the true displacement. The threshold is sharp at 2.0 deg and detection costs under one
feedback interval.

**S3's status changed on re-examination: it is unreachable, not merely unattempted.** Arming was
attempted against a live C2-A session and refused - result 4, `PreArm: Mount: not healthy`, which
`ARMING_CHECK = 0` did not suppress. C2-A reports the mount unhealthy for its whole life, so the
armed branch is defence in depth behind a gate that already refuses, and reaching it would mean
making the mount report healthy: a production change that removes the outer protection to test the
inner one.

**S12 cannot be closed by test infrastructure alone.** `queue_zero()` and `queue_enable()` are
protected and touch no GCS, so a test subclass can call them - but `_pending` is private, and
`axis_pending()` cannot tell a surviving `PENDING_ZERO` from the `PENDING_DISABLE` that replaced it.
A SITL route exists and is probabilistic, needing a `--fault-at-ms` option and roughly 20 to 30
jittered boots against the measured **6 ms** queue-to-transmit window. **Proposed, not done.**

> **The 16-case matrix must not be described as fully verified.** Two cases remain NOT RUN, and the
> `PENDING_ZERO` mask is still supported only by code review and by the negative observation that no
> `SET_ZERO` follows a `DISABLE` in any run.

Files: `ISSUES.md` (**A19.4** and **A19.5** corrected, **A19.8** and **A19.9** added), `CHANGELOG.md`.

**Verification: SITL.** Three targeted re-runs on `vcan0` against the unmodified baseline
`4610d97110`: a frame capture with per-axis feedback decoding, a staircase displacement ramp, and an
arming attempt. All five test suites re-run for the count. **No production code was changed**, and no
new case passed that had not passed before - two existing passes were re-established on better
evidence and one NOT RUN was explained.

---

## Tools, 2026-12-15 - GZRO validated in SITL, 14 of 16 cases, and the test infrastructure for it

`PNU_OFP V5.1.31` unchanged. **No production code was changed.** The firmware under test is the
baseline commit `4610d97110` exactly as committed; the CubeOrangePlus build is byte-size identical to
the one it produced, 1754664 B used and 211408 B free.

**GZRO SITL validation: 14 PASS, 0 FAIL, 2 NOT RUN.** Cases are listed in `ISSUES.md` A19.5. Evidence
is GCS statustext, `GHLD` DataFlash records, and a frame-level capture of `vcan0`.

The three that matter most are **regression tests for the confirmation-window correction** made on
2026-12-14 before the hardware run. With the fake reporting `0.999 deg` on the first post-zero frame -
outside the 0.5 deg tolerance - the run **did not abort**, kept sampling, and confirmed later at
`-0.001 deg`. In the pre-correction code that first sample would have faulted the session. Held out
of tolerance indefinitely it times out instead: `ALIGN -> FAULT (zero confirmation timeout)`, with
HOLD never entered and no speed limit ever opened.

Three results came from the frame capture rather than from statustext. **All 17 Pos-Vel frames before
the last `SET_ZERO` carried `v_des = 0.0` exactly**, with the first non-zero speed 34 ms after it.
**`p_des` was exactly 0.000000000 on all 6077 Pos-Vel frames**, min equal to max, across HOLD -> RUN.
And **exactly one `SET_ZERO` went to each axis id** for the whole boot.

The movement abort fired correctly in **both** phases - `RUN -> FAULT` at 4.92 deg and `HOLD -> FAULT`
at 3.98 deg - and `GHLD.MxD` held at 0.1983 across the HOLD window and all three RUN windows under a
persistent offset, which is what shows the deviation reference is not re-seeded at window boundaries.

**Two cases were not run, neither for a firmware reason.** Zeroing while armed needs an arming setup
this harness does not build, since C2-A reports unhealthy all session. The `PENDING_ZERO`-cleared-on-
disable correction needs a hook into the roughly 10 ms window between queueing and transmission, which
SITL does not offer; the only supporting evidence is that no `SET_ZERO` follows a `DISABLE` in any run.

**Fake-gimbal enhancement, opt-in and default off.** `set_zero()` made the reported angle exactly 0 on
the next frame, so the confirmation window never had to wait. Three new knobs feed a **new**
`reported_tx_rad()`. **The bias is applied on the wire only, never in `reported_rad()`** - the control
loop keeps reading the true angle, so it simulates a drive that misreports rather than one that moves.
At their defaults the two functions are identical and the 32 pre-existing tests pass untouched.

**`GIMBAL-010` registered**: there is no operator-accessible normal shutdown from a healthy RUN.
`set_state(FAULT|MAINTENANCE)` is the only path that disables, FAULT is reached by failure rather than
by request, and MAINTENANCE needs a parameter and a reboot. **No mechanism is proposed** - the entry
records the distinction between a normal shutdown, an emergency disable, and the gravity-driven
movement that follows either.

**Two unit tests added earlier in the day** in a new `PNUGimbalGzro` suite: the three parameters
default to 0, and `GZRO = 0` still seeds the hold from the measured angle. Three further properties
needed no new test - `allow_motion()` excluding ALIGN, `allow_transmit()` in FAULT, and the
`zero_allowed()` lockout were **already covered before this feature existed**.

Files: `libraries/AP_PNUGimbal/tests/test_pnugimbal_backend.cpp`,
`Tools/pnu/sitl_can/gimbal_model.py`, `Tools/pnu/sitl_can/fake_gimbal.py`,
`Tools/pnu/sitl_can/test_fake_gimbal.py`, `Tools/pnu/sitl_can/run_all3.sh`,
`ISSUES.md` (**A19** rewritten, **GIMBAL-010** added), `CHANGELOG.md`.

**Verification: SITL and Unit test.** 243 tests pass with no regression - 97 C++ across five binaries
(59 + 10 + 2 + 12 + 14) and 146 Python across five suites (38 + 17 + 47 + 29 + 15),
`test_fake_gimbal.py` up from 32 to 38. The pre-enhancement total was 237. flake8 clean.
CubeOrangePlus builds.

**Not verified:** the two NOT RUN cases above. SITL is not hardware: the fake gimbal's timing,
compliance and stall behaviour are a model, and a green run says the firmware is self-consistent, not
that the drives behave this way. Nothing here revisits what hardware already established in A18, and
nothing here is a hardware result.

---


## Tools, 2026-12-15 - the successful motor gain set recorded so it can be reproduced

`PNU_OFP V5.1.31` unchanged. **Documentation only** - no source, parameter or motor change, and
nothing was written to any drive.

The three CubeMars GL60 II drives hold the gain set under which C2-A stationary holding passed **only
in their own non-volatile memory**. The FC cannot read it back and no DataFlash log records it, so a
drive reset, a swap or a drive-side firmware update would erase the one configuration known to hold
this gimbal - and re-deriving it means repeating two sessions of tuning. `Tools/pnu/motor_config/`
writes it down.

The record keeps three levels of evidence apart and does not promote between them: **CONFIRMED**, the
tuned gains stated for this configuration; **RECORDED 2026-12-14**, the drive settings read before the
tuning session and **not re-read after it**, so any of them may have changed without being reported;
and **UNCONFIRMED**, which is where the drive firmware revisions and the stored encoder origins sit.
The superseded gain set from the run that oscillated is kept beside it, marked do-not-restore.

> **A transcription is not an export.** If the CubeMars utility can write a configuration file, those
> exports should be collected later and committed beside these notes - what is here can be read, but
> not flashed. **No restore has been tested**, and no claim is made that these values alone are enough
> to reconstruct a drive without re-tuning.

Files: `Tools/pnu/motor_config/README.md`,
`Tools/pnu/motor_config/2026-12-15_c2a_hold_pass.md`, `CHANGELOG.md`.

**Verification: None.** A written record of settings reported by the operator and read from an earlier
utility session. **Nothing in it has been verified against the drives**, and the fourth motor remains
excluded from all testing.

---

## Docs, 2026-12-15 - C2-A stationary holding PASSED on hardware, and the test history consolidated

`PNU_OFP V5.1.31` unchanged. **Documentation only** - no source, parameter, motor gain, CAN protocol,
SAR or PMU change. Records the 2026-12-15 bench results against the `GZRO` implementation of the entry
below, which **remains uncommitted**.

**Stage C2-A stationary zero-position holding PASSED.** Log `2026-12-15 16-59-05.bin`, re-analysed
independently here; every operator-reported figure reproduced to six decimal places from `GIMB`,
`GHLD` and `MSG`. All three axes stayed within **0.05 deg** of the local zero across 53.4 s of RUN -
worst 0.049314 deg on Pitch - with `GIMB.Cmd` exactly 0.0 on all **8166** samples, `Stat` 0x1
throughout, no FAULT and no movement abort. Zero-setting confirmed on the **first** post-zero frame on
every axis, from +3.38, -4.45 and +4.20 deg to -0.001 deg.

**The movement abort and all-axis DISABLE were verified separately**, in the earlier `2026-12-15
13-33-37.bin` run where Yaw developed a growing oscillation after about 16 s, the 2 deg guard fired,
and all three axes reported disabled about 10 ms later. That log is **not held locally** and those
figures are operator-reported. **Shutdown from RUN was never exercised** - the successful log ends in
RUN.

**An empirically successful motor gain combination is recorded in ISSUES.md A18.2 for reproduction.**
Pitch and Yaw moved to Speed KP 0.010, Speed KI 0.003, Position KP 8.04 and Damping Factor 10; Roll was
untouched. **Four values changed per axis at once, so this is not a diagnosis** - Position KP fell 3.3x
on Pitch and 1.7x on Yaw, at least as plausible a cause as the damping. These live only in the drives'
non-volatile memory; the FC cannot read them back and no log records them.

**A quantisation cross-check computed here:** all ten reported values are exact half-integer multiples
of their decode LSB. Peak torque was **0.5 to 1.5 counts** against **99.5 counts** at the 2026-12-14
stall - unambiguous, but still not a measurement of holding torque and not a torque-limiter
verification. GIMBAL-006 is untouched.

**A configuration-management defect found during the review.** The firmware stamped githash
`3f8a4422`, which is HEAD - but HEAD contains only documentation and the entire `GZRO` feature is
uncommitted. The log proves it: `C2 zero roll sent, base f10` exists only in the corrected
implementation. **Both hardware runs executed code that no commit contains.**

Files: `ISSUES.md` (**A18** added; GIMBAL-001 status and A17.8 updated), `CHANGELOG.md`.

**Verification: Bench, for stationary holding only.** Normal loaded stabilisation, controlled position
changes, full communication timing compliance and SAR `ATT_FRESH` all remain **PENDING**.

**Not verified:** Yaw feedback timing is unresolved and now better characterised - 89.30 Hz RX against
99.04 and 98.18, worst Gap 100.001 ms, worst Age 90 ms, and **worst of all at startup**, 73 of 101
answers in the initial HOLD window. Yaw held correctly regardless, so **the stage C oscillation is not
attributed to CAN timing.** SAR ICD 14.7 `ATT_FRESH` <= 40 ms stays unverified, and whether gimbal
feedback age enters that chain at all has not been established. `GZRO` SITL and unit-test regression
stay deferred. The 0.05 deg result is an observation, not an acceptance requirement and not SAR
pointing accuracy.

---

## AP_PNUGimbal, 2026-12-14 - C2-A zeroes all three drives before the hold, behind CAN_Dn_PNU_GZRO

`PNU_OFP V5.1.31` **unchanged, deliberately**: the version is not bumped until the hardware test has
been run. **Authorised explicitly by the operator** as a bench experiment on the three installed
drives, closing the theoretical investigation of A11-A16 in favour of running the hardware.

**What changed.** With the new `CAN_Dn_PNU_GZRO = 1` (and `GRUN = 1`, which it requires), C2-A sends
**one CAN Zero Setting per axis in ALIGN** - after communication verification, while the probe is still
sending `Pos-Vel(0,0)`, and before anything opens a positive speed limit. Each axis must then report
within **0.5 deg** of zero on a **freshly received** sample before it is confirmed. The initial HOLD
targets **the literal 0.0 rad** rather than the pre-zero measured angle, which is the behaviour the
failed run of 2026-12-14 is attributed to. With `GZRO = 0` the path is **bit-for-bit the one that
shipped**.

**Confirmation is separated from hold performance.** The assembled gimbal has a centre-of-gravity
imbalance and the drives run `Position KI = 0`, so a loaded axis is expected to settle slightly off
target. Confirmation is a one-shot test on the first fresh post-zero sample, latched per axis, never
revoked by a later offset, with no simultaneity requirement - and **Zero Setting is never repeated to
trim an offset away**.

**The fresh-feedback rule.** `frame_cnt` is latched **after the CAN driver accepts the zero frame**,
and only a strictly greater count qualifies, so **a retained pre-zero reading cannot confirm an axis**.
Acceptance is not proof the drive has acted, so confirmation is a **1000 ms window**: an axis latches
on the first sample within 0.5 deg, and only the window expiring aborts the run.

**A queued zero now dies with an all-axis disable.** `send_universal()` ranks DISABLE above ZERO but
did not drop it, and `allow_transmit()` returns `any_pending()` in FAULT - so a zero queued just before
a fault would have gone out on the tick *after* the disable, writing a new origin at whatever angle the
unpowered axis had sagged to. `queue_enable(false)` now clears `PENDING_ZERO`.

**A C2-A-only movement abort** trips at **2.0 deg** from the zero reference, per axis from the moment
that axis confirms - so it is live before HOLD entry, through HOLD, and through RUN. It reuses the
existing HOLD-entry reference and the existing FAULT/DISABLE path, and because `_hold_rad` is 0.0 here
it is the same quantity `GHLD.MxD` already records.

**The lockout exception is one call site.** `zero_allowed()` is unchanged and `request_zero()` still
refuses. The diagnostic requires `GRUN`, `GZRO`, `ALIGN`, disarmed, and an axis that has not already
been zeroed this boot - a flag that is never cleared, including by clearing a fault.

**Not implemented, and explicitly excluded:** automatic homing, mechanical midpoint calculation, C2-B
movement, a loaded-payload FAULT policy, zero-speed arrest, and any change to flight-operational
initialization. `CAN_Dn_PNU_HOME` stays 0.

Files: `AP_PNUGimbal_Backend.cpp`, `AP_PNUGimbal_Backend.h`, `AP_PNUGimbal_CubeMars.cpp`,
`AP_PNU_CAN.cpp`, `AP_PNU_CAN.h`,
`ISSUES.md` (A16 retired, **A17** added), `CHANGELOG.md`.

**Verification: Build only.** CubeOrangePlus `./waf copter` passes, 211544 bytes flash free. Source
review covered the revised state sequence, the lockout exception, the fresh-feedback rule and the
FAULT/transmission ordering, and confirmed in source that `allow_motion()` excludes ALIGN so the zero
phase cannot command motion.

**Not verified:** everything else. **Hardware PENDING - the firmware has never run against a drive.**
**SITL and unit-test regression DEFERRED BY ENGINEERING DECISION**, to be run once the hardware
behaviour is established. The 0.5 deg, 2.0 deg and 1000 ms constants are **initial engineering values
chosen by the operator, not hardware-validated safety limits.** The movement abort bounds **travel,
not torque**: once an axis is mechanically blocked, the wind-up that follows is invisible to a travel
limit. On 2026-12-14 that was **Roll and Pitch**, which travelled to their stops and then built torque
while stationary; **Yaw held correctly, with no sustained torque increase.** The independent motor
power disconnect remains mandatory.

---

## Docs, 2026-12-14 - the 2026-12-07 bench evidence reassessed, and a zero-setting diagnostic proposed

`PNU_OFP V5.1.31` unchanged. **Documentation only** - no source, parameter, CAN protocol, SAR ICD or
control behaviour was touched, the zero-setting lockout was not removed, and nothing was implemented.
Follow-on to the bench entry below.

**A correction of record.** The GL60 II used for the 2026-12-07 single-motor work is a **fourth,
separate motor that is not in the gimbal**. It carries CAN id `0x01`, which is also Yaw's id - a
coincidence of addressing, not an identity. An earlier reading of this evidence proposed that Yaw was
that same drive, zeroed in December and still consistent because of it, which would have explained why
Yaw alone did not move. **That hypothesis is withdrawn and Yaw's near-null error is unexplained
again.** The correction is recorded at the bench table itself and at A15.4 rather than deleted, so it
is not reconstructed later.

**V5 is the observation that settles the speed-limit field.** The operator's account of the successful
bench sequence matches V2 followed by V6; the record also carries **V5**, which the account omits:
*"Raising only the speed limit above zero, same 0 rad target, moves the motor to 0 rad."* With the
shaft at a non-zero angle and the target at 0, raising the limit made the motor **travel to 0 and stop
there**. A signed velocity command does not stop at a position. **H1 is refuted by experiment rather
than by inference**, and the speed-limit reading now rests on four independent lines: V5, V6, the
vendor command vectors and Yaw's zero torque.

**V6 does not establish that zero-setting cures anything.** Writing the discrepancy as `b`, V5 settles
at `reported = -b`; the record says it reached 0 rad, so `b` was already near zero on that unit
*before* zeroing, and V6 then follows by construction. **V6 shows a drive holding at its own target,
not a drive being repaired.** Whether "moves the motor to 0 rad" means the reported feedback read 0, or
only that the shaft rotated and stopped, is unrecorded - V5's "does not establish" column is the one
row in that table left blank.

**C-1 is partly falsified.** The 2026-12-07 design review concluded Zero Setting *"is not needed"*
because the firmware seeds from feedback rather than sending a hard-coded 0.0, so the sequence
*"can never present the drive with old target, new speed limit"*. That reasoning assumed echoing the
measured angle back is equivalent to commanding zero error - the assumption H2 denies - and the
hardware run disproved it. **The necessity conclusion is withdrawn. The prohibition on automatic
zeroing in the same section is unaffected and stands**, and is reinforced by this result.

**The sequence comparison, which narrows the question.** `send_probe()` calls
`encode_pos_vel(0.0f, 0.0f, data)` - both literals - so **INIT/ALIGN already reproduces V2 byte for
byte**, and the 2026-12-14 run confirmed it on three installed drives for about 640 ms. What differs is
the next step: **C2-A changes two variables in the same frame**, `p_des` from `0.0` to the measured
angle and `v` from `0.0` to `PVEL`, where the bench changed one and held the other constant.
**No test has ever isolated which of the two produced the motion.**

**What was added to `ISSUES.md`:**

| | |
|---|---|
| **A15** | The bench evidence reassessed - V5's significance, why V6 proves less than it appears, the undocumented side effects of `0xFE`, the withdrawn correlation, how far V1-V6 transfer, the sequence comparison, and C-1's falsified half |
| **A16** | A zero-setting diagnostic, **proposed and not implemented**: preconditions P1-P8, a nine-step sequence whose steps 4 and 7 carry the result, criteria separating a real hold from a stalled motor, and what a success would and would not justify |
| **in place** | The bench table now names its test article as the fourth motor; C-1 carries a falsification note; the C1 parameter table marks `ROLID = 1` as the spare; the `GIMBAL-001` status row records H1 refuted; A14 N4 points at the diagnostic |

**Two design points worth carrying forward.** The zero would be issued **from the vendor utility, not
the FC**, which keeps `_zero_locked_by_commission` intact with no code change and resolves V6's own
recorded ambiguity about how the zero was sent. And the **spare motor is the right article to rehearse
on** - its origin carries no gimbal calibration, so overwriting it costs nothing - **but not to
reproduce the fault on**, since V5 suggests it does not have it. The decisive run has to be on Roll or
Pitch.

| | |
|---|---|
| **Verification** | **None, and none is claimed.** Documentation change. It re-reads bench observations recorded on 2026-12-07 and measurements from `2026-12-14 14-29-05.bin`; no test was run and no hardware was energised |
| **Not verified** | **C2-A remains FAILED on hardware.** `b` has been measured on no drive. Zero-setting has never been tested against the fault, its persistence is unknown, and holding at a **non-zero** angle after zeroing has never been demonstrated on any unit. No `ATT_FRESH` claim is made or implied |
| **Files** | `ISSUES.md` (new A15-A16; corrections at the bench table, C-1, the C1 parameter table, the `GIMBAL-001` status row and A14), `CHANGELOG.md` |

## Bench, 2026-12-14 - C2-A fails on hardware: the motors move, and the cause is the drive's position reference

`PNU_OFP V5.1.31` unchanged. **Documentation only** - no source, parameter, CAN protocol, SAR ICD or
control behaviour was touched. The *evidence* recorded here is **Bench**: C2-A was run on three real
CubeMars GL60 II drives for the first time, and it failed.

**What happened.** At `GRUN = 1`, `PVEL = 5`, with `CAN_D1_PNU_MODE = 1`, the driver seeded its hold
target from a fresh measurement on each axis - `GIMB.Cmd - GIMB.Pos` was **+0.000000**, bit-identical,
on all three - and held that target constant for the whole test. **Roll and Pitch began moving 60 ms
later and travelled +33.60 and +30.17 deg at 99.2 % and 95.2 % of `PVEL`** (R2 = 0.9998) until they
reached what appear to be mechanical limits. Yaw did not move. The operator disconnected motor power.
A second attempt the same day, after the drive-side `SpeedLimit` values were equalised, reproduced it.

**The cause, as far as evidence takes it.** Three drives, read on the CubeMars PC utility V1.6.8.5,
are **identical apart from the CAN id**, all in `ControlMode = 2:Pos`. They received *byte-identical*
`D4..D7`. The decisive measurement is **Yaw's torque: no trend at all across 8.74 s**, R2 = 0.038,
while Roll and Pitch wound up at +0.183 N.m/s once blocked. A signed-velocity reading of the second
float cannot produce that split on identical drives - Yaw would have had to either rotate or wind up
torque the same way. **Something per-axis is in the control path, and the only thing that differs is
`p_des`.** The surviving hypothesis is that the drive's position-command reference differs from its
feedback reference. **The mechanism is unidentified**, and the FC cannot see it: it observes the
drive's reported position and never its internal target.

**Eliminated, each by measurement rather than assertion:** a signed-velocity second float (above, and
the vendor's own command vectors pair a **-3 rad** target with a **+1.0** second float); a velocity
feedforward (`Position KP = 53.6` caps that at **0.0933 deg**; Roll travelled **360x** that); different
control modes between drives; and the `SpeedLimit` spread, which was never the active limit by a factor
of **613**. A `PMAX` mismatch - the A8.2 hazard - is also **not** what happened: `PMAX = 1.2` on all
three.

**Measured, and new:**

| | |
|---|---|
| **`PMAX`, `VMAX`, `TMAX` are feedback encoding ranges** | Confirmed from the log's own quantisation steps against the sec 7 decode, on all three drives, to four significant figures. The FC decode is correct. So `VMAX = 3.0 rad/s` is **not** a speed limit - the drive's limiter is `SpeedLimit = 53.47`, 17.8x larger - and the FC is blind to motion above **172 deg/s** |
| **No torque limiter was seen to engage** | Peak 0.486 N.m, **4.9 %** of `TMAX`, ramp still perfectly linear at power-off. `GIMBAL-006` is unchanged |
| **The position reporting ceiling nearly bit** | `PMAX` caps `GIMB.Pos` at **+/-68.75 deg**. Pitch reached **+62.07 deg - 90.3 % of full scale, 6.68 deg of headroom.** Any movement protection built on `GIMB.Pos` must treat approach to +/-`PMAX` as a fault in its own right |
| **The gains are not SI quantities** | The blocked axes imply **2.09 N.m per (rad/s) per second** against `Speed KI = 0.004` - a factor of 524 absorbing loop rate, internal velocity unit and torque scale. No individual gain may be used to tune anything |
| **Stopping transmission is not an abort** | A Pos-Vel frame is a latched setpoint. With `CAN Timeout = 0` and no documented watchdog behaviour, an axis mid-travel may keep travelling after the FC falls silent |

**The protection that does not exist.** `HOLD` completion at `AP_PNUGimbal_Backend.cpp:1518-1551`
checks `fb.valid` and `status_is_enabled()` and then enters RUN **unconditionally**.
`_rate_max_dev_rad[axis]` is computed, logged as `GHLD.MxD`, printed to the GCS - and discarded. The
firmware announced **+4.146 and +4.486 deg of excursion and entered RUN anyway**; the axes then
travelled about 29 deg each. **A displacement gate on HOLD -> RUN is the highest-value change this
incident identifies. It is not implemented here, and no threshold is proposed.**

**A numbering trap, recorded because it is an easy and dangerous "fix".** The utility calls the mode
`2:Pos`; the CAN arbitration id uses **mode = 1** for that frame and mode = 2 for the velocity-only
frame. **`CAN_D1_PNU_MODE = 1` is correct and must not be changed to 2** - that would emit `0x201`
with an 8-byte payload.

**What the run did establish**, recorded separately so the failure is not read as a communication
failure: three-axis detection and verification in 618 ms; `Stat = 0x1` throughout, including while
stalled; 100 Hz transmission with `GHLD.TxF = 0` on every row; 99.6 / 98.4 / 88.4 Hz feedback;
`GHLD.MxD` correct on hardware; and FAULT at exactly `FB_TIMEOUT_MS` after feedback loss. **None of
this is a pass.** The rate figures were measured on a gimbal that was stalled or travelling.

| | |
|---|---|
| **Verification** | **Bench** for the recorded evidence - three GL60 II drives, `2026-12-14 14-29-05.bin`, plus the utility screens. **None** for the documentation change itself; no code was run and no test was executed |
| **Not verified** | **C2-A remains FAILED on hardware.** No `ATT_FRESH` claim is made or implied. The H2 mechanism, the magnitude of the reference discrepancy, the per-drive firmware revision, the effect of `UNIVERSAL_ZERO`, whether a zero speed limit aborts, and behaviour above +/-`PMAX` are all open - `ISSUES.md` A14 N1-N6 |
| **Files** | `ISSUES.md` (new A11-A14; `GIMBAL-001` status and versions rows; pointers added under A8.1 and A9), `CHANGELOG.md` |

## Docs, 2026-12-14 - A8 becomes self-contained, and `PMAX` becomes a pre-energisation gate

`PNU_OFP V5.1.31` unchanged. **Documentation only** - no source, parameter, CAN protocol, SAR ICD or
control behaviour was touched, and no existing safety precaution, abort condition, mechanical support
requirement or emergency-disconnect requirement was changed or removed.

**The finding.** A read-only review of the Pos-Vel paths found that the two directions are asymmetric:
position **feedback** is decoded through `CAN_Dn_PNU_PMAX` in every mode
(`AP_PNUGimbal_CubeMars.cpp:106`, and the comment at `:186-188` says so), while the Pos-Vel position
**command** is transmitted as a raw IEEE-754 float32, unscaled and unclamped (`:79-84`, sent at `:413`).
C2-A joins the two ends - `hold_seed_targets()` takes the decoded feedback as the hold target
(`AP_PNUGimbal_Backend.cpp:1344-1360`) and deliberately bypasses `set_target()`, where the only position
clamp lives (`:1835`, `:1869`).

**So a `PMAX` mismatch is a motion hazard on this stage, not a scaling error.** If the FC and the drive
differ by a factor k, the FC reads k x the true angle and commands the drive there - rate-limited by
`PNU_PVEL`, bounded in magnitude by nothing on this path. **In MIT the same mismatch cancels exactly**,
which is why no earlier stage could have exposed it. The only thing that fires is the out-of-clamp
warning, which is the same line A8 already tells the operator to expect and not to tidy away.

**What changed in `ISSUES.md` A8.** Five new blocks and two new steps, all additive:

| | |
|---|---|
| **A8.1** | Per-drive configuration table for **all three** drives, with the FC defaults, the single-motor C1 ids and the single-motor C1 scaling each marked explicitly as **not evidence**. Five unresolved items U1-U5 that block step 4 |
| **A8.2** | The `PMAX` hazard, with the encode/decode asymmetry, every bypassed clamp, and the 12.5-against-1.2 figure kept as an **illustration** rather than a description of the installed hardware |
| **A8.3** | The hand-rotation check promoted from a post-hoc invalidation note to a **mandatory pre-RUN gate**, extended to three axes, with the offset-versus-scale distinction and the direction check. **No acceptance tolerance is invented** - it is recorded as requiring an explicit engineering decision |
| **A8.4** | Pos-Vel units **resolved for position** (`rad`, specified, `gl-ii-gimbal-motor-drive-user-manual.pdf` V1.0.0 2024-07-18 pp.44-45) and **provisional for the speed limit** (`rad/s`, against the manual-wide velocity-unit conflict that document records). States that an analyser trace cannot resolve it - a trace shows what was transmitted, not how the drive reads it |
| **A8.5** | The consolidated parameter set, every value classified FIXED / VERIFY / PRESERVE / UNRESOLVED, with reboot conditions - including that `CAN_P1_BITRATE` needs a reboot and **is not marked `@RebootRequired`** |
| **A8.6** | What a passing session closes and what it does not, as a list: `A9` #7 only. `ATT_FRESH`, `GIMBAL-006`, `GIMBAL-007`, `C2-E` and `C2-B` readiness all stay OPEN. The prohibition on automatic zero setting is restated unchanged |
| **steps 0b, 1b** | A8.1/A8.5 before energising; the A8.3 gate after C1 completes and before `GRUN` |

**One contradiction recorded rather than resolved.** The project record says earlier GL60 II bench
configurations used 500 kbps; the vendor reading in `PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 1 says
the bus bitrate is **fixed at 1 000 000 bit/s** and documents no way to change it. These disagree, and
neither document settles it - the utility screens do. Logged as A8.1 U3.

| | |
|---|---|
| **Verification** | **None, and none is claimed.** Documentation change. The source statements it rests on were read at `d8330dd70b`; no test was run and no hardware was energised |
| **Not verified** | Hardware. C2-A remains software-verified and hardware-unverified, and A8.6 now says so explicitly |
| **Files** | `ISSUES.md` (A8 only - A8.1 to A8.6 and two step rows) |

## Firmware, 2026-12-14 - the hold summary says both numbers, and the matrix is re-run (no version bump)

`PNU_OFP V5.1.31` unchanged. Follow-on to the `MxD` entry below.

`MxD` fixed the log but not the line the bench operator hears, which still reported only the net
displacement - `C2 roll moved 0.00 deg during the hold` for an axis that moved 3 degrees. The hold
summary now carries both: `C2 roll final +0.00 deg, max +2.99 deg`, from the same two expressions
`GHLD` writes, so the spoken line and the logged row cannot disagree. The format string is a named
constant so its length is measured by a test: 49 characters typical, 52 worst case against a
50-character chunk, which `GCS_Common.cpp` already splits and reassembles for the longer `C2 gap`
line.

Nothing else changed - no motor command, state transition, CAN frame, parameter or control path.

| | |
|---|---|
| **Verification** | **SITL** - the full **18-case C2-A matrix re-run end to end: 18 PASS, 0 FAIL, 0 NOT RUN**, including `GIMB.Cmd` still bit-identical across `St 8 -> St 3` at the value A7 recorded. A scripted excursion inside the hold window logs `Mov 0.0, MxD 2.9944` and says `final +0.00 deg, max +2.99 deg`. 95 unit tests pass (57 PNUGimbal backend, +2 new; 10 CubeMars; 12 SAR nav; 14 SAR TX; 2 SAR bench) |
| **Not verified** | Hardware. No motor has held a position under gravity with this build |
| **Flash** | CubeOrangePlus 1 752 932 used (+16 B), 213 144 free |
| **Files** | `AP_PNUGimbal_Backend.h/.cpp`, `tests/test_pnugimbal_backend.cpp`, `ISSUES.md` (A8, A10a, A10b), `CHANGELOG.md` |

Timing is reported as a band, not a number: three runs of the identical binary span 35.8-55.0 ms on
the hold `Gap`, so the metric cannot resolve a change of this size. `ISSUES.md` A10b has the detail.

## Firmware, 2026-12-14 - GHLD records the largest excursion, not the last one (no version bump)

`PNU_OFP V5.1.31` unchanged. `GIMBAL-001` stage C2-A, before the first hardware session.

**The problem.** `GHLD.Mov` is read once, when the measurement window closes. An axis that sagged
under gravity mid-window and was pulled back by the hold reports `Mov = 0.00` - the one number the
bench operator reads says nothing moved. A8 worked around it by exporting `GIMB.Pos` at 50 Hz and
taking the maximum by hand afterwards.

**The change.** `GHLD` gains a 13th field, `MxD`: the signed displacement with the largest absolute
value seen anywhere in the window, in degrees, accumulated in `note_feedback_received()` at every
accepted feedback frame and reset in `rate_open()` with each window. The reference stays the
HOLD-entry angle `_hold_rad[axis]`, which `rate_open()` deliberately does not re-base, so a slow
walk away from the hold is not hidden by a window boundary. Invalid feedback cannot enter it.

**Nothing else changed.** No motor command, no state transition, no CAN frame, no parameter, no
control timing. The record grew from 12 fields to 13 and from 47 to 51 bytes; every `.BIN` carries
its own `FMT`, so pre-change logs still parse with their own 12-field definition.

| | |
|---|---|
| **Verification** | **SITL** - a scripted +3.0 deg excursion returned exactly to 0.0 inside one RUN window logs `Mov 0.00, MxD +2.99`. 93 unit tests pass (55 PNUGimbal backend, +8 new; 10 CubeMars; 12 SAR nav; 14 SAR TX; 2 SAR bench). Three negative controls each failed a different, correct set of tests |
| **Not verified** | Hardware. No motor has held a position under gravity with this build |
| **Flash** | CubeOrangePlus 1 752 916 used (+100 B), 213 160 free |
| **Files** | `AP_PNUGimbal_Backend.h/.cpp`, `tests/test_pnugimbal_backend.cpp`, `ISSUES.md` (A5, A8, new A10), `CHANGELOG.md` |

`ISSUES.md` A10 has the detail, including the one case deliberately left untested and why.

## Firmware, 2026-12-09 - the SAR bundle is longer than the hardware TX queue (no version bump)

**SAR-003.** The first CubeOrangePlus-to-SAR bench test transmitted no complete
navigation bundle at all: 402 dropped out of 402 attempted, every one failing at 0x407.

The cause is arithmetic, not timing. `AP_HAL_ChibiOS/CANFDIface.cpp` sizes the STM32H7
FDCAN Tx FIFO at `FDCAN_TX_FIFO_BUFFER_SIZE` 126 words over `FDCAN_FRAME_BUFFER_SIZE`
18, which is **seven elements**. ICD 7.3's bundle is **nine frames**, and
`AP_PNUSAR::send_bundle()` submitted them in one uninterrupted loop. Submitting a frame
costs a few microseconds; clearing one off a 1 Mbit/s bus costs about 111. The eighth
submission - 0x407 - is therefore refused on a perfectly healthy bus, always, and the
existing `res != 1` path abandoned the bundle there.

`CANIface::send()` returning 0 is "Tx FIFO full" (`CANFDIface.cpp`, the `TXFQS_TFQF`
branch), which is what `failed 0` in the bench log meant.

Fixed by `AP_PNU_CAN::send_frame_wait()`, which waits for TX space through
`CANIface::select()` and retries the same frame, under one budget for the whole bundle
(`AP_PNUSAR_TX_WAIT_BUDGET_US`, 1500 us). Frame order, the 10 Hz rate, the
abandon-on-failure rule and the drop accounting are unchanged. `send_frame()` is now
`send_frame_wait()` with a zero budget, so PMU and PNUGimbal behave exactly as before.

**Not a fix for the missing 0x406.** The receiver saw 0x400 through 0x405 only, while
this analysis says seven frames reached the FIFO. Acceptance into the FIFO is not
transmission, and the gap is not yet explained - see ISSUES.md SAR-003. The decisive
measurement is `tx_success` against `tx_abort` in `@SYS/can0_stats.txt`.

| Evidence | Result |
|---|---|
| **Unit test** | 14 new tests in `libraries/AP_PNUSAR/tests/test_pnusar_tx.cpp`, against a fake interface with a settable TX capacity. 8 of them fail against the pre-fix behaviour |
| **Unit test** | 83 PNU tests pass in total; the 47 gimbal tests are unchanged |
| **SITL** | nominal SAR run, 139 complete bundles, 0 discarded, all nine ids. Proves no regression, NOT the fix - SITL's CAN queue is 100 deep and reports write space unconditionally |
| **Build** | CubeOrangePlus 1,752,816 B production and 1,753,128 B bench, +188 B each |
| **Bench** | **NOT PERFORMED.** No hardware has run this change |

---

## Firmware, 2026-12-07 - C2-A's worst gap was not a gap; corrected before the hardware test (no version bump)

**`GIMBAL-001` stage C2-A, measurement correction.** `PNU_OFP V5.1.31` is unchanged and no
parameter changed. Found by the source-level review held before the first physical GL60 II run,
prompted by one number that could not be true: a 100 Hz feedback stream reported a **worst gap of
1 ms**.

**It could not be true, and the reason is the tick order.** `rate_sample()` read the feedback
**age** once per driver tick, and the driver tick runs immediately after the RX drain that has
just stamped the frame - `rx_spin()`, `tx_spin()`, `update()`, all inside `AP_PNU_CAN::loop()`.
On a stream answered every tick the sampled age is near zero **whatever the interval between
frames was**; on a genuinely missed answer it reads roughly one tick *less* than the true gap.
It under-reported, and the comment above it claimed it never could. At C1's 100 ms probe period
the error is small and C1's 95-122 ms figures stand; at a 10 ms command period the proxy
collapses.

**What replaced it.** `note_feedback_received()`, called from
`AP_PNUGimbal_CubeMars::handle_frame()` the moment a frame is stored - the only place the
arrival time exists - measures the interval between consecutive accepted frames per axis in
**microseconds**. The tick-sampled age is kept, separately and correctly labelled, because it is
the quantity `check_feedback_timeout()` and `GIMBAL-009` act on.

| Same run, same axis, same window | `Gap`, at arrival | `Age`, at the tick |
|---|---|---|
| Hold window | **24.2 ms** | **1 ms** |
| RUN windows | 38.3 - 88.3 ms | 10 - 30 ms |

**`Mis` was misleading and is now two numbers.** It counts commands after which no new frame had
arrived by the time the *next* command went out - which a drive one tick behind produces just as
readily as a drive that dropped the answer. It is an **upper bound on losses**, renamed `Late`.
The losses are TX - RX at the window's close, reported and logged separately as **`Uns`**. The
original `TX = RX = 101, Mis = 1` was therefore one scheduling slip and **zero lost frames**;
the corrected run reads `Late` 2-13 with `Uns` **0** in every window.

**RUN is now measured, not just the hold.** The window re-opens at `HOLD -> RUN` and every
**5000 ms** in RUN, each one re-baselined, so communication during the hold and communication a
minute into RUN are separate comparable numbers. INIT and ALIGN stay with `GCMI`, which measures
them at the probe period. `GHLD` gains a phase column and the new fields:
`TimeUS, I, Ph, TX, RX, El, Gap, Age, Late, Uns, Mov, TxF` - superseding the
`TX, RX, El, MxG, Mis, Mov, TxF` of the entry below.

**The command stream does not pause across `HOLD -> RUN`**, and the position does not step:
`allow_motion()` and `allow_transmit()` are true in both states, `transmit()` runs after
`run_state_machine()` on the transition tick, and `commanded` already equals `target`. Only the
measurement window restarts.

**Unit test** - **47 of 47 pass**, two new: the gap is measured between arrivals and not at the
tick (one arrival is not a gap, it is per axis, a later shorter interval does not lower the
worst), and a window boundary cannot manufacture one.

**SITL** - 35 s nominal run, `GRUN = 1`: hold window 99/99 frames over 1001 ms, then four RUN
windows of 478-489 frames over ~5003 ms each, `Mov 0.00 deg` throughout, `TxF 0`. The two
`GRUN = 0` regressions re-run and unchanged - an autonomously talking drive reaches RUN
(`GIMB.St 3`), a command-response drive still ends in FAULT (`GIMB.St 0 -> 5`) at t = 5.001 s -
and C1 isolation re-run and unchanged, `COMMISSION -> FAULT` with no RUN and no HOLD.
**The 95-98 Hz rates and the 38-88 ms gaps are the FC's own driver thread on a loaded
development desktop**, not a drive limitation and not a bus measurement.

**Build** - CubeOrangePlus, 1 752 628 B flash used, 213 448 B free: **+576 B** over C2-A as
committed.

**Consequence for the hardware test.** The 100 ms worst-gap abort criterion previously written
into `ISSUES.md` section A8 was a threshold against the metric that under-reported, and it is
**withdrawn rather than rescaled** - what a healthy GL60 II on a CubeOrangePlus produces is
exactly what the first run is for. Shaft movement, any status but `0x1`, and any CAN TX failure
still abort on the spot.

---

## Firmware, 2026-12-07 - C2-A reaches RUN and holds, commanding no movement (no version bump)

**`GIMBAL-001` stage C2-A.** `CAN_Dn_PNU_GRUN`, index 35, default **0**. `PNU_OFP V5.1.31` is
unchanged. **No hardware has run this.**

**What it does.** With `GRUN` set, INIT runs **the same detect-then-verify sequence C1 runs** -
one axis at a time, CLEAR, ENABLE, `Pos-Vel(0, 0)` at 100 ms, five answers over 500 ms with a
250 ms worst-gap bound, all three axes - then seeds the command from a measurement **no older
than 20 ms**, holds exactly that angle for **1000 ms** while measuring the command and feedback
rates, and enters RUN still holding it.

**It never commands movement, and that is the stage rather than a limitation.** `set_target()`
returns early for the whole session, so no mount target is ever accepted; what would move the
mount is C2-B and C2-B is not written. The driver reaches RUN so the measurement continues past
the window and so `GIMBAL-009`'s RUN status rules apply to it.

**`State::HOLD = 8`, appended** - `GIMB`'s `St` column logs the raw value and 0 to 7 are fixed by
every log already recorded on hardware. New dataflash record **`GHLD`**, one row per axis when
the window closes: `TX, RX, El, MxG, Mis, Mov, TxF`.

**The INIT and ALIGN frames are byte-identical to C1's.** That is the sequence three real
GL60 II drives have passed twice, and changing it would make the hardware evidence stop applying
to the path that flies. `run_commission()` was split so both callers share one implementation -
`run_comm_sequence()` returns a `CommOutcome` and decides nothing about the ending.

**The hold target is written directly and is NOT clamped.** Two of the three angles measured on
the bench lie outside the default clamps - roll -31.1 against 30 deg, yaw +35.4 against 20 - and
with no homing the clamp is centred on the encoder zero. Pushing the hold target through it
would turn the hold into a correction sweep of up to 15 degrees on its first frame. **An encoder
reading outside the configured bounds is reported and held, never corrected.** This diverges
deliberately from the architecture review's proposal to *refuse* RUN in that case; the refusal,
or a measured origin, stays a C2-B prerequisite.

**A `GRUN` session cannot fly.** `healthy()` is false throughout, RUN included, so the pre-arm
check stops it; arming during the hold or in RUN faults within tens of milliseconds; zero-setting
is locked out for the boot. The backend **refuses to start** with `SLEW = 0`, with `HOME = 1`, or
with `GCMI = 1` - refusing rather than silently disabling C2-A, so an operator cannot believe a
hold is protecting the payload when nothing is.

**Unit test** - 45 of 45 pass, seven new in `PNUGimbalC2A`: the unclamped hold target against the
three measured bench angles, the 20 ms seed bound and its three failure reasons, the timing
constants hanging together, `allow_motion()`/`allow_transmit()` across all nine states, the probe
gate confined to COMMISSION and - only under `GRUN` - INIT and ALIGN, and `healthy()` false.

**SITL** - 18 cases against the fake gimbal in `posvel-only` mode, all passing. Three axes
verified in **621-637 ms**; ALIGN to HOLD in **15-35 ms**; `GIMB.Cmd` **bit-identical** across
`HOLD -> RUN`, so there is no position step; **`moved 0.00 deg` on every axis in every run**;
feedback loss, an injected `0xA` overcurrent, and arming each fault the hold within 34-818 ms and
**never reach RUN**. An axis parked at 25 deg with a 20 deg clamp was held at 25 deg and warned
about, not corrected. The two `GRUN = 0` regressions are unchanged: an autonomous drive reaches
RUN at t = 0.012 s, a command-response drive still times out into FAULT at t = 5.000 s.

**Measured rates, nominal run:** TX 101, RX 101 over 1003 ms = **100 Hz each way**, worst gap
**1 ms**, 1 missed command, 0 CAN TX failures. **These are not an `ATT_FRESH` result and the
firmware says so on the GCS** - they are FC-side counts against a fake that answers one frame per
command by construction. ICD 14.7's 40 ms budget still needs a listen-only analyser.

**Build** - CubeOrangePlus, 1 752 052 B flash used, 214 024 B free: **+3 128 B** over the C1
hardening commit, for a feature that is off by default.

**Still open before C2-B:** the unmeasured origin (`GIMBAL-007`), the unverified continuous
torque limit (`GIMBAL-006`), command-to-answer latency, the `ATT_FRESH` budget, the speed-limit
ramp, and the fact that **nothing here has run on a motor**. The hardware procedure is in
`ISSUES.md` section A8.

---

## Verification, 2026-12-07 - D1, D2 and D3 pass on hardware (no version bump)

**No code changed in this entry.** It records the bench result for the C1 hardening committed
immediately below, and a stage C2 architecture review that is **not implemented**.
`PNU_OFP V5.1.31` is unchanged.

**Bench** - the *hardened C1 run*, three GL60 II drives, `GDLY = 12000`, disarmed:

| Axis | Motor id | Verdict | Status | Probes / answers | Worst gap | Window |
|---|---|---|---|---|---|---|
| roll | 3 | **VERIFIED** | `0x1` | 6 / 6 | 102 ms | 500-502 ms |
| pitch | 2 | **VERIFIED** | `0x1` | 6 / 6 | 93 ms | 500-502 ms |
| yaw | 1 | **VERIFIED** | `0x1` | 6 / 6 | 93 ms | 500-502 ms |

`C1 COMPLETE (all axes verified)`, `COMMISSION -> FAULT`, zero-set lockout announced, expected
feedback-stop messages after shutdown. No Zero Setting, no RUN. **All three fixes confirmed on
hardware.**

**The worst-gap figures are the first real measurement of how reliably these drives answer.**
Two of three came in below the 100 ms probe period, which is only possible if the reply beat
the following probe - no probe was missed on any axis. **It does not measure latency**: a
100 ms probe period cannot resolve anything finer than itself, and says nothing about a 10 ms
command period.

**`GIMBAL-001` stays OPEN.** Verified: initial detection, cold-start reproducibility, sustained
verification. Not verified: normal RUN communication at the control rate, and SAR ICD 14.7's
40 ms `ATT_FRESH` budget. Not implemented: stage C2, and stage 5 Pos-Vel homing.

**A stage C2 architecture review is recorded, and it corrects the previous one.** The earlier
review said the seeded position is the first transmitted frame. It is not: `transmit()` gates
on `commanded_valid()`, which only `set_target()` sets, so **nothing is transmitted until the
mount's first target arrives at 50 Hz** and the seed survives only as the slew limiter's
starting point. That is safer than claimed - but `CAN_Dn_PNU_SLEW = 0` disables the limiter
entirely and would make the first frame a step, and the clamp still sets a destination the
shaft is not at while unhomed.

The review also covers: hoisting C1's detect-then-verify machinery into a helper shared with
INIT, so the path that flies is held to the same standard D1 imposed on the bench; 50 Hz
against 100 Hz, where bus load is 3.3 % against 6.7 % and **100 Hz is recommended for
`ATT_FRESH` margin, not for rate** - at 50 Hz one late tick exhausts half the budget, and
`PMU-004` is precedent for that happening silently; a listen-only CAN analyser as the right
instrument for latency, gaps and losses, with an FC-side fallback; and a staged first no-load
motion test. **Nothing in it is implemented.**

`GIMBAL-006` remains an open safety prerequisite for any loaded motion, no automatic Zero
Setting, and no Pos-Vel contact-based homing - `homing_supported()` still refuses any mode but
MIT.

---

## Firmware, 2026-12-07 - C1 verifies sustained feedback, not one frame (no version bump)

**`GIMBAL-001` stage C1 hardening: D1, D2 and D3. `GCMI` is still OFF by default and still has
no path to RUN.** `PNU_OFP V5.1.31` is unchanged.

**Dates normalised in this commit.** Every stage B and stage C bench run and firmware change
happened on **2026-12-07**; three earlier entries and several source comments dated some of
them 2026-12-08, which was wrong, and have been corrected against the commit record. The
same-day bench runs are now named by event - *first boot*, *stage B run*, *first C1 run*,
*cold-start C1 run* - because a date no longer tells them apart.

**Bench first, because it is what prompted this.** All three GL60 II drives **power-cycled**,
unchanged C1 firmware, `GDLY = 12000`, commissioning from `t = 12410 ms`: roll id 3 at
-31.1 deg, pitch id 2 at +17.1 deg, yaw id 1 at +35.4 deg, all DETECTED with status `0x1` on
one probe each, `C1 COMPLETE`, `COMMISSION -> FAULT`, no zero-set, no RUN. **The cold-start
question is settled** - the sequence works from cold and that is no longer a C1 blocker.

**And a correction.** The previous entry's reconstruction attributed one feedback frame each to
`CLEAR`, `ENABLE` and the probe and concluded the drive answers every command addressed to it.
**That conclusion is withdrawn**: it was inferred from GCS statustext ordering, which cannot
establish a command-to-response relationship. What is verified is that a `Pos-Vel(0, 0)` probe
is answered from cold with status `0x1`, and that something arrives earlier reporting `0x0`.
**The stage B result - 150 `ENABLE` frames, `rx_received = 0` - stands and still conflicts with
that, and the difference is UNRESOLVED.** A listen-only CAN capture would settle it; no
firmware is being added for a diagnostic question.

**The defect the cold-start run made concrete.** Every axis passed on `1 probe / 1 answer`.
Three frames, in about 150 ms, were the whole evidence base for three drives that will have to
answer a 100 Hz command stream in RUN - and a drive that answers once and dies passed
identically.

**D1 - detection and verification are now separate.** `DETECTED` (`GCMI.CSt = 4`) keeps its
criteria, announces itself as "verifying" and starts the next axis; it no longer completes the
run. `VERIFIED` (`CSt = 6`, appended) needs **five answers**, **500 ms** since detection, a
**worst feedback age of 250 ms or less**, status still `0x1`, and validity never lost.

**The worst gap is the check that matters**, not the frame count: an axis can be answering on
the tick it is judged and still have been silent for 400 ms inside its window. The bound is
deliberately tighter than the 500 ms feedback timeout, so a silenced axis fails at `worst gap
251 ms` rather than waiting for validity to lapse.

Axes still start in order but every detected axis is probed and judged every tick, so roll
verifies while pitch is being detected; the run completes only when all three are verified at
once, and an axis that has already verified is held to the same standard for the rest of the
run. A healthy run takes about **630 ms**; the whole run is capped at **5100 ms**.

**None of this measures a rate.** Five answers to a 10 Hz probe says nothing about ICD 14.7's
40 ms `ATT_FRESH` budget. That still blocks step 3f.

**D2 - a FAULT reached through C1 refuses a zero.** C1 ends in FAULT by design and prints three
uncalibrated angles, so reaching for a zero is the obvious next move - and the two bench runs
agree to within 0.1 deg across a power cycle, which is supporting evidence that the reference
persists. The policy moved into a pure `zero_allowed()`: `MAINTENANCE` is **unchanged**, a
FAULT this boot did not reach through C1 is **unchanged**, and a FAULT that did is refused
until reboot. `request_zero()` has no caller in the tree (`GIMBAL-008`), so unit tests are the
only thing that can exercise it at all.

**D3 - the expected silence after a successful run.** The probe stops, the motors are disabled,
and 500 ms later every axis reports a loss. **Only the severity and wording change, and only on
a successful run in FAULT**: `INFO ... feedback stopped, expected`. A failed run keeps its
warning, every other state keeps its warning, and the validity flag, origin invalidation,
counters and `GIMB` record are untouched everywhere. RUN's feedback-loss fault never came
through this function - it lives in `run_state_machine()`'s RUN arm.

**D4 - unchanged by decision.** FAULT stays terminal, no automatic reinitialisation, no new
recovery path; a reboot remains the way to repeat commissioning.

**Verification**

- **Build**: CubeOrangePlus 1,748,924 B flash used (+908), 217,152 B free. SITL copter clean.
- **Unit test**: 38 gtests in `test_pnugimbal_backend`, 9 new - `comm_verify_judge`, the
  constant relationships, the appended `CommState`, and both rows of the zero gate. 10 in
  `test_pnugimbal_cubemars`, 12 in `test_pnusar_nav`, 140 Python.
- **SITL**: three healthy axes verify in 630 ms with a worst gap of 101-103 ms; an axis that
  answers once then dies now FAILS at `worst gap 251 ms` where it previously passed; a 300 ms
  gap followed by recovery fails; an already-verified axis silenced later fails; and the
  one-motor, missing-axis, wrong-Master-ID, wrong-motor-id, faulted-drive, never-enabled,
  arming, stage B and normal-operation cases are unchanged.
- **Bench**: the cold-start detection result above. **The sustained-verification window has
  never run against a real drive** - that is the next bench step and a C2 prerequisite.

---

## Verification, 2026-12-07 - stage C1 passes on three real GL60 II motors (no version bump)

**No code changed in this entry.** It records a hardware result against the firmware committed
immediately below, and the analysis of what that result does and does not establish.

**Bench** - the *first C1 run*, warm drives; the *cold-start C1 run* is in the entry above -
three GL60 II drives, Pos-Vel mode, `GDLY = 12000`, `GCMI = 1`, disarmed:

| Axis | Motor id | Verdict | Status | Reported position | Probes / answers |
|---|---|---|---|---|---|
| roll | 3 | DETECTED | `0x1` | -31.1 deg | 1 / 1 |
| pitch | 2 | DETECTED | `0x1` | +17.2 deg | 1 / 1 |
| yaw | 1 | DETECTED | `0x1` | +35.3 deg | 1 / 1 |

`C1 COMPLETE`, then `COMMISSION -> FAULT`. No Zero Setting, no RUN - exactly as designed.

**What is now VERIFIED: communication detection.** A GL60 II answers a `Pos-Vel(0, 0)` frame on
the configured Master ID with a decodable feedback frame reporting enabled. The whole host-side
chain - arbitration id, DLC, Master ID filter, motor-id nibble, status nibble, per-axis routing
- is verified against real hardware.

**`GIMBAL-001` is NOT closed.** Detection is not operation. The feedback **rate** - the part
that blocks step 3f - is still unmeasured, the RUN path is untested, and the run's entire
evidence base was three frames in about 150 ms.

**Three findings came out of the messages around the result**, all analysed in `ISSUES.md`:

- The `disabled (0x0)` then `enabled (0x1)` pair per axis, and the 4 / 3 / 3 frame counts, are
  all explained by the drive answering **every** command frame addressed to it, including
  `CLEAR` and `ENABLE`, and stopping once disabled. **That contradicts the stage B reading**
  (150 `ENABLE` frames, `rx_received = 0`) on the same wiring. The hypothesis that reconciles
  them - the drive only starts answering after it has received a Pos-Vel command since power-up
  - must be settled by re-running C1 on cold drives before C2 is written.
- The post-run `feedback lost` warnings are correct: the probe stopped and the motors were
  disabled, so silence is the intended outcome. A state-aware suppression of the **message
  only**, in FAULT, is proposed; it cannot affect RUN feedback-loss detection, which lives in
  `run_state_machine()`'s own RUN arm and not in `check_feedback_timeout()`.
- The three positions are **motor-frame** readings against an unverified origin. Two of them -
  roll at -31.1 deg and yaw at +35.3 deg - lie **outside** the default `MRLL`/`MYAW` clamp, so
  a correct C2 would begin by swinging yaw fifteen degrees. Raw encoder position is not
  physical gimbal angle and nothing has been homed.

**Four stage C1 defects are recorded** for correction before C2, led by: one answered probe is
accepted as a pass, and a drive that answers once and dies passes cleanly.

**A stage C2 design review is recorded** covering the INIT-to-RUN transition, the first
non-zero speed limit, seeding, the feedback rate against ICD 14.7's 40 ms `ATT_FRESH` budget,
RUN feedback loss, origin calibration - homing is unavailable in Pos-Vel mode - and a staged
first-motion procedure. **Nothing in it is implemented.**

---

## Firmware, 2026-12-07 - sequential Pos-Vel commissioning for the gimbal (no version bump)

**`GIMBAL-001` stage C1: a disarmed-only commissioning mode that proves a drive answers, and
goes no further. OFF by default; at its defaults this firmware behaves exactly as
`038b2d47f3` did.** `PNU_OFP V5.1.31` is unchanged.

**The readings this answers.** Correcting reversed CAN_H/CAN_L turned the first-boot bench
result (`tx_requests=9, tx_success=0, tx_timedout=9`) into `156 / 156 / 0` with `ECR = 0`.
Every frame is now acknowledged - and `rx_received` is **still 0** after 3 `CLEAR` and 150
repeated `ENABLE` frames. Stage B's premise is disproved on hardware: this drive does not
answer the universal commands. What it does answer, on the bench, is an ordinary Pos-Vel
command - **whether or not it was ever enabled**.

**What was added**

| | |
|---|---|
| `CAN_Dn_PNU_GCMI` | index 34, `AP_Int8`, default **0**, `0:Disabled, 1:Sequential Pos-Vel commissioning`, `@RebootRequired` |
| `State::COMMISSION` | **appended as 7**, for the same reason STANDBY was appended as 6 |
| `CommState`, `comm_judge()` | per-axis progress, and the verdict as a pure function |
| `queue_enable_axis()`, `axis_pending()` | per-axis `ENABLE`. `queue_enable(false)` stays all-axis - `set_state(FAULT)` depends on it |
| `send_probe()` | the no-motion frame for the **configured** mode |
| `GCMI` log record | probe count, valid count, feedback age, status and position, per axis |

No parameter index was renumbered and no existing default changed.

**A frame is not a pass.** Because the drive answers without ever having been enabled, counting
frames would certify a drive that is not in control mode. `comm_judge()` requires fresh
feedback **and** a frame that this tick did not have before **and** `status_is_enabled()`, with
a reported fault outranking all of it. Silence and wrong-status are reported as different
failures because they send an operator to different places.

**Sequential onset, cumulative maintenance.** Axes start in order, 1000 ms each, but an axis
that has passed keeps being probed for the rest of the run. Strictly sequential cannot work:
the feedback timeout is 500 ms, so on a drive that answers only what it is asked, axis 0 would
go stale while axis 2 was still being probed. Three axes at 1000 ms fit inside the unchanged
5000 ms INIT timeout, and the probe is the retry - there is no separate retry counter.

**It ends in FAULT, pass or fail**, through the existing all-axis `DISABLE` path. It never
reaches ALIGN or RUN, commands nothing, latches no origin, and terminates on `get_soft_armed()`
before anything else runs. **No Zero Setting is transmitted in any state** - the bench now
indicates the zero may persist across power cycles, so `request_zero()` keeps its
MAINTENANCE/FAULT-only gate and nothing automatic may issue it.

**The disable removes holding torque.** `Pos-Vel(0, 0)` is a position hold, not a passive
frame; a loaded axis will move under gravity when commissioning ends. The bench procedure
requires an unloaded axis.

**Verification**

- **Build**: CubeOrangePlus, 1,748,016 B flash used (+2,464 against stage B), 218,056 B free.
  SITL copter clean.
- **Unit test**: 29 gtests in `test_pnugimbal_backend` (8 new), 10 in `test_pnugimbal_cubemars`,
  12 in `test_pnusar_nav`; 140 Python tests in `Tools/pnu/sitl_can/` (1 new).
- **SITL**: twelve runs against the fake gimbal's new `posvel-only` feedback mode, covering all
  20 required cases - sequential detection, one-motor detection, cumulative freshness, missing
  pitch and yaw, wrong Master ID, wrong motor id, mid-sequence feedback loss, a faulted drive, a
  drive that answers but never reports ENABLED, arming refused and forced arming terminating the
  run, the unchanged INIT timeout, stage B `GDLY`/`GPRB`, and normal operation still reaching
  RUN. Results in `ISSUES.md`.
- **NOT Bench, NOT Flight.** SITL has no CAN acknowledgement, so the no-peer signature cannot be
  reproduced there, and the fake is a model of six observations from one unloaded motor.

---

## Firmware, 2026-12-07 - a delayed gimbal INIT and a repeated-ENABLE probe (no version bump)

**`GIMBAL-001` stage B: commissioning instrumentation. Both features are OFF by default and a
firmware at its defaults behaves exactly as `94ab75f3d0` did.**

**The reading this answers.** A GL60 II bench boot on 2026-12-07 gave
`tx_requests=9, tx_success=0, tx_timedout=9, tx_abort=0, rx_received=0`. Nine frames is exactly
what the source predicts for a boot that reaches FAULT - three `CLEAR`, three `ENABLE`, three
`DISABLE` - and **not one was acknowledged**. That is equally consistent with a drive still
booting 20 ms after the FC and with a drive that is not on the bus at all. Nothing in the
firmware could separate them.

**What was added**

| | |
|---|---|
| `CAN_Dn_PNU_GDLY` | index 32, `AP_Int32`, default **0**, ms, 0-60000, `@RebootRequired`, clamped again in `init()` |
| `CAN_Dn_PNU_GPRB` | index 33, `AP_Int8`, default **0**, `0:Disabled, 1:Repeat ENABLE`, `@RebootRequired` |
| `State::STANDBY` | **appended as 6**, not inserted - `GIMB`'s `St` logs the raw value and 0-5 are fixed by every log already recorded |

No parameter index was renumbered and no existing default changed.

**The delay is a state, not a sleep.** `init()` sets `_state = STANDBY` and returns **without
calling `enter_init()`**; that is the whole mechanism. The CAN thread, `rx_spin()`, `tx_spin()`,
the PMU backend and the SAR backend are untouched and `run_state_machine()` still runs every
tick. Nothing is queued, and `allow_transmit()` returns false in STANDBY as well, so bus
silence during the delay is a property of the state machine rather than of what happens to be
pending. **The 5000 ms INIT timeout is unchanged and has always been measured from
`_state_entered_ms`**, which `set_state()` stamps at real INIT entry. Feedback arriving during
STANDBY is still decoded, counted and reported - a drive that transmits autonomously announces
itself there.

**The probe sends nothing new.** `run_probe()` re-queues the same `queue_enable(true)` that
`enter_init()` calls, every 100 ms, in INIT only. The frame is byte-identical:
`FF FF FF FF FF FF FF FC`, DLC 8, on `(mode << 8) | motor_id`.

**It can give up, and that is the point.** The un-probed driver puts six frames on the bus and
stops, so a dead bus costs it six unacknowledged transmissions; a repeating command has no such
natural end. The probe stops, latched, on all axes enabled, the INIT timeout, FAULT or
MAINTENANCE, **arming** (`get_soft_armed()`, because INIT is reachable in flight after a
cleared fault), **bus-off** (`is_busoff()` or a change in `num_busoff_err`), and **30
transmission failures with no success at all**.

**A HAL ordering found while writing that last condition, which corrects `ISSUES.md`.**
`tx_abort` is **not** the signature of an unacknowledged frame - `tx_timedout` is, and the
bench reading proves it. `send_frame()` hands the interface a 2000 us deadline, `rx_spin()`
calls `select()` once per 10 ms tick, and `select()` runs `discardTimedOutTxMailboxes()`
(`CANFDIface.cpp:950`) **before** `pollErrorFlags()` (`:951`). The timeout discards the frame
and sets `aborted`, which the error poll then skips at `:833`; the ISR path (`:158`) does not
run either, because an unacknowledged frame produces no transmit-complete and no receive
interrupt. **`AbortOnError` is close to dead code on this driver.** The probe counts both
`tx_timedout` and `tx_abort`, plus `send_frame()` refusals - the two kinds are different
events, and **only the deferred kind is produced by an empty bus, where `send_frame()` returned
true**.

**Nothing was weakened.** `all_axes_enabled()` still requires three axes and a single motor
still cannot reach RUN. No change to fault handling, no debounce, `GIMBAL-009` untouched. No
change to feedback validation, the 500 ms feedback timeout, origin validity or the arming
interlock - `healthy()` is false in STANDBY exactly as in INIT. **No Pos-Vel command with a
zero speed limit was introduced**; that remains `GIMBAL-001` stage C, proposed only. Stage 5
homing and `GIMBAL-006` are unchanged.

**Verification**

- **Unit test.** `tests/test_pnugimbal_backend` is now **21 tests, all passing** - 14 existing
  plus 7 for stage B. The stop policy is a pure static for the same reason
  `mid_offset_acceptable()` is. `tests/test_pnugimbal_cubemars` 10/10 and
  `tests/test_pnusar_nav` 10/10 still pass, as do the **139** Python tests in
  `Tools/pnu/sitl_can/`.
- **SITL, nine runs**, gimbal only on `vcan0` in a private user namespace, Pos-Vel,
  `MNT1_TYPE = 15`. `A_percmd` (`GDLY=0, GPRB=0`) reproduces the documented GIMBAL-001
  symptom unchanged: RUN at 0.030 s, `feedback lost after 2 frames` at 0.553 s, FAULT.
  `B_silent` and `C_silent` are the measurement: identical 10.0 s STANDBY, identical **5.011 s**
  INIT, identical FAULT - and the fake received **9 universals** against **147**
  (3 clear, 141 enable, 3 disable; 47 rounds over 5.0 s, one per 106 ms). `C_per` shows
  `roll/pitch/yaw enabled (0x1)` at **0.019 s, during STANDBY**: autonomous feedback is
  received and reported while the FC is silent. `N_noPeer`, with no fake at all, ran the probe
  into an empty bus and was bounded by the INIT timeout at 15.013 s with the interface
  undisturbed.
- **Builds.** CubeOrangePlus **1,745,552 B**, 220,520 free - **760 B** more than the stage 4
  entry. SITL copter clean, no new warnings.

**Known Limitations**

- **SITL cannot produce the no-acknowledgement signature, so the `no CAN TX` stop was never
  exercised in simulation.** `AP_HAL_SITL` counts `tx_success` whenever `transport->send()`
  returns true (`CANSocketIface.cpp:145`), and a write to `vcan0` with nothing reading it
  succeeds; the SITL transport has no acknowledgement concept. That stop is proved by gtest
  `P4` against injected counters and **must be confirmed on the bench**.
- **No CubeMars motor has turned.** Nothing here says how a GL60 II responds to a repeated
  `ENABLE`, or whether a universal command elicits a feedback frame at all. The fake answers
  one because `--fb-mode per-command` tells it to.
- **100 ms is not a feedback rate.** If the drive answers one frame per command it is the
  feedback rate during INIT, and 10 Hz is far below what stabilisation or the SAR's
  attitude-freshness budget needs. Choosing that number is the rest of `GIMBAL-001`.
- **The probe fixes INIT, not RUN.** `B_percmd` did not fault where `A_percmd` did, and the
  reason is not the delay: at 30 ms the mount layer has not sent a target, so
  `commanded_valid()` is false and no motion command keeps a per-command drive talking; by
  10 s it has. A per-command drive still has no keep-alive in RUN.
- The SITL runs used firmware-default `PMAX`/`VMAX`/`TMAX`, not the bench values, so the
  scaling path is unexercised by them. Stage B touches no encoding.
- `GIMBAL-001`, `GIMBAL-006`, `GIMBAL-007`'s in-flight payload-holding decision, `GIMBAL-008`
  and `GIMBAL-009` all remain OPEN.

---

## Firmware, 2026-12-06 - the mechanical clamp follows the midpoint (no version bump)

**`GIMBAL-005a` stage 4: host-side midpoint offset and mechanical-clamp relocation.**

**It ships inert.** Stage 4 adds the representation, the transforms and the latch safety
contract; **nothing calls the latch**, so every axis runs with an invalid midpoint and the
driver behaves exactly as it did at `ff6933a9f7`. Stage 5 supplies the value.

**The coordinates**

```text
motor = offset + dir * clamp(mount, -mech, +mech)
mount = dir * (motor - offset)
```

`offset` is **the motor encoder angle at the verified mechanical midpoint** - a motor-frame
quantity, radians internally and **degrees everywhere an operator sees it**.

**The clamp moved into the mount frame and is then transformed**, so the permitted motor
interval travels with the midpoint: `[offset - mech, offset + mech]`. Clamping to `+-mech` in
the motor frame - what the driver did until now - is correct only while the encoder zero *is*
the midpoint, which is true only after homing has moved the drive's own zero there.

**The offset is a position translation and applies to nothing else.** Rate and torque are
translation invariant; only `dir` applies to them.

**Validity is a separate flag.** `0.0` is a legitimate measured midpoint and must never double
as "never measured". `invalidate_origin()` clears the midpoints alongside `_homed_this_boot`.

**Two defects found by building the tests rather than by inspection**

1. **`invalidate_origin()` would have kept a stale midpoint.** The first version gated the
   clearing on `_homed_this_boot`, which is not set until **all three** axes have homed - so a
   run that latched roll's midpoint and then aborted during yaw would have left it behind, to be
   used by the transforms with no reference to justify it. The clearing is now unconditional in
   a separate `clear_origin_state()`, while the statustext is still sent only once.
2. **A non-finite demand does not produce `NaN`, and that is better than it sounds.** AP_Math's
   `constrain_value()` deliberately maps `NaN` to the middle of the range to stop float errors
   propagating, so a `NaN` demand lands on the midpoint and an infinite one on the nearer stop -
   both finite, both inside the interval. The first version of the test asserted the opposite.

**Two safety contracts, confirmed in source rather than asserted**

- **A partially latched set cannot move anything.** While one axis holds a midpoint and
  another does not, `set_target()` is still writing `_axis[].target` - but during HOMING that
  target is never copied into `commanded`, because `advance_commanded()` runs **only in RUN**
  and the homing routines write `commanded` directly. `send_motion()` sends `commanded()`.
  The isolation is pre-existing; it is what lets stage 5 latch axis by axis.
- **A partially latched set cannot survive a failure.** `homing_abort()` calls
  `set_state(FAULT)`, whose arm calls `invalidate_origin()`, whose `clear_origin_state()`
  discards every midpoint **whatever `_homed_this_boot` says** - which is the defect above,
  fixed.

**Policy A+ for `PNU_HOME=0`**

Behaviour is unchanged - no new refusal, no arming change. A second startup warning now says
what the existing one means: **"position UNCALIBRATED, stops not protected"**. `MRLL`/`MPIT`/
`MYAW` are software limits, and **without a valid midpoint they guarantee nothing physical**.

**Verification**

- **gtest, 14 tests, against the REAL `set_target()` and `get_feedback()`** - not a copy of
  their arithmetic. The fixture derives a no-op backend and holds one `AP_PNU_CAN` for the
  binary; `AP_Param::setup_object_defaults()` in its constructor gives the getters real
  defaults. No production parameter, public setter or debug command was added to permit it.
- Offset +12 / mech 30 gives `[-18, +42]`; offset -8 / mech 20 gives `[-28, +12]`; `dir = -1`
  swaps the endpoints; a 1000 deg demand still lands on the boundary for every combination;
  the transforms round-trip to 1e-3; `|offset| + mech > PMAX` is refused; a latch outside
  HOMING is refused and **changes neither the value nor the flag**.
- **SITL, real state machine:** MIT homing **60.6 / 60.6 / 40.5**, mids -0.1; Pos-Vel RUN with
  `GIMB` tracking at **0.0135 deg** mean; dropout gives `RUN -> FAULT`; `GIMB` is **15 fields,
  motor frame, unchanged**.
- **Builds.** CubeOrangePlus **1,744,792 B**, 221,280 free - **204 B** more than `ff6933a9f7`.
  The 10 codec gtests still pass. All five `AP_PNUGimbal` and `AP_PNU_CAN` objects compile with
  `HAL_LOGGING_ENABLED=0`. astyle and `git diff --check` clean.

**Known Limitations**

- **M16-M18 are NOT verified and are not claimed.** Continuity across a real latch, a midpoint
  from real endpoints, and physical stop protection all wait for stage 5 or for hardware.
- **The A+ warning was not captured in SITL.** It fires before a GCS connects, exactly like the
  `PNU_HOME=0` line it sits beside - which is equally absent from the same capture, so this is
  the harness and not a regression. Verified by source and by the string's presence in the
  binary.
- **One harness limit, found by building it:** `GCS_SEND_TEXT` dereferences a null
  `GCS::_singleton` in a test binary, so production paths that report cannot be gtested. That is
  why `mid_offset_acceptable()` reports through a reason string rather than a statustext.
- **Stage 5 must latch before `set_state(ALIGN)`.** ALIGN re-seeds the commanded angle from
  measured feedback, and `seed_commanded_from_feedback()` works in the motor frame, so the
  change of frame cannot arrive as a step. Latching in RUN is refused by the contract.
- **No CubeMars motor has ever turned.** `GIMBAL-001`, `GIMBAL-006`, `GIMBAL-007`'s in-flight
  payload-holding decision and `GIMBAL-008` all remain OPEN.

---

## Firmware, 2026-12-06 - Pos-Vel commands carry a speed limit (no version bump)

**`GIMBAL-005a` stage 3, Pos-Vel normal RUN control.** `AP_Mount_PNUGimbal` sets
`target.velocity_rads = 0.0f` and nothing ever changed it, so **every position/velocity frame
this driver has ever built carried a speed limit of 0.0 rad/s** - a perfectly well-formed frame
commanding no motion. It had never fired because the fake has never been run in mode 1.
Reproduced in the fake's model before the fix: a zero limit moves an axis **0.000 deg in a
second**.

**Four behavioural lines.** `AP_Mount_PNUGimbal` and the whole protocol-free layer are untouched.

**Changes**

- **`CAN_Dn_PNU_PVEL`**, index **31**, `AP_Float`, deg/s, default **60**, range 1-360,
  `@RebootRequired`. No existing index, name or default is touched.
- **`send_motion()`'s `POS_VEL` branch** takes the limit from `PVEL` instead of from the target,
  because nothing upstream produces a rate for this mode. **MIT and velocity wire formats are
  byte-identical to before.**
- **`protocol_init()` refuses Pos-Vel without a positive `PVEL`** rather than transmitting a
  frame that looks correct and commands nothing, and **warns** - does not refuse - when `PVEL` is
  below `PNU_SLEW`, because making the motor the binding limit is a legitimate deliberate choice.
- **`KPMAX`/`KDMAX` validation became MIT-conditional.** They encode the two MIT gain fields
  (sec 4.2) and appear in no other command and no feedback frame. **`PMAX`, `VMAX` and `TMAX`
  stay required in every mode** - `decode_feedback()` scales position, velocity and torque
  through them, and sec 7 has one feedback format, not three.
- **The `PNU_HOME=1` outside MIT message** now reads "homing needs MIT mode (PNU_MODE=0)". The
  **refusal itself is unchanged**: Pos-Vel homing is stage 5, and until it exists the backend is
  deliberately never constructed.

**Verification - C++ SITL against the real state machine on a `vcan0`**

| Test | Evidence |
|---|---|
| S3-1 boot | `ALIGN -> RUN`, 2064 frames per axis on `0x101`-`0x103`, **0 wrong-mode frames** |
| S3-2/3 payload | decoded off the wire: `00000000 920a863f` = position 0.000 rad, **v_limit 1.047198 rad/s = 60.000 deg/s**. All three axes |
| `PVEL` is read, not defaulted | `PVEL` 20 gives `c2b8b23e` = **0.349066 rad/s = 20.000 deg/s** |
| S3-4 tracking | `GIMB.Pos` follows `GIMB.Cmd`, mean error **0.0104 deg**, max 0.0216, `St`=3 and `Stat`=0x1 throughout |
| `PVEL` = 0 | **refused**: "PNU_PVEL must be > 0 in PNU_MODE=1", gimbal not constructed |
| `KPMAX` = 0, Pos-Vel | **accepted** - "PMU+Gimbal ready" |
| `KPMAX` = 0, MIT | **refused**: "PNU_KPMAX/KDMAX must be > 0 in MIT mode" |
| S3-10 MIT regression | homing **60.6 / 60.6 / 40.5**, mids -0.1, frames on `0x001`-`0x003` |
| S3-11 velocity regression | **DLC 4** on `0x201`-`0x203`, payload `00000000` |
| Mode mismatch | FC MIT against a Pos-Vel fake: **3867 wrong-mode frames**, "is MIT but these motors are configured position/velocity". The FC cannot see it |
| S3-12 `HOME=1` + Pos-Vel | **"homing needs MIT mode (PNU_MODE=0), reboot"**, "PMU ready" without the gimbal, the fake received **nothing**, and **an actual arm attempt was REFUSED** - `COMMAND_ACK result=4`, "Arm: Mount: not healthy", final armed state False |
| S3-13 logging disabled | all 5 `AP_PNUGimbal` and `AP_PNU_CAN` objects compile, 0 errors |

**Python unit tests:** 139 pass, two new - the fake enforces the speed limit (5 deg/s gives
5.00 deg in a second, 15 gives 15.00) and a zero limit commands no motion at all.

**Builds.** CubeOrangePlus **1,744,588 B**, 221,488 free - **292 B** more than `89abf63d32`.
Parameter metadata parses: `CAN_D1_PNU_PVEL`, units deg/s, range 1-360, RebootRequired True, for
all three CAN driver instances. astyle and `git diff --check` clean.

**Known Limitations**

- **SITL SUCCESS HERE DOES NOT AUTHORISE HARDWARE OPERATION OR FLIGHT.** Stage 3 makes the mount
  commandable in Pos-Vel in simulation. First real-motor testing needs an independently verified
  mechanical zero, conservative speeds, the payload restrained, and the `GIMBAL-006`
  commissioning answers.
- **`PNU_HOME = 0` does not establish a verified mechanical origin.** The angle limits are
  relative to wherever the drive's encoder sat at power-up and the mechanical clamp protects
  nothing - the warning the firmware prints at boot is literally true.
- **The fake's position-loop response is an invented gain.** Its speed-limit **saturation** is
  real and now tested; the tracking shape below saturation is not evidence about a CubeMars drive.
- **The `PVEL` < `SLEW` warning fires during `protocol_init()`**, before a GCS connects, so it is
  not observable in the SITL harness. Verified by source inspection and by the decoded payload.
- **A mode mismatch is undefined on real hardware and invisible to the FC.** The fake refuses the
  frames and says so; a real motor may not.
- **No CubeMars motor has ever turned.** `GIMBAL-001`, `GIMBAL-006`, `GIMBAL-007`'s in-flight
  payload-holding decision and `GIMBAL-008` all remain OPEN.

---

## Firmware, 2026-12-06 - GIMB, the gimbal's first dataflash record (no version bump)

**`GIMBAL-005a` stage 1.** `AP_PNUGimbal_Feedback` has been decoded and timestamped on every
accepted CAN frame since 5.1.13 and **nothing consumed it**. The only dataflash record touching
the gimbal was `MNT`, and both halves of `MNT` come from the same command chain - no `MNT` row can
show whether a motor went anywhere near the angle the FC asked for. Torque in particular had no
home at all, and `GIMBAL-002`'s torque-corroborated endpoint test cannot be tuned without it.

**Logging only.** No control algorithm, state machine, homing logic, enable/disable behaviour,
CAN wire format, parameter or other subsystem is touched.

**The record**

`GIMB`, **one row per axis per sample**, 15 fields, **42 bytes per row**, written from the CAN
driver thread - the same thread `AP_PMUCAN` has logged `PMUC` and `PMUE` from since 5.1.15.

```
TimeUS,I,Pos,Cmd,Vel,Trq,Stat,Age,TxA,FCnt,New,Val,St,HPh,HAx
```

Measured position, velocity and torque; the last position actually transmitted; the **raw** status
nibble; feedback and command ages; the per-axis frame count; whether the row carries a new sample;
lifecycle state, homing phase and homing axis. Field-by-field in `README.md` section 10.5.1.

**Three axes get three rows, not one wide row**: they arrive in separate CAN frames at independent
times, and a shared timestamp would misrepresent exactly the timing this record exists to show.

**Periodic, not per frame.** Logging inside `handle_frame()` would give exact arrival times but
would put a logger call inside the RX drain's 24-frame / 1500 us budget - work that could push a
frame past the budget and change what the driver does. Worse, a non-critical `Write()` is dropped
when the buffer is full, so a missing row would be indistinguishable from a missing frame and any
rate derived from the log would be wrong with no way to tell. Periodic rows cannot lie that way:
`FCnt` carries the true count whatever the logger did with the rows.

**Decisions recorded 2026-12-06**

| Decision | What it means |
|---|---|
| **Motor frame for `Pos`, `Cmd`, `Vel`, `Trq`** | No `DRLL`/`DPIT`/`DYAW` direction and no midpoint offset applied - this is what the state machine and the homing detector actually decide on |
| **Fixed divisor of 2, no new parameter** | Nominally 50 Hz; **measured 46.1 Hz** per axis because the driver thread achieves about 90 Hz rather than its nominal 100 - the `PNUCAN-001` gap in a new place. Accepted deliberately |
| **`Cmd` is the last position TRANSMITTED**, not the latest prepared | `send_frame()`'s result was being discarded; it is now checked, and `note_position_sent()` runs only on success. A failed send leaves `Cmd` and its timestamp untouched |
| "Transmitted" means **the CAN interface accepted the frame** | Not an acknowledgement, not arbitration success, not confirmation a motor received anything. The GLII protocol has no acknowledgement at all |
| **`Cmd` is the pre-encoding float** | The motor receives the quantised field - 16 bits over +-`PNU_PMAX` in MIT. `Cmd` is what the host meant |
| **`Cmd` and `Pos` are asynchronous** | `Cmd` is as old as `TxA`, `Pos` as old as `Age`. In MAINTENANCE, FAULT or RUN before the first target, `Cmd` holds still while `TxA` grows - a dropout run reached **8824 ms** |
| **Velocity mode logs `Cmd` as `NaN`** | Sec 6 carries no position field, so there is nothing honest to record |
| **`New` is not a write-success indicator** | It says this row carries feedback the previous **emitted** row did not. A dropped `Write()` still advances the counter, so when rows are missing `FCnt` deltas are authoritative |
| **`HPh` and `HAx` mean nothing outside HOMING** | Only `homing_set_phase()` writes them, so on `St != 1` rows they hold whatever the last run left. `St` is always meaningful |

**Verification**

- **SITL**, against the real C++ state machine on a `vcan0`, using the stage 2 fake gimbal.

| Check | Result |
|---|---|
| Torque injection | `torque roll 0.85` on a frozen axis logged as **0.8474 N.m** - inside one 12-bit quantisation step of 0.0049 over +-`TMAX` |
| Raw status | `fault pitch 3` logged as `Stat=0x3`, with `St` 3 -> 5 in the same row |
| Dropout | `Val` 1 -> 0, `Age` saturates to 65535, `FCnt` freezes at 2798, `New` 0; on recovery `FCnt` 2799, `New` 1, `Age` 0 |
| Homing | the whole Appendix 1 sequence readable from `GIMB` alone - `HPh` 0 through 10 at `HAx` 0, endpoints **+30.20 / -30.37**, then axes 1 and 2, idle axes holding station |
| Endpoint torque | **103 samples** on the stop, peak **0.0659 N.m** against the analytic `HKD x HVEL` = 0.0873, **2.44 s above 0.05 N.m** - the measurement `HTTH`/`HTMS` tooling needs, extractable from a log for the first time |
| New flag | **93 percent** of rows carry a fresh sample, 7 percent repeat |

- **Bandwidth, measured: 46.1 Hz per axis, 5.82 kB/s, about 10.5 MB per 30 minutes.**
- **Scheduler and CAN timing, measured against the pre-`GIMB` runs of the same scenarios:**
  main loop **399.8 Hz** against 399.9; `PM.MaxT` **3332 us**, identical, and identical to
  V5.1.27; long loops per `PM` row 4.8 against 4.9; gimbal command rate **74.57 Hz** against
  71.31 once normalised by run length. **No measurable degradation.**
- **Build.** CubeOrangePlus links at **1,744,296 B**, 221,776 free - **572 B** more than
  `b25ad80c2a`. `run_astyle.py --dry-run` and `git diff --check` clean.
- **`HAL_LOGGING_ENABLED=0`:** all three `AP_PNUGimbal` objects compile. The full
  `--disable-Logging` link fails in `GCS_MAVLink/GCS_Common.cpp` on `AP_AVOIDANCE_ENABLED`,
  **pre-existing and unrelated** - a file not in this diff referencing a macro not in this diff.

**Known Limitations**

- **`TimeUS` is log-write time, not CAN reception time.** `Age` runs from the processing stamp
  `handle_frame()` sets. `AP_PNU_CAN::rx_spin()` already receives a hardware `rx_time_us` and
  discards it; plumbing it through would change `handle_frame()`'s signature for the PMU and the
  SAR too, so it was deferred. The error is bounded by one RX drain.
- **No inter-frame jitter.** `FCnt` deltas give the achieved rate over any window - which is what
  `GIMBAL-001` needs measured - but the distribution inside that window is a `candump` question.
- **`Trq` is only as true as `CAN_Dn_PNU_TMAX` is.** A mismatch against the drive mis-scales it in
  exactly the silent way `GIMBAL-005` records. `PNU_HTMS` still cannot be chosen until
  `GIMBAL-001` measures the real feedback rate, nor `PNU_HTTH` until `GIMBAL-006` commissions
  `PNU_TL*`.
- **`note_position_sent()` is not guarded** by `HAL_LOGGING_ENABLED`, so with logging off it
  writes about 28 bytes of state nobody reads. Deliberate: guarding it would put preprocessor
  noise inside `send_motion()`.
- **Everything above measures the fake.** No CubeMars motor has ever turned, `vcan` performs no
  arbitration, and the feedback trigger is still the fake's assumption. `GIMBAL-007`'s in-flight
  payload-holding decision and `GIMBAL-008` remain OPEN.

---

## Firmware, 2026-12-06 - stage 0 verified in SITL, and the origin follows the disable (no version bump)

**Two things, and the first produced the second.** The `GIMBAL-005a` stage 0 safety fixes were
committed on 2026-12-06 with **Build** evidence only, and their validation was deliberately
deferred to stage 2's scripted fake gimbal. That matrix ran, on the **real C++ state machine**
against a SITL build of this tree and a real `vcan0`. Eight of eight runnable scenarios pass -
and preparing them found a residual gap in stage 0 itself, which this entry also fixes.

`run_all3.sh --no-root` builds the bus in a user namespace, so none of this needed root. No
Python unit test is counted as evidence anywhere below.

**The fix**

`set_state()`'s `MAINTENANCE`/`FAULT` arm now calls `invalidate_origin("motors disabled")`
immediately before `queue_enable(false)`. One statement, one place.

**Disabling the motors loses the drive's zero reference**, so the origin goes with it - but until
now `invalidate_origin()` was reachable only from `check_feedback_timeout()`. A status fault with
feedback still flowing - an overcurrent in the air, a motor reporting `0x0` - therefore disabled
all three axes while `_homed_this_boot` stayed set. `set_state()` is the **only** place this
driver disables, so one line covers all four routes into FAULT without touching any of them.

**Measured, before and after, same scenario and same harness:**

```
  RUN -> FAULT (fault reported)
- (nothing)
+ origin lost (motors disabled), homing required
  pitch disabled (0x0)
```

**Stage 0 verification matrix, run 2026-12-06**

| # | Scenario | Result |
|---|---|---|
| S0-1 | homed, RUN, feedback silenced | **PASS** - `origin lost (feedback lost)` at **57.500 s**, exactly `AP_PNUGIMBAL_FB_TIMEOUT_MS` after the silence, 2816 frames in |
| S0-2 | feedback restored | **PASS** - mount **stays** FAULT, no automatic re-home |
| S0-3 | armed and unhomed | **not attempted** - blocked on `GIMBAL-008` |
| S0-4 | - | **withdrawn**, no valid instance |
| S0-5 | status `0x0` in RUN | **PASS** - `roll axis not enabled`, `RUN -> FAULT`. Previously flown through |
| S0-6 | undefined status `0x3` in RUN | **PASS** - `pitch unknown (0x3)` then the fault |
| S0-7 | listed fault `0xA` in RUN | **PASS** - wording unchanged for listed codes |
| S0-8 | homing at 5 Hz feedback | **PASS** - 60.6 / 60.6 / 40.5 deg, mids -0.1, **identical** to the 50 Hz run and to 2026-10-30. 42.8 s against 39.9 s, consistent with stalls landing on frame boundaries |
| S0-9 | `HSTL` 100 ms with 3 Hz feedback | **PASS** - the dwell is **shorter than the frame period**, the hardest case for the sample gating, and the figures are still 60.6 / 60.6 / 40.5, mids -0.1 |
| S0-10 | `PNU_HOME=0`, the shipped default | **PASS on behaviour** - ALIGN -> RUN, no HOMING phase, no sweep commands at the fake |
| S0-11 | homed, RUN, status fault with feedback alive | **PASS after this fix**, and the identical run **FAILED before it** with zero occurrences of `origin lost` |

**Verification**

- **SITL**, against the real C++ state machine, four runs for the fix alone. S0-11 fails before
  the change and passes after; S0-1 still prints `origin lost` **exactly once**, carrying
  `(feedback lost)`, so the idempotence guard holds when both triggers fire in one tick; S0-5
  with `PNU_HOME=0` prints it **zero** times, so an un-homed mount makes no false claim.
- **Build.** CubeOrangePlus links at **1,743,724 B**, 28 B more than the stage 0 commits.
  `run_astyle.py --dry-run` clean, `git diff --check` clean.
- Homing itself is unchanged across every run: 60.6 / 60.6 / 40.5 deg with midpoints at -0.1,
  the same numbers the fake produced on 2026-10-30, at three different feedback rates.

**Known Limitations**

- **Two pieces of evidence are weaker than the rest, and are labelled as such.** S0-10's boot
  warning **text** was not captured - the gimbal's first statustexts fire before SITL hands
  STATUSTEXT to a connecting GCS and the dataflash logger opens about six seconds in; slowing
  feedback to 4 Hz to delay the transitions did not help. The behaviour is verified; the string
  is present in the binary and its branch was not touched. S0-9's **counterfactual was not
  executed** - no pre-fix binary was built to watch it fail, so the claim that the old detector
  would have declared a false endpoint there is analysis, not measurement.
- **SITL is not hardware.** `vcan` performs no arbitration, the feedback trigger is the fake's
  assumption (`GIMBAL-001`), and **no CubeMars motor has ever turned**. A green matrix says the
  firmware is self-consistent, not that the mount behaves this way.
- **S0-3 is still blocked** on `GIMBAL-008`, so the armed-and-unhomed refusal remains verified by
  reading only. The ordering constraint between the two issues is now discharged in the other
  direction: with this gap closed, `GIMBAL-008` is safe to take on its own merits.
- **`GIMBAL-007`'s in-flight payload-holding decision is untouched and still open.** FAULT
  disables the motors and leaves a heavy payload unsupported; no degraded hold is introduced here.

---

## Tools, 2026-12-06 - scripted feedback for the fake gimbal (no version bump)

**`GIMBAL-005a` stage 2. No firmware change** - nothing under `libraries/` or `ArduCopter/`
is touched, so the aircraft is byte-identical to the stage 0 commits. This is the tooling
that stage 0's validation was deferred to, plus one simulator bug that would have made that
validation worthless.

**Changes**

- **The fake gimbal no longer reports `TMAX` as its torque.** `gimbal_model.py` returned
  `limits.t_max` for every non-MIT command, reasoning that the cascaded loops' torque is
  not host-visible and `t_max` was the honest bound. It is not a bound - it is the
  **encoding range**, the one number `GIMBAL-006` says a torque threshold must never be
  derived from. Under `GIMBAL-002`'s mandatory torque corroboration an axis would have
  reported 10 N.m from the first tick, so an 80 percent condition was satisfied before it
  touched anything and a Pos-Vel homing rehearsal would have gone green while testing
  nothing. It had never fired because the fake has never been run in a non-MIT mode.
  A non-MIT axis now reports near zero running free and `DEFAULT_STALL_TORQUE_NM` once held
  against something, settable with `--stall-torque` or the `stall-torque` console command.
  The default **0.1 N.m** sits near the MIT path's 0.087 N.m at the shipped homing
  defaults, so changing `CAN_Dn_PNU_MODE` does not silently change how hard the fake leans
  on its stops.
- **Scripted feedback.** `freeze [AXIS]` stops the kinematics and hands position, velocity
  and torque to the console; `thaw` gives them back. New `vel AXIS DEG_S` and
  `torque AXIS NM`, plus `--freeze` at startup. A frozen axis still decodes commands, still
  counts them and still sends feedback - it reports exactly what the test said. No extra
  plumbing was needed to script it: `run_all3.sh say gimbal torque roll 0.85` already
  reaches the console through the FIFO.
- **`run_all3.sh --gimbal-mode mit|posvel|vel`** sets `CAN_D1_PNU_MODE` **and** the fake's
  `--mode` from one variable. They had agreed by luck before - the parameter was hardcoded
  `0` and the fake defaulted to `mit` - and the fake drops every frame whose mode bits do
  not match, so a mismatch looks exactly like a dead motor. An unknown name now aborts the
  run instead of configuring one side of the bus and not the other.

**Correction to the entry below, 2026-12-06**

The stage 0 entry and commit `47de7290b2` both say the armed-and-unhomed path was
"reachable today with `PNU_HOME = 1`". **That was wrong.** Reaching it needs the mount to
re-enter INIT while armed and unhomed, and the only route into INIT after boot is
`request_clear_errors()` - which has **no caller anywhere in the tree**. The branch was
unreachable in the shipped firmware; the fix is **defensive rather than corrective**. The
hazard returns the moment a fault-clear trigger is added, so nothing about the fix changes -
only the claim about reachability. Recorded as **`GIMBAL-008`**, which also covers the two
further consequences: FAULT is terminal until a power cycle, and `PNU_HOME = 0`'s documented
remedy of setting the zero by hand has nothing to set it with.

**What the fake can and cannot do, audited 2026-12-06**

| Capability | State |
|---|---|
| Arbitrary status-code injection, per axis | **yes** - `fault AXIS CODE`, any nibble |
| Controlled feedback rate | **yes** - `fb periodic N`, `per-command`, `off`; **global, not per axis** |
| Feedback dropout and recovery | **yes but global** - `silent` / `resume` / `fb off`. There is **no per-axis dropout** |
| Scripted position, velocity and torque | **yes, new** - `freeze` plus `pos` / `vel` / `torque` |
| Simulated motor reboot | **partial** - the gap and the status are reachable, the encoder re-zero is not: `set_zero()` has no console command |
| Single-shot feedback, one frame on demand | **no** |

**Verification**

- **Unit test.** 137 tests pass across `Tools/pnu/sitl_can/`, six of them new, including the
  explicit regression test for the `TMAX` false green. `flake8` clean on the directory,
  `bash -n run_all3.sh` clean.
- **The stage 0 integration matrix has NOT been run.** It is written down, it needs a
  `vcan0` SITL session, and two of its eight cases are blocked on `GIMBAL-008`.
- `homing_stalled()`'s sample gating was verified **by source reading, not by execution**: a
  tick with no new frame returns false and mutates no state, and `frame_cnt` is incremented
  on every accepted frame regardless of payload, so a new frame carrying an unchanged
  encoder position is correctly counted as a new sample.

**Known Limitations**

- **Nothing here is evidence about a CubeMars drive.** The stall torque is a simulator
  abstraction - there is no position loop, no velocity PI and no integrator anywhere in
  `gimbal_model.py` - and the step to it has **no time constant**, deliberately, because the
  real drive's wind-up takes a time nobody has measured. `PNU_HTMS` cannot be tuned here.
- **One matrix case was withdrawn during review, and it found a residual gap.** S0-4 was
  to be the benign counterpart of the armed-and-unhomed case: a fault recovered while armed
  with the origin still valid. No such case exists - every entry into FAULT queues a motor
  disable, and a disable invalidates the origin. That exposed what `GIMBAL-007` now records
  as a residual gap: `invalidate_origin()` fires only on feedback loss, so a status fault
  with feedback still flowing leaves `_homed_this_boot` set although the disable destroyed
  the origin. Nothing consumes that stale flag today **only** because `GIMBAL-008` makes
  INIT unreachable. The two mask each other and the `GIMBAL-007` gap must be closed first,
  or in the same change. **Not fixed here** - stage 2 adds no firmware.
- **A frozen axis ignores its own enable and status.** `step()` returns before the
  enabled/status checks, so `fault AXIS CODE` on a frozen axis will not zero its reported
  velocity the way it does on a live one. That is correct for scripted mode - the console
  owns the state - but it is a trap worth knowing.
- **No per-axis dropout and no single-shot feedback**, so some stage 0 and stage 5 cases can
  only be approximated. Listed above rather than implemented, pending direction.
- Stage 0 and stage 2 are **implemented, not verified**. No CubeMars motor has ever turned,
  and the real C++ state machine has still never run against any of this.

---

## Firmware, 2026-12-06 - the mount refuses to run without a valid origin (no version bump)

**`GIMBAL-005a` stage 0.** Three commits, one logical change each, every one building on its own.
They are safety fixes to the firmware as it stood and **none of them depends on the Pos-Vel
migration** - they were separated out for exactly that reason. No parameter is added, no default
changes, no MAVLink message or log format is touched, and **the `CAN_Dn_PNU_HOME = 0` path is
byte-for-byte unchanged**, so an aircraft configured as this one is behaves exactly as it did.

**Changes**

- **`47de7290b2` origin validity.** `run_state_machine()` sent an unhomed mount to ALIGN, and from
  there to RUN, whenever the vehicle was armed - `healthy()` then returned true with the angle
  limits relative to wherever the drive's encoder happened to sit and the mechanical clamp
  protecting nothing. `ARMING_SKIPCHK` bit 16 plus a fault cleared in flight was enough to reach
  it. Homing must not start in the air either, so there is nothing safe to do and it now faults.
  The condition chain is **reordered rather than guarded**, because the old ordering also
  mislabelled the benign case: a mount that had homed and was then armed was told "homing skipped,
  vehicle is armed". New `invalidate_origin()` treats every feedback loss as a lost origin.
- **`819da6a1d6` RUN faults on anything that is not enabled**, not only the seven codes section 7
  of the protocol note lists. Status `0x0` disabled and the undefined `0x2`-`0x7` and `0xF` fell
  through `status_is_fault()` and the mount kept flying. HOMING already behaved this way per
  Appendix 1 item 6, so this makes RUN consistent with it rather than inventing a rule.
- **`c99f88122b` the homing stall detector judges once per feedback frame.** `homing_stalled()` ran
  on the driver tick, which is faster than the motors report - and how much faster nobody knows,
  because the manual never says what triggers a feedback frame at all. Re-reading a sample already
  judged looks exactly like "the angle has not changed", so the detector counted ticks as evidence
  and was biased toward declaring a stall that had not happened. During a sweep a false stall is a
  false **endpoint**, and a false endpoint lands in Theta_CW or Theta_CCW and from there in the
  zero the whole mount is measured against. SETTLE uses the same detector before zeroing.

**Behaviour an operator would notice**

| Situation | Before | Now |
|---|---|---|
| `PNU_HOME=1`, armed, not homed | ALIGN then RUN, `healthy()` true | **FAULT**, "armed and not homed - mount refused" |
| `PNU_HOME=1`, homed, armed | ALIGN, message said homing was skipped | ALIGN, "already homed this boot" |
| Feedback gap longer than 500 ms after homing | FAULT; the origin was assumed still good | FAULT **and** the origin is discarded - "origin lost (feedback lost), homing required" |
| A motor reports `0x0` or an undefined status in RUN | reported once, then flown through | **FAULT** |
| `PNU_HOME=0` (the shipped default) | ALIGN with the relative-limits warning | **unchanged** |

**Decision recorded 2026-11-24, implemented here**

PNU confirmed that the motor's zero reference must be established again after startup, so a motor
reboot invalidates the origin exactly as an FC reboot does. The FC **cannot tell a reboot from a
dropped connector**: section 1 says motors are enabled at power-up, so a rebooted drive reports
`0x1` like any other, and a recovered angle near the previous one proves nothing - a discontinuity
is evidence of loss, its absence is not evidence of validity. Every feedback loss therefore
invalidates. **The cost is accepted deliberately: a gap longer than the timeout ends gimbal
stabilisation for the rest of that flight**, because homing must never restart in the air. A bogus
origin under a heavy payload is the worse of the two.

**Verification**

- **Build.** CubeOrangePlus links at **1,743,696 B** flash used, 222,376 B free - 168 B more than
  V5.1.31 across the three commits. Each commit was built on its own before the next was applied:
  1,743,648 then 1,743,676 then 1,743,696 B.
- `run_astyle.py --dry-run` clean, `git diff --check` clean across the range, `flake8` clean.
- The 23 fake-gimbal tests still pass. They exercise the fake rather than this code, so that is a
  regression check and nothing more.
- **The state machine has NOT been run.** The gtest in `libraries/AP_PNUGimbal/tests/` covers only
  the pure codec, which none of this touches, so it proves nothing here either.

**Why validation is deferred, and to what**

Decided 2026-12-06: **stage 0 is replayed under `GIMBAL-005a` stage 2**, not before. The fake
gimbal as it stands cannot exercise any of this honestly - it reports full `TMAX` torque for every
non-MIT command and offers no way to script a feedback dropout, a status change or a reboot. Stage
2 adds scripted feedback, and that is what makes a SITL run mean anything. Running one now would
produce a green result that tested the fake's assumptions rather than the firmware's behaviour,
which is the failure this project has been careful to avoid.

**Known Limitations**

- **Build evidence only.** Nothing here has been executed, in SITL or on hardware. The four
  behaviour changes in the table above are reasoned from the source, not observed.
- **One change could bite on first hardware contact.** No CubeMars motor has ever reported
  anything. If a real drive emits an undefined status code routinely, RUN now faults where it
  previously carried on - the intended direction, but it will surface as a fault rather than as
  silence, and the first bench session should expect that.
- **A transient CAN glitch on the ground now forces a re-home**, which drives the payload into its
  stops again. That follows from the policy and is accepted; it is also why `PNU_HOME` stays 0.
- **What holds the payload after an in-flight origin loss is still undecided** - `GIMBAL-007`.
  FAULT disables the motors and leaves a heavy payload unsupported; the alternative is a degraded
  origin-free hold with `healthy()` false. This implements the FAULT behaviour PNU's instruction
  pointed at, and the decision stays open.
- The gimbal is not constructed on this aircraft at all: `CAN_D1_PNU_OPTS` is 1. `GIMBAL-001`,
  `GIMBAL-002`, `GIMBAL-005`, `GIMBAL-006` and `GIMBAL-007` all stay open.

---

## Documents, 2026-12-06 - the gimbal moves to Pos-Vel, and homing is redesigned (no version bump)

**No firmware change.** No code, parameter, default, MAVLink message or log format is touched;
the aircraft behaves exactly as it did, and `CAN_Dn_PNU_MODE` still defaults to 0 (MIT). This
entry records a control-mode decision, the homing redesign it forces, and a **live defect found
while analysing it and deliberately left unfixed here** so that the fix is its own reviewable
commit.

**Changes**

- `ISSUES.md`: **`GIMBAL-002` rewritten rather than amended.** MIT was mandatory because the host
  bounded the push into a hard stop directly - `tau_stall = HKD x HVEL` - and Pos-Vel removes
  that bound, so the approach primitive, the endpoint criteria, the contact limit and the travel
  check all change. Amending would have left the old reasoning standing next to the new design.
- `ISSUES.md`: four new entries - **`GIMBAL-005`** the mode change itself, **`GIMBAL-005a`** the
  Stage 0-6 implementation plan, **`GIMBAL-006`** the drive output torque limit as an unverifiable
  safety bound, **`GIMBAL-007`** origin loss on any reboot plus the live defect.
- `ISSUES.md`: the zero-persistence entry is promoted from **ASSUMPTION to CONFIRMED**; the PMAX
  risk gains the Pos-Vel asymmetry; a sixth pinned manual error records that the status field is
  an encoded value rather than independent bits, so two fault conditions can never be seen at once.
- `README.md` section 5: the Pos-Vel migration becomes **NEXT** with its stage table, step 3f is
  retitled **BLOCKED** because that is what it is, its homing blocker is restated as having grown
  rather than shrunk, and four items are added to the list awaiting PNU.

**Decisions recorded 2026-11-24**

| Decision | What it means |
|---|---|
| **The motors run in Pos-Vel mode (`PNU_MODE` 1), not MIT** | Decided after bench testing **from the vendor PC utility**, which found MIT needs the torque offset and velocity retuned continuously against varying gains or the axis flutters. Our MIT encoder and our `PNU_HKD`/`HKP` defaults were never in that loop, so this is evidence about MIT with the utility's gain set, not proof MIT is unusable from here. PNU accepted that and chose Pos-Vel anyway |
| **There is no hybrid** | The mode is written by the PC utility and the motor is power-cycled; the manual documents no runtime switch. Homing cannot run in MIT and flight in Pos-Vel within one power cycle, which is what forces the redesign |
| The approach becomes a **feedback-gated position ramp** | The commanded angle advances at `HVEL` but never leads the measured angle by more than a new `HLEAD`. It bounds commanded lead and arrival energy, **and it is not a torque bound** |
| **An earlier draft's torque claim is withdrawn** | That draft said stop torque equals following error times position `Kp`. In a cascaded loop the position controller emits a velocity reference and the velocity PI emits a current reference, so a persistent error at a stop winds the integral up to an internal limit. Recorded as withdrawn and dated inside `GIMBAL-002` so it cannot be resurrected |
| An endpoint candidate requires **sustained torque corroboration**, not angle alone | Seven AND-ed conditions, evaluated only on a **new feedback sample**. Torque must reach `HTTH` percent of that axis' verified output limit across a trailing window ending on the current sample, which is what rejects an isolated spike |
| **Drive faults always take precedence** | Overload `0xE` and Overcurrent `0xA` abort; neither is ever evidence of successful contact. The status field is an encoded value, so `enabled` cannot co-occur with a fault in one frame and the precedence is structural |
| Contact exposure is bounded **from first suspicion**, not from confirmation | One clock, started when the ramp is leash-limited and motion stalls, not cleared by torque dropouts or angle fluctuation inside the stop region. `HCMAX` bounds both the success and the failure path |
| The midpoint uses a **host-side offset**, with no motor zero-set | Zero persistence and acknowledgement are both unspecified, and the encoder frame stays continuous - so the old-coordinate-command hazard disappears rather than being managed |
| **Origin loss on any reboot is confirmed hardware behaviour** | Motor reboot or FC reboot both invalidate. Any post-homing feedback invalidation invalidates the origin, and homing **never** restarts automatically |
| The travel check **stops using `PNU_MARG`** | It currently bounds the low side by the operating range, contradicting `PNU_HTOL`'s own documented meaning. Nominal travel stays 60 / 60 / 40 deg, which `2 x MRLL/MPIT/MYAW` already gives |

**Verification**

- Document only. No build, no test, and nothing here was executed.
- Every code claim was read out of the tree before being written down, not recalled: the
  always-zero speed limit at `AP_Mount_PNUGimbal.cpp:56` against `fabsf(target.velocity_rads)` in
  `send_motion()`; the armed path in `run_state_machine()`; `status_is_fault()` already covering
  Overload `0xE`; `status = data[0] >> 4` as a nibble rather than a bitfield; `frame_cnt` existing
  in `AP_PNUGimbal_Feedback`; the `VALIDATE` bound built from `_operating_margin_rad`; and
  `homing_hold_idle_axes()` already latching a fixed angle rather than tracking the measurement.
- The nine proposed parameter names were length-checked: all fit 16 characters, with
  `CAN_Dn_PNU_HLEAD` and `CAN_Dn_PNU_HCMAX` landing exactly on 16 like the existing
  `CAN_Dn_PNU_HRTOL`.
- `ISSUES.md` and `README.md` are ASCII-only, no tabs, no CRLF, `git diff --check` clean, every
  new table column-consistent and the heading order intact.

**Known Limitations**

- **A live defect is recorded and not fixed.** `run_state_machine()` sends an unhomed mount to
  ALIGN and then RUN when the vehicle is armed, where `healthy()` returns true and the mechanical
  clamp is referenced to an origin that does not exist. It is reachable today with `PNU_HOME=1`.
  It is stage 0 of the plan and is deliberately a separate commit from this record.
- **The whole Pos-Vel safety case rests on a number the FC cannot read.** There is no CAN readback
  of any drive setting, so `PNU_TL*` are operator-entered mirrors. A value entered **lower** than
  the true drive setting confirms endpoints early, at a torque above what the operator believes,
  and **no FC-side check catches it** - `GIMBAL-006`.
- **Whether the bound exists at all is unanswered.** If the utility's Overcurrent setting is a
  fault-trip threshold rather than a continuous limiter, there is no sustained torque limit and
  stop-based homing should not be written. The question is with CubeMars, not with us.
- `HTMS` cannot be chosen until the feedback rate is measured - `GIMBAL-001`. At 10 Hz a 200 ms
  window is two samples, which cannot reject a spike.
- **Torque feedback is decoded on every frame and logged nowhere** (section 10.7), so `HTTH` and
  `HTMS` cannot be tuned from any log that exists today. That is why the gimbal record is stage 1.
- Integrator release after saturation, torque release after a fault or a disable, and what the
  drive does once the FC goes silent with an axis pressed on a stop are all unmeasured.
- **Nothing here has met hardware.** No CubeMars motor has ever turned, the Pos-Vel command path
  has never been exercised even in SITL, and the fake gimbal currently reports full `TMAX` torque
  for every non-MIT command - which would make the new 80 percent condition trivially true and a
  green SITL run worthless until stage 2 fixes it.

---

## Documents, 2026-11-23 - PAN, TILT and BANK for the right-facing payload (no version bump)

**No firmware change.** No code, parameter, default, MAVLink message or log format is
touched; the aircraft behaves exactly as it did. This entry records a naming and sign
convention and the decisions taken while writing it. `SAR_ICD_PNU.md` was read for interface
context and **not edited** - it is jointly owned under section 1.1 and cannot be revised
unilaterally.

**Changes**

- `README.md` section 8 gains **`### Payload axis and control convention`**, placed directly
  under the Mount and PNUGimbal parameter tables. It names PAN, TILT and BANK as the payload's
  functional control axes for a payload facing aircraft right (`+Y`) in azimuth, maps them onto
  the existing gimbal axes, fixes the zero targets, describes `MNT1_NEUTRAL_X/Y/Z` in the new
  vocabulary, and bounds what the mapping does and does not assert.
- `README.md` section 8: the `MNT1_NEUTRAL_X/Y/Z` row now names TILT, BANK and PAN in order and
  points at that subsection, so the quick row and the convention cannot drift apart.
- `PNUGimbal_CAN_Protocol_Type_CubeMars.md` **Appendix 1 items 3 and 7**: `Tilt (Pitch)` is
  gone. The items now read **TILT (Roll)**, **BANK (Pitch)** and **PAN (Yaw)**, "gimbal frame"
  is tightened to "gimbal joint coordinate system", and the cable and structural clearance
  restrictions are stated as preserved. A closing paragraph records the zero reference.

**Decisions recorded 2026-11-23**

| Decision | What it means |
|---|---|
| **PAN maps to `Yaw`, same sense; TILT maps to `Roll`, opposite sense; BANK maps to `Pitch`, same sense** | Axis correspondence and intended rotation sense **at the nominal reference only** |
| **The implementation and every public parameter keep Roll, Pitch and Yaw** | `ROLID` `PITID` `YAWID`, `MRLL` `MPIT` `MYAW`, `DRLL` `DPIT` `DYAW`, every `MNT1_*` limit, `AP_PNUGIMBAL_AXIS_*` and the `MNT` log columns are unchanged. Pan/Tilt/Bank is interface vocabulary and stops at the interface |
| **The FC targets PAN = 0 deg, TILT = 0 deg, BANK = 0 deg** | No Euler ordering question arises: all three targets are zero |
| At the homing reference, control TILT is 0 deg and **installed mechanical TILT is -30 deg** | Installation geometry, recorded as such. **No offset for it is applied** to FC targets or to joint-angle feedback. Antenna mechanical trim stays separate from the reported gimbal angles |
| `MNT1_NEUTRAL_X/Y/Z` are Neutral-mode roll, pitch and yaw setpoints - **TILT, BANK, PAN in that order** | All three default to 0 and **zero needs no sign conversion**, which is why this convention changes nothing today. A future non-zero setpoint follows the convention and the verified motor directions |
| Neutral mode is **not** a zero attitude target in a stabilised mode | Neutral holds a fixed joint setpoint. A zero attitude target is earth-referenced and the FC will issue non-zero motor commands to hold it while the aircraft moves |
| Appendix 1's values **stay on the physical axes they were measured on** | Mechanical 30 / 30 / 20 and operating 25 / 25 / 15 are unchanged. Only the functional label moved, so elevation is the `MRLL` axis and azimuth the `MYAW` axis |
| `0x404` is preserved | Name, id, DLC, layout, types and multiplication of 100 are fixed by ICD section 16.1. Earth-referenced payload attitude is produced by rotation composition, never by renaming or re-signing the three gimbal angles |

**Verification**

- Document only. No build, no test, and nothing here was executed.
- The two API statements were read out of the tree before being written down, not recalled:
  `Quaternion::from_euler(roll, pitch, yaw)` at `libraries/AP_Math/quaternion.cpp:421` is the
  standard 3-2-1 half-angle form, and `from_euler312()` / `from_vector312()` is the separate
  3-1-2 path; `MNT_NEUTRAL_X/Y/Z` are roll, pitch and yaw in that order per the `@Param` blocks
  in `AP_Mount_Params.cpp`.
- `README.md` is ASCII-only, no tabs, no CRLF, the new table column-consistent, section 8
  heading order intact. The 31 non-ASCII lines in the CubeMars document are all pre-existing
  and all above Appendix 1; the edited items and the new paragraph are ASCII.
- The trailing two spaces on Appendix 1 item 3 are kept deliberately - every numbered item in
  that appendix ends with a Markdown hard break.

**Known Limitations**

- **The mapping is a convention, not a measurement.** It follows from the stated payload-to-
  airframe frame mapping and from the assumption, stated in the subsection, that the two down
  axes coincide at neutral. Neither has been checked against hardware or a drawing.
- **No sign here may be carried into a motor command or a feedback interpretation yet.**
  `DRLL`, `DPIT` and `DYAW` are 0 by default and none has ever been checked against a motor.
- **Appendix 1 previously read `Tilt (Pitch)`**, the opposite reading, and those two items are
  where the `MRLL` / `MPIT` / `MYAW` defaults came from. The values were kept on their existing
  physical axes as instructed, but **which physical axis each limit was measured on is still a
  mechanical fact owed by PNU** - section 5 step 3f item 3.
- The -30 deg mechanical TILT was supplied for the record. This project has not measured it.
- The gimbal axis **nesting order** is still unknown, so no reconstruction from joint feedback
  can be written - section 5 step 3f item 3. The fixed transform from the SAR reference axes to
  the antenna electrical pointing axis is still to be agreed with Lumir - item 4.
- `0x404` remains unpopulated (`SAR-001`) and no gimbal backend is constructed on this aircraft
  at all: `CAN_D1_PNU_OPTS` is 1. `GIMBAL-001` and `GIMBAL-002` stay open.

---

## Firmware, 2026-11-23 - the gimbal motor id defaults become yaw 1, pitch 2, roll 3 (no version bump)

`CAN_Dn_PNU_ROLID` 1 -> **3** and `CAN_Dn_PNU_YAWID` 3 -> **1**. `PITID` stays 2. Defaults
only: the parameter indices (5, 6, 7), names, ranges and descriptions are untouched, so an
FC that has already stored a value keeps it and only fresh parameter storage picks the new
allocation up.

The bus map does not move. Gimbal commands still occupy `0x001`-`0x00F`, `0x101`-`0x10F`
and `0x201`-`0x20F` and still clear the SAR's `0x400`-`0x7FF`; only which axis answers to
which id has changed.

**Changes**

- `AP_PNU_CAN.cpp`: two `AP_GROUPINFO` default literals.
- `gimbal_model.py` gains `DEFAULT_MOTOR_IDS = (3, 2, 1)`, beside the `AXIS_NAMES` and
  `DEFAULT_TRAVEL_DEG` it already owns. `GimbalModel`, `FakeGimbal` and the `--motor-ids`
  argparse default all read from it instead of repeating the numbers.
- **The fakes had to move with the firmware.** `GimbalModel` maps `motor_ids` positionally
  onto `('roll', 'pitch', 'yaw')` and its default was `(1, 2, 3)`. Left alone it would have
  taken the FC's roll command on `0x003` as a yaw command and answered with feedback that
  looked entirely plausible. Nothing in the protocol would have reported the mismatch.
- `test_fake_gimbal.py`: eight tests addressed motor id 1 and then asserted `axes[0]` had
  moved. They now take the id from `DEFAULT_MOTOR_IDS[0]`. The five assertions that pin
  `0x001` / `0x101` / `0x201` / `0x10F` / `0x203` keep their literals - those are the
  manual's own worked arbitration-id rows, facts about the protocol rather than about this
  airframe.
- `README.md`: the `ROLID` `PITID` `YAWID` row in section 8 now reads 3, 2, 1.

**Verification**

| What | How |
|---|---|
| `./waf copter` for CubeOrangePlus: 1,743,528 B flash used, 222,544 B free | Build |
| 23 tests in `test_fake_gimbal.py`, all passing | Unit test |
| `GimbalModel()` reports roll id 3, pitch id 2, yaw id 1 | Unit test |
| `param_parse.py` output: `ROLID`, `PITID`, `YAWID` and `MSTID` keep their names, display names, descriptions and ranges | Build |
| `flake8` clean on the three changed Python files; `run_astyle.py --dry-run` clean | Build |

**Known Limitations**

- **This is an allocation, not a measurement.** The id a motor answers to is written into
  it with the vendor PC utility, and the firmware has no way to ask. If the motors are
  wired or configured to a different mapping, the FC drives the wrong axis and every layer
  below reports success. Confirming the three ids against the parameters is already item 1
  of the `GIMBAL-001` bench checklist.
- No gimbal hardware has been run. `GIMBAL-001` stays open, and the gimbal backend is not
  constructed on this aircraft at all: `CAN_D1_PNU_OPTS` is 1.
- The driver still holds a single Master ID for all three motors. Nothing here addresses
  the unresolved question in section 7 of the protocol document about whether three motors
  sharing one feedback arbitration id collide on the bus.

---

## V5.1.32 - the gimbal finds its own centre

Consolidation of 103 commits since V5.1.31. **The gimbal homes on Pos-Vel, measures its own
mechanical travel, and bounds normal operation by what it measured** - and a standard ground
station can now talk to the aircraft.

**WHAT THIS VERSION HAS NOT HAD.** V5.1.32 **has never been built for or run on an aircraft**.
Every hardware result below was obtained on a build reporting **V5.1.31**, at the git
identities named. The source those builds compiled from is byte-for-byte identical to this
one apart from the version string itself - but that is an argument, not a test, and it is not
a substitute for running it. **Flash and re-verify before relying on it.**

### Features and functional changes

- **Pos-Vel homing, `GIMBAL-005a` stage 5** (`39038e2651`). Six-phase endpoint search per
  axis, endpoint reconfirmation, travel validation, midpoint positioning and a **hardware
  re-zero** - the midpoint is written to the drive's own origin, not carried as a software
  offset. `HOMING -> ALIGN -> RUN`.
- **RUN bounded by measured travel, `GIMBAL-012`** (`51f0f717ba`). The operating limit is
  `min(nominal, measured_half_travel) - MARG`, latched from the axis' own endpoints and
  invalidated with the origin. It is applied after stabilisation, trim and every transform.
- **An unassigned RC axis commands zero** (`f8717b9ca2`). Stock RC targeting maps an
  unassigned channel to the **midpoint of `MNT1_*_MIN/MAX`**, because `get_rc_input()`
  returns 0 and **zero is mid-stick, not "no input"**. With the shipped `-90/+30` pitch range
  that is `-30 deg`, and on 2026-12-18 it drove pitch into its stop seconds after RUN entry.
- **Operator pointing trim** - `TRRL`/`TRPT`/`TRYW`, re-read at 2 Hz, applied once upstream
  of the clamp. Out-of-range values are **ignored, not clamped**. Distinct from the stock
  `MNT1_NEUTRAL_X/Y/Z`, which this backend blocks outright.
- **`PNU_GCS_COMPAT`** (`5628408800`) and **TM5 gated on `AVOID_ENABLE`** (`5604025865`).
  Transmission only; CAN polling, ECU decoding, homing and every dataflash record are
  unchanged at every setting.
- **`GTMP`** (`1ec3413ae0`) - drive temperatures at 1 Hz, signed `int8`.
- **C2-A stationary holding and the C2-B bench movement facility**, the latter behind a
  compile-time gate that is **off in every production build**.

### Resolved defects

- **False endpoint acceptance after a direction reversal** (`9ffd9e0814`, `f1fa34ec0e`).
  Neither the dwell path nor the torque path may accept an endpoint until the axis has
  actually travelled toward it. Found on hardware twice: a roll dwell at `HVEL` 2, then a
  pitch **torque** endpoint accepted 50 ms after reversal from residual contact force.
- **Settling is now continuous, not accumulated** (`dc7c8b3a90`). Feedback discontinuity
  clears the dwell, so an unobserved interval is never reported as verified motion.
- **`GZRO = 1` refused the entire backend**, surfacing only as `no gimbal on CAN`
  (`c6ccf9e946`). Diagnosed, documented; the parameter conflict is real and `A30.1` records it.

### Verification

- **Hardware, 2026-12-19** (identities `1329c944`, `b0f21f22`, both V5.1.31): three-axis
  homing at `HVEL` **2, 3, 4 and 5 deg/s**, all four completing. Worst endpoint
  reconfirmation **0.03 deg**; RUN tracking **0.011-0.021 deg RMS**. `A36`.
- **Hardware, 2026-12-18** (`5628408800`): `PNU_GCS_COMPAT` 1 -> 2 live, Mission Planner
  ~90% -> ~99%, BAD CRC errors gone, log download working. `GCS-006c`.
- **SITL**: the `hwequiv` profile, 11 of 11, including nine `A30`/`A31` reproductions that
  each still fail for their own distinct reason. `A34`.
- **Unit tests**: the PNU binaries pass **281** C++ tests and **153** Python tests. Across
  `libraries/*/tests/` the `TEST` count went from **298** at V5.1.31 to **554**. The new
  homing binary runs the real phase machine in-process - 36 tests covering all 14 abort paths
  on all three axes, in **35 ms**, where the same coverage in SITL was ~190 s per case.
  Order-independent under `--gtest_shuffle`. `A34.3.3`.

### Known limitations, all OPEN

- **`GIMBAL-006` - there is no independently verified drive-side torque or stall limit.**
  `HTRQ` is endpoint *detection*; logged torque is a **sample, not a bound**; the 1.0 deg
  leash bounds position error, not torque. **The actively homing axis is excluded from
  `RTRQ` supervision** throughout its seek.
- A FAULT **disables all three drives**, releasing a gravity-loaded axis - `GIMBAL-007`.
- `GIMBAL-010`, `GIMBAL-011`, `GIMBAL-001a` remain open as recorded.
- **`HVEL` above ~3 deg/s buys nothing on yaw**, which saturates at 3.042 deg/s. The leash
  holds the command exactly 1.0 deg ahead, so the drive's own position loop becomes the
  binding limit. `A36.7`.
- **The yaw gains the aircraft runs are not recorded anywhere in this repository** - `A36.8`.

### Deferred verification

**Dual-CAN-driver SITL** (PNU on CAN1 with DroneCAN on CAN2) - every SITL run in this campaign
is single-driver, and the aircraft is not. `S3` and `S12` remain **NOT RUN**. `TRot` reads 0
on every axis and is not a validated winding temperature. The late feedback loss in the
`HVEL` 2 log is **unresolved** - neither a defect nor a confirmed power-down.

## V5.1.31 - one parameter, so the old ground station can fly

`PNU_GCS_COMPAT`. No other behaviour changed, and at its default nothing changes at all.

**This version was SITL-verified and nothing more WHEN WRITTEN.** The field tests below were
flown on a temporary compile-time macro, before the parameter existed.

> **Superseded 2026-12-20.** "V5.1.31 has never been on an aircraft" was true on 2026-12-17
> and is not now. Builds reporting V5.1.31 were flown on the bench extensively afterwards -
> `5628408800` for the GCS compatibility test, `1329c944` and `b0f21f22` for the homing and
> `HVEL` sweeps. The original claim is kept because it dates this entry; the hardware record
> is in `A33`, `A36` and `GCS-006c`.

**The problem was measured, not predicted.** The design rule for this dialect has always been
that anything new on the wire is additive and ignorable by a standard GCS. Three FC-to-GCS
messages have been added since FC V5.1.0 - `TM50 51050` SAR status, `TM60 51060` ECU mode and
`TM61 51061` ECU energy - and on **2026-11-20** a V5.1.0-era KGCS was shown not to ignore them.
MAVLink2 already makes them skippable, with a correct length and CRC, so the receiver is not
following the protocol; but nothing the FC sends can make an unknown id parseable by a parser
that refuses unknown ids. The only lever on this side is not to send them.

### What was flown, 2026-11-20

| Configuration | Result | Evidence |
|---|---|---|
| Old KGCS, the three messages suppressed | Flew | **Flight** |
| PNU-GCS `V1.0.0-rc`, everything transmitting | ECU fuel quantity entered through `TC60` and read back | **Bench**, then **Flight** |

**Both were run on a temporary compile-time macro**, not on this version's parameter. The
parameter gates the same three call sites and SITL shows the behaviour matches, but no
evidence below is flight evidence for V5.1.31.

Together those bound the problem from both sides: the old station works once the three are
gone, and a station written from the current `pnu_kal.xml` uses them. **Both configurations
flew**, so the three added messages have now been exercised in the air both absent and
present, each with the ground station that expects them that way. PNU-GCS `V1.0.0-rc` is a
release candidate and a **second independent implementation** of the dialect, not the
production KGCS - `GCS-004` stays open.

### The parameter

| Value | Effect |
|---|---|
| **0** (default) | Every message this firmware defines is transmitted. **Byte-identical to V5.1.30** |
| **1** | `TM50`, `TM60` and `TM61` are not transmitted |
| 2+ | Undefined, and behaves as 0 |

An enum, not a bitmask: the two values are the two ground stations this aircraft is flown
from, and per-message control has never been wanted. **Bits would have been worse** in one
specific way - a future message would have had to be added to a saved bitmask to transmit at
all, whereas an undefined enum value falls through to transmitting everything, which is the
setting that loses no data.

**It is global, and that is measured, not assumed.** The gate reads one singleton, so it
cannot differ between links: with `1` set, `TM50`/`TM60`/`TM61` were absent from **two
MAVLink channels simultaneously** while `TM1`/`TM2`/`TM3`/`TM5` continued on both.

**It gates transmission only.** Three early returns in the senders in `GCS_PNU.cpp`, placed
after the producers have run. All three functions are `const` and contain no assignment and
no logging, so there is no state update or record for the gate to pre-empt. CAN polling, ECU decoding, the `ECU_Mode_Status` and
`ECU_Energy_Status` structs, engine commands, the step 2c interlock, the `ENERGYCFG`
transaction and **every dataflash record** are identical at either setting. `TM1`, `TM2`, `TM3`
and `TM5` are never affected - their field sets were compared field by field against
`ccf1f0f60a` and are unchanged.

**A new `PNU_` parameter group**, `libraries/AP_PNU_GCS/`, holding one parameter and no state,
no thread and no I/O. It is not in `CAN_Dn_PNU_` because `TM50` is transmitted by an
unconditional scheduler task whose sender sits outside every `AP_PNU_CAN_ENABLED` guard, so a
parameter inside the CAN driver could not gate it in a build with the driver compiled out -
and a core path must not depend on an optional component. It is not in the `GCS` group because
that prefix is `MAV`, which would have made the name 18 characters.

### Verification

| What | Evidence |
|---|---|
| The parameter exists under exactly that name, and defaults to 0 | **SITL.** A `PARAM_SET` for `PNU_GCS_COMPAT` is accepted and echoed back in `PARAM_VALUE` |
| `0` transmits everything | **SITL.** `TM1` 8.38, `TM2` 10.07, `TM3` 8.38, `TM5` 10.07, **`TM50` 5.09, `TM60` 8.38, `TM61` 0.80 Hz** |
| `1` suppresses exactly three | **SITL.** `TM50`, `TM60`, `TM61` all **0 frames in 10 s**; `TM1`/`TM2`/`TM3`/`TM5` unchanged at 8.69/9.99/8.69/9.99 Hz |
| `0` restores them, **with no reboot** | **SITL.** Same run, third phase: `TM50` 4.98, `TM60` 8.46, `TM61` 0.80 Hz. The value was changed twice in flight-time by `PARAM_SET` |
| Dataflash is untouched by the suppression | **SITL.** Across a whole 49 s run, including the suppressed window: `ECUM` 469 rows, max gap **0.15 s** at 10 Hz; `ECUE`, `ECUC`, `SARS` 47 rows each, max gap ~1.0 s at 1 Hz. No interruption |
| The value **persists across a reboot** | **SITL.** Set to 1, SITL restarted against the existing parameter storage, read back **1.0**, and the three messages were still absent |
| The default is 0 on **fresh** storage | **SITL.** A wiped parameter file reads back **0.0** and every message is transmitted |
| Suppression covers **every channel** | **SITL.** `TM50`/`TM60`/`TM61` 0 frames on SERIAL0 *and* SERIAL1 at the same time; `TM1`/`TM2`/`TM3`/`TM5` 8.6-9.9 Hz on both |
| `TC60` is unaffected by `TM61` suppression | **SITL.** With `PNU_GCS_COMPAT = 1`, a `TC60` Tank=900 gave `ECUT`, then `ECUX` `Res=1 IN_PROGRESS` and `Res=2 OK` with `Att=1`, the fake ECU logged `RX ENERGYCFG tank=900 -> applied`, and the FC said "ENERGYCFG verified after 1 frame". Setting the parameter back to 0 showed the latched `Cfg_Result=2`, `Cfg_Attempts=1`, `Tank=900` on the wire |
| A refused `TC60` is equally unaffected | **SITL.** In the other run, with the ECU not in STANDBY, `ECUT` and `ECUX` `Res=6 REJECTED_MODE`, `Att=0` were both written while suppressed |
| No existing parameter moved | **Build.** `param_parse.py` output compared against `922f00fdf5`: across 44,440 lines the only difference is the new `PNU_` group. No index, default, range or group of any existing parameter changed |
| Builds | **Build.** CubeOrangePlus 1,743,528 B flash and SITL both build; `run_astyle.py --dry-run` clean |

The SITL runs were three fakes on `vcan0` at `PNU_OPTS = 7` with the fake PMU in ECU V2.0 mode,
so `VERSTS` selected `ECU_V2` and `TM60`/`TM61` were genuinely eligible to transmit.

### Not verified

- **The V5.1.31 build has not flown.** The 2026-11-20 field tests used a temporary
  compile-time macro at the same three call sites; this parameter reproduces it at runtime and
  SITL confirms the equivalence, but that is not the same as having flown it. Repeat one
  ground run with `PNU_GCS_COMPAT = 1` against the old KGCS first - `GCS-005`.
- **No production KGCS was involved**, on either side of the test. `GCS-004` is unchanged.
- **The setting is global, not per-channel.** KGCS and PNU-GCS attached simultaneously has
  never been flown and this parameter was not built for it.
- Nothing here bears on any ECU protocol edge case. The `PMU-005` open items are untouched.
- **The dataflash is not a substitute for the suppressed messages.** `ECUM` and `ECUE` hold
  the decoded ECU fields, not the `TM60`/`TM61` payloads, and nothing in this version adds
  such logging. `Mode_Age`, `Energy_Age`, both `Data_Valid` bytes and `Battery_SOC` are in
  no record - README section 9.3 and `GCS-005` list exactly which fields survive. Flying
  with `PNU_GCS_COMPAT = 1` loses those from the flight record as well as from the link.

---

## V5.1.30 - the logs say what they mean

No flight behaviour changed. One logged value was wrong and is now right, every PNU
dataflash record is documented field by field for the first time, and the ECU r3 ICD, the
MAVLink dialect and the fake PMU were brought into line with each other.

**Writing the documentation is what found the defects.** All three below were discovered by
tracing each logged column back to the code that fills it, not by a test failing.

### 1. `SARN.Seq` logged the counter, not the transmitted byte

`AP_PNUSAR_Nav.cpp` packed `0x404` B6 with a post-increment and called `log_nav()`
afterwards, inside the same `nav_snapshot()`. The record therefore carried the counter's
**next** value - one higher than the byte the receiver saw, every row, for the whole life of
the record.

That is an off-by-one in the single column a disagreement with Lumir over a missing bundle
would have to be settled on, which is the reason `SARN` exists.

`_att_seq_tx` now mirrors B6 the way `_att_flags` already mirrors B7: assigned where the
frame is packed, logged unchanged. `_att_seq` keeps its meaning as the next value to use.
The record's name, fields and format are unchanged, so **an older log still parses - it just
reads one higher**, and `README.md` 10.3 says so.

### 2. Two fields that can never be anything but zero

| Field | Why |
|---|---|
| `TM13.PMRV` | Nothing in the tree assigns `Version_REV_Number`; the PMU reports no revision field |
| `TM11.BSTS` | The `BATSTS` decode for it is commented out; the ICD calls the field reserved |

Both are now labelled **Always 0** in `README.md` section 9 rather than left looking like
data that happens to be zero.

### 3. `README.md` sections 9 and 10 - every record, every field

Nothing described the logged fields. A reader with a `.BIN` had to go to the source for
every column, and for the gimbal there was no source to go to.

- **Section 9**, the twelve PMU and ECU records - `TM11` `TM12` `TM13` `TM3` `PMUC` `PMUE`
  `TC1` `ECUT` `ECUX` `ECUM` `ECUE` `ECUC` - with each field's CAN source byte, type, scale
  and meaning, plus the `PSTS` bitfield.
- **Section 10**, `PNUSAR` and `PNUGimbal` together, since they share the bus and step 3f
  joins them. `SARS`, `SARN` and `SARC` field by field, and three things that needed tracing
  rather than assuming:

| Claim | What the code actually does |
|---|---|
| `MNT` shows achieved gimbal attitude | **No.** `AP_Mount_PNUGimbal::get_attitude_quaternion()` returns `_angle_bf_output_rad`, the commanded angle. Desired against actual is the stabilisation correction, the lead filter and the operating-limit clamp - **never a motor tracking error**. Retract and neutral skip the clamp in `update_angle_outputs()`; rate mode populates actual while desired stays NaN |
| A `SARN` row means a bundle was sent | **No.** The row is written on the vehicle thread before `send_bundle()` runs. `TX` counts frames the interface **accepted**, not frames on the wire, and no nav bundle is ever acknowledged. 10.3.1 separates the five stages |
| A statustext always becomes a `MSG` record | **No**, and the conditions are not the obvious ones. It **is** logged with no GCS attached and is gated by no `LOG_BITMASK` bit, and survives buffer pressure as a critical block - but it needs an open log, keeps only the **first 50 characters**, and can be refused early in boot because every PNU statustext comes from the CAN driver thread |

Both sections state that these records need the vehicle **armed or `LOG_DISARMED` set**,
which matters more than it sounds: gimbal homing is skipped when armed, so the entire homing
sequence falls in the window where nothing is logged by default.

### 4. ECU protocol r3, and the read-back blind spot reproduced

`PMU CAN Comm Protocol.md` and `Forced Submodule File/pnu_kal.xml` synchronised to ECU draft
`ECU_CAN_Protocol_r3.pdf`, and the fake PMU taught the parts of it that are testable.

| r3 change | Effect |
|---|---|
| `VERSTS` polled every 100 ms rather than once, and the bit rate configurable to 500 kbps | Bus load recalculated from frame arithmetic: **15.6 kbit/s, 1.56% at 1 Mbps and 3.12% at 500 kbps**. The r2 table's 13.4 figure is reproduced as 13.2 by assuming VERSTS-once, which identifies what changed |
| `start_gate` 19 `BLOCKED_CURRENT_FAULT`, undefined above 19 | Passed through, not interpreted - the FC is a relay for every MODESTS field |
| `initial_fail` 0x20 `FUEL_LEVEL`, four causes | While set the ECU substitutes a full tank, so **`TM12.GAS` reads 100 as a placeholder, not as a measurement** |
| The cut throttle is a bench-determined fixed low value stored in the ECU | Documentation only |

**The `fuel == tank` read-back ambiguity is now reproduced, not merely argued.** Four SITL
scenarios with an ENERGYCFG the fake silently ignores: with `fuel` equal to `tank` the FC
announced "ENERGYCFG verified after 1 frame" and latched `Cfg_Result = 2 OK` while the
command had been dropped and `0x20` was still set; with `fuel < tank` the same injection gave
`MISMATCH_AFTER_3`. **That bounds the blind spot to `fuel == tank` exactly**, which is what
makes it a bench item rather than an open design question. See `PMU-005a`.

### Verification

| What | Evidence |
|---|---|
| `SARN.Seq` matches the wire | **SITL.** Three fakes on vcan0, `CAN_D1_PNU_SCHK=0`, TC50 Prepare/Start/Stop. An 80-bundle observation gives **80 `SARN` rows, `Seq` 0 through 79 contiguous**; the fake SAR independently reports `ATT_Seq 0` for its first complete bundle and `1` for its second - the values the first two rows now carry. Before the fix row 0 read `Seq 1`. 80 complete, 0 discarded, 0 drops |
| The one-bundle lag, as documented | Same log: first row `TX=0` beside `Seq=0`, last row `TX=79` beside `Seq=79` |
| Fake PMU r3 model | **Unit test.** `Tools/pnu/sitl_can`: **131 pass**, `flake8 --max-line-length 127` clean |
| SAR nav encoding unchanged | **Unit test.** `libraries/AP_PNUSAR/tests`: 12 pass |
| Version wiring | **Build.** CubeOrangePlus and SITL both build, so the `Copter.cpp` static_asserts tying `OFP_VER_*` to `FW_*` hold; both binaries report `PNU_OFP V5.1.30` |
| TM1 carries the new revision | **SITL.** `Version_FLCC_Main/Sub/REV` reads **5/1/30** on the KGCS link. The same frame shows `Version_REV_Number` 0, which is the unassigned PMU field `TM13.PMRV` records as always zero |
| Style | `run_astyle.py --dry-run` clean |

### Not verified

- **No hardware of any kind was involved.** No SAR, and no CubeMars motor has ever turned.
  The `SARN` measurement above is a fake SAR reading a virtual CAN bus.

  *Added 2026-11-20, after this entry was written: an ECU **has** been connected to this
  project, on 2026-11-19, the day before this version was recorded - see the entry below.
  Nothing in V5.1.30 touches `AP_PMUCAN`, so that hardware evidence applies to this build as
  it stands. The SAR and gimbal statements are unaffected.*
- **The `MNT` and `MSG` conditions in section 10 are traced from source, not measured.**
  Whether `MNT` is in practice absent on a given bench depends on that aircraft's
  `LOG_DISARMED` setting, which was not inspected.
- **The r3 additions still have no SITL coverage** beyond the read-back scenarios above: the
  fake models neither `start_gate` 19 nor the over-RPM cut throttle. They are documented only.

---

## Bench and flight, 2026-11-19 - PMU V2.0 runs end to end on a real ECU (no version bump)

The first time any of the ECU work met a device. Ground tests and then a flight, on **FC
firmware V5.1.29**, against a real ECU reporting **VERSTS 2.00**. **No firmware, MAVLink or
documentation change was made for this run** - it is a record of what the shipped build did.

**The ground station was a development build, `V1.0.0-rc`**, written to exercise the
`pnu_kal.xml` interface. **It is not the production KGCS**, and nothing here is evidence about
KGCS - see `GCS-004`.

**Conditions.** `CAN_Dn_PNU_OPTS = 1`, so the PMU was alone on the wire with no gimbal and no
SAR. Bus at **1 Mbps**. Dataflash BIN logs saved and reviewed. No CAN analyser.

### What ran

| Path | What was exercised | Evidence |
|---|---|---|
| GCS -> FC -> ECU | Engine Start, Engine Stop, `Engine_CHK_CMD` choke servo open and close, `Battery_Control_CMD`, `Engine_Manual`, `Engine_Throttle_CMD` | **Bench** |
| Step 2c interlock | The **permit** path: Start accepted about 5 s after Stop, inside `PMUCAN_STOP_WINDOW_MS` of 10 s | **Bench** |
| ECU -> FC | ECU telemetry received and decoded per PMU V2.0. VERSTS answered **2.00**, so `PROTO_ECU_V2` was selected by a device rather than reached through the unconfirmed fallback | **Bench** |
| FC -> GCS | `TM1`, `TM3`, `TM60` and `TM61` on the link and displayed - existing PMU fields and the new ECU fields alike | **Bench**, then **Flight** |
| GCS -> FC -> ECU | `TC60`/`ENERGYCFG` transmitted to the device. Tank and Fuel changes were reflected in the reported values | **Bench** |
| Whole loop | Command path and telemetry path together, on the ground and then in the air | **Bench**, then **Flight** |

### The fuel observation

| | |
|---|---|
| Initial fuel | **3 L** |
| Flight duration | **15 minutes** |
| Actual remaining after flight | **2 L** |
| ECU-estimated remaining | **2 L** |

The two agreed **at the reported resolution**. This is one observation, at one condition, with
1 L of granularity - it is not a characterisation of the estimator and it does not bear on the
`GAS` settling question in `PMU-005a`.

### What this run did NOT establish

Recorded so that nothing here is read as more than it is.

- **`TC60` Battery and SOC were sent as `0xFFFF` only**, the keep sentinel, deliberately,
  because a wrong value in those two fields could make the ECU misbehave. Nothing is known
  about how the device accepts an actual Battery or SOC setting.
- **The `fuel == tank` read-back blind spot was not provoked.** No such command was reported,
  no silent-ignore case arose, and `initial_fail 0x20` was not seen setting or clearing. That
  issue is unchanged - see `PMU-005a`.
- **`GAS` rounding was not characterised at its edges**, and the engine-stopped settling
  measurement was not taken.
- **The step 2c refusal paths were not exercised.** Only the permit path ran. This
  project's record for the refusals is SITL - 2026-10-29 and 2026-11-11 - and no hardware
  run of them is recorded here. The bench figure of 2026-10-19 is the duration of a
  *permitted* Start on a legacy PMU, not a refusal.
- **Communication fault and recovery was not retested.** Its evidence remains bench
  2026-10-19 - CAN connector pulled while armed, RTL taken, clean recovery - which was a
  **legacy PMU**, not an ECU, and predates every ECU message.
- **`MODESTS` field order still has no capture behind it.** The values read plausibly for a
  whole session and one of them gated a `TC60` transaction, which is strong circumstantial
  evidence and not a bit-level check against the author's definition. No undefined code was
  provoked.
- **No sensor field was calibrated or accuracy-checked.** Reception and correct display are
  not accuracy verification.
- **The r3 additions were not provoked**: no `start_gate` 19, no over-RPM cut throttle, no
  full-tank `GAS` placeholder.
- **The shared bus is untouched.** `PNU_OPTS = 1` at 1 Mbps, no analyser, so neither the
  three-device wire nor 500 kbps has any hardware evidence, and the bus-load figures in
  `PMU-005a` are still estimates.
- **No production KGCS was involved**, and no `TC50` was sent by either ground station, so
  `GCS-002` is unexercised.

### Why this applies to V5.1.30 as well

`AP_PMUCAN` and `AP_PMUCAN_ECU` are unchanged between V5.1.29 and V5.1.30 - that version
carried one `AP_PNUSAR` fix and documentation. The ECU paths exercised here are the same
object code in the current build.

---

## V5.1.29 - the ECU reaches the ground station

`PMU-005a` stages 4 and 5.  Stage 3 taught the FC to poll and decode the two ECU-only
status messages into the flight log; this version puts them on the KGCS link and adds the
one command that writes back to the device.  Three new messages, and **not one byte of
change to what a legacy aircraft transmits**.

| | TC60 | TM60 | TM61 |
|---|---|---|---|
| Name | `SYS_ICD_GCS_FLCC_ECU_ENERGY_CFG` | `SYS_ICD_FLCC_GCS_ECU_MODE_STATUS` | `SYS_ICD_FLCC_GCS_ECU_ENERGY_STATUS` |
| Id | **50060** | **51060** | **51061** |
| CRC_EXTRA | 179 | 0 | 115 |
| Payload | 8 B | 12 B | 11 B base, 13 B with extensions |
| Rate | operator action only | 10 Hz | 1 Hz |

### 1. Backward compatibility is a transmission policy, not a dialect change

Every one of the three is gated on `protocol_raw() == PROTO_ECU_V2` - VERSTS must have
POSITIVELY confirmed ECU software 2.00 or higher.  A legacy PMU, the unconfirmed ECU
fallback, and a build with `AP_PMUCAN_ECU_ENABLED` off are all byte-identical on the link
to V5.1.28.  The CAN-side fallback is deliberately untouched: a device that never answers
VERSTS is still polled as an ECU, because what an older ground station cannot tolerate is
an unknown MAVLink id, not a CAN poll.

**No existing message definition changed.**  All 306 generated messages compare identical
before and after, CRC_EXTRA included - TC50 231 and TM50 7 among them.

### 2. What the operator gets

`TM60` carries the ECU's operating modes, RPM target, alert level, start-gate result and
boot prerequisites, raw, at the 10 Hz the ICD polls them.  `TM61` carries the configured
tank and battery, the endurance estimate with both its sentinels intact, and the battery
state of charge from `BATSTS.GAGE` - decoded for the first time, because `ENERGYCFG`'s SOC
correction is verified against it and nothing else.

`TC60` is the energy configuration: tank capacity, current total fuel, battery capacity and
an optional SOC correction, carried as the ECU's own CAN payload so the FC performs no
arithmetic on it.  One operator action starts one bounded transaction - at most three
identical frames, verified against status frames that arrived after the ICD's mandatory
one-second wait, bounded at about 10.5 s.  A second command during a transaction is refused
rather than queued, and the outcome is latched in TM61's two MAVLink2 extension fields so a
ground station that attached late still learns what happened.

### 3. Nothing here touches the engine

No FC-side start interlock is built on `MODESTS` or `initial_fail`; the ECU enforces those
itself and the ICD says so.  Step 2c's state, counters and windows are neither read nor
written by any of it.  Measured unchanged: `stop-start` commanded the engine **1.154 s**
(legacy) and **1.235 s** (ECU) after the Start burst, `PMUC` `CmdTx`/`RtrTx` 0.800 and
0.801, and `TM11`/`TM12`/`TM13`/`TM3`/`PMUC`/`PMUE`/`SARS` keep their columns exactly.

### 4. New records, no changed ones

`ECUM`, `ECUE` and `ECUC` arrived in stage 3.  `ECUC` gains `CfgAcc` and `CfgBsy`; `ECUT`
logs every TC60 at ingress with its sender, including the ones refused for their source;
`ECUX` writes one line per transaction state change and per accepted or refused command,
carrying both what was commanded and what was read back.

### 5. The dialect is now the KGCS interface specification

`pnu_kal.xml` documents TC60, TM60 and TM61 to the standard a ground station can be
implemented from **without the CAN protocol document**: every defined code of
`System_State`, `Operation_Mode`, `Ctrl_Mode`, `Alert_Level`, `EMS_Mode` and `Start_Gate`
written out individually, every `Initial_Fail` bit with its mask, all nine `Cfg_Result`
codes with their operator-facing meaning, the input controls and their raw conversions, and
a fourteen-state UI guide.  Cross-checked against the ICD by script: 50 value/name pairs and
4 bitmask bits, nothing invented.

### Verification

| What | Result |
|---|---|
| **Build** | SITL **4465526 B** text, CubeOrangePlus **1738660 B**, and SITL with `AP_PMUCAN_ECU_ENABLED=0` at 4459286 B - the whole ECU feature is **6240 B** of text and **32 B** of BSS |
| **Unit test** | 306 MAVLink messages compared before and after: **0 added, 0 removed, 0 differing** in CRC_EXTRA, name, field order, wire format or payload size |
| **Unit test** | 10 CubeMars + 12 SAR gtests, 124 Python device tests |
| **SITL** | TM60 at a 100.9 ms median carrying the ICD's MODESTS example field for field; TM61 at 1012.0 ms carrying the ENERGYSTS example |
| **SITL** | legacy and unconfirmed-fallback runs: **zero TM60, zero TM61, TC60 refused** - the fallback run while `ECUM` x267 shows the CAN side still decoding |
| **SITL** | ENERGYCFG verified in one frame at 1.160 s; keep-current, range refusal, mode refusal, busy refusal, mode-change cancellation, and the three-attempt timeout at 10.507 s all exercised |
| **SITL** | per-field read-back freshness isolated: with the correct value already in hand but no post-deadline frame, verification is withheld three times for `ENGSTS.GAS` and again for `BATSTS.GAGE` |
| **SITL** | step 2c, PMUC/PMUE, gimbal and SAR regression unchanged |
| **Lint** | `run_astyle.py --dry-run`, `flake8` |

### Limitations

**The entire ECU side is SITL-only, against a fake built from this project's own reading of
the ICD.**  No ECU hardware exists here and the source draft has not been verified against a
device by anyone.  `MODESTS` is a V2.0 draft carrying no layout version - PNU confirmed on
2026-11-17 that the ECU transmits it at 10 Hz, which settles its availability but not its
field order.  `ENERGYCFG` has never been sent to an ECU, so the device's acceptance rules,
its retained fuel quantity and its `GAS` rounding are all unverified.  `TM60`'s CRC_EXTRA is
**0** - legal, and ArduPilot looks messages up by id, but a tool that treats a zero from
`mavlink_get_crc_extra()` as "unknown message" would mis-handle it.

---

## Firmware, 2026-11-16 - TC60, the ENERGYCFG telecommand - PMU-005a stage 5 (no version bump)

The last stage of `PMU-005a`, and the only one that WRITES to the device.  `TC60 50060`
carries the ENERGYCFG CAN payload itself - four little-endian UINT16 in the ICD's raw
units, `65535` meaning keep the current value - and the FC performs no arithmetic on it.
It validates the four numbers and copies the eight bytes onto the bus.

**Why raw integers and not litres.**  `fuel_raw = round(fuel_litres * 100)` has to be one
rounding, performed once, by the tooling the operator typed into.  A float payload would
add a second rounding in the FC and could not carry `65535` at all.  ICD rule 7 - the Host
shall never compute the fuel field - is only enforceable in this shape.

**One transaction at a time, bounded, never replayed.**  One operator action produces one
accepted command, which produces at most three identical frames.  There is no queue and no
transaction id: a TC60 arriving while one is running is counted, announced and dropped,
and the running transaction keeps its own payload, attempt count and deadline.
`_cfg_seq_seen` matches `gcs().ECU_Cfg_Seq` at boot, so nothing is replayed after a
reconnect or a reboot, and the FC holds no persistent copy of any command.

**The ICD's one second is a deadline, not a sleep.**  "Wait 1 second, then compare" can,
taken literally, compare against an ENERGYSTS that arrived *before* the command - the poll
is 1 Hz.  A readback counts here only if the frame carrying it arrived after
`tx + 1000 ms`.  The timeout is **3500 ms**: 1000 ms of wait plus one whole ENERGYSTS
period is about 2010 ms with no margin, 2500 ms would fail on one lost reply, and 3500 ms
absorbs exactly one while bounding an unverifiable transaction at 3 x 3.5 s.

**It is not an acknowledgment protocol.**  The ECU defines none and none was invented.
`Cfg_Result = OK` means the FC compared what it sent against `ENERGYSTS.tank`,
`ENERGYSTS.battery`, `ENGSTS.GAS` and `BATSTS.GAGE` frames that arrived after that
deadline.  `GAS` is an integer percentage - `floor(100 * fuel / tank)` or one point less -
and is never reported as a 0.01 L verification.

**The fuel tolerance is the ICD's own rule, not an assumption.**  "PMU CAN Comm Protocol.md"
states it twice and identically: the ENERGYCFG field table says "Verify through ENGSTS.GAS
using `floor(100 * fuel / tank)` or one percentage point less due to floating-point
rounding", and acceptance rule 7 says `GAS` "is an integer percentage of tank capacity
rounded down and may read one additional percentage point lower".  The implementation is
exactly that - integer `(100 * fuel) / tank`, accepting that value or one less, and NOT one
more, which the ICD does not allow.  What the ICD does **not** document is the ECU's own
arithmetic behind the "one percentage point lower" allowance, and it separately describes
`GAS` as "a 0-100% estimate derived from RPM/load and its configured tank/fuel inventory",
not a sensor reading.  Both are recorded as bench items under `PMU-005a`; the second is
harmless during a transaction only because the ICD's own DO_NOTHING/STANDBY gate means
nothing is being consumed while the readback is taken.

**Every verified field waits for its own fresh frame.**  `cfg_readback_ready()` requires,
per supplied field, that the frame carrying its readback arrived after `tx + 1000 ms`:
ENERGYSTS for `tank` and `battery`, ENGSTS for `fuel`, BATSTS for `soc`.  Each source also
has an explicit "has ever arrived" guard, so a never-written timestamp cannot pass a signed
comparison across a `millis()` wrap.

**It does not touch the engine.**  Step 2c's state, counters and windows are neither read
nor written, and no Start interlock is built on `MODESTS` or `initial_fail`.  The only
MODESTS field consulted is `operation_mode`, which is this command's own ICD send
condition - and it is consulted only when a MODESTS is fresh, because MODESTS is still
under development and a real ECU that never answers it must not become unconfigurable.

| What | Result |
|---|---|
| **Build** | SITL **4465526 B** text, CubeOrangePlus **1738660 B** (+2216 over stage 4), and SITL with `AP_PMUCAN_ECU_ENABLED=0` at 4459286 B - stages 3-5 together are **6240 B** of SITL text and **32 B** of BSS |
| **Unit test** | existing CRC_EXTRA re-derived again after TC60: **303 messages, none changed, none removed, three added**.  `TC60` crc 179 / 8 B, `TM60` crc 0 / 12 B, `TM61` crc 115 / 11-13 B |
| **Unit test** | 10 CubeMars + 12 SAR gtests, 124 Python device tests |
| **SITL** | **happy path**: TC60 `(1000, 650, 300, 850)` to an ECU in STANDBY - one frame, verified **1.160 s** later.  `ECUX` shows `Res 1 Att 1` with readbacks `800/220/100/1000`, then `Res 2 Att 1` with `1000/300/65/850`.  `GAS 65 = floor(100 x 650 / 1000)` |
| **SITL** | **keep-current**: fuel-only `(65535, 650, 65535, 65535)` verified in one frame, `GAS 81` against the retained 800 tank, with `Tank` and `Battery` unmoved; SOC-only `(65535, 65535, 65535, 750)` verified in one frame |
| **SITL** | **mode refusal**: with `operation_mode` 5 the command is refused **8 ms** after arrival, `Cfg_Result 6`, `Cfg_Attempts 0`, and no CAN frame leaves the FC |
| **SITL** | **range refusal**: `tank = 5` refused, `Cfg_Result 5`, `Cfg_Attempts 0`, nothing clamped, nothing transmitted |
| **SITL** | **busy**: a second TC60 300 ms into a transaction is refused - `ECU: ENERGYCFG busy (attempt 1), TC60 ignored` - the first completes with ITS OWN payload, and the fake records exactly one ENERGYCFG frame.  `ECUC.CfgBsy` 1 |
| **SITL** | **mode-change cancellation**: `operation_mode` moved to 5 400 ms after the command; cancelled **104 ms** later with `Cfg_Result 4`, and no further frame sent |
| **SITL** | **ENGSTS.GAS freshness, isolated**: fuel-only command, device silenced 250 ms later.  The ECU had already answered `GAS 81` - the exactly correct `floor(100 x 650 / 800)`, visible in `ECUX.rGas` from attempt 2 on - and the FC still refused to verify it three times, reporting "no readback".  Attempts **3.501 / 3.505 / 3.501 s** apart, failure **10.507 s** after the command |
| **SITL** | **BATSTS.GAGE freshness, isolated**: SOC-only command, same shape.  `ECUX.rSOC` reads the commanded **750** from attempt 2 on and verification is still withheld.  Three attempts, `MISMATCH_AFTER_3` |
| **SITL** | **readback timeout**: the device silenced 185 ms after the command.  Three frames at 3.5 s intervals, then `MISMATCH_AFTER_3` **10.528 s** after the TC60, with the readback values in the message.  `Cfg_Attempts 3` |
| **SITL** | that same run shows stale handling on the wire: `Data_Valid` 7 -> 3 -> 1 as SOC and then ENERGYSTS go stale, with `Tank` and `Battery` **holding their last decoded values**, never zeroed |
| **SITL** | **source check**: TC60 from sysid 42 refused with `ECU: TC60 sysid 42 not MAV_GCS_SYSID`; both attempts logged as `ECUT` with `SYS 42`, no `ECUX`, `CfgAcc 0`, and the repeat within 10 s not announced again |
| **SITL** | **legacy**: `Cfg_Result 7 REJECTED_NOT_ECU`, `Att 0`, `ECUC.Proto 1`, fake ENERGYCFG count **0**, and no TM60/TM61 at all |
| **SITL** | **unconfirmed fallback**: `Cfg_Result 7`, `Att 0`, `ECUC.Proto 0` - while `ECUM` x243 shows the CAN side still decoding.  The approved Case D, for the TC as well as the TMs |
| **SITL** | **step 2c unchanged**: `stop-start` commanded the engine **1.154 s** (legacy) and **1.235 s** (ECU) after the Start burst, inside the 1.15-1.29 s band.  One `PMUE` `START_CMD` each, `Mode 1 OnCnt 10 StopAge 6189/6253 ms` |
| **SITL** | `PMUC` `CmdTx/RtrTx` **0.800** legacy and **0.801** ECU; TM1/TM3/TM60 all 9.66 Hz, TM2/TM5 9.99 Hz, TM50 5.01 Hz |
| **SITL** | gimbal 4242/3246/2287 feedback frames per axis across the stage 5 runs, equal on all three axes every time; SAR heartbeats throughout |
| **SITL** | **transaction traceability**: one run covering accept, busy, two consecutive identical-code refusals, retry and cancellation produces `ECUT` for all six arrivals and `ECUX` for all five transactions - `IN_PROGRESS att=1`, `OK att=1`, `REJECTED_RANGE att=0` twice with their own values, `IN_PROGRESS att=1` then `CANCELLED_MODE_CHANGE att=1` |
| **Lint** | `Tools/scripts/run_astyle.py --dry-run`, `flake8` on the three changed Python files |

**New records, no changed ones.**  `ECUT` logs every TC60 at ingress with its sender,
component and channel - including the ones refused for their source, which are the ones
somebody will be looking for afterwards.  `ECUX` writes one line per transaction state
change, carrying both the commanded values and the readbacks, so a failure is diagnosable
from the log alone and a statustext sent before a ground station attached is not the only
evidence.  It additionally writes one line per ACCEPTED OR REFUSED COMMAND whether or not
the verdict changed: driven by state change alone, two identical refusals in a row - the
same wrong value typed twice - would have left one record of two operator actions.
`ECUC` gained `CfgAcc` and `CfgBsy`.  `TM11`, `TM12`, `TM13`, `TM3`, `PMUC`,
`PMUE`, `ECUM` and `ECUE` are untouched.

**The fake ECU now applies ENERGYCFG** and answers with it - otherwise the readback
comparison would have nothing to compare against - and can be told which
`operation_mode` to report, because the ICD example payload says RUNNING and the ICD
forbids accepting the command in that state.  It is still not an EMS, a governor or a
fuel-consumption model.

**Limitations.**  `ENERGYCFG` has never been sent to an ECU.  The real device's acceptance
rules, its retained fuel quantity and its `GAS` rounding are all unverified, and
`initial_fail` bit `0x20` clearing on a successful fuel setting is untested - the FC does
not read that bit, so nothing here depends on it.  `MODESTS` remains a draft with no
layout version, which matters more now that `operation_mode` gates a transmitted command:
if the field order changes, the mode gate is reading the wrong byte.

---

## Firmware, 2026-11-16 - TM60 and TM61, the ECU status messages on the KGCS link - PMU-005a stage 4 (no version bump)

Stage 3 decoded MODESTS and ENERGYSTS into the flight log.  This puts them on the link, as
two new PNU-KAL messages, **without changing one byte of what a legacy aircraft transmits**.

| | TM60 | TM61 |
|---|---|---|
| Name | `SYS_ICD_FLCC_GCS_ECU_MODE_STATUS` | `SYS_ICD_FLCC_GCS_ECU_ENERGY_STATUS` |
| Id | **51060** | **51061** |
| Source | MODESTS `0x10000150` | ENERGYSTS `0x10000160`, plus `BATSTS.GAGE` |
| Payload | 12 B | 11 B base + 2 B extensions = 13 B |
| CRC_EXTRA | **0** | **115** |
| Rate | 10 Hz, from `send2gcs()` | 1 Hz, from the existing state-report branch |

**Raw, field for field.**  The ICD requires undefined `system_state`, `operation_mode`,
`ctrl_mode`, `ems_mode` and `start_gate` codes to be reported as received and never mapped
onto the nearest defined state, and `endurance`'s `0xFFFE` / `0xFFFF` sentinels override
their own scale - so nothing is converted in the FC and KGCS applies the scales.  This is
also the house style: TM1 and TM50 carry raw CAN integers with the factor in the field
description.

**The compatibility gate is `protocol_raw()`, deliberately not `protocol()`.**  The CAN
fallback is untouched - a device that has not answered VERSTS is still polled as an ECU -
but a MAVLink message is only transmitted once VERSTS has POSITIVELY confirmed software
2.00 or higher.  An old KGCS reports an error on an id it does not know; a CAN poll to a
device that ignores it costs nothing.  The flag is re-checked in the sender as well as at
the producer, because a late VERSTS switches the generation live and `send_message()` only
queues.

**`BATSTS.GAGE` is decoded for the first time.**  Bytes 6-7 have arrived at 10 Hz since the
beginning and been thrown away - "Battery GAGE - Not Used" - because no PNU-KAL message
carried a state of charge.  It is INT16 at 0.1 %/count and sign-extended, as the ICD
requires.  **No existing record gained a column for it**: it reaches KGCS only through
TM61, which exists only on a confirmed ECU, and stage 5 needs it because `ENERGYCFG.soc` is
verified against `GAGE` and nothing else.

**`Cfg_Result` and `Cfg_Attempts` are MAVLink2 extension fields**, so they sit outside
TM61's CRC_EXTRA.  Stage 4 leaves them at `NONE` / 0; stage 5 fills them.  A KGCS built
against stage 4 therefore cannot be invalidated by stage 5, and the generated C table
proves the mechanism - `{51061, 115, 11, 13}`, min length 11 and max 13.

| What | Result |
|---|---|
| **Build** | SITL, CubeOrangePlus (**1736444 B** text, +648 over stage 3), and SITL with `AP_PMUCAN_ECU_ENABLED=0` - the whole ECU feature is **2464 B** of SITL text and 32 B of BSS |
| **Build** | MAVLink generation completes for C (waf) and for Python (`mavgen`), 305 messages |
| **Unit test** | existing CRC_EXTRA re-derived before and after from generated bindings: **303 messages, zero changed, zero removed, two added**.  TC50 231 and TM50 7 as documented |
| **Unit test** | 10 CubeMars + 12 SAR gtests, 124 Python device tests |
| **SITL** | **ECU run**: TM60 291 records in 30 s (median interval **100.9 ms**), TM61 30 records (median **1012.0 ms**) |
| **SITL** | TM60 decoded `SSt 3, OMd 5, CMd 6, Alrt 0, EMd 3, Gate 0, IFl 0, RPMT 4300` - the ICD's own MODESTS example, field for field, on every one of the 291 |
| **SITL** | TM61 decoded `Tank 800, Batt 220, Endr 7200, Battery_SOC 1000` - the ICD's ENERGYSTS example plus the fake's 100.0 % GAGE |
| **SITL** | `Data_Valid` **3** on TM60 and **7** on TM61 throughout; `Cfg_Result` 0, `Cfg_Attempts` 0 |
| **SITL** | **legacy run**: TM60 and TM61 **0 records each**.  `ECUC.Proto` 1, `RtrTx` frozen at 2 - the two boot frames - and no `ECUM`/`ECUE` written |
| **SITL** | **unconfirmed fallback run** (`--pmu-ecu --pmu-no-versts`): TM60 and TM61 **0 records each**, while the CAN side kept decoding - `ECUC.Proto` **0**, `ECUM` x347, `ECUE` x35.  That is the approved Case D in one log |
| **SITL** | TM1 and TM3 at 9.68-9.69 Hz with ECU polling and 9.63 Hz without - TM60 shares their branch and displaces neither.  TM2 and TM5 9.96-10.01 Hz, TM50 4.98-5.00 Hz in all three runs |
| **SITL** | record schemas byte-compared against the legacy run: `TM11`, `TM12`, `TM13`, `TM3`, `PMUC`, `SARS`, `ECUC` identical, 346 records each where applicable |
| **SITL** | gimbal 3262/3261/3261, 3248 x3 and 3267 x3 feedback frames per axis across the three runs; SAR heartbeats in all three |
| **Lint** | `Tools/scripts/run_astyle.py --dry-run` |

**Measured and worth knowing.**  `Mode_Age` settles at **77-81 ms** and `Energy_Age` at
**956-982 ms**.  Both are honest: MODESTS is polled on phase 1 and TM60 published on phase 0
of the next window, and ENERGYSTS is polled on phase 3 of a 100-tick window published on
phase 0.  That is why TM61's freshness threshold is **2500 ms** - a 1000 ms threshold would
have flickered.  Publishing TM61 a few ticks after its own poll would cut `Energy_Age` to
about 20 ms at the same rate; not done, because it was not in the approved design.

**Limitations.**  Every ECU number still comes from a fake built from the ICD's examples, so
the decode is verified against the document and not against a device.  MODESTS carries no
layout version and is still under development.  `TM60`'s CRC_EXTRA is **0** - legal, and
ArduPilot looks messages up by id, but a tool that treats a zero from
`mavlink_get_crc_extra()` as "unknown message" would mis-handle it.

---

## Firmware, 2026-11-13 - MODESTS and ENERGYSTS, the two ECU-only messages - PMU-005a stage 3 (no version bump)

The first stage that adds a message rather than reinterpreting one.  `AP_PMUCAN_ECU`
polls MODESTS (`0x10000150`) at 10 Hz and ENERGYSTS (`0x10000160`) at 1 Hz, decodes both,
and writes them to the flight log.  Nothing in the FC acts on either: the ICD is explicit
that the ECU enforces its own modes and start permissions, so **no interlock was built on
`start_gate` or `initial_fail`** and none should be.

**Where the polls go.**  `AP_PMUCAN`'s five command/RTR slots fire on the EVEN phases of
each 10-tick window - `stride = (100/10)/5 = 2` - so phases 1, 3, 5, 7 and 9 have never
carried a frame.  MODESTS takes phase 1 of every window, ENERGYSTS phase 3 of every
hundredth tick.  Nothing can displace a legacy slot, which matters because
PNU-ISSUE(D7)'s interlock is calibrated on `engineonoffstate()` being reached at 10 Hz.

**Active only on the ECU generation**, fallback included.  `protocol()` is what is asked,
so a device that never answers VERSTS is polled as an ECU - the approved behaviour, and
the reason a legacy PMU can be asked for a message it has never heard of.  Measured: that
costs exactly **two frames at boot** before VERSTS arrives and selects legacy.

**Not a second backend.**  It is a member of `AP_PMUCAN`, driven by its `update()` and
its `handle_frame()`.  Backends are constructed before any CAN frame exists, so one could
never have been selected by generation; and a second backend claiming PMU ids would have
to be ordered against the first in the dispatch.

**What was deliberately kept separate**

| Kept apart | Why |
|---|---|
| ECU polls do not go through `pmucan_rtr()` | it increments PMUC's `RtrTx`/`RtrErr`, whose meaning is "the five legacy polls" at a rate a reader can predict from the ICD |
| ECU replies do not feed `_pmu_frames_seen` | the health bucket's input set is the five legacy status messages, fixed by PNU-ISSUE(D6).  They are polled on both generations, so PMU health means the same thing either way |
| Short ECU frames count in the ECU's own counter | `_short_frame_cnt` is PMUC's column for the legacy five |

**Three new records.**  `ECUM` at 10 Hz carries MODESTS, `ECUE` at 1 Hz carries
ENERGYSTS, both written only once a reply of that kind has been decoded - without that,
the fallback case would fill the log at 10 Hz with zeroes about a device that never
answered.  `ECUC` at 1 Hz carries the ECU link's own counters and, in `Proto`, **the
generation this backend selected** - written on BOTH generations.  That closes the gap
stage 1 left: the selection was announced by statustext only, so a flight with no GCS
attached kept no record of it.  `Proto` is the RAW latched value, so 0 means "nothing
identified itself and the ECU fallback is in use" and is distinct from a reported 2.

`AP_PMUCAN_ECU_ENABLED` (new `AP_PMUCAN_config.h`) compiles the whole thing out; with it
off the PMU backend is exactly V5.1.28.  SITL text cost with it on: **1328 bytes**.

**Verification**

| What | Result |
|---|---|
| MODESTS decode | `SSt` 3, `OMd` 5, `CMd` 6, `Alrt` 0, `EMd` 3, `Gate` 0, `IFl` 0, `RPMT` **4300** - the ICD's own example `53 06 00 03 00 00 CC 10`, field for field |
| ENERGYSTS decode | `Tank` **800** (8.00 L), `Batt` **220** (22.0 Ah), `Endr` **7200** s - the ICD example `20 03 DC 00 20 1C 00 00` |
| Poll rate, on the wire | MODESTS median **100.79 ms**, ENERGYSTS median **1012.89 ms**, kernel timestamps on vcan0 |
| Poll phase, on the wire | MODESTS lands a median **9.61 ms** after the previous legacy poll - one tick, the free odd phase |
| Legacy cadence, same capture | 100.52 - 100.79 ms per id with ECU polling, 100.52 - 101.05 ms in a legacy control run on the same binary - unchanged |
| ECU poll DLC | **8** for both ids, as ICD V2.0 requires of ECU RTR |
| Legacy run | **no `ECUM` and no `ECUE` records at all**; `ECUC` `Proto` 1 with `RtrTx` frozen at **2** - the two boot frames before VERSTS answered |
| ECU-fallback run (`--pmu-no-versts`) | `Proto` **0**, polls continue at 10.77 Hz, both records decoded |
| Legacy device polled as an ECU | `RtrTx` +248 over 23 s, `ModeRx`/`EnrgRx` **0**, `Short` **0**, no `ECUM`/`ECUE` written, no errors.  The fake ignores the unknown ids, as the ECU draft says the ECU does |
| Step 2c | start commanded **1.185 s** (legacy) and **1.176 s** (ECU) after the burst began, inside the 1.15 - 1.29 s band |
| `PMUE` | one record per scenario: `START_CMD`, `Mode` 1, `OnCnt` 10, `StopAge` 6229/6225 ms |
| Record schemas | `TM11`, `TM12`, `TM13`, `TM3`, `PMUC`, `PMUE` format strings and field lists compared against a stage 2 log - identical |
| PMUC ratio | `CmdTx`/`RtrTx` **0.801** with ECU polling and **0.801** without, so the command rotation is untouched |
| Gimbal and SAR | 1786/1785/1785 feedback frames per axis and 22 SAR heartbeats in the ECU run, unchanged |
| Build | CubeOrangePlus and SITL, and SITL again with `AP_PMUCAN_ECU_ENABLED 0` |
| Tests and lint | 10 CubeMars + 12 SAR gtests, 124 Python device tests, `run_astyle.py --dry-run` |

**Known Limitations**

- Every ECU number above comes from a fake built from the ICD's own examples, so the
  decode is verified against the document, not against a device.  No ECU hardware exists.
- MODESTS is under development and its frame carries no layout version, so the field
  order must be re-validated against a real capture before this decoder is trusted.
- The ECU data reaches the flight log only.  KGCS sees none of it until stage 4.

---

## Bench, 2026-11-13 - the legacy PMU answers VERSTS v1.00 and its AUX2STS reserved byte is zero

Both bench items opened by stage 2 were checked on the real legacy PMU, and both came back
as stages 1 and 2 assume.  **Bench** evidence, on hardware, no firmware change.

| Question | Result |
|---|---|
| Does the real legacy PMU answer VERSTS `0x10000140`? | **Yes**, and it reports **v1.00** |
| AUX2STS `0x10000130` byte 3, the V1.05 reserved byte | **Zero** |

**What each answer settles.**

- The device replies to the slot 4 poll that has always been there, so a real aircraft
  selects `PROTO_LEGACY_PMU` within a second of boot.  The `ECU_V2` fallback is **not**
  the normal path on this hardware - it is what happens to a device that stays silent,
  which is what it was designed for.
- The reserved byte is zero, so a UINT24 decode and a UINT32 decode of the same legacy
  frame agree.  The residual risk recorded against stage 2 - a silent legacy PMU with a
  non-zero `RSV` byte - has no instance here, and it needed both halves to be true.

**The stage 2 branch is kept.**  A common UINT32 decoder would now be defensible for this
unit, but the one ternary stays: it decodes what each generation's ICD actually defines,
and V1.05 still leaves the byte undefined for any other unit.  No code changed as a result
of this bench run.

---

## Firmware, 2026-11-13 - HOURCNT is as wide as the device that sent it - PMU-005a stage 2 (no version bump)

The first consumer of stage 1's protocol selection, and the whole of it is one memcpy
length.  The legacy PMU sends a UINT24 in AUX2STS bytes 0-2 and leaves byte 3 reserved;
the ECU sends a UINT32 and byte 3 is the top of the count.

```
    memcpy(&uint32_temp, &can_rxframe.data[0],
           (protocol() == PROTO_ECU_V2) ? 4U : 3U);
```

Nothing else moves.  Both generations count SECONDS, both land in the same `uint32`, and
every consumer downstream was already 32 bits wide - `PMU_Status.Engine_Hour_Count`, TM1's
`Engine_Hour_Count` and `TM11`'s `HOURCNT`.  **No MAVLink or DataFlash schema changed**,
which is what makes this a one-line change rather than a protocol change.

`protocol()` is what is asked, so the ECU width is used for the UNKNOWN fallback too, as
decided.  There is deliberately **no version-confirmation flag and no byte-3 warning**:
the residual case - a legacy PMU that never answers VERSTS *and* puts something non-zero
in its reserved byte - is a bench item, not something this code guesses at.

**Why no capture settles it.** The old decoder read three bytes, so byte 3 has never been
read, stored or logged by this firmware.  No dataflash log from any bench session,
including the real-hardware run of 2026-10-19, can contain evidence about that byte even
in principle, and the fake's zero is our own construction from the ICD rather than
evidence about the device.  Two bench items now carry the question - see `PMU-005a`.

**Verification**

| What | Result |
|---|---|
| Legacy fake, engine stopped | `HOURCNT` **0** across 167 records - byte 3 ignored, unchanged from V5.1.28 |
| ECU fake, engine stopped | `HOURCNT` **16777216** = 2^24 exactly, the fake's `ECU_HOURCNT_BASE`. The same frame read **0** before this change |
| ECU fake, no VERSTS - the fallback | `HOURCNT` **16777216**, so the fallback decodes 32 bits as decided |
| Legacy fake, engine running | 0 -> **15** over 18.6 s of log |
| ECU fake, engine running | 16777216 -> **16777231**, the same +15 s - the low bytes behave identically in both widths |
| Step 2c | start commanded **1.124 s** (legacy) and **1.219 s** (ECU) after the burst began, inside the 1.15-1.29 s band measured in stage 1 |
| `PMUE` | exactly one record for the scenario: `START_CMD`, `Mode` 1, `OnCnt` 10, `StopAge` 6290 ms - the same shape V5.1.28 measured |
| Record schemas | `TM11`, `TM12`, `TM13`, `TM3`, `PMUC`, `PMUE` field lists identical to V5.1.28, verified field by field from the log |
| Tests and lint | 10 CubeMars + 12 SAR gtests, 124 Python device tests, `run_astyle.py --dry-run` |

**Known Limitations**

- The ECU-width result is measured against a fake built from the ICD.  No ECU hardware
  exists, and the 2^24 offset is a test construction, not an ECU behaviour.
- A legacy PMU that never answers VERSTS runs on the ECU width.  Whether that matters
  depends on a byte nobody has ever observed - both bench items below.

---

## Firmware, 2026-11-13 - the PMU says which generation it is - PMU-005a stage 1 (no version bump)

`AP_PMUCAN` now decides from VERSTS whether it is talking to a legacy PMU or to an ECU.
**Nothing acts on the decision yet** - stages 2 and 3 are the consumers - so this changes
no decoding, no transmission and no timing.  What it adds is the selection, and two
messages that say what was selected.

**How the generation is chosen**

| State | Means | Reached when |
|---|---|---|
| `PROTO_UNKNOWN` | no valid VERSTS yet | boot, and any device that never answers VERSTS |
| `PROTO_LEGACY_PMU` | VERSTS reported below 2.0 | first valid reply with major < 2 |
| `PROTO_ECU_V2` | VERSTS reported 2.0 or higher | first valid reply with major >= 2 |

`protocol()` applies the approved fallback in one place: while `UNKNOWN` it reads
`ECU_V2`, so **a device that never identifies itself is treated as the newer one**.
`protocol_identified()` separates "VERSTS said ECU" from "nothing said anything".

- **VERSTS is the only discriminator.**  The bit rate is not one - both generations
  configure it - and nothing here looks at it.
- **MJ and MN are packed BCD**, so a byte whose nibbles are not both 0-9 is not a version
  and is ignored rather than converted into a plausible number.  That is the only filter:
  there is deliberately **no sample hysteresis**, so the first valid reply selects and
  every later one re-evaluates.
- **A late reply switches live.**  A legacy device that answers VERSTS after the fallback
  has been assumed moves the FC to `LEGACY_PMU` without a reboot, and **without touching
  `_engineonoffmode`, either step 2c counter or either interlock window** - both
  generations send `ENGONOFF` with the same id and the same payload, so the engine state
  means the same thing on both sides of a switch.
- **No new polling.**  Slot 4 of the existing rotation already polls VERSTS at 10 Hz and
  still does; "identify once" means the decision latches, not that the frames stop.  The
  late-switch path is free because of it.

**The missing-VERSTS warning, and when it stays quiet**

`PMU: no VERSTS, assuming ECU V2.0` at 1 Hz, gated on `PMUCAN_Fail_Status == CONNECTED` -
the health this backend already maintains, so there is no second monitor to keep in step
with the first.  That gate keeps it silent in the two cases it has nothing to say about:
**an aircraft flying with no PMU fitted**, a supported configuration where the status
stays `CONNECTION_FAILURE` all flight, and **a PMU that has stopped answering**, where the
lost link already has its own report.  It stops on the first valid version.

**One defect, found by measuring rather than by reading**

The first version announced the selection from `note_versts()`, inside the decode.  That
put the line on the bus within ~100 ms of boot and **it was never seen**: measured, zero
occurrences in the statustext tap on both a legacy and an ECU run, while every other PMU
message arrived.  It is the same loss `AP_PNU_CAN::report_startup()` was fixed for on the
bench 2026-10-19 - a one-shot statustext sent before any GCS has attached is dropped, and
being one-shot it never comes back.  The announcement now waits for
`GCS_MAVLINK::active_channel_mask() != 0` in the 1 Hz slot, with no upper bound, and is
re-armed by every change so a live switch announces itself too.

**Verification**

| What | Result |
|---|---|
| Legacy fake | `PMU: legacy protocol, v1.00`, once, at 1.013 s |
| ECU fake | `PMU: ECU V2.0 protocol, v2.00`, once, at 1.059 s |
| Fake answering everything but VERSTS | fallback taken, **11 warnings in 11.5 s**, intervals 1.003-1.160 s |
| A late legacy VERSTS at 12.5 s | `PMU: legacy protocol, v1.00` and the warning **stops dead** - none after |
| `PNU_OPTS=6`, no PMU backend | **zero** protocol or VERSTS messages; driver reports "no PMU" |
| PMU goes silent mid-run | last warning 5.238 s, `[PMU] Communication Error` 6.255 s, **none after** |
| VERSTS polling unchanged | sniffed on `vcan0`: all five status RTRs at **9.50 Hz**, VERSTS among them, no new ids |
| No engine command during selection or switching | **0** `ENGONOFF` frames on the wire and **0** `PMUE` records across the fallback and the live switch; `TM3` `EGOF` never left 0 |
| Step 2c duration, three protocol states | legacy **1.198 / 1.254 / 1.172 s**, ECU **1.208 / 1.150 / 1.292 s**, fallback **1.254 s** - one 1.803 s outlier in a batch of three back-to-back runs, bracketed by in-band results on both sides, so run-to-run and not a mode effect |
| Existing records | `TM11`/`TM12`/`TM13`/`TM3` at 9.7 Hz, `PMUC` at 1 Hz, formats unchanged; `PMUC` `RxSts` 835 against `RtrTx` 950 made the 115 refused VERSTS polls visible in the log on its own |
| Gimbal and SAR | unchanged - MIT mode, 50 Hz feedback per axis, 0 wrong-mode frames; SAR heartbeats nominal; no internal errors in any run |
| Tests and lint | 10 CubeMars + 12 SAR gtests, 124 Python device tests, `run_astyle.py --dry-run`, `flake8` |

**Tools**

`fake_pmu.py --no-versts` and the console's `versts on|off`, plumbed through
`run_all3.sh --pmu-no-versts`.  Not a failure anyone has seen - it exists so the fallback
and the live switch can be exercised, and it is the only way to produce a device that
answers four status ids and refuses the fifth.

**Known Limitations**

- **The generation is not in the flight log.**  It is a statustext and nothing else, so a
  flight with no GCS attached keeps no record of which generation was selected - the very
  gap V5.1.25 closed for the telemetry records.  The natural home is stage 3's ECU record;
  until then this is a statustext-only fact.
- Without hysteresis, a single corrupted-but-valid-BCD VERSTS flips the generation and
  announces it.  Accepted deliberately; DLC 8 and nibble validation are the only filters.
- The `UNKNOWN` to `ECU_V2` fallback is not yet observable in behaviour, because nothing
  consumes `protocol()` until stage 2.
- No ECU hardware.  Every result above is SITL against a fake built from the ICD.

---

## Tools, 2026-11-13 - an ECU V2.0 mode for the fake PMU (no version bump)

`PMU-005a` stage 0.  No firmware change: the FC still speaks V1.05 only, and this is the
device it will be tested against when it does not.

**Changes**

- `pmu_frames.py` gains the ECU V2.0 ids (`MODESTS 0x10000150`, `ENERGYSTS 0x10000160`,
  `ENERGYCFG 0x10000050`), a `build_ecu()` that overrides two of the five legacy replies
  and answers the two new ones, and `decode_energycfg()`.  `BATSTS`, `ENGSTS` and
  `AUX1STS` are reached through the legacy builders rather than copied - they are
  byte-identical on both generations, and a test asserts it.
- `fake_pmu.py --ecu`, and `run_all3.sh --pmu-ecu`.  **A protocol mode, not a second
  engine model.**  The engine, generator and battery behave exactly as in legacy mode;
  stage 0 verifies encoding and decoding, so an ECU operating-mode machine, a governor,
  an EMS or a fuel model here would be invention rather than a test vector.
- `MODESTS` and `ENERGYSTS` answer with the ICD's own example payloads, verbatim.
  `ENERGYCFG` is decoded and reported but **not applied**: its acceptance rules and its
  persistence belong to the real ECU.
- `AUX2STS` HOURCNT becomes UINT32, offset by `ECU_HOURCNT_BASE` = 2^24 so that **byte 3
  is never zero**.  That is the whole point of the offset: a decoder still reading 24 bits
  reports the plain running time, a correct one reports base + running time, and no run
  can confuse the two.  Stage 2 is the firmware half of this.
- The fake prints which protocol it is speaking at startup and in every `status` line.

**Verification**

| What | How |
|---|---|
| 40 tests in `test_fake_pmu.py`, 124 across the directory, all passing | Unit test |
| `MODESTS` `53 06 00 03 00 00 CC 10` decodes to ENGINE_RUN/RUNNING, EMS, NONE, CHARGE, 0, 0, 4300 rpm | Unit test |
| `ENERGYSTS` `20 03 DC 00 20 1C 00 00` decodes to 8.00 L, 22.0 Ah, 7200 s | Unit test |
| `VERSTS` in `--ecu` equals the ICD's example reply byte for byte, and decodes to 2.00 | Unit test |
| HOURCNT: 3600 s reads as 3600 at 24 bits and as 2^24 + 3600 at 32 bits, from the same frame | Unit test |
| `ENERGYCFG` DLC 8 decoded (the ICD's example: 8.00 L, 6.50 L, 22.0 Ah, 95.0%), DLC 4 rejected, ignored entirely in legacy mode, never counted as a legacy command, never acknowledged | Unit test |
| 30 s SITL run against `--pmu-ecu`: 1477 RTRs, 1477 answered | SITL |
| The FC already receives what stage 1 will act on: `TM12` `MJ`/`MN` read **0x02 / 0x00** and `TM11` `DATE` reads **0x20261201**, against 0x01 / 0x00 and 0x20261029 on the legacy fake | SITL |
| **Step 2c unaffected by the protocol mode**: `stop-start` commanded the engine **1.134 s** after the Start burst began against the ECU fake and **1.143 s** against the legacy one, a 9 ms difference against a 10 ms tick | SITL |
| Same scenario, same traffic: 1024 RTRs / 821 commands in ECU mode against 1027 / 822 in legacy, over the same 21 s | SITL |
| `flake8` clean on all four changed files; `bash -n` on the runner | Build |

**Known Limitations**

- The fixed MODESTS and ENERGYSTS payloads never change.  Nothing here models an ECU
  changing mode, and no test that needs a *sequence* of ECU states can be written against
  this fake until one is added deliberately.
- `ENERGYCFG` is not applied, so there is nothing to read back.  Stage 5 will need more
  than this.
- No ECU hardware exists.  A fake that satisfies the ICD proves the ICD was read
  correctly, not that a real ECU behaves this way.

---

## Documents, 2026-11-12 - `PMU CAN Comm Protocol.md` V2.0, the ECU message set (no version bump)

**No firmware change.** `AP_PMUCAN` still speaks the Version 1.05 message set only; nothing
in the tree decodes `0x10000150`, `0x10000160` or sends `0x10000050`. This entry records a
specification revision and the decisions taken while making it.

**Changes**

- The ICD now covers the **second-generation PMU (ECU), software 2.00+** alongside the
  legacy PMU: three new messages - **ENERGYCFG `0x10000050`** (tank/fuel/battery/soc, DLC 8,
  the first command that is not a UINT32 CMD), **MODESTS `0x10000150`** (operating modes,
  RPM target, start gate) and **ENERGYSTS `0x10000160`** (tank, battery, endurance) - plus
  ECU behaviour for the five existing commands and the existing status fields. Source:
  `ECU_CAN_Protocol_r2.pdf`, draft for review dated 2026-11-12, **which is not stored in
  this repository**.
- **Two compatibility classes, keyed on `VERSTS`.** Below 2.0 gets the legacy messages and
  legacy behaviour; 2.0 or higher enables the new set. An unanswered or undecodable `VERSTS`
  counts as below 2.0. Backward compatibility is retained in every case.

**Decisions recorded 2026-11-12**

| Decision | What it means for the FC |
|---|---|
| `ENGONOFF` Start and Stop are each sent **once on change**; the draft's 500 ms Stop repeat is not adopted | **Nothing to do** - `engineonoffstate()` already sends only on a committed transition and retries only a failed send. V5.1.28's `PMUC` measured it: `CmdTx`/`RtrTx` = 0.800 exactly, four of five slots carrying a command |
| `ENGCHK` `CMD = 0` opens, `CMD = 1` closes; the ECU's `choke_setpoint < 50%` rule behind `PSTS` bit 3 is descriptive | No Host setpoint calculation, no extra polarity validation |
| `ENERGYSTS.endurance` is displayed as encoded, `0xFFFF` as **Unknown** | No Host pre-flight endurance estimate; a separate feature may be considered later |
| `PSTS` bit 9 is a maintenance indication, checked pre-flight, cleared through the ECU's own UART service shell | No CAN clearing command, no counter reset from the FC |
| The CAN bit rate is **configured per bus**, not tied to a protocol version | The 1 Mbps bus stays as it is; the generation is read from `VERSTS`, never inferred from the rate |
| `AUX1STS.GCMD` follows its declared **0.1 %/count** scale - raw 100 is 10.0%, and it is **not** a numeric copy of the `BATCTRL` command | `CMD = 10` reads back as raw 100; convert, never compare |
| `MODESTS` and `MODESTS.initial_fail` are **informational while under development** | The ECU enforces its own modes and start permissions; no new FC interlock is built on them |
| `ENERGYCFG.fuel` is the **current total measured tank quantity**, encoded `round(litres * 100)` | The protocol has no incremental fuel addition; the earlier `GAS * tank / 100 + litres_added` rule, which mixed raw counts with litres, is gone |

**Verification**

- All seven ECU encoding examples re-checked arithmetically against the field tables -
  `MODESTS` `53 06 00 03 00 00 CC 10` decodes to ENGINE_RUN/RUNNING, EMS, NONE, CHARGE, 0, 0,
  4300 rpm; `ENERGYSTS` `20 03 DC 00 20 1C 00 00` to 8.00 L, 22.0 Ah, 7200 s; `BATSTS` GAGE
  `0x0348` to 84.0%, which is what settles the `GCMD` scale question.
- Document only: ASCII-only, table structure unchanged (248 rows), Version 2.0 / Draft /
  2026-11-11 and the two-row revision history untouched, no firmware edit.

**Known Limitations**

- **No ECU hardware exists on this project**, and the source draft has not been verified
  against a device by anyone. Nothing here is implemented or tested.
- Three questions remain for the ECU author - a reliable completed-stop indication, whether
  `GCMD` reports the requested or the clamped setpoint, and the undefined `MODESTS` codes -
  and the `MODESTS` layout carries no version marker. See `PMU-005`.

---

## V5.1.28 - the PMU says what it decided and what it sent

Two dataflash records, both written from the driver thread, neither changing any
behaviour. Between them they answer the two questions a bench session asks that the log
could not previously answer: *why did the engine not start*, and *is the CAN link to the
PMU actually working*.

### 1. `PMUE` - what the step 2c interlock decided

`TC1` already logs every command as it arrives and `TM3` logs the state the FC committed
to. Neither shows the reasoning in between: how far a Start attempt got before it was
abandoned, which of the two `PNU-ISSUE(D7)` guards refused it, how old the preceding Stop
was when guard 2 measured it, or whether the `ENGONOFF` that was supposed to carry the
decision actually went out. Until now that lived only in a statustext - rate limited to
one per 3 s and clamped to 999 s to fit MAVLink - so with no ground station attached it
lived nowhere at all.

| Field | Meaning |
|---|---|
| `TimeUS` | microseconds since boot |
| `Mode` | the engine state the FC holds **after** this event: 0 OFF, 1 ON |
| `OnCnt` | `_engineoncnt` as it stood **before** the event reset it |
| `OffCnt` | `_engineoffcnt`, likewise |
| `Armed` | 1 once a valid Stop pair has ever been seen this boot |
| `StopAge` | ms between the last valid Stop pair and the instant **this attempt began** - the quantity guard 2 tests - or -1 when `Armed` is 0 or the event is not a Start decision |
| `Evt` | the event code below |

| `Evt` | Name | Meaning |
|---|---|---|
| 1 | `START_CMD` | OFF to ON committed; `ENGONOFF(1)` reached the bus |
| 2 | `STOP_CMD` | ON to OFF committed; `ENGONOFF(0)` reached the bus |
| 3 | `START_NO_STOP` | Start refused by guard 2: no Stop has ever been seen |
| 4 | `START_STALE_STOP` | Start refused by guard 2: the last Stop is older than `PMUCAN_STOP_WINDOW_MS` |
| 5 | `TC1_STALE` | guard 1: TC1 went stale and abandoned an attempt in progress |
| 6 | `START_TX_FAIL` | `ENGONOFF(1)` could not be sent; still OFF, retrying |
| 7 | `STOP_TX_FAIL` | `ENGONOFF(0)` could not be sent; still ON, retrying |

Codes are **append-only**: they are written into flight logs, so none is ever renumbered
or reused.

**Event driven, and every event is bounded.** `TC1_STALE` is written only when a counter
was non-zero - staleness is true on every tick from the end of a burst until the next TC1,
so the unconditional form would write at 10 Hz for the rest of the flight, and after the
first reset there is nothing left to report. The two refusals are self-limiting, because
each costs ten ticks of counting beforehand; measured at 0.9 Hz over a deliberately
prolonged refusal. They are logged **outside** the existing statustext rate limiter on
purpose: that limiter protects the link, and the flight log should not be thinned by it.
Only the two transmit failures can repeat per tick, since a failed send deliberately
leaves the counter at its threshold to retry, and they get a 1 Hz limiter of their own.

**Measured across all five step 2c scenarios: 7 records for the whole suite.**

| `t` | `Mode` | `OnCnt` | `Armed` | `StopAge` | `Evt` | scenario |
|---|---|---|---|---|---|---|
| 11.5 | 0 | 10 | 0 | -1 | `START_NO_STOP` | `start-only` refused |
| 12.2 | 0 | 6 | 0 | -1 | `TC1_STALE` | its burst then ended |
| 27.7 | 1 | 10 | 1 | 6276 | `START_CMD` | `stop-start` - the Stop was 6.3 s earlier |
| 36.1 | 0 | 0 | 1 | -1 | `STOP_CMD` | `stop` |
| 51.7 | 0 | 5 | 1 | -1 | `TC1_STALE` | **`cut-start` - the defect step 2c exists to refuse, in a log for the first time** |
| 75.1 | 0 | 10 | 1 | 14241 | `START_STALE_STOP` | `late-start`, exact rather than clamped |
| 75.8 | 0 | 6 | 1 | -1 | `TC1_STALE` | its burst then ended |

### 2. `PMUC` - the communication counters, closing `PMU-003`

`_handleFrame_cnt`, `_rtr_tx_cnt`, `_cmd_tx_cnt`, `_rtr_tx_err` and `_cmd_tx_err` were
incremented and never read anywhere in the tree. `PMU-003` asked for one of two answers,
surface them or delete them; this is the first.

| Field | Counter | Meaning |
|---|---|---|
| `RxSts` | `_handleFrame_cnt` | PMU status frames parsed, one of the five ids |
| `RtrTx` | `_rtr_tx_cnt` | RTR polls that reached the interface |
| `RtrErr` | `_rtr_tx_err` | RTR polls that did not |
| `CmdTx` | `_cmd_tx_cnt` | command frames that reached the interface |
| `CmdErr` | `_cmd_tx_err` | command frames that did not |
| `Short` | `_short_frame_cnt` | PMU status frames dropped for a DLC below the ICD's 8 |

`Short` was deliberately left out of `PMU-003` because it already had a reader - a
rate-limited statustext - but a statustext nobody is attached to receive is not a record,
which is the same lesson V5.1.25 learned about `TM11`-`TM13`.

Cumulative totals at 1 Hz. Cumulative because a per-interval count would hide whatever
happened while the log was not open and would turn a dropped record into a lost event;
the quantity anyone wants is a difference between two records, and the rate only decides
how finely a loss can be placed in time.

**These are the PMU backend's counters alone.** `AP_PNU_CAN` keeps its own driver-wide set
- short frames from any backend, send failures with the last interface result, unclaimed
frames - and those describe the shared bus, not the PMU. A record mixing the two could not
be read without knowing which layer each column came from.

Measured over 34 s at `PNU_OPTS` 7:

| | Measured | Expected |
|---|---|---|
| record rate | **1.000 Hz** | 1 Hz |
| `RxSts`, `RtrTx` | 48.75 /s each | one status frame parsed per RTR sent, 5 ids at ~9.75 Hz |
| `CmdTx` / `RtrTx` | **0.800** | four of five slots carry a command; `ENGONOFF` only on a transition |
| `Short` after 8 injected short frames | **8** | 8, against 2 statustexts |
| totals vs the fake PMU's own counts | within 0.6 s of traffic | the gap between its last status line and teardown |

### Verification

| What | How |
|---|---|
| All five step 2c scenarios give the same verdicts; Start interlock 1.358 s, Stop 1.151 s | SITL |
| `PMUE` codes, timestamps, counters and refusal reasons correct in every scenario | SITL |
| 199 consecutive failing `ENGONOFF` ticks produce **19** `PMUE` records and `Mode` stays 0 | SITL |
| `PMUC` `CmdErr` catches all **190** failed sends while `PMUE` logs 19 - the two records' division of labour | SITL |
| Eight injected malformed PMU status frames give `Short` 0 to 5 to 8 | SITL |
| `PMUC` written at 1.000 Hz with **no GCS attached**; `PMUE` writes nothing, correctly, since no TC1 can arrive | SITL |
| `TM11`/`TM12`/`TM13`/`TM3` 9.97-10.00 Hz, `SARS` 0.99, `TC_R` 10.00, 0 duplicates at `PNU_OPTS` 1, 3 and 7 | SITL |
| Scheduler unchanged: 20 long loops and 3332 us max, identical to V5.1.27; no internal errors; every run ran to its full duration | SITL |
| PMU RTR 9.56-9.61 Hz per id, gimbal 90.8 Hz per axis, against 9.69-9.73 and 91.7 on V5.1.27 | SITL |
| Gimbal homing 60.6 / 60.6 / 40.5, midpoints -0.1; fault latching and feedback loss unchanged | SITL |
| SAR Start, 165 bundles 0 drop, heartbeat loss and resume, Stop; `TM50` 1 to 3 to 0 | SITL |
| 10 CubeMars gtests and five Python device suites pass | Unit test |
| Default SITL build, `--disable-Camera`, `AP_PMUCAN.cpp` with `HAL_LOGGING_ENABLED` forced to 0, `run_astyle.py --dry-run` | Build |

### Locking, because this writes from inside the CAN semaphore

Both records are written from `update()`, which `tx_spin()` calls while holding
`AP_PNU_CAN::_sem` - where `log_status()` has written `TM11`-`TM13` and `TM3` since
V5.1.25. That is safe and stays safe only because `AP_Logger::Write()` is non-critical and
therefore **drops rather than waits** when the buffer is low
(`AP_Logger_File::_WritePrioritisedBlock`), and because the two locks it takes on the way -
`log_write_fmts_sem` and the backend's buffer semaphore - are short and are held by nothing
that then wants the CAN driver's semaphore. Nothing added here may be allowed to wait: the
vehicle thread blocks on that semaphore, and in SITL the vehicle thread is also what
advances the clock a wait would be waiting for.

### Not verified: no hardware, and two paths SITL cannot reach

`RtrErr`, `CmdErr` and the two `PMUE` transmit-failure codes **cannot occur in SITL at
all**: `AP_HAL_SITL`'s `CANIface::send()` returns the base class's unconditional `1`
(`AP_HAL/CANIface.cpp:103`). They were exercised by forcing `ENGONOFF` to fail in a
temporary build that was removed before commit. On ChibiOS `send()` returns 0 for a full
queue and negative for an interface error, so both are reachable on the target - and
neither has ever been seen move on real hardware.

`PMUE` helps diagnose the engine interlock. It does **not** measure the driver loop
interval and it does not observe the bus, so `PMU-004`'s hardware verification is untouched
by it and still requires direct timing measurement.

---

## V5.1.27 - the gimbal slew limiter measures its own interval

`AP_PNUGimbal_Backend::advance_commanded()` computed its per-tick step as
`_slew_rate_rads / AP_PNU_CAN_LOOP_HZ` - a constant, not the interval that had actually
elapsed. That is the step `CAN_Dn_PNU_SLEW` means only if the driver thread really
achieves the nominal rate. Before 5.1.26 it did not, and the realised limit was 0.70 to
0.72 of the parameter; 5.1.26 made the arithmetic accidentally right rather than right,
and any later change to the loop rate - or any run of missed ticks - would have broken it
again with no symptom beyond a payload moving at the wrong speed. `PNUCAN-001`.

The step is now `_slew_rate_rads` multiplied by the interval measured between successive
calls, with two bounds: the first call after entering `RUN` has nothing to measure from
and uses the nominal period, and a measured interval is clamped to five nominal periods
so a stalled thread cannot repay its lateness in one command step. Clamping makes the
mount lag its target after a stall, which is the safe direction to be wrong in. No
parameter, protocol, control mode, mechanical limit, homing rule or state transition
changes.

### Measured in SITL, `CAN_D1_PNU_OPTS` 7, `CAN_D1_PNU_SLEW` 45 deg/s

Per tick, from a temporary log record written inside `advance_commanded()` and removed
before commit, with the mount driven by scripted 50 degree traverses:

| | V5.1.26 | V5.1.27 |
|---|---|---|
| step while slew limited | **0.4500 deg, always** | the rate times the measured interval |
| realised rate on a limited tick | **25.7 to 180.1 deg/s** | **45.00 deg/s** (mean 44.84, median 45.00) |
| steps above `CAN_Dn_PNU_SLEW` x interval | the interval is not used | **0 of 3238 ticks** |
| longest interval, and its step | 115.8 ms -> 0.4500 deg | 1.316 s -> **2.2500 deg**, exactly the clamp |
| zero-length interval, and its step | 12 to 16 per run, harmless - the step did not depend on it | 58 ticks -> **0.000000 deg** |

The V5.1.26 column is the gimbal's own startup convergence, 81 to 83 slew-limited ticks
in each of three runs; that build could not be driven further, for the reason in
*Measurement artifact* below. 180.1 deg/s is four times the parameter, and it is simply
what a fixed 0.45 degree step does when the tick it lands on was 2.5 ms long.

Per traverse, from the CAN bus itself with no instrumentation in either build, measured
over the middle 80 per cent of each 50 degree move so that neither the command instant
nor the arrival settles into the number:

| | roll | pitch | yaw |
|---|---|---|---|
| V5.1.26 | 96.6 % of `PNU_SLEW` | 96.3 % | 96.3 % |
| V5.1.27 | 98.4 % | 100.2 % | 97.5 % |

### A defect in the first version of this fix, found by measuring and fixed before commit

The first attempt guarded the limiter with `if (max_step_rad > 0.0f)`, which was correct
while the step came from a constant: the only way to reach zero was `CAN_Dn_PNU_SLEW = 0`,
meaning no limit. Once the step came from a measured interval, **a zero-length interval
reached the same branch and meant the opposite thing**, and the target went through
unlimited. SITL hands out the same `micros()` twice when a tick overruns, so this was not
theoretical: on the bus, that build commanded up to **1038 deg/s** on roll, 23 times the
parameter, on 5 ticks of a 33 second run. The two cases are now distinct - `slew_limited`
asks whether the limit exists, `max_step_rad` says how big it is - and the committed build
shows 58 zero-length intervals producing a 0.000000 degree step.

### Measurement artifact, for the next person who instruments this

The measurement build of **V5.1.26** deadlocked SITL at the first `DO_MOUNT_CONTROL`,
reproducibly, 4 runs out of 4; the measurement build of V5.1.27 did not, and neither clean
build ever did. The cause was not found. `tx_spin()` holds `_sem` across every backend
`update()`, and in SITL the vehicle thread both wants that semaphore and is what advances
the simulated clock, so anything in a backend that waits for time while holding it will
hang the simulator - a separate attempt to inject a real 1.3 s stall there hung SITL
immediately and for exactly that reason. The long-interval figures above therefore come
from moving the stored timestamp back by 1.3 s rather than from sleeping.

### Deliberately not changed

- the fixed-rate CAN driver loop from 5.1.26;
- `CAN_Dn_PNU_SLEW` semantics, its default, and every other parameter;
- the mechanical limits, the operating margin and the axis direction handling;
- homing, in any respect, and every state-machine transition;
- the CAN protocols, the motor control modes and the message formats.

### Verification

| What | How |
|---|---|
| Realised slew rate 45.00 deg/s on every limited tick, 0 steps over the limit in 3238 | SITL |
| A 1.3 s interval produces one 2.2500 deg step and no catch-up, three times | SITL |
| A zero-length interval produces a 0.000000 deg step, 58 times | SITL |
| Intervals over 50 ms clamped, 11 times in one run - 8 natural, to 139 ms, and the 3 synthetic ones | SITL |
| Homing identical: 60.6 / 60.6 / 40.5 deg, midpoints -0.1, `HOMING` -> `ALIGN` 39.887 s, `ALIGN` -> `RUN` 39.899 s | SITL |
| Fault injection, fault latching, feedback loss at 0.51 s and resume, all unchanged | SITL |
| PMU RTR 9.59 Hz per id and gimbal 89.33 Hz per axis, against 9.61 and 89.30 on V5.1.26 | SITL |
| All five step 2c cases give the same verdicts; Start interlock 1.280 s, Stop 1.169 s | SITL |
| `TM11`/`TM12`/`TM13`/`TM3` 10.00 Hz, `SARS` 0.99 Hz, `TC_R` 10.00 Hz, 0 duplicates, at `PNU_OPTS` 1, 3 and 7 | SITL |
| 10 CubeMars codec gtests and 23 fake-gimbal tests pass | Unit test |
| Default SITL build, `--disable-Camera` build, `run_astyle.py --dry-run` | Build |

### Not verified: no hardware

No CubeMars motor has ever been connected to this firmware. Everything above is SITL,
against a fake whose joint is massless and whose feedback trigger is an assumption rather
than a measurement. `PNUCAN-001` stays open as implemented and SITL-verified, pending the
first bench session, which must measure the realised slew rate at the motor, confirm that
45 deg/s is a sane default for this payload, and check that a clamped step after a stall
does not upset the drive.

---

## V5.1.26 - the CAN driver loop keeps time

Two defects, both found while preparing the `PMU-004` impact analysis, both reproduced in
SITL before being touched.

### 1. `AP_PNU_CAN::loop()` was a fixed delay, not a fixed rate - `PMU-004`

The loop slept for a whole period and *then* did its work, so one tick cost the period
**plus** the body. Every rate in the driver is derived from the tick count, so every one of
them was slow by the same factor - including rates the source files describe as
ICD requirements.

**Measured in SITL before the change**, at `CAN_D1_PNU_OPTS` 1, 3 and 7, 45 s per run, from
a temporary per-tick log record that was removed before commit:

| | Nominal | Measured before |
|---|---|---|
| driver tick, mean | 10.00 ms (100 Hz) | **13.09 - 13.53 ms (73.9 - 76.4 Hz)** |
| driver tick, minimum ever seen | - | 10.83 ms. The loop could be late, never early |
| PMU RTR and command, per id | 10 Hz (ICD) | **7.32 - 7.58 Hz** |
| gimbal command, per axis | 100 Hz | **69.4 - 71.8 Hz** |
| `PMUCAN_HEALTH_CHECK_TICKS` | 50 Hz | ~37 - 38 Hz |

**The step 2c consequence is the one that mattered.** `PNU-ISSUE(D7)`'s engine Start
interlock counts ten `ENGONOFF` rotations, which the source says is 1.0 s. Measured with
`Tools/pnu/sitl_can/tc1_inject.py`, which sends the KGCS burst and watches `vcan0` for the
resulting command on one clock:

| | Start interlock | Stop interlock |
|---|---|---|
| before, n=4 and n=3 | **1.462 - 1.677 s** | 1.625 - 1.688 s |
| after, n=4 and n=3 | **1.161 - 1.347 s** | 1.273 - 1.300 s |

The KGCS Start burst is 14 messages at 10 Hz and therefore ends at about 1.4 s, so the
interlock was completing **after the burst had already finished** - which is exactly the
race the `D7` comment rejects a threshold of 14 for causing. The threshold of 10 was chosen
to fire around message 10 of 14 with roughly 0.4 s of margin, and it had lost that margin.
This change restores it; it does not invent it.

**The fix** computes the next deadline and sleeps to it, so the body's own execution time
comes out of the next sleep. **No constant is changed** - `PMUCAN_MSG_RATE_HZ`,
`PMUCAN_SLOT_PERIOD_TICKS`, `PMUCAN_HEALTH_CHECK_TICKS`, `AP_PNUSAR_HEALTH_CHECK_TICKS` and
`AP_PNUGIMBAL_CUBEMARS_CMD_DIVISOR` simply become true. A tick that overruns its period runs
immediately and re-bases the deadline on *now*, so lateness is forgotten rather than
accumulated. That is deliberately **not** a catch-up loop: repaying a stall with a burst of
ticks would repay it with a burst of PMU commands at the moment the thread has shown it is
already behind. Measured: the longest run of consecutive short ticks is **1, never 2**.

**Measured in SITL after the change:**

| | Before | After |
|---|---|---|
| driver tick, mean | 13.09 - 13.53 ms | **10.41 - 10.46 ms (95.6 - 96.1 Hz)** |
| PMU RTR per id | 7.32 - 7.58 Hz | **9.49 - 9.54 Hz** |
| gimbal command per axis | 69.4 - 71.8 Hz | **90.0 - 90.2 Hz** |
| ticks over 20 ms | 4.2 - 5.2 % | **1.9 - 2.7 %** |
| ticks over 50 ms, per 45 s run | 15 - 19 | **7 - 13** |

**The residual 0.4 ms is SITL, not the algorithm.** `delay_microseconds()` on a non-main
SITL thread spins on `usleep(1000)` until the *simulated* clock passes the target
(`AP_HAL_SITL/SITL_State.cpp:118`), so it is quantised to the 0.833 ms FDM step and
overshoots every request. Measured directly by logging the requested sleep beside the
achieved one: the median overshoot is **+1.2 to +5.3 ms** across every request size, and the
shortest sleep obtainable is 1.67 ms however little is asked for. ChibiOS has no such floor.
This is why the numbers above are 95.8 Hz rather than 100 Hz, and it is also why they cannot
be read as a prediction of the target.

### 2. The `AP_Q30` scheduler task was out of priority order

`AP_Scheduler::check_task_table()` requires the vehicle task table to be sorted by ascending
priority. V5.1.25 inserted `AP_Q30` at priority 169 directly before `AP_Button` at 168, so
every boot reported `Internal Errors 0x100000` and `PreArm: Internal errors 0x100000 l:161
flow_of_ctrl` - **the aircraft could not arm**. Present in all three V5.1.25 camera-path
SITL runs and absent from the two before them, which dates it to the `AP_Q30` commit
exactly. Only the position of the two table entries changes; both keep their own priority,
rate and budget.

### Deliberately not changed

- Every step 2c constant. `PMUCAN_TC1_STALE_MS` and `PMUCAN_STOP_WINDOW_MS` are `millis()`
  based and were never affected.
- `AP_PNUGimbal_Backend::advance_commanded()`, which divides the slew rate by
  `AP_PNU_CAN_LOOP_HZ` rather than by the measured interval. The fix makes it accidentally
  correct; it does not make it right. Tracked as `PNUCAN-001`.
- `AP_PNUSAR_SNAPSHOT_MAX_AGE_MS`, widened from 50 ms to 100 ms in an earlier version to
  absorb this loop's irregularity. The mean component is gone but the tail is not, and the
  tail is SITL thread scheduling. Tracked as `PNUSAR-003`.
- Every SAR and gimbal timeout, all of which are `millis()` based.

### Verification

SITL only, against the three fake CAN devices, at `CAN_D1_PNU_OPTS` 1, 3 and 7.

| Area | Result |
|---|---|
| loop rate and jitter | mean 10.41 - 10.46 ms at all three `PNU_OPTS`; p99 29 - 33 ms; no catch-up burst longer than one tick |
| PMU message rate | RTR and command per id 9.49 - 9.54 Hz, up from 7.32 - 7.58 |
| PMU health | `Connected` at 1.10 s, `Communication Error` 1.06 s after the device went silent, `Connected` 1.14 s after it resumed - against 1.27 / 1.21 / 0.99 s on V5.1.25 |
| step 2c, all five cases | `start-only` refused, `stop-start` starts, `stop` stops, `cut-start` does not start, `late-start` refused with `Stop 14s ago (max 10s)`. Identical verdicts to V5.1.25, only faster |
| gimbal homing | roll 60.6 deg, pitch 60.6, yaw 40.5, each midpoint -0.1, `HOMING -> ALIGN -> RUN` at 39.9 s. Unchanged from V5.1.23 and V5.1.25 to the tenth of a degree |
| gimbal feedback timeout | no spurious `feedback lost`; `--fb-mode periodic --fb-rate 50` reaches RUN as before |
| SAR | `Stop -> 2`, `Start -> 3`, `Stop -> 2` with **100 bundles, 0 drop** (V5.1.25: 99 bundles, 0 drop); heartbeat loss to `Disconnected`; resume to `reconnected, inspection pending` |
| DataFlash | `TM11` / `TM12` / `TM13` / `TM3` 9.98 - 10.00 Hz, `SARS` 0.99 - 1.02 Hz, `SARN` 10.00 Hz, `TC_R` 10.00 Hz, zero duplicates, with and without a GCS attached |
| MAVLink | TM2 375 frames at 9.98 Hz with the same payload as V5.1.25; with `MNT1_TYPE 0`, zero TM2 frames and no `TC_R` |
| Build | default SITL and `--disable-Camera`; `Tools/scripts/run_astyle.py --dry-run` clean |

**Not verified: no hardware.** No pre-change measurement of the real tick period exists and
none was taken - the FC and PMU are on a completed CAN harness and fitting an analyser would
mean cutting into it. The SITL figures above must not be read as predictions of the target:
the `select()` semantics differ between `AP_HAL_SITL` and `AP_HAL_ChibiOS`, which is
precisely the mechanism that sets the loop rate on the aircraft. `PMU-004` stays **open**,
reclassified as implemented and awaiting bench verification, with its remaining items listed
there.

---

## V5.1.25 - the flight log stops depending on who is watching

**The defect.** Every PNU telemetry record - `TM11`, `TM12`, `TM13`, `SARS`, `TC_R` - was
written inside the MAVLink *send* function that transmitted the corresponding message. The
dataflash was therefore a side effect of telemetry, with three consequences, all measured
in SITL on the V5.1.24 code:

| Configuration | What the log contained |
|---|---|
| Two ground stations attached | **Every record written twice.** `TM3` at 15 Hz against a 10 Hz driver, 327 of 653 inter-record gaps under 5 ms. `SARS` worse: 440 of 662 records were duplicates |
| No ground station attached | **Nothing at all.** Not one `TM11`, `TM12`, `TM13` or `SARS` record, although the logger was up and holding 64,629 other messages in a 2.6 MB log |
| One ground station attached | Rate set by the MAVLink scheduler, not by the data source |

An aircraft flying with its telemetry link down kept **no PMU and no SAR history
whatsoever**, and a lost link is when that history is most wanted.

**The principle applied:** log where the data is produced, not where it is transmitted.

**Changes**

- **`AP_PMUCAN::log_status()`** writes `TM11`, `TM12`, `TM13` and `TM3` from the CAN driver
  thread at 10 Hz, on its own interval rather than the telemetry one, so a later change to
  the GCS rate cannot silently change what the flight log contains.
- **`TM3` is logged for the first time.** `PMU_Ctrl_Echo` was sent to the GCS and never
  recorded, so `PMUCAN_Fail` - the state gating `AP_Arming_Copter::pmucan_checks()` and the
  in-flight failsafe - appeared in the log only as the single `LOGGER_WRITE_ERROR` edge it
  eventually crossed. The leaky bucket behind it was invisible. Fields:
  `TimeUS, EGOF, BCTC, EGM, ETRC, ECHK, FAIL`, the five command names taken from `TC1` so
  commanded and echoed values line up column for column. `Componet_ID` and `Reserved` are
  omitted - nothing in the tree writes either, so both would log a constant zero.
- **`PMU_Ctrl_Echo.PMUCAN_Fail` moves from `send2gcs()` to `update()`**, so the log and the
  GCS cannot report different values of it.
- **`AP_PNUSAR::log_status()`** writes `SARS` from the SAR backend at **1 Hz, plus
  immediately on any status change**. It previously rode the 5 Hz TM50 send while
  `Live_Counter` advances at the 1 Hz heartbeat, so four records in five repeated the
  previous one. The change test is made in `log_status()` polled from the driver tick, not
  in `publish_state()`: that function is reached from both the driver thread and the
  vehicle thread, so logging there would need its own locking, while polling the published
  value from the driver's own tick cannot race and costs at most one tick of latency.
- **`AP_Q30::update()`**, a new Copter scheduler task at 10 Hz, produces the TM2 payload
  and writes `TC_R`. `GCS_MAVLINK::send_message_gcs_flcc_cam_status()` was declared `const`
  but wrote all ten `CAM_ATTITUDE_STATUS` fields, wrote the zoom edge latch and could emit
  a statustext - a producer with a send at the end. It ran once per attached ground
  station, so the mount attitude and the camera zoom were queried twice per cycle with two
  attached. The sender now only copies and sends.
- `prev_zoom_unavailable` moves from `GCS` to `AP_Q30`, and `PNU_CAM_ZOOM_GRACE_MS` becomes
  `AP_Q30_ZOOM_GRACE_MS`. The `D10` edge belongs to the camera, not to a MAVLink channel;
  evaluating it per channel meant whichever channel ran first consumed the edge for the
  others.

**Logging is paced on `millis()`, not on the driver tick.** `AP_PNU_CAN::loop()` delays a
fixed period and *then* does its work, so one tick is longer than `1/AP_PNU_CAN_LOOP_HZ` by
however long that work took - about 12.3 ms in SITL. A tick-based interval of 10 produced
**7.5 Hz, not 10**. The first attempt at this change used the tick count and measured
7.46 Hz; a time deadline gives 9.95 to 10.00 Hz. The same effect applies to the PMU's own
ICD message rate and is **not** addressed here - see `PMU-004`.

**What is deliberately unchanged**

- Record names, field names, formats, field order, units and data types - existing log
  analysis and KGCS tooling read these by name.
- All MAVLink TC and TM message formats and behaviour, including TM2's values and the
  decision not to send it when no mount is configured.
- The command-reception records `TC1`, `TC_C`, `CM_C` and `SARC`. These are **event**
  records written in the receive handler, and the event *is* the message arrival - once,
  on one channel. They have no rate coupling and no duplication, and were already correct.
- `SARN`, untouched.

**Verification - SITL**, three fake CAN devices on `vcan0` at `CAN_D1_PNU_OPTS = 7`:

| Record | With a GCS | With no GCS | Duplicates |
|---|---|---|---|
| `TM11` `TM12` `TM13` `TM3` | 9.95 Hz, median gap 99.1 ms | 10.00 Hz, median gap 98.3 ms | 0 |
| `SARS` | 1.02 Hz | 0.99 Hz | 0 |
| `TC_R` | 10.00 Hz, median gap 100.0 ms | 10.00 Hz, median gap 100.0 ms | 0 |
| `SARN` | 10.00 Hz, unchanged | - | 0 |

- **`TM3` content.** `FAIL` 0 -> 1 at 12.21 s when the fake PMU stopped answering RTRs and
  back to 0 at 26.12 s, both about a second ahead of the 1 Hz `[PMU]` statustext. Three
  `TC1` commands echoed into `TM3` within 35 to 130 ms; the two-step settle is the command
  slot rotation, not a defect.
- **`SARS` transitions.** All five captured - Ready 1 at 2.83 s, Stopped 2 at 12.13 s,
  Started 3 at 18.15 s, Stopped 2 at 28.15 s, Disconnected 0 at 36.81 s - each written 185
  to 996 ms ahead of the periodic slot it would otherwise have waited for. After the
  heartbeat resumed, `SARS` shows `Live_Counter` advancing 36 to 45 while `STAT` holds at
  0, which is `_recovery_pending` behaving as designed.
- **TM2 still transmits.** 375 frames on the wire at 9.98 Hz, payload `Pitch_REL_ANG` and
  `Pitch_IMU_ANG` 349 to 350, matching `TC_R`'s `PRLA` and `PIMA` over the same run.
- **Mount-absent behaviour preserved.** With `MNT1_TYPE = 0`: **0** TM2 frames on the wire
  and **no** `TC_R` records, while the PMU records kept flowing at 10.00 Hz.

**Verification - build.** Clean with the default SITL configuration and with
`--disable-Camera`, which clears `AP_Q30_ENABLED` and removes the new scheduler entry.
`astyle` reports nothing.

**Not verified.** No hardware. The rates above are SITL, where the CAN driver loop is
slower than on the target, so **the absolute `Hz` figures should be re-measured on the
bench** - what the bench must confirm is that the record rates are now independent of how
many ground stations are attached, which is the property this version adds.

---

## V5.1.24 - the SAR navigation bundle becomes observable

**Changes**

- **New dataflash record `SARN`, one per snapshot at 10 Hz while an observation runs**:
  `TimeUS, TX, Drop, Ovr, Stale, TxF, Seq, AFlg, TxErr`. Until now the navigation bundle
  was **not logged at all** - `SARS` and `SARC` are written from `GCS_PNU.cpp` and cover the
  MAVLink side only - so a session that worked perfectly said nothing on the FC side, and
  silence was indistinguishable from "it never started". When Lumir says "we did not receive
  it", this is what says whether the FC sent it.
- **`Seq` is the `ATT_Seq` byte actually packed into `0x404` B6**, so a gap between the log
  and the receiver's stream identifies the lost bundle rather than merely proving loss
  happened.
- **`AFlg` is `0x404` B7 as transmitted**, not an internal opinion of validity. It carries
  `ROLL_VALID`, `PITCH_VALID`, `YAW_VALID` and `ATT_FRESH` as four separate bits, so it
  becomes the per-axis record of attitude validity the moment step 3f fills it; until then
  it reads `0x00` and that is the honest value.
- **The single drop counter is split by cause** - `Ovr` (the vehicle thread overwrote an
  unsent snapshot), `Stale` (the CAN thread reached it after
  `AP_PNUSAR_SNAPSHOT_MAX_AGE_MS`) and `TxF` (the interface refused a frame) - behind one
  `note_bundle_drop()` that accounts for all three. Three call sites previously incremented
  the total and called the reporter by hand, which is how a cause ends up counted in one
  place and not another. `Drop` remains their sum so a single row reads without arithmetic.
- **`AP_PNU_CAN::get_last_tx_error()`** exposes the `CANIface::send()` result of the most
  recent failure - **0 is a full TX queue and negative is an interface error**, and the
  difference between congestion and a sick bus is exactly what a diagnostic wants.
  `send_frame()` still returns `bool`, so the PMU and gimbal backends are untouched.
- **That accessor is bus-wide, so the SAR captures its own error at the failure site.** All
  three backends share one `send_frame()`, and the PMU polls at 10 Hz while the gimbal
  commands at 100 Hz - logging the accessor from the vehicle thread would have recorded
  whichever backend failed most recently, which at `OPTS = 7` is the least likely to be the
  SAR. Every backend runs sequentially on the one driver thread, so the value read
  immediately after the SAR's own `send_frame()` returned false is necessarily the SAR's.
- **`TxErr` reads 1 until a SAR frame is actually refused.** `CANIface::send()` returns 1 for
  success, so 1 can never appear as a failure result. **0 would have been wrong twice over**:
  it is the legitimate "TX queue full" result *and* the driver member's own initial value, so
  a reader could not tell "no failure" from "queue full".
- **A session summary statustext wherever navigation goes off**, so a confirmed Stop and an
  automatic termination both produce one, after the confirmation rather than before it:

  ```text
  SAR: 200 bundles, 0 drop, AFlg 0x00
  SAR: drops ovr 0 stale 0 tx 0          (only when something was dropped)
  SAR: session sent NO bundles           (WARNING, when nothing was ever packed)
  ```

  Counters stay cumulative since boot because `SARN` logs them absolutely; the summary
  reports the session delta against a baseline taken at Start.

**Design decisions recorded with the change**

| Decision | Why |
|---|---|
| `SARN` is written from the **vehicle thread**, in `nav_snapshot()` | It follows the thread split the bundle already uses, and `AP_PMUCAN` has never logged from a driver thread, so there is no precedent here to lean on. The consequence is in the log: `TX`, `Drop` and `TxErr` describe the state *before* this snapshot was sent, so they lag `Seq` by one bundle |
| the record is **not** gated behind a parameter | It only writes while an observation is running, which is bounded, and the first integration with Lumir is exactly when nobody will think to switch it on |
| **no new MAVLink message** | A diagnostic TM would need an id in `pnu_kal.xml`, CRC_EXTRA agreement and PNU-GCS work - and **KGCS whitelists message ids, so it would discard it**. The statustext reaches every ground station as id 253 and the dataflash carries the detail |
| the whole `AP_GPS`-style logging call is wrapped in `#if HAL_LOGGING_ENABLED` | The 5.1.17 lesson, and the step-7 defect list before it: an unguarded `AP::logger().Write()` is how a feature comes to depend on a compile-time option |
| `TxErr` is captured per backend, not read from the driver | The driver's copy is written by whichever backend failed last. See above - this was a defect in the first cut of this change, caught in review before it shipped |

**Verification**

- **SITL**, fake SAR on `vcan0`, `CAN_D1_PNU_OPTS = 5`, a 20 s observation:

  | | |
  |---|---|
  | `SARN` records | **200**, at **10.00 Hz** over 19.9 s |
  | `Seq` | 1 to 200, **zero discontinuities** |
  | `TX` against `Seq` | lags by exactly 1 in every row, as designed |
  | `AFlg` | `0x00` throughout - sentinels, no valid bits, correct before 3f |
  | statustext | `SAR Stop confirmed, state 2` then `SAR: 200 bundles, 0 drop, AFlg 0x00` |

- **Build**: SITL. Costs **+768 B** over 5.1.23.

**Known Limitations**

- **The drop paths are not exercised, and a TX failure cannot be forced in SITL.** Two
  attempts were made during an active observation, inside the `--no-root` namespace where the
  bus can be manipulated: `ip link set vcan0 down` and then `ip link del vcan0`. **Neither
  produced a single send failure** - SocketCAN accepted the writes in both cases, so
  `CANIface::send()` never returned anything but 1. In both runs `TxF` stayed 0 and `TxErr`
  stayed at its sentinel, which at least confirms the sentinel. `Ovr`, `Stale`, `TxF` and
  `TxErr` therefore remain build-and-review verified only. The underlying drop detection was
  measured during 5.1.22, which is how the staleness window came to be widened; the per-cause
  accounting and the error code on top of it have not been. **The honest place to exercise
  them is the bench**, where a disconnected transceiver, a bus-off condition or a congested
  1 Mbit/s wire produces them naturally.
- `AFlg` cannot read anything but `0x00` until step 3f - `SAR-001`.
- No SAR hardware and no KGCS.

---

## V5.1.23 - the gimbal driver never brought the motors up

**Changes**

- None. This version is one defect fix.

**Bug Fixes**

- **`AP_PNUGimbal` transmitted nothing at boot.** `AP_PNUGimbal_Backend::_state` is
  initialised to `State::INIT`, and `set_state(State::INIT)` early-returns when the state
  is unchanged, so INIT's entry actions - the per-axis clear-errors and the enable - were
  never performed. No feedback could arrive, `all_axes_enabled()` stayed false, and INIT
  timed out into FAULT after 5 s, whose own entry queued a disable. **Those three disables
  were the only frames the motors ever saw.** `init()` now performs the entry actions
  through a shared `enter_init()`.
- **Wrong since the lifecycle state machine landed in 5.1.13.** It was invisible because
  every statustext that would have explained it fires in the first seconds after boot -
  before any GCS has connected and before the dataflash logger has started. Same shape as
  the one-shot startup line that went missing in 5.1.16.
- The `HOMING` enum comment in `AP_PNUGimbal_Backend.h` still said "STEP 1d, NOT
  IMPLEMENTED"; corrected. The measured-angle TODO in `AP_Mount_PNUGimbal.cpp` was
  relabelled from step 1c to step 3f.
- **2026-11-03: the firmware version this release reports was wrong and is corrected.**
  `THISFIRMWARE` had read V5.1.23 since this version was cut, but `FIRMWARE_VERSION`,
  `FW_PATCH` and `OFP_VER_REV` still read **16**, so MAVLink `AUTOPILOT_VERSION` and TM13's
  `Version_FLCC_*` told the ground station 5.1.16 - seven versions of drift that D4's
  `static_assert`s could not see, because they compare the three numeric defines against each
  other and never against the version string. All three now read 23. See `GCS-001`.

**Verification**

- **SITL**, against the fake gimbal on `vcan0`. Found by the fake gimbal on its very first
  run: the only frames in a 47 s run were three `disable` universals at ~5 s.
- **SITL**: the Appendix 1 homing sequence then ran end to end for the first time - roll
  travel 60.6 deg, pitch 60.6, yaw 40.5, each midpoint -0.1, zero set per axis, then
  `HOMING -> ALIGN -> RUN` in 40 s. The excess over the true 60 and 40 is the modelled stop
  compliance, which consumes 0.6 deg of `PNU_HTOL`'s 3 degree default.
- **SITL**: `CAN_Dn_PNU_OPTS = 7` - PMU, gimbal and SAR on one bus - ran for the first
  time, with no demultiplexing complaint.
- **Build**: CubeOrangePlus **1,737,920 B, 228,152 free**.
- **SITL, 2026-11-03**, for the version correction: `AUTOPILOT_VERSION.flight_sw_version` read
  back as **5.1.23, type DEV** from a running SITL.

**Known Limitations**

- **No gimbal hardware.** No CubeMars motor has ever turned. Everything about the gimbal
  remains SITL-only.
- The homing figures are the fake's stop-compliance model, not a measurement of the real
  mount. See `GIMBAL-002` in `ISSUES.md`.
- **The driver assumes the motors feed back autonomously.** With feedback only in reply to
  a command it faults 523 ms after the enable, against the 500 ms
  `AP_PNUGIMBAL_FB_TIMEOUT_MS`. See `GIMBAL-001` in `ISSUES.md` - this decides step 3f.

---

## Tools, 2026-11-03 - three fake devices from one script (no version bump)

No firmware file changed.

**Changes**

- `Tools/pnu/sitl_can/run_all3.sh` starts the fake gimbal, SAR and PMU, then SITL, and
  holds until interrupted. **The order is the point**: the CAN driver attaches to the bus
  during boot and the gimbal driver sends its enable within the first few hundred
  milliseconds, so a fake started after SITL misses the conversation meant to bring it up.
  Each fake's console stays reachable through a FIFO (`run_all3.sh say gimbal fault 0 2`);
  `--scenario` runs a script and tears everything down afterwards.
- `Tools/pnu/sitl_can/mav_tap.py` logs the FC's statustexts and every `SAR_STATUS` change.
  It exists because **the dataflash logger opens about six seconds after boot**, so
  `PNU_CAN: CAN_D1 PMU+Gimbal+SAR ready` and everything the gimbal says leaving INIT were
  previously unrecoverable on a run with no ground station. It parses MAVLink2 by hand: no
  dependencies, and pymavlink cannot decode TM 51050 because it is in the PNU dialect.

**Bug Fixes**

- **The fake PMU burned a core when SITL went away.** pymavlink's `mavtcp` prints
  `EOF on TCP socket` and calls `reconnect()` on every zero-length read, and a blocking
  `recv_match` keeps reading for its whole timeout, so one second of a closed link is
  thousands of reconnect attempts and thousands of log lines - 7,455 of them in one second
  when SITL was stopped under a running fake. The watcher now traps EOF and reconnects at a
  human rate. This matters because restarting SITL with the fakes left running is the normal
  workflow.

**Verification**

- **SITL**, `run_all3.sh --duration 70 --gimbal-home`, `CAN_D1_PNU_OPTS = 7`, no ground
  station. Times are from the tap's connect, about a tenth of a second after SITL starts:

  | | |
  |---|---|
  | FC | `PNU_CAN: CAN_D1 PMU+Gimbal+SAR ready` at 0.235 s, `SAR connected` at 0.819 s, `[PMU] Connected!` at 1.222 s - 34 statustexts in all |
  | gimbal | all three axes homed at 14.3 / 28.7 / 40.2 s, then `HOMING -> ALIGN -> RUN`; 10,437 frames out, ~5,184 commands per axis in, 0 wrong-mode, 0 unknown ids |
  | SAR | 71 heartbeats, `SAR_STATUS` 1 Ready throughout |
  | PMU | 2,592 RTRs seen, 2,592 answered |

  The homing numbers match the gimbal-only run of 2026-10-30 to a tenth of a degree, so the
  PMU and SAR traffic did not disturb it.
- An earlier busy-bus run with the SAR actually observing produced **280 complete navigation
  bundles, 0 discarded, 9.99 Hz**, alongside 3,496 gimbal commands per axis and 8,082
  feedback frames, with no wrong-mode frames, no unknown ids and no PreArm failure.
- **Unit tests**: `test_mav_tap.py`, 13 tests. All five Python suites and flake8 pass.

**Known Limitations**

- **vcan performs no arbitration**, so none of this says anything about contention on a real
  1 Mbit/s wire.
- The gimbal answered with `--fb-mode periodic` because that is what the driver needs. The
  real feedback trigger is still unmeasured - `GIMBAL-001`.
- `0x404` carried sentinels in every bundle. The gimbal is running and feeding back while
  the SAR bundle flows, and the attitude frame in it is still empty, because nothing joins
  the two. That is step 3f - `SAR-001`.

---

## Tools, 2026-10-30 - the fake CubeMars gimbal (no version bump)

**Changes**

- `Tools/pnu/sitl_can/gimbal_frames.py` (wire format only), `gimbal_model.py` (three axes:
  impedance following and compliant hard stops), `fake_gimbal.py` (SocketCAN I/O and the
  operator console). Step 2b's other half, written long after the fake PMU it was supposed
  to accompany.
- `--fb-mode per-command|periodic|off` with `--fb-rate` makes the **feedback trigger
  selectable**, because the manual specifies none. The fake says loudly which one it is
  using, every time it starts and in every status line.
- Compliant stops with `--stop-stiffness`: a rigid stop would make homing look easier in
  SITL than it will be on the bench and would leave `PNU_HRTOL` untested. It is a test knob,
  not a measurement - nobody has measured this mount.

**Bug Fixes**

- Two defects in the fake's own model, found by its stop tests: the compliant-stop deflection
  was computed from the *achieved* velocity, producing a limit cycle where the axis chattered
  in and out of the stop forever; and a travel assertion used a magic tolerance instead of a
  figure derived from the stall torque. Both fixed.

**Verification**

- **Unit tests**: 23, including the manual's published command vectors. One test
  **deliberately pins a known error in that manual** - the published MIT speed vectors decode
  to 4.74 and -4.84 rather than the +/-6 they claim, because the manual's transmit function
  uses `2^N` where its receive function uses `2^N - 1`.
- **SITL**: found the 5.1.23 firmware defect on its first run.

**Known Limitations**

- Kinematics only: no stop compliance measurement, no stall thresholds, no real motor
  dynamics, no CubeMars firmware behaviour. Faults are console-injected.

---

## V5.1.22 - SAR Integration Plan step 3e: the 10 Hz navigation bundle

**Changes**

- Nine frames `0x400`-`0x408` every 100 ms while an observation runs, 72 payload bytes per
  logical snapshot, plus ICD 14.7 **automatic termination**. **`0x408` CLOSES the bundle** with
  its acquisition timestamp; it does not wrap the others.
- **The snapshot is taken on the VEHICLE thread**, in a new 10 Hz Copter `SCHED_TASK`, and
  the CAN thread only writes out what it is handed. `AP_GPS::update()` runs on the vehicle
  thread, so a snapshot taken there cannot straddle a GPS update - the same twenty-odd
  fields read from the CAN thread could have built one bundle from two different samples,
  which is what ICD 7.3's "same acquisition time" forbids. Encoding where the data is read
  makes that true by construction rather than by hoping the window is narrow.
- **`0x404` carries SENTINELS, not zeros** - `INT16_MIN` for Roll and Pitch, `0xFFFF` for
  Yaw, `ATT_Flags` empty. ICD 16.4 asks for sentinels when actual attitude is unavailable,
  and zeros would read as a level, north-facing SAR to anything that checks values before
  flags. **`ATT_Seq` still advances**, so a bundle lost before the bus leaves a visible gap.
- **`CAN_Dn_PNU_SCHK` now governs ICD 14.7 as well as 14.3.3.** The same bits gate the Start
  interlock and the matching automatic-termination conditions, because a bench allowed to
  Start without RTK would otherwise have its observation torn down 100 ms later. **The
  vehicle's own navigation/EKF failsafe is not gated** and always terminates.
- **An automatic termination is not a normal Stop.** Navigation goes off first, then `0x502`
  if the heartbeat is still live, and its response or its 2 s timeout is an **internal
  result** - never `SAR_STATUS` 2 or 4. The published state is ICD 14.8's recovery-pending 0,
  which a reconnect does not release.
- **Two small public accessors added to `AP_GPS`**: `get_rtcm_stats()` for `0x407`'s
  `RTCMFU`/`RTCMFD`, which were private, and `have_gps_yaw_accuracy()` so `YAcc` carries the unavailable sentinel instead
  of `gps_yaw_deg()`'s 10 degree fallback - a distinction ICD 6.2 asks for by name. Both are
  `const`, four lines each, change no behaviour, and are a clean upstreamable commit on their
  own. The ICD's `RTCM_STATS_AVAILABLE` bit exists for exactly the private-field case, and 3e
  could have shipped with the bit clear and both counters zero, which ICD 6.5 defines as
  correct - but **the FC has the numbers**, so PNU's decision 2026-10-30 was to add the accessor
  rather than transmit a blank field for no reason. **Everything else the ICD needs was already
  public**: `get_undulation()` for `AEl`, `last_message_time_ms()` and
  `last_message_delta_time_ms()` for `SMS` and `Delta`, the accuracy and DOP getters, and
  `gps_yaw_deg()` for yaw.

**Design decisions recorded with the change**

| Decision | Why |
|---|---|
| `ATT_Seq` advances per **snapshot**, not per transmission | A bundle lost before it reached the bus then leaves a visible gap at the receiver. A dense counter would hide exactly the event worth seeing |
| DGPS (4) does **not** terminate | 14.7 lists "ordinary 3D_FIX (3) or lower", and the ICD leaves in-observation DGPS explicitly TBD (section 10). Nothing is invented for it |
| a failed `send_frame` **abandons** the rest of the bundle | The receiver discards a bundle with a missing id anyway (7.3), so the remaining frames would only congest the bus on their way to being thrown away |
| the snapshot is **one slot**, not a queue | 7.4 discards unsent bundles rather than holding them. A queue would deliver stale data after a gap, which is worse than a gap |

**Bug Fixes**

- **A 50 ms staleness window dropped 6% of bundles.** The first run reported
  `SAR: bundle stale, 1 of 21` and then went quiet, while `ATT_Seq` showed **7 of 118 bundles
  missing** over 12 s. Two faults: the window was tighter than the driver thread's 10 ms loop
  actually keeps in SITL, and **a snapshot overwritten before the CAN thread reached it was
  not counted as a drop at all** - it would have shown up only as an `ATT_Seq` gap at the far
  end, which is the silent failure PNU-ISSUE(D6) exists to remove. The window is now one full
  bundle interval, still far inside the ICD's 300 ms source-age limit, and an overrun is
  counted and reported. **Loss after the fix: zero.**

**Verification**

- **Unit tests**: `libraries/AP_PNUSAR/tests/test_pnusar_nav.cpp` runs the ICD's own section
  9.1 byte vectors against the firmware's packer, not against a second implementation written
  for the test. It also covers the document's `-1.235 -> -124` rounding rule, the
  `36000 -> 0` angle rule, out-of-range becoming the sentinel rather than saturating, and NaN.
  **12 tests.** 29 Python tests for the fake SAR.
- **SITL**, fake SAR and fake PMU on one `vcan0`, `CAN_D1_PNU_OPTS = 5`:

  | Drive | Result |
  |---|---|
  | Start, `SCHK` at its default | first bundle **5 ms** after `0x521`; the fake assembled it under ICD 7.3's boundary rules |
  | the decoded bundle | `Lat 35.2345000 Lng 129.0789000 Alt 10.10 m AEl 10.10 m`, `Status 6 RTK_FIXED NSats 10 I 0`, `GMS 459864600 GWk 2442`, `SMS/Delta 200 ms`, `GPS_Flags 0x6F` |
  | `0x404` on the wire | `00 80 00 80 FF FF nn 00` - Roll/Pitch `INT16_MIN`, Yaw `0xFFFF`, `ATT_Flags` empty, as decided |
  | `GPS_Yaw` and `YAcc` | both **n/a**: the sim u-blox has no heading, and the 10 deg fallback was correctly suppressed |
  | rate over 12 s | **9.99 Hz**, 119 bundles, `ATT_Seq` 1:1 with the bundles received - no gaps |
  | `Delta` | **200 ms** - the sim GPS is 5 Hz and consecutive bundles reuse the sample, the case ICD 7.2 calls out |
  | normal Stop | bundle count frozen at 140 across the next 3 s |
  | GPS cut, `SCHK=11` | `SAR: observation aborted, GPS age` **294 ms** later, then `SAR: auto Stop confirmed (1)` |
  | GPS cut, `SCHK=9` (age check off) | `SAR: observation aborted, fix degraded` 3.88 s later, when AP_GPS dropped the fix |
  | the same abort with the device mute | `SAR: auto Stop unanswered (1)` exactly **2.02 s** later, and **TM50 stayed at 0** - not 4 |
  | heartbeat loss mid-observation | `SAR disconnected` 3.03 s after the last beat, bundles stopped at 80 and stayed at 80 across the reconnect; no `0x502` attempted |
  | a Start after any abort | `SAR: Start blocked, recovery pending` - ICD 14.8, and the only way back is a power cycle |

- **Build**: CubeOrangePlus **1,737,892 B, 228,184 free** (+2,108 B over 5.1.21), SITL, and
  SITL with `AP_PNU_CAN_ENABLED=0` - with no CAN driver the 10 Hz task still compiles and
  does nothing, which is what the entry point outside the feature guard is for. flake8 clean.

**Known Limitations**

- **No SAR hardware and no KGCS.**
- `0x404` is sentinels until 3f, so a receiver has never yet seen a valid attitude from this
  FC - `SAR-001`.
- The ICD 15 Float-interval bookkeeping is post-processing and deliberately absent from the
  FC (15.4 says Float alone adds no automatic Stop).
- Nothing exercises a Primary GPS change at a bundle boundary, because SITL was run with one
  GPS.

---

## V5.1.21 - SAR Integration Plan step 3d: the observation command layer

**Changes**

- `0x501`/`0x502` go out, `0x521`/`0x522` come back, `SAR_STATUS` reaches 2, 3 and 4, and
  TC50 is no longer recorded-and-ignored. `gcs().SAR_Ctrl_Seq` finally has a consumer: the
  GCS layer stores the command and increments, the backend reads the increment once from the
  CAN thread and acts.
- **`SAR_STATUS` is now COMPUTED, not assigned.** ICD section 8 states a *priority* between
  the sources - disconnected or recovery-pending (0) outranks the current attempt's timeout
  (4), which outranks the last confirmed state (1/2/3) - and with five states and two latches,
  last-writer-wins would quietly violate the document. One `publish_state()` decides, so
  "a heartbeat must not overwrite 2/3/4 with Ready" (14.1) is **true by construction** rather
  than by remembering it. **Step 3a's single `_recovery_pending` flag had to split in two**:
  the reconnection notification fires once, the inhibition stays latched until the next power
  cycle. In 3a the state stayed Disconnected only because nothing wrote it again.
- **The FC opens a 2 s window and NEVER retries** (ICD 14.5 prohibits it - an FC retry loop
  would exceed the GCS's two-attempt limit). A window opens only for a command **actually
  transmitted**, so a refused send does not become state 4; a new command clears the previous
  latch and republishes `LAST_CONFIRMED_STATE` while it waits; an expired response is never
  counted retroactively. **A failed Start leaves navigation OFF, a failed Stop RETAINS it**,
  because stopping is unconfirmed.
- **New `CAN_Dn_PNU_SCHK`**, the ICD 14.3.3 Start interlock as a bitmask at parameter index
  30 - bit 0 RTK Fixed, bit 1 GPS fix age, bit 2 gimbal attitude age, bit 3 navigation health.
  **Default 11 is the ICD's set less the attitude age.** It exists because a bench or an
  integration test has no RTK fix and could otherwise never send one Start. **Relaxing it is
  announced** once per boot and again on every Start under it, and it is read live - no reboot.
- **Stop is never gated** (ICD 14.4.2, in bold there): stopping a payload producing
  contaminated data must not depend on the quality of that data.
- **Four frames, one payload byte `0x01`.** The ICD says in its own words not to encode Stop
  as `0x02` merely because it is Stop, so one constant serves commands and responses alike. A
  response carrying anything else is refused and the window left to expire.
- **A TC50 that can reach no device now says so** (`SAR: no backend, check PNU_OPTS`). Without
  it the GCS's own 3 s window would report the SAR as not responding, blaming the payload for
  a configuration fault on this aircraft - PNU-ISSUE(D6).

**Design decisions recorded with the change**

| Decision | Why |
|---|---|
| the FC never retries | ICD 14.5 prohibits it outright - an FC retry loop would exceed the GCS's two-attempt limit (14.6), which is the GCS's to own |
| a window opens only for a command **transmitted** | 14.5's own wording. A frame the interface refused never reached the device, so letting it expire into state 4 would blame the SAR for a fault on this side of the connector |
| a failed Start leaves nav OFF, a failed Stop **retains** it | 14.5. Stopping is unconfirmed, and the device may well still be transmitting |
| an unmatched response is counted and discarded | The protocol has no transaction id and ICD 3.1 accepts that. Whether anything is waiting is the only thing that distinguishes a fresh response from a late or duplicated one |
| the timeout message is **not** the ICD's wording | "SAR not responding to Start" belongs to the GCS and means the whole two-attempt transaction failed (14.6). This is one FC window expiring, and the GCS may still hold a retry |
| a repeated Start is forwarded, not suppressed | 14.3: the device answers `0x521/01` again without toggling. Deciding it is redundant is not the FC's job |
| `0x503` stays a named id and nothing else | ICD 13 asks for a stub only. With no defined serialization there is nothing to stub that would not be invented - Mode is not placed at B0 and eight zero bytes are not sent |

**Verification**

- **SITL**, fake SAR and fake PMU on one `vcan0`, `CAN_D1_PNU_OPTS = 5`:

  | Drive | Result |
  |---|---|
  | boot, default `SCHK` | `SAR: ATT age check off, no source`; with `SCHK=0` at boot, also `SAR: Start checks relaxed, SCHK=0` |
  | Start, ICD set, sim GPS healthy | allowed, `0x501` `dlc 1 01` on the wire, `0x521` back in **58 ms**, `SAR Start confirmed, state 3` |
  | Stop while Started | `0x502` out, `0x522` back, `SAR Stop confirmed, state 2` |
  | `SCHK=4` (attitude only) | `SAR: Start blocked, no ATT source`, **and nothing on the bus** |
  | `SCHK=2`, 1.5 s after the GPS was cut | `SAR: Start blocked, GPS fix stale` |
  | `SCHK=1`, once the driver dropped the fix | `SAR: Start blocked, no RTK Fixed` |
  | `SCHK=11`, no GPS at all | `SAR: Start blocked, no RTK Fixed` |
  | `SCHK=11`, GPS restored | allowed, and no bypass line - the permitted path, not only the refusals |
  | `SCHK` changed by `PARAM_SET` mid-run | took effect on the next Start, **no reboot** |
  | `respond off`, then Stop | `SAR: no Stop response, nav ON` at **2.03 s**; TM50 `status=3 -> status=4` at **+2.14 s** |
  | the GCS retry | state **returned to 3** within 0.14 s and timed out to 4 again at +2.17 s - the latch cleared, `LAST_CONFIRMED_STATE` republished while waiting |
  | unsolicited `0x521` with no window | `SAR: unmatched 0x521 (1)`, state unchanged |
  | `0x522` carrying `0xFF` | `SAR: 0x522 payload 0xFF`, the window stayed open and expired honestly into state 4 |
  | Start and Stop while disconnected | `SAR: Start blocked, disconnected` / `SAR: Stop blocked, disconnected`, nothing transmitted |
  | Start after reconnect | `SAR: Start blocked, recovery pending` - ICD 14.8, and the TM stayed at 0 throughout |
  | TM50 rate across it all | **5.00 Hz** over 45 s |

- **SITL's simulated u-blox reports `GPS.Status = 6`** - RTK Fixed - for 206 of 207 dataflash
  records in the first run. That is what made the *permitted* path testable rather than only
  the refusals, and it is also why the first attempt at this measurement looked like a bug: a
  Start that was expected to be blocked was correctly allowed.
- **Build**: CubeOrangePlus **1,735,784 B, 230,288 free** (+1,268 B over 5.1.20), SITL, and
  SITL with `AP_PNU_CAN_ENABLED=0`. `test_fake_sar.py` at 22 tests, flake8 clean - the new one
  covers the deliberately wrong `0xFF` response payload, because a rule the fake is unwilling
  to break is a rule the FC never gets to refuse.

**Known Limitations**

- **No SAR hardware and no KGCS**, so the GCS-side 3 s windows and the single retry
  (ICD 14.6) are still PNU-GCS's to test.
- `NAV_TX_ENABLED` moves but nothing reads it until 3e.
- ICD 14.7's automatic termination is deliberately absent at this version, because its
  triggers are 3e's and a mechanism with no trigger is code nobody has run.

---

## V5.1.20 - SAR Integration Plan step 3c: the SAR's two MAVLink messages

**Changes**

- TC **50050** `SYS_ICD_GCS_FLCC_SAR_CTRL` and TM **51050**
  `SYS_ICD_FLCC_GCS_SAR_STATUS` in `Forced Submodule File/pnu_kal.xml`, taken from
  `SAR_ICD_PNU.md` 3.4 verbatim. Two deliberate departures from the house style of the other
  seven messages, both required by ICD section 3: **no `units="N/A"`** - the ICD says to omit
  the attribute rather than set it - and the ICD's own wording for every description, so that
  the FC dialect and Lumir's generated code are diff-able.
- TM50 is its own **5 Hz `SCHED_TASK`**, not a stream-group entry: ICD 3.2 fixes 200 ms
  "regardless of connection or observation state", a stream-group entry would be
  user-settable, and Copter's default stream rates are all zero. With no SAR backend in the
  build it reports Disconnected and a zero count, which is the truth in that configuration -
  this is what the D14 globals outside the enable guard were for.
- TC ingest checks its source with `sysid_is_gcs()`. TC50 has no `target_system` field, so
  ICD 3.1 asks the FC to check the sender. The component id is deliberately **not** filtered -
  the ICD names no permitted value - and is logged instead.
- `Observation_Control` 3-255 is **refused, not clamped** (ICD 3.1), and `Observation_Mode` is
  retained whole and never interpreted, because its CAN encoding depends on `0x503` and the
  manufacturer has not defined it.
- Every TC50 is logged as `SARC` with its sender, channel and the refusal that followed; TM50
  is logged as `SARS`.

**Generated CRC_EXTRA: `231` for TC50, `7` for TM50.** Both endpoints have to agree, and the
ICD refuses to assign unverified values, so they are recorded here. Re-derived independently
from the field list and matched against the firmware's generated headers. **TM50's fields are
seeded in WIRE order** - `Live_Counter` (uint32) at offset 0, `SAR_STATUS` (uint8) at offset 4
- which is not the order the XML lists them in; seeding in XML order gives 218 and is wrong.

**Verification**

- **SITL** with the fake SAR on `vcan0`, `CAN_D1_PNU_OPTS = 5`:

  | Step | Result |
  |---|---|
  | before any heartbeat | TM50 flowing, `status=0 Live_Counter=0` |
  | six heartbeats | `status=1 Live_Counter=6`, while the device's `Raw_Counter` read **777005** |
  | `short` (DLC 3) | `PNU_CAN: short frame 0x510 dlc 3`, and `Live_Counter` advanced by exactly 3 over the next 3 s - **the rejected frame did not count** |
  | `silent` | `SAR disconnected` 3.07 s later, `status=0`, counter held at 10 |
  | `resume` | `SAR reconnected, inspection pending`, counter continued to 14, **state stayed 0** |
  | TC50 `Control=0` Prepare | recorded, no device command and no message - ICD 8 |
  | TC50 `Control=1 Mode=7` | `SAR: Start not implemented yet`; the log shows `MODE=7` retained |
  | TC50 `Control=2` | `SAR: Stop not implemented yet` |
  | TC50 `Control=7` | `SAR: TC50 Control 7 undefined` |
  | TC50 from sysid 42 | `SAR: TC50 sysid 42 not MAV_GCS_SYSID`; the repeat 2 s later was logged but **not** announced again |
  | TM50 rate | **5.01 Hz** over 36 s |
  | dataflash | `SARC` has all six TC50s including both refused ones, with sender, component and channel; `SARS` has 181 records |

- **Build**: CubeOrangePlus **1,734,516 B, 231,560 free** (+644 B over 5.1.19), SITL, and
  SITL with `AP_PNU_CAN_ENABLED=0` - the last one is the point of the D14 globals: TM50 still
  compiles and still reports Disconnected when there is no CAN driver at all.

**Known Limitations**

- **No SAR hardware and no KGCS**, so the GCS-side 3 s windows and the single retry
  (ICD 14.6, PNU-GCS's work) are untested.
- Nothing yet consumes `SAR_Ctrl_Seq` - that is step 3d.
- **OPERATIONAL**: KGCS must send TC50 from a system id `MAV_GCS_SYSID` covers (default 255),
  or it is refused with a message naming the parameter. **TC1 never checked its sender**, an
  accepted residual of PNU-ISSUE(D7), so nothing before TC50 depended on that parameter being
  right. See `GCS-002` in `ISSUES.md`.

---

## Tools, 2026-10-30 - the fake SAR and the first shared bus (no version bump)

**Changes**

- `Tools/pnu/sitl_can/sar_frames.py` (the 16 ids and the four frames a SAR transmits, wire
  format only), `fake_sar.py` (SocketCAN I/O and the console), `test_fake_sar.py`.
- **There is no `sar_model.py`.** The PMU needed one because an engine has behaviour; at this
  stage the SAR beats once a second and answers commands, and the observation state machine
  belongs to 3d, where it lands with the FC side that drives it. Inventing it now would have
  meant inventing the parts the ICD leaves TBD.
- The fake answers `0x501`/`0x502` by default, with `--no-respond` to stay quiet and
  `--resp-delay` to move the answer inside or outside the FC's 2 s window.
- `--counter` starts `Raw_Counter` at 777000 in the validated run. ICD 3.3 says the FC's
  `Live_Counter` counts receptions and must never copy `Raw_Counter`; with the fake starting
  at zero the two would agree by accident and prove nothing.
- `intrude` transmits on an FC -> SAR id. `AP_PNUSAR` deliberately leaves those unclaimed, so
  the driver reports a second talker rather than swallowing it.

**Verification**

- **SITL**, the first shared-bus run this project has ever done - fake PMU and fake SAR
  together on one `vcan0` at `CAN_D1_PNU_OPTS = 5`:

  | Drive | What the FC said | Interval |
  |---|---|---|
  | boot | `PNU_CAN: CAN_D1 PMU+SAR ready` | - |
  | first heartbeat | `SAR connected` | 15 ms |
  | `silent` | `SAR disconnected` | **3.058 s** after the last heartbeat, deadline 3,000 ms |
  | `resume` | `SAR reconnected, inspection pending` | 16 ms, **state stayed Disconnected** |
  | `short` | `PNU_CAN: short frame 0x510 dlc 3 (1 dropped)` | - |
  | `param-resp` | `SAR: 0x523 reserved, payload still TBD (1)` | - |
  | `intrude` | `PNU_CAN: unclaimed frame 0x400 (1 seen)` | - |
  | the PMU throughout | `[PMU] Connected!`, **505 of 505 RTRs answered**, 404 commands in 25 s | - |

  A second run at **0.4 Hz** - 2.5 s between beats, inside `T_HB` - produced no disconnect
  across 11 heartbeats, and then `SAR disconnected` 3.027 s after the fake stopped. The
  deadline is a wall clock, as ICD 3.3 words it, and not "three missed beats".
- **Unit tests**: 21 at the time of writing, later 29. The ids and DLCs are checked against
  `SAR_ICD_PNU.md`'s own section 5 table **and** against `AP_PNUSAR.h`, because a fake that
  agrees only with itself proves nothing and the ICD is the document both sides signed.

**Known Limitations**

- **`Live_Counter` was still unobservable** at this point - it leaves the FC only through
  TM 51050, which is 3c.
- The command path was not driven from the FC, because nothing on the FC side transmits
  before 3d. Responses were covered by unit tests only.
- **No SAR hardware.** The 1 Hz on the wire, and its jitter, are the fake's.
- The gimbal was still absent, so `PNU_OPTS = 7` remained untested until the fake gimbal
  landed later the same day.

---

## V5.1.19 - SAR Integration Plan step 3a: the SAR becomes a backend

**Changes**

- **`AP_PNUSAR` is no longer an `AP_CANDriver`.** It is a backend selected by
  `CAN_Dn_PNU_OPTS` bit 2 on protocol 15, so the PMU, the gimbal and the SAR are three
  protocols behind one driver - which is the only arrangement `AP_CANManager` allows on one
  interface.
- **Protocol 17 is retired and NOT reused.** A stored 17 falls through to "no driver" rather
  than silently becoming a different device.
- The connection layer: Heart_Beat `0x510`, the FC-maintained `Live_Counter`, the 3 s `T_HB`
  timeout and `SAR_STATUS` 0 and 1.
- **`Live_Counter` counts what the FC RECEIVED**, not the SAR's own `Raw_Counter`, which the
  heartbeat carries and which this code never reads (ICD 3.3).
- **A reconnecting heartbeat does not restore Ready** (ICD 14.8). It is announced once and the
  state stays Disconnected, because the data contaminated by the outage has not been inspected
  and the release procedure is deferred by the ICD. Until it exists the only way back is a
  power cycle.
- Command, response and navigation ids are named and claimed already, so a real device's early
  traffic is counted rather than reported as unknown.
- `AP_PNUSAR: add the SAR interface control document, Rev1.0` added `SAR_ICD_PNU.md` to the
  repository root.

**Verification**

- **Build only.** Not tested beyond builds at this version; first exercised against the fake
  SAR by the tools work on 2026-10-30.

**Known Limitations**

- No SAR hardware; nothing had driven the connection layer at this version.

---

## V5.1.18 - CAN Update Plan step 2c: the two engine-start interlock windows

`AP_PMUCAN` only; nothing else is touched.

**Changes**

| Added | Where |
|---|---|
| `note_new_tc1()` | stamps both windows, called from `transmit_slot()`'s new-command branch |
| `tc1_is_stale()` | the 500 ms test |
| `start_permitted()` | the 10 s test, and the refusal message |
| `count_start_pair()` | `_engineoncnt++`, stamping the first increment of an attempt |
| `PMUCAN_TC1_STALE_MS` 500, `PMUCAN_STOP_WINDOW_MS` 10000, `PMUCAN_START_REFUSED_WARN_MS` 3000 | `AP_PMUCAN.h`, with the reasoning at the site |

- **TC1 staleness, 500 ms.** `engineonoffstate()`'s counters are a tick timer, not a count of
  operator alternations - the command pair only changes when a new TC1 arrives but the
  function runs at 10 Hz regardless, so a frozen pair kept counting and **a link dying
  mid-burst completed the start on its own about a second later**. Counting now stops.
- **Stop before start, 10 s.** KGCS forces a Stop before a Start, so the FC requires the same
  and refuses a Start that does not follow a recent one - covering the link dying *between*
  the two.
- **Both windows are stamped only where a NEW TC1 is detected**, and that is load-bearing. The
  obvious place to test the Stop alternation is `engineonoffstate()`, which already inspects
  the command pair - and it would be wrong. The pair is frozen between TC1 arrivals, so it
  stays a valid 4/5 Stop alternation from the end of one burst until the first message of the
  next. Testing it at 10 Hz would refresh `_last_stop_pair_ms` continuously and the 10 s window
  would never expire.
- **Constants, not parameters.** The design left this undecided and proposed constants. Both
  numbers come from the KGCS operating procedure rather than from tuning, and neither has room
  to move much, so a parameter would mostly offer a way to break the interlock from a ground
  station.
- **A refused Start reports itself**, rate limited to 3 s because the check is reached at 10 Hz
  for as long as the burst keeps arriving:

  ```text
  PMU: start refused, press Stop first              (no Stop seen this boot)
  PMU: start refused, Stop was 14s before it (limit 10s)
  ```

  **The first Start after any boot is refused until a Stop has been seen.** That is the KGCS
  procedure working as specified, not a defect - but it is the behaviour most likely to be
  reported as one, so the message exists to explain itself.

**Two deliberate deviations, both open for PNU's sign-off - see `PMU-001` in `ISSUES.md`**

- The Stop window is measured from the **Start press**, not from the moment permission is
  checked.
- The staleness guard is symmetric, so a **Stop** burst cut off mid-way no longer completes
  either.

**Bug Fixes**

- The refusal message was 53 characters. MAVLink STATUSTEXT caps at 50, so it arrived as two
  chunks and read as broken text on anything that does not reassemble them. Both messages are
  now under 50, and the reported age is clamped to keep it that way.
- (tools) The fake PMU exited 0.01 s after starting whenever stdin was not a terminal. EOF on
  a redirected stdin was treated as the console's "quit". Invisible when run by hand, fatal
  for any scripted run. EOF now means "there is no console here" unless stdin is a TTY, and
  SIGTERM quits.
- (tools) `tc1_inject.py` died instead of waiting when its endpoint did not exist yet - the
  same mistake as the takeoff watcher's in step 2b. It now waits, bounded by `--link-timeout`.

**Verification**

- **SITL**, driven by `Tools/pnu/sitl_can/tc1_inject.py`, which sends the TC1 bursts KGCS
  would send and **watches `vcan0` itself** for the `ENGONOFF` the FC emits - one process, one
  clock, so the interval needs no correlation between logs:

  | Scenario | Expected | Observed |
  |---|---|---|
  | `start-only` - first Start of a boot, no Stop | refused | **refused**, `PMU: start refused, press Stop first` |
  | `cut-start` - Start burst cut after 2 messages | no start | **no start** after 6 s of watching |
  | `late-start` - Stop, wait 14 s, Start | refused | **refused**, `PMU: start refused, Stop 14s ago (max 10s)` |
  | `stop-start` - the correct procedure | starts | **started, 1.50 s** after the burst began |

- **Re-run independently by PNU 2026-10-29 on their own SITL - every scenario AS EXPECTED.**
- **THE DEFECT WAS REPRODUCED, NOT JUST THE FIX.** With `PMUCAN_TC1_STALE_MS` temporarily
  raised to 600000 to disable guard 1 and nothing else changed, the identical `cut-start`
  scenario **started the engine 1.34 s after the last TC1 arrived**, with no further operator
  input - the bench report of 2026-10-19, reproduced on a desk. Restoring the constant returned
  it to no-start.
- **Interlock duration measured at 1.50-1.55 s** from the first message of the Start burst to
  `ENGONOFF=1` on the wire. The bench measured ~1 to 1.5 s, so this agrees. It is longer than
  the naive 1.0 s the threshold of 10 implies: ~0.1 s goes to the second message making the
  first valid pair, up to 0.1 s to the ENGONOFF slot's phase in the five-slot rotation, and the
  remainder is consistent with an occasional counter reset when a 10 Hz burst is sampled by a
  10 Hz loop. **That last part is a hypothesis, not a measurement.**
- **Build**: CubeOrangePlus, SITL, and SITL with `AP_PNU_CAN_ENABLED=0`.

**Known Limitations**

- **No real PMU, no real engine, no real KGCS.** The injector sends what the KGCS protocol
  specifies, not what KGCS actually emits.
- The LTE link is not simulated, so the message-bunching sensitivity is not exercised -
  `PMU-002`.
- **The numbers are confirmed to behave as designed; they are not confirmed to be the right
  numbers for the aircraft.**

---

## Tools, 2026-10-29 - the fake PMU (no version bump)

**No firmware file changed and no version was bumped.** Every previous CAN Update Plan step
carried a `version.h` bump because it changed the aircraft; this one does not change the binary
at all, so bumping `THISFIRMWARE` would have decoupled the version from what the version
describes.

**Changes**

| File | What it is | Lines |
|---|---|---|
| `pmu_model.py` | the engine, generator and battery - pure state machine, no I/O | 335 |
| `pmu_frames.py` | the five status frames - wire format only, no state | 99 |
| `fake_pmu.py` | SocketCAN I/O, the operator console, MAVLink takeoff detection | 304 |
| `test_pmu_model.py` | 17 tests - the RPM ladder, and every field at the offset `AP_PMUCAN` reads | |
| `test_fake_pmu.py` | 26 tests - RTR dispatch, command decode, the silent trigger, takeoff detection | |

The three-way split is deliberate: the model is testable without CAN, the frames are testable
without a socket, and a second protocol reuses neither. **Raw `AF_CAN` sockets, not
`python-can`**, so there is no dependency to install and the RTR and extended-id handling stays
explicit. `pymavlink` is imported lazily and only for automatic takeoff detection.

**Bug Fixes - five defects found in SITL, all in the takeoff watcher, none in the model or on
CAN. The second was introduced by the fix for the first.**

1. **ILD, the head temperatures and PCL oscillated after takeoff.** `recv_match()` accepts
   `HEARTBEAT` from any source system, and the armed flag was taken from whichever heartbeat
   arrived last. With Mission Planner and KGCS also on the link, `armed` alternated at the
   heartbeat rate, so the engine state flapped GROUND_IDLE <-> FLIGHT. Invisible before
   takeoff, which is why it survived to flight. Fixed by filtering to one system id, plus
   hysteresis on the altitude fallback and treating `LANDED_STATE_UNDEFINED` as no data.
2. **Then takeoff was not detected at all.** The fix above identified the vehicle as the first
   heartbeat that is not `MAV_TYPE_GCS` - a sound filter and an unsound identifier. **The
   vehicle is now identified by its TELEMETRY**: `GLOBAL_POSITION_INT` and `EXTENDED_SYS_STATE`
   are sent by vehicles and by nothing else.
3. **It could not have worked at all as a passive listener.** Two SITL facts neither the fake
   nor the documentation had recorded: `udp:127.0.0.1:14550` is MAVProxy's output, not SITL's;
   and **Copter's default stream rates are ALL ZERO**
   (`GCS_MAVLink_Parameters.cpp:60-70`), so a listener that does not ask receives HEARTBEAT and
   nothing else. The watcher now requests its own streams with `MAV_CMD_SET_MESSAGE_INTERVAL`.
   Both facts were **measured against a live SITL**, not reasoned about.
4. **The watcher died instead of retrying.** SERIAL1 and SERIAL2 (TCP 5762 and 5763) do not
   exist until something connects to SERIAL0, because SERIAL0 is `tcp:0:wait`. Starting the
   fake first got `ECONNREFUSED` and the thread died with a traceback and no other symptom.
   The connection is now retried and the whole loop wrapped.
5. **The engine dropped to ground idle WHILE DESCENDING UNDER RTL.** `MAV_LANDED_STATE_LANDING`
   is reported all the way down, and the airborne test asked whether the state was `IN_AIR` or
   `TAKEOFF` - which looks equivalent to "not on the ground" and is not. **Only an explicit
   `ON_GROUND` now counts as landed.** On a real aircraft that is the only acceptable
   direction: an engine that drops to idle during a descent is far worse than one that holds
   flight power after touchdown.

**Verification**

- **SITL, flown by PNU 2026-10-29 - the whole sequence.** `vcan0`, Mission Planner on SERIAL0
  and KGCS on SERIAL1. Correct: choke valve open and close, the choke crank, Start, the warm-up
  idle, the cooling trip to ground idle, Stop, takeoff, **RTL with landing as the final stage**,
  and **the silent trigger: `silent` while hovering trips the D9 failsafe to RTL, `resume`
  reconnects and clears it**. The failsafe that until now could only be tested by pulling a CAN
  connector is a one-word console command.
- **Unit tests**: 43 offline tests at the time.
- **Confirmed by reading the SITL transport rather than assuming**: `AP_HAL_SITL` hard-codes
  the SocketCAN interface name as `vcan<instance>` (`CAN_SocketCAN.cpp:32`), so the first
  interface is always `vcan0`; `SIM_CAN_TYPE1 = 2` selects SocketCAN, default 1 is multicast
  UDP; and `AP_HAL::CANFrame`'s `FlagEFF`, `FlagRTR` and `FlagERR` are bit-identical to
  SocketCAN's, with `send()` copying `frame.id` through unmasked - **so RTR survives the SITL
  transport in both directions**.

**Known Limitations**

- RPM follows the scripted ladder and is **not** derived from `ENGPCL`, because the ICD gives
  no throttle-to-RPM relation. A manual throttle command is recorded and echoed but moves
  nothing. Deriving a curve would make the fake agree with an invention rather than with the PMU.
- Values marked `MODEL CHOICE` in the source are not protocol facts - GAGE, the BCD DATE, the
  landing transition, the stop ramp.
- No stop compliance, no real motor dynamics, no real PMU firmware behaviour. It does not
  replace the bench; it moves the logic errors off it.

The engine model the fake implements is specified in **Appendix B** below.

---

## V5.1.17 - the PMU failsafe moves out of a logging task

**Changes**

- `failsafe_pmucan_check()` becomes its own `SCHED_TASK` **at priority 92, beside `ekf_check`,
  `check_vibration` and `gpsglitch_check`** - the other 10 Hz safety checks, none of which are
  logging-gated. **The rate is unchanged at 10 Hz on purpose**: PNU-ISSUE(D9)'s ~100-200 ms
  response was measured against it, confirmed on the bench 2026-10-19 by pulling the CAN
  connector and again in SITL 2026-10-29 with the fake PMU's silent trigger.

**Bug Fixes**

- **A logging-free build had no PMU failsafe at all, and said nothing about it.**
  `failsafe_pmucan_check()` was called from `ten_hz_logging_loop()`, which sits inside
  `#if HAL_LOGGING_ENABLED`.
- **Found by reading, not by a failure**, while preparing the SITL silent-trigger test.
- **How exposed was it, honestly: not at all, today.** ArduCopter does not currently build with
  `HAL_LOGGING_ENABLED=0` whatever this file does - `AC_CustomControl.cpp:190` calls
  `AP::logger()` with no guard and the build stops there (verified 2026-10-29, and that failure
  is upstream's, not ours). So no shippable image could have lost the failsafe this way. **The
  coupling was still wrong and the fix still belongs here, but this is a latent structural
  defect that was made safe, not a bug that bit anyone.**

**Verification**

- **Build.**

**Known Limitations**

- The failsafe itself was unchanged; the 5.1.15/5.1.16 bench evidence still stands.

---

## V5.1.16 - two bench fixes: the arming bypass and the startup report

**Bug Fixes**

- **`ARMING_SKIPCHK` bit 13 had NEVER worked, and D9(b)'s design rested on it.**
  `check_failed()` only formats and reports - it **never consults `check_enabled()`** - so a
  check must wrap *itself*, the way `AP_Arming.cpp:1134` and `:1303` do. `pmucan_checks()` did
  not, so bit 13 did nothing and **an aircraft with no PMU could not be armed at all** except
  by disabling every check. Wrong since D9(b) landed in 5.0.x; nothing in step 2 caused it.
  Skipping leaves `PMUCAN_Fail` untouched, so `arm()` still latches
  `pmucan_armed_healthy = false` and the in-flight failsafe stays out of the way - exactly the
  "launched without a PMU deliberately" case D9(b) designed.
- **The one-shot startup report was emitted before anyone was listening.** It fired at a flat
  5 s from the CAN thread; KGCS had not connected, the statustext was dropped, and being
  one-shot it never returned - so **neither `PMU ready` nor the protocol-16 deprecation warning
  was ever seen, and 15 and 16 looked identical on the bench.** It now waits for
  `GCS_MAVLINK::active_channel_mask()` to be non-zero, with **no upper bound**: a GCS connecting
  ten minutes in still gets the line, and if none ever connects there is nobody to tell. A
  one-shot message nobody receives is the silence D6 exists to remove.

**Verification**

- **Bench, 2026-10-19, both fixes confirmed**: `PNU_CAN: CAN_D1 PMU ready` now appears at
  boot, `PNU_CAN: CAN_D1_PROTOCOL 16 is deprecated, use 15` appears on 16,
  `[PMU] Connection Failure!` on an absent PMU, and **`ARMING_SKIPCHK` bit 13 now bypasses the
  check as D9(b) always intended**.
- **Bench, 2026-10-19 (validated in 5.1.15, unchanged here)**: PMU telemetry downlink, KGCS and
  FC command paths, the prearm block with the PMU absent, and the **in-flight failsafe** -
  pulling the CAN connector while armed took the `set_mode_RTL_or_land_with_pause()` branch
  immediately and recovered cleanly on reconnect.
- **Bench, 2026-10-19**: the ~1.0 s engine interlock survived the 10 Hz rework, measured ~1 to
  1.5 s against an expected ~1.2 s (0.2 s to establish the first alternating pair, then 10
  counts at 10 Hz). That closed the main risk of making the rate explicit.

**Known Limitations**

- **STILL UNTESTED: the shared bus.** Every bench run had `CAN_Dn_PNU_OPTS = 1`, so the
  id-based health rewrite - the thing step 2 exists for - had never been exercised on hardware.
  It still has not; the SITL shared-bus runs from 2026-10-30 are not hardware.
- Stop-command timing was outstanding from this bench session and is still not bench-measured.

---

## V5.1.15 - CAN Update Plan step 2: the PMU becomes an `AP_PNU_CAN` backend

**Changes**

- **Protocol 15 now instantiates `AP_PNU_CAN`**, with `CAN_Dn_PNU_OPTS` bit 0 creating
  `AP_PMUCAN` as one of its backends. **The enum value is unchanged and `PNU_OPTS` defaults to
  1**, so an upgrade is a **no-op** for every deployed aircraft: PMU only, exactly as before.
- **16 survives as `PNU_CAN_LEGACY`**, a deprecated alias that warns once per boot, so a bench
  aircraft configured during step 1 keeps working instead of hitting the factory's `default:`
  and silently getting no driver, no parameters and no message. 16 is removed from the
  `PROTOCOL` `@Values` list at the same time: the dropdown is for what an operator should
  *choose*, the enum and factory case for what already exists in a stored configuration.
  **Delete the enumerator, the factory case, the arming case and the warning when the 5.1.x DEV
  series goes OFFICIAL.**
- **The 10 Hz is now EXPLICIT.** It used to be an accident: `TXspin()` ran at 50 Hz and rotated
  five commands, so each *happened* to go out at 10 Hz and nothing said so. D7's interlock is
  calibrated on it - threshold 10 ticks ~ 1.0 s only because `engineonoffstate()` is reached
  once per rotation. Now derived from `PMUCAN_MSG_RATE_HZ` and the driver tick, reproducing the
  old cadence exactly (slot *n* at `tick % 10 == n*2`) while saying why.
- **Health is now keyed on PMU STATUS FRAMES.** `RXspin()` treated *any* successful receive as
  proof of life - harmless on a dedicated bus, but on the shared bus **gimbal traffic would
  have held `PMUCAN_Fail` at CONNECTED with the PMU dead, and `failsafe_pmucan_check()` would
  never have fired.** Only the five PMU status ids feed the leaky bucket now; its thresholds
  and timing are unchanged. **This fix is not optional and is the reason step 2 could not be a
  mechanical move.**
- **The directory layout is untouched, deliberately.** `AP_PMUCAN/AP_PMUCAN.h` keeps its path
  and still declares `PMU_Status` / `PMU_Ctrl_Echo` beside their definitions (D14), so
  `events.cpp`, `AP_Arming_Copter.cpp` and `GCS_PNU.cpp` need no change - **verified by diff**.
  Both globals and their definitions sit *outside* the `AP_PNU_CAN_ENABLED` guard, because
  those files reference them unconditionally.
- **Deviation from the plan, deliberate: protocol 17 is NOT dropped here.** Removing it means
  `AP_PNUSAR` stops being an `AP_CANDriver`, which is step 3's job. Bundling it into the risky
  PMU conversion would have mixed two unrelated changes.
- Dead members the conversion created were removed rather than left (D6): `_can_iface`,
  `sem_handle`, `_thread_name`, `_initialized`, `_driver_index`, `pmucan_period_us`,
  `_AP_PMUCAN_loop_cnt`, `_cmd_idx`, `_rtr_idx`, `RTR_MSG`, `_pmucan_last_send_us`,
  `PMUCAN_SEND_TIMEOUT_US`.

**Verification**

- **Build**: CubeOrangePlus **1,733,336 B**. All five guards compile out, including
  `AP_PNU_CAN_ENABLED=0` at 1,715,412 B. `CAN_Dn_PROTOCOL` 15 now reads `PNU_CAN`.
- **Unit tests**: 10 CubeMars codec tests pass.
- **Bench, 2026-10-19 (reported under 5.1.16, same code path)**: telemetry, command paths,
  prearm, in-flight failsafe and recovery all PASSED.

**Known Limitations**

- **NOT BENCH-TESTED at the time of release.** The release note required it to be run against a
  real PMU before it flew, covering **engine Start/Stop interlock timing, failsafe trigger and
  recovery, and TM1/TM1x content** - all of which the 2026-10-19 bench then did, except the
  shared bus.
- The shared bus (`PNU_OPTS=3`) and Stop-command timing remained outstanding.

---

## V5.1.14 - CAN Update Plan step 1d: HOMING, the Appendix 1 endpoint search

**Changes**

- **`CAN_Dn_PNU_HOME` DEFAULTS TO 0, deliberately.** This routine drives a bulky payload into
  three sets of hard stops with the mechanical clamp *disabled* - **before the zero is found
  that clamp is relative to wherever the mount powered up, so honouring it would prevent ever
  reaching an endpoint** - and the tuning is provisional, with only the 1 s stall dwell settled.
  **Nothing drives into a stop until it is switched on.** With it off the driver says so once
  per boot - `PNU_HOME=0, zero not found - limits are relative` - and the zero is set by hand.
- **MIT mode is mandatory and enforced.** `init()` refuses to arm the sequence unless
  `PNU_MODE=0`, naming it in the message. MIT is the only mode where the host bounds the push
  into a stop: a sweep sends `kp=0, kd=PNU_HKD, v=+/-PNU_HVEL`, which is **velocity-style
  impedance control**, so at stall the torque settles at **HKD x HVEL** - a number the operator
  picks. Position/velocity mode runs a cascaded loop
  whose torque the CAN frame cannot limit at all.
- **Endpoint detection is by ANGLE ONLY** (Appendix 1 item 4) - overcurrent, undervoltage and
  overload are *emergency stops, not endpoint criteria*. An endpoint is "the angle stopped
  changing while motion was still commanded"; any fault status aborts.
- Sequence per axis, **roll then pitch then yaw**: seek a stop, back off 2% of travel, seek
  again and require both readings within `PNU_HRTOL`; repeat the other way; validate
  stop-to-stop travel against twice the mechanical limit within `PNU_HTOL`; move to
  `Theta_mid = (Theta_CW + Theta_CCW) / 2`; confirm motion stopped; zero; verify the feedback
  reads zero. **The idle axes are
  HELD at their power-up angle throughout.**
- **Travel validation is the only runtime check that can catch a `PNU_PMAX` mismatch** - the
  failure that does not fail but silently rescales everything. A factor-of-two travel reading
  is its signature and nothing else in the system would notice.
- **Travel validation is ASYMMETRIC** (settled 2026-10-19). Lower bound is twice
  (mechanical - `PNU_MARG`) = **50 deg on a 60 deg axis**: the mount must reach its own
  operating range, and below that it aborts as obstructed. A measurement between the operating
  and mechanical ranges is **accepted, and `MNT1_*` stays nominal** - limits are *not* derived
  from the measurement, because stop compliance under a heavy payload would make the mount's
  reach vary with how hard it happened to press. **The upper bound stays mechanical +
  `PNU_HTOL`, because compliance only ever reads smaller** - so an over-reading means a false
  endpoint or a PMAX mismatch, not a bigger mount.
- **Per-axis rotation direction: `PNU_DRLL` / `DPIT` / `DYAW`** (0 normal, 1 reversed). The
  mount is still undergoing mechanical design changes, so motor direction is configuration, not
  a source constant. Everything inside `AP_PNUGimbal_Backend` is stored in the **motor frame**
  and the conversion happens in exactly **two places** - `set_target()` in, `get_feedback()`
  out. **Homing is unaffected**: it finds both stops and takes the midpoint, which is
  direction-agnostic.
- **12 new parameters**: `HOME`, `HVEL`, `HKD`, `HKP`, `HSTL`, `HDLT`, `HTOL`, `HRTOL`, `MARG`,
  `DRLL`, `DPIT`, `DYAW`. Phase timeouts are **derived** from travel and velocity rather than
  parameterised, so they cannot be set inconsistently with the speed.

**Bug Fixes - two hazards found while writing it**

- VERIFY originally commanded position 0 *before* confirming the zero had been sent - that
  means the OLD origin, possibly tens of degrees away, and would have lurched the payload
  across its travel.
- HOMING was reachable from a *second* INIT, so clearing a fault **in flight** would have
  re-run the endpoint search mid-air. Homing is therefore **once per POWER CYCLE**, not once
  per INIT - the zero lives in the drive and survives a disable/enable - and is **refused while
  armed** (`hal.util->get_soft_armed()`), because `ARMING_SKIPCHK` bit 16 lets an operator arm
  an unhealthy mount.

**Verification**

- **Build**: CubeOrangePlus **1,734,332 B**. All five guards compile out. 10 codec tests pass.
  29 `CAN_Dn_PNU_*` parameters, none over 16 characters.
- **SITL, 2026-10-30 (after 5.1.23's fix)**: the sequence ran end to end for the first time
  against the fake gimbal.

**Known Limitations**

- **NOT bench-run.** `PNU_HOME` is 0 until the tuning in `GIMBAL-002` is measured.
- The stall threshold, approach velocity and the two gains are provisional and unmeasured.

---

## V5.1.13 - CAN Update Plan step 1c: the gimbal lifecycle state machine

**Changes**

- **INIT -> ALIGN -> RUN, plus MAINTENANCE and FAULT.** `HOMING` is in the enum and
  deliberately not implemented at this version - that is step 1d, and until the Appendix 1
  endpoint search runs, **the zero must be set by hand on the bench**.
- **It lives one layer BELOW the mount**, in `AP_PNUGimbal_Backend`: it runs in the CAN thread
  where feedback arrives, so a fault transition happens *on the frame* rather than a 50 Hz
  mount tick later; it survives `HAL_MOUNT_ENABLED=0` (D13); and a second motor protocol would
  need the same lifecycle unchanged.
- That meant **moving the per-axis target and feedback storage, the mechanical limits and the
  stale-feedback policy up out of `AP_PNUGimbal_CubeMars`**, which now owns the wire format and
  nothing else - every remaining member is a CAN id, a bit layout or a DLC.
- **The lifecycle is NOT the mount mode.** `MAV_MOUNT_MODE_*` says *where to point*; the state
  says *whether the hardware can be pointed*. RETRACT is a targeting mode, not "motors off".
- **ALIGN exists because section 9 requires position control to start from the measured angle.**
  It seeds the command from feedback so the first mount target is approached from where the
  mount *is*, instead of arriving as a step from zero - with a heavy SAR payload that is the one
  thing here that could break hardware.
- **New `CAN_Dn_PNU_SLEW`** (deg/s, default 45, provisional) bounds the approach *and* every
  later move. One mechanism, two jobs, cheaper than ramping stiffness.
- **New `CAN_Dn_PNU_MAINT`** takes the FC completely off the bus so a PC can configure a motor
  over UART. Entering is immediate; **leaving requires a reboot**, and the state is latched at
  `init()` for exactly that reason - the utility can change the CAN id, the mode and the
  encoding ranges, and a mismatch *silently rescales everything*.
- **Arming interlock: `healthy()` is now true only in RUN with every axis fresh.**
  `AP_Mount::pre_arm_checks()` fails on `!healthy()` as `Check::CAMERA`, so an unhomed or
  faulted mount **cannot be armed**. Override is `ARMING_SKIPCHK` **bit 16** (Camera, decimal
  65536) - the same escape hatch D9(b) established for the PMU.

**Bug Fixes**

- **`AP_PNUGIMBAL_ENABLED=0` did not compile**, and it predated this step, because `AP_PNU_CAN`
  sizes its parameter arrays from `AP_PNUGIMBAL_NUM_AXES`. The axis identity moved out of the
  enable guard into `AP_PNUGimbal_config.h` - an aircraft with a PMU and a SAR but no gimbal is
  a real configuration, and AGENTS.md requires the base system to compile with optional features
  disabled.

**Verification**

- **Build**: CubeOrangePlus **1,730,780 B**. **All five guards compile out** -
  `AP_PNU_CAN_ENABLED=0` 1,717,984 / `AP_PNUGIMBAL_ENABLED=0` 1,719,824 /
  `AP_PNUGIMBAL_CUBEMARS_ENABLED=0` 1,721,392 / `HAL_MOUNT_PNUGIMBAL_ENABLED=0` 1,724,660 /
  `HAL_MOUNT_ENABLED=0` 1,656,240.
- **Unit tests**: the 10 codec tests still pass.

**Known Limitations**

- Bench work needs the SAR mass fitted and the zero set by hand. Not done.
- **The state machine never actually ran until 5.1.23 fixed INIT.** See that entry.

---

## V5.1.12 - CAN Update Plan step 1b: `AP_Mount_PNUGimbal`, the mount backend

**Changes**

- **`MNT1_TYPE = 15`** selects a new `AP_Mount` backend for the PNU 3-axis gimbal. `AP_Mount`
  already does FC-attitude stabilisation and **needs no camera**, so the backend inherits mount
  modes, RC targeting, the MAVLink gimbal manager, ROI, the `MNT1_*_MIN/MAX` limits and the
  lead filter, and adds only the stabilisation maths.
- **IT COMMANDS NO MOTORS.** Targets are written all the way through to
  `AP_PNUGimbal_CubeMars`, but that backend transmits nothing until `set_enable(true)` and
  nothing in the tree calls that yet - the lifecycle state machine is step 1c. The whole path
  is exercised with the motors silent.
- **Limits split across two layers, deliberately.** `MNT1_ROLL/PITCH/YAW_MIN/MAX` carry the
  **operating** limits (+/-25 / +/-25 / +/-15) and `AP_Mount` clamps to them; the new
  **`CAN_Dn_PNU_MRLL/MPIT/MYAW`** carry the **mechanical** limits (+/-30 / +/-30 / +/-20) and
  the gimbal backend clamps again as the last thing before a frame is built. A bug in the
  targeting layer cannot drive the payload into the landing skid struts.
- **The mechanical clamp means nothing until homing runs.** The encoder is relative and its
  zero is assumed not to persist, so until step 1d +/-30 in encoder terms is not +/-30
  mechanically. `init()` also rejects a mechanical limit larger than `PNU_PMAX`, which would be
  unreachable and leave the stops as the only protection.

**Verification**

- **Bench-confirmed 2026-10-16** from a dataflash log: `MNT0.Roll` and `MNT0.Pitch` move
  opposite vehicle roll and pitch, which is the AHRS correction and the whole of what step 1b
  set out to prove. **Provable with no new logging code** - `AP_Mount_Backend::write_log()`
  already writes `MNT`, whose *desired* columns are the earth-frame target and whose *actual*
  columns this backend fills with the body-frame demand. **No new log message was needed.**
- **Yaw looked wrong and is not** - see `GIMBAL-003` in `ISSUES.md`: `MNT0.YawB` did not move
  and `MNT0.YawE` read the same as `ANG.Yaw`, because yaw stabilisation goes through
  `MountAngleTarget::get_bf_yaw()`, which subtracts heading **only when `yaw_is_ef` is set**.
  That is the earth-frame yaw lock not being switched on, not a defect.
- **Build**: CubeOrangePlus **1,729,440 B**; `HAL_MOUNT_PNUGIMBAL_ENABLED=0` builds at
  1,728,304 B so the backend costs **1,136 B**, and `HAL_MOUNT_ENABLED=0` still builds at
  1,659,580 B (PNU-ISSUE D13 intact). Registered in `build_options.py` as `Gimbal / PNUGIMBAL`.
- **Unit tests**: the 10 codec tests still pass.

**Known Limitations**

- **Found while implementing: ArduPlane has been unbuildable on this branch since `ed055d2f24`
  (5.0.10)** - `GCS_PNU.cpp` references `PMU_Ctrl_Echo` and `AP::ac_avoid()`, both Copter-only.
  A vehicle gate on the new backend was written and then **removed as unnecessary**: it would
  have protected a build configuration this branch has never supported.

---

## V5.1.11 - CAN Update Plan step 1: `AP_PNU_CAN`, the multi-backend CAN driver

**Changes**

- **Three protocols, one bus, one driver.** `AP_CANManager` binds each interface to exactly
  **one** driver - one interface to many drivers is not supported, and a driver with no
  interface is never allocated at all, so it fails *silently*. `CAN_Dn_PROTOCOL2` does not
  help: it is a DroneCAN-hosted auxiliary slot taking one `CANSensor` with no thread of its own.
- `AP_PNU_CAN` owns the interface, the thread, the parameters and the one place a frame reaches
  the bus; `AP_PNU_CAN_Backend` owns a wire format and nothing else. `AP_PNUGimbal_Backend` sits
  between them as the gimbal-shaped view, so a control layer can drive any motor protocol
  without naming CubeMars.
- **`handle_frame()` now returns `bool`** and the driver stops at the first backend to claim a
  frame - the `MultiCAN` pattern upstream already uses for the CAN rangefinder. **An unclaimed
  frame is counted and reported**, which is how a mis-assigned CAN id gets noticed instead of
  vanishing.
- **`send_frame()` takes the FULL 32-bit id** including `FlagEFF` / `FlagRTR`, because the PMU
  polls with extended RTR frames and the gimbal sends standard data frames.
- **`update()` is handed the driver's tick count**, so every backend derives its rate from one
  clock. The PMU's 10 Hz turned out to be an accident of an undocumented command rotation; that
  must not happen twice.
- **The PMU is untouched on protocol 15 and nothing that flies changes in this version.**
  `AP_PNU_CAN` is on protocol 16 (`PNUGimbal` renamed `PNU_CAN`) so the gimbal stays benchable
  while the PMU conversion waits for hardware.
- **The name carries an underscore on purpose: `PNU_CAN`, never `PNUCAN`.** The two drivers sit
  beside each other everywhere an operator looks - `15:PMUCAN` and `16:PNU_CAN` in the same
  `CAN_Dn_PROTOCOL` dropdown, `PMUCAN:` and `PNU_CAN:` statustexts on the same GCS screen - and
  **M and N are one letter apart in a sans-serif font**. Do not "tidy" it away.
- **New `CAN_Dn_PNU_*` parameters replace 5.1.10's `CAN_Dn_PG_*`**, including
  **`CAN_Dn_PNU_OPTS`**, the device bitmask - bit 0 PMU, bit 1 gimbal, bit 2 SAR, **default 1**.
- **One flat group, not the sibling subgroups the plan assumed.** `AP_SUBGROUPPTR` resolves
  `var_info` from the *class* (`AP_Param.h:165`), so two subgroups pointing at this one object
  would get the same table, and nesting eats so much of the 16-character budget that the gimbal
  parameters become unreadable. All 12 names fit under `CAN_Dn_PNU_`.
- **Parameter index 7 - the old `PG_` group - is retired and NOT reused.** AP_Param stores by
  index rather than by name, so a bench aircraft that saved a `PG_` value would have it read
  back as a different parameter.
- **`CAN_Dn_PNU_TYPE` drops `0:None` and defaults to `1:CubeMars`.** Bit 1 of `PNU_OPTS` now
  answers whether a gimbal is fitted. Two switches for one thing is how a mount ends up silently
  disabled by the one nobody looked at.
- **A one-per-boot line names the running backends** - `PNU_CAN: CAN_D1 Gimbal ready, no PMU`.
  That is what makes a forgotten `PNU_OPTS` bit visible: with bit 0 clear,
  `PMU_Ctrl_Echo.PMUCAN_Fail` stays 0 and reads as **healthy**, so a missing PMU is otherwise
  completely silent.

**Verification**

- **Build**: SITL copter clean, CubeOrangePlus **1,727,948 B**; with
  `--define AP_PNU_CAN_ENABLED=0` it still builds at 1,722,636 B, so the driver costs
  **5,312 B**.
- **Unit tests**: the 10 CubeMars codec tests still pass unchanged.

**Known Limitations**

- Nothing executed. No hardware, no SITL at this version.

---

## V5.1.10 - `AP_PNUGimbal` gets a protocol backend: `AP_PNUGimbal_CubeMars`

**Changes**

- **The structure deviates from `AP_PMUCAN` deliberately.** The 5.1.9 skeleton was one class
  that would have held one protocol. It is now a **frontend plus an `AP_PNUGimbal_Backend`**,
  because the mount is expected to accommodate more than one motor type and only the protocol
  differs between them. A backend owns the wire format and **never touches `_can_iface`**,
  which keeps one place that validates an outgoing frame and one place that counts a failed
  send.
- **`AP_PNUGimbal_CubeMars`** implements the CubeMars GLII family protocol from
  `libraries/PNUGimbal_CAN_Protocol_Type_CubeMars.md`: all three control modes (MIT,
  position/velocity, velocity), the four universal commands (enable / disable / zero / clear
  errors), and the common feedback frame.
- **PROTOCOL LAYER ONLY.** No stabilisation loop, and not an `AP_Mount` backend at this version.
  `set_target()` exists and nothing in the tree calls it, so the driver transmits nothing until
  a control layer does.
- **New parameters, `CAN_Dn_PG_*`** - a subgroup on `CANDriver_Params` at index 7, the same
  mechanism PiccoloCAN uses for `PC_`. `CAN_Dn_PG_TYPE` defaults to **0 (None)**, so
  `CAN_Dn_PROTOCOL = 16` on its own still does nothing: selecting a CAN protocol must not start
  commanding motors.
- The five encoding limits (`PMAX`/`VMAX`/`KPMAX`/`KDMAX`/`TMAX`) are **parameters, not
  constants**, because they MUST match what the vendor PC utility wrote to the motors. A
  host/device mismatch **does not fail** - it silently rescales every command and every reading,
  which is the worst failure mode this protocol has.
- **Feedback carries only four bits of motor identity** (the upper nibble of D0 is the status
  code), so motor IDs are restricted to **1..15 and required distinct** at init, and all three
  motors share one Master ID. The manual's prose says you can read all eight bits of D0 as an
  ID; its own table says you cannot.
- **Nothing is commanded until a target is set, and nothing while disabled.** Section 9 requires
  position control to start from the measured current angle, so a zero-initialised target must
  never reach the wire. `set_enable(false)` also invalidates the targets, because the mount will
  have moved while disabled.

**Verification**

- **Unit tests**: the codec is verified against the manual's own published command vectors in
  `libraries/AP_PNUGimbal/tests/` - four MIT, two position/velocity, two velocity, plus
  saturation, round-trip and feedback decode. **10 tests, all passing.** Two of the manual's MIT
  vectors are **not** reproduced and cannot be - its +/-6 rad/s rows do not decode to +/-6 at
  the +/-200 range it states. That divergence has its own test, so a bench disagreement points
  at the manual rather than at this code.
- **Build**: SITL copter clean, CubeOrangePlus **1,727,364 B**. With
  `--define AP_PNUGIMBAL_ENABLED=0` it still builds at 1,722,636 B - so the whole driver,
  skeleton included, costs **4,724 B** and the guard is intact.

**Known Limitations**

- **What the manual does not specify was not invented**: no command period, no feedback rate, no
  loss timeout, no watchdog interval, no acknowledgment, no runtime mode switch. All seven are
  listed at the top of the backend so a later session does not fill them in with a plausible
  default. See `GIMBAL-001` and `GIMBAL-004`.
- `AP_PNUGIMBAL_LOOP_HZ` is **still 100 and still unchecked** - the manual specifies no command
  period at all, so it needs measuring.

---

## V5.1.9 - skeletons for two new CAN drivers: `AP_PNUGimbal` and `AP_PNUSAR`

**Changes**

- Both speak **private CAN protocols, NOT DroneCAN**, in the same shape as `AP_PMUCAN` - their
  own thread created in `init()`, nothing on the vehicle scheduler.
- Registered as `AP_CAN::Protocol` **16** (`PNUGimbal`) and **17** (`PNUSAR`). Slots in
  `AP_CANManager`, factory cases behind `#if`, and both listed in `ArduCopter/wscript`.
- **STRUCTURE ONLY, because the ICDs were not yet available**: `rx_spin()`, `tx_spin()`,
  `handle_frame()` and `send_frame()` were stubs marked `TODO`, with no parameters, no `CAN_Dn_PROTOCOL` `@Values` entry and no vehicle-side
  consumers.
- The skeletons carry this project's own lessons rather than copying `AP_PMUCAN` verbatim:
  **DLC validation before reading any field** with a rate-limited short-frame report (D6),
  **initialisers on every member** (D1/D10), a note **not to add write-only counters** (D6), and
  a reminder to **confirm endianness and say so at the site** if no byte swap is needed (D15).
- **Design intent recorded in both headers** (2026-10-15): `AP_PNUGimbal` drives three CubeMars
  motors and carries **no camera**; it stabilises the SAR device that `AP_PNUSAR` will drive.

**Bug Fixes**

- **Adding protocol enum values breaks exhaustive switches** - `-Werror=switch` caught
  `AP_Arming.cpp`, which now lists both beside PMUCAN's existing no-op case.

**Verification**

- **Build.**

**Known Limitations**

- Values 16/17 could collide with future upstream protocol numbers, exactly as `PMUCAN = 15`
  might; watch this on the next ArduPilot bump. 16 was later reused as the deprecated
  `PNU_CAN_LEGACY`; 17 was retired in 5.1.19 and must not be reused.

---

## V5.1.8 - backward-compatibility fix for KGCS; D10 is FC-complete

**Changes**

- **Tracking, video source and IR palette no longer report as failures on a Gremsy.** They had
  already left the FC for GCS-direct routing, but still produced `CAM: mount rejected ...`
  **every 10 s, forever**, because the GCS keeps sending TC2 and nothing on that payload can
  serve them. That mattered beyond the wording: `report_cam_unsupported()` shares one rate
  limiter, so three permanent warnings would have **crowded out genuine faults** - destroying
  the signal D10 Stage 1 exists to provide.
- All four GCS-direct functions now announce themselves **once** at `MAV_SEVERITY_INFO` and then
  stay silent: `CAM: <function> is GCS-direct on this mount`.
- **A Viewpro that genuinely declines still warns** - the gate is on the payload, not on the
  return value, so a real fault on a payload that should work is never silenced.
- Renamed `KGCS-direct` to **`GCS-direct`** in the four notices and in the code (`GCS_DIRECT_*`,
  `report_gcs_direct()`) - the ground station driving them is PNU-GCS. "KGCS interface" now
  means the TC2/TM2 ICD; "KGCS" means the product.

**Verification**

- **Verified by reading the tree, not assumed: KGCS-to-VIO routing already works.**
  `MAVLink_routing::get_targets()` reads the **generated** `mavlink_get_msg_entry()` table, so
  any dialect message carrying `target_system`/`target_component` routes correctly with nothing
  hard-coded. `PARAM_EXT_SET` (323) and `COMMAND_LONG` for `USER_4` are in the staged dialect
  and do carry those fields. A message addressed to the camera's component fails
  `process_locally` - ArduPilot's own compid is 1 - and falls through to `forward()`.
  Preconditions: the VIO heartbeating (it does), the links differing (they do), and
  `MAVn_OPTIONS` bit 1 (`NO_FORWARD`) being clear.
- All seven PNU-KAL messages checked and unaffected - none carries a target field, so they are
  broadcast and FC-handled.
- **Build**: `./waf copter` clean, zero warnings, **1,722,228 B**. Also builds with
  `HAL_MOUNT_VIEWPRO_ENABLED=0` (1,717,352 B) and `HAL_MOUNT_ENABLED=0` (1,653,516 B).

**Known Limitations**

- **Not bench-tested.**
- Two consequences, both meaning *no* code or parameter change: the msg 285 suppression is
  correctly keyed per backend (KGCS only ever flies a Viewpro, which suppresses it), and
  **`NO_FORWARD` must NOT be set on the VIO link** - `PARAM_EXT_ACK` carries no target fields,
  so acks would be blocked and every palette/source change would look like a failure.

---

## V5.1.7 - Stage 3 bench-confirmed; the FC-side work on D10 is COMPLETE

**Verification**

- **Bench, 2026-10-13: `zoomLevel` follows the active EO/IR source.** Switching the main source
  switches the reported value, so the camera does the selection itself and no sensor check was
  needed in the FC. This was the last thing that could have made Stage 3 wrong:
  `AP_Mount_Viewpro` is sensor-aware internally, so had the VIO reported EO zoom while the
  operator watched IR, TM2 would have carried a number that was not what it claimed to be.
- Both ranges fit TM2's `int8_t` field: EO reaches 30x in super-resolution (matching the ICD's
  `MIN:1, MAX:30`), IR reaches 8x. Only combine mode at 240x would overflow, and it is not used.

**Changes**

- **The bench aid is kept but disabled**: `AP_CAMERA_MAVLINKCAMV2_ZOOM_DEBUG` defaults to **0**;
  set it to 1 to report zoom, focus and the reading's **age** to the GCS every 2 s. The age field
  is the point - it separates a live value from a stale one, which a raw number cannot. The decode
  is permanent, so only the reporting is conditional and the off build is byte-identical to having
  no debug code at all. Same pattern as `GCS_VIEWPRO_IR_DEBUG` in `GCS_PNU.cpp`.

**Known Limitations**

- A more expensive route using the payload app on component 26 was considered and is **not
  needed** - recorded in `ISSUES.md` under D11 because the idea is sound and will come up again.

---

## V5.1.6 - D10 Stage 3: TM2 reports real zoom on a Gremsy

**Changes**

- **TM2's `Zoom_POS_FB` now carries real zoom on a Gremsy.** Bench measurement showed the VIO
  reports `CAMERA_SETTINGS.zoomLevel` in **zoom times**, not the percentage the MAVLink spec
  defines - 1.00 at wide, 30.00 at full tele in SR mode, matching TM2's ICD range of 1..30
  exactly. That removed both obstacles at once: no percentage conversion, and no `int8_t`
  overflow.
- **Implemented as three layers, so no shared library learns a Gremsy-specific fact:**

  | Layer | Does | Vendor-specific? |
  |---|---|---|
  | `GCS_Common.cpp` | routes `CAMERA_SETTINGS` - **one `case` label**, the only core-file cost | no |
  | `AP_Camera_Backend.h` | `virtual bool get_reported_zoom_level(float&)`, default false | no |
  | `AP_Camera.{h,cpp}` | frontend forwarder | no |
  | `AP_Camera_MAVLinkCamV2` | decodes msg 260, polls it, serves the **raw** value | no - never claims to know the units |
  | `AP_Q30::get_tm2_zoom_times()` | mount first (Viewpro), then camera - **interprets as times** | yes, and this is where the strategy says it belongs |
  | `GCS_PNU.cpp` | TM2 asks `AP_Q30` instead of the mount directly | - |

- **Polled, not streamed.** The VIO answers a request rather than broadcasting, so the backend
  requests at 1 Hz with a 3 s staleness timeout. If the camera stops answering,
  `get_reported_zoom_level()` returns false and TM2 falls back to 0 instead of holding a frozen
  reading.
- **Only `MAV_CMD_REQUEST_MESSAGE` is sent.** The VIO was observed answering both that and the
  superseded `MAV_CMD_REQUEST_CAMERA_SETTINGS` (522), so the legacy form was dropped.
- **`NaN` is rejected explicitly.** `zoomLevel` is a MAVLink2 extension field and is
  legitimately absent on a camera that does not know its zoom.
- **Bonus fix, vendor-neutral:** `send_camera_settings()` now forwards what the camera actually
  reported. Upstream sends `NaN` placeholders, so a standard GCS saw "zoom unknown" even while
  the camera was reporting it.

**Bug Fixes**

- **Found while implementing: `CAMERA_SETTINGS` was never routed to `AP_Camera` at all**, so any
  backend decode would have been dead code. `GCS_Common.cpp` routed only `DIGICAM_CONTROL`,
  `GOPRO_HEARTBEAT` and `CAMERA_INFORMATION`. Fixed with one `case` label. This also means
  ArduPilot's `request_camera_information()` may never have worked on this payload:
  `CAMERA_INFORMATION` arrives because the VIO **broadcasts** it.

**Verification**

- **Bench, 2026-10-13** for the zoom units measurement.
- **Build**: `./waf copter` clean, zero warnings, **1,722,152 B** with the debug off,
  1,722,328 B with it on. Also builds with `HAL_MOUNT_ENABLED=0` (1,653,516 B),
  `AP_CAMERA_ENABLED=0` (1,695,896 B) and `AP_CAMERA_MAVLINKCAMV2_ENABLED=0` (1,720,704 B).

**Known Limitations**

- **TM2 itself not bench-tested at this version** - on hardware `Zoom_POS_FB` should track 1-30
  on EO and 1-8 on IR, and the one-shot `CAM: zoom not reported` warning should stop appearing.
- **Accepted risk, recorded at the code site:** a spec-compliant camera reporting a true
  percentage would be misreported as times. TM2 is a PNU message on PNU aircraft with known
  payloads. Revisit if a third camera type is ever fitted.
- **Known, pre-existing, not changed:** `GCS_PNU.cpp:102` casts `(int8_t)zoom_times`, which
  **truncates** - a camera reporting 29.97 at full tele sends 29. The Viewpro path has always
  done this. Rounding instead would change what goes on the wire, so it is an ICD decision.
- **Worth submitting upstream.** ArduPilot currently cannot read camera zoom at all - the
  routing gap, the decode, the accessor and the `send_camera_settings()` placeholder are one
  coherent gap, none of it PNU-specific.

---

## V5.1.5 - D10 Stage 2b closed by NOT implementing it in the FC

**Changes**

- `AP_Q30::fc_handles_absolute_zoom()` (later renamed `mount_is_viewpro()`) returns true only
  when the mount is `Type::Viewpro`, the one backend whose `set_zoom()` reads `ZoomType::PCT` as
  zoom **times**. The `Tracking_CMD` 21-24 EO branch sends its absolute zoom only in that case.
  Anywhere else the FC sends **nothing** and notes once per boot:
  `CAM: absolute zoom is GCS-direct on this mount`.
- Reason: `ZOOM_TYPE_RANGE` is a percentage of the camera's *full* range, and that range is
  **mode-dependent**, selected by `C_V_ZM_MODE` - an extended parameter **the FC cannot read**,
  since ArduPilot implements no `PARAM_EXT_*`:

  | `C_V_ZM_MODE` | Maximum |
  |---|---|
  | 0 combine | **240x** (`C_V_ZM_CB_LV` idx 0-21) |
  | 2 super-resolution | **30x** (`C_V_ZM_SR_LV` idx 0-11) |

  So converting `EO_zoom_times` to a percentage needs a divisor of 240 or 30 depending on a value
  the FC cannot see; at 100% in combine mode the camera would go to 240x, not the 30x the operator
  asked for. (Incidentally `_Max_zoom_EO = 30` matches the SR-mode maximum exactly, which suggests
  that constant never described the Viewpro - see `CAM-002`.) KGCS drives absolute zoom directly
  with `MAV_CMD_USER_4` "zoom to level", in times.
- **A rate-pulse fallback was rejected**: it would fight the command KGCS is sending. Two sources
  commanding one camera is worse than one source doing less.
- **`VIO_MAVLink_Messages.md`** was added to the repository root - the message reference
  extracted from Gremsy PayloadSDK 3.2.0 source.

**Verification**

- **Build.** Not bench-tested at this version.

---

## V5.1.4 - first version validated against real Gremsy VIO hardware

**Verification**

- **Bench, 2026-10-13.** A Gremsy VIO was connected and driven from Mission Planner.

  | Device | vendor / model | Firmware |
  |---|---|---|
  | Gimbal (`MNT1_TYPE=6`) | `GREMSY` / `VIO` | 7.8.7.0 |
  | Camera (`CAM1_TYPE=6`) | `Gremsy` / `Vio Payload G1` | 18.4.1.3 |

  The two firmware versions differ, confirming the gimbal and camera are genuinely separate
  devices rather than one unit answering on two component IDs.
- **D10 Stage 2a validated on hardware with zero code changes**: with the VIO's camera component
  set to 100 and `CAM1_TYPE=6`, ArduPilot finds the camera and zoom works through Mission
  Planner. `CAMERA_CAP_FLAGS_HAS_BASIC_ZOOM` is **effectively proven** -
  `AP_Camera_MAVLinkCamV2::set_zoom()` returns false *before transmitting* when that flag is
  clear, so zoom reaching the camera means the flag is set.
- **Both remaining ACTION ON PNU questions are now ANSWERED** - the identity strings above, and
  the capability flag.
- **Gimbal control from Mission Planner's slew interface - all paths verified**: rate slew on
  all three axes (a clean passthrough, so 1 deg/s really is 1 deg/s - **not a defect**); Set
  Neutral (**converted by the base class, not native** - the gimbal never sees a "neutral"
  command, only an angle); point down to pitch -90 deg, confirming physical convention and that
  `MNT1_PITCH_MIN = -90` permits full nadir.
- **The dual-GCS compatibility strategy is now hardware-validated**: slew, Set Neutral,
  point-down and zoom all work from Mission Planner against a Gremsy while KGCS convention stays
  confined to `AP_Q30`. Until this session that was a reasoning claim only.

**Bug Fixes**

- **Upstream defect found on the bench**: the `"Camera: ..."` statustext was printed on every
  `CAMERA_INFORMATION`, and the VIO broadcasts that message unsolicited, so it spammed one
  statustext per broadcast to every link. `_got_camera_info` was set *after* the print and never
  read. Now printed once. **Worth submitting to ArduPilot** rather than carried as a divergence.

**Known Limitations**

- **Gremsy firmware defect recorded**: the yaw fields of `GIMBAL_DEVICE_INFORMATION` are sent in
  degrees where msg 283 specifies radians, giving `MNT1_YAW_MAX` a default of
  18334 = `degrees(320)`. Roll and pitch are correct. See `GCS-003` in `ISSUES.md`.
- **Aircraft settings required**, which the firmware cannot apply itself - the full table is in
  `README.md` section 8: `MNT1_PITCH_MIN`/`MAX` in physical convention (Viewpro -90 / 45, the
  Gremsy VIO bench-verified at -90 / 15); `MNT1_YAW_MIN`/`MAX` set explicitly to -180 / 180 on a
  Gremsy, to override the bad default the gimbal supplies; `CAM1_TYPE` 4 for Viewpro and 6 for
  Gremsy, load-bearing for the KGCS camera path since 5.1.3 where before it only served a
  standard GCS; and a Gremsy VIO's camera component set to 100, not its default 101, because
  ArduPilot instance 0 searches for 100 and `AP_Q30` hardcodes instance 0.
- **Point-down does not test the 5.1.2 pitch relocation.** On a Gremsy
  `pitch_target_is_reversed()` returned false from the base class even *before* the relocation,
  so Mission Planner was always correct here. **The relocation's real test is Viewpro + Mission
  Planner**, which is where pitch was inverted and should now be right. Still not done.

---

## V5.1.3 - D10 Stage 2a: camera calls routed through `AP::camera()`

**Changes**

- The six camera functions (zoom, focus, record, picture, tracking, video source) now go through
  `AP::camera()` instead of `AP::mount()`, so **`CAM1_TYPE` selects the destination** - 4
  (Mount) reaches a Viewpro exactly as before, 6 (MAVLinkCamV2) reaches a Gremsy camera
  component the mount cannot address at all.
- **It is not the dual-dispatch the earlier plan assumed**: `AP_Camera_Mount` already forwards
  to `AP_Mount`, so one route serves both payloads. A try-mount-then-fall-back-to-camera scheme
  would have been actively pointless: the fallback calls `AP_Camera_Mount`, which calls back
  into the very mount that just failed.
- `get_zoom_times()` and `IR_Color_Change()` stay on `AP::mount()` - neither exists in the
  `AP_Camera` interface at all.
- **`set_camera_source` is wrapped in `AP_Q30::set_video_source()`** because
  `AP_CAMERA_SET_CAMERA_SOURCE_ENABLED` resolves to `SIYI || XACTI || VIEWPRO` - a future
  Gremsy-only build would not have the function at all.
- **`AP_Q30_ENABLED` now requires `AP_CAMERA_ENABLED`** as well as `HAL_MOUNT_ENABLED`.

**Verification**

- **Build**: `./waf copter` clean, zero warnings, **1,721,584 B** (+240 B over 5.1.2). Verified
  `--define AP_CAMERA_ENABLED=0` builds at 1,695,892 B and `--define HAL_MOUNT_ENABLED=0` at
  1,653,160 B.

**Known Limitations**

- **Not bench-tested at this version.** The Viewpro no-regression claim rests on `CAM1_TYPE=4`
  routing back into identical code.
- **NEW OPERATIONAL DEPENDENCY - `CAM1_TYPE` now matters to KGCS.** Before Stage 2a the KGCS
  camera path depended only on `MNT1_TYPE`. Now a wrong or zero `CAM1_TYPE` silently disables
  KGCS camera control on a Viewpro that otherwise looks healthy.
- **Zoom units deliberately not converted** - that only bites at `CAM1_TYPE=6` and needs the
  VIO's maximum zoom, which MAVLink cannot report. Deferred as Stage 2b.
- **Still outstanding from 5.1.2**: `MNT1_PITCH_MIN` -45 -> -90 and `MNT1_PITCH_MAX` 90 -> 45 on
  the aircraft.

---

## V5.1.2 - analysis, groundwork and the pitch relocation

**Changes**

- Pitch reversal moved to accommodate the general convention of gimbals; the previous reversal
  now resides in `AP_Q30.cpp`. This fixes inverted pitch for Mission Planner and AUTO missions
  on a Viewpro. Five files: `AP_Mount_Backend.{h,cpp}` (hook and flip removed),
  `AP_Mount_Viewpro.h` (override removed), `AP_Q30.cpp` (negates at the call site),
  `GCS_PNU.cpp` (TM2 comment).
- The ACTION ON PNU regarding the Gremsy protocol is **partly** answered: IR palette, EO/IR
  source and camera component ID are answered; `CAMERA_CAP_FLAGS` and the vendor/model strings
  were still open at this version.
- The dual-GCS compatibility strategy was recorded - now in `README.md`.

**Verification**

- **Build**: clean at 1,721,348 B, and with `HAL_MOUNT_ENABLED=0` at 1,653,164 B.

**Known Limitations**

- **REQUIRES a parameter change on the aircraft: `MNT1_PITCH_MIN` -45 -> -90 and
  `MNT1_PITCH_MAX` 90 -> 45.** The firmware cannot do this itself. Flying with the old pair
  clips KGCS pitch to 45 deg down and allows 90 deg up, past the mechanical stop.
- **Not bench-tested.** The bench order when hardware is next available is in `README.md`.

---

## V5.1.1 - D10 Stage 1: stop fabricating camera values

**Changes** - seven changes across six files. Nothing here changes routing, so Viewpro behaviour
is unchanged except where a value was previously fabricated.

| # | Change | Where |
|:-:|---|---|
| 1 | `get_zoom_times()` becomes `bool get_zoom_times(uint8_t, float&)` - the ArduPilot out-param idiom its sibling `get_attitude_euler()` already uses. The base class returns `false` and writes nothing instead of fabricating `0.0f` | `AP_Mount_Backend.h`, `AP_Mount.{h,cpp}` |
| 2 | `_zoom_times` gains its missing initialiser; the Viewpro override returns `false` until the gimbal has actually reported | `AP_Mount_Viewpro.{h,cpp}` |
| 3 | All 27 camera calls check their return and report via one rate-limited helper, `report_cam_unsupported()` | `AP_Q30.{h,cpp}` |
| 4 | TM2 reports zoom honestly. **The wire format is unchanged** - 0 still goes out, because `Zoom_POS_FB` has no "unknown" encoding and adding one is an ICD change, exactly the call D12 made for TM5 | `GCS_PNU.cpp`, `GCS.h` |
| 5 | TM2 is suppressed entirely when no gimbal is configured (`get_mount_type(0) == Type::None`), where every field would be zero | `GCS_PNU.cpp` |
| 6 | `EO_zoom_pct` renamed `EO_zoom_times` with the PCT-means-times trap documented at the declaration | `AP_Q30.cpp` |
| 7 | `_current_zoom_EO` / `_current_zoom_IR` hold their last known value when zoom is unavailable, instead of being overwritten with a fabricated 0 | `AP_Q30.cpp` |

**Design points worth not re-deriving**

- **The rate limit is not optional.** KGCS streams TC2 at ~10 Hz, so on a mount without camera
  support *every* call fails on *every* tick. One message per 10 s with the first always
  reported - the same shape, and the same interval, as D6's PMU short-frame message.
- **One shared limiter, not one per function**, deliberately. The operator needs to learn "this
  mount does not do camera commands", not receive an itemised list.
- **The zoom readback in `IR_operation()` reports nothing on failure**, on purpose. It runs at
  the TC2 rate and TM2 already announces the same condition once, on the edge.
- **TM2's zoom warning has a 10 s grace period** (`PNU_CAM_ZOOM_GRACE_MS`). A working Viewpro
  reports zoom only after its first telemetry frame, so an edge evaluated from boot would warn
  on *every* startup and then immediately recover.

**Verification**

- **Build**: `./waf copter` clean, zero warnings, **1,721,424 B** (was 1,720,608 B, so Stage 1
  costs **+816 bytes**). The D13 invariant still holds: `--define HAL_MOUNT_ENABLED=0` builds at
  1,653,156 B.

**Known Limitations**

- **Not bench-tested** - no hardware was connected, so the Viewpro no-regression claim is a
  build-and-reasoning claim only.
- `_current_zoom_EO` / `_current_zoom_IR` are **write-only** - assigned in `IR_operation()` and
  read nowhere in the tree, the same situation as the D6 PMU counters. Kept rather than deleted
  so the keep-or-remove call stays with PNU. See `PMU-003`.

---

## V5.1.0 OFFICIAL - the Copter-4.7.1 migration closed

**Changes**

- Closed the V5.0.8 -> Copter 4.7.1 migration. All 8 numbered steps applied, both free-floaters
  closed as not-applied, and **13 of the 15 PNU-ISSUEs resolved**. Left open: **D10** and
  **D11**.
- The step map, the substantive deviations from V5.0.8 and the step-7 defect fixes are in
  **Appendix A** below.

**Verification**

- **Build and bench** across the 5.0.x series; see the per-issue records in `ISSUES.md`.

---

## V5.0.15 and earlier

| Version | Content |
|---|---|
| **5.0.15** | Issue 9(b) resolved. All issues except 10/11 now resolved. 10 and 11 decided to be resolved after 5.1.0. Building as "heli" model is blocked due to fatal errors it may cause |
| **5.0.14** | Issues 13 and 14 resolved together |
| **5.0.13** | Issue 7 resolved |
| **5.0.12** | Issue 1 resolved |
| **5.0.11** | Issue D6 resolved. Issue 15 was added during the analysis of D6, but also resolved |
| **5.0.10** | Issue D5 resolved but found new Issue D14. **ArduPlane, Rover and Sub have been unbuildable since `ed055d2f24` in this version** |
| **5.0.9** | Issue D1 status flipped - reviewed but not closed - but Viewpro worked fine. Issue D2 resolved. Issue D3 resolved: **do not go back to a previous version, this change is critical**. Viewpro bench findings recorded |

---

## Appendix A - the V5.0.8 migration: steps, deviations and defect fixes

Historical record. It is kept because applying a V5.0.8 snapshot file wholesale would silently
revert decisions made here, and because the step map explains why the tree is shaped as it is.

### The 8 migration steps

| # | Step | Files | Needs | Unblocks |
|:---:|---|---|---|---|
| 1 | MAVLink dialect | `Forced Submodule File/pnu_kal.xml`, `Tools/pnu/stage_mavlink_defs.sh`, `wscript` | - | 2, 4, 5, 7, 8 |
| 2 | Enum & ID registry | `ModeReason.h`, `AP_Logger.h`, `AP_Arming.h`, `AP_CAN.h`, `ap_message.h`, `GCS.h`, `AP_Arming.cpp` | 1 | 4, 5, 6, 7, 8 |
| 3 | Gimbal driver | `AP_Mount.{cpp,h}`, `AP_Mount_Backend.{cpp,h}`, `AP_Mount_Viewpro.{cpp,h}` | - | 5, 7 |
| 4 | PMU CAN stack / version.h | `AP_PMUCAN/` x6, `AP_CANManager.{h,cpp}`, `wscript` (PMUCAN line only), `version.h` | 1, 2 | 6, 7 |
| 5 | Camera adapter | `AP_Q30/` x2, `AP_SerialManager.cpp`, `wscript` (Q30 line only), `Copter.h` (include + `AP_Q30 q30`) | 1, 2, 3 | 7 |
| 6 | PMU failsafe | `events.cpp`, `Copter.h` (failsafe bit + decl), `Copter.cpp` (10 Hz call) | 2, 4 | - |
| 7 | GCS handler bodies | `GCS_PNU.cpp` (bodies), `GCS_Common.cpp` (3 hooks), `GCS.h` (D12 edge latch) | 1, 2, 3, 4, 5 | 8 |
| 8 | Object avoidance | `UserCode.cpp`, `APM_Config.h` | 1, 2, 7 | - |
| - | NMEA output | `AP_NMEA_Output.{cpp,h}` | - | **NOT APPLIED** |
| - | Vehicle tuning | `config.h` | - | **NOT APPLIED** |

### Files that must never be taken wholesale from the snapshot

`git diff v5.0.8-snapshot` is **not** a to-do list - 30 files already differ deliberately.
Before taking any file whole, check it is a pure addition:

```
git diff --stat HEAD v5.0.8-snapshot -- <file>      # 0 deletions => safe to take whole
```

| File | Would be lost |
|---|---|
| `ArduCopter/Copter.cpp` | 3x `static_assert(OFP_VER... == FW_...)` (step 4, D4); mount task kept at **50 Hz** (D8) |
| `ArduCopter/Copter.h` | `AP_Q30 q30` member behind `#if AP_Q30_ENABLED` (D13); `failsafe.pmucan` and `failsafe.pmucan_armed_healthy` bits (D9) |
| `libraries/AP_PMUCAN/*` | the whole step-4 cleanup; 4 vendored `pmucan_*.hpp` were **deleted**; DLC validation (D6), endianness comments (D15), global declarations (D14), engine-interlock send check (D7) |
| `libraries/AP_Mount/AP_Mount_Backend.{h,cpp}` | `suppress_gimbal_device_attitude_status()` (D8a); the `get_zoom_times()` out-param signature (D10 Stage 1). **Deliberately carries NO pitch sign flip** - re-adding one double-negates KGCS and inverts every standard GCS |
| `libraries/AP_Mount/AP_Mount.{h,cpp}` | the `get_zoom_times()` out-param signature (D10 Stage 1) |
| `libraries/AP_Mount/AP_Mount_Viewpro.{h,cpp}` | `suppress_gimbal_device_attitude_status()` override; D1 markers; `_zoom_times` initialiser and the `get_zoom_times()` validity test |
| `libraries/AP_SerialManager/AP_SerialManager.h` | IOMCU renumber deliberately **not** applied |
| `libraries/AP_OSD/AP_OSD_ParamSetting.cpp` | `"Q30"` padding deliberately **not** applied |
| `libraries/GCS_MAVLink/GCS_Common.cpp` | upward-proximity block deliberately **not** commented out; the handler bodies live in `GCS_PNU.cpp`, only 3 hooks remain here (D5); plus one `case MAVLINK_MSG_ID_CAMERA_SETTINGS` label (D10 Stage 3) |
| `libraries/GCS_MAVLink/GCS_PNU.cpp` | PNU-only file; the step-7 defect fixes and `#if` guards; the D10 Stage 1 TM2 zoom-truth and no-gimbal gate |
| `libraries/AP_Q30/AP_Q30.{h,cpp}` | `send_cmd_speed()` **and** `send_cmd_angle()` negate pitch at the call site; `AP_Q30_ENABLED` guard and the D14 global declarations; the 27 return checks and `report_cam_unsupported()`; camera calls routed through `AP::camera()` and `set_video_source()` |
| `ArduCopter/UserCode.cpp` | `#if HAL_PROXIMITY_ENABLED && AP_AVOIDANCE_ENABLED` guard around the OA block |
| `ArduCopter/events.cpp` | D9(a) recovery-clear fix and D9(b) arm-time latch gate; `LOGGER_WRITE_ERROR` portability fix |
| `ArduCopter/AP_Arming_Copter.{h,cpp}` | `pmucan_checks()` prearm warning and the arm-time healthy latch (D9b) |
| `libraries/GCS_MAVLink/GCS.h` | `OFP_VER_*`; the D3 dialect `#error` guard; the D12 `prev_prx_failed` latch; the D10 `prev_zoom_unavailable` latch; PNU handler declarations |
| `libraries/AP_Q30/AP_Q30_config.h` | PNU-only file - the `AP_Q30_ENABLED` flag (D13), which also requires `AP_CAMERA_ENABLED` since Stage 2a |
| `libraries/AP_Camera/AP_Camera_MAVLinkCamV2.{h,cpp}` | the one-shot guard on the `"Camera: ..."` statustext; the `CAMERA_SETTINGS` decode, 1 Hz poll, `get_reported_zoom_level()` and the `send_camera_settings()` override. All of it upstream-submittable |
| `libraries/AP_Camera/AP_Camera.{h,cpp}`, `AP_Camera_Backend.h` | the `get_reported_zoom_level()` accessor and its backend virtual - deliberately unit-neutral |
| `libraries/AP_PNU_CAN/*` | PNU-only files - the shared CAN driver (5.1.11) |
| `libraries/AP_PNUGimbal/*` | PNU-only files - `AP_PNUGimbal_Backend`, `AP_PNUGimbal_Homing`, `AP_PNUGimbal_CubeMars` + codec tests |
| `libraries/AP_Mount/AP_Mount_PNUGimbal.{h,cpp}` | PNU-only files - the `MNT1_TYPE=15` mount backend (5.1.12) |
| `libraries/AP_Mount/AP_Mount.{h,cpp}`, `AP_Mount_config.h`, `AP_Mount_Params.cpp` | `PNUGimbal = 15` in the `Type` enum, its factory case, `HAL_MOUNT_PNUGIMBAL_ENABLED`, and `15:PNUGimbal` in the `MNT1_TYPE` `@Values` |
| `libraries/AP_PNUSAR/*` | PNU-only files |
| `libraries/AP_CANManager/AP_CANManager_CANDriver_Params.cpp` | the `CAN_Dn_PNU_` subgroup at index 8 (index 7 retired, not reused), and 15/16 added to the `PROTOCOL` `@Values` list |
| `libraries/AP_CANManager/AP_CAN.h`, `AP_CANManager.{h,cpp}` | `PNU_CAN = 15`, `PNU_CAN_LEGACY = 16` (deprecated alias), and their factory cases |
| `libraries/AP_Arming/AP_Arming.cpp` | the PNU protocols listed in the `AP_CAN::Protocol` switch - required to compile under `-Werror=switch`, zero runtime effect |
| `Tools/scripts/build_options.py` | the `Camera / Q30` build option (D13) and `Gimbal / PNUGIMBAL` (5.1.12) |
| `ArduCopter/version.h` | the DEV version and the release note describing what it carries |
| `README.md`, `CHANGELOG.md`, `ISSUES.md` | these files - never taken from the snapshot |

Most other deviations are KAL -> PNU / PNU-KAL comment renames, which are cosmetic but still
make a wholesale copy a regression.

### Substantive deviations from V5.0.8, with reasons

| Deviation | Why |
|---|---|
| `SerialProtocol_IOMCU` renumber skipped, `"Q30"` OSD padding skipped | `SerialProtocol_Q30` was deleted in V5.0.6; the renumber only broke param compatibility |
| 4 `pmucan_*.hpp` deleted (1163 lines) | vendored libuavcan v0; only 3 constants were used, all identical in `AP_HAL::CANFrame` / `CANIface` |
| Mount task kept at 50 Hz | `AP_Mount_Viewpro::update()` self-throttles to 100 ms, so gimbal traffic is 10 Hz either way; at a 10 Hz task rate the period *equals* the throttle and late ticks cause 5 Hz bursts. See D8 |
| msg 285 suppression made opt-in | V5.0.8 suppressed it for every gimbal, not just Viewpro. See D8 |
| `GCS.h` dead CAM macros removed, `OFP_VER_*` tracked against `version.h` | were stale/unused; guarded by `static_assert` in `Copter.cpp` |
| `AP_PMUCAN` fixes | dropped-frame at RX budget, dead branch, `&` -> `&&`, `RXdrain()` extraction, named constants, ctor init, `TXspin` void |
| `send_proximity()` upward-distance block **not** commented out | V5.0.8 wrapped it in `/* Currently, no upward sensor */`. `AP_Proximity::get_upward_distance()` already returns false when no backend supplies one, so the comment-out is a no-op here and a silent regression for `AP_Proximity_RangeFinder` / `_MAV` / scripting users |
| OA sender/handler guarded `#if HAL_PROXIMITY_ENABLED && AP_AVOIDANCE_ENABLED` | `GCS_Common.cpp` is core; `AC_Avoid` and `AP_Proximity` are optional. Without it a proximity-disabled build hits the `try_send_message()` default case, which spams "Sending unknown message" and panics in SITL |
| step 8: `copter.avoid.` -> `avoid.` | inside a `Copter` member function; `copter.` is the global instance and redundant |
| step 8: tabs -> 4 spaces in the added lines | V5.0.8 mixed tabs and spaces in both hunks |

### Step 7 defects fixed while applying the V5.0.8 GCS block

The block itself now lives in `GCS_PNU.cpp` (D5); these fixes travelled with it. None change the
wire format of any ICD message except where stated.

| Defect | Fix |
|---|---|
| `CAM_ATTITUDE_STATUS.Yaw_REL_ANG = CAM_ATTITUDE_STATUS.Pitch_IMU_ANG = yaw * 10;` - copy-paste typo breaking the `X_REL = X_IMU` pattern of the two lines above it. `Pitch_IMU_ANG` carried **yaw**, and `Yaw_IMU_ANG` was never assigned, so TM2 reported it as 0 forever | assign `Yaw_IMU_ANG`. **Changes what KGCS receives** in two TM2 fields |
| `send_message_flcc_gcs_object_avoidance_status()` called `proximity->distance_min_m()`, `distance_max_m()` and `get_horizontal_distances()` **before** the `proximity == nullptr` check | null check moved to the top |
| `handle_gcs_flcc_object_avoidance_cmd()` dereferenced `AP::ac_avoid()` with no null check | added |
| TM12 logged `Load_Current` twice - the `ICMD` column got `Load_Current` instead of `Current_Control_Command` | log-only |
| TM13 labels `FLMJ,FLMN` were fed `Version_FLCC_Sub_Number, Version_FLCC_Main_Number` - major and minor swapped | log-only |
| `Zoom_POS_FB` cast `(int16_t)` into an `int8_t` ICD field | cast `(int8_t)` |
| `AP::logger().Write()` calls unguarded | wrapped in `#if HAL_LOGGING_ENABLED` |
| `GCS_DEBUG` / `GCS_DEBUG_PRINT` defined and never used; `extern PREV_CAM_CMD` declared and never used | removed |
| `get_horizontal_distances()` return value ignored, `dist_array.valid(i)` never consulted, sector loop hard-coded to `8` | gate on `sensor_failed()` + check the return + skip invalid sectors + `PROXIMITY_MAX_DIRECTION`. See D12 |
| hard-coded 1000 / 1500 cm OA thresholds | `PNU_OA_ALERT_DISTANCE_CM` / `PNU_OA_WARN_DISTANCE_CM` - see D12 |
| tabs, commented-out `//Debug only - remove later` blocks, commented-out legacy angle-compare block | removed / converted to 4 spaces |

Left alone on purpose: the `warning_level |= 2` / `|= 1` then `> 2 -> 2` clamp (obscure but
correct - alert wins) and `MAV_SEVERITY_CRITICAL` on the avoidance on/off statustext (operator
feedback KGCS relies on).

### Step 8 notes

- `userhook_MediumLoop()` runs at 10 Hz with a 75 us budget (`Copter.cpp:267`). Both calls only
  set bits in the per-channel deferred-message mask, so the cost is trivial.
- `USERHOOK_INIT` fires from `system.cpp:132`, long after `GCS::_singleton` is set, so the
  `gcs()` writes there are safe. The two fields it zeroes are already zero from static init - it
  is documentation, not a fix.
- `Object_Avoidance_Mode` is recomputed every tick from `proximity_avoidance_enabled()`, which is
  `_proximity_enabled && (AVOID_ENABLE & AC_AVOID_USE_PROXIMITY_SENSOR)`. **So with
  `AVOID_ENABLE` bit 1 clear, KGCS gets "Avoidance ON Level n" from the TC4 handler but TM5 keeps
  reporting mode 0.** That is correct - TM5 reports what is in force, not what was asked for -
  but it is a confusing setup trap worth checking on the bench.
- `gcs().send_message()` broadcasts to **every** channel, so a second GCS on another link also
  receives TM2/TM5 (~520 B/s combined). Harmless - MAVLink ignores unknown ids - but it is
  bandwidth spent on a link that cannot use it.

### Free-floaters - reviewed, deliberately NOT applied

Both carry an in-file note; list them with `grep -rn "PNU-NOT-APPLIED" libraries/ ArduCopter/`.

| File | V5.0.8 change | Why not applied |
|---|---|---|
| `ArduCopter/config.h` | `LAND_DETECTOR_ACCEL_MAX` 1.0f -> 3.0f | Probably needed for gas-engine vibration, but it relaxes a safety threshold past upstream's own WoW-corroborated `land_detector_scalar = 2`. Belongs in the board hwdef, not the vehicle source, and needs flight-log evidence first |
| `libraries/AP_NMEA_Output/*` | Korean drone-ID / UTM rewrite | Comments out `HAL_NMEA_OUTPUT_ENABLED` in the `.cpp` only -> fails to build wherever the feature is off; deletes GPRMC and PASHR but keeps their bits; passes a double to `%d`; hardcodes the station ID and the 1 Hz rate; non-standard VTG. Re-specify as separate PNU work if needed |

Open question for the NMEA decision: is any serial port on the aircraft set to
`SERIALn_PROTOCOL = 20` (NMEAOutput)? If not, this is dead code and the issue closes.

---

## Appendix B - the fake PMU engine model, as specified

Specified by PNU 2026-10-27, closed against `PMU CAN Comm Protocol.md` and PNU's answers
2026-10-29. The ICD is an English rendering of the PMU's Korean PDF, written by PNU; the fake is
built from that, not from `AP_PMUCAN::handle_frame()`, so it does not merely reproduce our own
decoder's assumptions.

### RPM ladder. No step may be skipped.

| State | RPM | Throttle | Entered by | Load current | Head temps |
|---|---|---|---|---|---|
| STOPPED | 0 | 0% | boot, Stop, cold-start abort | - | decay to 25 at 5 degC/s |
| CHOKING | ramp to 1000, hold 2 s, then 0 | 8% | Start with **choke closed** | - | - |
| CRANK | 1000, hold 2 s | 8% | Start with **choke open** | - | - |
| WARM-UP idle | ramp to **4200** over 1 s, hold | 8% | 2 s at 1000 elapsed | - | climb 25 -> 100 at 5 degC/s |
| GROUND idle, cooling on | **5000** | 13% | head temps reach **80** | **6.3 A** | continues climbing to 100 |
| FLIGHT | **6200** | 50% | takeoff detected **from 5000 only** | **87.5 A** | climb to **180** at 5 degC/s |
| COLD-START ABORT | -> 0 | 0% | takeoff attempted below 5000 | - | decay to 25 |

CHOKING leaves the engine **stopped**: it reaches 1000 rpm for 2 s and stops, and the status word
must still read as not-running afterwards. Ceiling is ~6500 and the model never exceeds 7000 even
at 100% throttle; above 6500 sets the over-speed bit rather than clipping silently.

**Battery and generator are tightly coupled** - same voltage, same current. The flight load is
87.5 A and *something* carries it: the engine's generator while the engine runs, the battery the
instant it stops. That is what makes the cold-start abort observable - RPM falls to zero, ILD
stays at the flight load, and **IBAT goes to -87.5 A (raw -875), negative for discharge**, which
is the only place in the whole model where IBAT is not zero.

`System_Voltage` is **48.0 V at all times**. `Battery_Temp` and `PMU_Temp` are **0** -
deliberately not modelled. `Fuel_Quantity` is **100** and the Fuel Low bit is held clear, because
the real aircraft has no fuel sensor.

### `PMU_Status.PMU_Status` - the 16-bit status word

**NOT decoded anywhere in the FC today**; `handle_frame()` stores it whole and `GCS_PNU.cpp`
forwards it whole. Written down because the fake has to generate it and nothing else in the tree
records it.

| Bit | 1 means | 0 means |
|---|---|---|
| 0 | Manual throttle | PMU auto throttle |
| 1 | Engine is in **starting** mode | after starting, or not starting |
| 2 | Engine is **stopping** | after stop, or already stopped |
| 3 | Choke valve **closed** | choke valve open |
| 4 | Cooling fan ON | cooling fan OFF |
| 5 | *reserved* | |
| 6 | Engine RPM too high (> 6500) | |
| 7 | Engine stopped from unknown reason | |
| 8 | Fuel low | |
| 9 | Engine exceeded MTBF, needs overhaul | |
| 10 | Engine cylinder high-temperature warning | |
| 11, 12 | *reserved* | |
| 13 | Battery overcurrent warning | |
| 14 | Battery undervoltage warning | |
| 15 | Battery overvoltage warning | |

**Bits 13, 14 and 15 come from the ICD, not from the 2026-10-27 specification**, which listed
11-15 as reserved; PNU confirmed that was a slip in that message, so the ICD stands. The ICD gives
no numeric threshold for bits 6 and 10, so the 6500 rpm and 230 degC figures are PNU's and the
fake uses them as the trip points.

**There is no "engine is running" bit.** Bit 1 is set only *during* the start, bit 2 only *during*
the stop, and both read 0 once the engine is up. Running is inferred from the RPM range, and
**that inference belongs to KGCS, not to the FC** - confirmed by PNU 2026-10-29. Over-speed (bit
6) is the same division: it is how KGCS annunciates an abnormal generator, and the FC's only job
is to carry the word intact. **So the FC passing `PMU_Status` through undecoded is the design, not
an omission.**

### Scales, signs and the four things the ICD records that are nowhere else

- **Scale is 0.1, not x100.** Every INT16 analog field - TEMP, IBAT, TEMP1, TEMP2, ILD, VBUS,
  GCMD, GAGE, PTEMP - is `physical = raw * 0.1`. The FC itself applies no scale at all, so the
  conversion remains entirely KGCS's. `Throttle_Position_Report` (PCL) and `Fuel_Quantity` (GAS)
  are `INT8` and carry **raw percent**, scale 1.0.
- **`IBAT` is positive for CHARGING, negative for DISCHARGING.** Only ILD and IBAT are measured,
  and the generator's output is inferred: `generated = ILD + IBAT`. While the engine runs the fake
  holds IBAT at 0, by PNU's instruction.
- **The cold-start abort latches** and needs a fresh Start.
- **The cooling-device current is 6.3 A, raw 63.** The original figure was 6.25 A, which is raw
  62.5 and does not exist at 0.1 A resolution. The pair 6.25 A / 87.5 A at 48 V is 300 W / 4200 W,
  so the round numbers were always the watts. Every other quantity lands exactly: 48.0 V -> 480,
  87.5 A -> 875, -87.5 A -> -875, 25 degC -> 250, 80 -> 800, 100 -> 1000, 180 -> 1800,
  230 -> 2300. All well inside INT16.
- **The PMU never transmits on its own.** Status is strictly RTR-request / Data-response, which is
  what `_rtr_id[]` and the five-slot rotation do. The fake PMU must be RTR-driven, not
  free-running - and the silent trigger therefore means *stop answering RTRs*, which is a truer
  failure mode than a dropped broadcast.
- **`HOURCNT` is in SECONDS.** The ICD says so explicitly - "despite its name". Our field is called
  `Engine_Hour_Count` and the MAVLink field `HOURCNT`, both of which read as hours. The FC only
  forwards it raw so there is **no FC bug**, but KGCS must divide by 3600, and nothing in the FC
  should ever present this value as hours.
- **The ICD's bit rate of 500 kbps does not apply here.** The CubeMars motors have no option but
  1 Mbit/s, so the whole of CAN1 runs at 1 Mbit/s and the PMU is reconfigured upward to match.
  Confirmed by PNU 2026-10-29 - the ICD figure is superseded, not overlooked.
- **`ICMD` width is inferred, and its type and scale are `TBD` in the ICD.** We decode it as INT16,
  which is the only width that fits, but the signedness and scale are assumed. It is a
  developer-debug field; the fake echoes the last BATCTRL into it and nothing should depend on its
  value.
- `MJ` and `MN` are **packed BCD** - `0x12` is version 12, not 18. The FC forwards them raw. The
  fake reports MJ = 1, MN = 0, which reads identically in BCD and binary, so the choice sidesteps
  the encoding rather than exercising it.

### `AP_PMUCAN` cross-checked against the ICD, 2026-10-29. Clean.

The ICD warns twice that the PDF prints field *order* without byte offsets, and says not to
finalize a decoder on the printed left-to-right order alone. **Our decoder's offsets match that
order in all five frames**, and the 5.1.16 bench run read sane values from real hardware, which is
the capture validation the ICD asks for:

| Frame | ICD order | `handle_frame()` offsets | |
|---|---|---|---|
| BATSTS | BSTS, TEMP, IBAT, GAGE | 0:2, 2:4, 4:6, 6:8 | match |
| ENGSTS | TEMP1, TEMP2, RPM, GAS, PCL | 0:2, 2:4, 4:6, 6, 7 | match |
| AUX1STS | ICMD, ILD, VBUS, GCMD | 0:2, 2:4, 4:6, 6:8 | match |
| AUX2STS | HOURCNT, RSV, PSTS, PTEMP | 0:3, (3 skipped), 4:6, 6:8 | match |
| VERSTS | DATE, MN, MJ, RSV | 0:4, 4, 5, (6:8 ignored) | match |

Also confirmed: the ICD's instruction 2 - *"frames with an invalid DLC must not overwrite the
latest valid values or valid reception timestamps"* - is already satisfied, because the D6
short-frame check returns before `_pmu_frames_seen` and `_last_pmu_frame_ms` are touched.

### Defaults chosen by this project, not specified by PNU

Each is a one-line change: `Engine_Hour_Count` increments whenever RPM > 0;
`Current_Control_Command` and `Battery_Quantity_Command` echo the last BATCTRL received; bit 1 is
held from Start until the warm-up idle RPM is reached and bit 2 for the stop ramp; the cold-start
abort latches, needing a fresh Start, and sets bit 7.
