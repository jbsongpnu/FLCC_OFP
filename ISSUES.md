# ISSUES - PNU-KAL FLCC OFP

Technical issues, pending engineering decisions, known risks and the resolved-issue history.
Current status and plan are in `README.md`; the version-by-version record is in `CHANGELOG.md`.

## Identifiers

- **`PNU-ISSUE D1`-`D15`** are the original migration issue ids. **They are never renumbered**,
  and each has a `PNU-ISSUE(<id>)` marker at the code site. List them with:

  ```
  grep -rn "PNU-ISSUE" libraries/ ArduCopter/
  ```

- New issues use subsystem identifiers: `PMU-nnn`, `GIMBAL-nnn`, `SAR-nnn`, `GCS-nnn`,
  `CAM-nnn`. These are documentation ids; they have no code markers unless stated.

## Contents

1. [Open Issues](#1-open-issues)
2. [Pending Engineering Decisions](#2-pending-engineering-decisions)
3. [Known Risks and Unverified Assumptions](#3-known-risks-and-unverified-assumptions)
4. [Resolved Issues](#4-resolved-issues)

---

# 1. Open Issues

## GIMBAL-001 - the driver assumes the motors feed back autonomously

| | |
|---|---|
| **Status** | OPEN. **Blocks step 3f**, and therefore 3g. Status by part: C1 initial communication detection **HARDWARE VERIFIED**; cold-start reproducibility **HARDWARE VERIFIED**; C1 sustained communication verification **HARDWARE VERIFIED** - three axes, 6/6 answered probes, worst gap 93-102 ms; stage C2-A, the INIT probe and the initial current-position hold, **RUN ON HARDWARE 2026-12-14 AND FAILED** (A11-A14) - the FC commanded no movement and `GIMB.Cmd` never changed, but two of three axes travelled about 30 deg each to their mechanical stops at the configured `PNU_PVEL`. Cause narrowed to the drive's position-command reference (H2); mechanism unidentified. The signed-velocity reading H1 is **REFUTED** by the V5 bench observation (A15.1). A revised three-axis C2-A that zeroes all three drives before the hold is **IMPLEMENTED** (A17), gated by `CAN_Dn_PNU_GZRO` which defaults to 0, and **stage C2-A stationary zero-position holding PASSED ON HARDWARE 2026-12-15** under the recorded bench configuration and tuned motor gains (A18): three axes within 0.05 deg of the local zero for 53.4 s of RUN, `GIMB.Cmd` exactly 0.0 on all 8166 samples, no FAULT. The 2 deg movement abort and the all-axis DISABLE were verified **separately**, in the aborted 2026-12-15 13:33 run (A18.1 stage C). **Still UNVERIFIED: normal loaded stabilisation, controlled position changes (C2-B), full communication timing compliance, and SAR `ATT_FRESH`.** The single-motor diagnostic of A16 is **RETIRED**. **P4 repeat and endurance verification is COMPLETE and PASSED, 2026-12-15** (A20): **seven runs totalling 2250.17 s of RUN**, six repeats plus one continuous **1812.16 s** hold, all three axes within **0.07 deg** of the local zero throughout, `GIMB.Cmd` exactly 0.0 on all 338,600 HOLD/RUN records, `Stat` `0x1` throughout, **no unexpected FAULT and no movement abort**, and **21 of 21 zero confirmations succeeded** including from starts displaced up to 12.68 deg. The growing Yaw oscillation **did not recur** and Yaw RMS fell over the long run. **P4 evidence is operator-supplied and externally analyzed; no BIN file was read here** (A20 provenance note). **The A18.8 traceability defect is CLOSED for P4**: the firmware stamps githash `0b2dcbd8`, whose production source is identical to the baseline `4610d97110` (A20.1). `GZRO` SITL and unit-test regression are **COMPLETE, 14 of 16 cases** (A19); **S3 and S12 remain NOT RUN** (A19.9). **Still UNVERIFIED after P4:** normal shutdown from RUN (`GIMBAL-010`, and all seven logs end in RUN), mechanical centre and absolute reference (`GIMBAL-007`), continuous torque limiting (`GIMBAL-006`), motor temperature and continuous-duty qualification (**asked for by the P4 procedure and not supplied**), Yaw feedback timing, SAR ICD 14.7 40 ms `ATT_FRESH`, controlled position changes (**C2-B NOT IMPLEMENTED**), loaded stabilisation, absolute SAR pointing accuracy, and stage 5 Pos-Vel homing (**NOT IMPLEMENTED**). **C2-A success is NOT flight-readiness qualification.** Yaw's RX rate of 90.17 Hz against 100 Hz commanded, with a 110.009 ms worst Gap, is what still blocks 3f. Automatic Zero Setting remains prohibited outside `GZRO` |
| **Component** | `libraries/AP_PNUGimbal/AP_PNUGimbal_Backend.cpp`, `AP_PNUGimbal_CubeMars.{h,cpp}` |
| **Versions** | present since 5.1.13; exposed by the fake gimbal 2026-10-30; stage B instrumentation, stage C1 commissioning, the C1 hardening (D1-D3) and stage C2-A all added 2026-12-07 within V5.1.31; first hardware run of C2-A 2026-12-14, FAILED; C2-A PASSED 2026-12-15 after motor gain tuning; P4 repeat and endurance PASSED 2026-12-15 on githash `0b2dcbd8` |
| **Related** | `SAR-001`, `GIMBAL-004`, `GIMBAL-006` (torque bound), `GIMBAL-007` (mechanical origin), `GIMBAL-009` (log coverage), `GIMBAL-010` (no normal shutdown), `CHANGELOG.md` V5.1.23 |

**A NOTE ON DATES.** Every bench run and every firmware change recorded in this issue happened
on **2026-12-07**. An earlier revision of these sections dated some of them 2026-12-08, which
was wrong; the dates were normalised against the commit record. Same-day runs are therefore
distinguished by **event name** - *first boot*, *stage B run*, *first C1 run*, *cold-start C1
run* - and not by date.

**Description and impact.** `AP_PNUGimbal_Backend` treats feedback as a stream and faults when
none arrives for `AP_PNUGIMBAL_FB_TIMEOUT_MS` (500 ms). With the fake gimbal in
`--fb-mode per-command` - feedback only in reply to a command - the driver faults **523 ms after
the enable, every time**, because nothing keeps the conversation alive between the enable and the
first motion command, and motion is only sent in RUN. With `--fb-mode periodic --fb-rate 50` the
same build reaches RUN and streams normally.

**Root cause.** `PNUGimbal_CAN_Protocol_Type_CubeMars.md` sections 1 and 9.6 both record that
**the manual never says what triggers a feedback frame**, and this project refused to invent it.
The driver was written assuming autonomous feedback.

**Required verification - on real motors, in this order.**

1. **The feedback trigger**, before the rate. Enable one motor, send nothing, and watch the bus.
   Does it report on its own, or only in answer to a command?
2. **The rate**, if it is autonomous.

The procedure for both is the **single-motor bench commissioning checklist** at the end of this
issue.

**If the motors only answer commands**, two consequences follow: `AP_PNUGimbal` needs a
keep-alive, and **step 3f's 40 ms `ATT_FRESH` budget has to be re-derived** - ICD 14.7 makes an
ATT source older than 40 ms an automatic observation termination, which needs at least 25 Hz.

**`GIMB` is one of the two instruments, and its limits are specific.** `GIMBAL-005a` stage 1 logs
a per-axis `FCnt`, which is incremented in `handle_frame()` on **every accepted frame** and not by
the logger, so `dFCnt / dTimeUS` between any two rows of the same `I` is a valid **average
feedback rate as processed by the FC** - independent of the roughly 45 Hz row rate, and continuous
across a feedback timeout. `Age` and `Val` show a dropout directly.

What `GIMB` cannot give is **per-frame intervals, jitter, or anything lost before
`handle_frame()`**: driver-level drops, the `AP_PNU_CAN_RX_MAX_FRAMES` 24-frame /
`AP_PNU_CAN_RX_MAX_TIME_US` 1500 us drain budget, and bus errors are all invisible to it. Its
timestamps also carry roughly 90 Hz thread jitter, because `rx_spin()` discards the hardware
`rx_time_us`. **A raw CAN trace remains necessary** for exact inter-frame intervals, jitter and
pre-FC losses - and a discrepancy between the trace rate and `dFCnt / dTimeUS` is itself a useful
result, because it quantifies FC-side loss.

What it measures today is **the fake**: no CubeMars motor has ever turned, so the trigger question
- do the motors report on their own or only in answer to a command - is untouched by it.

**One consequence is already closed.** Because the rate is unknown and the driver tick is not, any
detector that counted ticks as observations was reading the same sample repeatedly. `homing_stalled()`
did exactly that until `c99f88122b` (2026-12-06) gated it on `feedback.frame_cnt`. That removes the
hazard without measuring anything - the rate is still unknown, and every interval expressed in
milliseconds still needs it.

**Remaining limitation.** A green SITL run is not evidence about the real motors. The fake says
loudly which trigger mode it is using, every time it starts and in every status line, for exactly
this reason.

---

### Single-motor bench commissioning checklist, 2026-12-07

For the first real CubeMars **GL60 II KV28**, one motor, 24 V bench supply. Reviewed against
source on 2026-12-07 and corrected by PNU the same day; the corrections are recorded inline
because several of them were assumptions this checklist originally carried.

**What this test can and cannot deliver.** It answers the trigger question above and gives first
contact with a real drive. **It cannot be a Pos-Vel RUN test.** `run_state_machine()` leaves INIT
only through `all_axes_enabled()`, which loops **all three** axes and requires each to have
`feedback.valid` and status `0x1`. With one motor, two axes never report, so RUN is unreachable
and the mount times out into FAULT after `AP_PNUGIMBAL_INIT_TIMEOUT_MS` (5000 ms). There is no
single-motor mode, no axis-count parameter, and duplicate motor ids are refused by
`protocol_init()`. That five-second window is the test.

#### Verified source behaviour this procedure relies on

| Claim | Source |
|---|---|
| INIT needs all three axes enabled; one motor therefore ends in `FAULT (init timeout, no feedback)` at 5 s | `AP_PNUGimbal_Backend.cpp:277`, `:317` |
| After the clear and enable flush (~2 ticks), the FC **transmits nothing** in INIT - `allow_motion()` is false and `_pending` is 0 | `AP_PNUGimbal_Backend.h:260`, `AP_PNUGimbal_CubeMars.cpp:280` |
| After FAULT and the disable flush the FC is **permanently silent** - `allow_transmit()` returns `any_pending()` | `AP_PNUGimbal_Backend.cpp:373` |
| No motion command can be constructed without `MNT1_TYPE = 15`: `target_valid` is set only by `set_target()`, whose only caller is `AP_Mount_PNUGimbal`. ALIGN's `seed_commanded_from_feedback()` sets `commanded` but **not** `target_valid` | `AP_PNUGimbal_Backend.cpp:626`, `AP_Mount_PNUGimbal.cpp:58` |
| `check_feedback_timeout()` **does** run during INIT but **cannot** cause FAULT there. It clears `valid`, warns once, and calls `invalidate_origin()`, which returns early with no message when nothing was homed. INIT always runs its full 5000 ms | `AP_PNUGimbal_Backend.cpp:170`, `:637`, `:689` |
| `MSTID = 0` is fully supported. The only validation is `> 2047` plus the command-id collision check, and `handle_frame()` compares `(frame.id & MaskStdID) != _master_id` with no special case | `AP_PNUGimbal_CubeMars.cpp:147`, `:430` |
| `PNU_HOME` must be `0`. Outside MIT, `homing_supported()` fails, `init()` returns false and **the gimbal backend is never constructed** | `AP_PNUGimbal_CubeMars.cpp:313` |

#### Step 0 - read and photograph the utility

Record **CAN bitrate**, **Master ID**, **motor CAN ID**, **control mode**, **PMAX/VMAX/TMAX** and
the **Overcurrent** setting. The utility shows no status feedback, so this screen is the only
record of what the drive believes.

#### Step 1 - parameters

| Parameter | Value | Note |
|---|---|---|
| `CAN_P1_DRIVER` | 1 | |
| `CAN_P1_BITRATE` | **conditional** | see below. **Not assumed** |
| `CAN_D1_PROTOCOL` | 15 | not 16, deprecated |
| `CAN_D1_PNU_OPTS` | 2 | gimbal only |
| `CAN_D1_PNU_TYPE` | 1 | CubeMars |
| `CAN_D1_PNU_MODE` | 1 | Pos-Vel |
| `CAN_D1_PNU_MSTID` | **0** | matches the observed `0x00`; supported |
| `CAN_D1_PNU_ROLID` | **1** | the fitted motor, observed `0x01`. **This is the fourth, spare motor, not an installed drive** - see A15 |
| `CAN_D1_PNU_PITID` | 2 | unanswered, must be distinct |
| `CAN_D1_PNU_YAWID` | 3 | unanswered, must be distinct |
| `CAN_D1_PNU_PMAX` | 1.2 | must equal the utility value |
| `CAN_D1_PNU_VMAX` | 3 | must equal the utility value |
| `CAN_D1_PNU_TMAX` | 10 | must equal the utility value |
| `CAN_D1_PNU_PVEL` | 60 | unused here; `init()` requires `> 0` |
| `CAN_D1_PNU_SLEW` | 45 | unused here |
| `CAN_D1_PNU_HOME` | **0** | mandatory outside MIT |
| `CAN_D1_PNU_HVEL` | 10 | not read when `HOME = 0` |
| `CAN_D1_PNU_MAINT` | 0 | `1` keeps the FC off the bus entirely |
| `MNT1_TYPE` | **0** | critical - `15` would feed targets |
| `LOG_DISARMED` | **1** | not `2` (off on USB), not `3` (discarded if never armed) |

**Axis mapping rather than motor reconfiguration.** Setting `ROLID = 1` leaves the drive at its
observed `0x01` and makes it axis 0, logged as `GIMB.I = 0`. No utility write is needed, which
removes a class of "did the setting take" doubt.

**Conditional - CAN bitrate. Do not assume 1 Mbps.** Earlier GL60 II bench configurations used
500 kbps; the intended integrated PNU bus uses 1 Mbps. There is no FC-side detection and a
mismatch produces no communication and **no diagnostic message**. Set `CAN_P1_BITRATE` to whatever
the drive actually uses - `500000` or `1000000` - and test at that value. If it is 500 kbps,
record that the drive must be rewritten to 1 Mbps as a separate deliberate step before it joins
the PMU and SAR. **Do not change the drive bitrate as part of this test.**

**Conditional - Master ID.** `0x00` is supported and needs no workaround. For Pos-Vel the command
ids are `0x101`/`0x102`/`0x103`, so the collision check passes. Note for the integrated bus only:
`0x000` is the highest-priority arbitration id, so the gimbal would always win arbitration against
the PMU and SAR. Harmless on a gimbal-only bench bus; a deliberate decision later, not a change now.

#### Step 2 - mechanical, before any power

**The absence of FC motion commands is not proof that the shaft cannot move.** `UNIVERSAL_ENABLE`
(`0xFC`) and `UNIVERSAL_DISABLE` (`0xFD`) are **unverified hardware behaviour** - no CubeMars
drive has ever received either from this firmware, and a drive may begin holding an internal
setpoint on enable.

- Motor fixtured. **Shaft free and unloaded, no payload, nothing in the swept path.** Hands clear.
- **Current-limit the bench supply** to a low value. It is the only *verified* energy bound
  available: the drive's own Overcurrent setting is exactly what `GIMBAL-006` says is unverified.
- Power switch within reach. Treat the shaft as live from FC boot until the motor is unpowered,
  through the 5 s auto-disable included.

#### Step 3 - motor powered, FC OFF, analyser listen-only

Risk-free and opportunistic. Try each candidate bitrate.

- **Frames appear** - the bitrate, Master ID and motor id nibble are confirmed, **and the trigger
  question is already answered: the drive reports autonomously with no host present.** Record the
  interval over at least 200 frames.
- **No frames** - inconclusive. The drive may be silent until enabled, or per-command, or the
  bitrate is wrong. Fall back to the utility reading.

#### Step 4 - FC alone, motor unpowered. OPTIONAL, and only with an ACK-capable analyser

**A CAN transmitter alone on a bus receives no ACK.** The frame is not acknowledged, the controller
retransmits indefinitely, the transmit error counter climbs, and the node reaches error-passive and
then **bus-off**.

| Analyser mode | What is actually observed |
|---|---|
| **Listen-only / silent** | Does **not** ACK. The first frame is retransmitted repeatedly, the intended sequence never appears, and the FC goes bus-off. **The test is invalid in this mode** - it shows only that the FC attempted to transmit |
| **Normal / active** | ACKs. The sequence proceeds as specified below and the test is valid |

Run this step only in normal mode. **Do not assume the FC recovers from bus-off**; power-cycle it
before step 5. With no ACK-capable analyser, skip this step - step 5 shows everything it would.

#### Step 5 - the run

Motor supply on, then FC on. Analyser **listen-only** is correct here because the motor provides
the ACK. Capture at least 60 s, well past the FAULT. Save the trace before any power cycle.

#### Expected CAN frames

Command id is `(mode << 8) | motor_id`; Pos-Vel is mode 1. Universal frames are DLC 8,
`FF FF FF FF FF FF FF <action>`.

| t | Direction | ID | DLC | Data |
|---|---|---|---|---|
| ~10 ms | FC to motors | `0x101` `0x102` `0x103` | 8 | `...FB` CLEAR |
| ~20 ms | FC to motors | `0x101` `0x102` `0x103` | 8 | `...FC` ENABLE |
| 20 ms - 5 s | FC | - | - | **nothing** |
| any | motor to FC | `0x000` | 8 | **`D0 = 0x11`** - status `0x1`, motor id `0x1` |
| 5.00 s | FC to motors | `0x101` `0x102` `0x103` | 8 | `...FD` DISABLE |
| after 5.01 s | FC | - | - | **nothing, permanently** |

Three command ids with one motor is correct, not a fault. Feedback layout (sec 7): `D0` status and
id nibbles; `D1-D2` position, **16-bit** over `+/-PMAX`; `D3 + D4[7:4]` velocity, 12-bit over
`+/-VMAX`; `D4[3:0] + D5` torque, 12-bit over `+/-TMAX`; `D6`/`D7` driver and motor temperature,
int8 degrees C.

**Diagnostic.** FC traffic on `0x001`/`0x002`/`0x003` means `MODE = 0` (MIT), not 1. A drive in MIT
while the FC sends Pos-Vel ignores everything and yields a clean 5 s init timeout with zero
feedback - the same signature as a bitrate mismatch, which is why step 3 rules the bitrate out
first.

#### The measurement, and pass/fail

After the enable the FC is **provably silent**, and permanently so after the 5 s disable.

| Trace observation | Conclusion |
|---|---|
| Steady frames while the FC sends nothing | **Autonomous.** Measure the interval |
| One frame after the enable, then silence, then the 520 ms warning | **Per-command only.** The driver needs a keep-alive and step 3f's 40 ms `ATT_FRESH` budget must be re-derived |
| Frames resume or stop after the 5 s disable | whether reporting survives a disable |
| Nothing at all | bitrate, Master ID, motor id, mode or wiring - not a protocol answer |

| | Criterion |
|---|---|
| **PASS** | The trigger is unambiguously autonomous or per-command, **and** if autonomous the mean interval and jitter are measured over at least 200 frames **from the raw trace** |
| **PARTIAL** | Feedback seen but the trigger is ambiguous - for example frames only in bursts correlated with FC transmissions |
| **FAIL** | No feedback, or feedback that does not decode sensibly against PMAX/VMAX/TMAX |

**Expected sequence in the per-command case**, which is a result and not a wiring fault:

```
t~20ms    one feedback frame, valid = true
t~520ms   "PNUGimbal: roll feedback lost after 1 frames"   WARNING, no FAULT
t=5000ms  "PNUGimbal: FAULT (init timeout, no feedback)"
```

#### Expected `GIMB` content

`I = 0`: `Val = 1`, `FCnt` rising, `Stat = 1` before the disable and `0` after, **`Cmd = NaN`
throughout** - `note_position_sent()` is called only from `send_motion()`. **A non-NaN `Cmd` means
something commanded motion and the test is invalid; check `MNT1_TYPE`.** `I = 1` and `I = 2`:
`Val = 0`, `FCnt = 0`, `Age = 65535`, which is correct for absent motors.

#### What could invalidate the test

- **The INIT window may precede the logger.** The 5 s window can end before the first `GIMB` or
  `MSG` record exists, which is why the raw trace is primary. If feedback is autonomous, rows
  appear later anyway and still answer the trigger question. See `GIMBAL-009`.
- **A scaling mismatch does not fail, it lies.** After the disable, rotate the shaft by hand
  through a known angle and confirm `GIMB.Pos` tracks it. A consistent ratio error points at PMAX.
- **The 5 s auto-disable is as unverified as the enable.** Watch the shaft through it.

### Source investigation, 2026-12-07 - the startup STATUSTEXT proves nothing about the motor

Question put to the source: does `PNU_CAN: CAN_D1 Gimbal ready, no PMU` prove that a real
CubeMars GL60 II KV28 responded after the FC sent ENABLE? **It does not.** Read-only
investigation, no firmware changed.

#### Where the message comes from

`libraries/AP_PNU_CAN/AP_PNU_CAN.cpp:551`

```
GCS_SEND_TEXT(MAV_SEVERITY_INFO, "PNU_CAN: CAN_D%u %s ready%s", bus, names,
              (get_opts() & DEVICE_PMU) ? "" : ", no PMU");
```

`names` is built from `_backends[i]->name()`, and `AP_PNUGimbal_Backend.h:123` returns the
compile-time literal `"Gimbal"`. `", no PMU"` is a pure echo of `CAN_D1_PNU_OPTS` bit 0 being
clear; it is not a statement about any PMU hardware.

```
AP_PNU_CAN::init()          :345   thread_create() -> _initialized = true   :368
AP_PNU_CAN::add_backend()   :416   if (!backend->init()) { delete; return false; }
                            :433   _backends[_num_backends++] = backend;
AP_PNU_CAN::loop()          :495   if (!_initialized || _can_iface == nullptr) continue;
                            :501   report_startup();          (before the no-backends check)
AP_PNU_CAN::report_startup():517   if (_startup_reported) return;
                            :532   if (GCS_MAVLINK::active_channel_mask() == 0) return;
                            :551   the message
```

**The gate at `:532` is the one that matters.** The line is withheld until a GCS is listening,
with no upper bound. It therefore fires at GCS-connect time and reports a condition established
at boot. If the GCS attached 40 s after power-up, the line appeared at 40 s and describes a
`_num_backends` value fixed at ~0 s - long after the mount had already faulted at 5 s.

#### What it does and does not assert

| Claim | Proven | Source |
|---|---|---|
| Backend object allocated | **yes** | `add_backend()` deletes and returns false otherwise, `:427` |
| `init()` validation passed | **yes** | mode, `MSTID`, motor ids 1-15 and distinct, `PMAX`/`VMAX`/`TMAX` positive, mech limits within `PMAX`, `MARG`, `SLEW`, `PVEL`, `HOME`/mode compatibility |
| A `CANIface` pointer bound, thread running | **yes** | `:495` guard and `_initialized` at `:368` |
| The CAN bus, transceiver or wiring is good | **no** | `add_interface()` `:329` only checks non-null and `set_event_handle()` |
| ENABLE transmitted | **no** | `init()` -> `enter_init()` (`AP_PNUGimbal_Backend.cpp:155`) only **queues** `queue_clear_errors()` x3 and `queue_enable(true)` |
| ENABLE acknowledged | **no** | not represented on this path |
| Feedback received or validated | **no** | `report_startup()` reads no feedback state |

**It appears identically with every motor disconnected or unpowered**, and with the CAN
connector removed. In the single-motor configuration it is expected regardless of outcome.

#### Why the other messages do not close the gap either

| Message | Site | Fires when |
|---|---|---|
| `PNUGimbal: roll enabled (0x1)` | `AP_PNUGimbal_CubeMars.cpp:539`, severity INFO because `status <= 0x1` at `:537` | A frame passed the Master-ID filter (`:430`), the DLC check (`:438`) and the motor-id nibble match (`:448`), **and** its status differs from the previous one. `prev_status` is `0xFF` whenever `!valid` (`:457`), so the first accepted frame always fires it. Edge-triggered, never repeated |
| `PNUGimbal: roll feedback lost after N frames` | `AP_PNUGimbal_Backend.cpp:653`, WARNING | `feedback.valid` was true, age >= `AP_PNUGIMBAL_FB_TIMEOUT_MS` (500), `!timeout_reported`. **This message is itself proof that at least one frame was accepted** - `valid` is set only at `AP_PNUGimbal_CubeMars.cpp:461` |
| `PNUGimbal: INIT -> FAULT (init timeout, no feedback)` | `set_state()` at `AP_PNUGimbal_Backend.cpp:202`, triggered at `:318` | 5000 ms in INIT without `all_axes_enabled()`. **Carries no information about whether any frame arrived**: with one motor it fires either way |

All three fire inside the first 5.1 s, before a USB GCS has normally enumerated, and all three
are edge-triggered. A correctly addressed, steadily answering motor produces **no further
STATUSTEXT at all** once its status has been reported. The only repeating messages -
`report_unclaimed()` (`AP_PNU_CAN.cpp:696`, 10 s) and `report_unmatched_feedback()`
(`AP_PNUGimbal_CubeMars.cpp:529`, 10 s) - fire only on **mis-addressed** frames. Silence is
ambiguous between perfect operation and an unplugged connector.

**Conclusion: STATUSTEXT alone cannot prove that one feedback frame arrived after ENABLE.**

#### An instrument that survives a late GCS connection

`@SYS/can0_stats.txt`, read over MAVLink FTP. `AP_Filesystem_Sys.cpp:122` maps it to
`hal.can[0]->get_stats()`, printed at `AP_HAL_ChibiOS/CANFDIface.cpp:973`. `CAN_P1` is
`hal.can[0]`. The counters are cumulative since boot and are never reset, so they are readable
minutes later from any GCS (MAVProxy `ftp get @SYS/can0_stats.txt`; Mission Planner MAVFtp,
`@SYS`).

| Field | What it settles |
|---|---|
| `rx_received` | Non-zero proves the FC's CAN controller received frames. On a bus holding only the FC and one motor, that is the motor |
| `tx_success` vs `tx_requests` | A CAN frame counts as transmitted only when acknowledged. `tx_success > 0` proves another node ACKed - a live peer at the correct bitrate - even before any feedback exists |
| `tx_timedout` | **The signature of no ACKing peer** - wrong bitrate, no transceiver, motor unpowered, or wiring. See the correction below: it is `tx_timedout` and not `tx_abort` that counts this, and the first-boot bench reading proves it |
| `tx_abort` | `AbortOnError` is passed at `AP_PNU_CAN.cpp:636` and honoured at `CANFDIface.cpp:836`, but **it essentially cannot fire in this driver** - see the correction below. Treat a zero here as uninformative, not as good news |
| `rx_overflow`, `rx_errors`, `num_busoff_err`, `ECR` | bus health |
| `Std Timings: bitrate=` | confirms the bitrate the controller is actually running, which also answers the open bitrate question in the checklist above |

Limits: these count at the controller, below `handle_frame()`, so they include frames of any id
and cannot distinguish a wrong Master ID from a right one. `rx_received` minus the total `GIMB`
`FCnt` is the FC-side loss.

A second, weaker option is to reboot over a **telemetry radio** rather than USB
(`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`): the radio link survives the FC reboot, so the GCS is
listening from t~0 and the boot STATUSTEXTs are not lost. USB re-enumeration takes seconds and
will still miss the ~20 ms first-frame message.

#### Correction to step 4 of the checklist above

The bus-off warning given for the FC-only, motor-unpowered CAN test was overstated.
`AP_PNU_CAN::send_frame()` passes `AP_HAL::CANIface::AbortOnError` (`AP_PNU_CAN.cpp:636`), and
`CANFDIface.cpp:836` aborts pending transmissions once the error counter is non-zero. The FC
does not retransmit indefinitely. The ACK-mode guidance for the analyser still stands: without
an ACKing peer the frames are aborted and the intended sequence will not be seen on the wire.

---

### The commissioning blocker, and a plan to fix it (PROPOSED, NOT IMPLEMENTED)

**Hardware observation (PNU, 2026-12-07, not instrumented):** a powered GL60 II KV28 does not
appear to transmit CAN feedback on its own when the FC sends nothing.

**Source behaviour, verified:** the FC stops transmitting ~20 ms after boot and stays silent for
the rest of INIT.

- `enter_init()` (`AP_PNUGimbal_Backend.cpp:155`) queues CLEAR then ENABLE for all three axes.
- `transmit()` (`AP_PNUGimbal_CubeMars.cpp:261`) sends one universal per axis per tick, clearing
  the pending bit only on a successful send (`:363`). After tick 2 nothing is pending.
- The only other transmitter is `send_motion()`, gated at `:280` by
  `allow_motion() && commanded_valid(axis)`. `allow_motion()` is `RUN || HOMING`
  (`AP_PNUGimbal_Backend.h:260`) and `commanded_valid()` is `_axis[axis].target_valid`
  (`:267`), set only by `AP_Mount_PNUGimbal::send_target_angles()`.
- `all_axes_enabled()` (`AP_PNUGimbal_Backend.cpp:378`) requires **all three** axes valid and
  `0x1`, so a single-motor rig never leaves INIT and `allow_motion()` is never true.

**Therefore, if the drive is purely command-response, the FC can elicit at most two feedback
frames per boot, both before any GCS connects, after which `valid` goes false at ~520 ms and
INIT times out at 5000 ms.** That is the blocker. It is a gap in the FC's INIT behaviour, not a
wiring fault.

#### Stage A - decide whether a stimulus is actually missing (no firmware change)

Boot with the motor powered and `CAN_D1_PNU_OPTS` bit 1 set, wait past 5 s, connect a GCS, and
read `@SYS/can0_stats.txt`.

| Reading | Meaning | Next |
|---|---|---|
| `tx_success > 0`, `rx_received > 0` | The drive answered CLEAR and/or ENABLE. The drive is command-response and the only gap is that the FC stops asking | Stage B is sufficient |
| `tx_success > 0`, `rx_received == 0` | A node is ACKing but answering nothing. Either the universal commands do not elicit feedback, or the drive is mis-configured | Stage B first, then Stage C |
| `tx_success == 0`, `tx_timedout > 0` | Nothing is on the bus at this bitrate | Not a firmware problem - bitrate, transceiver, termination, wiring |

**Stage A must be run before any firmware change.** It is free and it decides which probe is
needed.

#### Stage B - repeat the universal ENABLE during INIT (preferred probe)

> **SUPERSEDED, 2026-12-07.** Stage B was implemented and its premise was then disproved on
> hardware: 150 repeated `ENABLE` commands, all acknowledged, produced `rx_received = 0`.
> Read *Stage B bench result* below before acting on anything in this subsection.

The lowest-risk stimulus. It is already sent once, it is idempotent on an enabled drive, and it
commands no motion under any reading of section 3.

- Payload unchanged: `FF FF FF FF FF FF FF FC`, DLC 8, id `(mode << 8) | motor_id`
  (`send_universal()`, `AP_PNUGimbal_CubeMars.cpp:334`).
- Implementation: while `_state == INIT` and probing is selected, re-raise `PENDING_ENABLE`
  every `AP_PNUGIMBAL_PROBE_DIVISOR` ticks. `transmit()` already gives a pending universal
  priority over motion (`:269`), so no other path changes.
- **Unverified:** whether a universal command produces a feedback frame at all. If it does not,
  Stage B produces nothing and Stage C is required.

#### Stage C - a Pos-Vel hold frame (the operator's proposal)

> **SUPERSEDED, 2026-12-07** by *Stage C design review* below, which is written against real
> bench observations rather than against the assumption recorded here. The zero-speed-limit
> behaviour this subsection calls unverified has since been observed; the holding torque it
> did not anticipate has not been bounded.

Frame: command id `(1 << 8) | motor_id`, DLC 8, D0-D3 float32 LE target position, D4-D7 float32
LE **maximum absolute travel speed `0.0f`**. `encode_pos_vel()`
(`AP_PNUGimbal_CubeMars.cpp:79`) applies no scaling, so the bytes are the floats.

**Refinement over a fixed 0 rad target.** Send `0.0f` only while no feedback has yet been
accepted for that axis; from the first accepted frame onward send
`_axis[axis].feedback.position_rad`. The second and later frames then command the drive to stay
exactly where it already is, so the commanded motion is zero **even if the drive ignores a zero
speed limit**. Only the first frame of a boot carries an assumption. This is the same principle
as `seed_commanded_from_feedback()` (`AP_PNUGimbal_Backend.cpp:626`).

**Precedent, and its limits.** This is exactly the frame the firmware sent on every Pos-Vel
command before commit `ff6933a9f7` (2026-12-06, within V5.1.31): `AP_Mount_PNUGimbal` sets
`velocity_rads = 0`, the slew limiter passes it through, and `encode_pos_vel(..., fabsf(0))`
emitted a zero speed limit. The source comment at `AP_PNUGimbal_CubeMars.cpp:386` calls that
"a well-formed frame commanding no motion". **That is an assertion in a comment, not a measured
result.** No hardware has ever confirmed how this drive treats a zero speed limit. The two
candidate behaviours are "no motion" and "no limit, use the internal default", and they differ
by the whole travel of the axis.

#### Gating

A new parameter, off by default, honoured in INIT only.

| | |
|---|---|
| Name | `CAN_Dn_PNU_PROBE` (16 characters, at the limit; `PNU_PRB` if that is rejected) |
| Index | **32** - the next free index. Indices 1-31 are in use and must not be renumbered |
| Default | `0` |
| Values | `0:Disabled, 1:Repeat enable, 2:Pos-Vel hold` |
| Honoured | only while `_state == INIT` **and** `hal.util->get_soft_armed()` is false (`AP_PNUGimbal_Backend.cpp:292` already reads this) |
| Rate | a fixed `AP_PNUGIMBAL_PROBE_DIVISOR` giving roughly 15-20 Hz, not the full ~90 Hz tick. Enough to hold `valid` true against the 500 ms timeout, and it keeps bus load and error accumulation low |

#### What this fix deliberately does not change

- `all_axes_enabled()` still requires three axes. **A single motor still cannot reach RUN**, and
  INIT still faults at 5000 ms. The probe makes INIT an instrumented, bounded, motion-free
  observation window; it does not make a one-motor rig flyable.
- No change to fault handling and no debounce. `GIMBAL-009` stays open and unaffected.
- No change to transmission in RUN, ALIGN, HOMING, MAINTENANCE or FAULT.
- Stage 5 Pos-Vel homing is not started and remains gated on `GIMBAL-006`.
- No parameter index is renumbered and no default is changed.

#### New hazards this fix introduces, and the required mitigations

1. **Motion, if a zero speed limit is not honoured (Stage C only).** Mitigated by the
   self-limiting target above, and by mandatory bench conditions: motor on a fixture, no
   payload, shaft free to turn through its full travel without striking anything, supply current
   limit set low, hand on the supply output switch.
2. **Bus-off, which today cannot happen.** Today the FC transmits six frames and stops. A
   repeating probe transmits continuously. CAN acknowledgement is a data-link function performed
   by **every** node that receives a frame without error, regardless of its own ID filtering, so
   with one healthy motor on the bus the frames addressed to the two absent motor ids are still
   ACKed and nothing accumulates. With **no** node present, or a bitrate mismatch, every frame
   is an ACK error, and although `AbortOnError` cancels the pending transmission the error has
   already been counted in hardware. **Predicted from the driver and the controller reference,
   not measured:** a continuous probe into an empty bus reaches error-passive and then bus-off
   within about a second, where today's six-frame burst stops well short. Required mitigations:
   stop the probe after a bounded number of consecutive `send_frame()` failures, and read
   `tx_timedout`, `tx_abort` and `num_busoff_err` from `@SYS/can0_stats.txt` after every probe
   run.
3. **The probe left enabled in flight.** Mitigated by the disarmed condition and by INIT-only
   scope, and `@RebootRequired` is deliberately **not** set so the operator can turn it off
   without a reboot.

#### What the probe then measures, and how `GIMBAL-001` closes

If the drive is command-response, **the probe rate is the feedback rate** and the original
question changes shape. What the test then yields:

- `GIMB` `FCnt` delta divided by the number of probe frames sent over the same interval is the
  **answer ratio** - whether every command is answered or only some.
- `FCnt` delta over `TimeUS` delta is the average accepted-frame rate, as established in the
  checklist above.
- The raw CAN trace remains necessary for the command-to-response latency, for jitter, and for
  anything lost before `handle_frame()`.
- `GIMB.Cmd` is no longer NaN during the probe in the Stage C case, because `send_motion()` is
  not the only caller of `note_position_sent()` any more. **The checklist's "a non-NaN `Cmd`
  means the test is invalid" rule applies only to the Stage A test**, which changes no firmware.

`GIMBAL-001` closes when the trigger is established as autonomous or per-command with evidence,
and in the per-command case when the answer ratio and the command-to-response latency are
measured from a raw trace.

#### Open hardware unknowns this plan does not resolve

- Whether a universal command elicits a feedback frame.
- How the drive treats a zero speed limit in a Pos-Vel frame.
- Whether the drive's reported position is absolute or power-on relative, which decides whether
  a `0.0f` first target is near or far from the shaft's actual position.
- The continuous torque the drive will apply while holding a Pos-Vel target - `GIMBAL-006`.

### Stage B implemented, 2026-12-07 - delayed INIT and a repeated-ENABLE probe

**IMPLEMENTED AND SITL-VERIFIED. NOT BENCH-VERIFIED.** Both features are **off by default**
and a firmware with both at their defaults behaves exactly as `94ab75f3d0` did.

#### The bench reading this answers

A GL60 II run on 2026-12-07 recorded, from `@SYS/can0_stats.txt`:

```text
bitrate=1000000  tx_requests=9  tx_success=0  tx_timedout=9
tx_abort=0       rx_received=0  num_busoff_err=0
```

**Nine frames is exactly what the source predicts** for a boot that reaches FAULT: three
`CLEAR`, three `ENABLE`, and the three `DISABLE` that `set_state(FAULT)` queues. **Not one was
acknowledged.** That reading is consistent with *both* of the following, and nothing in it
separates them:

| Hypothesis | What would follow |
|---|---|
| The drive had not finished booting 20 ms after the FC did | A later first contact would succeed |
| Nothing is on the bus at this bitrate - wiring, termination, transceiver, drive bitrate | A later first contact changes nothing |

#### Correction - `tx_timedout`, not `tx_abort`, is the no-peer signature

The `@SYS` table earlier in this issue said `tx_abort` non-zero with `tx_success == 0` was the
signature of an unacknowledged frame. **That was wrong, and the bench reading is the proof:
`tx_abort = 0` while `tx_timedout = 9`.** The reason is an ordering in the HAL.

`AP_PNU_CAN::send_frame()` hands the interface a **2000 us** deadline
(`AP_PNU_CAN_SEND_TIMEOUT_US`, `AP_PNU_CAN.h:60`). `AP_PNU_CAN::rx_spin()` calls
`CANIface::select()` once per 10 ms tick, and `select()` runs
`discardTimedOutTxMailboxes()` (`CANFDIface.cpp:950`) **before** `pollErrorFlags()` (`:951`).
By the time the error poll could abort a stuck frame, the timeout has already discarded it and
set `pending_tx_[i].aborted`, which `pollErrorFlagsFromISR()` then skips at `:833`.
`pollErrorFlagsFromISR()` is also called from the CAN ISR (`:158`), but a frame that is never
acknowledged produces no transmit-complete and no receive interrupt, so that path does not run
either.

**`AbortOnError` is therefore close to dead code on this driver**, and `tx_abort` is not a
useful diagnostic. Read `tx_timedout`. The probe's stop condition counts both.

#### What was added

| | |
|---|---|
| `CAN_Dn_PNU_GDLY` | index **32**, `AP_Int32`, default **0**, ms, range 0-60000, `@RebootRequired`. Clamped again in `init()` against `AP_PNUGIMBAL_MAX_STARTUP_DELAY_MS` |
| `CAN_Dn_PNU_GPRB` | index **33**, `AP_Int8`, default **0**, `0:Disabled, 1:Repeat ENABLE`, `@RebootRequired` |
| `State::STANDBY` | **appended as 6**, not inserted. `GIMB`'s `St` column logs the raw value, so 0-5 are fixed by every log already recorded. Read `St == 6` as *before* INIT |
| `AP_PNUGIMBAL_PROBE_PERIOD_MS` | 100. A constant, not a parameter |
| `AP_PNUGIMBAL_PROBE_MAX_TX_FAILS` | 30, about one second of probing |

**No parameter index was renumbered and no existing default changed.**

#### How the delay works - and what it deliberately is not

`init()` reads `GDLY`, and when it is non-zero sets `_state = State::STANDBY` and **returns
without calling `enter_init()`**. That is the entire mechanism.

- **Nothing sleeps.** The CAN thread's 100 Hz loop, `rx_spin()`, `tx_spin()`, the PMU backend
  and the SAR backend are untouched. `run_state_machine()` is still called every tick; it
  simply has a state to be in that transmits nothing.
- **Nothing is queued**, because `enter_init()` is what queues `CLEAR` and `ENABLE`.
  `allow_transmit()` additionally returns **false** in STANDBY, so "no universal and no motion
  command during the delay" is a property of the state machine rather than of what happens to
  be pending.
- **The 5000 ms INIT timeout is unchanged and starts at real INIT entry.** `set_state()` stamps
  `_state_entered_ms`, and the timeout has always been measured from it.
- **Feedback arriving during STANDBY is still decoded, counted and reported.** A drive that
  transmits autonomously announces itself there, which is a result worth having. SITL confirms
  it (see `C_per` below).
- **MAINTENANCE still wins.** `run_state_machine()` checks `_maintenance_latched` first.

#### How the probe works

While in INIT, and only there, `run_probe()` re-queues the universal `ENABLE` every 100 ms by
calling the same `queue_enable(true)` that `enter_init()` calls. **The frame on the wire is
byte-identical to the one the driver already sent**: `FF FF FF FF FF FF FF FC`, DLC 8, on
`(mode << 8) | motor_id`. Section 3 gives it no motion semantics and it is idempotent on a
drive that is already enabled.

It stops, latched, on any of:

| Condition | Mechanism |
|---|---|
| All axes enabled | INIT ends; the probe runs only in INIT |
| INIT timeout at 5000 ms | INIT ends in FAULT |
| FAULT or MAINTENANCE from any cause | same |
| **Armed** | `hal.util->get_soft_armed()`, checked every probe tick. INIT is reachable in flight after an operator clears a fault, and a bench instrument has no business adding bus load there |
| **Bus off** | `CANIface::is_busoff()`, or a change in `num_busoff_err` - the former is cleared by the interface on its next `select()`, so both are read |
| **No successful transmission at all**, with `AP_PNUGIMBAL_PROBE_MAX_TX_FAILS` failures | `tx_timedout + tx_abort` from the interface, plus `AP_PNU_CAN::send_frame()` refusals |

The last condition exists because the un-probed driver puts six frames on the bus and stops,
so a dead bus costs it six unacknowledged transmissions. **A repeating command has no such
natural end, and that is the one way this feature could make things worse than it found them.**
Both kinds of failure are counted because they are different events: a refusal is the interface
declining the frame, while `tx_timedout` is the interface accepting it into a mailbox and
nothing on the wire ever answering. **Only the second is produced by an empty bus, and
`send_frame()` cannot see it** - it returned true.

Entering INIT resets the probe's counters and its CAN baseline, so clearing a fault on a bench
gives a fresh attempt rather than an exhausted budget.

#### What stage B does NOT change

- `all_axes_enabled()` still requires **all three** axes. **A single motor still cannot reach
  RUN.** The probe makes INIT an instrumented, bounded, motion-free window; it does not make a
  one-motor rig flyable.
- No change to fault handling and **no debounce**. `GIMBAL-009` is untouched.
- No change to feedback validation, the 500 ms feedback timeout, origin validity or the arming
  interlock. `healthy()` is false in STANDBY exactly as it is in INIT.
- **No Pos-Vel command with position 0 and speed limit 0 was introduced.** Stage C remains a
  proposal.
- Stage 5 homing is not started; `GIMBAL-006` is unchanged.

#### SITL results, 2026-12-07

Gimbal only (`CAN_D1_PNU_OPTS = 2`), Pos-Vel (`CAN_D1_PNU_MODE = 1`), `PNU_HOME = 0`,
`MNT1_TYPE = 15`, firmware-default `PMAX`/`VMAX`/`TMAX` so the fake's defaults match. SocketCAN
on `vcan0` inside a private user namespace (`unshare -rn`), which is `run_all3.sh --no-root`'s
mechanism and needs no root.

| Run | `GDLY` | `GPRB` | fake `--fb-mode` | Result |
|---|---|---|---|---|
| `A_percmd` | 0 | 0 | per-command | **The documented GIMBAL-001 symptom, reproduced.** RUN at 0.030 s, `feedback lost after 2 frames` at 0.553 s, `RUN -> FAULT`. The baseline is unchanged by this work |
| `B_percmd` | 10000 | 0 | per-command | `STANDBY -> INIT` at **10.003 s**, `delayed INIT at t=10019 ms (GDLY=10000, probe off)`, enabled at 10.023 s, RUN at 10.023 s, **no fault in 25 s** |
| `C_percmd` | 10000 | 1 | per-command | as `B_percmd`; RUN at 10.028 s. **The probe fired at most once** - INIT lasted 12 ms, which is correct |
| `B_silent` | 10000 | 0 | off | INIT at 10.007 s, FAULT at **15.011 s**. Fake received **3 clear, 3 enable, 3 disable = 9** - the hardware's `tx_requests` exactly |
| `C_silent` | 10000 | 1 | off | INIT at 10.001 s, FAULT at **15.012 s**. Fake received **3 clear, 141 enable, 3 disable**. 141/3 = 47 rounds over 5.0 s, one per 106 ms |
| `A_per` | 0 | 0 | periodic 50 Hz | RUN, held |
| `B_per` | 10000 | 0 | periodic 50 Hz | STANDBY, INIT at 10.008 s, RUN at 10.027 s, held |
| `C_per` | 10000 | 1 | periodic 50 Hz | **`roll/pitch/yaw enabled (0x1)` at 0.019 s, during STANDBY** - autonomous feedback is received and reported while the FC is silent. RUN at 10.028 s, held |
| `N_noPeer` | 10000 | 1 | *no fake at all* | **Negative test.** INIT at 10.008 s, probe ran, FAULT at **15.013 s**. SITL ran to the end; the interface was not disturbed |

**`B_silent` against `C_silent` is the measurement that matters:** 9 frames against 147, same
window, same 5.011 s INIT, same FAULT.

**Two secondary findings.**

1. **`PNU_CAN: CAN_D1 Gimbal ready` now arrives BEFORE the gimbal starts talking** - 0.23 s
   against an INIT at 10.0 s. With `GDLY = 0` every diagnostic message fires in the first
   550 ms and a USB ground station is usually still enumerating. **A ten second delay makes the
   whole conversation observable from the GCS**, which is worth as much as the delay itself.
2. **`B_percmd` did not fault where `A_percmd` did**, and the reason is not the delay. In
   `A_percmd` the mount reaches RUN at 30 ms, before `AP_Mount_PNUGimbal` has sent a target, so
   `commanded_valid()` is false, no motion command goes out and per-command feedback stops. By
   10 s the mount layer is live. **The probe fixes INIT, not RUN** - it is INIT-scoped by
   design, and a per-command drive still has no keep-alive in RUN. That gap is the rest of
   `GIMBAL-001` and stage B does not close it.

#### Unit tests

`tests/test_pnugimbal_backend` is now **21 tests, all passing** - 14 existing plus 7 for stage
B. The stop policy is a pure static (`probe_stop_reason()`) for the same reason
`mid_offset_acceptable()` is: `GCS_SEND_TEXT` dereferences a null `GCS::_singleton` in a test
binary. Covered: a healthy bus keeps probing; armed stops it whatever the bus is doing; bus-off
stops it; the threshold boundary; failures *alongside* successes are congestion and are not the
probe's business; the period is inside the feedback timeout and the INIT window fits at least
ten probes; and `STANDBY == 6` with the other five values unmoved.

`tests/test_pnugimbal_cubemars` 10/10 and `tests/test_pnusar_nav` 10/10 still pass, as do the
139 Python tests in `Tools/pnu/sitl_can/`.

#### Limitations of this validation

- **SITL cannot produce the no-acknowledgement signature, so the `no CAN TX` stop was never
  exercised in simulation.** `AP_HAL_SITL` counts `tx_success` whenever `transport->send()`
  returns true (`CANSocketIface.cpp:145`), and a write to `vcan0` with nothing reading it
  succeeds. There is no acknowledgement concept in the SITL transport at all. The negative run
  therefore proves the probe is **bounded by the INIT timeout** and leaves the interface
  healthy; it does not prove the TX-health stop. **That stop is proved by gtest `P4` against
  injected counters, and must be confirmed on the bench.**
- **No CubeMars motor has turned.** Nothing here says how a GL60 II responds to a repeated
  `ENABLE`, or whether a universal command elicits a feedback frame at all. The fake answers
  one because `--fb-mode per-command` tells it to, which is an assumption the fake states
  loudly in its own banner.
- **100 ms is not a feedback rate.** If the drive answers one frame per command then the probe
  period *is* the feedback rate during INIT, and 10 Hz is far below anything stabilisation or
  the SAR's attitude-freshness budget would need. Choosing that number is the rest of
  `GIMBAL-001`.
- The runs used firmware-default `PMAX`/`VMAX`/`TMAX`, not the bench values
  (`PMAX = 1.2 rad`, `VMAX = 3 rad/s`). Stage B is a timing change and touches no encoding, but
  the scaling path is therefore unexercised by these runs.

#### Bench sequence for stage B

Mechanical precautions from the commissioning checklist above apply unchanged: motor on a
fixture, no payload, shaft free through its full travel, supply current limit low, hand on the
supply switch. **Universal `ENABLE` remains unverified hardware behaviour and the absence of a
motion command is not proof that the shaft cannot move.**

| Step | Action | Pass |
|---|---|---|
| 1 | Set `CAN_D1_PNU_GDLY = 0`, `CAN_D1_PNU_GPRB = 0`. Reboot. Read `@SYS/can0_stats.txt` | The baseline reproduces: `tx_requests = 9`, `tx_success = 0`, `tx_timedout = 9`, `rx_received = 0`. If `tx_success > 0` here, something changed on the bus and the rest of this is void |
| 2 | `CAN_D1_PNU_GDLY = 10000`, `GPRB = 0`. Reboot. Connect the GCS during the delay. Read `@SYS` after the FAULT | `PNUGimbal: delayed INIT at t=~10000 ms (GDLY=10000, probe off)` is **seen on the GCS**. `tx_requests` is 9 again. **`tx_success > 0` or `rx_received > 0` here proves the drive needed the time** and closes the timing hypothesis |
| 3 | `GDLY = 10000`, `GPRB = 1`. Reboot. Read `@SYS` after the FAULT | `tx_requests` is roughly **150**, not 9. `rx_received > 0` proves the drive answers a repeated `ENABLE`. `PNUGimbal: ENABLE probe stopped, no CAN TX` within about a second proves the stop condition on real hardware - which is the one thing SITL could not show |
| 4 | Whatever the outcome, record `tx_requests`, `tx_success`, `tx_timedout`, `tx_abort`, `rx_received`, `num_busoff_err` and the `bitrate` line for all three | - |

**If step 2 and step 3 both show `tx_success = 0`, the drive is not on the bus at that bitrate
and no firmware change can help.** That is a wiring, termination, transceiver or drive-bitrate
problem, and it is the most likely reading given that `tx_success` was zero for all nine frames
including the ones sent 5 s apart.

#### Remaining GIMBAL-001 blockers after stage B

- The feedback **trigger** is still unmeasured. Stage B makes the measurement possible; it does
  not make it.
- The feedback **rate**, and therefore `PNU_HTMS`, step 3f's 40 ms `ATT_FRESH` budget and
  `AP_PNU_CAN_LOOP_HZ`, are still unchosen.
- **A per-command drive still has no keep-alive in RUN.** See secondary finding 2 above.
- A single motor still cannot reach RUN.
- Stage C - a Pos-Vel frame with a zero speed limit - remains proposed and unimplemented, and
  the zero-speed-limit semantics remain unverified.

### Stage B bench result, 2026-12-07 - VERIFIED. The premise of stage B is disproved

**VERIFIED BENCH OBSERVATION.** One GL60 II, Pos-Vel mode, `GPRB = 1`, from
`@SYS/can0_stats.txt`:

```text
bitrate=1000000  tx_requests=156  tx_success=156  tx_timedout=0
tx_abort=0       rx_received=0    num_busoff_err=0
```

| Reading | What it establishes |
|---|---|
| `tx_requests = 156` | 3 `CLEAR` + **150** `ENABLE` + 3 `DISABLE`. 150 / 3 axes = **50 rounds over a 5.0 s INIT at 100 ms** - the probe ran exactly as designed |
| `tx_success = 156`, `tx_timedout = 0` | **Every frame was acknowledged.** A node is on the bus at 1 Mbit/s. This also confirms the ACK analysis: one motor acknowledges the frames addressed to all three motor ids, because CAN acknowledgement is a data-link function performed by every node that receives a frame without error |
| `rx_received = 0` | **The drive transmitted nothing at all.** Not one feedback frame in 5 s, against 150 `ENABLE` commands |
| The probe never stopped early | `tx_success` was climbing, so the `no CAN TX` rule correctly did **not** fire. The stop logic did not false-positive |

**Conclusion, and it is a negative one: `CLEAR` and `ENABLE` do not elicit feedback from this
drive in Pos-Vel mode.** Stage B's premise - that repeating the universal `ENABLE` would make a
command-response drive answer - is **disproved on hardware**. The feature remains useful as a
delay and as a bus-liveness test, and its default is still 0.

**Something changed on the bus between the first bench boot and this run.** The earlier
reading was `tx_success = 0, tx_timedout = 9`; this one is `156 / 0`. The wiring, termination,
transceiver or drive bitrate is not the same. **What changed must be recorded before either
reading is cited again**, because the first one is the evidence behind the "nothing is on the
bus" hypothesis and it is now stale.

**ANSWERED LATER THE SAME DAY**, by Q4 below: the first boot had CAN_H and CAN_L reversed.

### Stage C bench evidence, 2026-12-07 - VERIFIED observations

One GL60 II, Pos-Vel mode, **no external mechanical load**, manual repositioning and manual
torque. These are physical observations under the conditions tested. They are not proof of
behaviour under fault, under load, across firmware versions, or across power cycles.

**WHICH MOTOR, recorded 2026-12-14.** This was a **fourth, separate GL60 II that is not one of the
three drives in the gimbal**. It carried CAN id `0x01`, which is also the id now configured for Yaw;
**that is a coincidence of addressing and not an identity**, and A15.4 records a hypothesis that was
built on confusing the two and has been withdrawn. The fourth motor's configuration, firmware revision
and stored origin have never been compared against the installed three - A16.2. **These observations
are evidence about the protocol, not about the state of any installed drive** - A15.5.

| # | VERIFIED observation | What it does NOT establish |
|---|---|---|
| V1 | A drive that has received **no** `ENABLE` answers an ordinary Pos-Vel command with feedback | Nothing about the status nibble that feedback carried - **it was not recorded** |
| V2 | `Pos-Vel(0.0 rad, 0.0 rad/s)` at 10 Hz and at 100 Hz does **not** rotate the motor toward 0 rad | That any other speed-limit value is safe, or that this holds under load |
| V3 | Under manual torque the motor **generates resisting control torque and holds its initial position** | The magnitude of that torque, or any bound on it. **Zero speed limit is not zero torque and not a disabled drive** |
| V4 | Position feedback reports the motor's **actual** position, non-zero | The origin that position is measured from |
| V5 | Raising only the speed limit above zero, same 0 rad target, **moves the motor to 0 rad** | - |
| V6 | Zero Setting at the current position, then raising the speed limit, leaves the motor **stationary** | **How Zero Setting was issued is not recorded** - vendor utility over UART, or a `0xFE` CAN frame? The two prove completely different things. See the questions below |

**V2 and V3 together are the important pair.** `Pos-Vel(0, 0)` is not a passive or torque-free
frame: it is a **position hold at wherever the drive currently is**, with whatever torque the
drive's own configuration allows. The consistent reading is that the speed limit bounds how
fast the drive's internal position **reference** may slew, so at zero the reference stays at
the measured position and the loop holds it there - which is also why V5 follows.

**For a gimbal this matters.** The driver's INIT puts no torque command on the bus today.
A Pos-Vel probe makes the first thing a real motor is told at startup "hold where you are, with
up to the drive's configured torque". Against `GIMBAL-006` - where no verified, configurable,
mechanically safe continuous torque bound has been established - that is a new mechanical
event, not a neutral one.

### Stage C design review, 2026-12-07 - PROPOSED. Nothing below is implemented

#### C-1. The headline finding: Zero Setting is not needed, and must not be automatic

> **PARTLY FALSIFIED BY HARDWARE, 2026-12-14.** The *"not needed"* half rests on the argument below
> that seeding the measured angle back as the command is equivalent to commanding zero error. The
> first hardware run showed it is not: C2-A seeded from feedback on three drives and two of them ran
> to their mechanical stops - A11. **The necessity conclusion is withdrawn; the prohibition on
> automatic zeroing in the second half is unaffected and stands.** See A15.7.

The bench procedure needed step 9's Zero Setting only because **the bench script sent a
hard-coded 0.0 rad target**. The firmware does not. Three existing mechanisms already give the
"no movement when the speed limit opens up" behaviour without touching the drive's origin:

| Source | What it already does |
|---|---|
| `seed_commanded_from_feedback()`, `AP_PNUGimbal_Backend.cpp:844` | On entering ALIGN, sets `commanded.position_rad = feedback.position_rad` for every axis - **the measured angle, not 0** |
| `send_motion()`, `AP_PNUGimbal_CubeMars.cpp:367` | Sends `commanded(axis).position_rad`, never a constant |
| `advance_commanded()`, `AP_PNUGimbal_Backend.cpp:790` | Slews `commanded` from that seeded value toward the mount's target at `CAN_Dn_PNU_SLEW` |

**So the first Pos-Vel frame RUN ever sends with a non-zero speed limit already carries the
measured position.** The sequence INIT -> ALIGN -> RUN can never present the drive with "old
target, new speed limit", which is exactly the hazard section 4H names. That answers **4H**
architecturally, with no new code.

And the protocol note already forbids what stage C step 7 proposes, in terms:

> **Section 3:** "Zero-setting persistence and error-clear side effects are unspecified.
> **Zero-setting must be an explicit action, not an automatic startup step.**"
>
> **Section 9 item 7:** "zero persistence and clear-fault recovery sequence require device
> verification."

The firmware enforces it. `request_zero()` (`AP_PNUGimbal_Backend.cpp:933`) **refuses outside
MAINTENANCE and FAULT** and says so to the GCS. The only code that bypasses that gate is the
homing `ZERO` phase (`AP_PNUGimbal_Homing.cpp:371`), which is Appendix 1 item 5's terminal step
- *after* both endpoints have been found, validated and the midpoint reached.

**Recommendation: do not implement automatic Zero Setting, conditionally or otherwise.
Implement the Pos-Vel probe without it.** The answers to section 4 follow.

| | Question | Answer |
|---|---|---|
| **A** | Persistent origin, volatile origin, or another offset? | **Unknown and unspecified.** Manual section 3 and section 9 item 7 both record the gap. No source in this repository answers it |
| **B** | Does it persist across a motor power cycle? | **Unknown.** `invalidate_origin()`'s comment records the opposite assumption - PNU confirmed on 2026-11-24 that the zero reference has to be established again after startup - but that is an assumption about the *encoder*, not a measurement of the `0xFE` command |
| **C** | Accepted in Pos-Vel mode? Does it need a particular ENABLE state? | **The universal-command arbitration id is DERIVED, not specified** (section 3: "the manual provides no separate universal-command ID example; confirm this on hardware"). V6 may be the first evidence that `0xFE` works on a Pos-Vel command id - **but only if V6 was issued as a CAN frame.** If the vendor utility did it over UART, nothing about the CAN path is established |
| **D** | Can the command itself produce motion or transient torque? | **Unknown.** The homing `ZERO` phase hedges against it already: it holds the midpoint with `_homing_kp` while the zero goes out, "so the origin is taken where we settled rather than wherever the axis drifts to" |
| **E** | Consequence for stage 4 offsets and stage 5 homing | **Severe.** Appendix 1 item 5 makes Zero Setting the step that establishes the gimbal's neutral alignment. A startup zero at an arbitrary power-up position **overwrites that on every boot**, and if the zero is persistent it destroys a calibrated origin permanently. Stage 4's `_mid_offset_rad` is a *host-side* motor-frame quantity measured against the drive's origin - moving the drive's origin invalidates every latched midpoint with nothing in the FC able to detect it |
| **F** | Does a zeroed position mean mechanically homed? | **No, and the firmware must never conflate them.** `_homed_this_boot` is set only by a completed homing run. A zero at power-up position says only that the drive now reports 0 where the shaft happens to be |
| **G** | If it would overwrite a calibrated origin, do not make it unconditional | **Agreed, and the recommendation is stronger: do not implement it at all for stage C.** The host-side alternative in C-1 already ships and needs no new code |
| **H** | Prevent a non-zero speed limit moving to an old target | **Already prevented** - see the table above. The probe uses speed limit 0 throughout INIT, and the first non-zero speed limit carries the measured position |
| **I** | Preserve limits, feedback validity, origin validity, arming, FAULT, three-axis RUN | Stage C as proposed changes none of them. See C-6 |
| **J** | Comm failure or FC reboot after one or two motors have been zeroed | **Decisive against automatic zeroing.** `_mid_offset_valid[]` and `_homed_this_boot` are RAM only and are lost on an FC reboot, while a persistent drive zero is not. Two axes re-zeroed and one not leaves three axes in **two different coordinate frames with no record anywhere that the FC can read.** The FC cannot even detect the condition |

#### C-2. The probe frame, per configured mode

The probe is a **motion-command frame sent while the lifecycle forbids motion**, which is the
one genuinely new thing stage C asks for. Its payload is mode-specific.

| `PNU_MODE` | Frame | DLC | Payload | Motion intent |
|---|---|---|---|---|
| 1, Pos-Vel | `(1 << 8) \| motor_id`, so `0x101`/`0x102`/`0x103` | 8 | `float32_le(hold) \|\| float32_le(0.0f)` | V2: no rotation toward the target. **Not torque free** - V3 |
| 0, MIT | `0x001`/`0x002`/`0x003` | 8 | `encode_mit()` of a default `AP_PNUGimbal_Target` - p, v, kp, kd, t all **physically zero** | **Torque free.** kp = 0 and kd = 0 means no position or velocity feedback term, so the commanded torque is zero. Note that this is *not* an all-zero payload: section 4.1's unsigned offset mapping puts physical zero near mid-range |
| 2, Velocity | `0x201`/`0x202`/`0x203` | **4** | `float32_le(0.0f)` | A velocity hold. The drive resists motion; **not torque free** |

`hold` is `0.0f` until the axis has produced one accepted feedback frame, and
`_axis[axis].feedback.position_rad` after that. **The second and later frames therefore command
the drive to stay exactly where it already is, so commanded motion is zero even if the drive
ignores a zero speed limit.** Only the first frame of a boot rests on V2.

The first Pos-Vel probe frame of a boot is literally `00 00 00 00 00 00 00 00` on `0x101`.

#### C-3. Sequential onset, cumulative maintenance - and why strictly sequential cannot work

Section 3's step 10, "advance to the next motor only after the current motor passes", is right
about the **onset** order and wrong about what happens afterwards. `AP_PNUGIMBAL_FB_TIMEOUT_MS`
is 500 ms and `check_feedback_timeout()` runs every tick in every state. **If probing of axis 0
stops when axis 1 begins, axis 0's feedback goes stale before axis 2 is reached**, and
`all_axes_enabled()` can never be true. On a per-command drive the probe *is* the feedback.

So: **start axes in order, but once an axis is DETECTED it joins the probe set and keeps being
probed for the rest of INIT.** By the time the third axis answers, all three are being probed at
10 Hz and all three carry fresh feedback, and INIT's existing `all_axes_enabled()` check fires
on its own with no new exit condition.

Proposed per-axis sub-state, inside INIT, **not** a new top-level state - INIT already owns
"the drive is not ready", `allow_transmit()` is already true there, `healthy()` is already
false, and the 5000 ms timeout is already the backstop. A new top-level state would mean a
fourth `switch` arm, another `GIMB` `St` value and another set of invariants to defend.

```text
IDLE -> CLEARING -> ENABLING -> PROBING -> DETECTED
                                    |
                                    +-----> FAILED   (per-axis budget exhausted)
```

| Sub-state | Entry action | Leaves when | Reports |
|---|---|---|---|
| `IDLE` | - | this axis becomes the active one | - |
| `CLEARING` | `queue_clear_errors(axis)` | that axis has nothing pending | `CLEAR requested` |
| `ENABLING` | per-axis enable | that axis has nothing pending | `ENABLE requested` |
| `PROBING` | probe frame every `AP_PNUGIMBAL_PROBE_PERIOD_MS` | `feedback.valid` **and** `frame_cnt` has advanced past the value snapshotted on entry | `Pos-Vel probe transmitted` |
| `DETECTED` | stays in the probe set | INIT ends | `Feedback detected`, with position, raw status and `frame_cnt` |
| `FAILED` | - | INIT ends | `Initialization failed`, with the reason |

`Zero Setting requested` and `Zero Setting verified` from section 5's list are **deliberately
absent** - see C-1.

**Two existing primitives are all-axis and would have to gain per-axis siblings.**
`queue_enable(bool)` (`AP_PNUGimbal_CubeMars.cpp:482`) loops all three axes, and `any_pending()`
(`:288`) is global. Sequential init needs `queue_enable_axis(uint8_t, bool)` and
`axis_pending(uint8_t)`. **The existing all-axis `queue_enable(false)` must stay exactly as it
is**: `set_state(FAULT)` depends on disabling every axis, and narrowing it would be a safety
regression.

#### C-4. Timeout budget - and the answer to section 6's question

**5000 ms is sufficient, but only without a retry counter on top of the probe.**

| Item | Value | Why |
|---|---|---|
| Per-axis budget | **1000 ms** proposed | At a 100 ms probe period that is ten attempts. The probe *is* the retry: an explicit retry count multiplying a timeout that already contains repeats is double counting |
| Three axes | 3000 ms | Plus two or three ticks each for `CLEAR` and `ENABLE` to go out |
| `AP_PNUGIMBAL_INIT_TIMEOUT_MS` | **5000 ms, unchanged** | ~2000 ms margin. It stays the hard backstop, so a sequence that hangs still ends in FAULT at the same moment it does today |

Three retries of 500 ms per axis would be 4500 ms and would leave no margin. Do not add one.

#### C-5. Feedback validation - what already exists, and what stage C adds

Section 5's list is almost entirely already enforced in `handle_frame()`
(`AP_PNUGimbal_CubeMars.cpp:420`):

| Requirement | Where | Status |
|---|---|---|
| Feedback id matches the configured Master ID | `:430` | **exists** |
| Motor id from the payload | `:448`, low nibble of D0 | **exists** - four bits only, so ids 1-15 and distinct is the configuration contract |
| Valid frame format and length | `:426` IDE/RTR/error reject, `:438` DLC | **exists** |
| New feedback after the probing command | `frame_cnt` at `:459` | **exists as a counter**; stage C adds the snapshot-and-compare |
| Expected motor control status | `status_is_enabled()` in `all_axes_enabled()` | **exists**, and see the open question below |
| Bounded timeout and retry | - | **new**, C-4 |
| Explicit failure handling | - | **new**, the `FAILED` sub-state |

**`COMM_DETECTED` is not RUN readiness, and the code already says so.** One accepted frame sets
`feedback.valid`; `all_axes_enabled()` additionally requires every axis to be valid *and*
reporting `0x1` *at the moment it is evaluated*, and `check_feedback_timeout()` takes `valid`
away again after 500 ms. Stage C must not latch anything that bypasses either.

**Open question that blocks the design: what status does a drive report when it answers a
Pos-Vel command having never received `ENABLE`?** V1 did not record it. If it is `0x0`
*disabled*, then `all_axes_enabled()` stays false, INIT times out, and the `ENABLE` step in the
sequence is load-bearing rather than "preventive". If it is `0x1`, the drive is in control mode
without having been told to enter it. **This single nibble decides whether the sequence works,
and it has to be read off the bench before implementation.**

#### C-6. What stage C does not change

- `all_axes_enabled()` still requires three axes. **A single motor still cannot reach RUN**,
  which keeps single-motor bench work possible without weakening the three-axis rule.
- No change to fault handling, the status policy, or debounce - `GIMBAL-009` untouched.
- No change to the mechanical clamp, `PMAX`/`VMAX`/`TMAX` consistency, feedback validation,
  origin validity, `healthy()` or the arming interlock.
- No change to Stage 5 homing or `GIMBAL-006`.
- `CAN_Dn_PNU_GDLY` and the STANDBY state are preserved exactly; the probe runs inside INIT,
  after the delay, as `GPRB` does.
- **One axis being initialised cannot move another.** The probe is per-axis by construction, and
  `allow_motion()` stays false throughout INIT, so `send_motion()` still never runs.

#### C-7. The consequence nobody has had to face yet

**If stage C works, a real CubeMars motor will reach RUN for the first time.** Today it cannot,
because there is no feedback. In RUN the mount accepts `AP_Mount` targets, `advance_commanded()`
slews toward them at `CAN_Dn_PNU_SLEW`, and with `PNU_HOME = 0` those targets are referenced to
wherever the encoder sat at power-up - the `position UNCALIBRATED, stops not protected`
condition. **The first real motion of this gimbal is therefore a RUN event, not a probe event**,
and the mechanical precautions matter far more for stage C than they did for stage B.

A related gap, already measured in SITL on 2026-12-07: `seed_commanded_from_feedback()` sets
`commanded` but **not** `target_valid`, so RUN transmits nothing until `AP_Mount_PNUGimbal`
sends a target. On a per-command drive that is a feedback blackout of up to 500 ms immediately
after ALIGN. Two options, neither chosen here:

1. Require `MNT1_TYPE = 15` for stage C bench work, and say so. No code change.
2. Have ALIGN seed `target` from `commanded` and set `target_valid`, so RUN's first frame
   commands the position just measured. Two lines, but it changes what `target_valid` means
   from "the mount has asked for something" to "there is something safe to send".

#### C-8. Proposed code changes

**Nothing here is implemented.**

| File | Change |
|---|---|
| `AP_PNUGimbal_Backend.h` | `CommState` enum; per-axis `_comm[]`; `_comm_axis`; `_comm_axis_started_ms`; constants `AP_PNUGIMBAL_COMM_AXIS_MS` (1000) and the reuse of `AP_PNUGIMBAL_PROBE_PERIOD_MS` (100). New pure virtuals `queue_enable_axis()`, `axis_pending()`, `send_probe(uint8_t axis, float hold_rad)` |
| `AP_PNUGimbal_Backend.cpp` | `run_comm_init(now_ms)` called from the INIT arm of `run_state_machine()`, beside the existing `run_probe()`; per-axis advance; the statustext ladder. `enter_init()` resets the comm state |
| `AP_PNUGimbal_CubeMars.cpp` | `queue_enable_axis()`, `axis_pending()`, `send_probe()` building the mode-specific frame of C-2; `transmit()` gains the probe branch **before** the `allow_motion()` gate, guarded by the new parameter and by `_state == INIT` |
| `AP_PNU_CAN.{h,cpp}` | one parameter, `CAN_Dn_PNU_GCMI`, index **34**, default **0**, `0:Disabled,1:Sequential Pos-Vel probe`, `@RebootRequired` |
| `AP_PNUGimbal_Backend.cpp` logging | a new `GCMI` record written only while comm-init runs: axis, sub-state, `frame_cnt`, raw status, position, probes sent. **Not** an extra `GIMB` field - `GIMB`'s 15-field format is a stated verification property |
| `tests/test_pnugimbal_backend.cpp` | pure-function tests for the sub-state advance and the budget arithmetic, in the style of `probe_stop_reason()` - `GCS_SEND_TEXT` cannot run in the test binary |
| `Tools/pnu/sitl_can/fake_gimbal.py` | see C-9 |

**No existing parameter index is renumbered and no existing default changes.**

#### C-9. SITL test matrix

The fake gimbal currently **contradicts the new hardware finding**: `handle_universal()`
(`fake_gimbal.py:211`) answers a universal with feedback whenever `--fb-mode per-command`. It
needs a new mode, proposed `--fb-mode posvel-only`, plus a speed-limit-aware model.

| Behaviour to add | Matches |
|---|---|
| No feedback from `CLEAR` alone | Stage B bench, `rx_received = 0` |
| No feedback from `ENABLE` alone | Stage B bench |
| Feedback from an ordinary Pos-Vel command, **with no prior `ENABLE`** | V1 |
| `Pos-Vel(0, 0)` does not rotate toward 0 | V2 |
| Holding torque reported under manual displacement at zero speed limit | V3 |
| `Pos-Vel(0, v > 0)` rotates toward 0 | V5 |
| Zero Setting resets the reported position | V6 - **simulated only**, and the fake must say so |

| # | Scenario | Expect |
|---|---|---|
| S1 | Three axes, `posvel-only` | Three `Feedback detected`, INIT -> ALIGN -> RUN |
| S2 | One axis present, two absent | Axis 0 `Feedback detected`, axes 1-2 `Initialization failed`, INIT timeout -> FAULT. **RUN not reached** |
| S3 | Axis 1 answers with the wrong motor-id nibble | `PNUGimbal: feedback from motor id ?N`, that axis fails |
| S4 | Wrong Master ID on the fake | `PNU_CAN: unclaimed frame 0x...`, all three fail |
| S5 | Axis 2 answers then goes silent | Axis 2 detected, then `feedback lost`, `all_axes_enabled()` false, INIT timeout |
| S6 | Short feedback frame, DLC < 8 | `PNU_CAN: short frame`, axis not detected |
| S7 | Axis 0 reports `0xA` during INIT | Existing `fault during init` path, **unchanged** - `GIMBAL-009` |
| S8 | Partial init then FC restart | Every axis starts from `IDLE`; no state survives |
| S9 | `GDLY = 10000` with the sequence | Sequence starts at 10 s, three axes inside 5 s |
| S10 | `GCMI = 0` | Byte-for-byte the stage B behaviour |
| S11 | Speed limit raised with a stale target | Must be **unreachable** - assert no RUN frame carries a position the axis did not report |

#### C-10. Hardware sequence, and the questions that must be answered first

**Required before any implementation.** Three readings, none of which need new firmware:

| # | Question | How |
|---|---|---|
| Q1 | **What status nibble does the drive report when it answers Pos-Vel with no prior `ENABLE`?** | Capture one feedback frame on an analyser and read `D0[7:4]`. Blocks C-5 |
| Q2 | **Was V6's Zero Setting a `0xFE` CAN frame on the Pos-Vel command id, or the vendor utility over UART?** | From the bench record. Decides whether anything is known about the CAN zero path at all |
| Q3 | **Does Zero Setting persist across a motor power cycle?** | Zero, power-cycle the motor only, read the reported position. Answers 4A and 4B, and is required before Stage 5 can rely on it |
| Q4 | What changed on the bus between the `tx_success = 0` and `tx_success = 156` runs? | From the bench record |

**Then, with stage C implemented and `GCMI = 1`:**

| Step | Action | Pass |
|---|---|---|
| 1 | `GCMI = 0`. Reboot | Stage B behaviour reproduces: ~156 frames, `rx_received = 0` |
| 2 | `GCMI = 1`, one motor, `MNT1_TYPE = 15`, payload removed, shaft free, supply current limit low | `Feedback detected` for the connected axis with a position and a status; the other two `Initialization failed`; INIT timeout -> FAULT. `rx_received > 0`. **RUN not reached, and that is the pass** |
| 3 | Watch the shaft through the whole window | **No motion.** V2 says there should be none; V3 says holding torque is present, so the shaft will resist being turned |
| 4 | Read `@SYS/can0_stats.txt` | `rx_received` roughly equals the probe count for the connected axis |
| 5 | Three motors, same precautions | All three detected, ALIGN, RUN. **This is the first time a real mount reaches RUN - treat it as the first-motion test, per C-7** |

#### Remaining risks and unresolved assumptions

- **Q1 is unanswered and the design depends on it.**
- **Zero Setting semantics remain entirely unverified** (4A, 4B, 4C, 4D). This review's
  recommendation is to need none of them.
- **The holding torque at zero speed limit has no measured bound** - V3 says it exists, not how
  large it is. This is `GIMBAL-006` and stage C does not resolve it.
- **V2 was observed with no external mechanical load.** A loaded axis at zero speed limit may
  not hold position identically.
- **The drive's reported position must lie inside `+-PNU_PMAX`** or the 16-bit feedback field
  saturates. With a bench `PMAX` of 1.2 rad and an arbitrary power-up position this is a real
  possibility and nothing in the firmware would report it as anything but a wrong angle.
- **The RUN blackout of C-7 is unresolved** and would show up as a feedback timeout seconds
  after a successful initialisation.
- Nothing here changes the fact that the feedback **rate** is still unchosen, which is the part
  of `GIMBAL-001` that blocks step 3f.

### Stage C1 implemented, 2026-12-07 - sequential Pos-Vel communication commissioning

Everything in this subsection is implemented in the working tree and exercised in SITL.
It supersedes the implementation sketch in `C-8` above; the reasoning in `C-1` to `C-7`
still stands and is not repeated.

#### Q1-Q4, as resolved on the bench, and what the firmware does about each

| Q | Resolution (operator, 2026-12-07) | What C1 does |
|---|---|---|
| Q1 | The drive answers a Pos-Vel command **with no preceding `ENABLE`**. `D[0]` upper nibble is the status/ERR code, lower nibble the motor id | **A frame is not a pass.** `comm_judge()` requires a fresh frame **and** `status_is_enabled()`. `CLEAR` and `ENABLE` are kept as one-time per-axis steps, and **no feedback is expected from either** |
| Q2 | Zero Setting was issued **over CAN**, not UART | Verified against the source, below. **Not added to any automatic path** |
| Q3 | The zero **appears to persist across motor power cycles**. Bench observation, not a manufacturer guarantee | Treated as persistent and safety-critical. C1 transmits no `0xFE` in any state; `request_zero()` keeps its `MAINTENANCE`/`FAULT`-only gate |
| Q4 | The 2026-12-07 transmission failure was **incorrect CAN_H/CAN_L wiring** | Both readings are preserved below. The `no CAN TX` probe-stop rule is unchanged and did not fire on the corrected bus |

#### The wiring fault, and why both readings must stay on the record

All four bench runs below happened on **2026-12-07**, so they are named by event rather than by
date.

| Reading | `tx_requests` | `tx_success` | `tx_timedout` | `rx_received` | Bus condition |
|---|---|---|---|---|---|
| **First boot** | 9 | 0 | 9 | 0 | **CAN_H/CAN_L reversed.** Nothing acknowledged a single frame |
| **Stage B run** | 156 | 156 | 0 | 0 | Wiring corrected, `ECR = 0`. Every frame acknowledged; the drive still transmitted nothing |

**The first-boot reading is not the current bus condition and must not be cited as one.**
It remains on the record because it is the evidence behind the `tx_timedout` analysis in
"Correction - `tx_timedout`, not `tx_abort`, is the no-peer signature" above, which is still
the correct reading of the HAL and is still how a disconnected bus will present.

What the corrected reading leaves is a **narrower** `GIMBAL-001`: the bus is electrically
sound at 1 Mbit/s, and `CLEAR` plus 150 repeated `ENABLE` frames still produced zero feedback.
That is what C1 exists to get past.

#### Q2 verified against the source - the zero command was already correct

`AP_PNUGimbal_CubeMars::send_universal()` builds `FF FF FF FF FF FF FF FE` at DLC 8 on
`(mode << 8) | motor_id`, from `UNIVERSAL_ZERO = 0xFE`. That matches protocol note section 3.
No encoding change was needed and none was made.

`request_zero()` already refuses outside `MAINTENANCE` and `FAULT`, so C1 cannot issue a zero:
`COMMISSION` is neither.

**One consequence to be aware of on the bench.** A C1 run ends in `FAULT`, and `FAULT` is a
state where an operator-issued zero **is** permitted. Combined with Q3's persistence finding,
an accidental zero request immediately after a commissioning run would silently redefine the
drive's coordinate reference. This is pre-existing behaviour, not something C1 introduces, and
it is recorded here because C1 makes `FAULT` a routine end state rather than an error.

#### What was added

| Item | Where | Default |
|---|---|---|
| `CAN_D1_PNU_GCMI`, index 34 | `AP_PNU_CAN.cpp` | **0, disabled.** `1` = sequential Pos-Vel commissioning. `@RebootRequired` |
| `State::COMMISSION = 7` | `AP_PNUGimbal_Backend.h` | **Appended.** `GIMB`'s `St` column logs the raw value, so the numbering is a wire format |
| `CommState` (IDLE, CLEARING, ENABLING, PROBING, DETECTED, FAILED) | same | per-axis progress, logged as `GCMI.CSt` |
| `comm_judge()` | `AP_PNUGimbal_Backend.cpp` | a pure function, so the verdict is unit-testable without a CAN interface |
| `queue_enable_axis()`, `axis_pending()` | backend + CubeMars | per-axis `ENABLE`. `queue_enable(false)` stays **all-axis** because `set_state(FAULT)` depends on it |
| `send_probe()` | `AP_PNUGimbal_CubeMars.cpp` | the no-motion frame **for the configured mode** |
| `GCMI` log record | `log_commission()` | `TimeUS,I,CSt,Prb,Vld,FCnt,Age,Stat,Pos`, written only in `COMMISSION` |

Flash cost on CubeOrangePlus, against the stage B commit: **1,745,552 -> 1,748,016 bytes
(+2,464), 218,056 bytes free.**

#### The exact frame sequence, as SITL recorded it

Per axis, in order, on `(mode << 8) | motor_id`. With the default ids - `ROLID 3`, `PITID 2`,
`YAWID 1` - Pos-Vel mode puts roll on `0x103`, pitch on `0x102` and yaw on `0x101`:

```text
10.235  0x103  FF FF FF FF FF FF FF FB   CLEAR     roll
10.249  0x103  FF FF FF FF FF FF FF FC   ENABLE    roll
10.269  0x103  00 00 00 00 00 00 00 00   Pos-Vel   roll    position 0.0f, speed limit 0.0f
10.277  0x102  FF FF FF FF FF FF FF FB   CLEAR     pitch
10.283  0x102  FF FF FF FF FF FF FF FC   ENABLE    pitch
10.310  0x102  00 00 00 00 00 00 00 00   Pos-Vel   pitch
10.314  0x101  FF FF FF FF FF FF FF FB   CLEAR     yaw
10.327  0x101  FF FF FF FF FF FF FF FC   ENABLE    yaw
10.348  0x101  00 00 00 00 00 00 00 00   Pos-Vel   yaw
10.358  0x103  FF FF FF FF FF FF FF FD   DISABLE   roll     \
10.358  0x102  FF FF FF FF FF FF FF FD   DISABLE   pitch     > the existing all-axis shutdown
10.358  0x101  FF FF FF FF FF FF FF FD   DISABLE   yaw      /
```

The probe repeats every 100 ms for as long as the axis has not passed, and for the rest of the
run once it has. **No `0xFE` is transmitted in any state, and every Pos-Vel frame carries a
speed limit of exactly `0.0f`** - `send_probe()` does not read `CAN_Dn_PNU_PVEL`.

In MIT mode the probe is `encode_mit()` of a default-constructed target - `kp = kd = t = 0`,
which the unsigned offset mapping of section 4.1 makes genuinely torque-free. In velocity mode
it is a zero rate. **Only the MIT form is passive**; the Pos-Vel form holds position, per `V3`.

#### Per-axis detection: what counts as a pass

`comm_judge()`, in order:

1. **fault** - `status_is_fault()` on valid feedback - aborts at once, outranking a frame that
   would otherwise have passed on the same tick. Appendix 1 item 6.
2. **pass** - `feedback.valid` **and** a frame arrived that the previous tick had not **and**
   `status_is_enabled()`. Q1 is the reason all three are required.
3. **budget expired** - `AP_PNUGIMBAL_COMM_AXIS_MS`, 1000 ms from `comm_begin_axis()` - fails
   as `no feedback` if nothing ever arrived, or `answered but never ENABLED` if something did.
   The two have different causes and different fixes, so they are reported separately.
4. otherwise wait.

"A frame arrived" is `feedback.frame_cnt` moving, which `handle_frame()` increments only after
the Master ID, DLC and motor-id-nibble checks pass. A frame counts as an **answer** only once
at least one probe has reached the interface, so an autonomously transmitting drive cannot be
credited to a probe that never went out.

Three axes at 1000 ms each fit inside `AP_PNUGIMBAL_INIT_TIMEOUT_MS`, and ten probes per axis
fit inside the budget. There is no separate retry counter: **the probe is the retry.**

#### Sequential onset, cumulative maintenance - and the measurement that shows why

An axis that has passed **keeps being probed**. Dropping it would be wrong, not merely
wasteful: `AP_PNUGIMBAL_FB_TIMEOUT_MS` is 500 ms and `check_feedback_timeout()` runs every tick
in every state, so on a drive that answers only what it is asked, axis 0 would go stale while
axis 2 was still being probed.

The one-motor SITL run shows it directly: roll finished `10 probes 10 answers` over pitch's
full 1000 ms budget, having needed only 1 probe to pass. Freshness is judged from
`feedback.valid`, which is maintained from each frame's own arrival time - the 100 ms period is
a request to the scheduler, not a guarantee, and nothing in C1 assumes it was honoured.

#### What C1 deliberately does not do

- **It never reaches `ALIGN` or `RUN`.** Every run ends in `FAULT`, pass or fail. C2 is a
  separate decision.
- **It commands nothing.** `allow_motion()` is false in `COMMISSION`, and `enter_commission()`
  also clears `target_valid` on every axis so this is true of the data as well as the control
  flow. No Mount target and no non-zero speed limit can reach the bus.
- **It latches no origin.** `midpoint_acceptable()` still answers `not homing` in `COMMISSION`
  (`GIMBAL-007`).
- **It cannot run armed.** `healthy()` is false outside `RUN`, so `AP_Mount::pre_arm_checks()`
  refuses the arm; and `run_commission()` checks `get_soft_armed()` before anything else, so a
  forced arm terminates the run rather than racing it.
- It does not weaken `all_axes_enabled()`, the feedback validation, the arming interlock,
  origin validity, `GIMBAL-006`, `GIMBAL-009` or Stage 5 homing. None of those files changed.

#### Safe shutdown, and the hazard it carries

`comm_finish()` reuses `set_state(FAULT)` unchanged: origin invalidated, **all-axis** `DISABLE`
queued, every target cleared, and `allow_transmit()` then returns `any_pending()` so the
disable goes out and the driver falls silent.

**The disable removes holding torque.** During commissioning the drive is holding position
against disturbance (`V3`); after the disable it is not, and an axis carrying a payload will
move under gravity. That hazard belongs to the mechanical setup, and the bench procedure
requires an unloaded axis because of it.

#### SITL results, 2026-12-07

SITL, three fake CAN devices on `vcan0`, `CAN_D1_PNU_OPTS = 7`, `CAN_D1_PNU_MODE = 1`
(Pos-Vel), fake gimbal `--fb-mode posvel-only`. That mode was added to the fake for this work
and models the bench exactly: **no feedback from `CLEAR` or `ENABLE`, one frame per motion
command, answered whether or not the drive was ever enabled.**

`CAN_D1_PNU_GDLY = 10000` in every C1 run, for a reason worth recording: with `GDLY = 0` the
commissioning sequence completes at `t = 0.38 s`, before the GCS link is up, and **every C1
STATUSTEXT is lost**. The run is correct and invisible. The delay is what makes it observable.

| # | Required test | Result |
|---|---|---|
| 1 | `CLEAR` produces no feedback | PASS - fake logs the universal, transmits nothing |
| 2 | `ENABLE` produces no feedback | PASS - same |
| 3 | `Pos-Vel(0,0)` produces a feedback frame | PASS - `0x10n 0000000000000000` answered, `TX 3` for three axes |
| 4 | The status nibble is decoded | PASS - `roll enabled (0x1)`, and `st 0xA` reported as `overcurrent` |
| 5 | A non-enabled status does not pass | PASS - held at `0x0`: `roll FAILED - answered but never ENABLED (st 0x0, 9 probes)`. Held at `0xA`: `FAILED - drive reported a fault (st 0xA, 1 probes)` |
| 6 | Roll-only detection succeeds | PASS - fake with ids `3,14,15`: `roll DETECTED`, `pitch FAILED - no feedback`, yaw never started |
| 7 | Three axes initialise sequentially | PASS - roll 10.006, pitch 10.043, yaw 10.082; `COMPLETE` at 10.113 |
| 8 | Detected axes stay fresh | PASS - `roll DETECTED, 10 probes 10 answers` across pitch's whole budget |
| 9 | Missing pitch fails bounded, no yaw | PASS - failed at 11.051, exactly 1000 ms after pitch began; `yaw idle, 0 probes` |
| 10 | Missing yaw fails bounded | PASS - failed at 11.108, 1000 ms after yaw began |
| 11 | Wrong Master ID is rejected | PASS - `MSTID 7` against the fake's `0x000`: `roll FAILED - no feedback (st 0x0, 9 probes)` |
| 12 | Mismatched motor id is rejected | PASS - `ROLID 9`: 10 probes, 0 answers; the fake counted them as unknown ids |
| 13 | Feedback loss during the sequence is detected | PASS - fake silenced while yaw was probing: `roll FAILED, went quiet after detection` at +506 ms, run ends `C1 FAILED (feedback lost)` |
| 14 | Arming prevents or terminates C1 | PASS, both halves - normal arm refused, `MAV_RESULT_FAILED` with `Arm: Mount: not healthy`; **forced** arm accepted and C1 ended on the next tick with `C1 FAILED (armed)` |
| 15 | INIT timeout and FAULT unchanged | PASS - `GCMI = 0`, no feedback: `INIT -> FAULT (init timeout, no feedback)` at exactly 5.001 s after real INIT entry |
| 16 | C1 never enters RUN | PASS - zero `-> RUN` transitions across all twelve C1 runs |
| 17 | No Zero Setting during C1 | PASS - zero `0xFE` frames across all twelve runs |
| 18 | No non-zero speed limit during C1 | PASS - every Pos-Vel frame on the wire was `0000000000000000` |
| 19 | Stage B `GDLY`/`GPRB` still work | PASS - `GPRB = 1` produced 150 universals over the 5 s INIT, `GPRB = 0` produced 9 (3 CLEAR + 3 ENABLE + 3 DISABLE), identical 5.001 s timeout |
| 20 | Normal operation still passes | PASS - default run (MIT, periodic feedback) reached `ALIGN -> RUN (command seeded from measured)`; 140 Python tests and 51 gtests green |

#### Unit tests

`libraries/AP_PNUGimbal/tests/test_pnugimbal_backend.cpp` gained eight tests, 29 total in that
binary. They cover what SITL cannot make deterministic: that a frame without `ENABLED` is not a
pass, that a fault outranks a passing frame on the same tick, that silence and wrong-status are
distinct verdicts, that the budget is a floor and a pass still wins on the tick it expires, the
timing arithmetic above, that `COMMISSION` is appended as 7, and that no origin can be latched
in `COMMISSION`.

`Tools/pnu/sitl_can/test_fake_gimbal.py` gained one test pinning the `posvel-only` asymmetry,
including the case the whole design turns on: a **disabled** drive answers the same probe.

#### Limitations of this validation

- **SITL has no CAN acknowledgement.** `AP_HAL_SITL` counts `tx_success` whenever the socket
  write succeeds, so a write to `vcan0` with nothing reading it still succeeds. The no-peer
  signature - `tx_timedout` climbing with `tx_success` flat - **cannot be reproduced in SITL**
  and is covered only by the gtest against injected counters.
- **The fake is a model, not a measurement.** `posvel-only` encodes six bench observations from
  one unloaded motor. It says nothing about rate, latency, jitter, or behaviour under load.
- **Every SITL latency here is a vcan latency.** The 20-40 ms per axis is the driver tick, not
  anything a real drive will do.
- The `0xA` fault test required re-asserting the fault every 2 ms, because the fake clears its
  status on `CLEAR` exactly as the manual says it should. Whether a real latched overcurrent
  survives a `CLEAR` is **unknown and untested**.

#### Hardware commissioning procedure

Mechanical preconditions from "Single-motor bench commissioning checklist" above still apply in
full: motor-only, no payload, no coupled load, accessible emergency disconnect, and the drive
configured and current-limited through the vendor utility first.

```text
CAN_D1_PNU_OPTS   2          gimbal only, or 7 with the other fakes
CAN_D1_PNU_MODE   1          Pos-Vel, and it MUST match what the PC utility wrote
CAN_D1_PNU_ROLID  <the one motor's id>
CAN_D1_PNU_MSTID  <the configured feedback id>
CAN_D1_PNU_GDLY   10000
CAN_D1_PNU_GPRB   0
CAN_D1_PNU_GCMI   1
```

Reboot, stay disarmed, and watch the STATUSTEXT stream. Expected, with one motor on roll:

```text
PNUGimbal: STANDBY -> COMMISSION (startup delay elapsed)
PNUGimbal: C1 commissioning, Pos-Vel(0,0) probe, no zero-set, no RUN
PNUGimbal: C1 roll: CLEAR+ENABLE requested (id 3)
PNUGimbal: C1 roll DETECTED st 0x1 pos <actual>deg 1/1
PNUGimbal: C1 pitch: CLEAR+ENABLE requested (id 2)
PNUGimbal: C1 pitch FAILED - no feedback (st 0x0, 10 probes)
PNUGimbal: C1 FAILED (no feedback) - motors now disabled
```

**A one-motor bench ends FAILED, and that is the correct result.** The sequence stops at the
first failure and does not try the third axis. What is being read is the per-axis line, not the
verdict.

Capture, in this order and before changing anything:

1. `@SYS/can0_stats.txt` - `tx_requests`, `tx_success`, `tx_timedout`, `rx_received`, `ECR`.
2. The `GCMI` log records: per-axis probe count, valid count, feedback age, status and position.
3. The reported position in the `DETECTED` line, against the shaft's actual physical angle.
   They will not agree unless a zero has been set, and **that disagreement is expected** - it is
   `GIMBAL-007`, not a commissioning failure.

**Do not issue a Zero Setting to "fix" that disagreement.** The run ends in `FAULT`, where
`request_zero()` would accept it, and Q3 says the result may be permanent.

If `rx_received` is still 0 after this, the remaining candidates are the configured Master ID,
the motor id, the configured control mode, and the possibility that this drive answers only
something C1 does not send.

#### Remaining `GIMBAL-001` blockers after C1

C1 answers one question: **does this drive answer a Pos-Vel command on this bus, and does it say
it is enabled when it does.** It does not close `GIMBAL-001`.

- **The feedback rate is still unchosen.** C1 measures response to a 10 Hz probe, not the rate
  a 100 Hz control loop needs. This is what still blocks step 3f.
- **C-7 is unresolved**: if the drive answers only what it is asked, the RUN path's feedback
  depends on the command rate, and a blackout would appear as a timeout seconds after a
  successful initialisation.
- **The holding torque of `V3` still has no measured bound** - `GIMBAL-006`.
- **`PMAX` saturation is unchecked.** The 16-bit feedback position field saturates outside
  `+-PNU_PMAX`; with an arbitrary power-up position nothing in the firmware reports that as
  anything other than a wrong angle.
- **C2 is not written.** Taking a passing C1 into `ALIGN -> RUN` means a real CubeMars motor
  reaching `RUN` for the first time, with the mechanical consequences of `C-7` and
  `GIMBAL-006` live. That is a separate review, not a flag.

### Stage C1 bench result, 2026-12-07 - VERIFIED on three GL60 II motors (first run)

**VERIFIED BENCH OBSERVATION.** Three GL60 II drives, Pos-Vel mode, `GDLY = 12000`,
`GCMI = 1`, disarmed.

| Axis | Motor id | Verdict | Status | Reported position | Probes / answers |
|---|---|---|---|---|---|
| roll | 3 | DETECTED | `0x1` | **-31.1 deg** | 1 / 1 |
| pitch | 2 | DETECTED | `0x1` | **+17.2 deg** | 1 / 1 |
| yaw | 1 | DETECTED | `0x1` | **+35.3 deg** | 1 / 1 |

`C1 COMPLETE (all axes detected)`, then `COMMISSION -> FAULT (commissioning complete)`.
**No Zero Setting was transmitted and the mount never entered RUN**, as designed.

Also reported, per axis, and both are analysed below: an initial `disabled (0x0)` followed by
`enabled (0x1)`, and - after commissioning ended - `feedback lost after 4 / 3 / 3 frames`.

**What this makes VERIFIED.** A GL60 II on the corrected bus **answers a `Pos-Vel(0, 0)` frame
addressed to its motor id, on the configured Master ID, with a decodable feedback frame
reporting status `0x1`.** All three drives did it on the first probe. The host-side chain -
arbitration id, DLC, Master ID filter, motor-id nibble match, status nibble decode, per-axis
routing - is verified end to end against real hardware. This is the thing `GIMBAL-001` was
opened against, and the stage B conclusion that `CLEAR` and `ENABLE` alone are not enough is
confirmed by the fact that a Pos-Vel frame was needed at all.

**`GIMBAL-001` IS NOT CLOSED.** What has been verified is **detection**, not **operation**:

- one frame per axis, over a run lasting roughly 150 ms. Nothing about a **sustained** rate;
- feedback was obtained in `COMMISSION`, where no motion command is permitted. Nothing about
  the RUN path, which is `C-7` and still open;
- the reported positions are motor-frame numbers against an unverified origin, and two of the
  three lie outside the configured mechanical clamp. See below;
- the drives were **not** power-cycled immediately before this run, which matters more than it
  looks. See the reconstruction below.

### The `disabled (0x0)` then `enabled (0x1)` transition, read from the source

**The command ordering C1 produces per axis is fixed and deterministic**, one frame per driver
tick, `comm_begin_axis()` through `run_commission()`:

```text
tick n     CLEAR    FF FF FF FF FF FF FF FB      queue_clear_errors(axis)
tick n+1   ENABLE   FF FF FF FF FF FF FF FC      queue_enable_axis(axis, true)
tick n+2   probe    00 00 00 00 00 00 00 00      send_probe(axis), then every 100 ms
```

`run_commission()` will not advance past `CLEARING` or `ENABLING` while `axis_pending(axis)` is
true, so the order on the wire cannot vary.

**Where the status messages come from.** `AP_PNUGimbal_CubeMars::handle_frame()` compares the
decoded nibble against `prev_status`, which is `0xFF` - an unreachable value, the field being a
nibble - whenever the axis has no valid feedback. So **the first frame after boot always
reports whatever state it found**, and every later frame reports only a change.
`report_status_change()` is edge triggered with no rate limit, deliberately.

**The reconstruction that fits all three observations.** `_comm_last_fc[axis]` is re-baselined
at the `ENABLING -> PROBING` edge, so any frame that arrived before probing began is **excluded
from the probe count and from the answer count**. That is why each axis reports `1 / 1` while
having received three or four frames. Taking the frame counts and the status messages together:

| Frame | Drive's answer | What the FC printed |
|---|---|---|
| `CLEAR` | status `0x0` - it has not been enabled yet | `roll disabled (0x0)` - first frame, `prev_status` was `0xFF` |
| `ENABLE` | status `0x1` | `roll enabled (0x1)` - a change |
| `Pos-Vel(0,0)` probe | status `0x1` | nothing - not a change. **This is the frame that passed** |
| `DISABLE` | nothing - the drive has stopped answering | - |

Per axis that is **3 frames**, and roll's **4th** is one maintenance probe: roll was detected
first and is re-probed every 100 ms for the rest of the run, which on this hardware lasted long
enough for exactly one. **4 / 3 / 3, the two status messages per axis, and `1 / 1` all follow
from one assumption: the drive answers every command frame addressed to it, except after it
has been disabled.**

**That assumption contradicts the stage B bench reading, and the contradiction is not resolved.**
Stage B, on the **same corrected wiring**, put 3 `CLEAR` and 150 `ENABLE` frames out and
recorded `rx_received = 0`. The drive answered no universal command at all. In this run it
appears to have answered two of them per axis.

The hypothesis that reconciles them, and it has a safety consequence: **the drive may only
begin answering once it has received at least one Pos-Vel command since its last power-up**,
and that willingness then persists until power is removed. The C1 drives had been receiving
manual Pos-Vel commands during the bench work that produced `V1` to `V6`; the stage B drive,
in INIT with `allow_motion()` false, had received none since power-on.

**This must be settled before C2, and it is cheap to settle.** Power-cycle all three motors,
send nothing, and run C1 again from a cold FC boot. If the `disabled (0x0)` message disappears
and the frame counts drop to one per axis, the hypothesis holds and the universal commands
elicit nothing on a cold drive - which is a materially different machine from the one just
measured. If C1 fails outright on a cold drive, **the whole Pos-Vel-probe approach is
conditional on prior traffic** and C2 cannot be designed on top of it.

Capture `@SYS/can0_stats.txt` and the `GCMI` records for both runs. `GCMI.FCnt` per axis
settles the frame accounting directly and makes the table above a measurement rather than an
inference from three numbers.

### The post-commissioning `feedback lost` warnings are correct, and the message is not

**Expected, and the source says exactly why.** `comm_finish()` clears `_probe_due` on every
axis and calls `set_state(FAULT)`, which queues the all-axis `DISABLE`. After that the FC sends
no further command, so a drive that answers only what it is asked sends nothing. 500 ms later
`check_feedback_timeout()` - which runs every tick in **every** state - finds each axis stale,
clears `feedback.valid`, prints `feedback lost after N frames` at `MAV_SEVERITY_WARNING` and
calls `invalidate_origin()`.

Every step of that is correct. **The silence is the intended outcome of a successful
commissioning run**, so reporting it as a warning tells an operator that something went wrong
at the exact moment nothing did. It also wastes the one message that would matter if a drive
had died **during** commissioning.

**PROPOSED, NOT IMPLEMENTED - a state-aware suppression that cannot weaken RUN detection.**

The RUN path does **not** go through this function for its safety behaviour. `run_state_machine()`
has its own `State::RUN` arm which faults the mount on `!feedback.valid` and on any status that
is not enabled, every tick. `check_feedback_timeout()` only maintains the `valid` flag and
prints. **Suppressing the STATUSTEXT therefore cannot affect RUN feedback-loss detection**, as
long as the flag and `invalidate_origin()` are left alone.

The proposal is one gate on the message only:

- when `_state == State::FAULT`, replace the warning with a single `MAV_SEVERITY_INFO` line
  naming the cause - the mount has been deliberately disabled and silence is expected;
- in every other state, including `RUN`, `ALIGN`, `HOMING`, `INIT` and `STANDBY`, nothing
  changes;
- `feedback.valid`, `timeout_reported`, `invalidate_origin()` and the `GIMB` record are
  untouched in all states, so the loss is still recorded and still visible in the log.

A narrower alternative is to gate on "entered FAULT from COMMISSION", which cannot affect any
other fault at all. It needs one flag and is the safer of the two if there is any doubt. The
broader gate is defensible because **every** FAULT entry queues the all-axis disable, so
feedback stopping is expected in all of them - but it does give up a diagnostic on a fault that
was caused by something else and whose feedback then also died. Either is acceptable; neither
is implemented.

### The reported positions are motor-frame, and two of three lie outside the configured clamp

**Do not read `-31.1`, `+17.2`, `+35.3` as physical gimbal angles.** They are
`decode_unsigned()` of the 16-bit position field, which is the **drive's own encoder angle**,
measured from **whatever reference the drive's last Zero Setting established**. Q3 indicates
that reference survives power cycles. The firmware's own coordinate comment is explicit:

```text
motor = offset + dir * clamp(mount, -mech, +mech)
mount = dir * (motor - offset)
```

`offset` is the motor-frame angle at the **verified mechanical midpoint**, and it is **0 until
homing establishes it** - which makes both transforms the identity. Nothing has been homed, so
there is **no established relationship between these three numbers and the payload's neutral
attitude.** They are repeatable, not meaningful.

**Against the configured limits they are nevertheless alarming.** With the parameter defaults:

| Axis | Reported motor angle | `MRLL`/`MPIT`/`MYAW` default | Inside `+-mech`? |
|---|---|---|---|
| roll | -31.1 deg | 30 deg | **NO**, by 1.1 deg |
| pitch | +17.2 deg | 30 deg | yes |
| yaw | +35.3 deg | 20 deg | **NO**, by 15.3 deg |

**Confirm the values actually set on this airframe before acting on that table.** If they are
the defaults, then with `offset = 0` the permitted motor interval is literally `[-mech, +mech]`
and two axes are sitting outside it. That is not a fault today - `COMMISSION` and `FAULT`
command nothing - but it is precisely the condition that makes the first RUN command move the
payload, which is `C2-2` below.

Two further readings, both benign here and both worth stating:

- **No `PMAX` saturation.** The 16-bit field spans `+-CAN_Dn_PNU_PMAX`, default 12.5 rad
  (716 deg). All three readings are far inside it. A bench `PMAX` of 1.2 rad (68.8 deg) would
  still contain them, but only just for yaw - and a saturated reading is indistinguishable from
  a real angle.
- **The three values are plausible as "wherever the gimbal was left".** Nothing about them
  suggests a decode error; they are consistent in sign and magnitude with an uncalibrated
  mount resting against or near its travel.

**What must be measured before C2.** For each axis, with the payload at a known physical
attitude, record the reported motor angle. That single measurement per axis gives `offset`
directly and turns every number above into a mount-frame angle. Until then `PNU_HOME = 0`
prints `position UNCALIBRATED, stops not protected` at every boot, and it means it.

### Stage C1 defects to correct before C2

Four, in descending order of consequence. **None is implemented.**

**D1. One answered probe is accepted as a pass, and one frame is not evidence of a link.**
**FIXED 2026-12-07** - see "Stage C1 hardening" below. The text below is the diagnosis as
written; the fix separates `DETECTED` from `VERIFIED` and adds a worst-gap bound.
`comm_judge()` returns DETECTED on the first probe that comes back enabled, and the bench run
shows what that means in practice: the entire verified evidence base for three drives was
**three frames**, in roughly 150 ms. A drive that answers once and then stops - the `C-7`
failure mode, and the one that matters - passes C1 cleanly. The DETECTED-axis maintenance loop
exists to catch exactly that, but it is only effective for as long as the run continues, and
with three healthy axes the run ends about 120 ms after the first detection, far inside the
500 ms feedback timeout. **Proposed:** require a minimum dwell per axis - at least
`AP_PNUGIMBAL_FB_TIMEOUT_MS` plus a margin, so an axis must stay answered across at least one
timeout window - and require N answered probes rather than one, N >= 5. The 1000 ms axis budget
already allows ten probes; nothing needs to get slower except the success path.

**D2. A successful run ends in FAULT, where `request_zero()` is permitted.** **FIXED
2026-12-07** by locking the zero out of a FAULT reached through C1, `MAINTENANCE` untouched. The gate on
`request_zero()` is `MAINTENANCE` or `FAULT`, and C1 makes `FAULT` a **routine** end state for
the first time. Combined with Q3's persistence finding, an operator reaching for a zero to
"fix" the uncalibrated positions above would silently and possibly permanently redefine the
drive's coordinate reference. **Proposed:** either drop `FAULT` from that gate and require
`MAINTENANCE` (`GIMBAL-008` already notes the gate is loose), or require the zero request to
name the axis and be confirmed twice. Not a C1 regression - the gate predates it - but C1 is
what makes it reachable by accident.

**D3. The post-run warning storm, above.** Low severity, high nuisance, and it masks the one
signal that would indicate a real mid-run failure. **FIXED 2026-12-07**, severity and wording
only, and only on a successful run.

**D4. C1 cannot be repeated without a reboot.** **NOT FIXED, BY DECISION 2026-12-07** - no
automatic reinitialisation and no new recovery path; a reboot remains the intended method. `FAULT` is terminal until
`request_clear_errors()`, which `GIMBAL-008` records as having no caller anywhere in the tree.
So each commissioning attempt costs a full FC reboot plus `GDLY`. Acceptable for commissioning;
it will not be acceptable for C2's motion tests, which will want to be repeatable.

### Stage C2 design review, 2026-12-07 - PROPOSED. Nothing below is implemented

> **REFINED by *Stage C2 architecture review* at the end of this issue.** `C2-A` there corrects
> this section's claim that the seeded position is the first transmitted frame - it is not, and
> the correction changes what the first-motion guards have to do. Where the two differ, the
> later section is correct.

C2 is the step that lets a drive which has answered a probe go on to `ALIGN` and `RUN`. It is
the step at which **a real CubeMars motor moves under FC command for the first time**, so the
review below is deliberately more conservative than C1's.

#### C2-1. From communication detection to ALIGN and RUN

**The structural problem, stated exactly.** `INIT` advances on `all_axes_enabled()`, which
needs valid feedback **and** status `0x1` on all three axes. `allow_motion()` is
`RUN || HOMING`, so `INIT` transmits **no motion command at all**. On a drive that answers only
what it is asked, `INIT` can therefore never be satisfied - which is the whole of `GIMBAL-001`.
C1 does not fix this; it sidesteps it in a state that has no exit to `ALIGN`.

Two shapes are possible.

| | **A - probe inside INIT** | **B - COMMISSION gains an exit** |
|---|---|---|
| Mechanism | widen `probe_due()` to `INIT`, run the sequential probe there, let `all_axes_enabled()` fire normally | add `COMMISSION -> ALIGN` on a complete pass |
| Reuses | the existing 5000 ms timeout, the homing branch, `armed and not homed`, `PNU_HOME` handling | the C1 reporting and per-axis verdicts |
| Cost | the INIT arm gets a second job | a second path into `ALIGN` that must replicate every INIT guard |
| Risk | a probe escaping into a state that already permits transitions | **`COMMISSION` stops being the thing that cannot fly**, which is its entire safety value |

**A is recommended.** B deletes the property that makes C1 safe to leave enabled on a bench.
Under A, `COMMISSION`/`GCMI` stays exactly as it is - a terminal diagnostic that cannot reach
RUN - and C2 becomes a separate parameter enabling the probe inside the normal path. The two
features then compose instead of competing, and a failed C2 can be diagnosed by rebooting into
C1.

**Non-negotiable under either shape.** The probe must keep carrying a **zero** speed limit;
`all_axes_enabled()` must not be weakened; the 5000 ms INIT timeout, the `armed and not homed`
refusal, `PNU_HOME` handling and the `position UNCALIBRATED` warnings stay as they are; and the
new behaviour must be **off by default**, as `GDLY`, `GPRB` and `GCMI` are.

**D1 above applies to C2 with more force.** Under A, `all_axes_enabled()` would be satisfied by
the same single frame per axis that C1 accepts, and the next state transition after that is
`ALIGN -> RUN` - commanded motion. A minimum dwell and a minimum answered-probe count are
**prerequisites for C2, not refinements of C1.**

#### C2-2. The first non-zero speed limit is the first motion, and today it is unguarded

`send_motion()` always encodes `_posvel_speed_rads`, straight from `CAN_Dn_PNU_PVEL`
(default **60 deg/s**), and `protocol_init()` refuses to start if it is not positive. **There is
no ramp.** The instant the state machine reaches RUN, the very first Pos-Vel frame carries the
full configured speed limit. Per bench observation `V5`, that is what converts a held position
into a move.

What bounds that first move today:

| Bound | Value | Is it enough? |
|---|---|---|
| Seeded command = measured position | `seed_commanded_from_feedback()` | **only if the feedback is fresh** - see C2-3 |
| Host slew limit | `CAN_Dn_PNU_SLEW`, 45 deg/s default, "provisional, needs bench tuning" | bounds the command rate, not the drive's response to a command it has already been given |
| Drive speed limit | `PNU_PVEL`, 60 deg/s | the only bound on the motor's own travel rate |
| Mechanical clamp | `clamp(mount, -mech, +mech)` with `offset = 0` | **protects nothing while uncalibrated**, and the firmware says so every boot |
| Torque | `GIMBAL-006` | **no verified bound exists** |

**The yaw reading above makes this concrete.** Yaw sits at +35.3 deg with `MYAW` 20 deg. The
seed is +35.3, so the first frame commands no motion - good. But the first mount target is
clamped to at most +20 deg, so the command immediately starts walking **15.3 degrees** away
from where the shaft is, at up to the slew limit, with the drive free to follow at 60 deg/s.
**A correct, in-specification C2 would begin by swinging the yaw axis fifteen degrees**, and
roll a further 1.1 degrees, purely because the configured clamp does not contain the position
the mount powered up at.

**Proposed for C2, in order of importance:**

1. **Ramp the speed limit.** Start RUN at a small value - single digit deg/s - and raise it to
   `PNU_PVEL` over a defined interval, or on an explicit operator action. This is the single
   most effective guard and it is local to `send_motion()`.
2. **Hold the seed before accepting a target.** Spend a defined dwell in RUN commanding exactly
   the measured position with a near-zero speed limit, confirming the drive holds and reports
   the same angle, before any mount target is accepted.
3. **Refuse to start when the measured position is outside the clamp.** Either fault, or
   require the operator to widen `MRLL`/`MPIT`/`MYAW` or calibrate the origin. Silently walking
   the payload into the permitted interval is the worst of the three options and is what the
   code does today.
4. Re-read `GIMBAL-006` before any of this. A speed limit is not a torque limit.

#### C2-3. Host-side position seeding

`seed_commanded_from_feedback()` zeroes the target and copies `feedback.position_rad` when
`feedback.valid`. Two gaps:

- **`valid` means "newer than 500 ms", not "fresh".** A seed taken from a 490 ms old sample of a
  shaft that has since been moved by hand is a step command, delivered at the full speed limit.
  **Proposed:** require an age below one control period - 20 ms is the natural figure, two
  driver ticks - at the `ALIGN` instant, and re-enter `ALIGN` or fault rather than seed stale.
- **A missing axis seeds to zero.** If `feedback.valid` is false the command stays at the
  default-constructed `0.0 rad`, which on an uncalibrated drive is an arbitrary absolute angle.
  `all_axes_enabled()` makes this unreachable today, and it should be made unreachable by
  construction instead: **fault, do not seed, if any axis lacks fresh feedback.**

The zeroing of `kp`, `kd` and `t` in the same call is correct and should stay: in MIT mode that
is a genuinely torque-free first frame.

#### C2-4. Feedback maintenance rate, and the SAR freshness rule

**In RUN the probe is unnecessary - the command stream is the stimulus.**
`AP_PNUGIMBAL_CUBEMARS_CMD_DIVISOR` is 1, so RUN sends one motion frame per axis per driver
tick at `AP_PNU_CAN_LOOP_HZ` = 100 Hz. If the drive answers one frame per command, feedback
arrives at 100 Hz, which clears the 500 ms timeout by a factor of fifty.

**That is an assumption with no measurement behind it, and it is the assumption C2 rests on.**
What is actually known: three drives each answered one probe once. Nothing establishes that the
drive answers **every** command, that it answers at 100 Hz, or what the command-to-answer
latency and jitter are. Bus load is not the constraint - three axes of command plus feedback at
100 Hz is roughly 66 kbit/s against 1 Mbit/s shared with the PMU and SAR - the drive's own
processing is.

**C2 must measure, per axis, before anything flies:** answered fraction of commands, the
latency distribution from command to answer, and the longest observed gap. A new log record, or
two counters added to `GIMB`, is the cheapest way to get it.

**The SAR 40 ms rule does not bind yet, and C2 must not quietly make it bind.**
`AP_PNUSAR_SCHK_ATT_AGE` is **off by default** and `report_schk_once()` says why: `0x404`
ATTITUDE carries ICD 16.4's unavailable sentinels rather than a measured attitude, so there is
no attitude source whose age could be checked, and enforcing a 40 ms rule against a constant
would claim a guarantee that does not exist (`SAR-001`). If a future step makes gimbal feedback
the attitude source, **ICD 14.7's `ATT_FRESH` budget becomes a hard
requirement on this exact path**: better than 25 Hz, measured end to end including decode and
snapshot latency, not merely frames arriving - an ATT source older than 40 ms is an automatic
observation termination. A command-response drive makes that rate a property of the **FC's** command loop, so
any scheduler stall becomes an attitude-freshness failure. Note also that the SAR snapshot's
own bound, `AP_PNUSAR_SNAPSHOT_MAX_AGE_MS`, is **100 ms** - a different number for a different
purpose, and the two must not be conflated.

#### C2-5. Missing or stale feedback during RUN

**The existing behaviour is correct and must not change.** `run_state_machine()`'s `RUN` arm
faults the mount on `!feedback.valid` and on **any** status that is not `0x1`, every tick, with
`report_axis_fault()`. That is `GIMBAL-009` and this review proposes no change to it.

What C2 adds is a new way for it to fire. **On a command-response drive, a feedback gap is
usually a command gap.** If the driver thread is late, the drive is not asked, so it does not
answer, and the FC records a drive failure for an FC-side stall. `PMU-004` already recorded the
CAN loop running at ~81 Hz rather than 100 Hz for exactly this kind of reason.

**Proposed:** log commands sent alongside answers received, per axis, so the two causes are
separable after the fact. **Not proposed:** any relaxation of the fault. And note that 500 ms at
a 100 Hz command rate is **fifty unanswered commands** before the mount faults - a long time to
be holding a payload on an open loop. Shortening `AP_PNUGIMBAL_FB_TIMEOUT_MS` is defensible
**once the rate is measured** and not before; it is a constant that currently protects against
an unmeasured rate.

#### C2-6. Physical position limits and origin calibration

This is the blocker that is furthest from being solved, and C2 cannot paper over it.

- **`offset` is 0 and `PNU_HOME = 0`.** The clamp is therefore applied around the drive's
  encoder zero, which is wherever the last Zero Setting left it. The firmware already announces
  this as `position UNCALIBRATED, stops not protected`.
- **Homing cannot supply the offset in Pos-Vel mode.** `homing_supported()` refuses any mode
  but MIT, because MIT is the only mode in which the **host** bounds the torque pushed into a
  hard stop. The drives are configured Pos-Vel. So Stage 5 homing - which this review does not
  change - is **unavailable on this airframe as configured**, and `GIMBAL-002` is the issue
  that owns it.
- **That leaves a measured offset.** One physical measurement per axis - payload held at a
  known attitude, reported motor angle recorded - yields `offset` directly. It needs somewhere
  to live: three new parameters, or `MAINTENANCE`-mode capture. Either is a design decision
  that belongs to `GIMBAL-007`/`GIMBAL-002`, not to C2.
- **Until an offset exists, `MRLL`/`MPIT`/`MYAW` must be set wide enough to contain the
  observed power-up positions**, or C2-2's refusal must fire. The present values do not contain
  two of the three.

**C2 must not establish an origin by any automatic means**, and in particular must not issue a
Zero Setting to make the numbers look tidy. Q3 indicates that is permanent.

#### C2-7. The first real-motor motion test sequence

Preconditions, all of them: motor-only, **no payload and no coupled mechanical load**; the
drive's continuous output current limit configured and verified in the vendor utility
(`GIMBAL-006`); an emergency power disconnect within reach and tested **before** the FC is
powered; the aircraft disarmed and propellers removed; and C1 passing on a **cold** drive
(see the power-cycle test above).

Then, one axis at a time, never more:

| Step | What | Abort if |
|---|---|---|
| 1 | `PNU_PVEL` reduced to a few deg/s; `MNT1_*_MIN/MAX` clamped to a couple of degrees either side of the measured position; `SLEW` reduced to match | - |
| 2 | Reach RUN. Confirm the first frames command the **measured** position and the shaft does not move | any motion at all |
| 3 | Hold for at least ten seconds. Record feedback rate, latency and status | any status other than `0x1`, any gap over 100 ms |
| 4 | Command **1 degree**. Confirm the direction matches `CAN_Dn_PNU_DRLL`/`DPIT`/`DYAW` and that the reported angle tracks | wrong direction, overshoot, or a reported angle that does not follow |
| 5 | Increase the commanded step and the speed limit in stages, with a hold and a record at each | torque or current near the configured limit; any oscillation; any status change |
| 6 | Only then repeat with the next axis, and only after that with more than one axis live | - |

**Record at every step**: `@SYS/can0_stats.txt`, the `GIMB` records, the commanded versus
reported angle, and the drive's own current if the utility can show it live. **Stop at the
first surprise** - the value of this sequence is entirely in stopping early.

#### Safety-critical blockers before C2 may be written

1. ~~**D1** - one frame is not a verified link.~~ **IMPLEMENTED 2026-12-07**, and **not yet
   verified on hardware**: the sustained window has only ever run against the fake gimbal.
   A bench run is a C2 prerequisite, and its worst-gap figure is the first real measurement of
   how reliably these drives answer.
2. ~~**The cold-drive question.**~~ **SETTLED 2026-12-07** - a full motor power cycle produced
   the same result on all three axes.
3. **No origin, and no homing in Pos-Vel mode.** Two of three axes are currently outside their
   configured clamp, so a correct C2 would move the payload on its first command.
4. **`GIMBAL-006` is unchanged** - no verified torque bound exists, and a speed limit is not one.
5. **The feedback rate is still unmeasured**, which is the original `GIMBAL-001` blocker and the
   thing C1 did not close.

### Stage C1 cold-start bench result, 2026-12-07 - VERIFIED, and a correction

**VERIFIED BENCH OBSERVATION.** All three GL60 II drives **power-cycled**, unchanged stage C1
firmware, `GDLY = 12000`, commissioning starting at `t = 12410 ms`, disarmed.

| Axis | Motor id | Verdict | Status | Reported position | Probes / answers |
|---|---|---|---|---|---|
| roll | 3 | DETECTED | `0x1` | -31.1 deg | 1 / 1 |
| pitch | 2 | DETECTED | `0x1` | +17.1 deg | 1 / 1 |
| yaw | 1 | DETECTED | `0x1` | +35.4 deg | 1 / 1 |

`C1 COMPLETE (all axes detected)`, `COMMISSION -> FAULT`, all three then `disabled (0x0)`, then
`feedback lost after 4 frames` on each axis. No Zero Setting, no RUN.

**The cold-start question is settled and is no longer a stage C1 blocker.** The previous
section raised the possibility that these drives only answer after having received a Pos-Vel
command since power-up, which would have made C1's premise conditional on prior bench traffic.
A full motor power cycle produced the same result on all three axes. **The sequence works from
cold.**

#### CORRECTION - what the status-message order does and does not establish

The previous section's reconstruction table attributed one feedback frame each to `CLEAR`, to
`ENABLE` and to the probe, and concluded that "the drive answers every command frame addressed
to it". **That conclusion is withdrawn.** It was inferred from the ORDER of GCS statustexts and
from three frame counts, and statustext ordering cannot establish a command-to-response
relationship: the messages are queued, the FC sends three commands per axis within about 30 ms,
and `report_status_change()` is edge triggered on whatever the next frame happens to carry.

What the observations actually support, and no more:

| Claim | Status |
|---|---|
| A `Pos-Vel(0, 0)` probe is answered, from cold, with status `0x1` | **VERIFIED**, three drives, two runs |
| The drive emits at least one frame reporting `0x0` before the probe answer | **VERIFIED** - something arrives early reporting disabled |
| **That early frame was caused by `CLEAR`, or by `ENABLE`** | **NOT ESTABLISHED.** Consistent with the ordering, not proved by it |
| The drive answers every command frame addressed to it | **WITHDRAWN** |

**The stage B result stands and is not discarded.** 3 `CLEAR` plus 150 `ENABLE` frames,
`tx_success = 156`, `rx_received = 0`: on that run, on corrected wiring, the universal commands
produced no feedback whatsoever. It remains valid evidence and it remains in conflict with the
`0x0` frames seen here. **The difference is UNRESOLVED.**

#### Position-reference persistence - supporting evidence, not proof

| Axis | First C1 run | Cold-start C1 run | Difference |
|---|---|---|---|
| roll | -31.1 deg | -31.1 deg | 0.0 |
| pitch | +17.2 deg | +17.1 deg | 0.1 |
| yaw | +35.3 deg | +35.4 deg | 0.1 |

The second run followed a **full motor power cycle**, and the reported angles came back within
one tenth of a degree. That is **supporting evidence that the drive's position reference
survives a power cycle**, consistent with Q3.

**It is not proof of permanent Zero Setting storage semantics.** The gimbal was not deliberately
moved between the runs, so an encoder that simply reports its absolute shaft angle from a
factory reference would produce the same table. What would distinguish them: move an axis by
hand between power cycles and see whether the reported angle follows the shaft. Until that is
done, the zero is treated as **potentially persistent and safety-critical** - which is what D2
below acts on.

#### What would settle the stage B / C1 difference, if it is worth settling

The question is narrow: **which command causes the first feedback frame.** Two ways to answer
it, in order of preference:

1. **A CAN analyser capture, no firmware change.** Listen-only on the bus through one
   commissioning run and read the frame order directly. This is the right tool and it costs
   nothing in flash.
2. **If an analyser is not available**, a temporary build that logs the millisecond of each
   transmitted command alongside `GCMI.FCnt`. `GCMI` already carries `FCnt` per axis at 50 Hz;
   adding the transmit timestamps would be enough to attribute each frame. **This is not worth
   shipping** - the question is diagnostic, not operational.

**C1's operational purpose does not depend on the answer.** The sequence produces valid,
enabled feedback from cold on all three axes, which is what commissioning needed. The
attribution question matters only to how the drive is modelled, and `GIMBAL-004` is where that
belongs.

### Stage C1 hardening implemented, 2026-12-07 - D1, D2 and D3

Implemented in the working tree, built for CubeOrangePlus, unit tested and SITL tested.
**D4 is deliberately unchanged**: FAULT stays terminal, there is no new recovery path, and a
reboot remains the way to repeat commissioning.

#### D1 - detection and verification are now separate

**The problem the cold-start run made concrete.** Every axis passed on `1 probe / 1 answer`.
Three frames, in about 150 ms, were the entire evidence base for three drives that will have to
answer a 100 Hz command stream in RUN. A drive that answers once and dies passed identically.

**COMM_DETECTED** - `CommState::DETECTED`, logged as `GCMI.CSt = 4`. Unchanged criteria: one
frame arriving after a probe went out, `feedback.valid`, status nibble `0x1`, no fault code.
It now announces itself as `C1 <axis> detected ... verifying` and **starts the next axis
immediately**; it no longer completes the run.

**COMM_VERIFIED** - `CommState::VERIFIED`, logged as `GCMI.CSt = 6`, appended for the same
reason `State::STANDBY` and `State::COMMISSION` were. Every one of these must hold:

| Criterion | Constant | Value |
|---|---|---|
| Answers that passed every check, counted from the probing baseline | `AP_PNUGIMBAL_COMM_MIN_ANSWERS` | **5** |
| Elapsed since detection | `AP_PNUGIMBAL_COMM_VERIFY_MS` | **500 ms** |
| **Worst** feedback age seen since detection | `AP_PNUGIMBAL_COMM_MAX_AGE_MS` | **<= 250 ms** |
| Status still `0x1`, no fault code | `status_is_enabled()`, `status_is_fault()` | every tick |
| `feedback.valid` never lost | `AP_PNUGIMBAL_FB_TIMEOUT_MS` | 500 ms, unchanged |
| Probe period | `AP_PNUGIMBAL_PROBE_PERIOD_MS` | 100 ms, unchanged |

**Both the count and the window are required.** A drive answering faster than the probe period
cannot shorten the window; a slow one cannot pass on duration alone.

**The worst gap, not the frame count, is the check that matters.** An axis can be answering on
the tick it is judged, have more answers than it needs, and still have been silent for 400 ms
inside its window. `_comm_max_age_ms` records the worst age seen and the bound is **tighter
than the feedback timeout on purpose** - which is also why `FAILED_QUIET` is a backstop that
the shipped constants prevent from firing, rather than the usual failure path. SITL confirms
it: a silenced axis fails at `worst gap 251 ms`, not at the 500 ms timeout.

**Sustained verification without a premature completion, and without tripling the run.** Axes
start in order, but every axis in `DETECTED` or `VERIFIED` is probed and judged **every tick**,
so roll verifies while pitch is still being detected. The run completes only when **all three**
axes are `VERIFIED` at the same time. An axis that has already verified is held to exactly the
same standard for the rest of the run - SITL shows roll verifying at `+503 ms` and then failing
at `+791 ms` when the bus was silenced, which is the behaviour a premature pass would hide.

**Bounded total duration.**

| Bound | Constant | Value |
|---|---|---|
| Detection, per axis, from its CLEAR | `AP_PNUGIMBAL_COMM_AXIS_MS` | 1000 ms, unchanged |
| Verification, per axis, from detection | `AP_PNUGIMBAL_COMM_VERIFY_MAX_MS` | 2000 ms |
| **The whole run**, from `enter_commission()` | `AP_PNUGIMBAL_COMM_TOTAL_MS` | **5100 ms** |

The last is the sum of the worst arrangement of the others plus a tick, and a unit test pins
that relationship. It exists so that no future arrangement of partial failures can leave
`COMMISSION` transmitting indefinitely. A healthy three-axis run takes about **630 ms**.

**None of this measures a rate.** Five answers to a 10 Hz probe says nothing about ICD 14.7's
40 ms `ATT_FRESH` budget, which needs better than 25 Hz measured end to end. That remains
`GIMBAL-001`'s open question and still blocks step 3f.

#### D2 - a FAULT reached through C1 refuses a zero-setting request

`request_zero()`'s gate was `MAINTENANCE` or `FAULT`. C1 made `FAULT` a **routine** end state
for the first time, and C1 ends by printing three uncalibrated motor angles - so an operator
reaching for a zero to tidy them up is the obvious next move, and the evidence above says that
zero may be permanent.

The policy moved into a pure `zero_allowed(state, locked_by_commission, reason)`:

| State | Before | After |
|---|---|---|
| `MAINTENANCE` | allowed | **allowed, unchanged** - this is where zeroing is meant to happen |
| `FAULT`, not reached through C1 | allowed | allowed, unchanged |
| `FAULT`, reached through C1 | allowed | **refused**: `zero refused, FAULT came from C1 - reboot first` |
| anything else | refused | refused, unchanged |

The lock latches for the rest of the boot, because `FAULT` is terminal and the reason this run
reached it does not stop being true. `comm_finish()` announces it on both a pass and a failure.

**`request_zero()` has no caller anywhere in the tree** (`GIMBAL-008`), so this cannot be
reached from SITL or a GCS. Making the policy pure is what makes it testable at all, and two
unit tests now exercise every row of that table - including that `MAINTENANCE` is **not**
locked out, which would otherwise have removed the only sanctioned way to set a zero.

#### D3 - the expected silence after a successful run

After a successful C1 the probe stops and the motors are disabled, so a drive that answers only
what it is asked sends nothing, and 500 ms later `check_feedback_timeout()` reports a loss on
every axis. Correct behaviour, reported as a warning at the exact moment nothing went wrong.

**Only the severity and the wording change, and only on a successful run in FAULT.**

| Situation | Message |
|---|---|
| Successful C1, state is `FAULT` | `INFO`: `<axis> feedback stopped after N frames, expected` |
| **Failed** C1 | `WARNING`: `<axis> feedback lost after N frames`, unchanged |
| RUN, ALIGN, HOMING, INIT, STANDBY, MAINTENANCE | `WARNING`, unchanged |

**Nothing else is suppressed in any state** - `feedback.valid`, `timeout_reported`,
`invalidate_origin()`, the frame counters and the `GIMB` record are untouched. And **RUN's
feedback-loss fault does not come through this function at all**: `run_state_machine()`'s `RUN`
arm faults on `!feedback.valid` and on any non-enabled status every tick, independently of this
message. SITL confirms both halves - the successful run reports `INFO ... expected` and the
failed runs still report `WARN ... feedback lost`.

#### Verification of the hardening

- **Build**: CubeOrangePlus **1,748,924 B** flash used (+908 against the C1 commit),
  **217,152 B** free. SITL copter clean, no warnings.
- **Unit test**: 38 gtests in `test_pnugimbal_backend`, **9 new**: 7 for `comm_verify_judge`,
  the constant relationships and the appended `CommState`, and 2 for `zero_allowed`.
- **SITL**, fake gimbal `--fb-mode posvel-only`:

| Case | Result |
|---|---|
| Three healthy axes | roll/pitch/yaw `VERIFIED 5 answers in 500/500/511 ms, worst gap 101/102/103 ms`; `C1 COMPLETE (all axes verified)` at **+630 ms** |
| An axis that answers once then dies | `roll FAILED verify - feedback gap too long (1 answers, worst gap 251 ms)` - it would have passed before the hardening |
| A 300 ms gap, then recovery | `roll FAILED verify - feedback gap too long (worst gap 253 ms)` - the drive was answering again when judged |
| A **verified** axis silenced later | roll `VERIFIED` at +503 ms, then `FAILED verify` at +791 ms |
| One motor on the bus | `roll VERIFIED, 10 probes 10 answers`; `pitch FAILED - no feedback`; yaw never started |
| Missing pitch / wrong Master ID / wrong motor id | bounded failures at 1000 ms, unchanged |
| Faulted drive (`0xA`) / answers but never `0x1` | `drive reported a fault` / `answered but never ENABLED`, unchanged |
| Arming | normal arm refused `Arm: Mount: not healthy`; forced arm ends the run with `C1 FAILED (armed)` |
| D3 messages | successful run `INFO ... expected`; failed runs `WARN ... feedback lost` |
| Stage B `GDLY`/`GPRB` | 150 universals over the 5 s INIT, `INIT -> FAULT` at 5.004 s |
| Normal operation | `INIT -> ALIGN -> RUN (command seeded from measured)` |
| Python | 140 tests in `Tools/pnu/sitl_can/` |

#### Updated bench procedure

The parameters and preconditions of the C1 procedure above are unchanged. What changes is what
to expect and what to capture.

```text
PNUGimbal: C1 commissioning, Pos-Vel(0,0) probe, no zero-set, no RUN
PNUGimbal: C1 needs 5 answers over 500 ms per axis to VERIFY
PNUGimbal: C1 roll: CLEAR+ENABLE requested (id 3)
PNUGimbal: C1 roll detected st 0x1 pos <actual>deg, verifying
...pitch, yaw...
PNUGimbal: C1 roll VERIFIED 5 answers in 5xx ms, worst gap xxx ms
...pitch, yaw...
PNUGimbal: C1 COMPLETE (all axes verified) - motors now disabled
PNUGimbal: zero-set locked out, reboot to clear
PNUGimbal: <axis> feedback stopped after N frames, expected
```

**Read the worst-gap figure, not just the verdict.** On SITL it is 101-103 ms, one probe
period. On hardware anything materially above that is the first measurement anyone has of how
reliably these drives answer, and it is the number that matters for C2. Capture
`@SYS/can0_stats.txt` and the `GCMI` records - `MxA` carries the worst gap per axis.

**A one-motor bench still ends FAILED**, with the one motor `VERIFIED` and the next axis
`FAILED - no feedback`. That is the correct result; read the per-axis lines.
### Stage C1 sustained verification, 2026-12-07 - HARDWARE VERIFIED

**VERIFIED BENCH OBSERVATION.** Three GL60 II drives, hardened C1 firmware, `GDLY = 12000`,
disarmed. This is the *hardened C1 run*, the fourth bench run of the day.

| Axis | Motor id | Verdict | Status | Probes / answers | Worst gap | Window |
|---|---|---|---|---|---|---|
| roll | 3 | **VERIFIED** | `0x1` | 6 / 6 | **102 ms** | 500-502 ms |
| pitch | 2 | **VERIFIED** | `0x1` | 6 / 6 | **93 ms** | 500-502 ms |
| yaw | 1 | **VERIFIED** | `0x1` | 6 / 6 | **93 ms** | 500-502 ms |

`C1 COMPLETE (all axes verified)`, `COMMISSION -> FAULT`, the zero-set lockout announced, and
the expected feedback-stop messages after shutdown. No Zero Setting, no RUN.

**D1, D2 and D3 are all confirmed on hardware.** Six answered probes per axis over a 500 ms
window replaces the single frame the earlier runs accepted; the zero lockout fired; and the
post-shutdown silence was reported as expected rather than as a warning.

**The worst-gap figures are the first real measurement of how reliably these drives answer.**

| | Worst gap | Probe period | Read as |
|---|---|---|---|
| SITL, fake gimbal | 101-103 ms | 100 ms | the fake answers within the tick it is asked |
| **Hardware, three GL60 II** | **93-102 ms** | 100 ms | **every probe was answered before the next one went out** |

Two of the three axes came in *below* the probe period, which is only possible if the answer
arrived in less than a period - the gap is measured between arrivals, so 93 ms means the
drive's reply beat the following probe by 7 ms. **No probe was missed on any axis.**

**What this does NOT establish, and the limit is the instrument, not the drive.** A 100 ms
probe period cannot resolve a command-to-answer latency finer than itself. These numbers say
the drive answers *within* a period; they do not say whether that is 1 ms or 90 ms, and they
say nothing at all about behaviour at a 10 ms command period. Measuring that needs a different
instrument - see `C2-E` below.

**`GIMBAL-001` stays OPEN.** Status by part:

| Part | Status |
|---|---|
| C1 initial communication detection | **HARDWARE VERIFIED** |
| Cold-start reproducibility | **HARDWARE VERIFIED** |
| C1 sustained communication verification | **HARDWARE VERIFIED** - this run |
| Normal RUN communication at the control rate | **NOT VERIFIED** - blocks step 3f |
| SAR ICD 14.7 40 ms `ATT_FRESH` freshness | **NOT VERIFIED** |
| Stage C2 RUN operation | **NOT IMPLEMENTED** at the time of this run. Stage C2-A was implemented later the same day - see below |
| Stage 5 Pos-Vel homing | **NOT IMPLEMENTED** |

### Stage C2 architecture review, 2026-12-07 - PROPOSED. Nothing below is implemented

This refines the earlier *Stage C2 design review* against a second reading of the source. Where
the two differ, **this section is correct** and the difference is called out.

#### C2-A. CORRECTION - the seeded position is never transmitted

The earlier review said that on reaching RUN "the very first Pos-Vel frame carries the full
configured speed limit" and treated the seeded position as the first command. **That is wrong.**

`AP_PNUGimbal_CubeMars::transmit()` gates every motion frame on
`allow_motion() && commanded_valid(axis)`, and `commanded_valid()` is `_axis[axis].target_valid`
- which **only `set_target()` ever sets true**, and which `set_state(FAULT)` and
`enter_commission()` set false. `seed_commanded_from_feedback()` writes `state.commanded` and
does **not** touch `target_valid`.

So the real sequence on entering RUN is:

1. `set_state(ALIGN)` calls `seed_commanded_from_feedback()`: `commanded.position_rad` becomes
   the measured motor angle on each axis. `target_valid` is still false.
2. ALIGN is a one-shot; the next tick is RUN.
3. **Nothing is transmitted.** `commanded_valid()` is false, so `transmit()` skips every axis,
   and `advance_commanded()` skips every axis for the same reason.
4. `AP_Mount_PNUGimbal::update()` runs at **50 Hz** (`Copter.cpp:237`) and calls `set_target()`
   on all three axes. That is the first moment `target_valid` becomes true.
5. From the next driver tick, `advance_commanded()` ramps `commanded` from the **seed** toward
   the mount target at `CAN_Dn_PNU_SLEW`, and `transmit()` sends that ramped value at 100 Hz.

**The seed is the starting point of the ramp, not a command.** That is better than the earlier
review claimed, and it makes the slew limiter - not the seed - the thing that bounds the first
motion.

**Two consequences that are still real:**

- **`CAN_Dn_PNU_SLEW = 0` disables the limit entirely.** `advance_commanded()` then assigns
  `state.commanded = state.target` whole, and the first transmitted frame is the full mount
  target as a step from the measured angle, at `PNU_PVEL` deg/s. The parameter documents `0` as
  "disables the limit"; for C2 it must be refused, or RUN must refuse to start with it.
- **The ramp still ends where the clamp puts it.** `set_target()` applies
  `mount_to_motor(target, dir, offset, mech)` = `offset + dir * clamp(mount, -mech, +mech)`
  with `offset = 0` while unhomed. The cold-start angles were roll -31.1, pitch +17.1, yaw
  +35.4 deg against default clamps of 30/30/20, so the ramp's destination is **outside the
  shaft's present position by 1.1 deg on roll and 15.3 deg on yaw** no matter what the mount
  asks for. The motion is slew-limited, not absent.

#### C2-B. The first RUN command, point by point

| Question | Answer, from the source |
|---|---|
| How does measured feedback seed the commanded position? | `seed_commanded_from_feedback()` zeroes the target struct and copies `feedback.position_rad` into `commanded.position_rad` **when `feedback.valid`**. `kp`, `kd` and `torque_nm` stay zero, which in MIT mode is genuinely torque-free |
| Can a Mount target replace the seeded target? | **Yes, completely** - and it is the only thing that can make the driver transmit at all. The seed survives only as `held_angle` in the first `advance_commanded()` call |
| How is a non-zero Velocity Limit first introduced? | `send_motion()` encodes `_posvel_speed_rads` from `CAN_Dn_PNU_PVEL` (default 60 deg/s) on **every** Pos-Vel frame. There is no ramp; `protocol_init()` refuses to start if it is not positive. The first frame therefore carries the full configured limit |
| Can the mechanical clamp cause an initial position step? | **Not a step** - the slew limiter is between the clamp and the wire - but it does set a destination the shaft is not at. With `SLEW = 0` it *is* a step |
| How do offsets and origin validity interact? | `offset` is `_mid_offset_rad[axis]` when `_mid_offset_valid[axis]`, else **0**. `invalidate_origin()` clears both the offsets and `_homed_this_boot` together, and `set_state(FAULT)` calls it alongside the all-axis disable. While invalid the clamp is centred on the encoder zero, and the firmware says so every boot: `position UNCALIBRATED, stops not protected` |

**The first-tick slew step is bounded either way.** `advance_commanded()` runs **only in RUN**,
so on the first entry of a boot `_slew_last_valid` is false and the call uses
`AP_PNUGIMBAL_SLEW_DT_NOM_US` (10 ms) - a first step of 0.45 deg at the default 45 deg/s -
rather than an interval measured from whenever the driver last happened to call it. On a
**second** entry to RUN the stamp is stale, but `dt_us` is clamped to
`AP_PNUGIMBAL_SLEW_DT_MAX_US` (50 ms), so the worst first step is 2.25 deg. That second entry
is not reachable today - `request_clear_errors()` has no caller (`GIMBAL-008`) - and C2 must not
make it reachable without re-stamping the slew clock on entry. `PNUCAN-001` is why this
interval is measured rather than assumed.

**Proposed for C2, in priority order:**

1. **Ramp `_posvel_speed_rads`** from a small value to `PNU_PVEL` over a defined interval after
   RUN is entered. Local to `send_motion()`, and it is the only thing that bounds the drive's
   own travel rate.
2. **Refuse RUN with `SLEW = 0`**, or clamp it to a safe maximum while unhomed.
3. **Require a fresh seed.** `feedback.valid` means "newer than 500 ms". Require an age below
   `AP_PNUGIMBAL_SLEW_DT_NOM_US * 2` (20 ms) at the ALIGN instant, and fault rather than seed
   stale. A 490 ms old seed on a shaft that has been moved by hand is a step command.
4. **Refuse RUN when the measured angle is outside `+-mech`**, or require the operator to widen
   the clamp or calibrate the origin. Walking the payload into the permitted interval silently
   is what the code does today and is the worst of the three options.

#### C2-C. INIT to ALIGN to RUN, using the probe that works

**The structural problem is unchanged.** `all_axes_enabled()` needs valid, enabled feedback on
all three axes; `allow_motion()` is `RUN || HOMING`; so INIT transmits no motion frame and, on a
drive that answers only what it is asked, can never be satisfied. That is `GIMBAL-001`.

**Shape A is still recommended** - the probe moves into INIT, and `COMMISSION` keeps its
property of having no exit to RUN. Shape B (a `COMMISSION -> ALIGN` edge) deletes the one thing
that makes C1 safe to leave enabled on a bench.

**What the hardened C1 adds to that recommendation.** D1 exists because one answered frame is
not evidence of a link. **The same argument applies with more force to the path that flies**:
if INIT advanced on the first answered probe, `all_axes_enabled()` would be satisfied by exactly
the evidence D1 was written to reject, and the next transition is commanded motion.

So the proposal is to **hoist C1's detect-then-verify machinery into a shared helper** used by
both `COMMISSION` and `INIT`, rather than writing a second, weaker version of it:

| | `COMMISSION` (C1, shipped) | `INIT` (C2, proposed) |
|---|---|---|
| Entry | `GCMI = 1` | `GRUN = 1`, proposed index 35, default 0 |
| Per-axis sequence | CLEAR, ENABLE, probes at 100 ms | identical |
| Detection | `comm_judge()` | identical |
| Verification | `comm_verify_judge()`, 5 answers / 500 ms / 250 ms worst gap | identical |
| On all axes VERIFIED | `comm_finish(true)` -> FAULT | **fall through to the existing `all_axes_enabled()` branch** |
| On any failure | FAULT, all-axis disable | FAULT, all-axis disable - unchanged |
| Budget | `AP_PNUGIMBAL_COMM_TOTAL_MS`, 5100 ms | **`AP_PNUGIMBAL_INIT_TIMEOUT_MS`, 5000 ms, unchanged** |

**The INIT timeout accommodates it.** Detection is sequential at up to 1000 ms per axis but
verification runs concurrently, so a healthy three-axis run measured 630 ms in SITL and the
bench run completed its windows in 500-502 ms. The worst realistic case - three axes each
taking most of their detection budget - is about 3500 ms, inside 5000 ms. A pathological case
is not: that is what the existing timeout is for, and it still ends in FAULT.

**Non-negotiable under shape A**, and all of these are existing behaviour that C2 must leave
alone: the probe keeps carrying a **zero** speed limit; `all_axes_enabled()` is not weakened;
the `armed and not homed` refusal, the `PNU_HOME` handling and the `position UNCALIBRATED`
warnings stay; `GIMBAL-009`'s RUN status fault stays; and `GRUN` defaults to **0**, as `GDLY`,
`GPRB` and `GCMI` all do.

#### C2-D. Feedback rate - 50 Hz against 100 Hz

**In RUN the command stream is the stimulus; no probe is needed.**
`AP_PNUGIMBAL_CUBEMARS_CMD_DIVISOR` is 1 and `AP_PNU_CAN_LOOP_HZ` is 100, so RUN already sends
one motion frame per axis per driver tick. Note that this is **not** the rate `set_target()`
arrives at - `AP_Mount::update()` is a 50 Hz scheduler task - because `send_motion()` transmits
`commanded()` every tick whether or not it changed.

**Bus utilisation is not the constraint.** A standard 11-bit data frame with 8 data bytes is
108 bits plus 3 bits of intermission, and bit stuffing can add up to about 24 more. At
1 Mbit/s:

| Command rate | Frames/s (3 axes, command + 1:1 feedback) | Bus, nominal | Bus, worst-case stuffing |
|---|---|---|---|
| **50 Hz** | 300 | **3.3 %** | 4.1 % |
| **100 Hz** | 600 | **6.7 %** | 8.1 % |

Either fits comfortably alongside the PMU and the SAR on a 1 Mbit/s bus. **The drive's own
processing, and the FC's scheduling, are the real constraints.**

**Against ICD 14.7's 40 ms `ATT_FRESH` budget** - which is **off today**, because
`AP_PNUSAR_SCHK_ATT_AGE` is excluded from `AP_PNUSAR_SCHK_ICD` and `0x404` carries ICD 16.4's
unavailable sentinels rather than a measured attitude (`SAR-001`):

| | Nominal period | Margin inside 40 ms | Ticks lost before the budget is blown |
|---|---|---|---|
| 50 Hz | 20 ms | 20 ms for decode, snapshot and transport | **1** |
| 100 Hz | 10 ms | 30 ms | **3** |

**100 Hz is recommended, and the reason is margin rather than rate.** Both clear the 25 Hz the
budget implies, but on a command-response drive the feedback rate is a property of the **FC's**
command loop: any scheduler stall becomes an attitude-freshness failure directly. `PMU-004`
recorded that loop running at about 81 Hz rather than 100 Hz before 5.1.26, with no symptom
other than a realised slew limit 0.70-0.72 of the parameter. At 50 Hz a single late tick
exhausts half the budget.

**Keeping 100 Hz costs nothing that has been measured**, and the one number that would change
that - the drive's command-to-answer latency at a 10 ms period - is exactly what `C2-E`
proposes to measure before C2 ships.

#### C2-E. Measuring command-to-feedback delay, gaps and losses

**C1's worst-gap figure cannot answer this.** It is measured between feedback arrivals at a
100 ms probe period, so it resolves nothing finer than a period and says nothing about a 10 ms
one. Three quantities are needed, per axis:

| Quantity | Why |
|---|---|
| **Command-to-answer latency**, distribution not mean | the `ATT_FRESH` budget is end to end; a 30 ms mean with a 60 ms tail fails it |
| **Inter-arrival gap**, worst and histogram | what `GIMBAL-009`'s 500 ms fault and any future shortening of it must be set against |
| **Unanswered commands**, as a fraction | distinguishes "the drive is slow" from "the drive drops frames" |

**Preferred instrument: a CAN analyser, listen-only, no firmware change.** It timestamps both
directions on the wire, needs no FC changes, and is the only method that is not measuring the
FC's own scheduling as well as the drive's response. It would also settle the open stage B / C1
question of which command causes the first feedback frame.

**If an analyser is not available**, the FC-side alternative is small and belongs in C2 rather
than in C1:

- stamp `AP_HAL::micros()` into `_last_cmd_us[axis]` at the end of `send_motion()`;
- in `handle_frame()`, compute `micros() - _last_cmd_us[axis]` as the latency for that axis,
  and `now - feedback.last_update_ms` as the inter-arrival gap;
- count commands sent since the last answer, per axis, as the loss measure;
- log all three in `GIMB` or a dedicated record, at the existing `AP_PNUGIMBAL_LOG_DIVISOR`
  rate of 50 Hz.

**Two caveats that must be in the code if this is written.** `send_motion()` runs on the driver
thread and `handle_frame()` on the CAN RX thread, so `_last_cmd_us[axis]` is written by one and
read by the other - a word-aligned `uint32_t`, benign on this target, but it must say so. And
the latency it yields is **command-to-decode**, which includes the FC's own RX scheduling; only
the analyser measures the wire.

#### C2-F. C1 stays a commissioning path, and keeps its protections

C2 adds a second, separate parameter. **Nothing about `GCMI` changes**: `COMMISSION` keeps no
exit to ALIGN or RUN, commands nothing, latches no origin, terminates on `get_soft_armed()`
before anything else runs, ends in FAULT through the all-axis disable, and locks zero-setting
out of that FAULT. A failed C2 is then diagnosed by rebooting with `GCMI = 1`, which is the
reason for keeping the two apart rather than merging them.

#### C2-G. Mechanical and torque safety

**`GIMBAL-006` remains an open safety prerequisite for any loaded or mechanically constrained
motion, and C2 does not change it.** No verified continuous output torque limit exists for these
drives. `PNU_PVEL` bounds travel **rate**, not effort; bench observation `V3` is that
`Pos-Vel(0, 0)` already generates resisting holding torque of unmeasured magnitude.

Three further constraints, none of which C2 may relax:

- **No automatic Zero Setting**, in any state, and the C1 FAULT lockout stays. The two bench
  runs agreed to within 0.1 deg across a motor power cycle, which is supporting evidence that
  the reference persists.
- **No Pos-Vel contact-based homing.** `homing_supported()` refuses any mode but MIT, because
  MIT is the only mode in which the **host** bounds the torque pushed into a hard stop. Stage 5
  homing is unchanged and remains unavailable on these Pos-Vel drives; `GIMBAL-002` owns that.
- **The origin must come from a measurement**, not from C2. One physical measurement per axis -
  payload at a known attitude, reported motor angle recorded - yields `offset` directly, and
  where it lives is a `GIMBAL-007` decision.

#### C2-H. SITL test matrix

| # | Test | Expected |
|---|---|---|
| 1 | `GRUN = 0` default | behaviour identical to today; INIT still times out on a command-response drive |
| 2 | `GRUN = 1`, three healthy axes | INIT probes, all three VERIFY, `INIT -> ALIGN -> RUN` |
| 3 | `GRUN = 1`, one axis answers once then dies | INIT **does not** advance; FAULT at the verification failure, not at the timeout |
| 4 | `GRUN = 1`, one axis never answers | bounded failure, then the 5000 ms INIT timeout, FAULT |
| 5 | `GRUN = 1` and `GCMI = 1` together | `GCMI` wins; `COMMISSION` still has no exit to RUN |
| 6 | First RUN tick | **no frame transmitted** until the mount's first `set_target()` |
| 7 | First transmitted frame | position = seed + one slew step toward the clamped target; speed limit = the ramp's starting value, not `PNU_PVEL` |
| 8 | Speed-limit ramp | reaches `PNU_PVEL` over the defined interval and not before |
| 9 | `SLEW = 0` | RUN refused, or the limit clamped - never a step |
| 10 | Stale seed | feedback aged past the freshness bound at ALIGN: re-seed or fault, never seed stale |
| 11 | Measured angle outside `+-mech` | refused, with the axis and both numbers in the message |
| 12 | Feedback lost in RUN | `GIMBAL-009` unchanged: fault on `!valid` and on any non-enabled status, every tick |
| 13 | Command/answer instrumentation | latency, gap and loss recorded per axis at 50 Hz |
| 14 | 50 Hz against 100 Hz command rate | feedback follows the command rate 1:1 against the fake |
| 15 | Armed entry to RUN | `armed and not homed` refusal unchanged |
| 16 | Existing C1 matrix | all twelve cases unchanged |
| 17 | Normal operation with autonomous feedback | `--fb-mode periodic` still reaches RUN exactly as today |

#### C2-I. First no-load motor motion test

**Preconditions, all of them.** Motor only, **no payload and no coupled mechanical load**; the
drive's continuous output current limit configured and verified in the vendor utility
(`GIMBAL-006`); an emergency power disconnect within reach and **tested before the FC is
powered**; aircraft disarmed, propellers removed; and the hardened C1 passing on the same
hardware in the same session.

| Step | What | Abort if |
|---|---|---|
| 1 | `PNU_PVEL` to a few deg/s, `SLEW` to match, `MNT1_*_MIN/MAX` clamped to a couple of degrees either side of the measured angle, `MRLL`/`MPIT`/`MYAW` widened to contain it | - |
| 2 | One axis only. Reach RUN and confirm the first frames command the measured position | any motion at all |
| 3 | Hold at least ten seconds. Record latency, gap and loss per `C2-E` | any status but `0x1`, any gap over 100 ms |
| 4 | Command **1 degree**. Confirm direction matches `DRLL`/`DPIT`/`DYAW` and the reported angle tracks | wrong direction, overshoot, or an angle that does not follow |
| 5 | Increase the step and the speed limit in stages, holding and recording at each | torque or current near the configured limit, oscillation, any status change |
| 6 | Repeat per axis, and only then with more than one axis live | - |

Record `@SYS/can0_stats.txt`, the `GIMB` records, commanded against reported angle, and the
drive's own current if the utility can show it live. **Stop at the first surprise** - the value
of this sequence is entirely in stopping early.

#### C2-J. Source files and functions C2 touches

| File | Function | Change |
|---|---|---|
| `AP_PNU_CAN.{h,cpp}` | parameter table | `GRUN`, proposed index 35, `AP_Int8`, default 0, `@RebootRequired`, plus an accessor |
| `AP_PNUGimbal_Backend.h` | constants, members | the ramp interval and its starting speed; the seed freshness bound; `_last_cmd_us[]` |
| `AP_PNUGimbal_Backend.cpp` | `run_state_machine()` INIT arm | run the shared detect-verify helper before `all_axes_enabled()` |
| | `run_commission()` | factor the per-axis machinery out so INIT and COMMISSION share one implementation |
| | `seed_commanded_from_feedback()` | the freshness requirement, and fault rather than seed stale |
| | `set_state()` ALIGN arm | the outside-the-clamp refusal |
| | `advance_commanded()` | the `SLEW = 0` decision |
| `AP_PNUGimbal_CubeMars.{h,cpp}` | `send_motion()` | the speed-limit ramp; stamp `_last_cmd_us[axis]` |
| | `handle_frame()` | latency, gap and loss accounting |
| | `probe_due()` / `transmit()` | widen the probe gate from `COMMISSION` to `COMMISSION or INIT` |
| `Tools/pnu/sitl_can/fake_gimbal.py` | - | a configurable answer latency, so the instrumentation can be tested against a known value |

#### C2-K. The CAN command sequence C2 produces

Per axis on `(mode << 8) | motor_id`, Pos-Vel mode:

```text
INIT       FF FF FF FF FF FF FF FB   CLEAR
           FF FF FF FF FF FF FF FC   ENABLE
           00 00 00 00 00 00 00 00   Pos-Vel probe, repeated at 100 ms until VERIFIED
ALIGN      (nothing - a one-shot that only seeds)
RUN        <pos float32 LE><speed float32 LE>   at 100 Hz, speed ramping to PNU_PVEL
FAULT      FF FF FF FF FF FF FF FD   DISABLE, all axes
```

The INIT frames are byte-identical to C1's. **The only new frame C2 puts on the wire is the RUN
motion frame with a non-zero speed limit**, which is also the only frame in the whole sequence
that is intended to move anything.

### Stage C2-A implemented, 2026-12-07 - SITL only, no hardware run

**Measurement corrected 2026-12-07, before the first hardware run.** The pre-hardware review
asked how a 100 Hz stream could report a worst gap of 1 ms. It could not: the metric was the
feedback **age** sampled at the driver tick, which runs immediately after the RX drain. It is
now measured between arrivals, in microseconds, and RUN is measured as well as the hold.
**A5 carries the detail and the figures; this section otherwise stands as written.**

**What shipped.** `CAN_Dn_PNU_GRUN`, index 35, default **0**. With it set, INIT runs **the same
detect-then-verify sequence C1 runs**, then seeds the command from a measurement no older than
20 ms, holds exactly that angle for 1000 ms while measuring the command and feedback rates, and
enters RUN **still holding it**. Mount targets are refused for the whole session.

**C2-A never commands movement.** That is the point of the stage, not a limitation discovered
afterwards: the thing that would move the mount is a mount target, and `set_target()` returns
early whenever `GRUN` is set. The driver reaches RUN so that the rate measurement continues past
the window and so that `GIMBAL-009`'s RUN status rules apply to it - not so that it can fly.

#### A1. The state machine, and the one new state

```text
STANDBY --GDLY--> INIT --verify--> ALIGN --fresh seed--> HOLD --1000 ms--> RUN
                   |                 |                     |               |
                   +--- any failure, armed, or stale seed, or lost axis ---+
                                            |
                                          FAULT  (all-axis DISABLE, origin invalidated)
```

`State::HOLD = 8`, **appended** - `GIMB`'s `St` column logs the raw value and 0 to 7 are fixed by
every log already recorded on hardware. It sits between ALIGN and RUN in time and at the end of
the enumeration on the wire.

| State | What C2-A does there | Transmits |
|---|---|---|
| `INIT` | `comm_reset`, then C1's sequence per axis: CLEAR, ENABLE, Pos-Vel(0,0) at 100 ms, detect, then verify over 500 ms | universals, then probes |
| `ALIGN` | keeps probing - **all three axes on one clock** - until every axis has a sample under 20 ms old, then re-seeds | probes |
| `HOLD` | commands the measured angle, unclamped, with `PNU_PVEL` as the speed limit. Watches freshness, status and arming | the hold frame at 100 Hz |
| `RUN` | identical frames, identical angle. `GIMBAL-009`'s rules apply. Arming faults | the hold frame at 100 Hz |

**ALIGN needed a shared probe clock, and the reason is worth recording.** Each axis carries its
own probe phase during detection, because each one starts at the moment the axis before it was
detected - 40 ms apart in SITL. Their answers are staggered by the same amount, so **no single
tick ever sees all three axes fresh at once** and a freshness rule that wants all three
simultaneously can never be met. The first SITL run failed exactly this way, faulting at
`stale seed` after the full 1000 ms ALIGN budget. ALIGN now probes the three together and is
satisfied on the next tick.

#### A2. The exact Pos-Vel frames C2-A puts on the wire

Per axis on `(1 << 8) | motor_id`, Pos-Vel mode, DLC 8:

```text
INIT   FF FF FF FF FF FF FF FB    CLEAR,  one axis at a time
       FF FF FF FF FF FF FF FC    ENABLE, same axis, after the CLEAR has left the mailbox
       00 00 00 00 00 00 00 00    Pos-Vel(0 rad, 0 rad/s), repeated at 100 ms
ALIGN  00 00 00 00 00 00 00 00    the same probe, now on one clock for all three axes
HOLD   <measured pos f32 LE><PNU_PVEL f32 LE>    at 100 Hz
RUN    the same frame, at 100 Hz, unchanged until something faults
FAULT  FF FF FF FF FF FF FF FD    DISABLE, all axes
```

**The INIT and ALIGN frames are byte-identical to C1's**, which is deliberate: that is the
sequence three real GL60 II drives have passed twice, and changing it would make the hardware
evidence stop applying to this path.

**The one tension in the design, stated plainly.** The probe carries a **zero position** with a
**zero speed limit**, and requirement 5 asks for no commanded zero-position movement. The probe
was kept because requirement 1 asks for the complete C1 machinery and because the zero speed
limit is what makes the frame harmless: bench observation `V3` is that the drive holds its
current position under it, and three hardware runs at -31.1, +17.2 and +35.4 deg produced no
movement. SITL case 8 below is the same evidence again - an axis parked at 25 deg stayed at
25 deg through ten seconds of probing. **The first frame carrying a non-zero speed limit is the
hold frame, and its target is the angle the drive itself reported a moment earlier.**

#### A3. What is refused, and why each refusal refuses the whole backend

| Condition | Result | Why not just disable C2-A |
|---|---|---|
| `GRUN = 1` and `SLEW = 0` | `PNU_GRUN needs PNU_SLEW > 0`, backend refuses to start | `SLEW = 0` is the **absence** of a limit, not a safe default. C2-A never accepts a target so it cannot bite today; it is required so the parameter set a bench run is signed off with is the one C2-B inherits |
| `GRUN = 1` and `HOME = 1` | `PNU_GRUN needs PNU_HOME = 0` | the endpoint search drives into the hard stops and needs MIT. In Pos-Vel `homing_supported()` already refuses first; this is the check that bites in MIT |
| `GRUN = 1` and `GCMI = 1` | `PNU_GRUN and PNU_GCMI are exclusive` | two commissioning modes that disagree about the ending. Refusing beats a silent precedence rule |
| any of them | **refusing keeps `healthy()` false and the arming interlock biting**, and says so on the GCS. Silently turning the feature off would leave an operator believing a hold was protecting the payload | |

**A `GRUN` session reports the mount UNHEALTHY throughout**, RUN included.
`AP_Mount_PNUGimbal::healthy()` feeds the pre-arm check, so that is what actually stops a vehicle
arming on a mount holding one angle and refusing every target. The armed checks in HOLD and RUN
are the backstop for an operator who has set `ARMING_SKIPCHK`.

**Zero-setting is locked out for the whole boot** when `GRUN` is set, on exactly the argument
D2 used for C1: a C2-A session ends in FAULT having printed uncalibrated angles, and FAULT is
otherwise a state where `request_zero()` is accepted. MAINTENANCE is untouched.

#### A4. The hold target is written directly, and is NOT clamped

`set_target()` applies `mount_to_motor()` = `offset + dir * clamp(mount, -mech, +mech)`, and with
no homing `offset` is 0, so the clamp is centred on the encoder zero. **Two of the three angles
measured on the 2026-12-07 bench lie outside it** - roll -31.1 against a 30 deg clamp, yaw +35.4
against 20. Pushing the hold target through that clamp would turn the hold into a correction
sweep of up to 15 degrees on its first frame, which is what requirement 8 forbids.

So `hold_seed_targets()` writes `_axis[].target`, `_axis[].commanded` and `target_valid`
directly from `feedback.position_rad`. **An encoder reading outside the configured bounds is
reported and held, never corrected.**

**This is a deliberate divergence from the C2 architecture review above**, which proposed
*refusing* RUN when the measured angle is outside `+-mech`. Refusing would stop the bench test
for exactly the configuration the bench has. Holding and warning is safe because C2-A commands
no movement at all; **the refusal, or a measured origin, is a C2-B prerequisite and is not
closed by this stage.**

#### A5. What is measured, and what the numbers do not mean

**Corrected 2026-12-07 after the pre-hardware review.** The first implementation reported a
"worst gap" that was not a gap; what it measured and what replaced it are both recorded below,
because the mistake is instructive and because logs recorded between the two carry the old
column names.

Three windows per session, each re-baselined at its start so they are separate measurements
rather than one running total: the **hold** window (`Ph = 0`, 1000 ms), then a **RUN** window
(`Ph = 1`) every 5000 ms for as long as RUN lasts. INIT and ALIGN are not here - `GCMI` already
covers those, at the 100 ms probe period rather than the command period.

| Quantity | How | What it is not |
|---|---|---|
| TX | `note_position_sent()`, counted where the frame reached the **interface** | not a wire confirmation |
| RX | `feedback.frame_cnt` delta over the window | |
| `Gap` | **the interval between two accepted feedback frames**, measured in `note_feedback_received()` at the moment the protocol backend stores the frame, in **microseconds** | not wire latency - it includes the FC's own RX scheduling |
| `Age` | worst `now - last_update_ms` sampled **once per driver tick**, milliseconds | **NOT a gap.** Kept because it is the quantity `check_feedback_timeout()` and `GIMBAL-009` act on |
| `Late` | commands after which no new frame had arrived by the time the **next** command went out | **an upper bound on losses, not a loss count** - a drive one tick behind counts here |
| `Uns` | TX - RX at the window's close | this is the loss count |
| `TxF` | `probe_tx_failed_delta()` against a baseline taken when the window opens | |

**Why the first version could not work, and the measurement that proves it.** `rate_sample()`
samples the feedback **age** once per driver tick, and the driver tick runs immediately after
the RX drain that has just stamped the frame - `rx_spin()` then `tx_spin()` then `update()`,
all inside `AP_PNU_CAN::loop()`. On a stream that answers every tick the sampled age is
therefore near zero **whatever the inter-arrival interval was**, and on a genuinely missed
answer it reads roughly one tick *less* than the true gap. It under-reports; the original
comment claimed the opposite. At C1's 100 ms probe period the error is small and the proxy is
usable, which is why C1's "worst gap 95-122 ms" figures stand. At a 10 ms command period the
proxy collapses entirely.

The same SITL run, same axis, same window, after the correction:

| | Hold window | RUN window |
|---|---|---|
| `Gap`, measured at arrival | **24.2 ms** | 38.3 - 88.3 ms |
| `Age`, sampled at the tick | **1 ms** | 10 - 30 ms |

A factor of twenty-four in the window that matters most. The 1 ms figure recorded in the first
C2-A SITL run was not a lucky bus - it was the metric reading its own sampling instant.

Reported as three statustexts per axis plus a summary when the hold window closes, one compact
line per RUN window, and one **`GHLD`** row per axis per window:
`TimeUS,I,Ph,TX,RX,El,Gap,Age,Late,Uns,Mov,MxD,TxF`.

**`Mov` IS SAMPLED ONCE, AT THE INSTANT THE WINDOW CLOSES** - `degrees(fb.position_rad -
_hold_rad[axis])`, signed. It is a **net displacement from the seed**, not a maximum over the
window, so **an excursion that returns before the window closes does not appear in it**.

**`MxD` is that maximum**, added 2026-12-14 - `A10` has the detail. Same reference, same sign
convention, same units, but accumulated in `note_feedback_received()` at every accepted feedback
frame instead of read once at the end, and reset with each window. **`MxD` is the movement
result**; `Mov` stays beside it, and a row where the two disagree is a transient.

The 50 Hz series in `GIMB.Pos` remains the independent check (measured 48.4 Hz over the 35 s run,
1225 samples per axis after HOLD entry): `max |GIMB.Pos - GIMB.Pos at HOLD entry|` is what `MxD`
should equal, and A8 step 9b confirms it that way on the first hardware session.

**None of this is an `ATT_FRESH` result, and none of it is a wire measurement. The firmware
says so on the GCS:** `C2 rates are FC-side, not wire or ATT_FRESH`. ICD 14.7's 40 ms budget is
end to end and needs the listen-only analyser of `C2-E`.

#### A6. Source changes, file by file

| File | What changed |
|---|---|
| `AP_PNU_CAN.{h,cpp}` | `GRUN`, index **35**, `AP_Int8`, default 0, `@RebootRequired`, plus `get_gimbal_run_probe()`. No existing index moved |
| `AP_PNUGimbal_Backend.h` | `State::HOLD = 8` appended; `CommOutcome`; `AP_PNUGIMBAL_SEED_MAX_AGE_MS` 20, `AP_PNUGIMBAL_ALIGN_FRESH_MS` 1000, `AP_PNUGIMBAL_HOLD_MS` 1000; `allow_motion()` and `allow_transmit()` gain HOLD; `probe_due()` widened to INIT and ALIGN **only while `GRUN` is set**; the rate members |
| | `_state`, `_run_probe_enabled` and `_probe_due[]` moved private -> protected, and `allow_transmit()`, `align_fresh()` and `hold_seed_targets()` with them. **Only so a derived test fixture can reach them**: every production caller reports to a GCS and `GCS::_singleton` is nullptr off-vehicle |
| `AP_PNUGimbal_Backend.cpp` | `init()`: read `GRUN`, refuse `SLEW = 0`, `HOME = 1` and `GCMI = 1`, latch the zero lockout |
| | `enter_init()`: under `GRUN`, `comm_reset(now, "C2")` and `comm_begin_axis(0)` instead of the all-axis CLEAR and broadcast ENABLE |
| | `run_commission()` split: `run_comm_sequence()` holds the shared machinery and returns `CommOutcome`; `run_commission()` is now a four-line wrapper that calls `comm_finish()`. **No behaviour changed for C1** - see SITL case 1 |
| | `comm_reset()`, `comm_stop()`, `snapshot_can_base()` extracted; `init_advance()` extracted from the INIT arm so both paths take the same homing decision |
| | INIT, ALIGN, HOLD and RUN arms; `enter_hold()`, `hold_seed_targets()`, `run_hold()`, `align_fresh()`, `report_hold_refusal()` |
| | the measurement: `rate_open()`, `note_feedback_received()`, `rate_sample()`, `rate_report()`, `log_rate()`. **Corrected after the pre-hardware review** - `hold_report()`/`log_hold()` were renamed when the window stopped being hold-only, and `_rate_max_gap_ms` became `_rate_max_gap_us` measured at arrival rather than at the tick. See A5 |
| `AP_PNUGimbal_CubeMars.cpp` | one call to `note_feedback_received(axis)` in `handle_frame()`, immediately after the frame is stored. **The only place the arrival time exists** |
| | `set_target()` returns early under `GRUN`; `healthy()` returns false under `GRUN`; `note_position_sent()` counts TX and misses; `zero_allowed()` reason reworded for both C1 and C2 |
| `tests/test_pnugimbal_backend.cpp` | nine new tests in `PNUGimbalC2A`; `HOLD` added to the zero-lockout refusal list |

**The statustexts the shared sequence emits now carry a `C1` or `C2` tag from `_comm_tag`.**
Wording only - C1's messages are otherwise unchanged, which SITL case 1 confirms.

#### A7. Verification - 47 unit tests, 18 SITL cases, CubeOrangePlus build

**Unit test** - `./waf --targets tests/test_pnugimbal_backend`, **47 of 47 pass** (38 before):

| Test | Covers |
|---|---|
| `HoldIsAppendedAndNamed` | `State::HOLD == 8`, after `COMMISSION == 7` |
| `TheHoldTargetIsTheMeasuredAngleAndIsNotClamped` | case 8: roll -31.1, pitch +17.2, yaw +35.4 against 30/30/20 clamps are held exactly, and the clamp they bypass is shown to be real |
| `OnlyAFreshEnabledSampleMayBeSeeded` | case 3: 20 ms boundary, one stale axis, a non-enabled axis, an invalid axis |
| `TheSeedBoundHangsTogetherWithTheOtherTimings` | 20 < 500 ms validity, 20 < 100 ms probe period, ALIGN budget > 2 periods, hold window > validity timeout |
| `MotionIsAllowedInHoldAndInNoNewStateBesides` | `allow_motion()` and `allow_transmit()` across all nine states |
| `ProbingStaysInsideTheTwoPathsThatOwnIt` | case 1: the probe is COMMISSION-only without `GRUN`, INIT and ALIGN with it, and **never** in HOLD, RUN, HOMING, MAINTENANCE, FAULT or STANDBY |
| `ABenchSessionNeverReportsHealthy` | `healthy()` false under `GRUN` in RUN and in HOLD |
| `TheGapIsMeasuredBetweenArrivalsAndNotAtTheTick` | the corrected metric: one arrival is not a gap, two separated arrivals are, it is per axis, and a later shorter interval does not lower the worst |
| `AWindowBoundaryCannotManufactureAGap` | `rate_open()` forgets the previous arrival, so a RUN window never inherits the interval across its own boundary |

**SITL** - `Tools/pnu/sitl_can/run_all3.sh --gimbal-mode posvel --fb-mode posvel-only`, one
`AP_PNU_CAN` with the fake PMU, fake gimbal and fake SAR on one `vcan0`. `GRUN = 1`,
`SLEW = 5 deg/s`, `PVEL = 5 deg/s`, `GDLY` 10000 or 25000 ms.

| # | Case | Result |
|---|---|---|
| 1 | C1 isolated from RUN (`GCMI = 1`, `GRUN = 0`) | `C1 ... VERIFIED`, `C1 COMPLETE`, `COMMISSION -> FAULT`, zero lockout, expected-silence messages. **No RUN.** C1 unchanged by the refactor |
| 2 | three-axis INIT verification | all three VERIFIED in **621-637 ms**, 5 answers each, worst gap 95-122 ms |
| 2b | one motor on the bench (`--motor-ids 3,14,15`) | roll VERIFIED, `C2 pitch FAILED - no feedback (st 0x0, 10 probes)`, `INIT -> FAULT` at 1045 ms. **Never ALIGN** |
| 3 | ALIGN with fresh feedback | `ALIGN -> HOLD (seeded from fresh measurement)` **15-35 ms** after entering ALIGN |
| 4 | RUN entered without a position step | `GIMB.Cmd` bit-identical across `St 8 -> St 3`: -0.010928302071988583 deg on both sides |
| 5 | 1000 ms hold | `El` = 1002-1066 ms in `GHLD` |
| 6 | mount targets during the hold | `C2 bench mode, roll target refused`, counting from boot; `Mov = 0.00 deg` on every axis |
| 7 | `SLEW = 0` | `PNU_CAN: CAN_D1 PNU_GRUN needs PNU_SLEW > 0`; the backend does not start |
| 8 | encoder outside the clamp | roll parked at 25.0 deg with `MRLL = 20`: hold commands **r25.0**, warns `C2 roll at 25.0 deg is outside its 20.0 deg limit`, `moved 0.00 deg`. Ten seconds of probing beforehand did not drag it toward 0 either |
| 9 | feedback lost during the hold | `silent` at +300 ms: `HOLD -> FAULT (feedback lost during hold)` at +818 ms. **No `GHLD` row, no RUN** |
| 10 | abnormal status during the hold | `fault roll A` at +300 ms: `roll overcurrent (0xA)`, `HOLD -> FAULT (fault during hold)` at **+335 ms** |
| 11a | armed during the hold | force-arm: `C2 is bench only - armed, aborting`, `HOLD -> FAULT (armed during C2 hold)` **34 ms** later |
| 11b | armed in RUN | force-arm: `RUN -> FAULT (armed during C2 bench test)` **12 ms** later |
| 12 | no automatic Zero Setting | the fake logs **only** `clear errors` and `enable`, two per axis. No `UNIVERSAL_ZERO` on the wire in any run |
| 13 | no accidental Stage 5 homing | `GRUN = 1` with `HOME = 1` in MIT mode: `PNU_GRUN needs PNU_HOME = 0`; the backend does not start |
| 14 | `GRUN = 1` with `GCMI = 1` | `PNU_GRUN and PNU_GCMI are exclusive`; the backend does not start. Neither mode is silently ignored |
| 15 | regression: `GRUN = 0`, autonomous feedback (`--fb-mode periodic`) | `INIT -> ALIGN` at **t = 0.012 s** and RUN immediately after, exactly as before. `GIMB.St` is 3 for the whole log |
| 16 | regression: `GRUN = 0`, command-response drive (`--fb-mode posvel-only`) | `INIT -> FAULT (init timeout, no feedback)` at **t = 5.000 s** - the documented `GIMBAL-001` symptom, unchanged |

**Measured rates, 2026-12-07 after the measurement correction.** 35 s run, `GRUN = 1`, all three
axes identical in every window. The hold window and four consecutive RUN windows:

| Window | `Ph` | TX | RX | Elapsed | TX rate | `Gap` | `Age` | `Late` | `Uns` | `Mov` |
|---|---|---|---|---|---|---|---|---|---|---|
| hold | 0 | 99 | 99 | 1001 ms | 98 Hz | **24.2 ms** | **1 ms** | 2 | 0 | 0.00 deg |
| RUN 1 | 1 | 482 | 482 | 5008 ms | 96 Hz | 55.8 ms | 10 ms | 12 | 0 | 0.00 deg |
| RUN 2 | 1 | 489 | 489 | 5003 ms | 97 Hz | 44.1 ms | 30 ms | 12-13 | 0 | 0.00 deg |
| RUN 3 | 1 | 478 | 478 | 5005 ms | 95 Hz | 88.3 ms | 18 ms | 11 | 0 | 0.00 deg |
| RUN 4 | 1 | 487 | 487 | 5003 ms | 97 Hz | 38.3 ms | 16 ms | 11 | 0 | 0.00 deg |

**`Gap` against `Age` in the same row is the whole point of the correction** - 24.2 ms against
1 ms in the hold window. The first C2-A run reported that 1 ms as its worst gap.

**`Uns` is 0 in every window while `Late` is 2 to 13.** Nothing was lost; what `Late` counts is a
command whose answer landed in the next scheduling interval, which is what `--fb-mode
posvel-only` produces whenever the fake and the driver thread slip against each other. This is
the pair the review asked for: `Late` alone would have read as thirteen lost frames.

**RX tracks TX one for one in every window**, which is what `--fb-mode posvel-only` is built to
do and says nothing about a real drive. `CAN tx ok 385, failed 0` over the hold window. The
95-98 Hz rates and the 38-88 ms gaps are the **FC's own driver thread under a loaded development
machine** - a desktop running a build at the same time - not a drive limitation and not a bus
measurement. `PMU-004` is the precedent for that mattering.

**Build** - `./waf configure --board CubeOrangePlus && ./waf copter`:

| | Flash used | Flash free |
|---|---|---|
| Before C2-A, the C1 hardening commit | 1 748 924 | 217 152 |
| C2-A as committed | 1 752 052 | 214 024 |
| **After the measurement correction** | **1 752 628** | **213 448** |
| Delta, whole stage | **+3 704** | -3 704 |

Text 1 747 400, data 4 652, BSS 142 164. **3 128 bytes of flash for a feature that is off by
default.** SITL built and all 45 unit tests pass on the same tree.

#### A8. The hardware bench checklist for C2-A

**What this test can establish and what it cannot.** Everything in the "verified in software"
column below has been exercised in SITL against a fake drive and in unit tests; the test is
confirming it survives contact with real drives. Everything in the "unverified" column is a
property of the motors and the mechanics that **no amount of SITL can reach**, and the first
run does not close any of it.

| Verified in software, confirm it holds on hardware | Unverified, and this run does not settle it |
|---|---|
| The INIT sequence and three-axis verification | **Holding torque magnitude under gravity** - unmeasured, `GIMBAL-006` |
| The seed is a measurement under 20 ms old | **What the drive does on loss of the command stream** - whether it holds indefinitely or times out is not established |
| The hold target equals the measured angle, unclamped | **The relation between the encoder zero and the mechanical centre** - `GIMBAL-007` |
| Mount targets refused for the whole session | **Command-to-answer latency on the wire** - `Gap` is an FC-side figure, `C2-E` |
| No position step across `HOLD -> RUN` | **Whether the vendor Overcurrent setting bounds continuous current or torque at all** |
| Every abort path reaches FAULT and DISABLE | **The mechanical end-stop behaviour of an unbalanced axis** |

**Preconditions.**

- The hardened C1 passing on the same hardware in the same session.
- **No payload and no coupled mechanical load.**
- **Every axis mechanically supported.** `DISABLE` goes out on every fault path and removes
  holding torque outright, so an unbalanced axis falls to its rest position the moment the
  hold faults. That is the normal ending of every abort, not a malfunction.
- An emergency power disconnect within reach and **tested before the FC is powered**.
- Aircraft disarmed, propellers removed.
- **`PNU_MODE = 1`, Pos-Vel.** C2-A is written for it and every figure in A7 comes from it.
  Nothing refuses MIT, and MIT is not dangerous here - the hold frame would carry `kp = 0` and
  `kd = 0`, which commands no stiffness and no damping, so it would command *less* than the
  Pos-Vel hold rather than more - but it would not be a hold, and the stage's premise would not
  apply. Confirm the mode before step 4.
- `GIMBAL-006` **remains OPEN.** Set the vendor utility's Overcurrent value conservatively if
  there is one, but **it has not been established what that setting actually bounds** - peak
  against continuous, current against torque, or how it behaves in a sustained hold. Do not
  treat it as a verified continuous current or torque limiter, and do not let it substitute
  for the mechanical support above.

**A8.1 Per-drive configuration verification. MANDATORY, and it is a gate on `GRUN = 1`.**

C2-A is the first stage whose *control action* depends on the drive-side encoding ranges being right -
see A8.2 - so the configuration of **all three** drives is a prerequisite rather than a formality.
`GIMBAL-001`'s single-motor checklist established these values for **one** drive; this stage needs
three, and nothing carries over.

Fill this in from the vendor PC utility, **one column per physical drive, before any motor is
energised**. Photograph each screen: the utility shows no status feedback, so the screen is the only
record of what the drive believes.

| Item | FC parameter it must equal | Roll drive | Pitch drive | Yaw drive |
|---|---|---|---|---|
| Motor CAN ID | `CAN_D1_PNU_ROLID` / `PITID` / `YAWID` | | | |
| CAN bitrate | `CAN_P1_BITRATE` (one bus, all three must agree) | | | |
| Master ID | `CAN_D1_PNU_MSTID` (one bus, all three must agree) | | | |
| Control mode | `CAN_D1_PNU_MODE` = 1, Pos-Vel | | | |
| Position range `PMAX` | `CAN_D1_PNU_PMAX` | | | |
| Velocity range `VMAX` | `CAN_D1_PNU_VMAX` | | | |
| Torque range `TMAX` | `CAN_D1_PNU_TMAX` | | | |
| `KPMAX` / `KDMAX` | `CAN_D1_PNU_KPMAX` / `KDMAX` - MIT only, align anyway | | | |
| Overcurrent setting | none - `GIMBAL-006`, what it bounds is unverified | | | |
| Firmware / utility version | none - record if the utility shows one | | | |

**Three things that are NOT evidence of the above**, and must not be copied into it:

| Not evidence | Value | Why it is not evidence |
|---|---|---|
| FC parameter defaults | `ROLID 3`, `PITID 2`, `YAWID 1`, `PMAX 12.5`, `VMAX 200`, `TMAX 10` | `PMAX`/`VMAX`/`TMAX` are the **manual's listed preset ranges** (`PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 4, sec 5), not a reading of any drive. The manual itself says the limits **can be changed in the PC utility** and that host limits **must** match the device. The id defaults are arbitrary |
| The single-motor C1 mapping | `ROLID 1`, `PITID 2`, `YAWID 3` | Only `ROLID = 1` carried evidence - one drive was observed reporting `0x01` and was labelled axis 0 so that no utility write was needed. The other two are recorded in that same table as **"unanswered, must be distinct"**: placeholders chosen only to satisfy the distinctness check in `protocol_init()` |
| The single-motor C1 scaling | `PMAX 1.2`, `VMAX 3`, `TMAX 10` | Read from **one** drive's utility screen on 2026-12-07. The other two drives have never been read, and nothing requires three drives to be configured alike |

**A permutation of the three ids is silent.** A duplicate or an out-of-range id is refused by
`protocol_init()` and the backend does not start; three distinct ids attached to the wrong physical
axes start normally and pass C1. A8.3 is what catches that.

**UNRESOLVED, and it blocks step 4 until the utility screens settle it:**

| # | Item |
|---|---|
| U1 | **`PMAX` on all three drives.** A mismatch against `CAN_D1_PNU_PMAX` is a motion hazard on this stage - A8.2 |
| U2 | **The axis-to-motor id mapping for a three-axis installation.** A8.3 |
| U3 | **The CAN bitrate, and whether the three drives agree.** The project record says earlier GL60 II bench configurations used **500 kbps**; the manual reading says the bus bitrate is **fixed at 1 000 000 bit/s** (`PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 1, pp.6-7/17/21-23/41) and documents no way to change it. **These disagree.** Settle it from the utility screens, not from either document. If the drives are at 500 kbps, record that they must be rewritten to 1 Mbps as a separate deliberate step before they join the PMU and SAR - **not as part of this test** |
| U4 | **`VMAX` and `TMAX` on all three drives.** Not a motion hazard; they scale `GIMB.Vel` and `GIMB.Trq`, and `TMAX` is what makes this session's torque trace usable as `GIMBAL-006` evidence or useless |
| U5 | **The Pos-Vel speed-limit unit.** A8.4 |

**U1-U4 were answered by the utility session of 2026-12-14, and U5 was not. See A14** for the
status of each, and A13 for the filled-in table. **A8.1 is no longer a blocker; A14's N1-N6 are.**

**A8.2 Why `PMAX` is a motion hazard on this stage and not only a scaling error.**

The two directions of the Pos-Vel protocol are **asymmetric**, and C2-A is the first stage that
depends on both at once:

| | Scaled by `PMAX`? | Clamped? | Source |
|---|---|---|---|
| Position **feedback**, every mode | **YES** - `decode_unsigned(P, -PMAX, +PMAX, 16)` | n/a | `AP_PNUGimbal_CubeMars.cpp:106`; the comment at `:186-188` states it: *"THESE THREE SCALE THE FEEDBACK, so they are required whatever the mode is"* |
| Pos-Vel position **command** | **NO** - raw IEEE-754 float32, little endian | **NO** | `AP_PNUGimbal_CubeMars.cpp:79-84`, sent at `:413`. `encode_pos_vel()` does not even receive the `Limits` struct |
| MIT position command | YES | YES - `constrain_float` | `AP_PNUGimbal_CubeMars.cpp:49`, `:33` |

C2-A then joins the two ends: `hold_seed_targets()` takes the **decoded** feedback as the hold target
(`AP_PNUGimbal_Backend.cpp:1344-1360`) and that number is transmitted **raw**.

**Every clamp that would otherwise bound it is bypassed on this path, by design:**

- `mount_to_motor()`'s clamp against `MRLL`/`MPIT`/`MYAW` lives inside `set_target()`
  (`AP_PNUGimbal_Backend.cpp:1869`), and C2-A refuses `set_target()` at its first statement
  (`:1835-1839`) - A4 is why, and that refusal is correct and must not change.
- `encode_unsigned()`'s clamp belongs to the MIT codec and is not on this path.
- The seed freshness bound limits the sample's **age**, not its magnitude.
- The out-of-clamp line in `enter_hold()` (`:1383-1389`) is a **warning**, not a refusal.

So if the FC's `PMAX` and the drive's differ by a factor **k**, the FC reads **k x** the true angle and
commands the drive to go there. The commanded displacement is **(k - 1) x** the true angle, rate-limited
by `PNU_PVEL` but **not** bounded in magnitude by anything on this path.

> **Illustrative only, not a description of the installed hardware.** If the FC were left at the
> manual's listed range `PMAX = 12.5 rad` while a drive was configured to the `1.2 rad` read from the
> one drive examined on 2026-12-07, then k = 10.4: a shaft resting at 5 deg would be read as 52 deg and
> commanded there - about 47 deg of travel, roughly 9 s at `PVEL = 5 deg/s`. **The real numbers are
> whatever A8.1 records.** The point is the mechanism, not the figure.

**In MIT the same mismatch cancels exactly**, which is why it has never been seen: the command is
encoded through the same range that decoded the feedback, so a hold-at-measured-angle command arrives
at the drive as the angle it is already at, however wrong `PMAX` is. Pos-Vel is what exposes it.

**The one thing that fires is the out-of-clamp warning** - and it is the same line A8 step 5 tells the
operator to expect and step 2 tells them not to tidy away. A8.3 is what tells the two apart.

**Nothing above is a request to change the production clamp or the motor-control logic.** The bypass at
`:1835` is deliberate, is what keeps a bench session from ever commanding a mount angle, and stays.

**A8.3 The feedback scaling and axis-mapping gate. MANDATORY before `GRUN = 1`.**

This promotes the hand-rotation check that already closes the single-motor checklist from a post-hoc
test-invalidation note to a **prerequisite**, and extends it from one axis to three. It is the only
check that distinguishes a wrong `PMAX` from the genuinely uncalibrated origin that `GIMBAL-007` owns,
and the only one that confirms which physical axis is logged as which.

**Conditions.** It needs feedback flowing **and** no holding torque at the same time. Mechanical support
and the emergency disconnect requirements of the preconditions above apply unchanged.

| Drive feedback behaviour | How to run the gate |
|---|---|
| **Autonomous** - the drive reports with no host command, which is the C1 trigger question | Run it after step 1, once C1 has printed `C1 COMPLETE ... motors now disabled`. The motors are disabled, so the shaft is free, and feedback continues. **This is the clean case** |
| **Per-command only** | **There is no window in which both conditions hold.** Feedback stops when commands stop, and the only command that produces feedback is a Pos-Vel probe at speed limit 0, which holds position against disturbance - the preconditions already warn against running that on a loaded axis, and back-driving an energised drive by hand is not authorised by this procedure. **Mark the gate NOT RUN, record it as an open blocker, and obtain an explicit engineering decision before step 4.** Do not improvise a back-driving method |

**Per axis, one at a time:**

1. Note the reported angle. The C1 line `C1 <axis> detected st 0x1 pos X.Xdeg, verifying` carries it, and
   `GIMB.Pos` carries it continuously for the axis index `GIMB.I`.
2. Rotate **that one axis** by hand through a **known** angular displacement. Measure the physical
   displacement; do not estimate it.
3. Read the new reported angle for the **same** axis.
4. Record four things: which `GIMB.I` moved, the physical displacement, the reported displacement, and
   the sign of each.

**What each result means:**

| Observation | Conclusion |
|---|---|
| A different `GIMB.I` moved than the one expected | **Axis mapping is wrong.** Correct `ROLID`/`PITID`/`YAWID` (A8.1), reboot, repeat |
| No axis moved | No feedback, or the drive is per-command only. Not a mapping result |
| Reported displacement approximately equals physical displacement | **Scaling is consistent.** An absolute offset between reported and physical angle is the uncalibrated origin and is expected - `GIMBAL-007`, and A8 step 2 |
| Reported displacement is a consistent multiple of physical displacement | **Scale error.** `PMAX` mismatch - A8.2. **Do not proceed to step 4** |
| The same multiple appears on all three axes | Consistent with one wrong `CAN_D1_PNU_PMAX` rather than three wrong drives |
| Reported displacement has the opposite sign to the physical rotation | Feedback direction is inverted for that axis. It does **not** affect C2-A - `DRLL`/`DPIT`/`DYAW` are read only by `mount_to_motor()`, which this stage never reaches - but **record it**, because C2-B does read them |

**Offset and scale are separable only with two points.** A single absolute reading cannot tell them
apart: that is precisely why a *displacement* is compared rather than a position, and why the
out-of-clamp warning alone is not sufficient evidence.

> **No acceptance tolerance is established, and none is invented here.** Agreement between the physical
> and reported displacement **requires an explicit engineering decision** before this gate can be
> given a pass/fail threshold. Inputs to that decision: encoder quantisation is one part in 65 535 of
> `2 x PMAX`, which is 0.022 deg at `PMAX = 12.5 rad` and 0.002 deg at `1.2 rad`, so the dominant term
> is the physical measurement, not the encoder. Until the decision is recorded, report the two numbers
> and their ratio and let a reviewer judge; **do not mark the gate PASS on an unstated threshold**.

**Do not assume the three drives share a configuration.** Run the gate on all three.

**A8.4 Pos-Vel command units - resolved for position, provisional for the speed limit.**

The driver transmits `position_rad` and `radians(PNU_PVEL)` (`AP_PNUGimbal_CubeMars.cpp:413`,
`:220`). The vendor reading in the repository confirms the first and qualifies the second.

| Field | Documented unit | Standing | Citation |
|---|---|---|---|
| `D0..D3` target position | **rad** | **Specified.** Matches the driver | `PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 5, from `gl-ii-gimbal-motor-drive-user-manual.pdf` V1.0.0, 2024-07-18, pp.44-45: *"D0..D3: target position, 32-bit float, rad."* |
| `D4..D7` maximum absolute travel speed | **rad/s** | **PROVISIONAL - U5.** Same section reads *"D4..D7: maximum absolute travel speed, 32-bit float, rad/s; not a signed velocity tracking target"*, but sec 9 item 1 records a manual-wide velocity-unit conflict: the MIT and feedback sections say revolutions/s while the mode descriptions and CAN examples say rad/s, and it directs that rad/s be used **"only as an explicit provisional assumption"** and confirmed by a low-speed measured rotation | ibid. sec 5 and sec 9 item 1 |

**If the speed-limit unit is wrong by 2 pi, `PVEL = 5 deg/s` is transmitted as 0.0873 and would be
interpreted as roughly 1/57 of the intended rate.** That is not a hazard on this stage - it is slower,
not faster, and C2-A commands no displacement when everything else is right - but it would make the
hold sluggish to respond to any real disturbance and would mislead `C2-B` tuning.

**A CAN analyser trace does not resolve U5.** A listen-only trace verifies the **numerical value this
FC transmitted**; it says nothing about **how the receiving drive interprets it**. Resolving U5 means
either an unambiguous statement in vendor documentation, or a low-speed measured rotation against a
clock - and the latter commands physical motion and therefore belongs to `C2-B`, not here.

**A8.5 The consolidated parameter set.**

A8 previously named only the parameters it changed and left the rest to "as C1 left them". This is the
whole set, so that a bench session does not need a second document. Classification:

| Class | Meaning |
|---|---|
| **FIXED** | Fixed by the C2-A procedure or by a source-level refusal. Not hardware dependent |
| **VERIFY** | Hardware dependent. Must be read from the drive and matched - A8.1 |
| **PRESERVE** | Existing configuration. Do not change as part of this test |
| **UNRESOLVED** | Blocks step 4 until settled - A8.1's U1 to U5 |

| Parameter | Class | Phase 1 (`GCMI`) | Phase 2 (`GRUN`) | Reboot | Note |
|---|---|---|---|---|---|
| `CAN_P1_DRIVER` | FIXED | 1 | 1 | yes | |
| `CAN_P1_BITRATE` | **UNRESOLVED** | drive value | drive value | **yes, but it is not marked `@RebootRequired`** | U3. `AP_CANManager::init()` reads it once at boot, so a change does not take effect live and the GCS will not prompt for a reboot |
| `CAN_P1_FDBITRATE` | PRESERVE | default | default | - | PNU uses classical CAN frames only |
| `CAN_D1_PROTOCOL` | FIXED | **15** | **15** | yes | 16 is a deprecated alias and warns once per boot |
| `CAN_D1_PNU_OPTS` | FIXED | **2** | **2** | yes | Without bit 1 the gimbal backend is never constructed |
| `CAN_D1_PNU_TYPE` | FIXED | 1 | 1 | yes | CubeMars; the only value |
| `CAN_D1_PNU_MODE` | **VERIFY** | **1** | **1** | yes | Must match the drives' configured mode. A drive in MIT yields a clean 5 s init timeout with zero feedback - indistinguishable from a bitrate mismatch |
| `CAN_D1_PNU_MSTID` | **VERIFY** | utility value | utility value | yes | `0` is fully supported |
| `CAN_D1_PNU_ROLID` / `PITID` / `YAWID` | **UNRESOLVED** | per physical mounting | per physical mounting | yes | U2. 1..15, distinct. A permutation is silent - A8.3 |
| `CAN_D1_PNU_PMAX` | **UNRESOLVED** | utility value | utility value | yes | **U1 - motion hazard, A8.2** |
| `CAN_D1_PNU_VMAX` | **UNRESOLVED** | utility value | utility value | yes | U4. Scales `GIMB.Vel` |
| `CAN_D1_PNU_TMAX` | **UNRESOLVED** | utility value | utility value | yes | U4. Scales `GIMB.Trq`, which is this session's only torque evidence |
| `CAN_D1_PNU_KPMAX` / `KDMAX` | PRESERVE | utility value | utility value | yes | MIT command fields only; absent from every feedback frame |
| `CAN_D1_PNU_MRLL` / `MPIT` / `MYAW` | PRESERVE | unchanged | unchanged | yes | **Step 2 forbids widening them.** Note they are the one per-axis asymmetric constant C2-A reads - defaults 30/30/20 - so a wrong mapping judges an angle against the wrong limit |
| `CAN_D1_PNU_SLEW` | FIXED | 5 | **5** | yes | Must be `> 0` or `GRUN` refuses to start. No effect on C2-A motion by construction |
| `CAN_D1_PNU_PVEL` | FIXED | 5 | **5** | yes | Goes on the wire as the speed-limit field. Bounds slew rate, **not effort** |
| `CAN_D1_PNU_HOME` | FIXED | **0** | **0** | yes | Two independent refusals; Pos-Vel homing is not written |
| `CAN_D1_PNU_MAINT` | FIXED | 0 | 0 | no to enter, **yes to leave** | 1 takes the FC off the bus entirely |
| `CAN_D1_PNU_GPRB` | FIXED | 0 | 0 | yes | `GRUN` runs its own probe sequence |
| `CAN_D1_PNU_GDLY` | FIXED | **12000** | **12000** | yes | The 5 s INIT timeout starts when this delay ends, not at boot |
| `CAN_D1_PNU_GCMI` | FIXED | **1** | **0** | yes | Exclusive with `GRUN` |
| `CAN_D1_PNU_GRUN` | FIXED | **0** | **1** | yes | **Step 10: must not be left set** |
| `CAN_D1_PNU_DRLL` / `DPIT` / `DYAW`, `CAN_D1_PNU_MARG` | PRESERVE | unchanged | unchanged | yes | Read only by `mount_to_motor()`, which C2-A never reaches. Record any inversion A8.3 finds for `C2-B` |
| `MNT1_TYPE` | FIXED | **0** | **0** | yes | 15 is the only path that feeds targets. C2-A refuses them but warns on each attempt |
| `ARMING_SKIPCHK` | FIXED | 0 | 0 | - | `healthy()` is false throughout; arming aborts the session |
| `LOG_DISARMED` | FIXED | **1** | **1** | - | The whole session is disarmed. Not 2, not 3 |

**Every `CAN_D1_PNU_*` parameter in this table is `@RebootRequired` except `MAINT`.** `CAN_P1_BITRATE`
is the exception that matters: it needs a reboot and does not say so.

| Step | What |
|---|---|
| 0 | **`CAN_D1_PNU_OPTS = 2`** and **`CAN_D1_PNU_HOME = 0`**, with `PNU_TYPE = 1` and `PNU_MSTID` as C1 left them. Both were implied by "C1 passing in the same session" and are now stated: without bit 1 of `OPTS` the gimbal backend is never constructed at all, and `HOME = 1` under `PNU_MODE = 1` makes `init()` fail with `homing needs MIT mode (PNU_MODE=0), reboot` - Pos-Vel homing is `GIMBAL-005a` stage 5 and is not written |
| 0b | **A8.1 and A8.5 are prerequisites, not paperwork.** The per-drive configuration table must be filled in from all three utility screens, and U1 to U5 settled, **before any motor is energised**. `PMAX` is the one that can command movement on this stage - A8.2 |
| 1 | Boot with `GCMI = 1`, `GRUN = 0`, `GDLY = 12000`. Confirm all three axes VERIFIED, and **record the three reported angles** |
| 1b | **Run the A8.3 scaling and axis-mapping gate**, after C1 has printed `C1 COMPLETE ... motors now disabled` and before anything is configured for `GRUN`. It is what separates a wrong `PMAX` from the uncalibrated origin step 2 is about, and what confirms which physical axis is logged as which. If the drive answers only what it is asked, the gate cannot be run as written: mark it **NOT RUN** and get an explicit decision - see A8.3 |
| 2 | **Leave `MRLL`/`MPIT`/`MYAW` alone.** They are not a precondition for C2-A and widening them to swallow the measured angles would be worse than the warning: the encoder zero is **not** calibrated against the mechanical centre, so a clamp widened to fit an uncalibrated reading is a looser limit around an unknown origin. C2-A holds an out-of-clamp seed by design - see A4 - and the warning in step 5 is the correct outcome, not a configuration error to tidy away. `GIMBAL-007` closes this, not this test |
| 3 | `PVEL = 5 deg/s`, `SLEW = 5 deg/s`. See the note below on what each one does here |
| 4 | Reboot with `GCMI = 0`, `GRUN = 1`, `GDLY = 12000`. One person on the GCS, **one person watching the mount with a hand on the power disconnect** |
| 5 | Expect: three `C2 ... VERIFIED` lines, `INIT -> ALIGN`, `ALIGN -> HOLD`, the hold line with the three measured angles, **the out-of-clamp warning for any axis outside its limit**, three lines per axis, `HOLD -> RUN` |
| 6 | **Watch the shaft through the whole hold window.** Any visible motion is an abort |
| 7 | Let RUN continue **at least 30 s** so four or five RUN windows are recorded, then power down from a deliberate disconnect rather than a fault |
| 8 | Record `@SYS/can0_stats.txt`, the `GHLD` rows and the `GIMB` records |
| 9 | **The movement result is `GHLD.MxD`** - the largest excursion from the hold angle seen anywhere in the window, signed, in degrees, sampled at every accepted feedback frame. **`GHLD.Mov` is NOT the movement result**: it is read once when the window closes, so an axis that drifted out and came back reads 0.00. Both are logged, side by side, and a row where they disagree is a transient. The same pair is spoken on the GCS as the hold closes - `C2 roll final +0.00 deg, max +2.99 deg` - so the operator does not have to pull the log to see an excursion |
| 9b | **Independently confirm `MxD` from `GIMB` on this first run**, exactly as before: `max abs(GIMB.Pos - GIMB.Pos at HOLD entry)` per axis, at 50 Hz. `MxD` has never run on hardware either, so the first session checks the new column against the series it was derived from rather than trusting it. The two must agree to within one feedback sample. A5 has the detail |
| 10 | **`GRUN` must not be left set.** A C2-A session cannot fly: the mount reports unhealthy and arming faults it |

**What `PVEL` and `SLEW` actually do on this path.**

| | Effect on C2-A |
|---|---|
| `PNU_PVEL` | **Directly on the wire.** It is the speed-limit field of every hold frame, `encode_pos_vel(target.position_rad, _posvel_speed_rads, ...)`, and it is the only non-zero speed limit C2-A ever sends. It bounds the reference slew, **not the effort** - it is not a torque limit and must not be read as one |
| `PNU_SLEW` | **No effect, by construction.** `advance_commanded()` runs only in RUN, and there `target` already equals `commanded`, so the error is zero and the step is zero whatever the rate. It does not run in HOLD at all. `SLEW > 0` is required so the parameter set signed off on this bench is the one C2-B inherits |
| 5 deg/s for both | `PVEL` below `SLEW` makes the motor the binding limit and `protocol_init()` warns about it; equal values avoid that while keeping both small. Neither number is tuned - they are the smallest sensible pair, and C2-B is where they start mattering |

**Abort immediately on:** any shaft movement, any status but `0x1`, any non-zero CAN TX failure
count, or any axis that fails to verify. **Disconnect power rather than waiting for the
firmware to fault** if the mount moves - the firmware's own abort ends in `DISABLE`, which
drops an unbalanced axis.

**On `Gap`, read it, do not gate on it yet.** The 100 ms criterion written here before the
measurement was corrected was a threshold against a metric that under-reported, so it is
withdrawn rather than carried over. A CubeOrangePlus running the real scheduler is not the
loaded desktop that produced the 38-88 ms SITL figures, and nobody knows yet what the drives
and that FC do together - which is what this test is for. Record `Gap` and compare it with
`Age` in the same `GHLD` row; a `Gap` above `AP_PNUGIMBAL_FB_TIMEOUT_MS` would have faulted the
axis already, and anything between the two is a number for `C2-E` to explain with an analyser
on the bus. What still aborts on the spot is movement, a bad status, or a TX failure.

**A8.6 What a passing session closes, and what it does not.** The boundaries below are the point of
the table at the top of this section, restated as a list because A8 is now long enough that an
operator can reach the end without having read it. **A pass here closes exactly one `A9` row.**

| Question | Closed by this session? |
|---|---|
| Does C2-A's startup, verification, seeding and hold survive contact with three real drives? | **Yes, that is the stage.** It closes `A9` #7 - *"Nothing here has run on a motor"* |
| What are the feedback `Gap` and `Age` on a CubeOrangePlus with real drives? | **Measured, not judged.** There is no pass criterion and none is invented - `A9` #3b. Record the numbers; they are what will eventually produce one |
| Is SAR ICD 14.7's 40 ms `ATT_FRESH` budget met? | **No, and this session is not evidence either way.** `ATT_FRESH` is a bound on the **age of the source data**, end to end - not a control-command period, and not the FC-side inter-arrival interval `GHLD.Gap` measures. The firmware says so itself on the GCS as each hold closes: `C2 rates are FC-side, not wire or ATT_FRESH`. `A9` #4 stays OPEN and step 3f stays blocked |
| What is the holding torque under gravity, and what bounds it? | **No.** `GIMBAL-006` stays OPEN. `GIMB.Trq` is recorded as input to it, and is only meaningful if `TMAX` matched - A8.1 U4. The vendor Overcurrent setting is not a verified limiter |
| Where is the mechanical centre relative to the encoder zero? | **No.** `GIMBAL-007` stays OPEN. A8.3 separates an origin offset from a scale error; **it does not calibrate the origin**, and the out-of-clamp warning in step 5 remains the correct outcome rather than something to configure away |
| Is Pos-Vel homing, or `C2-B` controlled movement, ready? | **No.** Pos-Vel homing is `GIMBAL-005a` stage 5 and is not written; `CAN_Dn_PNU_HOME` stays 0. `C2-B` additionally needs the origin (`A9` #1), the torque bound (`A9` #2), the slew ramp (`A9` #5) and the re-stamp of `GIMBAL-008` (`A9` #6). A8.3's direction finding is recorded **for** `C2-B`, not consumed by it here |
| Command-to-answer latency on the wire? | **No.** `A9` #3 stays OPEN; it needs the listen-only analyser of `C2-E` |

**The prohibition on automatic zero setting is unchanged.** `GRUN` sets the boot-wide zero-set lockout
when it starts, a C2-A session ends in FAULT having printed uncalibrated angles, and no
`UNIVERSAL_ZERO` frame is sent on this path. **Do not zero-set during the session**, and do not read
A8.3 as a licence to - it measures a displacement and writes nothing to the drive.

#### A9. Remaining risks before C2-B

| # | Risk | Status |
|---|---|---|
| 1 | **The origin is still unmeasured.** The clamp is centred on the encoder zero, and two of three measured angles are outside it. C2-A holds and warns; C2-B must not | **OPEN** - `GIMBAL-007` owns it. A measured origin, or an explicit refusal, is a C2-B prerequisite |
| 2 | **No verified continuous torque limit** on these drives. `PVEL` bounds travel rate, not effort; `Pos-Vel(0,0)` already generates holding torque of unmeasured magnitude | **OPEN** - `GIMBAL-006`, unchanged by this stage |
| 3 | **Command-to-answer latency is still unmeasured.** `Gap` is now the real interval between accepted frames, but it is measured where the FC accepted them, so the FC's own RX scheduling is inside it - and the SITL RX stream is a fake answering 1:1. Neither resolves the drive's own latency | **OPEN** - needs the listen-only analyser of `C2-E` |
| 3b | **No pass criterion for `Gap` on hardware.** The 100 ms figure written into A8 before the correction was a threshold against a metric that under-reported, and it was withdrawn rather than rescaled. What a healthy GL60 II on a CubeOrangePlus produces is not yet known | **OPEN** - the first hardware run is what establishes it |
| 4 | **ICD 14.7's 40 ms `ATT_FRESH` budget is not verified**, and C2-A's numbers are explicitly not a claim about it | **OPEN** - blocks step 3f |
| 5 | **The speed-limit ramp is unwritten.** C2-A's hold frame carries the full `PNU_PVEL` from its first frame, which is safe only because its target is the angle already measured. The first frame that carries a **different** target is C2-B's, and that one needs the ramp | **DEFERRED to C2-B** |
| 6 | **A second entry to RUN re-stamps nothing.** `advance_commanded()` would use the 50 ms clamp, a 2.25 deg first step at 45 deg/s. Not reachable today - `request_clear_errors()` has no caller - and C2-B must not make it reachable without re-stamping the slew clock | **OPEN** - `GIMBAL-008` |
| 7 | **Nothing here has run on a motor.** Every figure above is SITL against a fake that answers one frame per command by construction | **OPEN** - A8 is the procedure that closes it |

**A9 was written before C2-A had ever run on hardware. It ran on 2026-12-14 and failed. A14 records
what that changes here** - in short: #3b now has its first hardware figures but still no pass
criterion, #2 is reinforced, #7 stays open, and six new blockers N1-N6 sit ahead of any repeat.

#### A10. `GHLD.MxD` - the largest excursion, not the last one, 2026-12-14

**The defect.** `Mov` is read once, in `log_rate()`, when the measurement window closes. An axis
that sagged 3 deg under gravity in the middle of the window and was pulled back by the hold reads
`Mov = 0.00`. A8 worked around it by exporting `GIMB.Pos` at 50 Hz and computing the maximum by
hand. That workaround is correct but it is post-processing, and the operator watching the bench
sees only the statustext and the `GHLD` row.

**The change.** One `float` per axis, `_rate_max_dev_rad[]`, updated in `note_feedback_received()`
at every accepted feedback frame, reset in `rate_open()` with every window. Signed, so a sag and a
push are told apart; `fabsf()` on **both sides** of the comparison, so the largest excursion wins
whichever way it points. The reference is the HOLD-entry angle `_hold_rad[axis]`, which
`rate_open()` deliberately does **not** re-base - otherwise each RUN window would report drift from
its own start and a slow walk away from the hold would never appear at all.

**Nothing else moved.** No motor command, no state transition, no CAN frame, no parameter.
`note_feedback_received()` gained a read of state it already held.

| | Before | After |
|---|---|---|
| `GHLD` fields | 12 | **13** - `MxD` inserted between `Mov` and `TxF` |
| `GHLD` format | `QBBIIIIHIIfI` | `QBBIIIIHIIffI` |
| Row length | 47 B | **51 B** (limit 256) |
| Backend unit tests | 47 | **55** |
| CubeOrangePlus flash | 1 752 816 | **1 752 916** (+100 B), 213 160 free |

The four descriptor strings are now named constants on the backend (`GHLD_LABELS`, `GHLD_UNITS`,
`GHLD_MULTS`, `GHLD_FMT`) so the test checks the strings the logger actually passes rather than a
copy of them. **Old logs still parse**: every `.BIN` carries its own `FMT` record -
`FMT {Type: 245, Length: 51, Name: GHLD, Format: QBBIIIIHIIffI, Columns: TimeUS,I,...,Mov,MxD,TxF}` -
so a pre-change log is read with its own 12-field definition by the same tool, unchanged.

**SITL, the case that only SITL can produce.** `run_all3.sh --gimbal-mode posvel --fb-mode
posvel-only` with a scenario that freezes the roll axis inside a RUN window, teleports it to
+3.0 deg, holds it there 0.8 s, and returns it **exactly** to 0.0 before the window closes:

| Window | `Ph` | `Mov` | `MxD` |
|---|---|---|---|
| hold | 0 | 0.00 | 0.00 |
| RUN 1, with the excursion | 1 | **0.00** | **+2.99** |

That row is the whole argument for the field: the same event, invisible in one column and 3 deg in
the one beside it.

**Negative controls**, each reverted immediately. Dropping `fabsf()` for a naive signed maximum
failed the two sign tests; removing the reset in `rate_open()` failed three window tests; sampling
the last value instead of the maximum failed three excursion tests. Every control failed a
different, sensible set, so the tests bite.

**Not tested, deliberately**: that nothing accumulates before the first window opens. The guard is
real - `note_feedback_received()` returns on `!_rate_active` - but `_rate_active` is **never
cleared** in production: `enter_hold()` opens the window and RUN only re-baselines it. "No window"
is reachable only before the first hold, and the tests share one backend for the binary. Pinning it
would mean adding a `rate_close()` that production never calls.

#### A10a. The hold summary says both numbers, 2026-12-14

`MxD` fixed the log. The line the operator actually hears at the bench still said only the net
displacement:

```
PNUGimbal: C2 roll moved 0.00 deg during the hold          <- the axis moved 3 deg
```

It now says both, from the same two expressions `GHLD` uses, so the spoken line and the logged row
cannot disagree:

```
PNUGimbal: C2 roll final +0.00 deg, max +2.99 deg
```

**Measured, not predicted** - a scripted +3.0 deg excursion returned exactly to its seed INSIDE the
1000 ms hold window:

| | roll | pitch | yaw |
|---|---|---|---|
| statustext | `final +0.00 deg, max +2.99 deg` | `final +0.00, max +0.00` | `final +0.00, max +0.00` |
| `GHLD` row | `Mov 0.0, MxD 2.9944093` | `Mov 0.0, MxD 0.0` | `Mov 0.0, MxD 0.0` |

The format string is a named constant, `C2_MOVED_FMT`, for the same reason the `GHLD` descriptors
are: a test can then measure the string the firmware actually sends. **49 characters** for an axis
that held, 50 for a one-digit excursion, **52** for the worst a mechanical limit allows
(`pitch`, two values at -25.00). `MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN` is 50; past that
`GCS_Common.cpp` splits the text across chunks sharing one id and a current GCS reassembles it -
the existing `C2 ... gap ...` line is already 53 characters and arrives whole. Signs are always
shown on both numbers, so a sag and a push are never confused.

#### A10b. The 18-case matrix re-run end to end, 2026-12-14

A7's matrix, every case, against the binary that carries `MxD` and the new summary line.
`GDLY = 6000` throughout, purely to keep the wall clock down.

| # | Case | Expected | Actual | |
|---|---|---|---|---|
| 1 | C1 isolated (`GCMI = 1`, `GRUN = 0`) | C1 VERIFIED, `C1 COMPLETE`, `COMMISSION -> FAULT`, no RUN | all three VERIFIED 501-508 ms; `C1 COMPLETE (all axes verified) - motors now disabled`; `COMMISSION -> FAULT (commissioning complete)`; **zero** `-> RUN`; three `feedback stopped ... expected` | **PASS** |
| 2 | three-axis INIT verification | all three VERIFIED, 5 answers each | 506 / 509 / 506 ms, `all axes verified in 636 ms`, worst gaps 100 / 117 / 99 ms | **PASS** |
| 2b | one motor (`--motor-ids 3,14,15`) | roll VERIFIED, pitch FAILED, `INIT -> FAULT`, never ALIGN | `C2 pitch FAILED - no feedback (st 0x0, 10 probes)`, `INIT -> FAULT (no feedback)` **1039 ms** after INIT, no ALIGN | **PASS** |
| 3 | ALIGN with fresh feedback | `ALIGN -> HOLD` 15-35 ms after ALIGN | `INIT -> ALIGN` 6.660 s, `ALIGN -> HOLD (seeded from fresh measurement)` 6.690 s = **30 ms** | **PASS** |
| 4 | RUN without a position step | `GIMB.Cmd` bit-identical across `St 8 -> St 3` | `-0.010928302071988583` on both sides of the boundary, byte-equal - **the same value A7 recorded** | **PASS** |
| 5 | 1000 ms hold | `GHLD El` 1002-1066 ms | `El = 1002` | **PASS** |
| 6 | mount targets during the hold | target refused, no movement | `C2 bench mode, roll target refused (1)`, `(1501)`, `(3001)`; `final +0.00 deg, max +0.00 deg` on all three axes | **PASS** |
| 7 | `SLEW = 0` | refused, backend does not start | `PNU_GRUN needs PNU_SLEW > 0`, `CAN_D1 no backends (PNU_OPTS=2)` | **PASS** |
| 8 | encoder outside the clamp | holds r25.0, warns, no movement | `C2 hold 1000 ms at r25.0 ...`, `C2 roll at 25.0 deg is outside its 20.0 deg limit`, `final +0.00 deg, max +0.00 deg` | **PASS** |
| 9 | feedback lost during the hold | `HOLD -> FAULT`, no `GHLD` row, no RUN | `HOLD -> FAULT (feedback lost during hold)` at hold **+906 ms**; **0** `GHLD` rows in the whole log | **PASS** |
| 10 | abnormal status during the hold | `roll overcurrent (0xA)`, `HOLD -> FAULT` | both, at hold **+368 ms** | **PASS** |
| 11a | armed during the hold | `C2 is bench only - armed, aborting`, `HOLD -> FAULT` | both, at hold **+706 ms**, **11 ms** after the command left the scenario | **PASS** |
| 11b | armed in RUN | `RUN -> FAULT (armed during C2 bench test)` | at 10.388 s, **6 ms** after the command | **PASS** |
| 12 | no automatic Zero Setting | only `clear errors` and `enable`, two per axis | 3 `clear errors` + 3 `enable` in the nominal run; **zero** zero-set frames in **all 14** runs | **PASS** |
| 13 | no accidental Stage 5 homing | `PNU_GRUN needs PNU_HOME = 0`, backend does not start | exactly that, plus `no backends (PNU_OPTS=2)` | **PASS** |
| 14 | `GRUN = 1` with `GCMI = 1` | `exclusive`, backend does not start | `PNU_GRUN and PNU_GCMI are exclusive`, `no backends` | **PASS** |
| 15 | regression, `GRUN = 0`, periodic feedback | `INIT -> ALIGN` then RUN immediately | `INIT -> ALIGN` **+5 ms** after INIT, `ALIGN -> RUN (command seeded from measured)` **+17 ms**; `GIMB.St` is 3 from 6.04 s to the end of the log | **PASS** |
| 16 | regression, `GRUN = 0`, posvel-only | `INIT -> FAULT (init timeout, no feedback)` at 5.000 s | at INIT **+5.000 s** exactly | **PASS** |

**18 PASS, 0 FAIL, 0 NOT RUN.**

One recorded difference, and it is the harness: A7's case 15 says "`GIMB.St` is 3 for the whole
log", which was true because that run used `GDLY = 0`. With `GDLY = 6000` the log opens in STANDBY
and passes through INIT before RUN, exactly as it should. The transitions and their timings match.

**Timing.** The FC-side gap cannot resolve a change this small, and saying so is more useful than a
number. Three runs of the **identical** binary, back to back on an idle host:

| | hold `Gap` | RUN `Gap` |
|---|---|---|
| run 1 | 55.0 ms | 32-107 ms |
| run 2 | 37.5 ms | 49-98 ms |
| run 3 | 35.8 ms | 42-52 ms |
| 2026-12-07 baseline | 24.2 ms | 38-88 ms |

The same build spans **35.8-55.0 ms** on the hold window. The baseline sits below that band because
the machine was quieter, not because the firmware was faster - A7 already attributes these figures
to the FC's driver thread on a loaded development machine, and `PMU-004` is the precedent. The
change adds about four float operations per accepted feedback frame, roughly 300 per second across
three axes; there is no mechanism by which that moves a millisecond-scale gap, and the measurement
could not show it if there were. `El` 1001-1007 ms, TX 97-98 in the hold, `Uns = 0` in every
window. **No detectable regression, and no mechanism for one.**

| | Flash used | Flash free |
|---|---|---|
| Before `MxD` | 1 752 816 | 213 256 |
| `MxD` | 1 752 916 | 213 160 |
| **+ the summary line** | **1 752 932** | **213 144** |
| Delta | **+116** | -116 |

#### A11. The first hardware run, 2026-12-14 - C2-A FAILED

**This is the run A8 and A9 #7 were written to close. It did not close them.** Both Roll and Pitch
travelled roughly 30 deg from their hold targets, at the configured `PNU_PVEL`, against a position
command that never changed, and stopped only when they reached what appear to be mechanical limits.
The operator disconnected motor power. **A second attempt on the same day, after the drive-side
`SpeedLimit` values were equalised (A13), reproduced the failure.**

**Configuration, read back from the DataFlash parameter record, not from a bench note:**

| | |
|---|---|
| Firmware | `PNU_OFP V5.1.31`, commit `d8330dd70b`, CubeOrangePlus |
| Motors | three CubeMars GL60 II |
| Bus | `CAN_P1_BITRATE 1000000`, `CAN_D1_PNU_OPTS 2`, `CAN_D1_PNU_MSTID 0` |
| Mode | `CAN_D1_PNU_MODE 1` (Pos-Vel), `CAN_D1_PNU_HOME 0` |
| Ids | `ROLID 3`, `PITID 2`, `YAWID 1` |
| Rates | `CAN_D1_PNU_PVEL 5`, `CAN_D1_PNU_SLEW 5` |
| Gates | `CAN_D1_PNU_GCMI 0`, `CAN_D1_PNU_GRUN 1`, `CAN_D1_PNU_GDLY 12000` |

**What happened**, FC time, from `GIMB`, `GHLD` and STATUSTEXT in `2026-12-14 14-29-05.bin`:

| FC time | Event |
|---|---|
| 12.411 | STANDBY -> INIT |
| 12.419 / 12.429 | roll disabled (`0x0`) then enabled (`0x1`) - CLEAR and ENABLE take effect |
| 12.449 / 12.489 / 12.529 | roll, pitch, yaw detected at -5.1, 31.9, 37.8 deg |
| 13.029 | all three axes verified in 618 ms; `position UNCALIBRATED, stops not protected`; INIT -> ALIGN |
| 13.049 | **ALIGN -> HOLD**, seeded from a fresh measurement. Out-of-clamp warnings for pitch (31.9 against 30.0) and yaw (37.8 against 20.0) - warnings only, as A8.2 says |
| **13.109** | **movement onset on Roll and Pitch, 60 ms after HOLD entry** |
| 14.051 | HOLD summary: `roll final +4.15 deg, max +4.15 deg`, `pitch final +4.49 deg, max +4.49 deg`. **HOLD -> RUN proceeds anyway** |
| 19.049 | RUN window 1 closes, `worst yaw gap 100.0 ms` |
| 20.049 / 20.109 | Roll stops abruptly; Pitch stops after a progressive slowdown |
| **21.791** | **motor power disconnected** - `FCnt` stops advancing at 875 / 868 / 778 |
| 22.291 | FAULT, exactly `21.791 + 500 ms` = `AP_PNUGIMBAL_FB_TIMEOUT_MS` |

**Result: C2-A position hold FAILED on hardware.** `GIMB.Cmd` was constant on every axis for the whole
window and `Cmd - Pos` at HOLD entry was **+0.000000** on all three - bit-identical, as the seeding
path intends. The axes moved anyway.

**What the run did establish, and it is not nothing.** Recorded separately so that nobody reads the
failure as a communication failure:

| Evidence | Closes |
|---|---|
| Three-axis detection and verification in 618 ms; `Stat = 0x1` on every axis for the entire window, including while stalled | C1 on three drives, not one |
| 100 Hz FC transmission with `GHLD.TxF = 0` on every row - not one failed frame in the whole test | the TX path at the control rate |
| Roll 99.6 Hz, Pitch 98.4 Hz, Yaw 88.4 Hz feedback during RUN; worst Yaw gap 100 ms | A9 #3b - the first hardware figures for `Gap` now exist |
| `GHLD.MxD` >= the `GIMB`-derived maximum excursion on all six rows | A10, on hardware |
| Feedback loss reaching FAULT at exactly `FB_TIMEOUT_MS` | the timeout path, on hardware |

**It does not close A9 #7, and C2-A is not hardware-passed.** No `ATT_FRESH` claim is made or implied:
the RUN rate figures above are from a stalled gimbal, not from a working one.

#### A12. Log forensics - what the DataFlash log establishes, 2026-12-14

Read-only forensics on `2026-12-14 14-29-05.bin`. `FMT`/`FMTU` were read from the log itself and
checked against the `Write` call at `AP_PNUGimbal_Backend.cpp:2262`; they agree. **No multipliers are
applied** (`msg_mults` null on every field), `GHLD.Gap` is in **microseconds**, and `GIMB` logs at
**50.00 Hz** per axis, confirming `LOG_DIVISOR = 2`.

**Per-axis measurements.** Fits are over the steady-travel window, excluding onset and the stall:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| Hold target `GIMB.Cmd` | -5.076756 deg | +31.873711 deg | +37.824390 deg |
| Travel | **+33.60 deg** | **+30.17 deg** | +0.19 deg (noise) |
| Steady velocity | **+4.9589 deg/s**, R2 = 0.99985 | **+4.7602 deg/s**, R2 = 0.99974 | +0.0022 deg/s, R2 = 0.0006 |
| As a fraction of `PVEL` | **99.18 %** | **95.20 %** | - |
| Onset after HOLD entry | +60 ms | +60 ms | no onset |
| Torque while travelling | +0.0253 N.m mean, flat | +0.0397 N.m mean, **rising from ~19.2 s** | - |
| Torque slope once stopped | **+0.18276 N.m/s**, R2 = 0.99972 | **+0.18170 N.m/s**, R2 = 0.99970 | **-0.0012 N.m/s, R2 = 0.038 - no trend** |
| Peak torque at power-off | +0.3639 N.m | +0.4860 N.m | within -0.0464 .. +0.0171 N.m |
| Feedback rate in RUN | 99.6 Hz | 98.4 Hz | 88.4 Hz, worst gap 100 ms |
| Stationary position noise | - | - | sigma 165.51 mdeg during HOLD/RUN, against 14.73 mdeg during ALIGN |

**A trap in this log that will catch the next reader.** The `fb` struct retains its last sample until
the 500 ms timeout fires, so every `GIMB` row after **21.791 s** repeats frozen values. A naive read
reports a perfectly constant torque with zero variance and calls it a steady state. `FCnt` is what
separates them: it stops advancing at 875 / 868 / 778, matching the `feedback lost after N frames`
messages. **Every figure above excludes those rows.**

`GIMB.Vel` is unusable for anything quantitative here: it carries roughly +/-5 deg/s of noise on a
5 deg/s signal. Every velocity above is derived from `GIMB.Pos` by least-squares fit.

**Two controls the log happens to contain:**

- **Nothing moved during INIT and ALIGN** - about 640 ms of `Pos-Vel(0.0, 0.0)` probes, with every axis
  far from 0 rad. The detected positions at 12.449 / 12.489 / 12.529 equal the HOLD-entry positions.
  The probe frame is confirmed harmless on real hardware, and the second float is confirmed to gate
  motion.
- **`GIMB.Stat` never left `0x1`** on any axis, including while two of them were stalled against
  mechanical limits. **No drive-side fault, overcurrent, overload or overtemperature code was raised at
  any point.** Whatever protection the drives have, it did not fire, and the FC would not have been told
  if it had not.

**What the BIN alone cannot establish.** The FC observes the drive's *reported position*. It never
observes the drive's *internal target*, and that is the quantity the surviving hypothesis is about.
Also outside it: the drive-side control mode and stored gains (not readable over CAN -
`PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 1), the firmware revision, any absolute torque or current
value (`TMAX` was unverified at the time), and the drive's watchdog behaviour - `TxF = 0` everywhere
means the FC never left a gap, so the watchdog was never given the chance to act.

#### A13. Drive configuration, and the cause narrowed to the position reference, 2026-12-14

The diagnostic phases this and the preceding block record are named **D0** (log forensics) and
**D1** (motor utility inspection) in the investigation reports. **Those names are unrelated to the
`PNU-ISSUE D1`-`D15` migration ids**, which are never reused; they are not referenced again here.

All three drives were read with the CubeMars PC utility V1.6.8.5. **They are identical apart from the
CAN id.** This is the A8.1 table, filled in.

| Group | Values, identical on all three drives |
|---|---|
| Drive | `NPP 14`, `GR 1`, `Master ID 0x00`, `UV 15`, `OV 32`, `OT 100`, `CAN Timeout 0`, `Acc 2`, `Dec -2`, `SpeedLimit 53.46648`, `Overcurrent 0.8` |
| Amplitude | **`PMAX 1.2`, `VMAX 3.0`, `TMAX 10`**, `KT_OUT 0`, gear factor 1, damping factor 4 |
| Control | **`ControlMode 2:Pos`**, `CurrentBW 1000`, `Speed KP 0.004`, `Speed KI 0.004`, **`Position KP 53.6`**, `Position KI 0` |
| Ids | Yaw `0x01`, Pitch `0x02`, Roll `0x03` - matching `YAWID`/`PITID`/`ROLID` and the arbitration ids on the wire |

`SpeedLimit` differed slightly before this session (about 53.3 against 53.46648) and was equalised.
**That cannot have been the cause**: either value exceeds the commanded 0.087266 rad/s by about
**613x** and was never the active limit. The retest confirmed it.

**The decisive measurement is Yaw's torque.** Three identically configured drives received *byte-
identical* `D4..D7` - `C2 B8 B2 3D`, +0.087266 rad/s - and differed only in `D0..D3`. Roll and Pitch
travelled and then wound up torque at +0.183 N.m/s. **Yaw produced neither motion nor effort**: no
torque trend across 8.74 s, R2 = 0.038.

If the second float were a signed velocity, `p_des` would not be in the control path and all three
drives would have been told the same thing. Yaw would then have had to either rotate or push against an
obstruction and wind up torque at the same +0.183 N.m/s its identical siblings showed - about 1.6 N.m
over 8.74 s, impossible to miss. **It did neither, and its drive was live**: before HOLD entry all three
axes sat frozen on exactly one torque quantisation level for 22 consecutive samples, and after it Yaw
spread over 14 levels while its position jitter rose 11x with zero net displacement.

**Something that differs per axis is in the control path, and the only thing that differs is
`p_des`.**

**Root-cause assessment:**

| H | Statement | Status | Basis |
|---|---|---|---|
| H1 | The speed-limit field acts as a **signed velocity command** | **CONTRADICTED** | Cannot produce the Roll/Pitch-against-Yaw split on identically configured drives. Independently contradicted by the vendor's own command vectors - below |
| H2 | The drive's **position-command reference differs from its feedback reference** | **SURVIVING. Mechanism unidentified** | Explains all three axes with no additional assumption, and `Position KP 53.6` makes it quantitative |
| H3a | Roll/Pitch in velocity mode, Yaw in position mode | **ELIMINATED** | All three read `2:Pos` |
| H3b | The `SpeedLimit` spread caused it | **ELIMINATED** | 613x margin; the retest reproduced the failure after equalisation |
| H3c | Something outside the user-accessible parameter set differs between drives | **OPEN, but not the cause** | Yaw's 88.4 Hz, 100 ms gap and 10x position noise are real and unexplained. They are communication and sensing symptoms; none of them drives a motor |
| H4 | The speed-limit field is a **velocity feedforward** on an active position loop | **ELIMINATED** | Equilibrium displacement is `v / KP` = 0.087266 / 53.6 = **0.0933 deg**. Roll travelled **360x** that, Pitch **323x** |

**Why `Position KP = 53.6` matters.** Taken provisionally as (rad/s) per rad - see the units caveat
below - any position error above **0.0933 deg** saturates the position loop's output at the full speed
limit, and the closed-loop time constant is **18.7 ms**. Three consequences: travel at 99.2 % and
95.2 % of the limit with R2 = 0.9998 and no curvature is exactly what deep saturation looks like;
Yaw's 165 mdeg jitter straddles the 93 mdeg band, so a live loop with a near-null error dithers with
near-zero net torque, which is what was measured; and an axis actually *arriving* at a target would have
decelerated with an 18.7 ms time constant. **Neither axis arrived anywhere. Both stalled** - a linear,
unsaturated torque ramp continuing 1.7 s after motion ceased is integrator wind-up against an immovable
constraint.

**The speed-limit field: what the vendor evidence actually shows.** `A8.4` recorded the unit as
provisional; the *semantics* were never separately evidenced. The strongest available vendor evidence is
the manual's own published command vectors (`PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 8, pp.48-49):

| Command | CAN id | DLC | Payload | Second float |
|---|---|---|---|---|
| Position **+3** rad, limit 1 rad/s | `0x101` | 8 | `00 00 40 40  00 00 80 3F` | **+1.0** |
| Position **-3** rad, limit 1 rad/s | `0x101` | 8 | `00 00 40 C0  00 00 80 3F` | **+1.0** |
| Velocity +2 rad/s | `0x201` | 4 | `00 00 00 40` | +2.0 |
| Velocity -2 rad/s | `0x201` | 4 | `00 00 00 C0` | -2.0 |

**The vendor commands a target 3 rad in the negative direction while leaving the second float at
+1.0.** In the velocity frame directly below it, the sign does flip. A field that stays positive while
the commanded motion is negative is not a signed velocity. Supporting, same document sec 5: *"Position,
speed and current loops are cascaded"* - which is the cascaded position-PI and velocity-PI diagram the
utility shows. **The implementation's reading at `AP_PNUGimbal_CubeMars.cpp:389` and the document's
statement at sec 5 are correct. Note that neither carried an evidence label; now they do.**

Also consistent, and already in the source tree - the single-drive bench note at
`AP_PNUGimbal_Backend.cpp:826`, 2026-12-07: *"Pos-Vel(0 rad, 0 rad/s) does not rotate the shaft toward
the target"* while the shaft sat at a non-zero angle.

**`PMAX`, `VMAX` and `TMAX` are confirmed as feedback encoding ranges - measured, not assumed.** The
smallest non-zero step in each `GIMB` field was compared with the quantisation the sec 7 decode implies:

| Field | Predicted step | Roll | Pitch | Yaw |
|---|---|---|---|---|
| `Pos`, 16-bit over +/-1.2 rad | 0.002098 deg | 9.00x | 11.00x | 9.00x |
| `Vel`, 12-bit over +/-3.0 rad/s | 0.083950 deg/s | 0.083942 | 0.083942 | 0.083943 |
| `Trq`, 12-bit over +/-10 N.m | 0.004884 N.m | 0.004884 | 0.004884 | 0.004884 |

Exact integer multiples on `Pos`, unity on the other two, on all three drives, to four significant
figures. **A8.1 U1 and U4 are answered and the FC decode is correct.** Two consequences follow:

- **`VMAX = 3.0 rad/s` is not a motor speed limit.** The drive's actual limiter is
  `SpeedLimit = 53.46648`, **17.8x larger**. The FC cannot see any motion faster than
  **3.0 rad/s = 172 deg/s**; above that the reported velocity stops meaning anything.
- **`TMAX = 10 N.m` is the encoding range and nothing more.** Peak observed torque was 0.486 N.m -
  **4.9 % of full scale** - and the ramp was still perfectly linear when power was removed.
  **No torque limiter was observed to engage at any point.** `GIMBAL-006` is unchanged by this run, and
  A8.1 U4's second half - whether `TMAX` bounds anything - remains open.

**The position reporting ceiling is a live hazard, and this run nearly found it.** `PMAX = 1.2 rad`
caps the reported position at **+/-68.75 deg**. **Pitch reached +62.07 deg - 90.3 % of full scale, with
6.68 deg of headroom left.** Seven more degrees of stop clearance and `GIMB.Pos` would have saturated or
wrapped while the axis kept moving, and the signal every proposed displacement check depends on would
have gone silently false. **Any movement protection built on `GIMB.Pos` must treat approach to
+/-`PMAX` as a fault in its own right, not merely as a large displacement.**

**The gains cannot be read as SI quantities.** With a constant velocity error of 0.087266 rad/s the
blocked axes ramped torque at 0.1828 N.m/s, so the effective integral action is **2.09 N.m per (rad/s)
per second** - against `Speed KI = 0.004`, a factor of **524** unaccounted for. That factor absorbs the
loop rate, the drive's internal velocity unit (rad/s? rpm? erpm, given `NPP = 14`?) and the torque or
current scale, and `KT_OUT = 0` raises a further question about whether the reported torque is in N.m or
in amps. None of these is separable with one measurement. **Only the composite is defensible. No
individual gain, `Position KP` included, may be used to tune anything.** The same applies to `Acc = 2`:
both axes took 300-400 ms to reach travel speed, 7-10x longer than 2 rad/s2 would allow, so `Acc` is in
other units, is not applied to this path, or something slower dominates. Not determined.

**A numbering trap, recorded because it is an easy and dangerous "fix".** The utility calls this mode
**`2:Pos`**. The CAN arbitration id uses a *different* number for the same frame:
`PNUGimbal_CAN_Protocol_Type_CubeMars.md` sec 2 maps **mode = 1** to `0x100 + id` for position/velocity
and **mode = 2** to `0x200 + id` for the velocity-only frame. The utility's own diagram -
`CAN ID = 0x100 + ID`, `D0-D3 = p_des`, `D4-D7 = v_des` - **confirms the firmware addresses correctly**
at `0x101`/`0x102`/`0x103` with DLC 8. **`CAN_D1_PNU_MODE = 1` is correct and must not be changed to 2
to "match" the utility**; that would emit `0x201` with an 8-byte payload, a malformed velocity frame.

**`CAN Timeout = 0`, and why stopping transmission is not an abort.** A value of 0 conventionally
disables a timeout, **but that is a convention and not this vendor's documented behaviour**, and this
project does not invent it - sec 1 says the loss timeout and watchdog recovery are not specified, and
sec 9.6 says never to claim a watchdog interval. The log cannot settle it either: `TxF = 0` on every row
means the FC never left a gap. **What follows regardless is that a Pos-Vel frame is a latched setpoint,
not a continuously refreshed rate.** The drive holds `p_des` after the frames stop. An axis mid-travel
toward a wrong target may keep travelling after the FC falls silent, and the FC is then blind as well as
mute.

| Abort mechanism | Stops motion? | Keeps holding torque? | Cost |
|---|---|---|---|
| Stop transmitting | **UNKNOWN** | Unknown | Depends entirely on undocumented watchdog behaviour. **Must not be treated as an abort** |
| `UNIVERSAL_DISABLE` (`...FD`) | Yes | **No** | Drops holding torque - `AP_PNUGimbal_Backend.cpp:1282` already warns a loaded axis will move under gravity - and invalidates the origin (`:350`). This is the current FAULT path's only action |
| `Pos-Vel(current_position, 0.0)` | Expected yes | **Yes** | The only candidate that does both. Supported by the 2026-12-07 bench note and by this run's own probe phase. **Not yet confirmed on these three drives** |

**PROPOSED, NOT IMPLEMENTED, and offered for review rather than adoption:** a C2-A abort should send the
zero-speed-limit frame first, to arrest motion while retaining holding torque, and reach for `DISABLE`
only on a second-stage condition where losing the axis to gravity is the lesser hazard. Today the state
machine has only the second. **No threshold is proposed** - that remains an engineering decision, per
the A8.3 constraint.

#### A14. What A12 and A13 change, 2026-12-14

**The movement protection that does not exist.** `HOLD` completion at
`AP_PNUGimbal_Backend.cpp:1518-1551` checks only `fb.valid` and `status_is_enabled()`, then calls
`rate_report()` and `set_state(State::RUN, "initial hold complete")` **unconditionally**.
`_rate_max_dev_rad[axis]` is computed, logged as `GHLD.MxD`, printed to the GCS - and then discarded.
In this run the firmware announced **+4.146 deg and +4.486 deg of excursion at 14.051 s and entered RUN
anyway**; the axes then travelled about 29 deg each over the next six seconds. An abort at the end of
the hold window would have limited travel to roughly 4 deg per axis. **A displacement gate on the
HOLD -> RUN transition is the single highest-value change this incident identifies.** It is not
implemented here and no threshold is proposed.

**Against A8.1's unresolved list** (A8.1 U1-U5, not the `PNU-ISSUE` ids)**:**

| # | Status after A12 and A13 |
|---|---|
| U1 | **ANSWERED.** `PMAX = 1.2` on all three drives, matching `CAN_D1_PNU_PMAX`, and confirmed independently from the log's own quantisation. **The `PMAX` mismatch hypothesis of A8.2 is eliminated as the cause of this incident** - the mechanism A8.2 describes is real and the warning stands, but it is not what happened |
| U2 | **ANSWERED.** Yaw `0x01`, Pitch `0x02`, Roll `0x03`, matching the FC ids. The A8.3 gate was not run before this test; it should still be run, and it would **not** have caught this failure - see below |
| U3 | **ANSWERED.** 1 Mbps, matching `CAN_P1_BITRATE` and the manual. The 500 kbps project-record entry was wrong |
| U4 | **HALF ANSWERED.** `VMAX = 3.0` and `TMAX = 10` confirmed on all three, and the decode is correct. Whether `TMAX` *bounds* anything is still unverified - no limiter was seen to engage |
| U5 | **UNCHANGED, PROVISIONAL.** The *semantics* of the speed-limit field are now well evidenced (A13); its *unit* still rests on the manual-wide rad/s against r/s conflict recorded at sec 9.1 |

**A8.3 cannot catch this failure, and that is worth stating plainly.** The hand-rotation gate measures
*displacement* between two poses, which cancels any constant offset by construction. It was designed to
catch a scale error and it genuinely cannot see a command/feedback reference offset. The test that can
is a comparison of *absolute* readings at one known pose - the utility's displayed position against
`GIMB.Pos` - which is a different measurement and is not currently in A8.

**Against A9:**

| # | Status after A12 and A13 |
|---|---|
| 2 | **UNCHANGED and reinforced.** No torque limit was observed to engage; `TMAX` is confirmed as an encoding range only. `GIMBAL-006` still owns it |
| 3b | **FIRST HARDWARE FIGURES EXIST.** 99.6 / 98.4 / 88.4 Hz, worst Yaw gap 100 ms. **They are not a pass criterion** - they were measured on a gimbal that was stalled against its stops for the last 1.7 s and travelling before that |
| 7 | **STILL OPEN.** The run happened and it failed. A8 remains the procedure that would close it, with the additions above |

**New blockers, all of them ahead of any repeat of C2-A:**

| # | Item |
|---|---|
| N1 | **The H2 mechanism is unidentified.** Candidates: feedback wrapped or saturated into +/-`PMAX` while the command reference is wider (the manual's own command range is +/-12.5 rad against a +/-1.2 rad feedback range, sec 5); a controller reference accumulated separately from the reported encoder angle; a stored zero applying to one reference and not the other; a latched setpoint `ENABLE` does not reset. **CLEAR and ENABLE were both sent 680 ms before HOLD and the discrepancy survived them** |
| N2 | **The magnitude of the reference discrepancy is unknown.** Lower bounds only - at least 33.60 deg on Roll, at least 30.17 deg on Pitch, below 0.09 deg on Yaw. The mechanical stops destroyed the measurement |
| N3 | **Firmware revision per drive is not recorded.** Identical parameter values do not imply identical firmware. A8.1 already has the row; it was left blank |
| N4 | **Whether `UNIVERSAL_ZERO` would help or hurt is unknown.** If it resets one reference and not the other it makes the problem **worse**. The manual explicitly declines to specify zero persistence (sec 3, sec 9.7). **The existing zero-set lockout stays until this is answered.** A16 proposes the diagnostic that would answer it, on the spare motor first; A15.3 records that the command's other internal effects are undocumented and must not be assumed away |
| N5 | **Whether the drive honours a zero speed limit as an abort** is strongly indicated but unconfirmed on these three units |
| N6 | **What happens above +/-`PMAX`** - saturation, wrap, or something else. Pitch came within 6.68 deg of finding out |

**A15 and A16 extend this block** with the 2026-12-07 bench evidence reassessed, the sequence
comparison, and a zero-setting diagnostic. **A16.1 supersedes the test-article choice below**: a
fourth, spare GL60 II exists and is the right unit to rehearse the procedure on, though not to
reproduce the fault on.

**The diagnostic that would settle it, DESCRIBED ONLY and not to be run on the assembled gimbal.** A
single drive removed from the structure, on a **free shaft that can rotate without limit**, no payload,
current-limited supply, a hardware kill switch in the motor supply independent of CAN and of the FC, an
analyser capturing both directions, and a written abort rule agreed before power-on. Send
`Pos-Vel(reported_position, v)` with the smallest usable `v`. **If it moves on a free shaft, H2 is
confirmed outright with no stop involved, and where it settles is the offset** - the number nobody has,
and the one the mechanical stops prevented this run from measuring. Repeat after a power cycle and after
CLEAR + ENABLE to find what resets it, and on all three units. **No zero-setting command at any point.**

#### A15. The single-motor bench evidence reassessed, 2026-12-14

**The test article was a fourth motor.** The GL60 II used for the 2026-12-07 single-motor bench work
is **not one of the three drives in the gimbal**. It is a separate unit that happened to carry CAN id
`0x01`, which is also the id now configured for Yaw. **That is a coincidence of addressing, not an
identity**, and an earlier draft of this analysis built a hypothesis on mistaking the two. The
hypothesis is withdrawn; see A15.4.

**Why this block exists.** The operator supplied a first-hand account of the bench sequence that
worked. It matches V1-V6 above, and the comparison between that sequence and C2-A's is what this
block records.

**A15.1 V5 is the observation that settles the speed-limit field.**

The account given was: `Pos-Vel(0, 0)` with the motor stationary at a non-zero angle; zero-setting;
reported position becomes 0; keep the target at 0; raise the speed limit; **no movement**. That is V2
followed by V6. The record also carries **V5**, which the account omits, and V5 is the informative one:

| # | Recorded observation |
|---|---|
| V2 | `Pos-Vel(0.0 rad, 0.0 rad/s)` does **not** rotate the motor toward 0 rad |
| V5 | **Raising only the speed limit above zero, same 0 rad target, moves the motor to 0 rad** |
| V6 | Zero Setting at the current position, then raising the speed limit, leaves the motor **stationary** |

**V5 refutes the signed-velocity reading by experiment rather than by inference.** With the shaft at a
non-zero angle and the target at 0, raising the speed limit made the motor **travel to 0 and stop
there**. A signed velocity command does not stop at a position; it keeps turning. V6 removes the
remaining escape: with the error already zero, raising the limit produced nothing.

So the speed-limit reading is now supported by **four independent lines** - V5 and V6 directly, the
vendor's own command vectors (A13), and Yaw's zero torque (A13). **A12's and A13's conclusion stands
and is strengthened.** It still does not separate "the limit bounds a reference ramp" from "the limit
clamps a saturated position loop"; nothing observed yet distinguishes those.

**A15.2 V6 does NOT establish that zero-setting cures the fault.**

The natural reading of the operator's account is that zero-setting is the remedy. **The evidence does
not support that, for a structural reason.**

Write the discrepancy as `b`, where the drive compares `p_des` against `reported + b`. Under V5 the
motor travels until `reported + b = 0`, so it settles at `reported = -b`. **The record says it reached
0 rad.** If that means the reported feedback read 0 after settling, then `b` was already about zero on
that unit **before** any zero-setting - and V6 follows trivially, because zeroing put the reported
position at 0 while the target was already 0, making the error zero by construction.

**V6 therefore shows a drive holding at its own target. It does not show a drive being repaired.**

| What decides it | Status |
|---|---|
| Whether "moves the motor to 0 rad" means **the reported feedback read 0**, or only that the shaft visibly rotated and stopped | **UNRECORDED.** V5's "what it does not establish" column is the one row in that table left blank. If a bench log survives, the settled reported value answers this in one number |

**A15.3 Zero-setting may do more than move the encoder origin.**

`UNIVERSAL_ZERO` (`0xFE`) is documented only as "set current position to zero", and sec 3 and sec 9.7
both record that its persistence and side effects are unspecified. It may also reset the internal
position target, clear the position-loop integrator, reset a multi-turn accumulator, or re-latch a
commutation reference. **Do not assume it touches only the encoder.**

**The consequence is not academic.** If the curative effect is a *volatile internal reset* rather than
a *persistent stored origin*, a procedure built on "zero once at commissioning" will appear to work,
survive review, and then fail silently after the next power cycle. **Persistence has to be measured,
and measured on a drive that actually exhibits the fault.**

**A15.4 The withdrawn correlation, recorded so it is not reconstructed.**

An earlier reading of this evidence noted that the bench unit was identified by reporting `0x01`
(`ISSUES.md` sec `GIMBAL-001`, the C1 parameter table) and that `0x01` is now Yaw, and proposed that
Yaw was the same physical drive - zeroed on 2026-12-07, the zero persisting, which would have explained
why Yaw alone did not move. **The operator has confirmed the bench unit is a fourth, separate motor.
The correlation is withdrawn.**

**Yaw's near-null error is therefore unexplained again**, and A14 N-items are not reduced by this
block. What remains measured is only that Yaw's error was below about 0.09 deg while Roll's and
Pitch's exceeded 33.60 and 30.17 deg.

**A15.5 How far V1-V6 transfer.**

They were taken on a unit that is not in the gimbal, unloaded, on one firmware revision, on one day.
A13 established that the three **installed** drives are identical to each other in user-accessible
parameters; **the fourth motor was never compared against them**. Its configuration, its firmware
revision and its stored origin are all unrecorded.

| Transfers | Does not transfer |
|---|---|
| The **protocol semantics** - V2, V5 and V6 are statements about how a GL60 II in `2:Pos` interprets the two float fields, and the three installed drives behaved consistently with them | Anything about the **state** of the installed drives. `b` was measured on no drive at all, and the fourth motor appears to have had `b` near zero, which the installed Roll and Pitch demonstrably did not |

**A15.6 Sequence comparison.**

The current C2-A wire sequence, traced:

| Stage | What goes on the wire | Source |
|---|---|---|
| STANDBY | nothing, for `GDLY` = 12 000 ms | `AP_PNUGimbal_Backend.cpp:590` |
| INIT | per axis, roll then pitch then yaw: **CLEAR** (`FF..FB`), then **ENABLE** (`FF..FC`), then `Pos-Vel(0.0, 0.0)` probes at 100 ms | `enter_init()`; `AP_PNUGimbal_CubeMars.cpp:272-288` |
| verification | the same probes until 5 answers inside 500 ms per axis, max age 250 ms | `COMM_MIN_ANSWERS`, `COMM_VERIFY_MS` |
| ALIGN | `seed_commanded_from_feedback()` sets `commanded = feedback`, but **`target_valid` stays false**, so `transmit()` still sends only probes | `AP_PNUGimbal_Backend.cpp:344`; gate at `AP_PNUGimbal_CubeMars.cpp:294` |
| **HOLD** | `hold_seed_targets()`: `p_des = measured`, `target_valid = true`. The next frame carries **`p_des = measured` AND `v = PVEL`** | `AP_PNUGimbal_Backend.cpp:1341-1361` |
| RUN | after 1000 ms, unconditionally | `AP_PNUGimbal_Backend.cpp:1540-1551` |

**The INIT/ALIGN probe already reproduces V2, byte for byte.** `send_probe()` calls
`encode_pos_vel(0.0f, 0.0f, data)` (`AP_PNUGimbal_CubeMars.cpp:470`) - both literals, both constant.
The 2026-12-14 run confirmed it on **three** drives for about 640 ms: the positions detected at 12.449,
12.489 and 12.529 s equal the HOLD-entry positions. **V2 is now three-axis hardware-verified, on the
installed drives, and that part of the successful sequence is already in the firmware.**

Where the two diverge:

| Element | Bench sequence | Current C2-A | |
|---|---|---|---|
| CLEAR / ENABLE | **not recorded** | both, per axis, before probes | gap in the record |
| Initial probe | `Pos-Vel(0, 0)` | `Pos-Vel(0, 0)` | **identical** |
| Feedback acquisition | manual observation | 5 answers / 500 ms / age <= 250 ms, seed age <= 20 ms | stricter, not different in kind |
| **Zero-setting** | **performed** | **never** - `_zero_locked_by_commission` is set at `AP_PNUGimbal_Backend.cpp:199` | **difference** |
| **Target when the limit opens** | **stays 0.0, unchanged** | **changes 0.0 -> measured angle** | **difference** |
| Speed limit | 0 -> positive | 0 -> `PVEL` | same change |
| Transition to RUN | n/a | unconditional after 1000 ms | no bench analogue |

**The structural difference is that C2-A changes two things in the same frame.** At HOLD entry `p_des`
goes from `0.0` to the measured angle **and** `v` goes from `0.0` to `PVEL`. The bench changed **one**
variable and held the other constant. **No test has ever isolated which of the two produced the
motion.**

**A15.7 C-1's necessity conclusion is falsified by the hardware.**

`GIMBAL-001` section **C-1**, 2026-12-07, concluded that Zero Setting *"is not needed"* because the
bench script sent a hard-coded 0.0 rad target while the firmware seeds from feedback, so *"the sequence
INIT -> ALIGN -> RUN can never present the drive with old target, new speed limit"*.

**That reasoning assumed echoing the measured position back as a command is equivalent to commanding
zero error.** It is exactly the assumption H2 denies, and the 2026-12-14 run disproved the conclusion:
seeding from feedback is what failed.

**C-1's other half is unaffected and still stands.** Sec 3 - *"Zero-setting must be an explicit action,
not an automatic startup step"* - is untouched, and the warning that a startup zero at an arbitrary
power-up position would overwrite a calibrated origin on every boot is reinforced rather than weakened.
**The necessity conclusion is withdrawn; the prohibition on automatic zeroing is not.**

#### A16. The zero-setting diagnostic, PROPOSED - nothing implemented, 2026-12-14

> **SUPERSEDED BY ENGINEERING DECISION, 2026-12-14. See A17.** The proposal below is built on a
> mechanically isolated single-motor test article, and A16.1 in particular recommends rehearsing the
> procedure on the fourth, spare GL60 II. **That motor cannot be wired into the existing gimbal
> harness**, so the rehearsal it describes cannot be performed as written. The staged plan - utility
> comparison first, spare second, installed drive third - is **RETIRED FROM ACTIVE WORK**, together
> with the REF-0 to REF-6 condition ladder that was drafted from it and never entered this file.
> **Nothing single-motor is planned.** The reasoning is kept because it is why the thresholds and the
> fresh-feedback rule in A17 are shaped the way they are, and because A16.5's limits on how far V1-V6
> transfer are unaffected by the change of test article.
>
> **A16.7 is NOT retired.** The distinction it draws - diagnostic zero-setting is not mechanical
> centring, not commissioning, and not automatic homing - is the premise A17 is authorised under.

**Purpose: determine whether zero-setting restores command/feedback reference consistency on a drive
that actually exhibits the fault.** Not homing, not mechanical centring, not commissioning. **The
normal C2-A path is unchanged by this proposal.**

**A16.1 The fourth motor changes the risk calculus, usefully.**

A spare GL60 II that is **not in the gimbal** is the right article to develop this on:

| | |
|---|---|
| **Use it for** | Rehearsing the procedure; establishing *how* zero-setting is issued and what it does; measuring persistence across a power cycle; recording the side effects of A15.3. **Its origin carries no gimbal calibration, so overwriting it costs nothing** - which removes the irreversibility concern that applies to every installed drive |
| **Do NOT use it for** | The fault itself. V5 suggests `b` was already near zero on this unit, so the C2-A pattern would very likely pass on it and prove nothing. **The fault lives on Roll or Pitch, and the decisive run has to be there** |

**A16.2 A zero-energy step that should come first.** The fourth motor's utility screens have never been
compared against the three installed drives (A13). Reading them costs nothing and could show what a
*healthy* stored origin looks like beside two that are not. **Record, do not write.**

**A16.3 Preconditions, all of them, before any power.**

| # | Precondition |
|---|---|
| P1 | **Record every utility screen on all four motors, including any stored zero or offset field, numerically.** Photograph each. **Establish first whether the utility exposes the stored origin as a number** - if it does not, zero-setting an installed drive is irreversible, and that fact alone decides whether to proceed on anything but the spare |
| P2 | **Issue the zero from the vendor PC utility, not from the FC.** This keeps `_zero_locked_by_commission` intact with no code change and no lockout removal, and it resolves V6's own recorded ambiguity - *"How Zero Setting was issued is not recorded - vendor utility over UART, or a `0xFE` CAN frame? The two prove completely different things"* - by construction |
| P3 | Treat persistence across a power cycle as **unknown and to be measured**, per sec 9.7 |
| P4 | **One motor, out of the structure, free shaft, at least two full turns of clearance both ways**, no payload. Two turns because the wrap candidate of A14 N1 predicts 137.51 deg of travel |
| P5 | **Hardware kill switch in the motor supply, in the operator's hand, independent of CAN and of the FC.** Current-limited supply, limit recorded. **The existing power-disconnect and mechanical-support policy is retained unchanged and remains the primary abort** |
| P6 | **No reliance on firmware displacement protection - it does not exist.** This is why the test must not run on the assembled gimbal. On a free shaft the operator and the kill switch are the protection |
| P7 | **A zero speed limit is not an emergency stop and is not used as one.** A13 records why: it freezes the velocity-loop integrator rather than unwinding it, and its behaviour on a *moving* axis has never been observed |
| P8 | CAN analyser capturing both directions; FC DataFlash running; a written abort rule agreed before power-on, including who calls it. **V5's missing endpoint number is the reason this diagnostic is necessary - do not repeat that** |

**A16.4 Sequence. Steps 4 and 7 carry the result.**

| # | Step | What it establishes |
|---|---|---|
| 1 | Power on. Send **nothing**. Observe for a defined interval | Whether "enabled at power-up" (sec 1) means the drive acts on a stored target unprompted. **If the shaft moves, stop** |
| 2 | Record reported position. Hand-rotate to a marked non-zero angle. Record again | Baseline, and that feedback tracks the shaft |
| 3 | `Pos-Vel(0.0, 0.0)` | Reproduces V2 on this unit |
| 4 | **Reproduce V5 with instrumentation.** Keep `p_des = 0.0`; raise `v` to the smallest usable value. **Record where it settles, in reported units, and the final torque** | **Measures `b` directly.** Settling at reported 0 means the references agree on this unit; settling elsewhere means the offset is that value. This is the number V5 failed to record |
| 5 | Hand-rotate to a different non-zero angle. Command `Pos-Vel(reported_position, v)` - **C2-A's exact pattern** | **Whether this unit exhibits the fault at all.** If it holds, this unit is healthy and the diagnostic must move to Roll or Pitch |
| 6 | Zero-set via the utility (P2). Verify reported -> 0 | The operation under test |
| 7 | **Repeat step 5 after zeroing, at a non-zero angle** | **The decisive test.** Holding at 0 after zeroing is trivial - V6 already shows that. C2-A needs holding at **arbitrary** angles, which no test has ever demonstrated |
| 8 | Power-cycle. Repeat step 7 without re-zeroing | Persistence, and whether the cure was a stored origin or a volatile reset (A15.3) |
| 9 | Repeat the whole sequence on **Roll and Pitch** | Those are the drives that failed. A result from a healthy unit does not transfer |

**A16.5 Distinguishing a real hold from a motor that merely did not move.**

The 2026-12-14 log supplies the criteria, because it shows exactly what a stalled axis looks like:

| Criterion | Real hold | Blocked or inert |
|---|---|---|
| **Free shaft** | the primary control - a free shaft cannot be blocked, which is why P4 is not negotiable | |
| **Torque trend** | near zero and **flat** - Yaw held at -0.0464..+0.0171 N.m, slope -0.0012 N.m/s, R2 = 0.038 | **linear ramp** - Roll and Pitch at +0.18276 and +0.18170 N.m/s, R2 = 0.9997, unsaturated for 1.7 s |
| **Response to manual torque** | resists and holds - V3 | no resistance, or resistance in one direction only |
| **More than one angle** | holds at two or three marked angles | **holding only at 0 proves nothing general** |
| **Position noise** | comparable to the ALIGN-phase quiet - Roll 7.91 mdeg, Pitch 0.00 mdeg | Yaw's 165.51 mdeg shows an axis can be stationary and still unquiet |

**Record `GIMB` for the whole session.** The torque-slope criterion above exists only because the
2026-12-14 log was kept.

**A16.6 If it succeeds.**

"Succeeds" means **step 7 holds at non-zero angles on a drive that failed step 5, and step 8 shows it
survives a power cycle.** Anything less is not a result.

| Question | Answer |
|---|---|
| A different C2-A initialisation procedure? | **Not directly.** It would mean C2-A *as specified* - hold the measured angle from an uncalibrated origin - was never a valid test, because the drive requires an established origin before a position command means anything. That is a change to the **stage definition**, not a tweak to the code |
| An explicit manual initialisation step before RUN? | **Yes - this is the right shape.** An operator action, performed once, recorded, with the FC refusing to proceed until an origin is declared valid. **Never an automatic startup step** - sec 3 forbids it and C-1's automation half still stands |
| A revised origin-validation requirement? | **Yes, and this is the substantive change.** Today the firmware prints `position UNCALIBRATED, stops not protected` and **proceeds anyway**. If holding depends on a valid origin, that warning has to become a refusal. `GIMBAL-007` owns it, and this would promote it from a C2-B prerequisite to a **C2-A** one |
| Further investigation before changing production? | **Yes.** Persistence; all three installed drives; non-zero angles; the undocumented side effects of A15.3; and manufacturer confirmation of the zero command's effect on each reference |

**A16.7 Diagnostic zeroing is not commissioning zeroing, and conflating them is permanent.**

| | Diagnostic zero (A16) | Commissioning zero (Appendix 1 item 5) |
|---|---|---|
| Where | wherever the shaft happens to be | at the measured mechanical midpoint, `Theta_mid = (Theta_CW + Theta_CCW) / 2` |
| Question answered | do the two references agree? | where is the gimbal's neutral? |
| On a motor out of the structure | yes, required | impossible - it needs the assembled travel limits |

**Running the diagnostic commissions nothing and must not be recorded as if it had.** The existing
warning in this issue already states the consequence: a zero set at an arbitrary position destroys a
calibrated origin, and stage 4's `_mid_offset_rad` is a host-side quantity measured against the drive's
origin, so moving that origin invalidates every latched midpoint with nothing in the FC able to detect
it. Any origin this diagnostic establishes on a drive that later returns to the gimbal is **meaningless
for the assembled machine** and must be replaced by the Appendix 1 procedure before C2-B.

**A16.8 Out of scope and staying there.** `CAN_Dn_PNU_HOME` remains 0, `GIMBAL-002` is unchanged, and
nothing here proposes implementing automatic Pos-Vel homing. The diagnostic uses a **manual** zero
through the vendor utility specifically so that no zeroing or homing capability is added to the
firmware at all, and **the zero-setting lockout is not removed**.

#### A17. The revised C2-A with diagnostic Zero Setting, IMPLEMENTED - hardware verification pending, 2026-12-14

**AUTHORISED EXPLICITLY BY THE OPERATOR, 2026-12-14**, as a bench experiment on the three installed
drives, in these words: *"This is an explicitly authorized C2-A bench-test experiment"* and *"The
operator understands that this experiment changes the drive's position reference and is not mechanical
centering or commissioning."* The theoretical investigation of A11-A16 is closed in favour of running
the hardware. **This entry records what was built, not what was verified.**

**A17.1 What the revised sequence does.**

The change is confined to one window. ALIGN already waits for a fresh sample from all three axes while
the probe sends `Pos-Vel(0,0)`; the zeroing happens there, after that wait and before anything opens a
positive speed limit. That window is the one place in the session where the drives are verified,
answering, and still being commanded to stand still - which is the state the 2026-12-07 bench run
performed its own zero from.

| Step | Before | After `CAN_Dn_PNU_GZRO = 1` |
|---|---|---|
| CLEAR, ENABLE, communication verification | unchanged | unchanged |
| `Pos-Vel(0,0)` probes | unchanged | unchanged |
| Zero Setting | never sent | **one per axis**, in ALIGN, while the probe still sends `Pos-Vel(0,0)` |
| Zero confirmation | n/a | **freshly received** feedback only, within **0.5 deg** of zero, latched per axis |
| HOLD target | the measured angle, seeded from feedback | **the literal 0.0 rad** |
| Speed limit opens | at HOLD entry | at HOLD entry, **only after all three axes have confirmed** |
| HOLD and RUN measurement | unchanged | unchanged; `GHLD`, `GHLD.Mov` and `GHLD.MxD` keep their meanings |

**A17.2 The fresh-feedback rule, which is the part that carries the result.**

`feedback.frame_cnt` is latched **after the CAN driver has accepted the zero frame** - the axis
pending bit clears only once `send_frame()` has taken it - and only a strictly greater count is
accepted as a post-zero sample. **A retained pre-zero reading can therefore never confirm an axis**,
which matters because the pre-zero angle is exactly the value that would confirm wrongly.

> **Corrected 2026-12-14, before the hardware run.** The first implementation latched the count
> *before* queueing. Frames arriving between the queue and the transmission are still pre-zero and
> still advance `frame_cnt`, so one of them could have passed as post-zero and confirmed against the
> old origin.

**Acceptance by the driver is not proof the drive has acted on the command** - the frame has left the
controller, nothing more, and the drive may answer once or twice more from its old origin. That is
why confirmation is a window, below, rather than a verdict on one sample.

**A17.3 Confirmation is separated from hold performance, at the operator's direction.**

> *"The feedback position does not need to remain exactly zero after Zero Setting... Do not revoke the
> confirmation merely because a small position offset develops afterward."*

The assembled gimbal has a centre-of-gravity imbalance and the drives run `Position KI = 0`, so a loaded
axis is **expected** to settle slightly off its target. Confirmation therefore latches on the **first
post-zero sample that falls within 0.5 deg**, per axis, for the rest of the session, with no
requirement that the three report zero simultaneously. A static offset appearing afterwards is the
movement guard's business, not the confirmation's, and **Zero Setting is never repeated to trim one
away.**

> **Corrected 2026-12-14, before the hardware run.** The first implementation aborted if the *first*
> post-zero sample was outside tolerance. **A sample outside the tolerance is not a failure, it is
> simply not yet a confirmation**: each axis now keeps its full 1000 ms window and only the window
> expiring ends the run. This is what lets a drive answer once or twice from its old origin without
> aborting a test that was about to succeed.

**A17.4 Thresholds. INITIAL ENGINEERING VALUES, NOT HARDWARE-VALIDATED LIMITS.**

| Constant | Value | Rationale |
|---|---|---|
| `AP_PNUGIMBAL_ZERODIAG_TOL_DEG` | **0.5 deg** | 238x the 2.0983 mdeg feedback resolution at `PMAX = 1.2` (A12), so it tests the drive and not the encoding |
| `AP_PNUGIMBAL_ZERODIAG_DEV_DEG` | **2.0 deg** | movement abort, measured from the same 0.0 rad the axes were zeroed to. At `PVEL = 5 deg/s` an axis needs **400 ms** to cross it |
| `AP_PNUGIMBAL_ZERODIAG_WAIT_MS` | **1000 ms** | budget for all three axes to produce fresh post-zero feedback |

They are compile-time rather than parameters so that changing one is a reviewable act rather than a
field edit between runs. **The first hardware result is what decides whether any of them is right.**

**A17.5 The movement guard limits TRAVEL, not TORQUE.**

It reads the deviation at the backend tick, from the 0.0 rad reference, **per axis from the moment that
axis confirmed** - so an axis already zeroed is guarded while the others are still being zeroed, before
HOLD is in sight. Because `_hold_rad` is 0.0 on this path, it is the same quantity
`note_feedback_received()` already accumulates into `GHLD.MxD`.

> **A blocked axis winding up effort against a mechanical stop does not move, so this guard will not
> see it.** On 2026-12-14 that was **Roll and Pitch**: each travelled about 30 deg to its mechanical
> stop and then wound up torque at +0.183 N.m/s while stationary. The guard would have caught them
> *during the travel*, at 2 deg - but once an axis is blocked, everything that follows is invisible to
> a travel limit. **Yaw is not an example of this: Yaw held its position, with no sustained torque
> increase, and was the one axis that behaved correctly.** **The independent motor power disconnect
> remains mandatory and this does not replace it.** The guard is also blind whenever feedback stops
> arriving, which is `check_feedback_timeout()`'s job and not this one's.

**A17.6 The lockout exception, and why it is narrow.**

`zero_allowed()` is **unchanged**, and `request_zero()` - the path a human reaches - still refuses. The
diagnostic bypasses it from one call site under every one of these conditions:

| Condition | Why |
|---|---|
| `CAN_Dn_PNU_GRUN = 1` | the C2-A bench path, which already refuses to arm and reports unhealthy throughout |
| `CAN_Dn_PNU_GZRO = 1` | a **second, separate** parameter, requiring a reboot. `GZRO` without `GRUN` refuses the whole backend |
| `_state == ALIGN` | before any motion is commanded and before any FAULT |
| not armed | checked at the call, not inherited |
| `_zero_diag_sent[axis]` false | **boot scoped and never cleared** - not by `enter_init()`, not by clearing a fault |

The commissioning lockout it bypasses exists against a different hazard: **an operator reaching for a
zero *after* a C2 session has ended in FAULT having printed three uncalibrated angles.** That is a human
acting on a misleading display at the end of a run. This fires at the other end of the session, from
code, once. The two do not overlap.

**A17.7 What this is not.** Automatic homing, mechanical midpoint calculation, C2-B movement, a
loaded-payload FAULT policy, zero-speed arrest, and any change to flight-operational initialization are
all **NOT IMPLEMENTED** and were explicitly excluded. `CAN_Dn_PNU_HOME` stays 0. The A16.7 distinction
stands: **this redefines the drive's position reference and is neither centring nor commissioning.**

**A17.8 Verification status.**

| Layer | Status |
|---|---|
| Source-level review of the revised sequence, the lockout exception, the fresh-feedback rule and FAULT ordering | **DONE** (this entry) |
| `allow_motion()` excludes ALIGN, so the zero phase cannot command motion | **CONFIRMED IN SOURCE** - `RUN`, `HOMING`, `HOLD` only |
| CubeOrangePlus build | **PASSES** |
| Hardware, zero-setting and stationary hold | **PASSED 2026-12-15** - A18.3, re-analysed from the log on this machine |
| Hardware, 2 deg movement abort and all-axis DISABLE | **PASSED 2026-12-15 13:33** - A18.1 stage C, operator-reported; that log is not held locally |
| Hardware, shutdown from RUN | **NOT EXERCISED** - the stage E log ends in RUN |
| SITL regression, unit tests | **STILL DEFERRED BY ENGINEERING DECISION** |

> **Updated 2026-12-15.** The paragraph that stood here said no part of A17 had ever executed against a
> drive. That is no longer true: both 2026-12-15 runs exercised the zero sequence, the confirmation
> rule and the movement abort on hardware, and A18 records what each one established. **The SITL and
> unit-test gap is unchanged**, and the code that ran is still uncommitted (A18.8).

#### A18. The C2-A hardware test history, consolidated, 2026-12-15

**Independently re-analysed from `2026-12-15 16-59-05.bin` on this machine.** Every figure the operator
reported was reproduced to six decimal places from the log's own `GIMB`, `GHLD` and `MSG` records. The
comparison log `2026-12-15 13-33-37.bin` is **NOT present locally**; everything attributed to it below
is operator-reported and is marked as such.

**A18.1 The five stages, in order. Earlier failures are evidence and are not rewritten.**

| | Date | What happened | Outcome |
|---|---|---|---|
| **A** | 2026-12-14 | C2-A as originally written: HOLD seeded from the measured angle, no zero-setting. Roll and Pitch travelled about 30 deg each to their mechanical stops at `PVEL` while `GIMB.Cmd` never changed; Yaw held | **FAILED.** A11-A14 |
| **B** | 2026-12-14 | `CAN_Dn_PNU_GZRO` added: verification, `Pos-Vel(0,0)` probing, explicit zero-setting on all three axes, post-zero confirmation, target 0.0 rad with positive `PVEL`, and a 2 deg movement abort | Implemented, A17 |
| **C** | 2026-12-15 13:33 | Zero-setting succeeded. Holding was initially good, then **Yaw developed a growing oscillation after about 16 s** | **ABORTED** by the 2 deg guard. Operator-reported |
| **D** | 2026-12-15 | Pitch and Yaw motor gains retuned in the CubeMars utility. **Several values changed at once** | see A18.2 |
| **E** | 2026-12-15 16:59 | All three axes held the zero reference for about 53.4 s of RUN | **PASSED.** A18.3 |

> **The fourth-motor correction still stands and is not affected by any of this.** The 2026-12-07
> single-motor bench work used a **separate fourth GL60 II that is not in the gimbal**, carrying CAN id
> `0x01` by coincidence of addressing. See A15.4 and the bench table.

**A18.2 The successful gain combination. RECORD FOR REPRODUCTION.**

Motor-side CubeMars utility settings, **not FC parameters**. These are what stage E ran with.

| Setting | Roll | Pitch | Yaw |
|---|---|---|---|
| Speed KP | 0.004 | **0.010** | **0.010** |
| Speed KI | 0.004 | **0.003** | **0.003** |
| Position KP | 53.6 | **8.04** | **8.04** |
| Position KI | 0 | 0 | 0 |
| Damping Factor | 4 | **10** | **10** |

Stage C, which oscillated, used Pitch `0.008 / 0.004 / 26.8 / 0 / 4` and Yaw `0.006 / 0.004 / 13.4 / 0
/ 4`. **Roll was not touched between C and E.** Damping Factor 10 is the utility maximum, per the
operator.

> **THIS IS AN EMPIRICALLY SUCCESSFUL COMBINATION, NOT A DIAGNOSIS.** Four values changed per axis
> simultaneously - two speed gains, the position gain and the damping factor. **Nothing here shows
> that raising the Damping Factor alone fixed the oscillation**, and no single-variable test was run.
> Position KP in particular fell by 3.3x on Pitch and 1.7x on Yaw, which is at least as plausible a
> cause. These settings live only in the drives' own non-volatile memory: **the FC cannot read them
> back, and no log records them.** Losing them means re-tuning from scratch.

**A18.3 Stage E, verified independently from the log.**

| | Roll | Pitch | Yaw |
|---|---|---|---|
| Samples (`Val=1`, post-zero) | 2722 | 2722 | 2722 |
| Max abs position error (deg) | 0.040913 | **0.049314** | 0.045113 |
| Position mean (deg) | -0.000720 | -0.001402 | -0.000968 |
| Position std (deg) | 0.011593 | 0.011685 | 0.011034 |
| Max abs reported velocity (deg/s) | 8.353 | 6.758 | 6.338 |
| Max abs reported torque (N.m) | 0.002442 | 0.007326 | 0.007326 |
| `GHLD.MxD` worst over 10 RUN windows (deg) | 0.04091 | 0.04931 | 0.04511 |

`GIMB.Cmd` was **exactly 0.0 on all 8166 samples**, with no step at HOLD -> RUN. `Stat` was `0x1` on
every sample on every axis. The log ends at 67.604 s with `GIMB.St = 3` (RUN).

**Zero-setting worked on the first try and on the first frame.** Roll was confirmed from frame 11
against a baseline of 10; Pitch and Yaw from frame 10 against 9. The 1000 ms confirmation window was
never needed - but **the post-acceptance baseline correction was exercised**, because the confirming
frame is the very next one after acceptance, which is exactly the frame the original pre-queue
baseline would have mis-attributed.

| Axis | Pre-zero | Post-zero |
|---|---|---|
| Roll | +3.38 deg | -0.001 deg |
| Pitch | -4.45 deg | -0.001 deg |
| Yaw | +4.20 deg | -0.001 deg |

**A18.4 A quantisation cross-check, computed here and not reported by the operator.**

Every reported value is an **exact half-integer multiple of its own decode LSB** - 10 of 10. That is a
strong independent check that these are genuine decoded CAN frames rather than transcription.

| Channel | LSB | Stage E peak | In counts |
|---|---|---|---|
| Position, 16-bit over +/-`PMAX` 1.2 | 0.0020983 deg | 0.049314 deg | 23.5 |
| Post-zero residual | same | 0.001 deg | **0.5** |
| Velocity, 12-bit over +/-`VMAX` 3.0 | 0.0839499 deg/s | 8.353 deg/s | 99.5 |
| Torque, 12-bit over +/-`TMAX` 10 | 0.0048840 N.m | 0.007326 N.m | **1.5** |

> **The torque channel is at its floor and says almost nothing quantitative.** Peak effort was 0.5 to
> 1.5 counts. What it does say is the one thing that matters: at the 2026-12-14 stall the same channel
> read **99.5 counts** (0.486 N.m). A 66x to 200x difference is unambiguous even at this resolution.
> **This is not a measurement of holding torque and not a verification of any torque limiter** -
> GIMBAL-006 is untouched by it.

**A18.5 What stage E does NOT establish.**

- **Shutdown and DISABLE were not exercised.** The log ends in RUN. The DISABLE path was verified in
  **stage C instead**, where the 2 deg guard fired, FAULT followed, and all three axes reported
  disabled about 10 ms later - operator-reported, and recorded separately on purpose.
- **0.05 deg is an observation, not a requirement.** It is not an acceptance threshold, and it is not
  SAR pointing accuracy: it is deviation from a local zero that was set 13 s earlier by the drives
  themselves, with no mechanical reference behind it. GIMBAL-007 is unaffected.
- **`PVEL` is not a guaranteed shaft-speed limit.** Reported velocity peaked at 8.353 deg/s against
  `PVEL` 5.0 - 1.67x - on a stationary axis. Consistent with A13: the drive's real limiter is
  `SpeedLimit = 53.47`, and `VMAX` is a feedback encoding range.
- **Nothing was loaded, commanded to move, or flown.** This is a stationary hold at a single point.

**A18.6 Yaw communication, still unresolved and now better characterised.**

Totals over the ten completed 5000 ms RUN windows, recomputed from `GHLD`:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| TX / RX | 5000 / 4952 | 5000 / 4909 | 5000 / **4465** |
| RX rate (Hz) | 99.04 | 98.18 | **89.30** |
| Late / Uns | 46 / 48 | 91 / 91 | **534 / 535** |
| Max Gap (ms) | 20.056 | 20.208 | **100.001** |
| Max Age (ms) | 11 | 11 | **90** |
| TxF | 0 | 0 | 0 |

**A finding not in the operator's report: Yaw's communication is worst at startup, not in RUN.** In the
initial HOLD window Yaw returned **73 of 101** answers - 72 Hz, with 28 unanswered in one second -
against the 89.30 Hz it averaged across RUN. Roll and Pitch returned 100 and 99.

Per the existing `GHLD` field definitions, `Late` is *"an upper bound on losses, not a loss count"* and
`Uns` is TX - RX at the window's close. **TX - RX is not proven frame loss** without establishing the
command-response relationship. A 100.001 ms gap is ten consecutive command periods at 100 Hz.

> **Yaw held perfectly well despite this.** Max abs error 0.045113 deg, between Roll's 0.040913 and
> Pitch's 0.049314. **Do not attribute the stage C oscillation to CAN timing** - stage E has the same
> timing behaviour and does not oscillate. Yaw communication stays a separate, open issue.

**A18.7 SAR ICD 14.7 `ATT_FRESH` <= 40 ms: still UNVERIFIED, and now with a number worth watching.**

Yaw's `GHLD.Age` reached **90 ms**, and `GIMB.Age` reached 80 ms. Both sit comfortably inside the
driver's own `FB_TIMEOUT_MS` of 500 - **the driver is healthy and correctly reports it so.**

> **These are four different quantities and must not be conflated:** feedback inter-arrival **Gap**
> (100.001 ms), FC-side feedback **Age** (90 ms), wire latency (**never measured**), and end-to-end SAR
> attitude source freshness (**ATT_FRESH, never measured**). Whether gimbal feedback age even enters
> the `ATT_FRESH` chain **has not been established**. If it does, 90 ms already exceeds the entire
> 40 ms budget by 2.25x on its own. **That conditional is the open question, not a finding.**

**A18.8 A configuration-management defect found during this review.**

The firmware printed `PNU_OFP V5.1.31 (3f8a4422)`, and `3f8a442208` is the current HEAD. **The binary
is not reproducible from that commit.** HEAD contains only documentation; the entire `GZRO` feature is
uncommitted - 523 insertions across five source files at the time of writing.

The log proves it rather than merely suggesting it: the message `C2 zero roll sent, base f10` exists
**only in the corrected implementation**, the one that moved the confirmation baseline after transmit
acceptance. **Both 2026-12-15 runs therefore executed code that no commit contains.** See the status
row: a clean baseline commit is the first thing that should happen next.

#### A19. GZRO test coverage, and why most of it belongs in SITL, 2026-12-15

**A19.1 A harness limit decides the split, not a preference.**

`zero_diag_run()`, `zero_diag_watch()` and `zero_diag_send()` call `GCS_SEND_TEXT` on **every
branch**. `GCS::_singleton` is `nullptr` in a gtest binary, so calling any of them **segfaults** - the
limit is recorded at the top of `test_pnugimbal_backend.cpp` and predates this feature. They are also
`private`, so derivation does not reach them either.

> **This is a testability observation, not a defect, and nothing was changed to work around it.** The
> implementation that passed on hardware is committed at `4610d97110` and was not refactored. Making
> the sequence unit-testable would mean extracting pure decision helpers from it - a change to
> hardware-tested code, which needs approval first.

**A19.2 What the existing suite already proved, so no new test was written.**

Three of the properties worth having were **already covered before this feature existed**, and those
tests continuing to pass is the evidence that `GZRO` did not disturb them:

| Property | Covered by |
|---|---|
| **No speed limit can open before every axis confirms** - because the zero phase runs in ALIGN and ALIGN cannot command motion | `MotionIsAllowedInHoldAndInNoNewStateBesides`, which checks `allow_motion()` across all nine states |
| **No motion command after an abort** - FAULT transmits only what is pending, then nothing | the same test, plus `allow_transmit()` |
| **The production zero lockout is untouched** - `zero_allowed()` still refuses everywhere, commissioning FAULT included | the pre-existing `zero_allowed()` tests, which `zero_diag_send()` bypasses from one call site rather than relaxing |

**A19.3 What was added. Two tests, in `PNUGimbalGzro`.**

| Test | What it establishes |
|---|---|
| `Z1_DefaultsAreOff` | `GZRO`, `GRUN` and `GCMI` all default to 0, so a production build cannot wander into C2-A |
| `Z5_HoldSeedsFromFeedbackWhenGzroOff` | **`GZRO = 0` preserves the previous behaviour**: the hold still seeds its target from the measured angle, and the 0.0 rad target is reachable only through the zero path |

**A19.4 Regression results, 2026-12-15.**

| Suite | Result |
|---|---|
| `test_pnugimbal_backend` | **59 passed** (57 before, +2) |
| `test_fake_gimbal.py` after the A19.7 enhancement | **38 defined, 32 ACTUALLY RUN** - see the correction below |
| `test_pnugimbal_cubemars` | **10 passed** |
| `test_pnusar_benchdebug` / `_nav` / `_tx` | **2 / 12 / 14 passed** |
| `test_pmu_model.py`, `test_fake_pmu.py`, `test_fake_sar.py`, `test_mav_tap.py` | **17 / 47 / 29 / 15 passed** |
| CubeOrangePlus build | passes, 211408 bytes flash free |

**A19.4a CORRECTION, 2026-12-15, found during the C2-B stage 1 work.**

**The 38 was wrong, and so was the 243 total that replaced the original 237.**

The six tests A19.7 added were appended to `test_fake_gimbal.py` BELOW its
`if __name__ == '__main__':` block. That block collects tests by iterating `globals()`, so it only
ever saw the names defined above it. **The six were defined, were never collected, and had never
executed once** - including when A19.4 recorded them as passing.

> **This was a false pass in the record.** 38 was the number of `def test_` lines; 32 was the number
> the runner executed.

The record now reads, precisely:

| | |
|---|---|
| The six tests | **existed, and were not collected by the execution path in use** |
| **The previous ACTUAL total** | **237** - what the suites really ran on that date |
| The previously reported **243** | **incorrect for the execution that took place**, because six of the tests it counted did not run |
| The six, now | **actually execute and pass** |
| **The corrected EXISTING count** | **243** |
| With the **16** new stage 1 C++ tests | **259** |

> **The six are NOT retroactively described as having passed during P3.** They did not run then. They
> run now, and that is a different statement about a different execution.

The collector now sits at the end of the file. **The independently executed SITL evidence is
unaffected**: A19.5's S6 to S9 results came from SITL runs against the real firmware, not from these
unit tests, and they stand on their own.

---

**237 tests actually executed on this date, all passing. No regression.** C++ 97
(59 + 10 + 2 + 12 + 14), Python 140 (32 + 17 + 47 + 29 + 15).

> **This figure was briefly restated as 243 and that restatement was wrong for this execution.** 243
> counts the six `test_fake_gimbal.py` tests described in A19.7, which were defined but **not
> collected by the runner in use on this date and therefore did not run**. See A19.4a. The collector
> was fixed during the C2-B stage 1 work; **243 is the corrected count of the existing suites, and
> it describes a later execution, not this one.**

**A19.5 The SITL cases. EXECUTED 2026-12-15.**

`vcan0` was created by the operator; `fake_gimbal.py` gained an **opt-in** post-zero reporting bias
(A19.7) so the confirmation window could be exercised. Firmware under test is the baseline commit
`4610d97110`, **unmodified**. Evidence is GCS statustext, the `GHLD` DataFlash records, and a
frame-level capture of `vcan0`.

| # | Case | Result | Observed |
|---|---|---|---|
| S1 | `GZRO = 0` leaves the shipped path unchanged | **PASS** | **0** zero universals on the bus; `ALIGN -> HOLD (seeded from fresh measurement)` |
| S2 | `GZRO = 1, GRUN = 0` refuses the backend | **PASS** | `PNU_GZRO needs PNU_GRUN = 1` |
| S3 | No zeroing while armed | **NOT RUN** | **attempted 2026-12-15 and refused by the vehicle**: `MAV_CMD_COMPONENT_ARM_DISARM` returned result 4 (FAILED) and the GCS reported `PreArm: Mount: not healthy`, which `ARMING_CHECK = 0` did not suppress. **The condition under test blocks arming outright**, so the armed branch is unreachable from a C2-A session. See A19.9 |
| S4 | **No positive speed limit before all three confirm** | **PASS, re-established in the strong form** | the first capture showed only that frames *before the zero* carried `v_des = 0.0`, which is the weaker claim. **Re-captured with per-axis feedback decoding**: the limit opens 596 us after the last of three post-zero answers and one command tick after a `v_des = 0.0` tick. Full ordering in A19.8 |
| S5 | Baseline taken after transmission acceptance | **PASS** | `zero roll sent, base f132` then `post -0.001 deg f133` - confirmation came from a strictly later frame |
| S6 | **A first out-of-tolerance sample is not an immediate failure** | **PASS** | first post-zero sample **`0.999 deg`**, outside the 0.5 deg tolerance. **No abort** |
| S7 | The window accepts a later valid sample | **PASS** | same run: `confirmed -0.001 deg`, then `all 3 axes zero-confirmed`, `ALIGN -> HOLD`. **Before the correction this run would have faulted at the first sample** |
| S8 | Confirmation timeout produces FAULT | **PASS** | held at `0.999 deg` throughout; `zero roll FAILED at 0.999 deg`, `ALIGN -> FAULT (zero confirmation timeout)`. **HOLD was never entered, so no speed limit ever opened** |
| S9 | A confirmed axis tolerates a small later offset | **PASS** | confirmed at `-0.001`, then a persistent `+0.19 deg`. No abort, no re-zero, no FAULT across three RUN windows |
| S10 | Movement abort active in HOLD **and** in RUN | **PASS, both** | RUN: `C2 roll moved 4.92 deg`, `RUN -> FAULT`. HOLD: `C2 pitch moved 3.98 deg`, `HOLD -> FAULT`. **Both stimuli were instantaneous teleports, so neither value measures the threshold** - they are the size of the injected step. A staircase ramp measured it properly: see A19.8 |
| S11 | The movement reference is not reset at window boundaries | **PASS** | S9's `GHLD.MxD` for Roll reads **0.1983 in the HOLD window and in all three RUN windows**. A re-seeded reference would have dropped it to about 0 |
| S12 | A pending zero is dropped by an all-axis disable | **NOT RUN** | the queue-to-transmit window measured **6 ms** (`zero req` 997.000, `zero sent` 997.006) and SITL offers no hook inside it. **Weak supporting evidence only**: no `SET_ZERO` follows a `DISABLE` in any run, including S8 and S10. Feasibility of closing it assessed in A19.9 |
| S13 | No automatic retry within one boot | **PASS** | exactly **one** `SET_ZERO` per axis id across the whole capture: `0x101`, `0x102`, `0x103` - one each |
| S14 | HOLD target is 0.0 rad, HOLD -> RUN has no discontinuity | **PASS** | `p_des` was **exactly 0.000000000 on all 6077 Pos-Vel frames**, min equal to max, across the transition |
| S15 | Mount commands refused for the whole session | **PASS** | `C2 bench mode, roll target refused` at tick 1 and still at tick 1501 |
| S16 | C1 and `GRUN = 0` paths unaffected | **PASS** | C1 commissioning runs normally, **0** zero universals sent |

**14 PASS, 0 FAIL, 2 NOT RUN. The matrix is NOT fully verified** and must not be described as such.
S3 and S12 are assessed in A19.9; **S3's status changed on re-examination** - it is not merely
unattempted, it is unreachable, because C2-A's own unhealthy report blocks arming.

> **S6, S7 and S8 are the ones that matter most**, because they are regression tests for the
> confirmation-window correction made on 2026-12-14 before the hardware run. In the pre-correction
> code S6's `0.999 deg` first sample would have aborted the session immediately. **No defect was
> found in the production code, and none of it was changed.**

**A19.6 Three distinctions the SITL cases must not blur.**

**Software queue acceptance** (`queue_zero()` sets a pending bit), **CAN transmission** (the axis
pending bit clears only after `send_frame()` takes the frame), and **motor execution** (the drive acts
on it, which nothing on the FC can observe directly) are three different events. The implementation
already treats the second as the baseline and refuses to treat it as the third - that is why
confirmation is a window. **A SITL case that asserts on the wrong one of the three proves nothing.**

**A19.7 The fake-gimbal enhancement. OPT-IN, DEFAULT OFF.**

`set_zero()` makes the reported angle exactly 0 on the very next frame, so the window never had to
wait and the out-of-tolerance branches were unreachable. `GimbalAxis` gained three knobs - `--zero-
bias-deg`, `--zero-bias-frames`, `--post-zero-bias-deg` - applied in a **new** `reported_tx_rad()`.

> **The bias is applied on the wire only, never in `reported_rad()`.** The control loop keeps reading
> the true angle, so switching it on simulates a drive that **reports** something other than where it
> is - not one that moves. Biasing the control reference instead would have made the simulated shaft
> chase the bias, and the test would have been measuring the fake rather than the firmware.

With all three at their defaults `reported_tx_rad() == reported_rad()` and nothing behaves
differently - the 32 pre-existing `test_fake_gimbal.py` tests pass untouched, and **6 new ones** check
exactly that, plus each of the four required behaviours.

**A19.8 S4 and S10 re-examined. Two results were weaker than first reported.**

**S4 as first captured proved the wrong thing.** "Every Pos-Vel frame *before* the last `SET_ZERO`
carried `v_des = 0.0`" is nearly tautological - the limit had no reason to be open yet. The
requirement is stronger: **no positive speed limit until all three axes have confirmed using
post-zero feedback.** The first capture could not establish it, because all three drives answer on
one arbitration id (`_master_id`) with the axis in **D0's low nibble**, and the capture discarded the
payload. Every answer logged as an anonymous `id=0x000`.

Re-captured with the nibble decoded, on one epoch clock:

| Epoch | Event |
|---|---|
| `...996.995273 / .995295 / .995300` | `SET_ZERO` to roll, then pitch, then yaw |
| `...997.001573 / .001596 / .001601` | Pos-Vel to all three, **`v_des = +0.000000`** - limit still shut |
| `...997.014457 / .014483 / .014489` | **feedback from roll, pitch and yaw**, status `0x1` - the post-zero answers |
| `...997.015085 / .015099 / .015105` | Pos-Vel to all three, **`v_des = +0.087266`** - the limit opens |

**The limit opened 596 us after the last of the three post-zero answers**, 19.8 ms after the last
`SET_ZERO`, and on the command tick immediately following a tick that still carried zero. Exactly one
round of feedback from all three axes sits between the zero and the open. The frame counters agree
and are clock-independent: `base f133` at transmission acceptance, `post f134` at confirmation.

> **The statustext timestamps cannot be used for sub-tick ordering.** They are stamped when the GCS
> relay receives them: the `zero confirmed` lines read `...997.019`, *after* the `...997.015` frame
> they logically precede. The bus capture is the authority for frame order; statustext is not.

**S10's two headline numbers measure the stimulus, not the threshold.** `pos AXIS DEG` teleports -
`axis.pos_rad = radians(...)`, `vel_rads = 0`. The axis never passed through 2 deg; it appeared
beyond it. So `4.92` and `3.98` are the size of the injected step as first seen, short of the
commanded 5.00 and 4.00 only because the model had begun driving back at PVEL 5 deg/s - 0.08 deg is
16 ms of return, 0.02 deg is 4 ms, both about one 20 ms feedback interval.

A staircase ramp measures the threshold properly. Roll frozen, then stepped:

| Step | Held | Result |
|---|---|---|
| 0.5, 1.0, 1.5, 1.8 deg | ~600 ms each | no abort |
| **1.95 deg** | **606 ms** | **no abort** - below 2.0, correctly tolerated |
| **2.05 deg** | **15 ms** | **`C2 roll moved 2.05 deg, aborting`, `RUN -> FAULT`** |

**The threshold is sharp at 2.0 deg and detection costs under one feedback interval.** The reported
figure is the true displacement, with no accumulated overshoot.

Disable timing, from the bus rather than from statustext: in the HOLD case the fake received all
three `DISABLE` universals in the **same millisecond** as the abort; in the RUN case it received them
**6 ms before** the abort statustext was even relayed.

**A19.9 S3 and S12 cannot be closed by test infrastructure alone.**

**S3 is unreachable, not merely unattempted.** Arming was attempted on 2026-12-15 against a live C2-A
session: `MAV_CMD_COMPONENT_ARM_DISARM` returned **result 4, FAILED**, with `PreArm: Mount: not
healthy`, and `ARMING_CHECK = 0` did not suppress it. **C2-A reports the mount unhealthy for its
whole life, so the vehicle cannot be armed while the condition under test holds.** That is a stronger
protection than the check itself, and it is why the check is unreachable: the armed branch of
`zero_diag_send()` is defence in depth behind a gate that already refuses. Reaching it would need the
mount made to report healthy, which is a production change and would remove the outer protection to
test the inner one.

**S12's observable is private.** `queue_zero()` and `queue_enable()` are **protected** and touch no
GCS, so a test subclass can call them - the harness limit that blocks most of A19.3 does not apply
here. But `_pending` is **private**, and `axis_pending()`, though protected, returns only "something
is queued on this axis"; it cannot tell a surviving `PENDING_ZERO` from the `PENDING_DISABLE` that
replaced it. Distinguishing them needs the transmit path, which needs a CAN driver. **Closing S12
would require either a production accessor or friend declaration, or a CAN-level harness** - and a
production change to prove a production fix is the wrong trade for a one-line defensive mask.

A SITL route exists but is probabilistic: the fake would need a `--fault-at-ms` option, and because
the zero is queued at a repeatable moment after boot, roughly 20 to 30 boots with jittered injection
would be expected to land one fault inside the measured **6 ms** window. That is honest test
infrastructure with no production change, and it is **proposed, not done**.

> **Both remain open, and the matrix must not be called fully verified.** The `PENDING_ZERO` mask in
> `queue_enable()` is to this day supported only by code review and by the negative observation that
> no `SET_ZERO` follows a `DISABLE` in any run.

### A20 - P4 hardware verification, 2026-12-15. SEVEN RUNS, ALL PASSED

> **Provenance.** Hardware logs externally analyzed by ChatGPT; extracted results provided by the
> operator. Original BIN files were not supplied to Claude for this review.
>
> **Everything in A20 is operator-supplied.** No BIN file was read here and none was requested. What
> *was* done locally is arithmetic on the supplied figures (A20.9) and a Git check of the reported
> githash (A20.1). Neither is a reprocessing of the logs, and nothing below should be read as one.

**A20.1 Firmware identity - and the traceability defect of A18.8 is CLOSED for P4.**

All seven P4 logs stamp githash **`0b2dcbd8`**. That resolves to commit `0b2dcbd8d5`, and
**its production source is identical to the hardware-tested baseline `4610d97110`** - checked with
`git diff --name-only 4610d97110..0b2dcbd8`, which lists ten files, **none of them production
source**: documentation, SITL tooling, and `libraries/AP_PNUGimbal/tests/`.

| | 2026-12-15 16:59 (A18) | **P4 (A20)** |
|---|---|---|
| Stamped githash | `3f8a4422` | **`0b2dcbd8`** |
| Did that commit contain the feature under test? | **No - zero `GZRO` occurrences** | **Yes** |
| Binary reconstructible from the stamp? | **No** | **Yes** |

> **This is the single biggest evidentiary improvement in P4.** A18.8 recorded that the firmware which
> passed on 2026-12-15 stamped a commit holding only documentation, so the tested binary could not be
> rebuilt from its own hash. The P4 firmware can be. **What is still not evidenced** is the SHA-256 of
> the `.apj` actually uploaded - the procedure asked for it and it was not supplied - so the chain is
> githash-complete but not upload-complete.

Board CubeOrangePlus, `PNU_OFP V5.1.31`, motor gains **unchanged** from the set recorded in
`Tools/pnu/motor_config/`. **No further tuning was performed.**

**A20.2 `MNT1_TYPE` was 0 on every hardware run. A claimed discrepancy was my error.**

An earlier draft of this section stated that P4 ran with `MNT1_TYPE = 0` while the 2026-12-15 16:59
run used `MNT1_TYPE = 15`, and called the two sessions configuration-different. **That was wrong.**
Re-read from the original `PARM` records, `MNT1_TYPE = 0` in **all three** hardware logs:
`2026-12-15 13-33-37.bin`, `2026-12-15 16-59-05.bin` and `2026-12-15 19-06-22.bin`.

> **Where the 15 came from.** `Tools/pnu/sitl_can/run_all3.sh:215` writes `MNT1_TYPE 15` into the
> **SITL** parameter file. It was read off the simulation harness and attributed to hardware. The
> correct value was already in `fc_parameters.txt` in the preserved-artifact directory, extracted
> from the 16:59 log's own `PARM` records - **the contradicting evidence was in hand and not
> consulted.** Corrected 2026-12-15 on the operator's re-read of the originals.

**So the hardware sessions are consistent with each other**, and no configuration difference needs
explaining. `CAN_P1_BITRATE 1000000` is recorded for the first time.

> **One consequence survives the correction, and it matters.** With `MNT1_TYPE = 0` there is no mount
> frontend on **any** hardware run, so no mount target is ever generated and **the bench-mode
> target-refusal path has never been exercised on hardware.** SITL case S15 is its only evidence -
> `C2 bench mode, roll target refused` at tick 1 and still at tick 1501, under `MNT1_TYPE 15`.
> **Keep the two apart: S15 is a SITL result, and the stationary hardware tests say nothing about
> target refusal because they never presented a target to refuse.**

**A20.3 The seven runs. ACTUAL RUN durations, measured from `HOLD -> RUN`.**

| # | Log (reference only, not supplied) | **RUN duration** |
|---|---|---|
| 1 | `2026-12-15 18-52-31.bin` | 78.27 s |
| 2 | `2026-12-15 18-54-58.bin` | 69.97 s |
| 3 | `2026-12-15 18-58-12.bin` | **58.66 s** |
| 4 | `2026-12-15 18-59-43.bin` | 82.50 s |
| 5 | `2026-12-15 19-01-44.bin` | 72.33 s |
| 6 | `2026-12-15 19-04-08.bin` | 76.28 s |
| 7 | `2026-12-15 19-06-22.bin` | **1812.16 s** |

**Total RUN: 2250.17 s (37 min 30 s).** Four repeats exceeded 70 s, one was about 70 s, and
**one (test 3) was 58.66 s, short of the 70 s the procedure specified**.

> **Run 7 is ONE run, not three.** P4.2 and P4.3 were consolidated: its first 600 s *represent* P4.2
> and its first 1800 s *represent* P4.3. **Those intervals must never be counted as independent
> hardware runs.** The campaign is seven runs, of which one is long.

All seven completed startup verification, confirmed zero on all three axes, entered HOLD then RUN
normally, held station, and **ended with their last valid records still in RUN**, with no unexpected
FAULT and no movement abort.

**A20.4 Different initial positions - 21 of 21 zero confirmations succeeded.**

Pre-zero reported position, degrees relative to the previously reported origin:

| # | Roll | Pitch | Yaw |
|---|---|---|---|
| 1 | -0.00 | 0.02 | 0.01 |
| 2 | **8.30** | 0.14 | **5.35** |
| 3 | -0.00 | -0.00 | -0.00 |
| 4 | -0.01 | 0.07 | 0.01 |
| 5 | -0.04 | 0.07 | -0.00 |
| 6 | **12.68** | **-0.98** | **-4.94** |
| 7 | -0.02 | 0.11 | -0.00 |

Post-zero confirmation was **-0.001 deg on every axis except test 1 Yaw at -0.022 deg**, all well
inside the 0.5 deg tolerance. Runs 2 and 6 started from genuinely displaced positions - up to
**12.68 deg** on Roll - and zeroed and held exactly as the undisplaced runs did.

> **What this does and does not show.** It demonstrates **reproducible establishment of a LOCAL zero
> and stationary holding from the initial positions actually tested.** It does **not** validate the
> mechanical centre, any absolute pointing reference, or the full mechanical travel envelope. The
> origin remains wherever the payload happened to rest - `GIMBAL-007` is untouched by this.

**A20.5 Six repeated runs: position holding.**

Maximum absolute deviation, GIMB and GHLD combined (degrees):

| # | Roll | Pitch | Yaw |
|---|---|---|---|
| 1 | 0.040913 | 0.049314 | 0.045113 |
| 2 | 0.040913 | 0.049314 | 0.043010 |
| 3 | 0.040913 | 0.026228 | 0.043010 |
| 4 | 0.040913 | 0.049314 | 0.043010 |
| 5 | 0.040913 | 0.049314 | 0.043010 |
| 6 | 0.040913 | 0.049314 | 0.045113 |

Aggregate over **66,623** valid HOLD/RUN GIMB records: position std 0.011402 / 0.012315 / 0.010952
deg and RMS 0.011462 / 0.012372 / 0.010986 deg for Roll / Pitch / Yaw.

**`GIMB.Cmd` was exactly 0.0 deg on every record. `Stat` was `0x1` on every valid HOLD/RUN record.
No growing oscillation envelope.** The repeat-to-repeat spread is at or below one position LSB.

**A20.6 The continuous run: 1812.16 s.**

| Boot-relative | Event |
|---|---|
| 12.411 s | `STANDBY -> INIT` |
| 13.029 s | all axes VERIFIED; `INIT -> ALIGN` |
| 13.049 s | Zero Setting requested |
| **13.061 s** | **zero transmission acceptance recorded** |
| 13.069 s | all axes zero-confirmed; `ALIGN -> HOLD` |
| **14.070 s** | **`HOLD -> RUN`** |
| 1826.229 s | last valid GIMB sample, **still in RUN** |

**271,977** valid HOLD/RUN GIMB records, 90,659 per axis. `Cmd` exactly 0.0 and `Stat` `0x1`
throughout; no unexpected FAULT, no movement abort.

| | Roll | Pitch | Yaw |
|---|---|---|---|
| GIMB min / max position | -0.040913 / 0.038823 | -0.049314 / 0.047210 | **-0.066096** / 0.063999 |
| GIMB max abs error | 0.040913 | 0.049314 | **0.066096** |
| **GHLD max abs `MxD`** | **0.059805** | 0.049314 | **0.066096** |
| Position mean | -0.001057 | -0.001085 | -0.001081 |
| Position std / RMS | 0.012670 / 0.012713 | 0.011587 / 0.011637 | 0.010501 / 0.010557 |

Peak reported velocity 11.879 / 10.284 / 7.597 deg/s; peak reported torque 0.012210 / 0.007326 /
0.002442 N.m.

> **`GHLD.MxD` earned its place.** Roll's 0.059805 deg peak **was not visible in the ~50 Hz GIMB
> position record**, whose Roll maximum was 0.040913 deg. Per-feedback maximum tracking caught an
> excursion that periodic logging missed - a 46 % underestimate had GIMB been the only source. **Any
> future analysis that uses GIMB alone will understate peak excursion.**

> **Two things the reported numbers are not.** Reported torque is the drive's own figure, **not an
> independently measured physical torque** (`GIMBAL-006`). And `PVEL` is a commanded limit, **not a
> guaranteed physical speed bound** - the 11.879 deg/s Roll peak is 2.4x the 5.0 deg/s `PVEL`. That
> peak cannot be real sustained motion, since position never left +/-0.066 deg; one position LSB
> differentiated over about 0.18 ms yields 11.9 deg/s, so it is consistent with quantisation noise in
> the drive's velocity estimate. **Consistent with, not proven to be** - it is unexplained, and it is
> the one number in A20 that would be worth a direct answer from the vendor.

**A20.7 Long-duration stability: flat, with Yaw improving.**

Position RMS by five-minute RUN interval (deg):

| Interval | Roll | Pitch | Yaw |
|---|---|---|---|
| 0-5 min | 0.012269 | 0.011615 | 0.011200 |
| 5-10 | 0.012763 | 0.011495 | 0.011819 |
| 10-15 | 0.012838 | 0.011581 | 0.010729 |
| 15-20 | 0.012754 | 0.011647 | 0.009917 |
| 20-25 | 0.012751 | 0.011780 | 0.009849 |
| 25-30 | 0.012874 | 0.011694 | **0.009674** |

Maximum absolute `GHLD.MxD` in the same intervals stays at 0.040913 / 0.049314 / 0.045113 but for
Roll's single 0.059805 excursion in 15-20 min and Yaw's 0.066096 in 5-10 min.

**No growing displacement envelope and no sustained torque ramp.** The 2026-12-14 failure signature -
torque climbing while position does not move - **did not appear**. The previously observed divergent
Yaw oscillation **did not recur**, and Yaw RMS *fell* over the run, from 0.011200 to 0.009674.

All three axes stayed **within 0.07 deg of the local zero** for the whole recorded run, on the
available GIMB and GHLD observations.

> **0.07 deg is not a requirement, and neither is 0.05 deg.** Both are observations from this bench,
> this payload and this support. Neither has been justified as an acceptance threshold, and the
> earlier 0.049314 deg figure must not be back-fitted into one either.

**A20.8 CAN communication. Yaw is still the outlier.**

Six repeats, 84 completed five-second RUN windows, 420.011 s:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| TX / RX | 42001 / 41698 | 42001 / 41321 | 42001 / **38575** |
| RX rate | 99.28 Hz | 98.38 Hz | **91.84 Hz** |
| Max Gap / Age | 20.920 ms / 11 ms | 20.908 ms / 11 ms | **110.009 ms / 100 ms** |
| Late / Uns / TxF | 302 / 303 / 0 | 682 / 680 / 0 | **3425 / 3426** / 0 |

Continuous run, 362 windows, 1810 s:

| | Roll | Pitch | Yaw |
|---|---|---|---|
| TX / RX | 181000 / 179212 | 181000 / 178467 | 181000 / **162508** |
| RX rate | 99.01 Hz | 98.60 Hz | **89.78 Hz** |
| Max Gap / Age | 21.040 ms / 11 ms | 21.006 ms / 11 ms | **70.699 ms / 60 ms** |
| Late / Uns / TxF | 1785 / 1788 / 0 | 2527 / 2533 / 0 | **18460 / 18492** / 0 |

Yaw specifics: **180 of 362** GHLD windows had Gap > 40 ms; **9 of 362** had Age > 40 ms; **5 of
90609** RUN GIMB samples had Age > 40 ms.

Combined across all seven runs, 446 windows, 2230.011 s: RX rate 99.06 / 98.56 / **90.17** Hz, max
Gap 21.040 / 21.006 / **110.009** ms, **TxF 0 on every axis**, and 669,003 FC-side position-command
submissions with **zero reported TX failures in completed GHLD windows**.

> **Those three counts describe three different measurement methods** - per-window Gap, per-window
> Age, and per-sample Age - and none is an exhaustive measurement of continuous-time freshness
> violation. **Gap, sampled Age, wire latency and end-to-end SAR attitude freshness remain four
> distinct quantities.** And **TX minus RX is not a proven per-command packet loss count**: it is the
> difference between two counters whose exact semantics have not been established.
>
> **SAR ICD 14.7 `ATT_FRESH` <= 40 ms remains NOT VERIFIED.** Yaw's 110.009 ms worst Gap and 100 ms
> worst Age are the relevant numbers, and they are far outside it. See A18.7 and `GIMBAL-001`.

**A20.9 Internal consistency of the supplied figures. CHECKED LOCALLY, AND IT HOLDS.**

Arithmetic on the numbers in A20, performed here. **This is not a reprocessing of the logs** - it
tests whether the supplied values are mutually consistent and correctly decoded.

- **All 16 distinct physical values are exact half-integer multiples of their quantisation step.**
  Position LSB 0.0020983 deg at `PMAX 1.2`: the ten distinct position figures land on 12.5, 18.5,
  19.5, 20.5, 21.5, 22.5, 23.5, 28.5, 30.5 and 31.5 LSB. Torque LSB 0.0048840 N.m: 0.5, 1.5, 2.5.
  Velocity LSB 0.0839499 deg/s: 90.5, 122.5, 141.5.
- **TX matches an exact 100 Hz**: 2230.011 s x 100 = 223,001, the reported figure to the frame.
- **GIMB counts match an exact 50 Hz**: ~22,200 per axis expected for the repeats against 22,207
  reported; 90,658 expected for the continuous run against 90,659.
- **Durations reconcile**: the six repeats sum to 438.01 s against 420.011 s of completed windows -
  18.00 s in partial windows, 3.00 s per test; the continuous run leaves 2.16 s partial. Total
  2250.17 s against the reported 2250.16 s.
- **Yaw's unanswered count equals its RX shortfall exactly**: 181,000 - 162,508 = 18,492, the
  reported `Uns`.

Every check passes to the LSB and to the frame. **This raises confidence that the figures are
genuine and correctly decoded; it does not independently verify the hardware behaviour**, which
would require the BIN files that were deliberately not supplied.

**A20.10 What P4 establishes, and what it does not.**

**Established, under the recorded bench configuration:** repeatable startup across seven boots;
three-axis zero-setting confirmation, 21 of 21, including from displaced starts; a stable
`HOLD -> RUN` transition; a continuous zero-position command stream with `Cmd` exactly 0.0 on all
338,600 records; six repeated stationary holds; one continuous 1812.16 s hold; and **no recurrence of
the growing oscillation** that failed on 2026-12-14.

**Not established, and not to be implied:**

| Gap | Where it lives |
|---|---|
| S3 and S12 | **still NOT RUN** - A19.9 |
| Normal shutdown from RUN | not implemented, not verified; **all seven logs end in RUN** - `GIMBAL-010` |
| Mechanical centre / absolute reference | `GIMBAL-007` |
| Continuous torque limiting | `GIMBAL-006` |
| Motor temperature, continuous-duty qualification | **the procedure asked for temperature; it was not in the supplied results** |
| Yaw feedback timing | A20.8, A18.6 |
| SAR `ATT_FRESH` | A18.7 |
| Controlled position change, loaded stabilisation | C2-B, not started |
| Absolute SAR pointing accuracy | no method, no external reference |

> **C2-A success is not flight-readiness qualification.** It is a stationary, supported, unloaded
> bench result for a mount that cannot yet be moved under command, cannot be stopped cleanly, and has
> no established mechanical reference.

**A20.11 Deviations from the written procedure.**

| Procedure asked | What happened |
|---|---|
| 5 repetitions | **6** - exceeded |
| 70 s RUN each | five met it; **test 3 was 58.66 s** |
| P4.2 and P4.3 as separate runs | **consolidated into one 1812.16 s run** |
| Record drive temperature | **not supplied** |
| Record the uploaded `.apj` SHA-256 | **not supplied** - githash traceability achieved instead (A20.1) |
| Read back and record the five gains per axis | configuration stated as retained; **a read-back record was not supplied** |

None of these invalidates the holding result. **The temperature gap is the one that matters for
future work**: a 30-minute continuous hold is exactly the run that would have characterised thermal
behaviour, and that opportunity was used without capturing it.

**A20.12 C2-A's protections do NOT carry over to C2-B. `GIMBAL-006` stays open.**

It was suggested during review that the existing 2 deg movement abort plus `TMAX` would be adequate
protection for small, slow C2-B movements. **That is withdrawn. It was wrong on three counts**, and
it is recorded here because it is exactly the kind of reasoning that would authorise powered motion
on protection that does not exist.

| Claimed protection | What it actually is |
|---|---|
| **`TMAX` as a torque limiter** | **a feedback encoding range** in the current Pos-Vel path - it scales the 12-bit torque field. It has **never been verified to limit continuous output torque**. `GIMBAL-006` exists for precisely this |
| **`PVEL` as a speed bound** | a commanded limit, **not a verified physical shaft-speed guarantee**. A20.6's 11.879 deg/s reported peak against `PVEL = 5.0` is unexplained |
| **The 2 deg movement abort** | detects **displacement from a stationary zero reference**. It bounds **travel, not torque** - A17.5 - so a blocked shaft winding up effort without moving is invisible to it. That is the 2026-12-14 Roll and Pitch failure exactly |

**And the abort does not transfer to C2-B even in principle.** C2-A's supervision assumes the
commanded position is constant, so any displacement is unintended by definition. **C2-B intentionally
commands a changing position.** Its supervision must therefore separate *intended* movement from
*unintended* displacement and from *excessive tracking error* - three cases C2-A never had to tell
apart, because it only ever had one.

> **Small commanded angles do not make an unverified torque-protection configuration adequate.** The
> magnitude of the command bounds the intended motion; it bounds nothing about what the drive does
> when the shaft meets an obstruction, and nothing about sustained current into a stalled winding.

**What follows from this, and what does not.** P5 design work, C2-B software design and offline SITL
planning **can proceed in parallel** with the torque-protection investigation. **Authorisation of
powered C2-B hardware movement is a separate decision** and does not follow from design progress.
See `GIMBAL-006`, which **remains OPEN**.

### A22 - C2-B stage 1 implemented: structure, reference validity, target semantics

**2026-12-15. Implemented, built and tested. NOT HARDWARE VERIFIED, and it authorises no movement.**

> **A new build is not hardware verified because the baseline it came from was.** P4 verified
> `4610d97110`'s behaviour on hardware. This build is different code. What is claimed below is unit
> and SITL evidence; nothing here has been run on a drive.

**A22.1 What stage 1 is, and what it deliberately is not.** It implements the state structure, the
session-local reference bookkeeping and the five-quantity target semantics. **It implements no
supervision at all** - no tracking-error check, no unexpected-movement check, no oscillation
detector, no moving-axis freshness bound, and no torque protection. `GIMBAL-006` is untouched.

**A22.2 The fail-closed gate.** `c2b_movement_permitted()` is `static bool ... { return false; }`.

| | |
|---|---|
| Parameter that changes it | **none** |
| Build flag that changes it | **none** |
| Test hook that changes it | **none - deliberately** |
| Therefore `C2B_MOVING` is | **unreachable**, and `run_state_machine()` faults if it is ever entered |

> **The constant IS the protection.** Leaving a movement path callable because its checks are
> "scheduled for stage 2" is how an unsupervised movement reaches hardware. A test-only bypass would
> be the same hole with a different name, so the unit tests drive the bookkeeping helpers directly
> and none of them can make the gate true.

**A22.3 The seven ways movement stays impossible**, each independent of the others:

| | Status |
|---|---|
| `GMOV` defaults to 0 | AP_Param default, unit-tested |
| `GMOV = 1` initiates nothing | SITL: 7908 Pos-Vel commands, **every one `p_des` exactly 0.0** |
| Entering `C2B_READY` initiates nothing | the state commands the target already in force; no entry action |
| Mount targets refused | the existing `_run_probe_enabled` refusal, which `GMOV` requires |
| External movement requests refused | **there is no request path to refuse** - none is implemented |
| Invalid reference blocks C2-B entry | `c2b_ready_allowed()`, tested five ways |
| Arming blocks C2-B entry | same predicate, plus the existing armed abort |

**A22.4 The five quantities, kept apart.** Session-local zero (`_c2b_zero_rad`, immutable), approved
stationary target (`_c2b_hold_rad`), trajectory command (`commanded`), final requested target (stage
2), measured position (**compared, never assigned**).

A completed movement advances the approved target only when **all five** of authorised, arrived,
settled, supervision-clean and feedback-fresh hold, and **the new target is the requested value, not
the measured one** - which keeps the residual visible instead of absorbing it. Stage 1 can never
satisfy the conditions, because no movement can complete.

**A22.5 Reference validity - what the flag does and does not mean.**

`_c2b_ref_valid` says the `GZRO` sequence ran this session and confirmed all three axes against fresh
post-zero feedback. It is established at exactly one call site and revoked from `invalidate_origin()`
so it cannot disagree with the origin state.

> **IT DOES NOT SAY THE PHYSICAL MOTOR REFERENCE IS CORRECT**, and it cannot. The FC has no way to
> tell a valid drive origin from a lost one; a fresh reading in a wrong frame is not stale.
> **`GIMBAL-011` is unaffected by this work.**

Unresolved invalidation scenarios, all recorded under `GIMBAL-011` and none addressed here: a motor
reboot that the FC does not observe, a drive-side reference change with feedback still flowing, and
any wrong-frame reading that is internally consistent. **How validity is established, revoked and
NOT automatically restored is reviewed in A22.8c.**

**A22.6 Parameters.** Two, at **unused indices 37 and 38**; nothing renumbered.

| | Index | Default | Note |
|---|---|---|---|
| `GMOV` | 37 | **0** | requires `GRUN = 1` and `GZRO = 1`, refused at init otherwise |
| `MVENV` | 38 | 2.0 deg | **provisional. NOT mechanical range protection**, and stage 1 enforces it only inside the advance rule, which cannot run |

`MVTERR`, `MVTDWL`, `MVUNEX`, `MVOSC` and `MVAGE` were **not added**, per the stage 1 review.

**A22.7 State numbering.** `C2B_READY = 9` and `C2B_MOVING = 10`, **appended**. Values 0 to 8 are
unchanged and verified by unit test, because `GIMB`'s `St` column logs the raw value and every
hardware log - the seven P4 runs included - depends on them.

**A22.8 Results.**

| | |
|---|---|
| `test_pnugimbal_backend` | **75 passed** (59 before, **+16** for C2-B) |
| All C++ PNU suites | **113 passed**, 0 failed |
| All Python suites | **146 passed**, 0 failed, flake8 clean |
| SITL **M1** (`GMOV = 0`) | **superseded by A22.8a**, which reruns the whole A19 matrix instead. The original wording is withdrawn there |
| SITL **M2** (`GMOV = 1`, `GZRO = 0`) | **PASS.** Backend refused at init, `PNU_GMOV needs PNU_GZRO = 1`, **0 CAN frames transmitted** |
| SITL **M16** (`GMOV = 1`, `GZRO = 1`) | **PASS.** `RUN -> C2B_READY`, reference set, run continued normally |
| SITL no-movement check | **PASS.** 7908 Pos-Vel commands, 0 nonzero, 9 universals (one CLEAR, ENABLE and SET_ZERO per axis) |
| CubeOrangePlus | builds, **1 755 512 used, 210 560 free**. **+848 B against the P3 build** (1 754 664 used, 211 408 free), which is the correct baseline |

**A22.8a The A19 matrix, RERUN against stage 1 with `GMOV = 0`, 2026-12-15.**

> **The earlier M1 claim was loose and is withdrawn.** It said the `GMOV = 0` statustext was
> "identical to `GMOV = 1`", which cannot be true - `GMOV = 1` emits `RUN -> C2B_READY` and two C2-B
> lines. What was actually compared was **the two stage 1 runs with the C2-B lines filtered out and
> all numbers masked**, and the only difference was two extra RUN-window reports from the longer
> run. **That compares stage 1 against stage 1**, which is the wrong axis: it shows `GMOV` changes
> nothing else, and says nothing about stage 1 against the pre-stage-1 baseline.

So the real comparison was run: **all 14 executable A19 cases, re-executed against stage 1 firmware
with `GMOV = 0`**, and compared against the results A19.5 recorded for baseline `4610d97110`.

| # | Case | Stage 1, `GMOV = 0` | Evidence |
|---|---|---|---|
| S1 | `GZRO = 0` leaves the shipped path unchanged | **PASS** | **0** `SET_ZERO` (0xFE) universals on the bus; only CLEAR and ENABLE. `ALIGN -> HOLD (seeded from fresh measurement)` |
| S2 | `GZRO = 1, GRUN = 0` refuses the backend | **PASS** | `PNU_GZRO needs PNU_GRUN = 1`, **0 CAN frames** |
| S3 | No zeroing while armed | **NOT RUN** | unchanged - the condition blocks arming outright |
| S4 | No positive speed limit before all three confirm | **PASS, strong form** | last `SET_ZERO` `...819.753636`, all three answered `...819.754144`, first positive `v_des` `...819.856933`. **102.8 ms margin**, order intact |
| S5 | Baseline taken after transmission acceptance | **PASS** | `sent, base f10` then `post f11` - strictly later frame, all three axes |
| S6 | A first out-of-tolerance sample is not an immediate failure | **PASS** | first post-zero sample **0.994 deg**, outside the 0.5 deg tolerance, **no abort** |
| S7 | The window accepts a later valid sample | **PASS** | same run: `confirmed -0.010 deg`, `all 3 axes zero-confirmed`, `ALIGN -> HOLD` |
| S8 | Confirmation timeout produces FAULT | **PASS, under periodic feedback only** | `C2 zero roll FAILED at 0.994 deg`, `ALIGN -> FAULT (zero confirmation timeout)`. **HOLD never entered, no speed limit ever opened.** Reproducing this needed `--fb-mode periodic`: **under per-command feedback, which is what the installed drives do, the same stimulus faults as `stale seed` instead and the per-axis diagnostic never prints** - `GIMBAL-001a` |
| S9 | A confirmed axis tolerates a small later offset | **PASS** | confirmed, then a persistent **+0.18 deg** through HOLD and **four** RUN windows. No abort, no re-zero, no FAULT |
| S10 | Movement abort active in HOLD **and** in RUN | **PASS, both** | HOLD: `C2 pitch moved 4.99 deg`, `HOLD -> FAULT` at FC 3.995 inside the 3.598-4.598 window. RUN: same message, `RUN -> FAULT` |
| S11 | The movement reference is not reset at window boundaries | **PASS** | `GHLD.MxD` reads **0.1858 in all 15 records** - the HOLD window and every RUN window. A re-seeded reference would have dropped it to about 0 |
| S12 | A pending zero is dropped by an all-axis disable | **NOT RUN** | unchanged - no hook inside the measured 6 ms window |
| S13 | No automatic retry within one boot | **PASS** | exactly **one** 0xFE per axis id across the whole capture |
| S14 | HOLD target is 0.0 rad, no discontinuity | **PASS** | `p_des` **exactly 0.000000000 on all 4320 Pos-Vel frames** |
| S15 | Mount commands refused for the whole session | **PASS** | `C2 bench mode, roll target refused (1)` and again at `(1501)`, with `MNT1_TYPE 15` |
| S16 | C1 and `GRUN = 0` paths unaffected | **PASS** | C1 commissioning runs normally, **0** `SET_ZERO` |

**S3 and S12 remain NOT RUN.** Neither was executed and neither is claimed. **The matrix is not fully
verified**, and 14 of 16 is what the evidence supports.

**A22.8b A pre-existing deadline race, found while reproducing S8.** `AP_PNUGIMBAL_ALIGN_FRESH_MS`
(1000 ms, from ALIGN entry) and `AP_PNUGIMBAL_ZERODIAG_WAIT_MS` (1000 ms, from zero start) expire
within milliseconds of each other when a zero never confirms. With per-command feedback the ALIGN
probe period is 100 ms and `AP_PNUGIMBAL_SEED_MAX_AGE_MS` is 20 ms, so `align_fresh()` is false about
80 % of ticks - and the stale-seed check runs on exactly those ticks, while the zero timeout is only
reachable on the other 20 %. **The stale-seed fault therefore wins almost every time**, and S8's
intended `zero confirmation timeout` is only reached with continuous feedback.

> **This is NOT a stage 1 regression.** `git diff` shows all four constants untouched, and the
> behaviour follows from values that predate this work. S8 was reproduced by giving the fake
> `--fb-mode periodic`, which keeps `align_fresh()` true. **No firmware change is proposed here** -
> it is recorded as an observation about which of two faults an operator will actually see.

**A22.8c Reference invalidation and automatic re-entry, reviewed.** Four things kept apart:

| | |
|---|---|
| Loss of **mode authorisation** | `GMOV` is read once in `init()`; it does not change at runtime |
| Loss of **reference validity** | `c2b_clear_reference()`, reached only from `invalidate_origin()` |
| **Communication recovery** | feedback returning, which restores `fb.valid` and nothing else |
| **Reference re-establishment** | `c2b_establish_reference()`, from the zero-confirmation point only |

**Recovery cannot restore validity.** The sole establishing call sits below `zero_diag_run()`'s
`if (_zero_diag_done) { return true; }` short circuit, and `_zero_diag_done` is boot scoped and never
cleared - not by `enter_init()`, not by `request_clear_errors()`. So the confirmation point cannot be
reached twice in a session, and **there is no retry to suppress because there is no second attempt.**
No automatic re-zeroing and no retry were introduced. Unit test **S15** pins it: after invalidation,
restoring fresh enabled feedback on all three axes leaves `_c2b_ref_valid` false and
`c2b_ready_allowed()` false.

**Revoking C2-B does not change what is transmitted.** Unit test **S16** pins it: the approved C2-B
target and the C2-A hold target are **the same number** - the session reference is established at the
instant `_zero_diag_done` becomes true, and `enter_hold()` seeds the C2-A target afterwards, so under
`GZRO` both are 0.0 rad. Dropping `C2B_READY -> RUN` therefore transmits the same angle. **A C2-B
reference alongside a nonzero C2-A hold target is not a reachable state.**

**A22.9 Limitations of this verification.**

- **SITL is not hardware.** The fake gimbal answers one frame per command by assumption, which is
  the whole of `GIMBAL-001`; it is not a drive.
- **The no-movement result is an absence**, proven over one 32 s run. It is strong evidence that
  nothing commands movement, not a proof that nothing ever could.
- **S3 and S12 remain NOT RUN**, unchanged by this work.
- **No hardware ran at any point.** No drive has executed this build.

**A22.10 One production change that is not C2-B.** Three member declarations - `_zero_diag_done`,
`_hold_refused_cnt` and `_last_hold_refusal_ms` - moved from private to protected so the gtest
fixture can drive them. **Access level only; no behaviour, no logic and no value changed.** The
alternative was leaving the mount-target refusal in a C2-B state untestable, which is the property
most worth having a test for.

---

### A24 - C2-B stage 3 offline: the fixed bench profile, run at five rates

**2026-12-16. Implemented, built, unit tested and run in SITL at all five rates.** Two rates complete
the full three-axis sequence; three are interrupted by the provisional tracking threshold, which is
**kept as the result**. Three defects were found and corrected, all of the same family. **No hardware
ran, no gain changed, no parameter was added, and the movement gate is still false on every board
that can reach a drive.**

**A24.1 Compile-time isolation, and why there are two macros.**

| Macro | Default | Effect |
|---|---|---|
| `PNU_GIMBAL_BENCH_MOVE` | **0** | compiles the trajectory source and its four hooks |
| `PNU_GIMBAL_BENCH_OUTPUT` | **derived** | `PNU_GIMBAL_BENCH_MOVE && (CONFIG_HAL_BOARD == HAL_BOARD_SITL)` |

> **No build flag can move a physical motor.** The output authorisation is ANDed with the board
> being SITL, so a CubeOrangePlus build configured with `PNU_GIMBAL_BENCH_MOVE=1` **still transmits
> the stationary target** - the profile runs, sequences and reports, and the commanded angle never
> leaves the session-local zero. `c2b_movement_permitted()` returns `PNU_GIMBAL_BENCH_OUTPUT != 0`,
> so it is a false constant in production and in **every** ChibiOS build, bench or not.

**Verified, not asserted:** `arm-none-eabi-nm -C` on the CubeOrangePlus binary finds **zero**
`AP_PNUGimbal_BenchProfile` or `bench_tick` symbols. Every method is inline and nothing instantiates
the class, so the production build does not merely leave the feature unused - no code is emitted.
The generator is nevertheless compiled unconditionally, which is what lets the whole B-series run in
an ordinary test build with no special configuration.

Build: `./waf configure --board sitl --define PNU_GIMBAL_BENCH_MOVE=1 && ./waf copter`.
Removal: four `#if` blocks in `AP_PNUGimbal_Backend.cpp`, two in the header, one `#include`, the
B-series tests, and the file itself. The header lists them.

**A24.2 Compatibility with the eventual AP_Mount source.**

`AP_Mount_PNUGimbal::update()` already calls `gimbal->set_target(AP_PNUGIMBAL_AXIS_*, target)`. The
bench generator writes **the same quantity at the same seam**, so these stay strictly separated and
only the first one is temporary:

| | |
|---|---|
| **Target generation** | **the only temporary part** - bench profile now, AP_Mount stabilisation later |
| Target management | `_c2b_hold_rad`, the approved stationary target. Unchanged |
| Command limiting | `advance_commanded()`. Unchanged |
| Pos-Vel encoding | `AP_PNUGimbal_CubeMars::send_motion()`. Unchanged |
| CAN transmission | `transmit()`. Unchanged |
| Feedback handling | unchanged |
| Supervision | `c2b_supervise()`. Unchanged |

**Replacing the source later removes a source and adds a source.** The CubeMars protocol backend
does not know the bench profile exists and will not need redesigning.

**A24.3 The trajectory, and the formula that was not used.**

    theta(t) = A * sin(2*pi*t/T),  0 <= t <= 2T,  A = 10 deg, 2 cycles
    T = 2*pi*A/SLEW          so that the PEAK command rate is exactly SLEW

| `SLEW` deg/s | `T` s | one axis, s | whole sequence, s |
|---|---|---|---|
| 2 | **31.415927** | 64.83 | 194.5 |
| 5 | **12.566371** | 27.13 | 81.4 |
| 10 | **6.283185** | 14.57 | 43.7 |
| 20 | **3.141593** | 8.28 | 24.8 |
| 30 | **2.094395** | 6.19 | 18.6 |

> **`T = 4A/SLEW` would have been wrong and is explicitly not used.** It sets the *mean absolute*
> rate to `SLEW` and leaves the *peak* `pi/2` times higher. For `A = 10` and `SLEW = 5` it gives the
> 8 s period originally proposed, whose peak rate is **7.853982 deg/s - 57 % above the limit it
> claims to respect.** Pinned by test B1.

**The endpoint is written, not evaluated.** `sinf(2*pi*2)` is not `0.0f`, and the end of a profile is
exactly where an exact number matters, so the generator assigns zero when `t >= 2T`.

**A24.4 No second slew limit, deliberately.** `advance_commanded()` does not run in `C2B_READY` -
that was already true and is now load-bearing. **The generator is itself rate limited**: its peak
rate *is* `SLEW` by construction. Passing it through the step limiter as well would clip it at every
zero crossing, which is precisely where a sinusoid moves fastest, turning a smooth command into a
distorted one with accumulating phase lag. `SLEW` shapes the command; `PVEL` is the speed-limit
field in the Pos-Vel frame; **neither is a verified physical shaft speed.**

**A24.5 The sequence.** Roll, then Yaw, then Pitch, **one axis at a time**, the other two held at
the session-local zero. Started by entry into `C2B_READY` after an authorised initialisation and by
nothing else: **no trigger parameter, no request interface, no MAVLink command.** A latch means a
second entry cannot re-arm it - **one sequence per initialisation session, no restart on completion,
no retry after interruption.**

**The inter-axis interval is 2000 ms.** It exceeds the 200 ms tracking dwell by an order of
magnitude and equals the 2000 ms oscillation window, so no supervision accumulator carries evidence
from one axis into the next; it also puts an unmistakable stationary band in the log, which is what
makes a per-axis amplitude and phase measurement possible without guessing where a profile ended.
**Not a parameter.**

**A24.6 Configuration conflicts are reported, never resolved.** `MVENV` defaults to **2 deg** against
a **10 deg** amplitude, so the default configuration **refuses** - verified end to end in SITL case
`BREF`: `C2B bench profile refused - PNU_MVENV too small for the 10 deg profile`, and `p_des` stayed
exactly 0.0 for the whole run. **The envelope is not widened and the profile is not shrunk.**
Non-positive `SLEW` is caught earlier still, by the **existing** validation: `PNU_GRUN needs
PNU_SLEW > 0`, the driver never constructs, **0 frames transmitted** (case `BSLEW`).

**A24.7 The stage 2 dwell limitation is closed.** `track_error_fault()` now takes
`feedback.frame_cnt` - the counter the homing stall detector already uses - and advances only when a
**distinct** sample has arrived. Elapsed time is still what accumulates; a distinct sample is merely
what permits it to. Stale gaps are still not bridged and rollover is still exact. Test **T11**,
which previously *pinned the limitation*, now pins its absence: half a second of ticks against one
measurement accumulates nothing, and the next distinct sample closes the interval. **T12** adds
400 Hz of supervision over 100 Hz of feedback and confirms the dwell still completes on the same
wall clock.

**A24.8 A defect found in stage 2's `move_judge()`, by this stage.**

The `WRONG_WAY` rule read *"travel against the commanded direction, which no amount of lag
produces"*. **That claim is false the moment the command reverses.** At the peak of a sinusoid the
command turns around while a lagging axis is still travelling the old way, so the signs oppose on
**every reversal of a perfectly healthy axis** - twice per cycle, six times per axis, eighteen times
a sequence.

The fix is a guard, not a new algorithm: opposing signs now fault **only if the motion is increasing
the distance from where the axis is told to be.** An axis behind a command that has just turned is
*closing* on it; a genuine wrong-way axis is running from it.

**A24.9 The C2-A watchdog conflict, RESOLVED BY STATE SEMANTICS.**

`zero_diag_watch()` measures **absolute** displacement from 0.0 against a fixed **2 deg**, and ran in
the branch `RUN` and the C2-B states share. A 10 deg profile tripped it **0.15 s after the first axis
started**. The correction is **not** to exclude the function: it is that the moving phase now runs in
`C2B_MOVING`, the state that already existed for it, and the shared call is scoped to the states the
watchdog was designed for:

    if (!c2b_state(_state)) { if (!zero_diag_watch()) { return; } }

`zero_diag_watch()` itself is **unchanged**. In `HOLD` and `RUN` - every build that has flown or sat
on a bench - it runs exactly as it did on hardware. In the C2-B states `c2b_supervise()` owns the
axis instead, and while stationary it is **stricter**: 0.5 deg from the approved target against
C2-A's 2 deg, plus a measured-side envelope bound. **No state is left unsupervised.**

**Measured, `GMOV = 0`, case `G10`:** `C2 roll moved 3.99 deg, aborting` / `RUN -> FAULT (C2 movement
abort)`, with **zero `C2B` lines in the whole run.** The hardware-verified path is untouched.

**A24.9a Measured-side envelope enforcement.** `c2b_supervise()` now also bounds where the axis **is**,
not only what may be asked of it, using the same `envelope_ok()` helper the request path uses. The
bound is `MVENV + AP_PNUGIMBAL_C2B_OVERRUN_DEG`, and that is a **boundary decision, not slack**: a
trajectory may lawfully command exactly `MVENV`, and an axis sitting there reports a measurement
quantised to 0.0021 deg that may have overshot slightly, so testing it against `MVENV` itself would
fault an axis for being where it was told to go. No new constant was invented.

> **`MVENV` is not mechanical-stop protection.** It is provisional software supervision of a
> relative angle, it knows nothing about the structure, and `GIMBAL-007` is open.

**A24.9b Two further defects of the same family, found by the moving runs.**

Both are instances of one mistake: **asking a single tick's arithmetic a question only the state can
answer.**

| | Symptom, as measured | Cause | Correction |
|---|---|---|---|
| `is_zero(cmd_step)` meant "stationary" | `C2B roll left its hold, err 0.92 deg, cmd step 0.000 deg` at `SLEW = 10` | a sinusoid's command rate passes through zero at **every extremum**, so consecutive commands round to the same float and a healthy lagging axis was judged against the hold tolerance | `move_judge()` takes `cmd_moving` **from the state**, per axis |
| the hold rule has **no dwell** | `C2B roll left its hold, err -0.53 deg` at `SLEW = 5`, **at the instant the profile ended** | the command snaps to exact zero while the axis is still travelling | the settle window keeps the axis under **trajectory** supervision, where lag is 2A's business with its 200 ms dwell |

The second is bounded and deliberate: for the 2000 ms settle window the dwell-free hold check does
not apply to the axis that just moved. **Tracking error still applies** at 1.0 deg with its dwell,
as do the envelope, freshness and oscillation rules, so a genuinely stuck axis still faults - and
`bench_tick()` reports whether it settled either way.

> **Neither was retuned.** No threshold changed. In both cases the number was right and the question
> was wrong.

**A24.9c A reporting-order defect, and one the hardware compiler caught.** The settle verdict was
read after the next axis had cleared it, so every axis but the last reported *NOT settled*; and a
stray `return;` left by the removal of the old `C2B_MOVING` stub compiled silently under SITL's gcc
and was rejected by the ChibiOS build's `-Werror=switch-unreachable`. **The hardware build found a
defect the SITL build did not.**

**A24.9d One message gated.** `C2B reference lost` is now emitted only when `_c2b_enabled`. The
reference is established on every successful zero sequence - establishing it is a fact about the
session, not a mode the operator opted into - but with `GMOV = 0` nobody was ever told it existed,
so announcing its loss put a `C2B` line in the log of a plain C2-A run.

**A24.10 The analytical prediction, now measured.** The SITL plant is a proportional velocity loop,
`v_target = sign(err) * min(|err| * 10, PVEL)`, predicted to lag **`SLEW/10` deg** at peak rate.

**It holds where it could be measured.** The equivalent time lag is **101-103 ms, and it was
measurable only at `SLEW` = 2, 5 and 10**, because those runs contain at least one full period.
**The 20 and 30 deg/s runs ended 0.22 s in, far short of a period, so no phase lag is claimed for
them** - the table's dash means not measurable, not zero. The three fast rates faulted on tracking
error at **-1.03, -1.78 and -2.48 deg** against the provisional 1.0 deg tolerance.

> **A time constant is not a transport delay.** The 100 ms figure is the reciprocal of the
> simulated loop's proportional gain - a first-order lag that a *faster* command outruns
> proportionally, which is precisely why the angle error scales with rate while the equivalent time
> stays put. It is **not** a fixed pipeline delay of 100 ms, and reading it as one would predict the
> wrong error at every rate not tested here.

> **And the simulator is not a CubeMars drive.** `gimbal_model.py` is a single proportional velocity
> loop written to exercise the FC. The real drive has its own cascaded speed and position loops,
> the P4 gains, its own filtering and its own feedback timing. **Nothing here measures or predicts
> the hardware's tracking performance**, and the lag, the RMS and the error maxima below are
> properties of the simulation.

> **That is simulated plant behaviour meeting a provisional threshold, not an algorithmic defect,
> and it was written down before the runs.** No threshold was moved to make a rate finish. The
> tolerance is a **Level B** provisional value and the plant is not the drive.

**A24.11 The five rates, measured.** `A = 10 deg`, 2 cycles, Roll then Yaw then Pitch, `MVENV = 12`,
periodic feedback at 100 Hz.

| `SLEW` | `PVEL` | `T` | Outcome | per-axis window | err RMS | err max | lag |
|---|---|---|---|---|---|---|---|
| **2** | 10 | 31.416 s | **COMPLETE**, all 3 axes settled | 62.81 / 62.79 / 62.81 s vs 2T = 62.83 | 0.150 / 0.155 / 0.155 | 0.401 / 0.298 / 0.280 | 103 ms |
| **5** | 15 | 12.566 s | **COMPLETE**, all 3 axes settled | 25.09 / 25.12 / 25.11 s vs 2T = 25.13 | 0.376 / 0.384 / 0.384 | 0.685 / 0.617 / 0.665 | 103 ms |
| **10** | 20 | 6.283 s | **INTERRUPTED** - tracking error -1.03 deg, 6.34 s in | 6.31 s of 12.57 | *0.729* | *1.132* | 101 ms |
| **20** | 30 | 3.142 s | **INTERRUPTED** - tracking error -1.78 deg, 0.25 s in | 0.22 s of 6.28 | *1.488* | *1.866* | **not measurable** |
| **30** | 40 | 2.094 s | **INTERRUPTED** - tracking error -2.48 deg, 0.24 s in | 0.22 s of 4.19 | *2.113* | *2.622* | **not measurable** |

> **The italicised statistics are not comparable with the two complete runs.** A complete run
> averages over two full cycles, which spend most of their time away from peak rate; an interrupted
> run covers only the opening quarter-cycle, where the command is accelerating hardest and the lag
> is worst, and it stops at the moment the error was large enough to fault. **Those RMS and maximum
> figures are therefore biased upward by construction** and say nothing about what a complete run at
> that rate would have given. They describe the fragment that ran.

Order roll/pitch/yaw. Sequence durations: **81.46 s** at `SLEW = 5` against 81.4 predicted, **194.6 s**
at `SLEW = 2` against 194.5.

**In both complete runs:** commanded extrema exactly **-10.00 and +10.00**, measured **-10.00 to
+9.98**, **3 sign crossings per axis** - exactly two cycles, no extra - every axis ending at zero,
all three **settled**, and the final state `C2B_READY` holding zero on all axes with no restart.
**No wrong-way detection, no oscillation detection, no envelope violation, no fault.**

> **Command endpoint zero is not proof of measured zero.** The settle verdict is a separate
> judgement against measured feedback, and it is reported per axis for that reason.

**A24.11a The rate audit (source), consistent with the hardware average.**

| Stage | Rate | Where |
|---|---|---|
| CAN thread | **100 Hz** | `AP_PNU_CAN_LOOP_HZ = 100`, `AP_PNU_CAN_config.h:20`; thread `AP_PNU_CAN.cpp:426`, loop `:526` |
| Pos-Vel TX per axis | **100 Hz** | `AP_PNUGIMBAL_CUBEMARS_CMD_DIVISOR = 1`, `AP_PNUGimbal_CubeMars.h:43` |
| Trajectory update | **100 Hz**, from elapsed time | `bench_tick()` via `AP_HAL::millis()`, not a tick count |
| `GIMB` logging | **50 Hz** | `AP_PNUGIMBAL_LOG_DIVISOR = AP_PNU_CAN_LOOP_HZ / 50U`, `AP_PNUGimbal_Backend.h:254` |
| INIT/ALIGN probes | **10 Hz** | `AP_PNUGIMBAL_PROBE_PERIOD_MS = 100`, `:65` |

**`SCHED_LOOP_RATE` has no effect here.** `AP_PNU_CAN.cpp:513`: *"All CAN work happens here; nothing
runs on the vehicle scheduler."* **No existing parameter sets the gimbal command period**; it is the
compile-time `AP_PNU_CAN_LOOP_HZ`, shared by `rx_spin()`/`tx_spin()` with **PNUPMU and PNUSAR**, so
changing it would move those too. **Nothing was changed** - the 100 Hz the P4 hardware logs measured
is what the source says, and it is preserved.

> **P4 measured an average, not a bound.** 181000 transmissions in 1810 s is exactly 100.0 Hz *on
> average over 362 five-second windows*. It establishes the nominal rate; it does **not** establish
> an upper bound on per-tick scheduling jitter on hardware, which those windows do not resolve. The
> GHLD window statistics bound the *feedback* gap, not the command interval.

**A24.11b 100 Hz of newly calculated commands, not repeats.** Within each axis's own moving window
the encoded `p_des` **differs from the previous frame on 98.3-100% of transmissions** (F02 98.8%,
F05 98.5%, F10 99.4%, F20/F30 100%). Mean step 0.0133 deg at `SLEW = 2` rising to 0.274 deg at
`SLEW = 30`, against a 0.0219 deg position quantum at `PMAX = 12.5`.

**A24.11c SITL timing, and why it is not the hardware number.** Host-clock TX interval
**median 11.1-11.6 ms, p95 14.3-16.3 ms, max 112-218 ms**; feedback **97-98 Hz**, max gap
104-174 ms; `GIMB` **48.5-50.8 Hz** on the simulation clock against 50 nominal.

> **This is the simulator, not the firmware.** The loop re-bases its deadline after an overrun
> rather than catching up - deliberately, and documented at the loop - and SITL overruns often, so
> the realised rate sags a few percent and the error maxima in the complete runs are dominated by
> those gaps rather than by the plant. **On hardware P4 measured exactly 181000 TX in 1810 s =
> 100.0 Hz.** The hardware number is the authoritative one.

**A24.11d AP_Mount rate compatibility.** `AP_Mount_PNUGimbal::update()` already calls
`set_target(AP_PNUGIMBAL_AXIS_*, ...)` - the same seam the bench generator writes through - but it
runs on the **vehicle scheduler**, not the CAN thread. A mount target therefore arrives slower than
100 Hz and **is held** between arrivals, which is what `target`/`commanded` separation is for. The
bench source replaces nothing structurally: when `AP_Mount` supplies the angles, the trajectory
source is deleted with its macro and the CubeMars backend below it does not change.

**A24.12 Verification results.**

| | |
|---|---|
| `test_pnugimbal_backend` | **125 passed** - and passed **in both builds**, plain and `PNU_GIMBAL_BENCH_MOVE=1` |
| All C++ PNU suites | **163** (backend 125, cubemars 10, pnusar 28); Python **146**; **309 in all** |
| SITL complete runs | `SLEW = 2` and `SLEW = 5`: full 3-axis sequence, all settled, final hold at zero |
| SITL interrupted runs | `SLEW = 10`, `20`, `30`: tracking error, **retained as the result** |
| SITL `BREF` / `BSLEW` | **PASS** - `MVENV` conflict refused; `SLEW = 0` rejected by existing validation |
| A19 with `GMOV = 0` | **all 14 executable cases exercised against stage 3, all PASS**, zero `C2B` lines in any run - see A24.12c |
| `SET_ZERO` count | **exactly 3** per run with `GZRO = 1`, **0** with `GZRO = 0` - no retry |
| CubeOrangePlus production | **1 757 520 used, 208 552 free**, **+444 B** on stage 2 |
| CubeOrangePlus `BENCH_MOVE=1` | **1 758 860 used, 207 216 free** - and the authorisation string is **absent from both** hardware binaries |

**A24.12c The fourteen executable A19 cases, rerun against stage 3 with `GMOV = 0`.**

| Case | Run | Evidence |
|---|---|---|
| S1 `GZRO = 0` unchanged | `G02` | `ALIGN -> HOLD (seeded from fresh measurement)`, **0** `SET_ZERO` |
| S2 `GZRO = 1, GRUN = 0` refused | `G02`/`G16` | existing refusal unchanged |
| S4 no speed limit before all three confirm | `G01` | per-axis: each `SET_ZERO` answered in **+0.2 ms**; first positive `v_des` **+29.2 ms after the last of the three answers**. **PASS in the strong form** |
| S5 baseline after acceptance | `G05` | `post` sample from a strictly later frame |
| S6 first out-of-tolerance sample tolerated | `G67` | first post-zero sample **`0.994 deg`**, outside the 0.5 deg tolerance, **no abort** |
| S7 window accepts a later valid sample | `G67` | then `confirmed -0.010 deg`, `all 3 axes zero-confirmed`, `ALIGN -> HOLD` |
| S8 confirmation timeout faults | `G08` | held at `0.994 deg`; `zero roll FAILED`, `ALIGN -> FAULT (zero confirmation timeout)` |
| S9 small later offset tolerated | `G09` | confirmed, then persistent **`+0.19 deg`**: no abort, no re-zero, no FAULT across two RUN windows |
| S10 movement abort in RUN | `G10` | `C2 roll moved 3.99 deg, aborting`, `RUN -> FAULT (C2 movement abort)` |
| S11 no stale target at a raised limit | `G01` | **1 distinct `p_des` on the wire for the whole run**: `0.000000000` |
| S13 no automatic retry | `G13` | exactly **3** `SET_ZERO`, one per axis id |
| S14 target 0.0, no discontinuity | `G01` | same single `p_des` value, every frame |
| S15 mount target refused | `G15` | `C2 bench mode, roll target refused`, `holds the measured angle 1000 ms, no mount targets` |
| S16 C1 / `GRUN = 0` unaffected | `G16` | C1 runs normally, **0** `SET_ZERO` |

**S3 and S12 remain NOT RUN** and no result is claimed for either. S3 is unreachable from a C2-A
session because the condition under test blocks arming outright; S12 guards a **6 ms** window during
zeroing that SITL offers no hook inside. **Neither was converted to PASS by inspection.**

**Every one of these runs emitted zero `C2B` statustext lines**, which is the property a `GMOV = 0`
regression is actually checking.

**A24.12a The gate cannot be opened on hardware, and it is now a compile error to try.**
`PNU_GIMBAL_BENCH_OUTPUT` is **derived**; defining it externally is `#error`, and a second `#error`
fires if it is ever 1 on a non-SITL board. Measured: a CubeOrangePlus build **with
`PNU_GIMBAL_BENCH_MOVE=1`** contains **zero** occurrences of the string
`C2B BENCH BUILD - nonzero commands are authorised`, because the compiler folded
`c2b_movement_permitted()` to a constant false and discarded the branch.

**A24.12b Production integration paths now exercised, and what is not.** The moving branches of
`move_judge()`, the dwell against a changing command, measured-side envelope enforcement,
oscillation during movement and the settle judgement **have now all run through the production CAN
path** in SITL. What has **not** been exercised: **wrong-way and measured-side overrun detection never fired in
any run.** No stimulus in this stage drives an axis against its command or past it, so those two
rules remain **unit tested only - there is no fault-injection integration test for either**, and
their behaviour in the production path is asserted by construction rather than observed. And **no
drive has executed any of this.** SITL is not hardware - the fake answers one frame per command **by assumption**, which is
`GIMBAL-001` itself.

**A24.13 Still open, and what stage 3 did not change.** `GIMBAL-006`, `GIMBAL-007`, `GIMBAL-010`,
`GIMBAL-011`, `GIMBAL-001a`. **S3 and S12 remain NOT RUN.** No hardware ran. No parameter was added.
No gain changed. `PNU_OFP V5.1.31` unchanged.

**Every threshold used here is provisional (Level B) and none is a hardware acceptance criterion.**
The tracking tolerance, its dwell, the hold tolerance, the oscillation deadband, the freshness bound
and `MVENV` are all numbers chosen to make the structure testable. **P4 cannot supply any of them:
it was stationary, so no tracking lag was ever exercised, and a stationary RMS is a noise floor, not
a bound.** They need hardware, and before that `GIMBAL-006` needs an answer.

**The response policy remains unresolved** (A23.11): faulting on an unvalidated threshold is
defensible only while movement is impossible. A false FAULT disables three drives, and an
unbalanced gimbal then moves under gravity - so it is not a free failure direction, and it must be
re-decided before any powered movement.

---

### A23 - C2-B stage 2: supervision implemented, movement still impossible

**2026-12-16. Implemented, built and tested. NOT hardware verified. The gate is still false.**

**A23.1 The shape of stage 2.** Every supervision rule is a **pure static function** taking its
thresholds as arguments and carrying no hidden state beyond an accumulator passed by reference.

> **That is what makes stage 2 testable at all.** A rule buried in a state transition could only be
> exercised by producing the movement it supervises, and stage 2 is not allowed to produce any. The
> thresholds are arguments rather than constants for the same reason: **a test that asserted the
> production numbers would be pinning values nobody has justified.**

**A23.2 Algorithms, and why each.**

| | Algorithm | Why not the obvious alternative |
|---|---|---|
| **2A tracking error** | accumulate **real time between consecutive fresh violating samples**; any in-tolerance sample clears it | A sample count changes meaning when the rate changes. A plain "error > tol for N ticks" would also let a feedback gap complete the dwell |
| **2B unexpected movement** | stationary command: distance from the **approved stationary target**. Moving command: travel **against** the commanded direction, and travel **past** the requested target | Lag is not a direction error, and collapsing them makes every slow axis look like a runaway. 2A owns lag, with a dwell |
| **2C freshness** | `valid && enabled && age <= bound` | `fb.valid` alone says the link is up, not that the datum is recent enough to supervise a moving axis with |
| **2D envelope** | `fabsf(requested - session_zero) <= env`, non-finite rejected first | Rejecting after comparing lets NaN through, since every comparison with NaN is false |
| **2E oscillation** | **counted reversals of the tracking error outside a deadband**, keeping each half cycle's peak so growth is distinguishable from decay | A peak-error threshold answers "no" until the amplitude is already a problem - and the 2026-12-14 Yaw event **grew out of a period that looked settled**. A filter or an FFT needs per-axis state and per-sample arithmetic this driver has no budget for |
| **2F effort against motion** | reported torque sustained while measured position stops changing | Needs **no absolute torque threshold** to be meaningful, which is the only reason it is expressible at all |

**A23.3 Evidence levels of every threshold. All level B at best.**

| Level | Meaning | What stage 2 has |
|---|---|---|
| A. Model | analytical or simulated prediction | **none** |
| B. Provisional SITL | chosen so the structure can be exercised | **all of them** |
| C. Candidate hardware | proposed for a powered test | **none** |
| D. Hardware-validated | justified by measured moving-axis behaviour | **none** |

> **P4 cannot supply a level C or D number for any of these.** It was stationary, so no tracking lag
> was ever exercised, and its RMS is a noise floor rather than a tracking bound. **No value below is
> an acceptance criterion and none may be quoted as a protection limit.**

| Constant | Value | Where it came from |
|---|---|---|
| `C2B_TRACK_TOL_DEG` | 1.0 | provisional |
| `C2B_TRACK_DWELL_MS` | 200 | provisional |
| `C2B_HOLD_TOL_DEG` | 0.5 | provisional. **Not C2-A's 2 deg, which is untouched** |
| `C2B_DIR_TOL_DEG` | 0.25 | provisional |
| `C2B_OVERRUN_DEG` | 0.5 | provisional |
| `C2B_FB_MAX_AGE_MS` | 50 | provisional. **Explicitly not ATT_FRESH's 40 ms** |
| `C2B_OSC_DEADBAND_DEG` | 0.05 | **the one number with a measurement behind it**: above P4's worst-axis RMS of 0.012713 deg and far above the 0.0020983 deg position LSB, so quantisation cannot manufacture a reversal |
| `C2B_OSC_REVERSALS` / `_WINDOW_MS` / `_GROWTH` / `_GROW_CYCLES` | 4 / 2000 / 1.2 / 3 | provisional |

**A23.4 No parameter was added.** `MVTERR`, `MVTDWL`, `MVUNEX`, `MVOSC` and `MVAGE` are still not
present. Each would fail the same test: **its value is unjustified, so presenting it to an operator
as a setting would dress a guess up as a configuration choice.** They are compile-time constants,
and every helper takes thresholds as arguments so a test need not touch them. Parameter indices and
state enum values are unchanged.

**A23.5 Integration, and exactly how much of it is integrated. Read this before quoting A23.9.**

| | |
|---|---|
| **Integration paths exercised** | 2A, 2B, 2C and 2E, **stationary command only**, by M20, M21, M22 and S17 |
| **Helper-only, no integration path** | **the moving branches of `move_judge()`** (`WRONG_WAY`, `OVERRUN`), **the dwell under a changing command**, **2D the envelope**, **2F effort** |
| **NOT RUN** | **S3**, **S12** |

**The moving-axis integration path is NOT verified.** Only its pure helpers are tested.



`c2b_supervise()` runs 2A, 2B, 2C and 2E on every `C2B_READY` tick. **2D is reached only through the
advance rule, which stage 2 cannot satisfy. 2F is not wired in at all.**

> **The command in `C2B_READY` is always stationary**, because `c2b_movement_permitted()` is false.
> So the production path exercises the stationary branches only. **The moving branches of
> `move_judge()`, and the dwell under a changing command, are covered by unit tests and NOT by any
> integration path.** That is a real limit on what the SITL runs prove, and it is stated rather than
> glossed: helper-level tests passing is not the same as the integration path being exercised.

Faults disable: tracking error and unexpected movement call `report_axis_fault()`. **Staleness and
oscillation only report** - a verdict assembled from provisional constants is not a basis for
disabling three drives, but it is a basis for telling the operator what the axis is doing, which is
what was missing on 2026-12-14.

**A23.6 2F is written, tested and deliberately not called.**

`arm-none-eabi-nm` on the CubeOrangePlus binary finds **no `effort_stall` symbol**: it is tested, it
costs zero flash, and nothing invokes it.

> **Choosing a torque floor would mean inventing one.** `TMAX` is a feedback encoding range,
> reported torque is not an independently verified quantity, and no bench measurement of either
> exists. **Detecting a stall is not limiting the torque that produced it**, so this does not close
> `GIMBAL-006` and does not reduce the powered-movement prerequisites by one item.

**A23.7 A defect found in stage 2's own code, by its own tests.** `TrackState` and `EffortState`
originally used `last_ms == 0` to mean "no previous sample". **`AP_HAL::millis()` really is 0 for the
first millisecond after boot**, and a test whose clock starts at 0 loses its first interval - which
is how it was found. Replaced with an explicit `armed` flag.

**A23.8 A reporting defect found in SITL, by case M21.** The staleness warning originally required
**continuously** stale feedback. At 10 Hz the age cycles fresh-stale-fresh every 100 ms, so the run
never reached the warning interval and **half the supervision ticks were being skipped in silence**.
Now reported at the first stale tick and rate limited, with a count of unsupervised ticks.

**A23.9 Results.**

| | |
|---|---|
| `test_pnugimbal_backend` | **111 passed** (75 before, **+36** for stage 2) |
| All C++ PNU suites | **149 passed**, 0 failed |
| All Python suites | **146 passed**, flake8 clean |
| **Grand total** | **295** |
| SITL **M20** integration | **PASS.** 0.79 deg displacement in `C2B_READY` gave `C2B pitch moved 0.79 deg from its approved target`, `C2B_READY -> FAULT`. **Well under C2-A's 2 deg**, so C2-A would not have caught it - the two checks are demonstrably distinct |
| SITL **M21** freshness | **PASS** after the A23.8 fix. `feedback 51 ms old, 1 ticks unsupervised`, then `76 ms old, 432 ticks` at the rate limit |
| SITL **M22** clean 30 s | **PASS.** 0 faults. **8576 Pos-Vel commands, every `p_des` exactly 0.0** |
| A19 with `GMOV = 0` | **All 14 executable cases PASS.** S4 and S15 were missing from the first stage 2 report and have since been run: **S4 strong form, +109.3 ms** between the last axis answering after `SET_ZERO` and the first positive `v_des`; **S15** refused at tick 1 and tick 1501. `GMOV = 0` emits **zero** `C2B` lines. S10 still produces the **C2-A** message in both HOLD and RUN, so the hardware-verified watchdog is untouched and still takes precedence |
| CubeOrangePlus | **1 757 076 used, 209 000 free**. **+1 564 B** on stage 1, **+2 412 B** on the P3 baseline |

**A23.10 Feedback gap, stale duration and age at a supervision tick are three different numbers.**
An earlier draft of this entry ran them together and inferred from the gap count that the bound
"would warn constantly on hardware". **That inference is withdrawn.** Measured exactly from M22's
capture over 35.0 s and 10 297 intervals:

| Axis | gaps > 50 ms | worst gap | **accumulated** stale | **longest continuous** stale | **age > 50 ms at a tick** |
|---|---|---|---|---|---|
| Roll | 6 | 75.4 ms | 90.0 ms | 25.4 ms | **1** |
| Pitch | 6 | 75.4 ms | 95.2 ms | 25.4 ms | **1** |
| Yaw | 6 | 88.2 ms | 124.5 ms | 38.2 ms | **1** |

**18 gap exceedances produced 3 stale supervision ticks**, one per axis, and **1 actual warning** -
the warning is rate limited globally, so the other two were suppressed. Accumulated staleness is
**about 0.3 % of the run**. A gap of G ms leaves age above the bound for only `G - 50` ms, and a tick
has to fall inside that remainder to see it.

> **The operator's own P4 analysis shows the same separation on hardware**: 180 of 362 `GHLD` windows
> had `Gap > 40 ms`, but only **9 of 362** had `Age > 40 ms`, and only **5 of 90 659** RUN `GIMB`
> samples did. **Gap exceedances outnumber age exceedances by more than an order of magnitude**, so
> no warning rate can be inferred from Yaw's 110.009 ms worst gap, and none is claimed here.

The 50 ms bound stays **provisional**, and it is **not** `ATT_FRESH` - different quantity, different
interface, and test F2 pins them apart so a future edit cannot quietly unify them.

**A23.12 Offline replay of the oscillation detector against recorded hardware.**

Two hardware logs are on disk and were replayed against the implemented algorithm. **The seven P4
logs were never supplied and were not requested**; this is not a replay of P4.

| Log | Role | Result |
|---|---|---|
| `2026-12-15 16-59-05.bin`, the successful C2-A hold | **negative control** | **QUIET on all three axes**, 2722 rows each. **Zero false positives** |
| `2026-12-14 14-29-05.bin`, the oscillation incident | **positive control** | Yaw **OSCILLATING on 187 of 462 rows**. Roll and Pitch QUIET at peak errors of 33.6 and 30.2 deg - **correctly**, that was one-signed runaway, which is 2A and 2B's business, not this one's |

**Two findings, one comfortable and one not.**

**The deadband has almost no margin.** The negative control passed partly because every peak error
stayed *under* 0.05 deg: Roll 0.0409, Yaw 0.0451, **Pitch 0.0493 - inside the deadband by 1.4 %**.
The detector was never actually exercised on that log. And P4 reported excursions to
**0.066096 deg**, which is *above* the deadband, so on P4 data reversals would have been counted.
**Whether that produces false positives is exactly what this replay cannot answer** - deferred.

**The GROWING branch could not fire on the only real growing oscillation we have.** Measured on the
2026-12-14 Yaw event: **~3.1 Hz, 43 half cycles over 9.2 s**, envelope growing from 0.040 to
0.623 deg. But the median consecutive half-cycle peak ratio is **1.109**, only 16 of 42 ratios reach
the required 1.2, and **the longest consecutive run is 2 where `GROW_CYCLES` demands 3.** Real
divergence grows *on average* and not *monotonically*, so the consecutive-run test never completes.

> **The verdict was still OSCILLATING, so the operator would still have been told** - the reporting
> worked, and only the growth classification failed. **No change is made here.** Retuning `GROWTH`
> or `GROW_CYCLES` against a single 9.2 s sample would be inventing a threshold from one event,
> which is the trap this whole stage is built to avoid. The shape of a fix - compare each peak
> against the envelope *several* half cycles back rather than the one immediately before - is
> recorded as a proposal for the next stage, not applied.

**Caveats that limit all of the above.** `GIMB` logs at **50 Hz**; the firmware supervises every
feedback sample at roughly **100 Hz**, so **half the evidence the real detector sees is absent from
this replay**. At 3.1 Hz the incident is still well sampled, so aliasing is not the issue here, but
a faster oscillation would be. **This is not full-rate hardware validation and is not offered as a
substitute for it.**

**A23.13 Why two rules fault and two only warn, and the inconsistency in it.**

Five things are worth keeping apart, because they carry very different confidence:

| | Confidence |
|---|---|
| **Detection algorithm** | High. Structural, reviewable, unit tested |
| **Detection threshold** | **Low. Level B provisional, every one of them** |
| **Detection result** | Inherits the threshold's confidence, not the algorithm's |
| **Warning policy** | Costs nothing when wrong |
| **FAULT / DISABLE policy** | **Does not cost nothing when wrong** |

Tracking error and unexpected movement call `report_axis_fault()`; staleness and oscillation only
report. **The thresholds behind all four are equally provisional, so the split is not justified by
threshold confidence.** It rests on consequence: a spurious warning costs a line of text, and a
spurious FAULT disables three drives - which on a gimbal whose Roll and Pitch are only approximately
balanced means the payload **moves under gravity**. That is `GIMBAL-010`'s observation, and it means
**a false FAULT is not a free failure direction.**

> **The explicit inconsistency.** Faulting on an unvalidated threshold is defensible in stage 2 only
> because **movement is impossible**: the command is always the approved stationary target, so there
> is no legitimate reason for an axis to sit 1.0 deg off it for 200 ms, and no lag that could
> innocently trip it. **It is defensible because of the gate, not because the number is right.**
> The moment movement is authorised, the same threshold would be applied to a moving axis where
> legitimate tracking lag exists - and then it would need a validated value and a re-decided
> response policy. **This must be revisited before stage 3; it is not settled by stage 2 passing.**

**The current FAULT behaviour is a provisional software-verification policy, not an approved
hardware protection criterion.** M20 shows the supervision can detect a displacement and drive the
intended transition **in SITL**. It establishes nothing about whether 0.5 deg is the right number
for a physical gimbal. C2-A's own 2 deg threshold is left exactly as it was, and unlike C2-B's it
has hardware behind it - 2250 s of P4 without a single trip.

**A23.14 Why effort-against-motion cannot simply be switched on.**

The confound is not only the missing torque floor. **Normal stationary holding of an imperfectly
balanced Roll or Pitch axis is, to this helper, indistinguishable from a stall**: sustained torque,
no position change. Those are the same two observations.

| | Torque | Position changing | Command |
|---|---|---|---|
| Normal hold, balanced | ~0 | no | stationary |
| **Normal hold, gravity offset** | **sustained** | **no** | stationary |
| **Stalled against a constraint** | **sustained** | **no** | **moving** |
| Failing to follow a movement | sustained | little | moving |

> **The discriminator is the command, not the torque.** Sustained effort with no motion is
> unremarkable while the command is stationary and anomalous only while the command is *changing*.
> So the helper would need to be evaluated **only during commanded movement** - a state stage 2
> cannot enter. That, more than the absent threshold, is why it is not wired in: **with a stationary
> command there is no torque floor that separates holding from stalling**, because for Roll and
> Pitch they are the same physical situation.

Detecting a stall is still not limiting the torque that produced it. **`GIMBAL-006` remains OPEN**
and the powered-movement prerequisites are unchanged.



**A23.11 What stage 2 did NOT do.** No parameter added. No threshold validated. `GIMBAL-006`,
`GIMBAL-007`, `GIMBAL-010`, `GIMBAL-011` and `GIMBAL-001a` all remain open. **S3 and S12 remain NOT
RUN.** No hardware ran. **`c2b_movement_permitted()` is still a false constant and stage 2 did not
open it.**

---

### A21 - what each open limitation actually blocks, by stage

**Five stages.** Written because "it did not affect P4" is not evidence that something is
non-blocking: **P4 was stationary, unloaded, supported and commanded to zero**, which is the one
condition under which most of these cannot bite.

| Stage | |
|---|---|
| **1** | Offline architecture and software design |
| **2** | C2-B implementation and SITL |
| **3** | Limited powered bench movement |
| **4** | Mechanically referenced stabilisation and loaded tests |
| **5** | SAR integration and operational readiness |

| Limitation | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| **`GIMBAL-006`** torque / stall protection | no | no | **BLOCKS** | **BLOCKS** | **BLOCKS** |
| **`GIMBAL-007`** mechanical reference and calibration | no | no | **no - P5 reference A replaces it for relative movement** | **BLOCKS** | **BLOCKS** |
| **`GIMBAL-011`** startup and runtime reference validity | no | no | **BLOCKS** | **BLOCKS** | **BLOCKS** |
| **Tracking-error supervision** absent | no | no | **BLOCKS** | **BLOCKS** | **BLOCKS** |
| **Mechanical-range protection** absent (warning only) | no | no | **BLOCKS** | **BLOCKS** | **BLOCKS** |
| **Command/feedback origin consistency** unverified | no | no | **BLOCKS** - common-mode, P5 section 11 | **BLOCKS** | **BLOCKS** |
| **Remaining physical clearance** unmeasured | no | no | **BLOCKS** - P5 section 3 sweep | **BLOCKS** | **BLOCKS** |
| **`GIMBAL-010`** no normal shutdown | no | no | no - a session ends by removing motor power, as P4's did | **BLOCKS** | **BLOCKS** |
| **Yaw feedback timing** | no | no | **conditional - see below** | **BLOCKS** | **BLOCKS** |
| **SAR `ATT_FRESH`** not verified | no | no | no | no | **BLOCKS** |
| **Thermal characterisation** absent | no | no | no - bench runs are short and attended | **BLOCKS** | **BLOCKS** |
| **S3** not run | no | no | no - unreachable by construction, A19.9 | no | no |
| **S12** not run | no | no | no - guards a 6 ms window during zeroing | no | no |
| **Loaded stabilisation** unverified | no | no | no | **BLOCKS** | **BLOCKS** |
| **Absolute pointing** unverified | no | no | no - C2-B is relative | no | **BLOCKS** |
| **Vendor responses** unavailable | **no** | **no** | only via `GIMBAL-006` and origin consistency | - | - |

**Three readings worth stating plainly.**

**Stages 1 and 2 are blocked by nothing.** Not by a mechanical centre, not by a vendor response, not
by any item above. **That is the point of the session-local strategy** - it moved `GIMBAL-007` out of
the path of C2-B software work without pretending the issue is closed.

**Seven items block stage 3**, and they are the short list: torque protection, the startup validity
gap, tracking-error supervision, range protection, origin consistency, measured clearance, and
conditionally Yaw timing. **Four of the seven are software that does not yet exist**, two are
physical facts to be measured per session, and one is `GIMBAL-006`.

> **Yaw's stage-3 entry is conditional, and this is the weakest judgement in the table.** Yaw ran at
> 90.17 Hz against 100 commanded with a 110.009 ms worst Gap (A20.8) and held station for 1812 s
> regardless. **A stationary axis tolerates stale feedback far better than a moving one**, because
> the datum it missed had not changed. At `SLEW = 5 deg/s` a 110 ms gap is **0.55 deg of unobserved
> travel** - a quarter of the provisional envelope. **Yaw stays in C2-B architecture and SITL
> unconditionally**; what is conditional is commanding it to move on hardware, and on what. See
> `C2B_design_proposal.md` section 8.

**`GIMBAL-010` does not block bench movement but does block operation.** A C2-B session ends the way
P4's did, by removing motor power with the payload supported. Acceptable on a bench; not on an
aircraft.

> **None of this makes C2-A flight-ready.** It remains a stationary, supported, unloaded bench result
> for a mount that cannot yet be moved under command, cannot be stopped cleanly, and has no
> calibrated mechanical reference.

---

### A34 - the unit-test limit that was never there, and two SITL profiles, 2026-12-18

#### A34.1 `A29.11` was wrong, and it cost about forty minutes a regression

`A29.11` said the phase machine, `homing_endpoint_reached()` and `run_torque_watch()`
"call `GCS_SEND_TEXT`, which cannot run in the test binary", and sent every homing case to
SITL. The observation was real - `GCS_SEND_TEXT` is `gcs().send_text()` and `GCS::_singleton`
is null in a test binary, so those paths segfaulted. **The conclusion was not.** A missing
singleton is not an unreachable path, `GCS_Dummy` is that singleton, and
`AP_PNUSAR/tests/test_pnusar_tx.cpp:28` had been linking it since the day it was written.
The whole limit was two lines, and a working example sat one directory away.

**And the clock was there too.** `AP_HAL_SITL`'s `micros64()` returns the stopped clock
whenever it is nonzero, so `hal.scheduler->stop_clock()` gives a test binary time it owns
outright - no sleeping, no wall-clock flake, dwells and timeouts exact rather than
approximately right. Nothing had to be added for that either.

#### A34.2 What now runs in `tests/test_pnugimbal_homing`

23 tests, through the **production `update()`** against a stopped clock and a simulated
drive: `INIT -> HOMING`, the whole roll phase sequence in order, three-axis homing to RUN,
the travel gate (dwell without travel, travel then dwell, wrong-way creep, re-arming), the
torque path (five samples, under `HTRQ`, a repeated frame counted once, residual torque at
a reversal), the start window, contact release, the separation bounds, RUN torque
supervision, and origin invalidation.

**Every line of the logic is the real one.** The DRIVE is a model, and a simpler one than
the SITL fake - no encoder quantisation, no CAN, no transport timing - so this binary
proves the LOGIC and the SITL runs still prove the INTEGRATION. Neither replaces the other.

**It also pins two things that look like defects and are not.** Homing latches **no**
software midpoint offset, because the midpoint is applied by re-zeroing the drive -
`A32` spent real time establishing that before concluding it was not a bug. And
`run_torque_watch()` **does not watch the axis being homed**, which `H62` asserts as
current behaviour so it cannot change silently. `H62` is not a claim that the behaviour is
right: `GIMBAL-006` stays open precisely because it is not.

**Measured: 23 tests in 7 ms**, against about **190 s** for one SITL homing case.

#### A34.3 Two profiles

`Tools/pnu/sitl_can/profiles.sh`, parameter sets in `Tools/pnu/sitl_can/params/`.

**`fast`** - for iterating. `GDLY` 1000 ms, and the RUN cases batched behind ONE homing
sequence instead of one each, because homing is about 190 s of a 200 s single-case run.
Cases needing a `@RebootRequired` parameter (`E`, which sets `MPIT`) or that invalidate the
origin keep a boot of their own.

**`hwequiv`** - the regression of record. `GDLY` 14000, `HVEL` 2, the aircraft's mechanical
travel and production parameters, `PMAX`/`VMAX`/`TMAX` matched on both sides, every `A30`
and `A31` reproduction preserved. Run it before a firmware build and after anything
touching homing, the transforms or the wire format.

#### A34.3.1 Measured, not estimated

Wall clock, taken from the runs themselves rather than predicted. The baseline is the `A32`
and `A31` campaign: one case per boot, each sitting out its full `--duration`.

| | baseline | `hwequiv` | `fast` |
|---|---|---|---|
| the 7 `G012` cases | **1478.8 s** (7 boots) | **584 s** (2 boots) | **557 s** (2 boots) |
| the 9 `A31` homing cases | **2060.5 s** | **1190 s** | not run |
| `RTRQ` | - | - | 205 s |
| **total** | **3539.3 s / 59.0 min** | **1774 s / 29.6 min** | **762 s / 12.7 min** |

**Where each saving comes from, separately:**

- **Batching: 5 homing cycles eliminated.** Six RUN cases that each paid ~190 s of homing
  now pay it once. At `hwequiv` parameters that is 1286.6 s -> 390 s for the same fourteen
  assertions, whose values match the one-per-boot runs to within noise.
- **Ending at the verdict rather than at the budget.** The abort cases dominate this:
  `J_C` 151 -> **42 s**, `J_E` 151 -> **37 s**, `J_H` 121 -> **25 s**, `J_F` 161 -> **55 s**.
  Nothing about the test changed; they simply stop once a terminal transition appears.
- **`GDLY` 1000 instead of 14000**, which is the whole difference between `fast` and
  `hwequiv` on the `G012` cases - 557 s against 584 s. **Worth far less than it looks**,
  and worth recording as such: 13 s a boot against the ~190 s a homing sequence costs.

**And the unit binary dwarfs all of it.** The homing logic those 9 SITL cases exercise runs
as 23 tests in **7 ms**. The SITL runs stay because they prove the INTEGRATION - AP_Mount
through the backend through the transforms onto the wire - not because the logic needs
them.

**All 11 `hwequiv` runs pass, and each abort case aborts for its OWN reason**, matching
`A31` to the decimal: `J_C` at 30.31 deg, `J_E` at 0.246 Nm, `J_F` "31.6 from CW, need
50.0-63.0", `J_H` from -0.00 deg. An expected-abort case is only evidence while it still
fails its own way, so the needle is the specific sentence and not merely "FAULT".

#### A34.3.2 Two discrepancies, settled from source and the recorded runs

**`PMAX`: the mismatch was real, and it is already closed.** `AP_PNU_CAN.cpp:98` defaults
`PMAX` to **12.5**, and `run_all3.sh` defaults `P_MAX` to 12.5 as well, writing it to BOTH
`CAN_D1_PNU_PMAX` and the fake's `--p-max` - so an older run was internally consistent at
12.5 while the aircraft was configured to **1.2**. The 16-bit position field spans
`+-PMAX`, so the feedback step was **0.0219 deg** in those runs against **0.0021 deg** on
the hardware, a factor of ten.

Counted across every recorded run directory: **99 older runs wrote no `PMAX` line at all**
and therefore used the 12.5 default on both sides; **62 runs - everything from `A31`
onward, including all of `A32`, `fast` and `hwequiv` - carry `CAN_D1_PNU_PMAX 1.2`** and
pass `--p-max 1.2` to the fake. `profiles.sh` hard-codes `--p-max 1.2 --v-max 3 --t-max 10`
in every invocation, so it stays closed. **No rerun was needed to establish this** - the
generated `pnu_all3.parm` is kept with each run.

**`HVEL`: specified but NOT implemented, and I should not let the above imply otherwise.**
The `fast` profile was asked to use **`HVEL` 10 deg/s for RUN-focused tests**. It does not:
all six files in `params/` carry `CAN_D1_PNU_HVEL 2`, and `profiles.sh` never overrides it.
Only `GDLY` was reduced.

Two things follow, and the second is why this is not merely an oversight to fix quietly:

- **It is worth less than it was before batching.** Raising `HVEL` speeds up homing, and
  batching already removed five of six homing sequences. What is left is the ONE homing per
  boot: about 190 s of `FAST_BATCH`'s measured 390 s, which `HVEL` 10 would cut to roughly
  40 s. Real - call it 390 s -> ~240 s - but secondary to the batching, which saved 897 s.
- **It would make `fast` homing a DIFFERENT homing.** `HVEL` feeds
  `homing_start_timeout_ms()` as `lead/HVEL + 2*HSTL + SLACK`, so `HVEL` 10 shrinks the
  start window from 4500 ms to 4100 ms. Harmless for RUN-focused cases, which assert
  nothing about aborts - but it is exactly the reason `fast` must never be the regression
  of record, and why `hwequiv` keeps `HVEL` 2.

**Available, not applied.** Anyone wanting it should add an `hvel10` parameter file for the
RUN batch only, leaving `hwequiv` alone.

#### A34.3.3 All fourteen abort paths, on all three axes

The first pass left **ten of the fourteen** `homing_abort()` reasons untested, and every
fault in the whole campaign - unit and SITL alike - was injected on **roll**. An
axis-indexing slip in a failure branch would have passed everything we ran.

13 more tests close both gaps: each runs on roll, pitch AND yaw, and reaching yaw means
homing the other two first, which the bench does in milliseconds. **14 of 14 reasons are
now exercised**, 36 tests in 35 ms.

| | reached by |
|---|---|
| `feedback lost`, `status not enabled` | any axis stops reporting, or reports not-enabled - including an axis that is NOT the one being homed, which is what Appendix 1 item 6 asks for |
| `axis did not set off CW` / `CCW`, `backoff did not set off` | jammed at the start of a seek or a backoff |
| `backoff did not move` | travels past the gate, then stops short of the backoff distance |
| `no CW endpoint found` / `no CCW` | never meets a stop at all - the SWEEP timeout, a different failure from the start window and previously untested |
| `CW endpoint did not reconfirm` / `CCW` | a transient obstruction on the first approach, gone by the second |
| `could not reach midpoint`, `did not settle at midpoint` | jammed on the way to the midpoint; arrives but never reads still |
| `zero not accepted` | the drive takes the zero command and ignores it |
| `contact did not release`, `check PNU_PMAX` | already covered; the separation bound now also checked at the phase level, not only as a predicate |

**The needles are the ABORT REASONS, not the human-readable line above them.** Two paths
print "did not set off CW" and only one aborts with that reason, so matching the friendly
message would have passed on the wrong failure. One existing test was tightened for the
same reason.

**Four scenarios were wrong before they were right, and each was MY error, not the
firmware's:**

- Trapping a hard-pressing axis 0.7 deg from its stop aborts with `contact did not release`
  at 500 ms and never reaches the sweep timeout. Correct behaviour, different path. The
  stall had to drop below `HTRQ` for `backoff did not move` to be reachable at all.
- Moving a stop INWARD to break reconfirmation leaves the axis already past it, so the
  travel gate stops the reseek first. A transient obstruction on the first approach is both
  the realistic scenario and the one that reaches the check.
- Jitter flipping every 10 ms step aliased exactly with the 20 ms feedback period: every
  sample caught the same phase and **a jittering axis read as perfectly still**. It now
  flips on the feedback period, and is an offset rather than a displacement so it cannot
  accumulate into drift.

The bench also gained a **modelled re-zero**, because `VERIFY` could otherwise only ever
pass when the midpoint happened to be near zero - which is to say only when the stops
happened to be symmetric. `zero not accepted` is unreachable without it.

#### A34.4 Speedup stays at 1, and the arithmetic in the first report was backwards

`fake_gimbal.py` integrates **wall-clock** dt and talks over SocketCAN, which carries no
clock, so there is no channel by which the fake could learn that simulated time is running
faster. At speedup N the FC's dwells and timeouts still elapse in simulated ms, while the
drive moves N times slower per simulated second and its feedback arrives at 1/N the
simulated rate.

**CORRECTION.** The first version of this analysis said a 300 ms wall-clock reversal delay
"becomes 30 ms of simulated time" at 10x. That is inverted. Simulated time runs N times
FASTER than wall clock, so a 300 ms wall-clock hold spans **3000 ms of simulated time** at
10x, not 30. The conclusion is unchanged and if anything stronger - the hold would be ten
times too long rather than ten times too short, and it would interact with the 4500 ms
start window - but the direction was wrong and is corrected here rather than quietly fixed.

Making speedup safe means giving the fake a synchronised clock. That is its own task.

#### A34.5 Three harness defects the batching found, none of them firmware

Running the profile rather than assuming it worked turned up three, and they are recorded
because two of them could have made a green result meaningless:

- **Case `H` did not exist.** Its assertions live inside case `D`, so `G012_CASE=H` fell
  through the chain and returned `ok=True` **having executed nothing**. It reported PASS.
  An unknown case now fails loudly. **A test that passes without running is worse than one
  that fails.**
- **The reset restored parameters but not the mount MODE or the MAVLink TARGET.** Case `D`
  leaves the mount in `MNT1_DEFLT_MODE` 2 holding -80 deg clamped to the measured limit,
  and neither is a parameter. Case `G` then measured that leftover plus its own trim -
  24.63 - 10, about 14.93 - and reported a trim fault that was nothing of the kind. The
  reset now restores both and **waits for the axes to actually reach zero** rather than
  sleeping a guess.
- **The profile dropped `--travel` and `--stall-torque`** that the `A32` runs were verified
  with, so case `E` swept its full 60 deg against the 34-47 deg its `MPIT` of 22 implies.

The second of those is the price of sharing a boot, and it is the reason the reset is
**verified** rather than assumed. Sharing a boot is only cheaper if the state between cases
is actually clean.

### A36 - HVEL 2/3/4/5 ON HARDWARE, and why yaw saturates, 2026-12-20

Four bench runs on CubeOrangePlus with the three CubeMars GL60 II drives in Pos-Vel mode.
Logs `Homing 2deg_sec.bin`, `3deg_sec`, `4deg_sec`, `5deg_sec`.

**PROVENANCE: operator-supplied hardware analysis. The BIN files are NOT available in this
workspace and were NOT reprocessed here.** Every figure in A36.1 to A36.5 is the operator's
measurement. The source findings in A36.7 are this workspace's own work and are marked as
such. `A35` remains the SITL evidence and is a separate record; where the two agree that is
worth saying, and where only hardware can speak, SITL is not cited.

#### A36.1 Comparability of the four runs - resolved, and NOT simply "identical"

The logs carry two firmware identities: `1329c944` for HVEL 2, `b0f21f22` for HVEL 3/4/5.
**The production source is byte-identical between them.** Six commits separate the two and
every one touches only tests, `Tools/` or `.md` files; the tree hash of everything that
compiles into the firmware - `libraries`, `ArduCopter`, `modules`, excluding `tests/` - is
`9d223b434df96c5c` at **both**. No rebuild or rerun was needed to establish this.

**But the four runs were NOT identical except for HVEL**, and the difference has to be
accounted for rather than waved past: **HVEL 2 ran `SLEW 2` / `PVEL 5`, while HVEL 3/4/5
ran `SLEW 5` / `PVEL 10`.**

For the HOMING phase this is immaterial, and that is a source fact rather than an
assumption:

- `homing_command_posvel()` writes `_axis[axis].commanded` **directly**, bypassing both
  `set_target()`'s clamp and `advance_commanded()`'s slew limiter.
- `advance_commanded()` runs **only in `State::RUN`** - `update()` guards the call - so no
  slew limit is applied at any point during homing.
- `send_motion()` transmits `is_positive(target.velocity_rads) ? target.velocity_rads :
  _posvel_speed_rads`, and homing always supplies a positive `HVEL`, so `PVEL` is never
  consulted while homing.

**So the homing comparison across all four speeds is sound. The RUN comparison is not** -
`SLEW` and `PVEL` both act in RUN, so A36.5's RUN figures belong to the `SLEW 5` / `PVEL 10`
configuration only, and the HVEL 2 log's RUN behaviour is not directly comparable to the
other three.

#### A36.2 Homing duration

| | HVEL 2 | HVEL 3 | HVEL 4 | HVEL 5 |
|---|---|---|---|---|
| Roll | 75.13 s | 53.63 | 42.33 | 35.58 |
| Pitch | 72.54 s | 49.79 | 37.40 | 30.07 |
| Yaw | 52.77 s | 36.37 | 33.47 | **32.99** |
| **Total homing** | **200.44 s** | **139.79** | **113.20** | **98.64** |
| Boot to RUN | 214.89 s | 154.24 | 127.65 | 113.30 |
| Reduction vs HVEL 2 | - | 30.3% | 43.5% | **50.8%** |

All four completed three-axis homing and entered RUN.

**Yaw barely moves between HVEL 4 and 5 - 33.47 s to 32.99 s - while roll and pitch keep
improving.** That is the saturation, and A36.7 is about it.

#### A36.3 Peak measured torque during active-axis homing

`HTRQ` 0.2 Nm and `RTRQ` 0.6 Nm throughout.

| | HVEL 2 | HVEL 3 | HVEL 4 | HVEL 5 |
|---|---|---|---|---|
| Roll | 0.149 Nm | 0.208 | 0.208 | 0.212 |
| Pitch | 0.212 Nm | 0.217 | 0.222 | 0.227 |
| Yaw | 0.212 Nm | 0.222 | 0.227 | 0.222 |
| **Overall max** | **0.212** | **0.222** | **0.227** | **0.227** |

No torque FAULT in any run. The step is between HVEL 2 and 3; **from 3 to 5 the peak rises
by 0.005 Nm in total**, which is at the resolution of the measurement.

**At HVEL 5 all twelve endpoint detections went through the TORQUE path** - two approaches
per endpoint, two endpoints per axis, three axes. At the lower speeds some, roll especially,
came through the travel-gated dwell path instead. Roll at HVEL 2 peaked at **0.149 Nm,
below `HTRQ`**, so it could only have been dwell-detected; by HVEL 3 it reaches 0.208 and
crosses.

**These are maximum recorded SAMPLES. They are not peak contact or impact torque**, and
`HTRQ` is an endpoint-detection threshold, not a continuous torque limiter.

#### A36.4 Travel, reconfirmation and the measured RUN limits

| | HVEL 2 | HVEL 3 | HVEL 4 | HVEL 5 |
|---|---|---|---|---|
| Roll travel | 59.6 deg | 59.6 | 59.6 | 59.6 |
| Pitch travel | 59.3 deg | 59.3 | 59.2 | 59.2 |
| Yaw travel | 40.4 deg | 40.4 | 40.4 | 40.4 |
| Worst reconfirm | 0.02 deg | 0.03 | 0.02 | 0.02 |
| Roll RUN limit | +-24.78 | +-24.81 | +-24.82 | +-24.81 |
| Pitch RUN limit | +-24.64 | +-24.65 | +-24.60 | +-24.61 |
| Yaw RUN limit | +-15.00 | +-15.00 | +-15.00 | +-15.00 |

`HRTOL` 0.5 deg; nominal 30/30/20 with `MARG` 5.

**Nothing degrades with speed.** Travel repeats to 0.1 deg, reconfirmation stays an order of
magnitude inside `HRTOL`, and the limits repeat to 0.02 deg. Yaw reads exactly 15.00 at every
speed because its measured half-travel is just over nominal, so the `MIN` takes the nominal
branch - the same behaviour recorded at `A33.1`, now repeated four times.

**The `GIMBAL-012` measured-travel limit is confirmed on hardware at four speeds**, and the
unintended pitch movement into a stop after RUN entry **did not recur in any run**.

#### A36.5 RUN at HVEL 5

About 45 s of RUN, no FAULT. **`SLEW 5` / `PVEL 10`.**

| | Roll | Pitch | Yaw |
|---|---|---|---|
| RMS tracking error | 0.012 deg | 0.021 | 0.011 |
| Peak abs torque | 0.007 Nm | 0.032 | 0.012 |

**Position holding at neutral. NOT dynamic stabilisation, and not flight.**

#### A36.6 The HVEL 2 log's late feedback loss - UNRESOLVED

About 158 s after entering RUN, the HVEL 2 log records **`RUN -> FAULT (feedback lost)` on
all three axes simultaneously**. It was not a torque fault and it came long after homing
succeeded.

**Whether motor power was disconnected at the end of that test is unconfirmed.** It is
recorded here as an open observation: **not classified as a firmware defect, and not
dismissed as an intentional shutdown.** Simultaneity across all three axes is equally
consistent with a bus or supply event and with the operator powering down. No corresponding
fault appears in the HVEL 3, 4 or 5 logs.

Resolving it needs one fact the log cannot supply: whether the bench was switched off.

#### A36.7 Yaw speed saturation - source investigation

> **CORRECTED 2026-12-20** against a second operator analysis of the same four logs. Two
> claims in the first version of this section were **WRONG** and are struck through below:
> the predicted tracking errors for roll and pitch, and the inferred yaw feedback rate. The
> mechanism survived; two of the numbers used to argue it did not. The superseded values are
> kept rather than deleted, because the reasoning that produced them is the reason to
> distrust the same shortcut next time.

**Two measurement windows, both correct, and they are not comparable.** The difference is
not a disagreement - it is what each window contains:

| window | Roll | Pitch | Yaw | what it includes |
|---|---|---|---|---|
| Whole `SEEK_CCW`, HVEL 5 | 4.19 | 4.58 | **2.76** | displacement / elapsed, **including endpoint detection and reversal dwell** |
| Central steady segment, HVEL 5 | 4.960 | 4.891 | **3.042** | the moving part only |

The 2.76 figure is a *sequence* average and is correctly below the instantaneous rate. The
3.042 figure is the axis' actual steady speed. **Neither supersedes the other**; the earlier
table is retained below and relabelled.

Steady central-segment speed, operator-measured from the DataFlash logs, all deg/s:

| | HVEL 2 | HVEL 3 | HVEL 4 | HVEL 5 |
|---|---|---|---|---|
| Roll | 1.986 | 2.982 | 3.976 | 4.960 |
| Pitch | 1.956 | 2.938 | 3.917 | 4.891 |
| Yaw | 1.997 | 2.977 | **3.042** | **3.042** |

Effective average over the whole segment, **including** endpoint detection - the first
version's table, retained:

| | HVEL 2 | HVEL 3 | HVEL 4 | HVEL 5 |
|---|---|---|---|---|
| Roll | 1.81 | 2.61 | 3.43 | 4.19 |
| Pitch | 1.84 | 2.76 | 3.67 | 4.58 |
| Yaw | 1.81 | 2.68 | 2.75 | 2.76 |

**(a) and (e) - VERIFIED AT SOURCE, and now CONFIRMED BY MEASUREMENT. The leash is the only
firmware-side bound, and it is active throughout every seek.**

`homing_ramp()` is the whole mechanism:

```
_homing_ramp_rad += dir * lead_rad;              // only when a NEW feedback frame arrives
if (ahead_rad > lead_rad) {
    _homing_ramp_rad = measured_rad + dir * lead_rad;   // the clamp
}
```

`lead_rad` is `radians(AP_PNUGIMBAL_HOMING_LEAD_DEG)` - **a constant 1.0 deg, with no `HVEL`
term in it**. Two consequences, and the second is what the measurement confirms:

1. **The command advances ON EVIDENCE, not on time** - a tick that re-reads the same frame
   advances nothing. A feedback outage therefore cannot let the command walk away from an
   axis nobody can see.
2. **The increment is a full leash-width, and the clamp immediately follows it**, so on every
   frame in which the axis is not overrunning, the command is *re-pinned* to exactly
   `measured + 1.0 deg`. It does not accumulate and it does not decay.

**Operator measurement: `GIMB.Cmd - GIMB.Pos` is 1.0 deg on all three axes at all four HVEL
settings during the central seek.** That is precisely what re-pinning every frame predicts,
and it holds in both regimes below - which is why the *error* cannot discriminate between
them and the *speed* can.

**The consequence is the finding: during Pos-Vel homing, `HVEL` never shapes the commanded
trajectory.** It is transmitted as the drive's speed limit and nothing else. The actual speed
is whatever the drive does with a standing 1.0 deg position error, so `HVEL` governs only
while it is below that.

Nothing else in the firmware bounds the rate during homing: `advance_commanded()` is
`State::RUN` only and `apply_run_soft_limit()` is RUN only. **The 1.0 deg leash is the only
active bound.**

**(f) - VERIFIED AT SOURCE AND ON THE WIRE.** The transmitted limit is independent of `SLEW`
and `PVEL`, as A36.1 sets out and as `A35.3` captured directly off `vcan0`.

**(d) - CORRECTED. The earlier ~25 Hz yaw feedback rate was WRONG.**

~~Yaw's command updates at its feedback rate, ~25 Hz, against ~100 Hz for roll and pitch.~~
That was inferred from a 40-41 ms *worst-case* feedback age, and a worst case is not a rate.
Operator frame-count analysis gives **mean rates of 98-100 Hz on roll and pitch and 88-93 Hz
on yaw**. The 40 ms figure is an occasional outlier, not a period. Yaw's command therefore
updates at very nearly the rate the other two do, and **the feedback interval contributes
almost nothing to the saturation** - the conclusion the first version reached, by a route
that happened to be invalid.

**(b) and (c) - the PREDICTIONS WERE WRONG for roll and pitch. The mechanism stands.**

| axis | first version predicted | **measured** | verdict |
|---|---|---|---|
| Roll | ~0.08 deg | **1.0 deg** | **WRONG** |
| Pitch | ~0.57 deg | **1.0 deg** | **WRONG** |
| Yaw | ~0.86 deg | **1.0 deg** | close, and right for the wrong reason |

**Why they were wrong.** The first version modelled the lead as *decaying* between frames and
inverted `v = KP x error` to recover an error from each axis' observed speed. That inversion
is only valid for an axis whose own position loop is the binding constraint. Roll and pitch
are limited by the **transmitted `HVEL` cap**, not by `KP x error`: the drive runs at the cap
while the command keeps re-pinning itself a full leash ahead, so their error stays at the
leash and says nothing about their gain. Reading an error back out of their speed was a
category error.

**The corrected account, which fits all twelve measurements.** The drive sees a standing
~1.0 deg error on every axis. Its position loop asks for `KP x 1.0` deg/s. The transmitted
`HVEL` caps that. So each axis runs at `min(KP x 1.0, HVEL)`:

| axis | `Position KP` **as last recorded** | if the law holds, `KP x 1.0 deg` | what appears to bind at HVEL 5 | **measured** |
|---|---|---|---|---|
| Roll | 53.6 (`A18.2`) | ~53.6 deg/s | the **HVEL cap** | 4.960 |
| Pitch | 8.04 (`A18.2`) | ~8.0 deg/s | the **HVEL cap** | 4.891 |
| Yaw | **unrecorded**, recalled ~3.216 | ~3.2 deg/s | the **drive's own response** | **3.042** |

Yaw tracks `HVEL` at 2 and 3 (1.997, 2.977), then flattens at 3.042 for both 4 and 5. **The
crossover sits just above `HVEL` 3.**

**What is measured is a CEILING, not a gain.** Yaw's steady speed stops responding to `HVEL`
at **3.042 deg/s** - that number is a measurement. Converting it into a `Position KP` of
~3.04 requires assuming the drive's internal law is `v = KP x error` with `error` pinned at
the leash, **and that assumption is unverified**: the units of CubeMars `Position KP` are not
specified, the internal cascade is not documented, and no vendor material confirms the form.
**This section does NOT establish the drive's configured `Position KP`, and the ceiling must
not be quoted as one.**

What can be said without the law: the ceiling is **consistent with the recalled ~3.216** and
**hard to reconcile with the 8.04 still recorded in `A18.2`**, which on any monotonic
relationship between that gain and the achievable rate would have put yaw's ceiling well
above the tested range and produced no saturation at all. That is evidence about which gain
set is loaded, not a measurement of it. See `A36.8`.

**This remains a HYPOTHESIS about the drive, not a verified control law.** `v = min(KP x L,
HVEL)` reproduces all twelve measurements, but the units of CubeMars `Position KP` are not
specified, its internal cascade is not documented, and no vendor material confirms the form.
What is *measured* is the leash (1.0 deg, all axes, all speeds), the speeds, and the feedback
rates. What is *inferred* is the law connecting them.

**No correction is proposed, and none is wanted.** The yaw gains were chosen to suppress
vibration and hold position in RUN, and A36.5 shows them doing exactly that at 0.011 deg RMS.
Buying homing speed by raising `Position KP` or lengthening the leash would spend verified RUN
stability for about 0.5 s of homing time.

#### A36.8 The yaw gains are NOT RECORDED, and that now matters

`A18.2` is the last gain set in this repository: yaw `Speed KP 0.010`, `Speed KI 0.003`,
**`Position KP 8.04`**, `Position KI 0`, `Damping 10`. The C2-B tuning that reduced yaw to
roughly `0.0325 / 0.001 / 3.216 / 0 / 4` **appears nowhere in the repository** - not in
`ISSUES.md`, `CHANGELOG.md`, `README.md` or the bench documents. The operator's message is
its only record here.

`A18.2` warned about exactly this: *"These settings live only in the drives' own
non-volatile memory: the FC cannot read them back, and no log records them. Losing them
means re-tuning from scratch."*

**The aircraft is now running gains that are not written down.** A36.7 measures a yaw speed
**ceiling of 3.042 deg/s** - which is consistent with the unrecorded `3.216` and hard to
reconcile with the recorded `8.04`. **That is an inference about which set is loaded, not a
readback of it**, and it cannot substitute for one: the drive's internal control law is
undocumented, so no speed measurement establishes a `Position KP` value. **Only a vendor-utility
readback can settle what the three drives are actually configured with.** A vendor-utility
readback of all three axes, recorded as `A18.2` was, would close this. It needs no firmware
change and no flight.

#### A36.9 Status after these tests

**Verified on hardware, for this configuration and this payload:** three-axis Pos-Vel homing
at HVEL 2, 3, 4 and 5; endpoint detection and reconfirmation; contact release; mechanical
travel measurement; midpoint positioning and hardware re-zeroing; `HOMING -> ALIGN -> RUN`;
the measured-travel RUN limits; neutral-position holding after homing; and **no recurrence of
the pre-Rev4 pitch overshoot**.

**`GIMBAL-006` REMAINS OPEN.** Nothing here bounds continuous torque:

- `HTRQ` is endpoint detection, not a torque limiter.
- **The actively homing axis is excluded from `RTRQ` supervision** throughout the seek and
  backoff phases - `run_torque_watch()` skips `_homing_axis` while `homing_in_seek()` is
  true. The `RTRQ` fire at `A32.4` happened in RUN, where every axis is supervised.
- The 1.0 deg leash bounds POSITION ERROR, not torque. It bounds torque only through a drive
  response that has never been characterised.
- Logged torque samples cannot establish peak mechanical impact load.
- A successful run at 5 deg/s says nothing about a different payload inertia, a different
  imbalance, or different motor gains.

Dynamic stabilisation in flight remains outside everything tested here.

**DEFERRED VERIFICATION, recorded here because it existed only in conversation until
2026-12-20:**

| item | state | why it matters |
|---|---|---|
| **Dual-CAN-driver SITL** - PNU on CAN1 with DroneCAN on CAN2 | **DEFERRED by PNU** during the `A34` work | **Every SITL run in this campaign is single-driver.** The aircraft is not: it runs PNU on CAN1 and a Here4 on CAN2, and that is the exact configuration in which the `GZRO` boot failure appeared (`A30.1`). The driver-allocation path is never exercised two-driver in simulation |
| `S3` and `S12` | **NOT RUN**, unchanged | Preserved as NOT RUN throughout; no run has been claimed for either |
| `TRot` rotor temperature | **0 in every record, all axes** (`A33.3`) | Logged faithfully; whether the drive ever populates it is unconfirmed. **Not** a validated winding temperature |
| The HVEL 2 late feedback loss | **UNRESOLVED** - `A36.6` | Neither a firmware defect nor a confirmed power-down |
| The running yaw gains | **NOT RECORDED** - `A36.8` | The repository's last record (`8.04`) is contradicted by the aircraft's own behaviour |

#### A36.10 Commissioning baseline - HARDWARE-TESTED REFERENCE, NOT FIRMWARE DEFAULTS

Adopted as the development reference for this hardware. **No `AP_GROUPINFO` default was
changed, and none is being proposed.** These are values to set on an aircraft, recorded so
that the configuration the results above belong to is reproducible.

| group | values |
|---|---|
| Speed and torque | `HVEL 5.0`, `SLEW 5.0`, `PVEL 10.0`, `HTRQ 0.2`, `RTRQ 0.6` |
| Homing | `MODE 1`, `HOME 1`, `HSTL 1000`, `HDLT 0.1`, `HTOL 3.0`, `HRTOL 0.5` |
| Mechanical | `MRLL 30.0`, `MPIT 30.0`, `MYAW 20.0`, `MARG 5.0` |
| Protocol encoding | `PMAX 1.2`, `VMAX 3.0`, `TMAX 10.0` |
| Production operation | `GRUN 0`, `GZRO 0`, `GMOV 0`, `GCMI 0` |
| Mount | `MNT1_TYPE 15`, roll and pitch `+-25`, yaw `+-15` |
| Communication | `CAN_P1_BITRATE 1000000`, `PNU_GCS_COMPAT 2` |

All `CAN_D1_PNU_` prefixed except the `MNT1_`, `CAN_P1_` and `PNU_` entries.

**`HVEL 5` is the selected baseline and the maximum intended homing speed for this
configuration. No further escalation is requested.** Above about 3 deg/s yaw cannot use the
extra speed anyway (`A36.7`), so the remaining gain is on roll and pitch.

**`SLEW 5` and `PVEL 10` are a change from the `SLEW 2` / `PVEL 5` of the Rev4 bench run**,
and they affect RUN only - homing is independent of both (`A36.1`). The RUN figures at
`A36.5` are the only hardware evidence for this pair, and they cover 45 s of stationary
holding: **no dynamic or loaded behaviour at `SLEW 5` / `PVEL 10` has been tested.**

### A35 - the HVEL sweep: 3, 4 and 5 deg/s in SITL, 2026-12-20

Before trying a faster homing approach on the aircraft, `HVEL` 3, 4 and 5 were run
end-to-end in SITL against the **Rev4 production source, unmodified** - `1329c944`, with
only test files changed since. Nothing was rebuilt, no parameter default was touched, and
no firmware was flashed.

`SPEEDUP 1`, `GDLY 1000`, `PMAX 1.2`, `VMAX 3`, `TMAX 10`, and the committed commissioning
set otherwise: `MRLL/MPIT/MYAW 30/30/20`, `MARG 5`, `HTRQ 0.2`, `RTRQ 0.6`, `HSTL 1000`,
`HDLT 0.1`, `HTOL 3`, `HRTOL 0.5`. Each sweep file differs from `params/comm_fast.parm` in
exactly one line.

#### A35.1 Seven runs, not three, because the first baseline was not comparable

The first three runs used the fake's default stall of **0.10 Nm**; `FAST_BATCH`, the
recorded `HVEL` 2 baseline they were to be compared against, passes **0.25**. Below `HTRQ`
an endpoint is found by the **dwell** path and above it by the **torque** path - different
code, and 0.8 deg more compliance deflection in the travel reading. Comparing across that
would have measured the stall torque and called it a speed effect.

Four matched controls closed it, so BOTH paths now have a complete four-point series. That
also mirrors the aircraft, where **roll peaks at 0.105 Nm and is dwell-detected while pitch
and yaw reach 0.212 and are torque-detected** (`A33.1`).

#### A35.2 Results

**Dwell path** (stall 0.10, below `HTRQ` - what roll does on hardware):

| HVEL | homing | speedup | travel R/P/Y | midpoint | worst reconfirm | RUN limits | RUN |
|---|---|---|---|---|---|---|---|
| 2 | 184.07 s | x1.00 | 60.6/60.6/40.6 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |
| 3 | 128.00 s | x1.44 | 60.6/60.6/40.6 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |
| 4 | 100.40 s | x1.83 | 60.6/60.6/40.6 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |
| 5 | 83.36 s | x2.21 | 60.6/60.6/40.6 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |

**Torque path** (stall 0.25, above `HTRQ` - what pitch and yaw do on hardware):

| HVEL | homing | speedup | travel R/P/Y | midpoint | worst reconfirm | RUN limits | RUN |
|---|---|---|---|---|---|---|---|
| 2 | 175.84 s | x1.00 | 61.4/61.4/41.4 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |
| 3 | 119.10 s | x1.48 | 61.4/61.4/41.4 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |
| 4 | 90.60 s | x1.94 | 61.4/61.4/41.4 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |
| 5 | 73.52 s | x2.39 | 61.4/61.4/41.4 | -0.00 | 0.000 | +-25/+-25/+-15 | yes |

**Every geometric quantity is IDENTICAL across all four speeds within each set.** All six
endpoint-search phases ran on all three axes in all seven runs; no FAULT anywhere.

Speedup is sub-linear - x2.2 to x2.4 for a x2.5 velocity increase - because the fixed costs
do not scale: four `HSTL` dwells of 1000 ms per axis, the backoffs, `GOTO_MID` and
`SETTLE`. **Most of the saving arrives at the first step**: 2 -> 3 is -31%, while 4 -> 5
is a further -13%.

The start-motion window, derived by `homing_start_timeout_ms()` as
`1.0/HVEL x 1000 + 2 x HSTL + SLACK`, is **4500 / 4333 / 4250 / 4200 ms** at 2/3/4/5. It
moves only 300 ms across the whole range, because the lead term is a small part of it.

#### A35.3 HVEL on the wire, read rather than inferred

`vcan0` was sniffed directly and the Pos-Vel payload decoded - two little-endian float32,
angle then speed limit. The transmitted speed-limit field read **exactly 2.000 / 3.000 /
4.000 / 5.000 deg/s during homing on all three axes, then switched to 5.000 (`PVEL`) at RUN
entry.** That is end-to-end confirmation of the "a caller may carry its own limit" path in
`send_motion()`. At `HVEL` 5 the transition is invisible, because `PVEL` is also 5.

The capture also caught the **universal ENABLE / CLEAR / ZERO commands sharing the Pos-Vel
arbitration id**, payload `FF FF FF FF FF FF FF <action>`. They were identified by action
byte rather than filtered out - a value thrown away is a value not checked - and appear
exactly where they should: CLEAR and ENABLE at 2.2 s, ZERO at each axis's completion. The
comment at that call site records the id choice as **derived, not specified by the manual**,
and asks for hardware confirmation; the three successful hardware homing runs supply it.

#### A35.4 What this does NOT establish

**Firmware logic only.** Every endpoint above is a software model stalling against a
modelled stop. Nothing here measures motor torque, stall current, or the mechanical impact
of arriving at a real hard stop.

- **Approach energy goes as the SQUARE of the speed.** `HVEL` 5 carries roughly **6x** the
  impact energy of `HVEL` 2 into a physical stop, with 2.5x the momentum. **`GIMBAL-006`
  stays OPEN**, and it is open for exactly this: no independently verified torque or stall
  protection bounds that.
- **The dwell is time-based, not energy-based.** Roll never reached `HTRQ` on hardware
  (0.105 against 0.2), so the travel-gated dwell is what stops it - and at a higher `HVEL`
  the axis still presses for the same 1000 ms, having arrived harder.
- **Pitch and yaw cleared `HTRQ` by only 6%** (0.212 against 0.2). A faster approach eats
  into that margin, and SITL cannot say by how much.
- **The 0.000 reconfirmation errors are soft evidence.** The fake's stop is deterministic,
  so both approaches land on the same angle by construction. The hardware figure of
  0.00-0.02 deg is the one that means something.
- The achieved speed sits within about +-10% of the commanded limit at every setting. The
  ratio does **not** grow with speed, so there is no evidence the model fails to honour the
  limit at 5 - but this is the fake's first-order tracker, not a drive.

#### A35.5 Recommended hardware comparison

**Change `HVEL` only. Leave `SLEW = 2` and `PVEL = 5` unchanged**, along with the gains,
`HTRQ`, `RTRQ`, `HSTL`, `HDLT`, `HTOL`, `HRTOL`, `MARG` and the mechanical travel settings -
so that anything that differs is attributable to the approach speed and nothing else.

**Step to `HVEL` 3 first rather than jumping to 5.** It takes the largest single improvement
in the series while carrying 2.25x the impact energy instead of 6x. Compare against the
Rev4 hardware baseline of 200.38 s (`A33`) and check, in order: peak homing torque per axis
against the 0.105 / 0.212 / 0.212 already measured, the reconfirmation differences against
0.00-0.02 deg, the measured travel and midpoint, and the latched RUN limits. A rise in peak
torque or in reconfirmation spread is the signal to stop, whether or not homing succeeded.

### A33 - Rev4 on hardware: homing, the measured RUN limits, and stabilisation, 2026-12-18

Log `2026-12-18 21-38-28_Homing03_good.bin`, firmware `PNU_OFP V5.1.31 (1329c944)`.
**Operator-supplied hardware analysis; these logs were not reprocessed here.**

#### A33.1 Homing and the measured limits

| axis | CW | CCW | travel | RUN limit | peak homing torque |
|---|---|---|---|---|---|
| Roll | +29.78 | -29.79 | 59.57 | **+-24.78** | 0.105 Nm |
| Pitch | +29.60 | -29.66 | ~59.3 | **+-24.64** | 0.212 Nm |
| Yaw | +20.21 | -20.17 | 40.38 | **+-15.00** | 0.212 Nm |

Started 14.439 s; roll 88.089, pitch 161.789, yaw 214.819; `HOMING -> ALIGN` 214.819,
`ALIGN -> RUN` 214.829. Reconfirmation differences 0.00 to 0.02 deg. **No FAULT**, and the
firmware held RUN for the remaining ~37.4 s.

**The limits are the `F1` rule computed on real measurements.** Roll and pitch measured
slightly under their nominal 30, so the measured side won - `29.78 - 5 = 24.78` and
`29.64 - 5 = 24.64`. Yaw measured 20.19, marginally over its nominal 20, so nominal won
and gave exactly 15.00. **Both branches of the `MIN` fired in one run, on hardware.**

**BOTH ENDPOINT PATHS ALSO FIRED.** Roll peaked at 0.105 Nm, below `HTRQ` 0.2, so roll was
carried entirely by the travel-gated dwell. Pitch and yaw reached 0.212, above `HTRQ`, so
the torque path was available to them - and under `A31` it could only act after the axis
had travelled. The first hardware run where the torque-based endpoint detection has
actually been able to fire at all.

#### A33.2 The RUN overshoot did not recur - and yaw proves it twice

**The pitch target problem is gone.** No movement to a mid-stick angle, no push into the
stop, no `RTRQ` fault.

**And the log was not running the intended commissioning parameters.** It had
`MNT1_YAW_MIN = -20`, `MNT1_YAW_MAX = +15` - an ASYMMETRIC range, where the intended
configuration is `-15/+15`. Stock mid-stick on that range is

```
(0 + 1) * 0.5 * (15 - (-20)) + (-20) = 17.5 - 20 = -2.5 deg
```

so pre-`Rev4` firmware would have commanded yaw to -2.5 deg, and `DYAW = 1` would have put
+2.5 on the motor. **Rev4 commanded exactly 0.** That is an unplanned but genuine second
hardware demonstration of `F2`, on a different axis and a different asymmetry from the one
that caused the original fault.

#### A33.3 Stabilisation, small angle

Operator rotated the aircraft by hand, roll then pitch then yaw. `SLEW` 2, `PVEL` 5, all
trims zero.

| test | aircraft | motor command | tracking RMS | peak | max torque |
|---|---|---|---|---|---|
| Roll 224-229 s | -1.909 to +0.274 | -1.819 to +0.290 | 0.105 | 0.206 | 0.022 Nm |
| Pitch 231-237 s | +0.358 to +3.341 | +0.355 to +2.556 | 0.279 | 0.634 | 0.032 Nm |

Roll and pitch oppose the aircraft correctly once the direction transform is applied.

**THE EARTH-FRAME RESIDUAL IS NOT TRACKING ERROR.** Estimated residual RMS was 0.499 deg
for roll and 0.793 for pitch, against motor tracking RMS of 0.105 and 0.279. **`SLEW` = 2
deg/s is the binding constraint**, not the controller: a hand-rotation outruns a 2 deg/s
command limiter, and the gap between the two numbers is mostly that limit.

**Yaw, 238.7-244 s, is BODY-FRAME zero and that is intended.** Heading went 300.14 ->
294.56 deg; the yaw command stayed **exactly 0** and the motor stayed within -0.524 to
+0.628, RMS 0.236, returning to zero afterwards. The mount holds straight ahead relative to
the airframe. It is NOT earth-frame heading stabilisation and must not be read as it.

Final stationary window, 245-252 s: tracking RMS **0.0116 / 0.0130 / 0.0117 deg**, peak
0.036 / 0.049 / 0.022. Max torque over the whole RUN interval 0.022 / 0.071 / 0.085 Nm.

**All of this is derived from GIMB feedback against time-aligned ATT records. It is not an
independent optical or payload-IMU pointing measurement**, so it bounds what the control
loop did, not where the antenna actually pointed.

#### A33.4 Status

**HARDWARE-VERIFIED by this run:** three-axis sequential Pos-Vel homing; endpoint detection
and reconfirmation; hardware midpoint re-zeroing; **calculation of the measured-travel
`MARG`-adjusted RUN limits**; `HOMING -> ALIGN -> RUN`; **no recurrence of the unintended
pitch RUN target**; roll and pitch stabilisation direction and small-angle response; yaw
body-frame zero holding; stationary position holding.

**STILL HARDWARE-VERIFIED from `Rev3`, preserved:** `RTRQ` 0.6 Nm fault detection, all-axis
disable on FAULT, homing origin invalidation.

**NOT HARDWARE-VERIFIED, and this run does not make them so:**

- **Extreme-command enforcement of the RUN soft limits.** Nothing commanded near +-24.78.
  The limits were *calculated* and *reported* correctly; they were never *tested* by a
  command that tried to exceed them. That is SITL evidence only (`A32.6` D and E).
- **Live PNU trim adjustment** - all trims were zero throughout.
- **Full-bandwidth stabilisation performance** - `SLEW` 2 deg/s and hand rotation only.
- **Flight performance** - this is a bench run.
- **Independent overtorque protection on the ACTIVE HOMING AXIS.** `RTRQ` has still only
  ever fired in RUN. `run_torque_watch()` skips `_homing_axis` while `homing_in_seek()` is
  true, across all six homing phases.

**`GIMBAL-006` REMAINS OPEN.**

### A32 / GIMBAL-012 - all three axes homed, then RUN drove pitch into its stop, 2026-12-18

Log `2026-12-18 19-26-41_Homing02.bin`, firmware `5a793b8b` (Rev3). **Operator-supplied
hardware analysis; these logs were not reprocessed here.**

#### A32.1 Homing: PASS, all three axes, for the first time on hardware

| axis | CW | CCW | travel | midpoint |
|---|---|---|---|---|
| Roll | +29.83 | -29.76 | 59.59 | +0.048 |
| Pitch | +33.49 | -25.77 | 59.26 | **+3.863** |
| Yaw | +19.87 | -20.52 | 40.39 | -0.325 |

Started 14.551 s, complete 216.881 s, `HOMING -> ALIGN -> RUN`. Endpoint reconfirmations
within about 0.02 deg. Midpoint re-zeroing accepted on all three axes - the `ZERO` phase's
`queue_zero()` followed by the `VERIFY` read-back.

**Pitch's midpoint is +3.863 deg, not near zero.** The mechanical centre really is offset
from where the mount powers up, which is what the search exists to find and what
`GIMBAL-007` is about. Roll and yaw came out near zero by luck of installation.

**MARK PASS:** three-axis Pos-Vel homing, midpoint re-zeroing, endpoint reconfirmation,
RUN entry. The `A30` and `A31` endpoint corrections are now hardware-validated end to end.

#### A32.2 The unintended pitch target: CONFIRMED, source-traced, arithmetic exact

The operator's hypothesis was right in every part.

`AP_Mount_Backend::get_rc_input()` returns 0 for an axis with no `RCn_OPTION` assigned.
**That zero is not "no input" - it is MID-STICK**, and
`update_mnt_target_from_rc_target()` feeds it into

```
angle = (in + 1) * 0.5 * (max - min) + min
```

which is **the midpoint of the configured range**. With `MNT1_PITCH_MIN/MAX` of `-90/+30`:

```
(0 + 1) * 0.5 * (30 - (-90)) + (-90)  =  60 - 90  =  -30.000 deg
```

Roll (`-30/+30`) and yaw (`-20/+20`) are symmetric, so their midpoint is zero. **That is
why only pitch moved**, and the two stationary axes are the control case.

Then `set_target()`: stabilisation subtracts the aircraft's +0.33 deg, giving -30.33; the
nominal `MPIT` clamp pulls it to exactly -30.000; `DPIT = 1` gives `dir = -1`, so

```
motor = offset + dir * (-30) = 0 + 30 = +30.000
```

**The exactness of +30.000 is itself evidence the MPIT clamp was binding** - unclamped it
would have been +30.33. The ramp is `advance_commanded()` at `SLEW`: 216.891 to 231.891 is
15.000 s for 29.98 deg, **1.999 deg/s**, and the operator's two intermediate samples match
to 0.002 deg.

**NOT a defect, though it looks like one:** `latch_mid_offset()` has no production caller,
so `_mid_offset_rad` stays 0. That is correct. The midpoint is applied as a **hardware
re-zero** of the drive, not as a software offset, which is why `Pos` read -0.001 at RUN
entry and why the stops sit at +-29.63 rather than +33.49/-25.77 afterwards.

#### A32.3 The clamp was outside the real travel, on two axes

| axis | measured half | nominal | `MNT1_*_MIN/MAX` | clamp vs the real stop |
|---|---|---|---|---|
| Roll | 29.80 | 30 | +-30 | **0.20 deg OUTSIDE** |
| Pitch | 29.63 | 30 | -90/+30 | **0.37 deg OUTSIDE** |
| Yaw | 20.20 | 20 | +-20 | 0.20 inside |

**Roll had the same latent fault and escaped only because its target was zero.** `MARG`
already exists for exactly this and its own documentation says "Keep MNT1_ROLL/PITCH/YAW_
MIN/MAX consistent with this; they are not derived from it." Nothing enforced that.

#### A32.4 RTRQ: PASS on hardware

0.608 Nm against `RTRQ` 0.600 at 234.571 s. `RUN -> FAULT`, all three drives disabled,
`clear_origin_state()` cleared `_homed_this_boot` so re-homing is required. First hardware
confirmation of the abnormal-torque protection.

**`GIMBAL-006` STAYS OPEN, and this does not weaken that.** `RTRQ` fired in RUN, where
every axis is supervised. It would NOT have fired during a homing seek: `run_torque_watch()`
skips `_homing_axis` while `homing_in_seek()` is true, which covers all six homing phases.
A working protection in one state is not a verified continuous torque limit, and nothing
here measured what the drive actually applies.

#### A32.5 The corrections

**Commissioning parameters** - recorded as a commissioning configuration, not as changed
stock defaults for other mount backends:

| parameter | value |
|---|---|
| `MNT1_DEFLT_MODE` / `MNT1_RC_RATE` | 3 / 0 |
| `MNT1_ROLL_MIN/MAX` | -25 / +25 |
| `MNT1_PITCH_MIN/MAX` | **-25 / +25** |
| `MNT1_YAW_MIN/MAX` | -15 / +15 |
| `CAN_D1_PNU_MRLL/MPIT/MYAW` | 30 / 30 / 20 |
| `CAN_D1_PNU_MARG` | 5 |

**F1, the measured RUN soft limit.** `run_limit = MIN(nominal, measured_half) - MARG`,
latched per axis as that axis finishes `VERIFY`, cleared with the origin.

```
Roll  +-24.80    Pitch +-24.63    Yaw +-15.00
```

Symmetric, and that is exact rather than approximate: the midpoint is the arithmetic mean
of the two endpoints and the drive has just been re-zeroed on it, so the two sides are
equal **by construction**. Storing them independently would store the same number twice.

**`MARG` IS APPLIED EXACTLY ONCE.** `homing_travel_plausible()` also reads it, to ask
whether a SWEEP was big enough - a different question at a different time - and neither
reads the other's result. Verified by test `S5_35`.

Applied **after** stabilisation, after `MNT1_*_MIN/MAX`, after the trim, after the nominal
clamp and after the transform into the motor frame, because it is the only bound in the
chain that was measured on this mount. Enforced in `set_target()` AND again in
`send_motion()`, which is the only function that builds a motion frame.

**RUN ONLY.** Homing drives deliberately into the stops; clamping it would destroy the
measurement the limit is made from. And when homing was required but no limit was
measured, `send_motion()` **transmits nothing** rather than falling back to the nominal
limit - in Pos-Vel the drive holds its last position, which is inside the travel.

**F2, zero for an unassigned RC axis.** Per axis, RC targeting only, `ANGLE` targets only:
roll and pitch earth-frame zero, yaw body-frame zero. Stabilisation is untouched - this
substitutes a target and nothing else, and is explicitly NOT `NEUTRAL` mode, which switches
stabilisation off. An axis whose channel IS assigned but reading nothing is an RC failure
and keeps the existing `in_rc_failsafe()` and `NEUTRAL_ON_RC_FS` behaviour, unchanged.

#### A32.6 Verification

Serialized, one run per `vcan0`, explicit wall-clock timeout, terminal state read from the
statustext or the scenario's own verdict. Aircraft parameter set, `PMAX`/`VMAX`/`TMAX`
matched on both sides.

| | case | result |
|---|---|---|
| A | asymmetric pitch range, no RC assigned | pitch **0.060** - was the motor +30 that hit the stop |
| B | commissioning limits | 0.070 / 0.060 / -0.000, all at the midpoint |
| C | simulated lean, `AHRS_TRIM_Y` +0.1 | **-5.670**: mount bf +5.73 against a -5.73 lean, motor-frame by `DPIT` |
| D | MAVLink -80 deg, past every limit | **25.000**, the measured limit |
| E | **measured travel narrower than nominal** | travel 41.40, half 20.70, **limit 15.72 where nominal gives 17.00** |
| F | RC on pitch only | pitch tracks to -19.94 (0.80 stick of 25 deg); **roll and yaw stay at zero** |
| G | trim at 2 Hz | 10 deg trim -> -9.94; 30 deg trim -> **-25.000**, so the clamp is after the trim |
| H | ordinary MAVLink targeting | -10 deg -> 10.060 |
| I | origin invalidation | `RTRQ` scenario: `origin lost (motors disabled), homing required` |
| J | the nine `A31` homing cases | all reproduce: 34.67 / 30.03 / 49.18 / 18.53 s against `A31`'s 34.7 / 30.1 / 49.2 / 18.5 |

**E IS THE ONLY CASE THAT PROVES THE RULE.** A, B, D and G all land where nominal and
measured coincide, because the fake's travel matches its nominal limit. Only E has them
differ, and there the measured side won.

245 C++ tests and 153 Python tests pass.

**FOUR OF THESE CASES FAILED FIRST TIME AND ALL FOUR WERE THE TEST, NOT THE FIRMWARE** -
recorded because the pattern is the lesson. C asserted a mount-frame number against a
motor-frame probe. E hard-coded 15.00, ignoring that the fake models a COMPLIANT stop, so
the axis settles past its nominal limit by `|tau|/stiffness` and the FC measures that
deflected position - the same +1.4 deg that makes every 60 deg axis measure 61.4. F
asserted full stick at an assumed 1100-1900 RC range, then measured 10 s after the
overrides had expired. Each is now DERIVED - from the firmware's own reported travel, from
the actual RC calibration - rather than predicted. A test that asserts a number you
predicted tests your arithmetic; one that asserts a rule tests the system.

### A31 - the travel gate had a second door: residual torque, 2026-12-18

**`A30` gated the dwell and left the torque path open.** The reasoning was that torque is
independent evidence of contact. It is - but not about the stop the axis is heading for, if it
is still leaning on the one behind it.

#### A31.1 Roll homed on hardware; pitch found the hole

**ROLL SUCCEEDED, and this is the first hardware validation of the `A30` correction.** Firmware
`c6ccf9e9`, log `2026-12-18 18-22-13_Homing01.bin`: CW +34.58, CCW -25.01, travel 59.59 deg,
midpoint +4.78, peak torque 0.105 Nm, homing complete at 90.054 s, and the post-homing hold held
to about +/-0.04 deg through the whole of pitch's attempt. The dwell-based endpoint correction
works on real drives.

**The midpoint is +4.78 deg, not near zero.** The mount's mechanical centre is offset from where
it powered up, which is exactly what the search exists to find and what `GIMBAL-007` is about.

**PITCH FAILED**, having completed SEEK_CW, BACKOFF_CW and RESEEK_CW normally:

| time | phase | pos | cmd | torque |
|---|---|---|---|---|
| 110.374 | RESEEK_CW | 33.494 | 34.494 | +0.1978 |
| 110.394 | RESEEK_CW | 33.494 | 34.494 | +0.2027 |
| 110.414 | RESEEK_CW | 33.494 | 34.494 | +0.2076 |
| 110.434 | **SEEK_CCW** | 33.517 | 32.517 | +0.2076 |
| 110.454 | SEEK_CCW | 33.494 | 32.494 | +0.2125 |
| 110.474 | FAULT | 33.517 | 32.517 | +0.2076 |

About 50 ms after the reversal, with 0.023 deg of movement, the CW stop was accepted as the CCW
endpoint. **`A30`'s separation check caught it** - the candidate was ~0 deg from the CW endpoint -
so the aircraft faulted safely instead of backing off into its own stop. That check doing its job
is the only reason this is a bug report rather than a second overtorque event.

#### A31.2 The counters were reset. The samples were fresh.

`homing_set_phase()` calls `torque_confirm_reset_all()`, so nothing was inherited from RESEEK_CW.
**Five NEW readings of the residual contact confirmed `HTRQ` in about 50 ms** at the drives'
roughly 100 Hz answer rate - GIMB's 50 Hz logging cannot resolve the individual samples, but the
window is right. The stationary test below the confirmation then passed, because the axis really
was stationary. Both halves of the torque path were satisfied by an axis that had gone nowhere.

**Torque at the stop being LEFT is evidence about that stop.** What makes a reading evidence
about the next stop is that the axis went there first.

#### A31.3 The correction

**The travel prerequisite now covers both paths.** Neither the dwell nor the torque confirmation
may accept an endpoint until the axis has travelled `HRTOL` in the commanded direction since the
phase began. **And the torque evidence is dropped at the moment the gate opens**, for the same
reason `A30` re-armed the dwell there: every sample in the counter was taken while the axis leaned
on the stop it has only now left, and letting them count would hand back exactly what the gate
took away.

**THIS IS NOT A TORQUE PROTECTION AND MUST NOT BE READ AS ONE.** The gate decides what counts as
an ENDPOINT. Nothing about what bounds a push has changed, and the exact picture matters:

| while the gate is shut | what supervises the pushing axis |
|---|---|
| SEEK_CW / SEEK_CCW / RESEEK_* | **the 4500 ms start window, and nothing else** |
| BACKOFF_CW / BACKOFF_CCW | the start window **and** the contact-release check, 500 ms at `HTRQ` |
| the other two axes, throughout | `RTRQ` supervision, as always |

**`RTRQ` supervision does not watch the homing axis during its own homing.** `homing_in_seek()`
covers all six phases, and `run_torque_watch()` skips `_homing_axis` while it is true. That is
PRE-EXISTING and deliberate - contact is the point of a seek - and `A31` neither tightens nor
weakens it. But it means the honest answer to "what stops a blocked axis pushing" during a seek is
the 4500 ms window, not an overtorque limit. A genuine obstruction fails in 4.5 s rather than
after a 62 s sweep, which is the improvement; it is not the verified torque protection
`GIMBAL-006` is still open for.

Unchanged by `A31`: `HTRQ` 0.2, `RTRQ` 0.6, `HVEL` 2, `HRTOL` 0.5, the 4500 ms window, the travel
plausibility bounds, MIT, and the GCS compatibility work.

#### A31.4 Verification

**The defect reproduces against the Rev2 binary** - `--stall-torque 0.25 --reversal-stick 300
--reversal-torque hold`, which holds an axis for 300 ms after a reversal with the contact torque
still reading:

```
[31.121] PNUGimbal: roll endpoint at 0.246 Nm, 30.72 deg    <- RESEEK_CW takes the CW stop
[31.207] PNUGimbal: roll endpoint at 0.246 Nm, 30.72 deg    <- SEEK_CCW takes THE SAME POSITION
[31.207] CRIT PNUGimbal: roll CCW at 30.72 is 0.0 from CW, need 50.0-63.0
```

86 ms apart, five fresh samples at the fake's 50 Hz - the aircraft's ~50 ms at ~100 Hz.

**With the fix, the same plant completes**: roll, pitch and yaw all homed, travel 61.4 / 61.4 /
41.4, mid -0.0, RUN at 193.3 s - and the genuine endpoints were still found by the TORQUE path at
0.246 Nm, so gating it has not disabled it.

#### A31.5 The matrix, re-run against the gated build

Serialized, one run per `vcan0`, explicit wall-clock timeout, terminal state detected from the
statustext rather than from an exit code. All eight `A30` cases plus the new one:

| | case | plant | result | `A30` |
|---|---|---|---|---|
| A | normal, torque at the stop | `0.25` | COMPLETED 189.8 s | 189.7 |
| B | stationary 1500 ms after each reversal | `0.11 stick 1500` | COMPLETED 216.4 s | 216.1 |
| C | blocked for ever after reversal | `0.11 stick -1` | `did not release CW stop in 4500 ms`, 34.7 s | 34.7 |
| D | genuine endpoint BELOW `HTRQ` | `0.11` | COMPLETED 198.3 s | 198.3 |
| E | contact never releases | `0.25 stick 5000 hold` | `still 0.246 Nm after backoff`, 30.1 s | 30.1 |
| F | obstruction short of the stop | `0.11 travel -1:30` | `CCW 31.6 from CW, need 50.0-63.0`, 49.2 s | 49.3 |
| G | reconfirm after backoff | `0.11 stick 600` | COMPLETED 205.3 s | 205.6 |
| H | boots on the stop it must seek | `0.11 travel -60:0` | `did not set off CW in 4500 ms`, 18.5 s | 18.5 |
| **I** | **residual torque at the reversal** | **`0.25 stick 300 hold`** | **COMPLETED 193.3 s** | **reproduces the defect pre-fix** |

**D is the case that proves gating the torque path has not made the dwell carry everything
improperly, and E is the case that answers the brief's third requirement directly:** there the
axis never travels at all, so the gate stays shut for the whole phase, and the backoff
contact-release check still fires at 30.1 s. The gate does not suppress it.

**B and I together are the pair that matters.** Both stall after a reversal; B at a tenth of
`HTRQ` and I at more than `HTRQ`. Before this change the first completed and the second produced a
false endpoint. Now both complete, and the difference between them no longer decides anything.

195 unit tests (+4) and 153 Python tests pass.

### A30 - stage 5 meets the hardware: a parameter conflict, then a false endpoint, 2026-12-18

**Two separate faults on the first two hardware boots with `CAN_Dn_PNU_HOME = 1`.** The first
stopped the gimbal existing at all; the second let homing run and accept a stop the axis had
never left. Neither had appeared before because every earlier hardware run had homing OFF.

#### A30.1 `PNU_GZRO = 1` with `PNU_GRUN = 0` refuses the whole gimbal backend

**Symptom.** `PNUGimbal: no gimbal on CAN, check CAN_Dn_PNU_OPTS bit 1` at 10.469 s, zero GIMB,
GHLD and GTMP records, no state machine and no homing - with `CAN_D1_PNU_OPTS = 2` correct and
the bus healthy. The message named the wrong parameter: `OPTS` was right.

**Cause, and it is a parameter conflict rather than a defect.** `init()` refuses:

```
if (_zero_diag_enabled && !_run_probe_enabled) {
    _frontend.set_init_error("PNU_GZRO needs PNU_GRUN = 1");
```

`init()` returning false makes `add_backend()` delete the object and leaves `_gimbal` null, so
`AP_Mount_PNUGimbal` finds nothing and says so. **The chain is `GMOV` -> `GZRO` -> `GRUN`, and
`GRUN = 1` is itself refused when `HOME = 1`** (`"PNU_GRUN needs PNU_HOME = 0"`). Turning homing
on therefore made a retained C2-B `GZRO = 1` unsatisfiable: it demands `GRUN`, and homing forbids
it. Every previous hardware run was `GRUN 1 / GZRO 1 / HOME 0`, a consistent set.

**Reproduced in SITL** with the aircraft's exact parameter set, and cleared by `GZRO = 0` alone:

| `GZRO` | reported at boot |
|---|---|
| 1 | `PNU_CAN: CAN_D1 no backends (PNU_OPTS=2)` then CRITICAL `PNU_GZRO needs PNU_GRUN = 1` |
| 0 | `PNU_CAN: CAN_D1 Gimbal ready, no PMU` |

**Fix: a parameter change, `CAN_D1_PNU_GZRO = 0`.** No code change. For production Pos-Vel homing
the whole C2-A/C2-B group must be off: `GRUN 0`, `GZRO 0`, `GMOV 0`, `GCMI 0`.

**The firmware had already said this.** `report_startup()` prints the init error at CRITICAL once
a GCS is listening, and `GCS_SEND_TEXT` writes MSG to dataflash. What it did NOT do is reach the
operator through the message that was actually noticed - `AP_Mount_PNUGimbal`'s, which names
`PNU_OPTS` and cannot see the real reason. That is a diagnostic gap, recorded and not yet closed.

#### A30.2 Production INIT succeeds on hardware - the wake-frame proposal is WITHDRAWN

With `GRUN = 0`, `enter_init()` sends CLEAR and ENABLE only; the `GRUN = 1` branch additionally
sends per-axis Pos-Vel(0,0) probes. Since the operator's own bench finding was that the GL60 II
produces no continuous feedback until a Pos-Vel command is sent, I predicted INIT would time out,
and a SITL run with the fake set to `posvel-only` did exactly that.

**The hardware disagreed, and the hardware wins.** 2026-12-18: INIT at 14.417 s, valid feedback
from all three axes at 14.435 s - 18 ms later, before any motion command - all motors enabled by
14.535 s, `INIT -> HOMING`. **The prediction was wrong and the proposal is withdrawn.** The
`posvel-only` model overstates how silent the drive is; what the bench observed was about
CONTINUOUS feedback, not about the first frame.

#### A30.3 The false endpoint: an angle-only dwell accepted a stop the axis had not left

**Hardware, 2026-12-18, roll, `GZRO = 0`:**

| phase | window | start | end | peak torque |
|---|---|---|---|---|
| SEEK_CW | 14.535-40.035 | -13.277 | +34.583 | 0.105 |
| BACKOFF_CW | 40.035-41.996 | +34.583 | +33.391 | 0.110 |
| RESEEK_CW | 41.996-43.956 | +33.391 | +34.583 | 0.110 |
| **SEEK_CCW** | **43.956-44.956** | **+34.534** | **+34.583** | **0.110** |
| BACKOFF_CCW | 44.956-47.225 | +34.534 | +34.608 | 0.203 |

ending `roll still 0.202 Nm after backoff` -> `HOMING -> FAULT (homing failed)`.

**SEEK_CCW ran for exactly 1.000 s - exactly `HSTL` - travelled 0.049 deg, and advanced with
torque at 0.042 Nm, a fifth of `HTRQ`.** In Pos-Vel the dwell was an INDEPENDENT acceptance path:

```
const bool stalled = homing_stalled();
if (!homing_posvel()) {
    return stalled;             // MIT: angle only, exactly as before
}
if (stalled) {
    return true;                // ...and Pos-Vel too, with no torque and no travel
}
```

`homing_stalled()` asks whether the axis has moved less than `HDLT` in `HSTL`. It never asks
whether it ever started. An axis resting on the stop it was just told to LEAVE satisfies it.

**Why it stays still, and this part is verified from source rather than guessed.** On every phase
change `homing_set_phase()` re-seats the leash on the measurement, and `homing_ramp()` clamps the
command to measured +/- `AP_PNUGIMBAL_HOMING_LEAD_DEG`. The hardware numbers confirm it to the
decimal: SEEK_CCW commanded 33.56 against 34.56 measured, BACKOFF_CCW 35.58 against 34.58 - 1.00
deg either side. The leash bounds position error, which bounds the drive's restoring effort, so
reversing off a loaded stop is SLOW BY DESIGN, and `HSTL` is short next to it.

**HYPOTHESIS, not finding.** The torque decay from 0.110 to 0.042 Nm while the position held is
consistent with the drive unwinding integral state against the stop, but nothing in the FC can
observe the drive's internal loop and no vendor documentation exists. The leash explanation above
is sufficient on its own and the correction does not depend on the PI story being true.

**Everything after the false endpoint followed mechanically.** A CCW endpoint recorded at +34.583
meant BACKOFF_CCW backed off FROM a CCW stop, i.e. commanded further INTO the CW stop the axis was
resting on. **The overtorque protection then worked correctly** - it caught the consequence.

#### A30.4 And torque confirmation never fired at a real stop

SEEK_CW and RESEEK_CW also terminated on the dwell: peak torque 0.105 and 0.110 Nm against
`HTRQ = 0.2`. **The evidence stage 5 designed as primary is not being produced by this hardware**
- the leash pins the error at 1.0 deg and the drive settles near 0.11 Nm - so the angle-only path
is carrying all endpoint detection. Those two phases happened to be right; SEEK_CCW was the same
logic being wrong. `HTRQ` was NOT raised: that would tune a threshold to mask a missing
precondition. It means the travel gate below is not belt and braces, it is the only evidence left.

#### A30.5 The correction

**One: the directional travel prerequisite.** In Pos-Vel the dwell may accept a stop only once the
axis has travelled `HRTOL` IN THE COMMANDED DIRECTION since the phase started. Signed, because a
drive creeping the wrong way must not satisfy a test about approaching the opposite stop. MIT
returns before any of it and keeps the rule it was flown with.

`HRTOL` costs no new parameter and `init()` already refuses a configuration where it is not
smaller than the backoff distance - the shortest travel any seek legitimately makes - so a RESEEK
can always satisfy it. 0.5 deg against a 1.2 deg roll backoff, a 0.8 deg yaw backoff, and five
times `HDLT`. The hardware false endpoint travelled 0.049 deg, a tenth of it.

**Two: the dwell starts where the axis sets off**, not at the phase boundary. Time spent
stationary before departure is not evidence about a stop not yet approached.

**Three: a bounded start window.** `lead/HVEL + 2 x HSTL + SLACK_MS` - 4500 ms at the shipped
defaults - applied to the seeks AND to the backoffs, which are the same reversal off a loaded
stop. Waiting for the sweep timeout instead would leave a jammed axis pushing for 62 s. Every term
is an existing quantity and it scales with the operator's own `HVEL` and `HSTL`.
**NOT VALIDATED ON HARDWARE**: the one recorded reversal was cut short by the defect this bound
exists to catch, so 4500 ms is a margin over a lower bound, not over a measurement.

**Four: the opposite endpoint is judged against the first one when it is proposed.** Appendix 1
item 5's bounds - `2 x (mech - MARG)` to `nominal + HTOL` - are extracted into
`homing_travel_plausible()` and asked at the moment a CCW candidate appears, whichever path
produced it, instead of only after both endpoints have been found AND reconfirmed. On 2026-12-18
that was four phases and two and a half seconds of pushing into a stop too late.

**Five: the dwell path now says so.** It used to accept an endpoint in complete silence while the
torque path announced itself, so a log showed a phase change with nothing to say which had caused
it - and the false endpoint left no trace at all until the fault it eventually produced.

**An accepted consequence.** An axis that boots resting on the stop it is told to seek first can
no longer accept that stop: it cannot travel, and on this hardware torque will not reach `HTRQ`.
It fails on the start window with a clear diagnostic. That is correct - it is indistinguishable
from a jam - and better than accepting whatever angle the mount woke up at.

#### A30.6 SITL verification, eight cases, each run alone in its own directory

**The defect reproduces before the fix.** Pre-fix binary built from `5628408800`, the fake held
1500 ms at each reversal, stall torque 0.11 Nm - the hardware's own figure, below `HTRQ`:

```
[14.022] PNUGimbal: INIT -> HOMING (all axes enabled)
[96.955] CRIT PNUGimbal: homing roll axis backoff CCW: backoff did not move
```

Roll reached the CW stop, backed off, reseeked, then SEEK_CCW accepted a false endpoint AT THE CW
STOP after the 1000 ms dwell - and BACKOFF_CCW spent 62 s pushing back into the stop it had never
left. The same sequence as the aircraft, which died a little earlier only because its torque
reached `HTRQ` during that backoff and the contact-release check caught it first.

**After the fix.** Every run uses the 2026-12-18 hardware parameter set with `PMAX`/`VMAX`/`TMAX`
matched on both sides - `HVEL 2`, `HTRQ 0.2`, `RTRQ 0.6`, `HSTL 1000`, `HDLT 0.1`, `HTOL 3`,
`HRTOL 0.5`, `GDLY 14000`:

| | case | plant | result |
|---|---|---|---|
| A | normal homing, torque at a stop above `HTRQ` | stall 0.25 Nm | **completes**, RUN at 189.7 s. Travel 61.4 / 61.4 / 41.4, mid -0.0 |
| B | **stationary longer than `HSTL` after reversal, then normal travel** | stick 1500 ms, stall 0.11 | **completes**, RUN at 216.1 s |
| C | blocked indefinitely after reversal | stick forever, stall 0.11 | `roll did not release CW stop at 30.31 deg in 4500 ms` -> `backoff did not set off`, at 34.7 s |
| D | torque below `HTRQ` at a genuine endpoint | stall 0.11 Nm | **completes**, RUN at 198.3 s |
| E | residual torque at the previous endpoint after reversal | stick 5000 ms hold, stall 0.25 | `roll still 0.246 Nm after backoff` -> `contact did not release`, at 30.1 s |
| F | false opposite endpoint, obstruction short of the real stop | roll stops `-1:30` | `roll CCW at -1.32 is 31.6 from CW, need 50.0-63.0` -> `CCW endpoint too close to CW, obstructed?`, in **seek CCW** at 49.3 s |
| G | repeated endpoint confirmation after a normal backoff | stick 600 ms, stall 0.11 | **completes**, RUN at 205.6 s |
| H | startup already at a mechanical endpoint | roll stops `-60:0` | `roll did not set off CW from -0.00 deg in 4500 ms`, at 18.5 s |

**B is the one that matters most.** The axis was stationary for longer than the dwell at EVERY
reversal and homing still completed, with the dwell path carrying every endpoint because torque
never reached `HTRQ`:

```
roll endpoint at  30.31 deg, 30.32 travelled, 0.109 Nm
roll endpoint at  30.31 deg,  1.22 travelled, 0.109 Nm     <- reseek, one backoff
roll endpoint at -30.32 deg, 60.63 travelled, 0.109 Nm
roll endpoint at -30.32 deg,  1.20 travelled, 0.109 Nm
```

The reseek travel of 1.20-1.23 deg against the 0.5 deg threshold is the design claim measured:
a backoff always clears it. G shows the two approaches to each stop agreeing to 0.01 deg.

**F is not caught by the travel gate** and is not meant to be - the candidate travelled 31.6 deg
and stalled honestly. It is the separation check that rejects it, which is why that check had to
apply to both acceptance paths rather than only to the dwell.

**TWO RUNS WERE DISCARDED, NOT REPORTED.** The first F and H attempts passed `--travel -1:30,...`
positionally; argparse read the leading minus as an option, `fake_gimbal.py` exited, and the FC
reported `INIT -> FAULT (init timeout, no feedback)`. That is the harness failing to start, not a
firmware result. Rerun with `--travel=`.

#### A30.7 A fault in the test rig, found while verifying this

`run_all3.sh` never passed `PMAX`, `VMAX` or `TMAX` to the fake gimbal. A parameter file setting
`CAN_D1_PNU_PMAX = 1.2` - the hardware value - left the fake on its default 12.5, **so the FC
commanded and read every position through a factor of ten and nothing anywhere reported a
problem.** That is precisely the silent rescaling the protocol note warns about, reproduced inside
the test rig. Two reproduction runs were void and were discarded rather than reported.

Fixed where it cannot recur: `--p-max`, `--v-max` and `--t-max` now set the FC parameter AND the
fake's flag from one place, the same rule `--gimbal-mode` already enforced for the mode bits.

### A29 - GIMBAL-005a stage 5: Pos-Vel homing, torque supervision and trim, 2026-12-17

**What landed.** The five things stage 5 needed, built on the existing machinery rather than
beside it. Implementation and SITL only - **no hardware has run any of this.**

**A29.1 Pos-Vel homing.** `homing_supported()` accepted MIT alone, because MIT is the only mode
in which the host bounds the push into a stop: the seek carries `kp = 0`, so at stall the torque
settles at `HKD * HVEL` and stays there however long the axis is jammed. Pos-Vel has no such
bound - the cascaded loop is the drive's and the CAN frame cannot cap its output - so it needed
a different one before it could be allowed to home at all.

**THE LEASH IS THAT BOUND, and it is the substantive part of this change.** The commanded angle
may never lead the last valid feedback by more than `AP_PNUGIMBAL_HOMING_LEAD_DEG`, and it
advances only when a NEW frame says the axis moved. Blocked, the command stops one lead ahead,
the position error settles there, and the torque settles with it. Advancing on evidence rather
than on time is deliberate: a time-based ramp would walk away from an axis nobody could see
during a feedback outage.

**Why one degree.** Two hardware numbers from different axes, so an ORDER-OF-MAGNITUDE ESTIMATE
and not a measurement: C2-B roll at `SLEW 2` peaked at **0.2014 deg** of tracking error, and
reported pitch torque across 18 movement tests peaked near **0.042 Nm**. That puts the drive near
**0.2 Nm per degree** of position error, so a one-degree leash settles blocked torque in the
region of the 0.2 Nm `HTRQ` default - leash and detector arrive at the same place. It is also ten
times `HDLT`, so a leashed command still produces motion the stall detector can resolve.
**CONFIRM ON THE BENCH BEFORE ANY POWERED STOP.**

**The phase machine is untouched** - same six sweep phases, same backoff, same independent
reconfirm, same `HTOL` travel validation, same midpoint latch. Only the command and the endpoint
test changed.

**A29.2 The endpoint test is two tests in Pos-Vel and one in MIT.** Angle-only stall detection is
Appendix 1 item 4 and still always runs; in MIT it remains the whole test, unchanged. In Pos-Vel
it is joined by `HTRQ` confirmed on five distinct samples **AND** the axis not moving. The
conjunction matters: torque alone is not an endpoint, because a leashed ramp dragging a payload
up against gravity loads up without having hit anything. Requiring both separates "this is hard
work" from "this has stopped going anywhere".

**Appendix 1 item 4 is not overruled.** It says the overcurrent, undervoltage and overload STATUS
CODES are emergency stop conditions rather than endpoint criteria, and that is honoured exactly
as before - any fault status still aborts. A reported torque MAGNITUDE under a bounded command is
a different measurement from a drive-raised fault flag.

**A29.3 Five distinct samples, not a timer.** `TORQUE_CONFIRM_SAMPLES = 5`, a fixed constant per
PNU. The counter advances only when `frame_cnt` moves, so re-reading one frame on a later tick is
not a second piece of evidence - the same rule `homing_stalled()` already runs on. Evidence must
be CONSECUTIVE: anything under threshold, stale, invalid or non-finite returns the count to zero.
At ~100 Hz five samples is about 50 ms; against the 0.183 Nm/s rise rate from the one recorded
blocked-axis event that is under 0.01 Nm of overshoot. **The 1000 ms `HSTL` dwell is deliberately
NOT used for this** - a second of continued contact at that rate would add 0.183 Nm.

**A29.4 Contact release is verified, not assumed.** On detection the command re-seats on the
measurement on that tick, dropping the position error and the drive's reason to push. Backoff
then checks it: still over `HTRQ` after `AP_PNUGIMBAL_RELEASE_MS`, and the sequence aborts rather
than driving the next approach into a payload already pressing on something.

**A29.5 `RTRQ` supervision.** Confirmed abnormal torque on any axis faults the mount. It applies
in every state except an endpoint seek, where contact is the point - so the two axes being held
out of the way during someone else's sweep are supervised throughout, which is the collision the
mechanical limits exist to prevent. `RTRQ = 0` disables it.

**WHAT IT IS NOT.** Detection, not limitation. Nothing here bounds what the drive applies, and
the FAULT it raises **disables every motor** - on a gravity-loaded roll or pitch axis that
RELEASES the payload rather than holding it. That is existing fault behaviour and this change
does not alter it, but it is why `RTRQ` defaults well above anything the bench has measured in
normal movement. **GIMBAL-006 stays OPEN.**

**A29.6 Trim.** `TRRL`/`TRPT`/`TRYW`, indices 41-43, added once in `set_target()` - in the mount
frame, in front of the mechanical clamp and in front of the slew limiter, so a trim cannot
command past a hard stop and a trim CHANGE arrives slew-limited rather than as a step. Re-read at
2 Hz. **Homing never sees it**: the search writes `commanded` directly, so "no trim during the
endpoint search" is structural rather than a flag.

**A29.7 The stock neutral angles are blocked for this backend.** `MNT1_NEUTRAL_X/Y/Z` are an
ANGLE TARGET in stock AP_Mount - where the mount goes in NEUTRAL mode, and on RC failsafe if
`MNT1_OPTIONS` asks. PNU trim is an offset added to whatever is being pointed at, in every mode.
One parameter cannot honestly be both: it would be absolute in one mode, relative in every other,
and double-counted in NEUTRAL. So neutral for this mount is its own homed midpoint, and the stock
parameters are left alone - still readable, still meaning what they mean for every other backend,
simply not consulted here. Substituted in `update()` rather than `send_target_angles()`, because
the RC-failsafe path has relabelled its neutral angles as an ordinary ANGLE target by then.

**A29.8 The C2-B tracking checks needed no exclusion.** `c2b_supervise()` runs only in
`C2B_READY`/`C2B_MOVING`, states reachable only with `GRUN = 1` and `GMOV = 1`. The stage 5 path
runs at `GRUN = 0` and never enters them. Nothing was removed or weakened.

**A29.9 What was verified, and what was not.**

| | |
|---|---|
| Unit tests | **171 pass**, 153 existing + 18 new. The new ones cover the five-sample logic (four do not confirm, the fifth does, duplicates do not count, stale and invalid reset, disabled holds nothing, axes independent, sign-blind), the leash (bounded both directions, advances on frames not ticks, follows a moving axis, re-seats on overrun, carries HVEL) and trim (once, clamped, per-axis, midpoint untouched) |
| Python | **146 pass**, unchanged |
| SITL Pos-Vel homing | **PASS**, `HVEL` 10, `HTRQ` 0.2, fake stall torque 0.35 Nm, feedback 100 Hz. Three axes, both endpoints each, **every one found by the TORQUE branch** at 0.349 Nm, every one reconfirmed by the second approach, travel 62.0/62.0/42.0 deg against nominal 60/60/40 within `HTOL`, midpoint -0.0 on all three, `HOMING -> ALIGN -> RUN` in **35.0 s**, **no fault** |
| SITL MIT homing | **PASS, UNCHANGED.** Stock parameters: travel 60.6/60.6/40.5, mids -0.1, homed in 39.9 s - **identical to the 2026-12-06 stage 0 reference**, which is what says this change did not disturb the MIT path |

**NOT VERIFIED.** No hardware has run Pos-Vel homing, `RTRQ`, trim or the neutral block. The
leash constant is an order-of-magnitude estimate, not a measurement. The SITL plant reports a
knob value at a stop with no time constant and has no position loop, velocity PI or integrator -
a run against it is evidence about the FC's logic only, **never about drive behaviour**.

**A29.10 `HVEL` NEVER REACHED THE WIRE IN POS-VEL, AND THIS ENTRY PREVIOUSLY BLAMED THE WRONG
THING.** The first `HVEL = 2` attempts faulted on `backoff did not move`, and this entry recorded
the cause as the pre-existing angle-only stall detector mistaking slow motion for a stop. **That
explanation was wrong and is withdrawn.** `homing_stalled()` compares against `_stall_ref_angle_rad`,
a reference that only advances once displacement exceeds `HDLT`, so it measures ACCUMULATED travel
since the last reset, not per-sample increments: at 2 deg/s it accumulates 0.1 deg in 50 ms, far
inside the 1000 ms `HSTL` dwell. It does not false-stall, and `HDLT`/`HSTL` need no retuning.

**The real defect was in the send path.** `send_motion()` encoded every Pos-Vel frame as
`encode_pos_vel(target.position_rad, _posvel_speed_rads, data)` - the speed limit came from
`CAN_Dn_PNU_PVEL` unconditionally, so the homing approach speed `HVEL` was never transmitted.
Homing therefore ran at whatever the leash produced against the drive's position loop, capped by
`PVEL` (default **60 deg/s**): measured at ~8.9 deg/s, identically at `HVEL = 2` and `HVEL = 10`.
**The approach-speed parameter had no effect on the approach speed.** On hardware that would have
driven the payload at the normal-operation speed into its own mechanical stops.

**The fix** makes a POSITIVE velocity field the frame's speed limit and keeps zero meaning `PVEL`.
Homing is the only producer of a positive field; `AP_Mount_PNUGimbal` emits no rate and the slew
limiter passes that zero through, so every mount target still takes `PVEL` exactly as before - the
contract the existing "Pos-Vel takes its speed from PVEL; this field must stay zero" test guards.
Locked in by S5_19, which sweeps `HVEL` and requires the field to follow it rather than a constant.

**Measured, clean serialized run:** 1.92 / 1.91 / 1.91 deg/s on roll / pitch / yaw against
`HVEL = 2.00` commanded; full three-axis homing in 176.8 s where the unlimited path took 35.0 s.

**A note on how this was nearly missed.** The earlier contradictory measurements came from
overlapping SITL runs sharing `/tmp/pnu_all3` and the same ports - the same stale/concurrent
artefact hazard recorded for the bench builds. Serialize these runs and clear the directory
between them; a timing number from a contaminated run is not evidence.

**A29.13 MIT HOMING STILL FAILS AT `HVEL = 2`, AND THAT IS A PRE-EXISTING LEGACY-PATH LIMIT.**
With the A29.10 fix in place, a clean serialized run shows the two modes diverging at the same
2 deg/s: **Pos-Vel completes all three axes; MIT faults at 73.8 s on `backoff did not move`.**

It is not a stage 5 regression. `homing_seek()` routes MIT to `homing_command_velocity(axis,
+/-HVEL)`, byte-for-byte the pre-existing command, and MIT at its own default `HVEL = 10` still
homes in 39.9 s - identical to the 2026-12-06 stage 0 reference. The new torque watch cannot be
the trigger either: it skips the homing axis throughout `homing_in_seek()`, which includes both
backoff phases, and MIT's backoff impedance torque is ~0.017 Nm against an `RTRQ` of 0.6.

**I did not root-cause it, and I did not bisect it against the baseline commit** - that would mean
building the pre-stage-5 tree, and the directive preserves the MIT implementation rather than
changing a path that is hardware-referenced. What is established is the boundary: MIT is sound at
its default speed and unsound at 2 deg/s, by a mechanism that lives in the legacy path.

**Why this does not block stage 5.** The approved production mode is Pos-Vel for both homing and
RUN, MIT homing is retained only as legacy, and no MIT run is planned on hardware. Should MIT ever
be wanted at low speed, this needs root-causing first.

**A29.14 DIRECTION, ALL EIGHT COMBINATIONS.** `DRLL`/`DPIT`/`DYAW` are `0:Normal` and
`1:Reversed` and the frontend turns that into the +-1 this layer multiplies by. Nine unit tests
exercise every combination with an **asymmetric non-zero midpoint offset per axis**
(+7.5 / -4.25 / +11.0 deg), so a transform that only works at offset 0 cannot pass: round-trip
identity, reversal straddling the MIDPOINT rather than zero, the motor interval travelling with
the offset, rate and torque taking the sign but never the translation, feedback backing the
midpoint out, trim applied once upstream of the clamp, trim unable to command past a stop, and
the midpoint latch refusing outside HOMING or on invalid feedback.

**End to end with all three reversed:** travel 62.0 / 62.0 / 42.0 deg, mid -0.0 on every axis,
HOMING -> ALIGN -> RUN at 176.9 s, zero faults - identical to the normal-direction run, which is
the expected result and the point: **the endpoint search is encoder-frame and direction takes no
part in it.** Direction enters afterwards, mapping mount targets onto the measured midpoint.

**A29.15 TRIM ACTS, AND THE STOCK NEUTRAL ANGLES DO NOT - MEASURED.** From the fake gimbal's own
console rather than over MAVLink, because `GIMBAL_DEVICE_ATTITUDE_STATUS` is not in a stream this
scenario can rely on and the fake is ground truth for what the FC commanded:

| step | roll held |
|---|---|
| baseline, homed | -0.11 deg |
| `MNT1_NEUTRAL_X/Y/Z = 20 deg` | -0.07 deg |
| NEUTRAL mode itself | -0.08 deg |
| `CAN_D1_PNU_TRRL = 4.0` | **3.92 deg** |

The stock neutral angles move nothing, **including in NEUTRAL mode**, where stock AP_Mount would
point straight at them - neutral for this backend is its own homed midpoint. The PNU trim acts
within ~3 s of the parameter write, with no reboot, and no fault or re-zero followed.
`Tools/pnu/sitl_can/check_stage5_trim.py`.

**The refresh is 2 Hz and reads once per cycle.** `refresh_trim()` runs every driver tick and
reloads when `AP_PNUGIMBAL_TRIM_REFRESH_MS` (500 ms) has elapsed. A non-finite value, or one
outside the axis's mechanical limit, is **ignored rather than clamped**: clamping would leave the
mount pointing somewhere the operator never asked for while the parameter claimed otherwise.

**A29.16 RTRQ SUPERVISION, FAULT-INJECTED END TO END.** The fake gimbal was frozen so its
console owned the reported torque outright, and **-0.90 N.m** was driven onto roll alone while
the mount was homed and holding in RUN. The FC said:

```text
PNUGimbal: roll torque 0.901 Nm over 0.600 in RUN
PNUGimbal: RUN -> FAULT (abnormal torque)
PNUGimbal: origin lost (motors disabled), homing required
PNUGimbal: roll disabled (0x0) / pitch disabled (0x0) / yaw disabled (0x0)
PreArm: Mount: not healthy
```

Which settles six things at once: the threshold selected was `RTRQ` and not `HTRQ` because the
state was RUN rather than an endpoint seek; **a NEGATIVE torque tripped it, so the test is on
magnitude**; the report names the axis, the measured value, the threshold and the state; the
transition is a FAULT; **every** drive is disabled, not just the offending one; and the
session-local reference is invalidated so nothing can re-enter without homing again. Nothing
restarted in the following six seconds, and arming is refused.
`Tools/pnu/sitl_can/check_stage5_rtrq.py`.

**WHAT IT DOES NOT ESTABLISH, AND THIS IS THE WHOLE OF `GIMBAL-006`.** `RTRQ` bounds **how long
the FC keeps asking**, not what the drive applies. Nothing here is a torque limit. The response
itself carries a hazard worth stating plainly: disabling all three axes **releases a
gravity-loaded one**, and on this mount roll and pitch are only counterweight-balanced. The
fake reports a knob value at a stop - it has no position loop, no velocity PI and no integrator -
so this run is evidence about FC logic and about nothing physical.

**A29.17 THE SEARCH OWNS THE COMMANDS, AND HANDS THEM BACK.** A mount target of **+12 deg**
was commanded by `DO_GIMBAL_MANAGER_PITCHYAW` - the path a GCS uses - repeatedly **while roll was
mid-search**, and then the run was left alone:

| | |
|---|---|
| roll travel, targeted mid-search | **62.0 deg, mid -0.0** |
| pitch travel, searched after the target arrived | **62.0 deg, mid -0.0** |
| pitch at RUN entry | **11.91 deg** |
| a fresh target of -8 deg | 11.91 -> **-8.06 deg** |

Both halves in one run. **During the search the target changed nothing** - a mount angle reaching
the motors mid-sweep would corrupt the midpoint silently, and travel on both axes came out at the
undisturbed 62.0 / -0.0. **At handback it took effect**: the standing +12 deg was applied the
moment RUN began, and a later -8 deg followed within seconds. So the target was never lost, only
withheld, which is what `advance_commanded()` running in RUN alone buys.

The structural reason, rather than a timing accident: homing writes `_axis[].commanded` directly
and `advance_commanded()` - the only path a mount target can reach - runs in RUN.
`Tools/pnu/sitl_can/check_stage5_ownership.py`.

**A29.18 STABILIZATION: VERIFIED BY SOURCE, NOT BY A MOVING VEHICLE.** `update_angle_outputs()`
in `AP_Mount_PNUGimbal.cpp` is the stock `AP_Mount_Servo` algorithm unchanged - same
`ahrs_angle_rad.rotate(-yaw_bf_rad)`, same `_angle_bf_output_rad.x -= ahrs_angle_rad.x` and `.y`,
behind the same `roll_is_ef` / `pitch_is_ef` flags. The sign is a **subtraction**, so a vehicle
rolling +10 deg drives the gimbal -10 deg in body frame and the sight stays put. No second
controller was written; the earth-frame semantics are AP_Mount's own.

**NOT exercised against a changing vehicle attitude.** The SITL copter sits level on the ground,
and tilting it means flying it - which would test the simulator's flight dynamics, not this.
**Direction is read from the source above and from its identity with the stock backend, and that
is a weaker claim than a measurement.** It belongs on the hardware commissioning list, where the
mount can be tilted bodily and the axes watched.

**GCS-006 A STANDARD GROUND STATION REPORTS A BAD LINK ON A GOOD ONE.** Reported from
hardware 2026-12-18: the same CubeOrangePlus and Mission Planner read **99%** link quality on
stock ArduPilot 4.7.3 and **63%** on this firmware, with `Unknown Packet 51002`, CRC failures,
parser rewinds, sequence gaps of 11-12, and `GetLogEntry` timing out so dataflash download
failed outright. Turning messages off walked it back monotonically: `MNT1_TYPE = 0` took it to
**75%**, `PNU_GCS_COMPAT = 1` to **85%**.

**THE FRAMES ARE NOT MALFORMED, AND THIS WAS MEASURED RATHER THAN ASSUMED.** A tap that
validates the CRC against the **PNU dialect's own CRC_EXTRA** read **145 PNU frames with zero
CRC failures** (`Tools/pnu/sitl_can/check_pnu_tm_policy.py`). Payloads match the generated
headers: 51002 is 25 bytes, 51005 is 3, 51050 is 5. So of the four candidate explanations:

| | |
|---|---|
| A. malformed frames | **ruled out** - 145/145 pass CRC under the PNU dialect |
| B. dialect incompatibility | **this is it** - MP has no 5100x definitions |
| C. parser resynchronisation | a consequence of B, not a separate cause |
| D. unknown messages counted as lost | **this is the link-quality number** |

A receiver without the dialect cannot look up CRC_EXTRA, so it cannot validate the frame; it
counts the packet as **lost** rather than skipping it. Link quality is then
`1 - (PNU share of the packet rate)`, which is why removing messages raised it step by step and
why the figure tracked message count rather than anything about signal.

**The monotonic walk-back is the evidence.** 63 -> 75 on removing TM2 at 10 Hz, 75 -> 85 on
removing TM50 at 5 Hz. Corruption does not improve in proportion to how many message types you
switch off; miscounting does.

**NOT CLAIMED.** The 11-12 packet sequence gaps and the CRC failures seen only at
`MNT1_TYPE = 15` are consistent with buffer pressure from TM2's 10 Hz 37-byte frames on top of
the miscounting, but that is a hypothesis - **no serial capture was taken**, and SITL over TCP
cannot reproduce a saturated radio link. The hardware test in GCS-006c cleared those CRC errors,
which is a result, not a mechanism: it does not identify which failure path produced them, and
it does not rule out every mechanism that could produce a CRC error on this link.

**GCS-006a FIX, PART ONE: TM5 FOLLOWS AVOID_ENABLE.** TM5 51005 transmitted at 10 Hz whatever
`AVOID_ENABLE` said - 10 Hz spent reporting that a switched-off function had found nothing.
Now gated on `AC_Avoid::enabled()`, read live so the setting applies with no reboot, at every
`PNU_GCS_COMPAT` value. Commit `5604025865`.

**GCS-006b FIX, PART TWO: `PNU_GCS_COMPAT = 2`.** Suppresses **all seven** PNU-specific
outgoing messages - TM1 51001, TM2 51002, TM3 51003, TM5 51005, TM50 51050, TM60 51060,
TM61 51061 - for a ground station with no PNU dialect. Default stays 0; 3 and above still fall
through to normal transmission, so an undefined setting never silently costs telemetry.

Decided once in `pnu_tm_suppressed()` at the top of `try_send_message()`, which is where every
route funnels - **including `SET_MESSAGE_INTERVAL`, which never touches the scheduler hooks
that queue these messages.** A PNU message added later is therefore covered by default.

**Transmission only, at every setting.** CAN polling, ECU decode, engine commands, the start
interlock, the ENERGYCFG transaction, gimbal homing, Pos-Vel RUN, AP_Mount stabilization, PNU
trim and every dataflash record are untouched.

**GCS-006c HARDWARE VERIFIED, 2026-12-18, firmware `5628408800`.** Flashed to CubeOrangePlus
and tested against Mission Planner by the operator:

| condition | link quality |
|---|---|
| `PNU_GCS_COMPAT = 1` | ~90% |
| changed to `2` **with no reboot** | ~99%, immediately |

The previously observed **BAD CRC errors disappeared**, and **dataflash log download worked
normally** - the operation that had failed outright with `GetLogEntry` timing out. Four things
are verified by this, and each is a different claim:

| | |
|---|---|
| standard-GCS compatibility at `COMPAT = 2` | **hardware verified** |
| the runtime `COMPAT` transition, no reboot | **hardware verified** |
| the CRC errors observed in this test configuration | **resolved in this test** |
| dataflash log download | **hardware verified** |
| stage 5 Pos-Vel homing | **still pending** - unrelated to this fix, never run on hardware |

Mode 1 reading ~90% where it read 85% before the fix is **consistent with** TM5 now following
`AVOID_ENABLE`, but the `AVOID_ENABLE` value during the test was not recorded, so that is an
inference and not a measurement.

**A NOTE FOR WHOEVER WRITES THE NEXT RECEIVER:** TM60 51060 has a **CRC_EXTRA of 0**. That is a
legitimate output of the algorithm, not a missing table entry, but an implementation that uses
0 as its "unknown message" sentinel will mishandle TM60 specifically.

**A29.12 The startup line, so a run says which values it used.** `start_homing()` now reports the
control mode, approach speed and both torque thresholds. All four are read once at init, so a
change takes effect at the NEXT boot and never mid-search; without the line the only way to tell
`HVEL = 2` from `HVEL = 10` was to time the sweeps, which is how A29.10 stayed hidden. The message
fires before the GCS link is up, so it reaches the DataFlash log rather than a connecting GCS.

**A29.11 Reachability limit, stated rather than glossed. SUPERSEDED BY `A34` ON
2026-12-18 - AND IT WAS WRONG.** What it said: `homing_endpoint_reached()`,
`run_torque_watch()` and the phase machine all call `GCS_SEND_TEXT`, which cannot run in the
test binary, so they are exercised in SITL and the unit tests cover only the pure halves.

The first half was a real observation - `GCS_SEND_TEXT` is `gcs().send_text()` and
`GCS::_singleton` is null in a test binary, so those paths did segfault. **The conclusion
drawn from it was not.** It is a missing singleton, not an unreachable path, `GCS_Dummy` is
exactly that singleton, and `AP_PNUSAR/tests/test_pnusar_tx.cpp:28` had been linking it
since the day it was written. The fix was two lines in a file one directory away from a
working example of it.

The cost of not checking: every homing case went to SITL, where it needs a vehicle boot and
a real-time three-axis sweep - about **190 seconds each**, and a regression of them took
roughly **40 minutes**. The same cases now run as 23 unit tests in **7 milliseconds**. The
boundary A23 drew is still right - a helper passing is not the integration passing - but it
was being used to justify a limit that did not exist. See `A34`.

---

### A28 - the offset cosine and the moving-axis tracking bound, 2026-12-17

**Trigger.** A Yaw gain-tuning trial at `SLEW 5` / `PVEL 10` faulted 0.44 s into the movement on
`C2B tracking error`, error -1.23 deg, **all three drives disabled.** The same gains completed at
`SLEW 2`. Yaw's equivalent lag at those gains is about **325 ms**.

**It was the threshold measuring the lag.** For an equivalent lag `tau` the tracking error rises as
`tau*v_peak*(1 - exp(-t/tau))`. At `tau = 325 ms` and the old waveform's peak rate of `SLEW`, that
predicts the 1.0 deg crossing at 0.311 s, the fault 200 ms later at **0.511 s** against **0.44 s
observed**, and an error at 0.44 s of **1.205 deg** against **-1.23 observed.** The same model
reproduces the nine Roll hardware runs' RMS to 1-6 % across a 15x range of rate. **A 325 ms lag at
`SLEW 5` could not have done anything else.**

**A28.1 The waveform.** `theta(t) = DIR*5*(1 - cos(2*pi*t/T))`, `T = 2*pi*sqrt(A_pk*A_half)/SLEW`,
travelling `0 -> +/-10 -> 0` on one side of zero only.

    w     = SLEW/sqrt(A_pk*A_half)
    alpha = A_half*w^2 = SLEW^2/A_pk      <- IDENTICAL to the old centred sine
    v_pk  = A_half*w   = 0.7071*SLEW
    T     = 0.7071*T_old

**Acceleration is held fixed, not velocity**, because acceleration is what the position loop must
find torque for; matching peak velocity would have made a waveform covering the same 10 deg in half
a cycle accelerate harder than anything the drives have been shown to follow.

**The endpoints are the larger change.** A centred sine is fastest where it is at zero, so every
profile began at full commanded rate and ended with a step from `SLEW` to nothing - the source of
the stopping transient measured on Roll at up to 0.918 deg. This one is **stationary at both ends.**

`PNU_GIMBAL_BENCH_NEGATIVE`, default 0, selects the negative sweep. Compile time, like the axis.

**A28.2 One tolerance became two, and that is the whole of the relaxation.**
`AP_PNUGIMBAL_C2B_TRACK_TOL_DEG` was applied to all three axes alike - to the axis under a
trajectory **and** to the two sitting at their stationary targets - so raising it for tuning would
have raised the held axes' sustained-offset bound at the same time. Now
`AP_PNUGIMBAL_C2B_MOVE_TOL_DEG` **3.0 deg** is read only where `moving[axis]` is true; held axes
keep **1.0 deg**; the **200 ms dwell is unchanged for both.** `moving[]` is written only inside
`#if PNU_GIMBAL_BENCH_MOVE`, so **in a production build the 3.0 branch is unreachable.**

> **3.0 deg is an authorised bench tuning bound, NOT a tracking acceptance criterion.** A trial
> that merely avoids faulting has not thereby tracked well.

Untouched: stationary displacement 0.5, wrong-way 0.25, overrun 0.5, measured envelope
`MVENV + 0.5`, freshness 50 ms, oscillation, the C2-A watchdog, and **the settling interlock at
0.5 deg with a continuous 200 ms dwell.**

**A28.3 SITL, five rates, three axes.** `MVENV 12`, `PMAX 12.5`, 100 Hz commands.

| `SLEW` | Outcome | window vs 2T | RMS R/P/Y | peak R/P/Y |
|---|---|---|---|---|
| **2** | **COMPLETE**, all settled | 44.44 / 44.64 / 44.45 vs 44.429 | 0.114 / 0.115 / 0.115 | 0.250 / 0.226 / 0.298 |
| **5** | **COMPLETE**, all settled | 17.80 / 17.78 / 17.84 vs 17.772 | 0.286 / 0.286 / 0.287 | 0.524 / 0.580 / 0.607 |
| **10** | **COMPLETE**, all settled | 8.87 / 8.88 / 8.87 vs 8.886 | 0.563 / 0.572 / 0.584 | 1.166 / 1.011 / 1.533 |
| **20** | **COMPLETE**, all settled | 4.42 / 4.43 / 4.43 vs 4.443 | 1.102 / 1.108 / 1.099 | 1.890 / 1.837 / 1.851 |
| **30** | **INTERRUPTED**, `roll overran -0.75 deg` at 0.739 s | 0.73 of 1.481 | *1.596* | *2.316* |

The old waveform on the same plant (A24.11) interrupted at **10, 20 AND 30**, at 6.34 s, 0.25 s and
0.24 s. RMS is about **25 % lower at the same `SLEW`** - the 0.7071 rate factor on an unchanged lag.

**The stopping transient is gone:** 0.0109 deg, the resting noise floor, on every axis at every
window from +0.1 s to +2.0 s at both `SLEW 2` and `5`. The last nonzero command before the snap to
zero was 0.00000-0.00069 deg. **Only the selected axis moved:** an axis commanded exactly zero
reached 0.0109 deg at `SLEW 2` and `5`. Negative direction verified in SITL: command range
**-10.0000 to +0.0000**, never crossing zero.

**A28.4 The `SLEW 30` interruption is the overrun rule working.** It fired at **t = T/2**, the
command peak. The overrun branch for a RISING command asks whether the measurement is PAST it,
which a lagging axis never is - so it can only fire after the command REVERSES. And **lag does not
survive a reversal**: tracking error is proportional to command velocity, which is zero at the
turning point. What remains is the acceleration residual, about `tau^2*alpha`:

| `SLEW` | `alpha` | `tau^2*alpha` at 110 ms | observed at the turn |
|---:|---:|---:|---|
| 20 | 40 | **0.484** vs 0.5 - passes, barely | -0.34 to -0.41 |
| 30 | 90 | **1.089** vs 0.5 - **OVERRUN** | **-0.85** |

**So the overrun rule bounds `tau^2*alpha < 0.5 deg`, and it - not the tracking bound - is the
binding constraint on every axis:**

| axis | `tau` | overrun ceiling | tracking ceiling at 3.0 | binds |
|---|---|---|---|---|
| Roll, hardware | 34.4 ms | `SLEW` **65** | 123 | overrun, far above the ladder |
| SITL plant | 110 ms | `SLEW` **20.3** | 38.6 | overrun - and 30 duly failed |
| Yaw, hardware at the tuning gains | 325 ms | `SLEW` **6.9** | 13.1 | **overrun** |

> **Raising the tracking bound does NOT open `SLEW 10` for Yaw.** At those gains `SLEW 5` is the top
> of its ladder and the next rung needs **less lag**, not a wider bound. `tau^2*alpha` is a
> first-order estimate checkable against the error at the turning point, not an identified model.

It also answers the worry about widening a bound: **an independent rule, untouched here, binds
first on all three axes.**

**A28.5 `GMOV = 0`, in the same binary.** `STANDBY -> INIT -> ALIGN -> HOLD -> RUN`, stopping at
RUN. **Zero** C2-B or bench statustexts. **11519 Pos-Vel commands, every one `p_des` exactly 0.0;**
9 universals; excursion 0.0109 deg. Unit tests **150**, every profile built fresh and verified.

**A28.6 Not established.** **No hardware has run this waveform.** The SITL plant lags 110 ms where
Roll lags 34; the hardware ceilings above are arithmetic from measured lags, not measurements.
`GIMBAL-006` is untouched - **nothing here establishes a continuous torque or stall limit**, and a
wider tracking bound permits a larger position error, which a position loop turns into a larger
torque demand.

**A28.7 A dry run's supervision of the active axis got looser - RESOLVED the same day.**

The first cut selected the relaxed bound with `axis_moving[]`, the flag that suppresses the
dwell-free hold check. That flag is wrong for the job in two ways: it covers the **settle window**
as well as the move - it has to, because the command snaps to zero while the axis is still
travelling - and it is set from the profile phase **without consulting the output gate**, so a
**dry run** got the 3.0 deg bound while commanding its nominally-moving axis to hold exactly zero,
73x the worst excursion the 2026-12-16 dry run produced.

**The two intervals are now separate flags.** `moving[]` is unchanged - trajectory *or* settle -
and still drives the hold-check suppression. A new `relaxed[]` selects the tracking bound and is
set only where **`_state == State::C2B_MOVING`**:

| situation | `moving[]` | `relaxed[]` | tracking bound |
|---|---|---|---|
| production build, RUN | false | false | n/a - C2-B not entered |
| `GMOV = 0` | false | false | n/a - C2-B not entered |
| **dry run**, profile "moving" | true | **false** | **1.0 deg** |
| powered, executing trajectory, active axis | true | **true** | **3.0 deg** |
| powered, executing trajectory, other two axes | false | false | 1.0 deg |
| powered, **settle window** | true | **false** | **1.0 deg** |
| powered, READY before/after the sequence | false | false | 1.0 deg |

`C2B_MOVING` is reachable only where `bench_tick()` reports `Phase::MOVING` **and** the output gate
is open, so one test covers every case the allowance is meant for and none that it is not.

**It reads the STATE, not the commanded rate**, deliberately: an offset cosine is momentarily
stationary at its reversal, which is exactly where a lagging axis is furthest behind and the last
moment at which the allowance should evaporate (`T16`).

**The dwell does not carry across a change of bound** (`T17`). Narrowing 3.0 -> 1.0 with a standing
2.0 deg error re-arms and serves a fresh 200 ms before faulting; widening 1.0 -> 3.0 clears a
partial dwell, because the error is then inside tolerance. Neither direction inherits credit.

Tests `T15` (settle is inside `moving[]`, outside `relaxed[]`), `T16` (reversal), `T17` (dwell
transition). **153 unit tests**, all six profiles.

---

### A27 - the stale build artifact, diagnosed and defended against, 2026-12-16

**This is a verification-integrity defect, not an inconvenience.** It has now produced a wrong
answer three times in this campaign: a CubeOrangePlus binary that hid a real `-Werror=comment`
failure behind three "successful" builds, a second byte-identical hardware binary, and a phantom
Pitch-only unit-test failure that was the Yaw-only executable being run.

**Root cause, upstream and already known.** `wscript:31` carries ArduPilot's own TODO: *"replace
defines with the use of the generated ap_config.h file - this makes recompilation at least when
defines change."* `--define` values become compiler flags whose propagation into every task
signature is not guaranteed, so changing a profile and rebuilding **can** leave the previous
profile's artifact in place while waf reports success. It does not always - a reconfigure often
does rebuild all 1366 tasks - and **intermittency is what makes it dangerous**, because a procedure
that usually works is one nobody checks.

**The direction that matters.** A stale artifact produces a false FAILURE and a false PASS with
equal ease. The false pass is the worse one and was demonstrated: a Yaw-only executable planted
where Pitch-only was expected reported **`PASSED 145 tests`**. It agreed with itself because the
macros are compiled INTO it, so `B25` and `B28` assert against the stale macros and find them
consistent. **No unit test can detect its own staleness.**

**The defence: verify the artifact, do not trust the build.** `Tools/pnu/bench_build.sh`
deletes the artifact, builds, and then proves from the artifact itself what it contains before
anything is run or flashed.

- **A firmware** is identified by its strings: exactly one profile label present, no foreign label,
  and the authorisation string present or absent as the board and macros require.
- **A test executable cannot be**, because it contains every profile label as a literal - `B25`
  compares against all four. So `B30` makes the executable **print what it was compiled as**, and
  the script compares that against what was externally requested. That is the only check in the
  set that can catch staleness, because it is the only one whose expectation does not come from
  inside the binary.

Verified by negative control: the planted executable was **rejected**, and its own 145-test pass
was shown to be worthless as evidence.

**For hardware, `./waf distclean` before every configuration change**, and never archive a binary
built from a modified tree - the firmware stamps `HEAD`, not the working tree, which is defect
`A18.8`.

**A27.1 A flaky timing test, found by the sweep and NOT a regression.**
`PNUGimbalC2A.AWindowBoundaryCannotManufactureAGap` passed 12 of 12 runs idle and 11 of 12 under
CPU load. It uses `burn_us()`, a wall-clock busy-wait, and asserts an **upper** bound of 2500 us
after burning 1000 us; a scheduler stall breaks it. **Pre-existing, unrelated to the bench
profiles, and not fixed here** - recorded so a future failure is recognised rather than
investigated from scratch.

**A27.2 A checker that could not see what it was checking.**
`check_c2b_no_movement.py` counted universals by a `p_des=nan` pattern, but the capture renders
them as their own `UNI id=... cmd=0x..` lines, so it reported **0 universals, expected 9** and
FAILED a run whose substantive assertion had passed. **A checker that fails for a reason that is
about the capture format rather than the firmware trains people to ignore it.** It now accepts both
forms; the GMOV = 0 regression then reported exactly 9 - CLEAR, ENABLE and SET_ZERO per axis - and
PASSED.

---

### A26 - Roll powered dynamic response, nine runs, 2026-12-16. PASSED

**PROVENANCE: hardware logs externally analysed; extracted results supplied by the operator. The
original BIN files were not supplied and were not reprocessed here.** Firmware `V5.1.31`, githash
`a9c6bf698c`, CubeOrangePlus, Roll-only hardware bench build. The 2026-12-16 dry run (A25) preceded
these and **is not counted as a powered test**.

**Nine powered sinusoidal runs, +/-10 deg, one cycle, Roll moving while Pitch and Yaw were commanded
to hold zero. Every one completed the cycle, entered and left `C2B_MOVING`, returned to zero, passed
settling, did not restart, and produced NO FAULT.**

| `SLEW` | `PVEL` | runs | mean RMS | worst peak | mean lag |
|---|---|---|---|---|---|
| 2 | 5 | 1 | 0.0514 | 0.2014 | 34.67 ms |
| 5 | 10 | 2 | 0.1238 | 0.3124 | 34.50 ms |
| 10 | 20 | 2 | 0.2438 | 0.5410 | 34.14 ms |
| 20 | 30 | 2 | 0.4919 | 0.9174 | 34.47 ms |
| 30 | 40 | 2 | 0.7374 | **1.3738** | 34.46 ms |

Degrees. **The equivalent lag is flat at about 34.4 ms over a 15x range of rate while RMS error
scales with `SLEW`**: `RMS ~= SLEW * 0.0345 / sqrt(2)`. **An empirical description of the tested
response, NOT an identified physical model** - the 34.4 ms is neither a measured CAN transport delay
nor an identified motor time constant. Fitted amplitude stayed near 10 deg at every rate including
30 deg/s, and the repeats were closely reproducible.

**The real drive substantially outperformed the first-order SITL plant**, which faulted at 10, 20 and
30 deg/s where the hardware did not. **The fake gimbal is NOT to be retuned to match this** without a
separate modelling task: a simulator fitted to one axis's measured answer stops being an independent
check on the next.

**Stopping.** Maximum post-termination deviation ran 0.0808 deg at `SLEW` 2 to 0.9180 deg at 30, all
passing the settling criterion, with no large or sustained post-stop oscillation. **The 30 deg/s runs
exceeded the provisional 1.0 deg tracking threshold transiently and completed anyway** - in test 09
the longest consecutive run **of 50 Hz GIMB records** above 1 deg spanned about **80 ms**, against
the 200 ms dwell. **That figure comes from consecutive logged records and is NOT an independently
reconstructed duration from every 100 Hz supervision sample** - supervision ran at twice the rate the
log captured. What it establishes is that **the observed result is consistent with the 200 ms dwell
policy**, which is why no fault occurred. **No threshold was changed**, and none should be because a
transient crossed it. Neither figure reconstructs the continuous-time peak between samples.

**A26.1 Structural flexibility - OPERATOR-OBSERVED, NOT MEASURED.** The operator saw apparent Pitch
movement during the first 30 deg/s run, examined the assembly, repeated the test, and identified
flexible structure as the source: Roll reaction torque deforming the structure transiently and
exciting cross-axis response, more at higher rates. **Deflection, stiffness, natural frequency and
cross-axis transfer functions are NOT quantitatively measured.**

> **What the encoder can and cannot see, stated precisely.** It measures RELATIVE MOTOR ANGLE. It
> cannot independently observe structural deformation **outside its measurement reference, including
> movement of the supporting reference structure itself** - deflection there changes where the
> payload points without changing the measured angle. That is a limit of what the measurement is,
> not a claim that the encoder registers no structural effect whatever. **The operator observed
> structural flexibility; its magnitude and dynamic characteristics were not measured.** This is the
> distinction that will decide attitude stabilisation and SAR pointing accuracy.

**A26.2 Pitch torque accumulation - UNRESOLVED, INTERMITTENT.** In the first 30 deg/s run (09), with
Pitch commanded exactly zero throughout, **Pitch feedback froze at +0.024131 deg for 22.24 s while its
frame count kept advancing**, and reported Pitch torque rose approximately linearly to **-0.2711
N.m** - beginning *before* Roll moved and continuing *after* Roll stopped. The repeat (10) showed
Pitch feedback varying normally and torque within +/-0.00244 N.m, about **111x smaller**, with no
oscillation warning and no fault.

| phase | Pitch RMS | Pitch peak | Yaw RMS | Yaw peak |
|---|---|---|---|---|
| HOLD | 0.0128 | 0.0262 | 0.0114 | 0.0220 |
| MOVING | 0.0143 | 0.0262 | **0.0306** | **0.0871** |
| SETTLING | 0.0125 | 0.0262 | 0.0283 | 0.0661 |
| POST-TEST | 0.0125 | 0.0262 | 0.0114 | 0.0451 |

One-cycle fits at the 0.4775 Hz Roll excitation: Roll 10.0204, Pitch 0.00205, Yaw 0.00633 deg -
**one-cycle fits, not identified transfer functions.**

What is settled: no sustained Pitch motor oscillation, no sustained Yaw oscillation in the repeat, and
the observed physical motion is consistent with structural flexibility rather than commanded Pitch
movement. What is not: **a frozen feedback value with an advancing frame count, and a torque ramp
bracketing Roll's motion on both sides, is neither a proven structural effect nor proven integral
windup.** **A successful repeat does not erase an anomaly - it establishes that it is intermittent**,
which is the harder thing to chase.

**A26.3 Still unestablished.** Yaw and Pitch dynamic performance are **unmeasured**. `GIMBAL-006` is
untouched: **nine runs that never met an obstruction say nothing about the case where one is met**, so
successful Roll movement establishes no continuous torque or stall protection. Production flight
readiness is **not** established.

---

### A25 - first Roll-only hardware run, 2026-12-16. A DRY RUN, and it verified the gate

**`01_S1_RollOnly.bin`. Operator-supplied and independently analysed; no BIN file was read
here.** Firmware `PNU_OFP V5.1.31`, githash `56669cc4`. `GMOV 1`, `GRUN 1`, `GZRO 1`,
`GDLY 14000`, `SLEW 2`, `PVEL 5`, `MVENV 12`, `PMAX 1.2`, `VMAX 3`, `TMAX 10`.

**This is NOT a dynamic-response test and must never be cited as one.** The hardware movement
gate was closed, so no sinusoid was ever commanded. The operator reports the observed motion
was "not sinusoidal"; the data says something stronger - **there was no commanded movement and
no measured movement beyond the holding noise floor.** Position RMS 0.01201 / 0.01255 /
0.01096 deg and worst excursion 0.04091 / 0.04931 / 0.04511 deg are stationary-hold figures,
and the last three are **identical to P4's to five figures** - the same quantised extremes of
an axis dithering over the same few position codes at `PMAX = 1.2`.

**What it did verify, which is not nothing.** The whole C2-B state machine, the profile
generator, the sequencer, the settling verdict, the reporting and the supervision all ran on
real hardware against three real drives for the first time, and the output stage transmitted
zero exactly as designed.

| Event | Time |
|---|---|
| `C2B supervision only - no movement can be requested` | 15.086 s |
| `RUN -> C2B_READY` | 16.106 s |
| `C2B bench sine A=10 deg x1, SLEW 2` | 16.106 s |
| `C2B bench roll start` | 16.116 s |
| `C2B bench roll profile complete` | 49.526 s |
| `C2B bench sequence complete` | 49.526 s |

**The profile timing is confirmed to 6 ms on hardware.** `T = 2*pi*A/SLEW` = 31.415927 s,
`CYCLES = 1`, plus `SETTLE_MS` 2.000 = **33.4159 s predicted**; measured **33.410 s**. The
Roll-only variant announced itself correctly (`x1`), swept once in its bookkeeping, settled,
and stopped. **No Yaw or Pitch phase ran**, and the sequence did not restart.

#### Zero `GIMB.Cmd` and zero `St = 10` are BY CONSTRUCTION, not by luck

Both follow from one `if` in `AP_PNUGimbal_Backend.cpp`, and the source says so:

- **`Cmd` exactly 0.0 on all 24,495 `C2B_READY` records.** With the gate closed, `bench_deg[]`
  is overwritten with zeros before it is used, so `target.position_rad` is
  `c2b_stationary_target(axis)` plus exactly nothing. The trajectory is computed, reported and
  discarded.
- **Zero `C2B_MOVING` (`St = 10`) records.** The `set_state(C2B_MOVING)` call lives in the
  `else` branch of that same gate test, so with the gate closed it is not merely skipped at
  runtime - **there is no path to the state at all.** `_state` stays `C2B_READY` for the whole
  profile, which is exactly what the log shows.

**So the absence of `St = 10` is the designed signature of a closed gate**, and its presence in
any future log is the signature of an open one. That is a useful thing to be able to check.

#### One property of a closed-gate dry run worth knowing

`axis_moving[]` is set from `_bench.axis_under_trajectory()` **without consulting the gate**,
so for the 33.41 s of the profile Roll was supervised as a MOVING axis - tracking error at
1.0 deg with a 200 ms dwell - while its command was held at exactly zero. The dwell-free
0.5 deg hold rule did not apply to Roll during that window.

**It cost nothing here**: Roll's worst excursion was 0.04091 deg, a factor of 24 below even the
stricter rule, and no fault occurred. But it means **a closed-gate dry run supervises the
active axis more loosely than a stationary axis**, and a long dry run should not be read as
evidence of stationary-grade supervision. Recorded as an observation; **no change is made**,
since the behaviour is correct for the open-gate case it was written for.

#### GTMP on hardware - the first drive temperatures this project has ever had

164 records per axis at 1 Hz.

| | Roll | Pitch | Yaw |
|---|---|---|---|
| `TMos` | 27-28 C | 27-29 C | **29-31 C** |
| `TRot` | **0** | **0** | **0** |

**`TMos` is plausible and Yaw runs 2-3 C warmer than the other two**, consistently. Over 164 s
of stationary holding that is an observation and not a thermal characterisation - it says
nothing about behaviour under movement, which is what the thermal question is actually about.

**`TRot = 0` is NOT a validated winding temperature and must not be recorded as one.** What is
established is narrower and purely about the frame: **the drives transmitted `0x00` in
byte 7**, on every record, on all three. The decode is not in doubt - `int8_t(data[7])`, with
unit tests pinning `0x19 -> 25`, `0x64 -> 100`, `0x7F -> 127`, `0x80 -> -128`, `0xFF -> -1`,
and a separate test proving bytes 6 and 7 are not swapped. A drive that is genuinely at 0 C in
a room where its MOS reads 28 C is not a credible reading, so the live possibilities are that
the field is unpopulated in this firmware, or populated only under some condition not met here.
**Which, nobody knows.** It is a vendor question on a deferred inquiry.

**This is exactly what GTMP was added for** - to find out what the drives actually report
before anyone depends on it. The answer for `TRot` is "nothing usable", and it is better to
know that now than during an endurance run.

#### Communications - Yaw reproduces its P4 behaviour

| | Roll | Pitch | Yaw |
|---|---|---|---|
| Feedback response | 98.99 % | 98.53 % | **91.52 %** |
| Worst gap | 20.074 ms | 20.072 ms | **100.027 ms** |

Against P4's 99.01 / 98.60 / 89.78 % and a 110.009 ms worst Yaw gap. **Yaw's deficit is
reproducible and remains unexplained** - a third independent observation of it. It did not
prevent anything here, because nothing was moving.

**It bears directly on the settling rule.** `settle_judge()` clears its dwell on any sample
older than the 50 ms freshness bound, and Yaw has now been measured twice with gaps at
100-110 ms. The prediction recorded before this run stands: **Yaw may report `settling
unverified` on hardware while sitting mechanically still.** That would be a finding about the
link, not the mechanism.

#### What this run did NOT establish

No tracking performance, no phase lag, no overshoot, no settling time under load, no thermal
behaviour under movement, and nothing whatever about the 1.0 deg tracking bound - **the one
question the powered test exists to answer.** `GIMBAL-006` is untouched by it. No motor fault
occurred, which is unsurprising for three stationary drives.

**The gate stays closed.** Completing a dry run is not evidence that movement is safe; it is
evidence that the software does what it says when it is not allowed to move.


## GIMBAL-002 - homing must be redesigned for Pos-Vel, and its values are unmeasured

| | |
|---|---|
| **Status** | **The Pos-Vel sequence described below was SUPERSEDED BY WHAT WAS BUILT.** Implemented `39038e2651`, corrected `9ffd9e0814` / `f1fa34ec0e`, and **hardware-verified on all three axes at `HVEL` 2, 3, 4 and 5 on 2026-12-19** - see `A36`. OPEN only for the parameter values this section calls unmeasured, several of which are now measured. `CAN_Dn_PNU_HOME` still defaults to **0** |
| **Component** | `libraries/AP_PNUGimbal/AP_PNUGimbal_Homing.cpp`, `AP_PNU_CAN` parameters |
| **Versions** | the MIT sequence shipped in 5.1.14; **the Pos-Vel sequence shipped in V5.1.31** (`39038e2651`) and is hardware-verified - the "unimplemented" note here was correct when written and is not |
| **Related** | `GIMBAL-005` (the mode change), `GIMBAL-006` (the torque limit), `GIMBAL-007` (origin validity), `GIMBAL-001` (homing needs feedback), `CHANGELOG.md` V5.1.14, V5.1.23 |

**Why it was rewritten.** The Appendix 1 endpoint search deliberately drives a bulky SAR payload
into three sets of mechanical hard stops **with the mechanical clamp disabled** - the encoder is
relative, so the clamp protects nothing until the zero is found. In MIT the host bounded that push
directly: `tau_stall = HKD x HVEL`, a number the operator chose. **Pos-Vel removes that bound.**
The cascade's torque is not settable from the CAN frame at all, and a persistent position error at
a stop winds the velocity PI integral up until an internal limit is reached. The sustained contact
torque is therefore whatever the drive's configured output limit is - see `GIMBAL-006`.

**The approach primitive changes** from an MIT velocity command to a **feedback-gated position
ramp**: the commanded angle advances at `PNU_HVEL` but is never allowed to lead the measured angle
by more than `PNU_HLEAD`.

> **SUPERSEDED BY THE IMPLEMENTATION, 2026-12-20.** Everything from here to the end of this
> section is the **2026-11-24 design proposal**, retained as history. It does not describe the
> firmware. Two differences matter when reading it:
>
> - **`PNU_HLEAD`, `PNU_HTTH`, `PNU_HTMS` and `PNU_HOPT` were never implemented.** No parameter
>   of any of those names exists. The lead is a compile-time constant,
>   `AP_PNUGIMBAL_HOMING_LEAD_DEG` = 1.0 deg; the torque threshold is `CAN_Dn_PNU_HTRQ`; the dwell
>   is `HSTL`/`HDLT`.
> - **The commanded angle does NOT advance at `PNU_HVEL`.** `homing_ramp()` adds a constant
>   leash-width per feedback frame and then clamps, so the command sits at `measured + 1.0 deg`
>   throughout a steady seek. `HVEL` is transmitted as the drive's speed limit and shapes no
>   trajectory. This is measured, not deduced - **`A36.7`**.
>
> What was actually built, and what it was verified against: **`A30`**, **`A31`** (travel-gated
> endpoint acceptance), **`A33`**, **`A36`** (hardware, four speeds).

> The ramp bounds commanded lead and arrival energy. **It is not a torque bound**, and it must
> never be documented as one. An earlier draft of this design claimed stop torque was
> `following_error x Kp_position`; that is wrong for a cascaded loop and was withdrawn
> 2026-11-24. The torque bound is the independently verified drive-side output limit, and
> nothing else.

**An endpoint candidate is no longer angle-only.** Appendix 1 item 4 says the fault codes are
emergency stop conditions and not endpoint criteria, which remains true - but *torque feedback* is
not a fault code, and a stall with no torque behind it is not contact. All of the following are
required, evaluated only on a **new feedback sample**:

| # | Condition |
|:--:|---|
| 1 | no drive fault on any axis - Overload `0xE`, Overcurrent `0xA`, comms loss `0xD` or any non-enabled code **aborts first** |
| 2 | feedback valid and fresh on every axis |
| 3 | the phase is an active search toward the endpoint |
| 4 | the ramp is leash-limited - the command wanted to advance and was held back by the measurement |
| 5 | angle variation within `PNU_HDLT` across the trailing `PNU_HSTL` ms **and** at least 3 new samples |
| 6 | torque magnitude at or above `PNU_HTTH` percent of **that axis'** verified output limit, across the trailing `PNU_HTMS` ms, at least 3 new samples, with hysteresis, ending on this sample |
| 7 | torque directed along the search - **only** when `PNU_HOPT` bit 0 says the sign convention has been verified |

**Interval overlap.** `HTMS <= HSTL`, and the torque window is the *trailing* part of the
stationary window, ending on the current sample. An angle excursion beyond `HDLT` re-arms windows
5 and 6; a torque sample below the release threshold re-arms 6 only. Requiring the torque window
to end **now** is what rejects an isolated spike - a spike early in a long stationary window cannot
satisfy a trailing window.

**The "new sample" primitive already exists.** `GIMBAL-005a` stage 0 made `homing_stalled()` judge
once per `feedback.frame_cnt` rather than once per driver tick, for exactly the reason conditions 5
and 6 are written in samples: re-reading a sample that has already been judged looks identical to
"the angle has not changed". Stage 5 extends that gating to the torque window and adds the
three-sample floor; it does not have to invent the idea.

**Contact exposure is bounded from first suspicion, not from confirmation.** One clock, started on
the first new sample where the ramp is leash-limited and motion has stalled, cleared only by phase
exit, abort, or the leash disengaging for three consecutive new samples. **A torque dropout or an
angle fluctuation inside the stop region does not clear it.**

| Path | Commanded contact duration |
|---|---|
| Confirmed endpoint | bounded by `PNU_HCMAX`; typically about `HSTL` plus one sample interval |
| Confirmation not obtained | exactly `PNU_HCMAX`, then abort through the existing safe-stop path |
| Any drive fault | immediate abort, no wait |

`HCMAX` bounds **what the FC commands, not what the drive does.** Actual torque release after the
abort depends on integrator behaviour nobody has measured - `GIMBAL-006`.

**Backoff is a measured-departure test, not a torque test.** Accelerating away from a stop
legitimately demands high torque in the opposite direction, so an absolute-magnitude gate would
reject correct behaviour. The primary condition stays what it already is - the measured position
has moved at least 2 percent of nominal travel from the phase-start angle. Any further
confirmation uses torque *direction* after settling, and only where the sign convention has been
verified. The reapproach must satisfy the full candidate test independently, then agree with the
first approach within `PNU_HRTOL`.

**The travel check must stop using `PNU_MARG`.** `VALIDATE` currently bounds the low side by
`2 x (mech - MARG)` - 50 deg on a 60 deg axis - which is the *operating* range and contradicts
`PNU_HTOL`'s own documented meaning ("how far the measured stop-to-stop travel may differ from
twice the mechanical limit"). The band must come from `HTOL` alone, about nominal travel of
**60 / 60 / 40 deg** for roll / pitch / yaw - which `2 x MRLL/MPIT/MYAW` already gives with the
shipped 30/30/20 defaults, so no limit parameter changes. If measured stop compliance eats more
than `HTOL` on the low side, the answer is **two tolerances, not one loose one**: widening a
symmetric band also blunts the over-reading check, which is the only runtime detector of a PMAX
mismatch.

**These checks are evidence, not a guarantee.** Endpoint reconfirmation and travel validation
detect obstructions that are stable across two approaches and that displace the endpoint by more
than the tolerance. They do not detect a snag that yields under sustained load, one that recurs
identically on both approaches, or one positioned such that the measured travel still lands in
band.

**Bench tuning order. Each one makes the next safe to try.**

| # | Parameter | Default | How to get the real value |
|:--:|---|---|---|
| 1 | `PNU_TLRL`, `TLPT`, `TLYW` | **0** | Not tunable here at all - these mirror the verified drive output limits from commissioning. `0` refuses homing on purpose. See `GIMBAL-006` |
| 2 | `PNU_HLEAD` | 0.5 deg | Smallest lead that still drives the axis into firm contact against the payload's own friction. Must exceed `HDLT` or the leash sits inside the stationary threshold |
| 3 | `PNU_HVEL` | 10 deg/s | Approach speed. Keep it low - it sets impact energy, and **it no longer sets stall torque**. Do not raise it to make homing finish faster |
| 4 | `PNU_HDLT`, `PNU_HSTL` | 0.1 deg, 1000 ms | Log an axis creeping into a stop and read the residual motion. **The dwell is the only value PNU has settled** |
| 5 | `PNU_HTMS`, `PNU_HTTH` | 200 ms, 80 percent | `HTMS` cannot be chosen until the feedback rate is measured - `GIMBAL-001`. At 10 Hz, 200 ms is two samples, which cannot reject a spike. `HTTH` starts at 80 and is a bench value, never calculated from `TMAX` or a catalog peak |
| 6 | `PNU_HCMAX` | 2000 ms | The shortest total contact that tolerates feedback jitter. **This is an exposure window, not a timeout to be tuned up** |
| 7 | `PNU_HRTOL` | 0.5 deg | Approach one stop twice by hand and measure the spread. Must stay below the 2 percent backoff or the second approach starts inside the tolerance and proves nothing. `init()` rejects it if not |
| 8 | `PNU_HTOL` | 3 deg | Measure stop-to-stop travel a few times with the SAR fitted. Stop compliance under a heavy payload may consume most of 3 deg on its own |

`PNU_HKD` and `PNU_HKP` are **retained and unchanged**, because `PNU_MODE` still offers MIT and
that path is written and unit-tested. Only the approach primitive dispatches on mode; the phase
machine is shared. No parameter index is reused or removed.

**Run the first homing with the SAR mass fitted but the aircraft restrained**, and watch the
statustexts: each axis reports its measured travel and midpoint before the offset is latched,
and each endpoint should report its **peak torque and achieved sample count** - which is the only
cross-check that `PNU_TL*` was entered correctly, and the only way to tune `HTTH` and `HTMS`.

**Also set `PNU_DRLL` / `DPIT` / `DYAW` before the first homing run**, and check them the cheap
way: command a small positive angle on one axis in RUN and confirm the payload moves the way the
mount convention says it should. Getting one wrong means that axis stabilises *into* the
disturbance rather than against it.

**Verification results so far.** SITL only, and **against the MIT sequence that is being
replaced.** The rehearsal against the fake gimbal on 2026-10-30 ran the MIT sequence end to end -
roll travel 60.6 deg, pitch 60.6, yaw 40.5, each midpoint -0.1, `HOMING -> ALIGN -> RUN` in 40 s -
and showed the modelled stop compliance consuming 0.6 deg of `PNU_HTOL`'s 3 deg default. **None of
that evidence transfers to the Pos-Vel sequence**, which has never run anywhere.

## GIMBAL-004 - seven things the CubeMars manual does not specify

| | |
|---|---|
| **Status** | OPEN, by design. Listed at the top of `AP_PNUGimbal_CubeMars.h` so a later session does not fill one in with a plausible default |
| **Component** | `libraries/AP_PNUGimbal/AP_PNUGimbal_CubeMars.h` |
| **Related** | `GIMBAL-001` is the first of these and the one that blocks work |

Command period, feedback trigger, feedback rate, loss timeout, watchdog interval, acknowledgment
of the universal commands, and any runtime mode-switch command. `AP_PNUGIMBAL_LOOP_HZ` is still
the skeleton's **100** for the same reason - nothing has said what rate the chosen mode wants.

**Bench checklist, when the motors are available. None of this has met hardware.**

1. Confirm the configured mode, CAN ID and Master ID of each motor in the PC utility, and that
   `CAN_Dn_PNU_MODE` / `*ID` match. Confirm the P/V/T/KP/KD ranges and set `PNU_*MAX` to the same
   numbers.
2. **Velocity units.** The manual mixes rad/s and rev/s. Measure one slow rotation before any
   physical-unit control is exposed, and do not silently multiply by 2*pi.
3. **Quantization.** Send the four MIT vectors the tests already pin and check what the motor
   does. The +/-6 rad/s rows in the manual are the ones expected to disagree.
4. **Universal commands in velocity mode.** They are DLC 8 on an ID whose ordinary command is
   DLC 4, and the manual gives no example. **This is the single most likely thing to be wrong.**
5. **Zero-setting persistence** and what clearing a fault actually recovers - both unspecified.

## GIMBAL-005 - the motors move to Pos-Vel mode, and the FC is not ready for it

| | |
|---|---|
| **Status** | **IMPLEMENTED AND HARDWARE-VERIFIED**, not "no code written" - that was true when written and is not now. Pos-Vel shipped in V5.1.31 (`39038e2651` and the stage commits before it) and ran on all three axes at four homing speeds on 2026-12-19, `A36`. OPEN for the residual items its stages list, chiefly `GIMBAL-006`. `CAN_Dn_PNU_MODE` still defaults to **0** (MIT); the aircraft runs **1** |
| **Component** | `libraries/AP_PNUGimbal/`, `libraries/AP_Mount/AP_Mount_PNUGimbal.cpp`, `AP_PNU_CAN` parameters |
| **Versions** | the Pos-Vel wire format has existed since 5.1.13; **it is commanded from V5.1.31** |
| **Related** | `GIMBAL-002` (homing), `GIMBAL-006` (the torque limit), `GIMBAL-007` (origin validity), `GIMBAL-004` (unspecified timing), `GIMBAL-005a` (the plan) |

**The decision and why.** Bench testing **from the vendor PC utility**, separate from the FC,
found that MIT mode needs the torque offset and velocity retuned continuously against varying
gains or the axis flutters and oscillates. Pos-Vel runs a cascaded position / velocity / current
loop inside the drive, which is close to ArduPilot's own attitude controller and removes that
interaction. The flutter was therefore never produced by this firmware - our MIT encoder and our
`PNU_HKD`/`HKP` defaults were not in the loop - so this is evidence about MIT with the utility's
gain set, not proof that MIT is unusable from here. PNU accepted that and chose Pos-Vel anyway, on
the grounds that chasing the distinction costs bench time the change avoids.

**The mode is device configuration.** It is written by the PC utility and the motor is
power-cycled; the manual documents no runtime mode-switch command (protocol note sec 9.5).
`CAN_Dn_PNU_MODE` only tells this backend which command format to use, and a host/device mismatch
is undefined behaviour. **There is therefore no hybrid**: homing cannot run in MIT and flight in
Pos-Vel within one power cycle, which is what forces the `GIMBAL-002` redesign.

**What already works.** Setting `PNU_MODE = 1` today produces well-formed frames on
`0x101`-`0x10F`: `command_id()`, `encode_pos_vel()`, the DLC, the `Mode::POS_VEL` branch of
`send_motion()` and the fake gimbal's `decode_posvel()` are all written, and
`EncodePosVelPublishedVectors` pins the encoder against the manual's own sec 8 vectors. The whole
protocol-free layer - lifecycle, mechanical clamp, slew limiter, `_axis_dir`, ALIGN seeding,
feedback timeout, arming interlock - needs no change at all. That is the layering paying off.

**What was broken, FIXED in stage 3 on 2026-12-06.** `AP_Mount_PNUGimbal.cpp` sets
`target.velocity_rads = 0.0f` and nothing ever changed it, and `send_motion()` encoded
`fabsf(target.velocity_rads)` into D4-D7, so **every Pos-Vel frame carried a speed limit of
0.0 rad/s.** The mount is unchanged - `send_motion()`'s `POS_VEL` branch now takes the limit from
`CAN_Dn_PNU_PVEL` instead, and `protocol_init()` refuses to start the mode without a positive one.
Reproduced in the fake before the fix: a zero limit moves the axis **0.000 deg in a second**. Protocol note sec 5 calls that field a
maximum absolute travel speed and defines no zero case.
`seed_commanded_from_feedback()` assigns a default-constructed target, so even the ALIGN seed
carries zero. This single line is why the mount would not move, and it needs a parameter source -
`CAN_Dn_PNU_PVEL`.

**Two speed limits end up in series.** `PNU_SLEW` bounds how fast the FC's *command* moves;
the new field bounds how fast the *motor* moves. Set the motor limit below the slew rate and the
motor silently lags the command with no FC-side symptom; set it above and the FC's limiter binds
and the motor field does nothing. Both still earn their place - the slew limiter is what makes the
first target after ALIGN safe, and it survives a motor-side misconfiguration - but which one is
intended to bind must be written down.

**What the parameters mean afterwards.**

| Parameter | In MIT | In Pos-Vel |
|---|---|---|
| `PNU_PMAX` | scales commands **and** feedback | **feedback only** - the Pos-Vel position field is raw float32 |
| `PNU_VMAX` | scales commands **and** feedback | **feedback only** - the speed-limit field is raw float32 |
| `PNU_TMAX` | scales the feed-forward torque **and** feedback | **feedback only** - and see `GIMBAL-006` for why that makes it a resolution knob |
| `PNU_KPMAX`, `PNU_KDMAX` | encoding limits for the gain fields | **nothing on the wire.** `protocol_init()`'s `> 0` requirement became MIT-conditional in stage 3; `PMAX`/`VMAX`/`TMAX` stay required in every mode because `decode_feedback()` scales through them |

**A new silent failure mode.** In MIT a `PMAX` mismatch rescales commands and feedback together,
so the mount moves wrongly *and* reports wrongly. In Pos-Vel the command goes out correctly as a
float and **only the reading is mis-scaled**: the mount goes exactly where it was told while
reporting the wrong angle. That is harder to notice, it feeds the mechanical clamp and step 3f's
`0x404`, and the only runtime detector of it is the homing travel check - which does not run while
`PNU_HOME` is 0.

**One thing gets safer.** `send_universal()` sends DLC 8 on `command_id(_mode, id)`, so in Pos-Vel
the universal commands go out on `0x101`-`0x10F` with the **same** DLC as the ordinary command.
`GIMBAL-004` item 4 calls velocity mode's DLC-8-on-a-DLC-4-id "the single most likely thing to be
wrong"; Pos-Vel does not have that problem. Still unacknowledged and still unverified.

**A small pre-existing gap found while analysing this, CLOSED in `819da6a1d6` 2026-12-06.** Status
codes the sec 7 table does not list (`0x2`-`0x7`, `0xF`) were not treated as faults. In HOMING that
was already safe - `status_is_enabled()` is false for them, so `run_homing()` aborts - but the RUN
branch faulted only on `!valid` or `status_is_fault()`, so an unknown code, and `0x0` disabled with
it, was reported once at CRITICAL severity and then operated through. RUN now faults on anything
that is not enabled, which is what HOMING already did. **Watch for this on the first bench
session:** no CubeMars motor has ever reported anything, so if a real drive emits an undefined code
routinely, this is where it surfaces - as a fault rather than as silence.

### GIMBAL-005a - the implementation plan, Stages 0-6

Design decided by PNU 2026-11-24. **Stage 0 landed 2026-12-06; the rest is drafted, not
approved.** Stages 1-2 carry no Pos-Vel dependency and are safe to apply now; stage 5 must not
begin until the `GIMBAL-006` commissioning answers exist, because several of them change its logic
rather than only its constants.

**Validation is deferred to stage 2 by decision, not oversight.** Stage 0 is build-verified only.
The state machine cannot be exercised honestly against the fake gimbal as it stands - the fake
reports full `TMAX` torque for every non-MIT command and has no way to script a feedback dropout -
so stage 2 is what makes a SITL run mean anything, and stage 0 is replayed under it when it
lands.

| Stage | Content | Status |
|---|---|---|
| **0** | **Safety fixes, independent of Pos-Vel.** Refuse ALIGN when the origin is invalid and the vehicle is armed; invalidate the origin on any post-homing feedback loss; treat unlisted status codes as faults in RUN; gate `homing_stalled()` on a changed `frame_cnt` so one sample is not counted many times | **DONE 2026-12-06** in three commits, **SITL-verified 2026-12-06** - 8 of 8 runnable scenarios pass against the real C++ state machine |
| **1** | **A gimbal dataflash record** - per axis position, velocity, **torque**, status, freshness and `frame_cnt`. Prerequisite for tuning `HTTH` and `HTMS` at all, and the same record step 3f needs | **DONE 2026-12-06.** `GIMB`, 15 fields, 42 B/row, 46.1 Hz per axis measured. SITL-verified; **no hardware** |
| **2** | **Scripted-feedback mode in the fake gimbal** - console or script control of per-axis position, torque and status with the kinematic model frozen. Plus the `impedance_torque()` fix and `--mode` plumbing in `run_all3.sh`. **Also carries stage 0's validation**, which is why it is not merely tooling | **DONE 2026-12-06** in three commits. It did its job: the stage 0 matrix ran on 2026-12-06 and found the `GIMBAL-007` residual gap on real firmware |
| **3** | **Pos-Vel in RUN.** `CAN_Dn_PNU_PVEL`, used by `send_motion()`'s `POS_VEL` branch; the `KPMAX`/`KDMAX` check becomes MIT-conditional. Makes the mount commandable in mode 1 for the first time | **DONE 2026-12-06.** SITL-verified: the wire carries 1.047198 rad/s for `PVEL` 60. **No hardware** |
| **4** | **The host-side midpoint offset.** `_mid_offset_rad[]`, applied once in `set_target()` and once in `get_feedback()`; **the mechanical clamp relocates to the mount frame**; round-trip identity tests | **DONE 2026-12-06**, 14 gtests against the real backend. **Inert until stage 5 latches a midpoint** |
| **5** | **Pos-Vel homing** - `GIMBAL-002`. Leashed ramp, the seven-condition candidate test, the single exposure clock and `HCMAX`, revised backoff, the `HTOL`-only travel band, offset latch, `ZERO` phase removed | **NOT STARTED, gated on `GIMBAL-006`.** Stage 4 left it `latch_mid_offset()` and a four-part contract: **latch before `set_state(ALIGN)`**; **every axis must hold a valid midpoint before homing may complete**; ALIGN re-seeds the commanded angle from measured feedback; and no command jump may occur at the transition to RUN |
| **Docs** | Appendix 1 items 2, 4 and 5 of `PNUGimbal_CAN_Protocol_Type_CubeMars.md` - **PNU-owned, on the critical path and not ours**; then `README.md` section 8, the known-good set including the motor-side configuration, and `CHANGELOG.md` with a version bump | **NOT STARTED** |

**The stage 0 verification matrix. RUN 2026-12-06: eight scenarios, 8 PASS, 0 FAIL.** Base:
`run_all3.sh --no-root --opts 3 --gimbal-mode mit --fb-mode periodic --fb-rate 50`, watching
`gimbal.log` and the statustexts. Every case drove the **real C++ state machine** against a
SITL build of this tree and a real `vcan0`; no Python unit test is counted as evidence here.
`--no-root` builds the bus in a user namespace, so none of it needed root.

| # | Fix | Action | Expected | State |
|---|---|---|---|---|
| S0-1 | origin | `--gimbal-home`, reach RUN, `say gimbal silent`, wait > 500 ms | `feedback lost after N frames` x3, **`origin lost (feedback lost), homing required`**, `RUN -> FAULT` | **PASS** - silence at 57.0 s, detected at **57.500 s**, exactly `FB_TIMEOUT_MS`, after 2816 frames |
| S0-2 | origin | then `say gimbal resume` | feedback returns, mount **stays** FAULT, **no** automatic re-home | **PASS** - axes reported disabled at 63.020 s, no HOMING re-entry |
| S0-3 | armed | armed via `ARMING_SKIPCHK` bit 16, unhomed, clear the fault | `armed and not homed - mount refused`, `INIT -> FAULT` | **blocked, `GIMBAL-008`** |
| S0-4 | armed | *was: homed, then armed, then fault and clear, expecting ALIGN* | - | **WITHDRAWN** - see below |
| S0-5 | status | `say gimbal fault roll 0` in RUN | `roll axis not enabled (status 0x0)`, `RUN -> FAULT` | **PASS** - the code that was previously flown through |
| S0-6 | status | `say gimbal fault pitch 3` in RUN | `pitch axis not enabled (status 0x3)` - the undefined code | **PASS** - `pitch unknown (0x3)` then the fault |
| S0-7 | status | `say gimbal fault yaw A` in RUN | `yaw axis fault reported (status 0xa)` - regression, listed codes unchanged | **PASS** - wording unchanged for listed codes |
| S0-8 | samples | homing at `--fb-rate 5`, compared against `--fb-rate 50` | same endpoints and travel, no early endpoint at the low rate | **PASS** - 60.6 / 60.6 / 40.5 deg, mids -0.1, identical to the 50 Hz run and to 2026-10-30. 42.8 s against 39.9 s |
| S0-9 | samples | `--param` with `CAN_D1_PNU_HSTL 100`, `--fb-rate 3` | the stall is declared at the **frame** boundary, not the **tick** boundary - a difference the pre-`c99f88122b` code could not produce | **PASS** - dwell **shorter than the frame period**, the hardest case, and still 60.6 / 60.6 / 40.5, mids -0.1 |
| S0-10 | regression | boot with `PNU_HOME=0`, the shipped default | `PNU_HOME=0, zero not found` then ALIGN -> RUN, unchanged | **PASS on behaviour** - ALIGN -> RUN, no HOMING phase, no sweep commands at the fake. The boot warning **text** was not captured, see below |
| S0-11 | origin | homed, RUN, `say gimbal fault roll A` - feedback still flowing | `RUN -> FAULT (fault reported)` **and** `origin lost (motors disabled), homing required` | **PASS after the `GIMBAL-007` fix**; the same run **FAILED** before it, with zero occurrences of `origin lost` |

**S0-4 is withdrawn because it has no valid instance.** It was meant to be the benign
counterpart to S0-3 - a fault recovered while armed, with the origin still good. There is
no such case. **Every entry into FAULT queues a motor disable**, a disable invalidates the
origin, and so no fault can be recovered from with a demonstrably valid origin. What the
firmware would currently *do* in that situation is governed by the residual gap in
`GIMBAL-007`, not by a legitimate recovery path, and the case must not be written as if a
pass were the correct outcome.

**Two limits on the evidence, stated rather than glossed.** S0-10's boot warning text was not
captured: the gimbal's first statustexts fire before SITL hands STATUSTEXT to a connecting GCS,
and the dataflash logger opens about six seconds in. Slowing feedback to 4 Hz to delay the
transitions did not help. What is verified is the behaviour; the string is in the binary and its
branch was not touched. S0-9's **counterfactual was not executed** - no pre-fix binary was built
to watch it fail, so "the old detector would have declared a false endpoint here" is analysis,
not measurement.

S0-3 still needs `GIMBAL-008`. S0-4 stays withdrawn.

**Why stage 0 went first.** Those four items were defects in the firmware as it stood, they are
small, and they are reviewable without the homing rewrite in the way. One of them - the armed path
in `run_state_machine()` - let an unhomed mount reach RUN with `healthy()` true, which `GIMBAL-007`
explains.

**What landed, 2026-12-06.** Three commits, one logical change each, every one building on its own:

| Commit | Change |
|---|---|
| `47de7290b2` | **Origin validity.** The INIT chain is reordered so armed-and-unhomed faults instead of reaching ALIGN, and `invalidate_origin()` treats every feedback loss as a lost origin. The header comment claiming the zero survives a disable is gone |
| `819da6a1d6` | **RUN faults on anything not enabled**, not only the seven codes sec 7 lists, so `0x0` disabled and the undefined codes stop being flown through |
| `c99f88122b` | **`homing_stalled()` judges once per `feedback.frame_cnt`**, armed fresh in `homing_set_phase()` |

`PNU_HOME` defaults to 0 and that path is byte-for-byte unchanged, so an aircraft configured as
this one is behaves exactly as it did.

**Why stage 4 is separated from stage 5.** The clamp relocation is the quietest failure in the
whole change: `set_target()` currently clamps to `+/-_mech_limit_rad` *after* the direction
conversion, which silently assumes motor zero is the midpoint. With an offset that assumption is
false, and getting it wrong moves the clamp off-centre by the offset while everything still
appears to work. It deserves its own review and its own test.

**Nothing in stages 3-5 may be enabled by default.** `PNU_MODE` stays 0, `PNU_HOME` stays 0 and
`PNU_TL*` stay 0 until the hardware says otherwise.

## GIMBAL-006 - the drive output torque limit is the safety bound and the FC cannot verify it

| | |
|---|---|
| **Status** | **OPEN - and it must stay open.** The earlier "blocks `GIMBAL-005a` stage 5" is **superseded as a statement of fact**: stage 5 was implemented and has now run on hardware at four homing speeds. What is unresolved is not whether the code ships but **what bounds the torque**. No drive-side output limit has been independently verified, so every torque figure in `A33`/`A36` is a **logged sample, not a guaranteed bound**, and `HTRQ` remains endpoint *detection*, never limitation. Commissioning prerequisite, not firmware work |
| **Component** | vendor PC utility configuration. **`TLRL`/`TLPT`/`TLYW` were never implemented** - no parameters of those names exist; the drive-side limit is set in the vendor utility, not from the FC |
| **Versions** | n/a - the dependency is created by the Pos-Vel decision of 2026-11-24 |
| **Related** | `GIMBAL-002`, `GIMBAL-005`, `GIMBAL-009` (status faults in RUN), `RISK - a PMAX mismatch does not fail`, `GIMBAL-001` (feedback rate) |

**HARDWARE, 2026-12-18: `HTRQ` NEVER FIRED AT A REAL STOP.** Roll's SEEK_CW and RESEEK_CW both
reached the true mechanical stop with peak torque of 0.105 and 0.110 Nm, against `HTRQ = 0.2`.
The leash caps position error at 1.0 deg and the drive settles near 0.11 Nm, so **the torque
evidence stage 5 designed as primary is not produced by this hardware at all** and the angle-only
dwell - now gated on directional travel, see `A30` - is carrying every endpoint decision. `HTRQ`
was deliberately NOT lowered to suit: a threshold tuned to make a detector fire is not a
measurement of anything, and 0.11 Nm is this fake-free observation's only data point. What a
sustained contact actually costs, and what the drive would do if the leash were longer, are both
still unmeasured. This issue stays OPEN and the reason is now narrower and better evidenced.

**The exposure.** With MIT gone, the only thing bounding sustained contact torque at a mechanical
stop is a **drive-side output limit set in the PC utility**. There is no documented CAN readback of
any drive setting - not the mode, not the encoding ranges, not the current limit. So the entire
safety case for Pos-Vel homing rests on a value the FC cannot read, cannot verify and cannot
enforce.

**What commissioning must establish, with the SAR antenna installed under representative
conditions.** High controller gains with a deliberately low output torque limit is the intended
combination: the antenna sees substantial aerodynamic drag, so disturbance rejection needs gain,
while the stops and payload structure need the contact bounded. "High gains" means validated
stable gains, not the largest configurable values.

1. **A verified continuous output current / torque limit that remains effective while the motor is
   stalled with a persistent position error.** This is the safety case; everything else is
   contingent on it.
2. **Whether the utility's Overcurrent setting is a continuous limiter or a fault-trip
   threshold.** The sec 7 status table lists `0xA` Overcurrent as a *fault code*, which is at
   least consistent with a trip rather than a limit. **Settle this with CubeMars directly.** If
   no separate continuous limiter exists, then **no verified, configurable, mechanically safe
   continuous torque bound has been established**, and stop-based homing must not proceed on the
   assumption that one exists. **A bench observation of 2026-12-06 is recorded after this list; it
   does not answer this item.**
3. **Torque feedback validated as an instrument** - actual versus estimated, units, scaling against
   `PNU_TMAX`, update rate, noise amplitude (which sizes the hysteresis), and behaviour near the
   limit. Clipping or non-monotonicity there makes an 80 percent threshold unreachable or early.
4. **That one limit setting suits both normal operation and homing.** See the conflict below.
5. **Integrator release** - timing after saturation; whether reversing the target reverses torque
   promptly; and whether commanding the present angle, disable/enable, or **ceasing transmission**
   clears integral state. None of the three is documented. Specifically: **what the drive does
   after a homing abort, when the FC stops transmitting while an axis is pressed on a stop** -
   `allow_transmit()` returns false in FAULT once the disable has gone out, so the FC goes silent
   in exactly that situation.

**Bench observation, 2026-12-06 (PNU). This is the record for item 2, which stays OPEN.**
Vendor PC utility, one motor on a 24 V bench supply. The Overcurrent setting was `0.2`. External
torque was applied to the output by hand. The motor continued to operate and did not visibly shut
down.

**Four distinct quantities, which must not be conflated:**

| Quantity | Value | How obtained |
|---|---|---|
| DC bus current | up to about 0.7 A | read from the 24 V supply display |
| External applied torque | estimated up to about 5 N.m | **uninstrumented** - an operator estimate of hand effort, not a measured motor output torque |
| Motor phase current / Iq | **unknown** | not measured, and **not derivable** from the bus reading |
| Motor status code | **unknown** | the PC utility does not display the status feedback at all |

**No ratio between the `0.2` setting and the 0.7 A reading may be inferred, in either direction.**
Bus current is not phase current and is not Iq.

**What this does not establish.** It does not show whether `0xA` Overcurrent was raised, so nothing
here supports a claim that an overcurrent fault occurred, or that a fault was raised and ignored by
the drive. It does not establish what the `0.2` setting is: a continuous current limiter, a
fault-trip threshold, a normalised value or some other internal parameter all remain open.
**The actual protection behaviour is unverified and item 2 is not closed.**

**What it is evidence of.** Under one uninstrumented hand-loading condition the drive continued to
operate. That is a single observation of external behaviour. It is not a verified current bound and
not a verified torque bound, and it does not weaken anything in "The exposure" above.

**`PNU_HCMAX` is not a substitute for the bound this issue is asking for.** It is a
contact-duration backstop that limits **what the FC commands, not what the drive does** - see
`GIMBAL-002`. Shortening it reduces exposure time; it cannot establish a torque or current limit.

**Evidence capture requirement for any repeat.** The status code is observable over CAN but not in
the utility, so the FC must be attached and logging. **`LOG_DISARMED` defaults to `0`** in this
firmware (`AP_Logger.cpp:117`, no board or PNU override), and homing and bench work happen
disarmed - so with shipped defaults **no log exists at all** and neither `GIMB` rows nor `MSG`
records are produced. Set **`LOG_DISARMED = 1`** for bench work specifically: `2` is disabled on a
USB connection, and `3` discards the log on the next boot if the vehicle never arms. See
`GIMBAL-009` for what the two log streams do and do not capture, and for why the status code
matters beyond measurement.

**The conflict, named explicitly.** A single drive output limit has to satisfy **two different
requirements at once**: enough authority to reject aerodynamic disturbance on the SAR antenna in
flight, and little enough contact energy that pressing an axis against a mechanical stop during
homing is safe for the stops and the payload structure. **Whether one value can satisfy both is
unverified.** Establishing that compatibility is part of what commissioning has to deliver, and it
cannot be assumed.

The limit is a ceiling rather than a demand, so while the drive is unsaturated a higher ceiling
costs nothing in control terms. **That is not the same as the two requirements being compatible.**
Homing deliberately drives the axis into saturation, which is precisely where the ceiling stops
being a ceiling and becomes the contact force. Earlier wording in this issue - that this is "not a
control conflict", and that "one setting therefore serves both control requirements" - understated
that and **is withdrawn**.

> The conflict is **structural**, and exists if and only if the minimum limit required for
> acceptable disturbance rejection exceeds what the stops and payload structure can absorb
> **continuously for `PNU_HCMAX`**. **Which of the two it is cannot be decided from anything
> measured so far.**

If it resolves against us: reinforce the stops; or shrink the exposure (`HCMAX`, `HTMS`, `HSTL` to
the minimum the measured feedback rate supports); or abandon stop-based homing for an external
reference - a mechanical pin, an index pulse, or a commissioning-time zero against an absolute
reference. **Reject a two-configuration workaround** (low limit for homing, high for flight): it
needs two utility sessions and two power cycles per flight, and the FC cannot tell which
configuration is loaded.

**How the FC gets the number anyway. EVERYTHING IN THIS SUBSECTION IS `GIMBAL-005a` STAGE 5
DESIGN AND NONE OF IT IS IMPLEMENTED.** `CAN_Dn_PNU_TLRL` / `TLPT` / `TLYW` **do not exist in the
firmware today**, and neither do `PNU_HCMAX`, `PNU_HTMS` or `PNU_HTTH`. `AP_PNU_CAN` currently
defines 31 parameters at indices 1-31, ending at `PVEL`, with no `TL*` among them.

**What is implemented today**, for contrast: the MIT-era homing set `HOME` (18), `HVEL` (19),
`HKD` (20), `HKP` (21), `HSTL` (22), `HDLT` (23), `HTOL` (24), `HRTOL` (25) and `MARG` (26), with
`PNU_HOME = 0` refusing homing by default; the encoding limits `PMAX` (8), `VMAX` (9), `TMAX` (12);
and the RUN-path behaviour described in `GIMBAL-009`. **No torque-limit parameter, no torque
threshold and no endpoint torque check exists in any shipped build.**

The rest of this subsection is the planned design. `TLRL` / `TLPT` / `TLYW` would be
**operator-entered mirrors** of the commissioned values, per axis because the utility is configured
per motor and the three axes carry different loads. `TMAX` is protocol scaling and is a different
thing; the two must never be conflated. What stage 5 could do about an unverifiable parameter:

- **`init()` rejects `TL > TMAX`** - above it the feedback field saturates before the threshold can
  be observed, so homing could only ever fail at `HCMAX`, and it would fail mysteriously.
- **`0` refuses homing**, like `PNU_HOME`. A plausible default for a number obtainable only from
  commissioning is worse than no default.
- **Announce each axis' limit and derived absolute threshold once per boot**, because the value is
  unverifiable and silence is the failure mode `PNU-ISSUE(D6)` exists to remove.
- **Report the peak torque and achieved sample count at every endpoint confirmation.** Over three
  axes and two directions that is six independent samples of what the drive actually produces at
  saturation - the nearest thing to a readback that exists.

**What cannot be mitigated.** A `TL*` entered **lower** than the true drive setting makes the 80
percent threshold easier to reach, so endpoints confirm early, at a torque above what the operator
believes. **This fails in the unsafe direction and no FC-side check catches it.** It belongs in the
commissioning procedure as a two-person check, and it is accepted here as a named risk.

**Torque resolution.** The 12-bit feedback field spans `-TMAX .. +TMAX`, so one step is
`2 x TMAX / 4095` - about **0.00488 N.m** at the shipped `TMAX = 10`. At a low output limit that
matters:

| Verified limit | 80 percent threshold | Counts at `TMAX = 10` |
|---|---|---|
| 1.0 N.m | 0.80 | 164 |
| 0.5 N.m | 0.40 | 82 |
| 0.2 N.m | 0.16 | 33 |
| 0.1 N.m | 0.08 | **16** |

**`TMAX` is itself configurable in the utility** (protocol note sec 4), and in Pos-Vel it scales
nothing but feedback. **As an optional future optimisation - not a required parameter change and
not a prerequisite for anything** - the torque encoding range could be narrowed to roughly **twice
the verified output limit**, with `PNU_TMAX` matched to it, so that an 80 percent threshold lands
near 819 counts however low the limit is. The 2x headroom is what keeps transients above the limit
on scale, including backoff acceleration and whatever excursion produces an Overload. **Nothing
requires this, and it must not be attempted before a limit has been verified**, since there is
nothing yet to size it against. It also carries the standard hazard: a `TMAX`/utility mismatch
rescales every reading silently, and `PNU_TMAX` is already load-bearing for the Pos-Vel feedback
path.

**Two configurations are in play and they are not the same thing.** The **firmware defaults** are
`PMAX = 12.5`, `VMAX = 200 rad/s`, `TMAX = 10 N.m` (`AP_PNU_CAN.cpp` indices 8, 9, 12). The **bench
configuration in use as of 2026-12-06** is `PMAX = 1.2 rad`, `VMAX = 3 rad/s`, `TMAX = 10 N.m`. The
FC parameters and the utility settings must agree on whichever is in use; the protocol note records
that the manual is inconsistent about whether the velocity field is rad/s or rev/s. **Neither set
contains a verified output torque limit** - `TMAX` is an encoding range, as its own parameter
description says.

**Torque feedback is logged as of `GIMBAL-005a` stage 1**, 2026-12-06 - the `GIMB` record's `Trq`
column, `README.md` section 10.5.1. It was decoded on every accepted frame and consumed by nothing
until then, which is why the record was stage 1 of the plan and not a follow-up. **That makes the
instrument exist; it does not make the number trustworthy.** `Trq` is scaled by `CAN_Dn_PNU_TMAX`,
so a mismatch against the drive mis-scales it silently, and the planned `HTTH` would be a fraction
of the planned `PNU_TL*` - a commissioning value with no CAN readback, and neither parameter
exists yet. The log can show what the FC decoded. It cannot show what the motor produced.

## GIMBAL-007 - the origin is lost on any reboot, and an armed FC can reach RUN without one

| | |
|---|---|
| **Status** | OPEN **only for the payload-hold decision**, which is still owed by PNU. The armed-and-unhomed defect is fixed in `47de7290b2` and the residual gap in `b25ad80c2a`, both SITL-verified 2026-12-06 |
| **Component** | `libraries/AP_PNUGimbal/AP_PNUGimbal_Backend.cpp` - `run_state_machine()`, `check_feedback_timeout()` |
| **Versions** | the armed path has been present since 5.1.14 |
| **Related** | `GIMBAL-002`, `GIMBAL-005`, `CONFIRMED - the gimbal zero does not persist` |

**Confirmed, not assumed.** PNU confirmed on 2026-11-24 that the motor's zero reference must be
established again after startup, and that a zero established during a previous boot must never be
treated as valid. An FC reboot additionally loses the software midpoint offset, which lives in RAM.
**Either a motor reboot or an FC reboot therefore invalidates the homing result**, and normal
operation must stay inhibited until homing has run again.

| Event | Origin | Required response | Implemented? |
|---|---|---|---|
| FC reboot | lost | `_homed_this_boot` is false with RAM, homing re-runs | **yes**, and always was |
| Motor reboot | **lost** | clear the offset and `_homed_this_boot` | **yes** - surfaces as feedback loss, `47de7290b2` |
| Motor disable / enable | **lost** | clear the offset and `_homed_this_boot` | **NO** - see the residual gap below |
| Encoder reference changed in the utility | lost | `PNU_MAINT` latches until reboot | **yes**, and always was |

**RESIDUAL GAP - FIXED 2026-12-06, after stage 0 and verified by S0-11.** The correction is one
statement: `set_state()`'s `MAINTENANCE`/`FAULT` arm calls `invalidate_origin("motors disabled")`
immediately before `queue_enable(false)`. That is the **only** place the driver disables, so one
line covers all four routes into FAULT without touching any of them. It is idempotent, so the
feedback-loss route - which has already invalidated by the time it arrives - does not report
twice, and an un-homed mount reports nothing at all. Measured: S0-11 fails before the line and
passes after it; S0-1 still prints `origin lost` exactly once; S0-5 with `PNU_HOME=0` prints it
zero times.

**The gap as it was.**
`invalidate_origin()` has exactly one call site - `check_feedback_timeout()`. So the origin
is discarded when an axis stops reporting, and **not** when it is merely disabled. That
matters because **every entry into FAULT queues a motor disable**: `set_state()`'s
`MAINTENANCE`/`FAULT` arm calls `queue_enable(false)`, and `allow_transmit()` keeps the
driver talking just long enough to flush it. A status fault with feedback still flowing -
`fault roll A` on the bench, an overcurrent in the air - therefore disables the motors,
which invalidates the origin, while `_homed_this_boot` stays set.

Nothing consumed that stale flag, because the only route back to INIT is the uncallable
`request_clear_errors()` - `GIMBAL-008`. The two masked each other, which is why this one had to
be closed first. **It now is, so `GIMBAL-008` is safe to close on its own merits.**

The source comment that says *"the encoder zero lives in the drive and survives a disable/enable,
only removing power loses it"* is **contradicted by this confirmation** and must be corrected,
because `run_state_machine()` reasons from it when it sends a re-initialised mount to ALIGN rather
than HOMING.

**THE DEFECT.** `run_state_machine()`, INIT branch:

```cpp
const bool armed = hal.util->get_soft_armed();
if (_homing_enabled && !_homed_this_boot && !armed) {
    set_state(State::HOMING, "all axes enabled");
} else if (_homing_enabled && armed) {
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "PNUGimbal: homing skipped, vehicle is armed");
    set_state(State::ALIGN, "armed, homing skipped");
}
```

A fault cleared in flight routes an **unhomed** mount to ALIGN and then RUN, where `healthy()`
returns true, mount targets are accepted and the mechanical clamp is referenced to an origin that
does not exist. The existing comment justifies this as an `ARMING_SKIPCHK` bit 16 escape hatch,
which was defensible while origin persistence was merely assumed. With the loss confirmed it is the
condition PNU explicitly forbids.

**CORRECTION, 2026-12-06.** This entry and commit `47de7290b2` both said the path was
"reachable today with `PNU_HOME = 1`". **That was wrong.** Reaching it needs the mount to
re-enter INIT while armed and unhomed, and the only route into INIT after boot is
`request_clear_errors()` - which has **no caller anywhere in the tree** (`GIMBAL-008`). So
the branch was unreachable in the shipped firmware, the fix is **defensive rather than
corrective**, and it cannot be exercised in SITL until a fault-clear trigger exists. The
hazard it guards against is real and returns the moment such a trigger is added; nothing
about the fix changes. Only the claim about reachability does.

**FIXED in `47de7290b2`, 2026-12-06.** The chain is reordered rather than guarded, because the old
ordering also mislabelled the benign case - a mount that had homed and was then armed was told
"homing skipped, vehicle is armed". The new order is `!_homing_enabled`, then `_homed_this_boot`,
then `armed`, then HOMING, and only the armed-and-unhomed row changes behaviour. `invalidate_origin()`
landed in the same commit, so the refusal has something that can actually trigger it.
**SITL-verified 2026-12-06** for the three fixes the matrix can reach. The armed-and-unhomed
refusal itself is still **verified by reading only** - S0-3 needs `GIMBAL-008` before the mount
can re-enter INIT at all.

**Detection mechanisms, and what each one cannot do.**

| Mechanism | Detects a motor reboot? | Limit |
|---|---|---|
| **Feedback timeout** (`FB_TIMEOUT_MS`, 500 ms) | **yes, primarily** - a power-on cycle far exceeds it | gives no cause; a bus glitch is indistinguishable |
| Status transition to `0x0` disabled | unlikely | protocol note sec 1: motors are **enabled at power-up**, so it reads `0x1` to `0x1` |
| `frame_cnt` discontinuity | no | an FC-side counter; a motor reboot does not reset it |
| Position discontinuity | **weak evidence only** | a reboot re-establishes zero at the present position, so the reported angle jumps toward 0 - but the **absence** of a jump proves nothing |

The asymmetry is the whole point: **a discontinuity is evidence of loss; its absence is not evidence
of validity.** A recovered angle close to the previous one is explicitly insufficient.

**The resulting policy.** Because no mechanism distinguishes a reboot from a bus glitch, the only
sound rule is the conservative one:

> **Any feedback invalidation on any axis after homing has completed invalidates the origin.**
> Clear the offset, clear `_homed_this_boot`, enter the existing fault path. **Never re-home
> automatically**, in flight or otherwise. Recovery is operator-initiated through
> `request_clear_errors()` and only reaches HOMING on the ground, disarmed.

**The operational cost, stated so nobody meets it by surprise.** A feedback gap longer than 500 ms
in flight ends gimbal stabilisation for the remainder of that flight. That is the correct trade - a
bogus origin under a heavy payload is worse than no stabilisation - and it is accepted here
deliberately. If a bench session later establishes that the drive has a power-on signature, the
rule can be narrowed; it cannot be narrowed on the evidence available now.

**Open decision: what holds the payload afterwards.** FAULT disables the motors, which leaves a
heavy SAR payload unsupported in flight - and the manual does not define what an enabled motor with
no outstanding command does either. The alternative is a degraded hold state: motors enabled, each
axis commanded to the angle it held at invalidation (origin-free, because it is relative), mount
targets refused, `healthy()` false. PNU's instruction is to handle the condition consistently with
existing fault handling, which points at FAULT; the payload-support argument points at the hold
state. **This is a safety decision for PNU and is the one to escalate first.**

## GIMBAL-008 - FAULT cannot be cleared, and the zero cannot be set by hand

| | |
|---|---|
| **Status** | OPEN. Found 2026-12-06 while preparing the `GIMBAL-005a` stage 0 SITL matrix |
| **Component** | `libraries/AP_PNUGimbal/AP_PNUGimbal_Backend.{h,cpp}` - `request_clear_errors()`, `request_zero()` |
| **Versions** | present since 5.1.13 |
| **Related** | `GIMBAL-002`, `GIMBAL-007`, `GIMBAL-005a` stages 0 and 2 |

**Both operator actions are public, both are documented as the operator's route, and
neither has any production caller.** Not a MAVLink handler, not a parameter, not an
auxiliary function, not the mount layer, not a test. The only references in the tree are
the declaration, the definition and one comment that names `request_clear_errors()` as the
way out of FAULT.

```
grep -rn "request_clear_errors\|request_zero" --include=*.cpp --include=*.h .
```

returns their declaration, their definition and one comment. No MAVLink command, no
parameter, no auxiliary function and no mount-layer call reaches either.

**Four consequences.**

1. **FAULT is terminal until a power cycle.** `run_state_machine()` says both terminal
   states are "terminal until something explicitly clears them. FAULT is left by
   `request_clear_errors()`" - which nothing calls. A gimbal that faults stays faulted.
2. **`PNU_HOME = 0` has no remedy.** That path warns "zero not found - limits are
   relative" and the design says the zero "has to be set by hand". There is nothing to set
   it with. This matters directly to `GIMBAL-002` option 1, which proposed leaving homing
   off and setting the zero manually - that option does not currently exist.
3. **It made `GIMBAL-007`'s armed-and-unhomed branch unreachable**, because the only route
   back into INIT is through the uncalled function. See the correction in that entry.
4. **Two of the four stage 0 fixes cannot be reached in SITL**, which is why the stage 0
   integration matrix is blocked on this rather than on the fake gimbal.

**It used to mask a second defect; that one is now closed.** `GIMBAL-007` recorded a residual
gap - entering FAULT disables the motors, which invalidates the origin, while
`invalidate_origin()` fired only on feedback loss, so `_homed_this_boot` could survive a status
fault that destroyed the origin. Closing this issue while that stood would have opened the exact
hazard stage 0 exists to prevent. **The `GIMBAL-007` gap was fixed on 2026-12-06 and verified by
S0-11, so that ordering constraint is discharged** and this issue can be taken on its own.

**What a trigger would look like** - a design decision, not taken here. A MAVLink
`MAV_CMD_`, an auxiliary function, or a write-one-shot parameter are all plausible; the
arming interlock and the `MAINTENANCE` latch both have to keep working whichever is chosen,
and a clear that can be issued in flight needs the same scrutiny `GIMBAL-007` gave to
re-homing in flight.

## GIMBAL-009 - one non-enabled status frame in RUN disables the mount for the rest of the boot

| | |
|---|---|
| **Status** | OPEN. **Policy decision required before any code change.** No firmware change is proposed here |
| **Component** | `AP_PNUGimbal_Backend::run_state_machine()` RUN branch; `AP_PNUGimbal_CubeMars::status_is_fault()`, `status_str()` |
| **Versions** | `0xA` has faulted RUN since **V5.1.13** (`aae225b5c6`); **V5.1.31** `819da6a1d6` broadened the test to every non-`0x1` code; **V5.1.31** `b25ad80c2a` added the origin invalidation. See the verified history below |
| **Related** | `GIMBAL-006` (the unverified torque bound), `GIMBAL-007` (origin invalidation on disable), `GIMBAL-008` (FAULT cannot be cleared), `GIMBAL-001` (feedback rate) |

### Confirmed firmware behaviour - read from source, not inferred

`D0[7:4]` is a 4-bit **enumeration**, not a bitfield. `0x1` enabled and `0xA` overcurrent are
mutually exclusive values of one field, so **there is no "enabled, with a fault bit also set" state
for the FC to observe or tolerate.** `status_str()` defines `0x0` disabled, `0x1` enabled, `0x8`
overvoltage, `0x9` undervoltage, `0xA` overcurrent, `0xB` MOS overtemp, `0xC` winding overtemp,
`0xD` comms loss, `0xE` overload.

In the RUN branch of `run_state_machine()`:

```cpp
if (!status_is_enabled(_axis[axis].feedback.status)) {
    report_axis_fault(axis, status_is_fault(...) ? "fault reported" : "not enabled");
```

There is **no debounce and no counter**. A **single feedback frame** carrying any value other than
`0x1` takes the mount to FAULT. FAULT queues a **disable for all axes** and, since `b25ad80c2a`,
calls `invalidate_origin()` - so the origin is discarded and `_homed_this_boot` is cleared. Per
`GIMBAL-008` there is **no production fault-clear interface**, so the mount stays down until a
reboot. **The chain** from a reported fault through FAULT, disable and origin loss was verified on
real firmware by SITL case `S0-11`. **The absence of any debounce** is established by reading the
source, not by that test, which injected a persistent status rather than a single frame - see
`S9-1` under "Pending verification" below.

### Version history - verified against the tree, not assumed

An earlier revision of this issue dated the whole behaviour to the stage 0 work and cited the wrong
commit. Corrected:

| Version | Commit | What changed |
|---|---|---|
| **V5.1.13** | `aae225b5c6` | The lifecycle state machine lands. RUN already faults on `status_is_fault()`, which **already lists `0xA`**, and the FAULT arm already calls `queue_enable(false)`, which loops over all three axes. **A single `0xA` frame has taken RUN to FAULT and disabled every axis since this version.** |
| **V5.1.31** | `819da6a1d6` | `GIMBAL-005a` stage 0. The RUN test is broadened from `status_is_fault()` to `!status_is_enabled()`, so `0x0` disabled and the undefined codes `0x2`-`0x7` and `0xF` fault as well. **This did not change the handling of `0xA`** or of any of the seven listed fault codes. |
| **V5.1.31** | `b25ad80c2a` | `GIMBAL-007` residual fix. The FAULT arm also calls `invalidate_origin()`. **The origin loss is the genuinely new part of this chain**, and the only part introduced on 2026-12-06. |

`47de7290b2`, cited in the first revision, is a different stage 0 commit - "refuse RUN without a
valid origin" - and is not the origin of this policy. **The version was not bumped for any of the
three 2026-12-06 commits**; all of them sit at `PNU_OFP V5.1.31`.

The 2026-12-06 broadening was a deliberate fix, not an oversight: a motor reporting a code this
driver has no model for is not known to be holding the payload, and the previous behaviour flew on
through it. But the `0xA` case this issue is really about predates it by eighteen versions.

### Unverified - real motor fault semantics

Nothing below is known, and none of it can be read from the vendor PC utility, which does not
display the status feedback:

1. Whether the drive **latches** a fault code or reports it only while the condition persists. A
   latched code makes any debounce useless; a momentary one makes it meaningful.
2. Whether the drive **continues to produce torque** while reporting a non-`0x1` code, or has
   already shut its output down. This decides whether "keep commanding it" is even a real option.
3. Whether a transient code occurs at all in normal operation, and under what loading.
4. Whether the seven fault codes warrant one policy. `0xD` comms loss and `0x0` disabled are not
   the same event as `0xA`; `0xB` and `0xC` overtemperature are conditions where continuing is
   actively harmful. A single `status_is_fault()` verdict for all of them is probably wrong, and
   probably wrong in both directions.

### Two separate behaviours that must not be conflated

| | What it is | Status |
|---|---|---|
| **Motor-driver torque behaviour during a fault** | What the CubeMars drive itself does to its output when it reports a non-`0x1` code - whether it keeps producing torque, folds back, freewheels or latches off, and whether it holds the axis or drops it | **UNVERIFIED.** Not observable in the vendor utility, which does not display status at all. No CubeMars motor has produced a status code for this project |
| **FC fault response** | What `AP_PNUGimbal` does on receiving that code - FAULT, all-axis disable, origin invalidation, no recovery before reboot | **CONFIRMED FROM SOURCE**, and partly from SITL case `S0-11` |

The FC response is fully known and the drive behaviour is entirely unknown, so **the combined
physical outcome is unknown**: the FC commanding a disable says nothing about whether the drive was
already holding, already slipping, or already off. Reasoning about payload safety requires both
halves, and only one is in hand.

**This is coupled to `GIMBAL-006`.** The FC's response was tolerable while the drive was assumed to
limit its own output. `GIMBAL-006` item 2 is unverified, so the exposure cannot even be sized yet.

### Future policy alternatives - none selected

| | Policy | Status |
|---|---|---|
| **A** | **Immediate all-axis FAULT, disable and origin invalidation on any non-`0x1` status.** The current shipped behaviour | **In force. Remains in force until this issue is resolved** |
| **B** | **Per-status-code classification.** Distinct handling per code - for example treating `0xB`/`0xC` overtemperature as immediate and some others as tolerable for a bounded window | **Not selected. Requires 1-4 above** |
| **C** | **Degraded payload holding.** Continuing to command some axes rather than dropping all three, reviewed jointly with `GIMBAL-007` because holding without a valid origin is a different hazard from holding with one | **Not selected. Requires 1-4 above and a joint `GIMBAL-007` review** |

**B and C must not be selected without hardware evidence**, and **no debounce, filter or tolerance
window may be introduced** before 1-4 are answered. A window chosen without knowing whether codes
latch, and whether torque continues, would be a guess at safety-critical logic.

**Sequencing.** The fault semantics and the payload-holding policy must be understood **before**
this behaviour is exercised in flight, not after. Evidence for 1-4 is to be gathered on the bench,
with the FC attached and logging, alongside the `GIMBAL-006` commissioning measurements. Flight
exposure is not a means of collecting it.

### Pending verification - NOT EXECUTED

| Case | Setup | Expected | Status |
|---|---|---|---|
| **S9-1** | Reach RUN with a valid origin and feedback flowing. Inject **exactly one** feedback frame carrying `0xA` on one axis, with the **immediately following frame back at `0x1`** | `RUN -> FAULT (fault reported)`; `queue_enable(false)` for **all three** axes; `origin lost (motors disabled), homing required`; `_homed_this_boot` cleared; no recovery without a reboot | **PENDING. NOT RUN.** No result is claimed |

**S9-1 is not S0-11.** `S0-11` injected a **persistent** fault status and confirmed the chain; it
does not demonstrate that a **single** frame is sufficient. That currently rests on reading the
source - there is no counter and no debounce in the RUN branch - and S9-1 is what would confirm it
on real firmware.

**A harness gap blocks it today.** The fake gimbal's console offers `fault AXIS CODE` and
`clear [AXIS]`, which set and clear a **sticky** status. **There is no way to emit a one-frame
status pulse**, so S9-1 needs a new fake-gimbal capability before it can run. That capability is
tooling, not firmware, and is not proposed here.

### What the existing logs do and do not capture

No code change is needed to start gathering bench evidence, but the two streams are not equivalent
and neither is sufficient alone.

**`GIMB` is a periodic snapshot, not an event record.** `log_feedback()` fires on
`tick % AP_PNUGIMBAL_LOG_DIVISOR` - divisor 2, so about 45 Hz against the roughly 90 Hz achieved
loop - and it logs `_axis[axis].feedback.status`, **the latest stored value**. A frame arriving
between two log ticks is overwritten by the next frame and its status is never sampled, so
**`GIMB` can miss a short-lived status code entirely.** How often depends on the real feedback
rate, which is itself open (`GIMBAL-001`). `FCnt` deltas reveal that frames were skipped but not
what they carried. `GIMB` rows use the non-critical `Write()` and are dropped silently when the
buffer is full. `GIMB` is not gated on state, so it does keep logging through FAULT, and it is the
only stream carrying `Trq`, `Pos` and `St` context.

**`MSG` is the event record.** `report_status_change()` compares against the **previous frame**,
not the previous log row, and is deliberately unrate-limited, so every transition is emitted -
including a single-frame one that `GIMB` would miss - at `MAV_SEVERITY_CRITICAL` for anything above
`0x1`. `set_state()` is edge-triggered the same way, so the RUN to FAULT transition and
`report_axis_fault()`'s reason string are emitted too. These reach DataFlash as `MSG` records,
which **request** a critical write (`WriteCriticalBlock`, `LogFile.cpp:369`).

**A critical write is prioritised, not guaranteed.** `is_critical` only grants access to a reserved
portion of the write buffer; if `space < size` the record is **still dropped** and counted in
`_dropped` (`AP_Logger_File.cpp:480`). The write also lands in a RAM ring buffer that the IO thread
flushes later, so unflushed records are lost on power removal. **Do not treat `MSG` as a guarantee
that every event was recorded.**

**Both streams require an open log, and there is none by default while disarmed.**
`LOG_DISARMED` defaults to `0` (`AP_Logger.cpp:117`) and nothing in this firmware overrides it for
CubeOrangePlus. Homing and bench work happen disarmed. **Set `LOG_DISARMED = 1` for bench work.**
Not `2`, which is disabled whenever USB is connected - the normal bench condition. Not `3`, which
discards the log on the next boot if the vehicle never arms.

**Even with disarmed logging enabled, early events can be missing.** The DataFlash logger opens
some seconds into boot, after `AP_PNUGimbal` has already initialised, so status changes and
statustexts emitted during startup may appear on a connected GCS and not in the log file. This is
the same limitation recorded against `GIMBAL-005a` stage 4 check M14.

**Recommended evidence set.** Where practical, capture `GIMB`, `MSG` and a **raw CAN trace**
together on the same run. `GIMB` gives torque and position context, `MSG` gives the transition
instants, and only the raw bus trace shows every feedback frame - which is the only way to
establish whether a code latched or flickered, and the only stream not subject to log-buffer loss.

## SAR-001 - `0x404` carries no measured attitude

| | |
|---|---|
| **Status** | OPEN. This is step 3f |
| **Component** | `libraries/AP_PNUSAR/AP_PNUSAR_Nav.cpp`, `libraries/AP_PNUGimbal/` |
| **Versions** | sentinels since 5.1.22 |
| **Related** | `GIMBAL-001` blocks it; ICD sections 14.7, 16.1, 16.4 |

**Description and impact.** ICD section 16.4 forbids substituting setpoints and marking them
valid. The hazard is not to the FC: it is that **Lumir may validate their processing against
attitude that never varies, and not discover it until the gimbal is fitted.**

**What shipped in 3e changes the shape of this risk without removing it.** `0x404` carries
sentinels - `INT16_MIN`, `INT16_MIN`, `0xFFFF`, `ATT_Flags` empty - so a receiver that reads
values before flags sees obviously invalid numbers rather than a level, north-facing payload.
That is what 16.4 asks for. What it cannot do is guarantee that Lumir's receiver handles
sentinels at all: **an implementation that clamps or casts them produces something worse than
zeros would have been.**

**Mitigations, and the third is the one that matters.**

1. **Sentinels rather than zeros**, decided when 3e was written. The planned alternative - a
   parameter holding a placeholder attitude, switchable without a firmware build - was dropped
   and **never implemented**: there is nothing to parameterise once the frame itself says
   "unavailable".
2. **A boot-time warning while there is no attitude source** - `SAR: ATT age check off, no
   source` - on the pattern of the `PNU_HOME=0` warning.
3. **Lumir is told in writing that `0x404` is unpopulated for this phase, and what the sentinel
   values are.** A project action, not a code change. **STILL OUTSTANDING.**

**Consequence for `CAN_Dn_PNU_SCHK`.** Bit 2 (gimbal attitude age) is off by default and
**setting it today refuses every Start and terminates every observation**, because a constant has
no age. 3f is what makes that bit usable.

**What step 3f needs that this project does not yet have.**

- **A measured CubeMars feedback trigger and rate** - `GIMBAL-001`.
- Bench-tuned homing and `PNU_HOME=1` - `GIMBAL-002`.
- **Mechanical facts from PNU**: the axis stacking order; whether the SAR body axes coincide with
  the inner-axis frame; and the per-axis rotation sign for `DRLL`/`DPIT`/`DYAW`.
- **An agreement with Lumir** on the fixed transform between the SAR reference axes and the
  antenna electrical pointing axis (ICD 16.1).

## PNU-ISSUE D10 - `AP_Q30` camera routing

| | |
|---|---|
| **Status** | OPEN as an issue id. **FC-side work is COMPLETE**; what remains is KGCS implementation, which is not this repository |
| **Component** | `AP_Q30.{h,cpp}`, `AP_Mount*.{h,cpp}`, `GCS_PNU.cpp`, `GCS.h` |
| **Related** | `D11` is the capability gap behind it; `CAM-001`, `CAM-002` |

**Original description.** `AP_Q30` routed every camera function through `AP::mount()`, never
`AP::camera()`. Valid for Viewpro, where one serial protocol carries gimbal + camera, but on any
other mount all 27 camera calls fell through to the base class and did nothing, silently. Of
`AP_Q30`'s 30 `mount->` calls only three are genuinely gimbal operations - `set_angle_target()`
at line 53, `set_rate_target()` at 91 and `set_rate_target(0,0,0,0)` at 137. The other 27 are
camera operations addressed to the mount object: `set_zoom` x7, `IR_Color_Change` x6,
`set_camera_source` x4, `set_focus` x2, `record_video` x2, `set_tracking` x2, `get_zoom_times`
x2, `take_picture`.

**Result before Stage 1:** gimbal pointing works, every camera command silently does nothing, and
KGCS is told zoom is 0x. No error, no warning, no build failure.

**Staged resolution.**

| Stage | What | Status |
|:--:|---|---|
| 0 | Ask PNU whether KGCS TC2 must drive non-Viewpro cameras at all | answered: yes, via GCS-direct routing |
| 1 | Stop fabricating values; check the 27 unchecked camera return values | **APPLIED 2026-10-01 (5.1.1)** |
| 2a | Route through `AP::camera()`, `CAM1_TYPE` selects the destination | **APPLIED 2026-10-12 (5.1.3)**, hardware-validated 2026-10-13 |
| 2b | Absolute zoom | **CLOSED 2026-10-13 (5.1.5) by not implementing it in the FC** |
| 3 | `get_zoom_times` via `CAMERA_SETTINGS` | **DONE 2026-10-13 (5.1.6)**, bench-confirmed 5.1.7 |
| KGCS | EO/IR source (`C_SOURCE`), IR palette (`C_T_PALETTE`), object tracking and absolute zoom (`USER_4`) move to KGCS-to-VIO direct routing | **PNU/KGCS work, not this repo** |

**Why Stage 2 was not dual-dispatch.** `AP_Camera_Mount` - what `CAM1_TYPE=4` selects - already
forwards `set_zoom`, `set_focus`, `record_video`, `trigger_pic`, `set_tracking`, `set_lens` and
`set_camera_source` straight to `AP_Mount`. A try-mount-then-fall-back-to-camera scheme would
have been actively pointless: the fallback calls `AP_Camera_Mount`, which calls back into the
very mount that just failed.

**The Gremsy protocol answers arrived 2026-10-08 and cut the remaining work down rather than
unblocking it wholesale.** IR palette is `C_T_PALETTE`, EO/IR source is `C_SOURCE`, both over
`PARAM_EXT_SET`, and the camera is a separate component ID. Because **ArduPilot implements no
`PARAM_EXT_*` at all**, those two functions can only be reached by direct KGCS-to-payload
routing - they leave the FC entirely, and no amount of `AP_Q30` routing would have reached them.

**Mappings the GCS-direct work needs, now known.**

TC2 video source maps 1:1 onto `C_SOURCE` (`PARAM_EXT_SET`, uint32 in bytes 0-3, **binary not
ASCII**):

| TC2 `Tracking_CMD` | `C_SOURCE` |
|:--:|---|
| 10 EO full + IR PIP | **0** (EO+IR) |
| 11 IR full | **2** (IR) |
| 12 IR full + EO PIP | **3** (IR+EO) |
| 13 EO full | **1** (EO) |

IR palette is `C_T_PALETTE` 0-9, named: WhiteHot, BlackHot, Rainbow, RainbowHC, Ironbow, Lava,
Arctic, Globow, Gradedfire, Hottest. TC2 has six codes (14-19), so there is room to map them
properly instead of the current Viewpro workaround where Colors 3 and 4 fall back to
WhiteHot/BlackHot.

**Tracking is on the payload app via `USER_4`** (`p1=4, p2=0, p3=0, p4` 0 stop / 1 active /
2 EagleEyes; target rectangle with `p3=1`), **not** `MAV_CMD_CAMERA_TRACK_POINT` on the camera.
It also requires `C_SOURCE=1` and `TRACK_MODE=0` first.

**Absolute zoom is `MAV_CMD_USER_4` 31013, `p1=2, p2=0, p3=4, p4 = zoom x`** to the payload app
(component 26) - absolute zoom **in times**, no percentage, no divisor, no mode dependency. Being
`USER_4` to the payload app, ArduPilot has no route to it.

**Remaining limitation.** `MAVn_OPTIONS` bit 1 (`NO_FORWARD`) must be **clear** on the VIO link
for any of the GCS-direct routing to work.

## PNU-ISSUE D11 - what the MAVLink camera backend cannot do

| | |
|---|---|
| **Status** | OPEN as an issue id. One of the two gaps is resolved; the other is vendor-specific by nature and has left the FC |
| **Component** | `AP_Camera_MAVLinkCamV2.cpp` |
| **Related** | `D10` is *where* calls go; D11 is *what the destination can do* |

Measured against pristine 4.7.1:

| `AP_Q30` needs | `AP_Camera_MAVLinkCamV2` | `AP_Camera` base | Status |
|---|:-:|:-:|---|
| `record_video`, `set_zoom`, `set_focus` | yes | yes | works |
| `take_picture` | - | yes | works via base |
| `set_tracking`, `set_camera_source` | - | yes | base only - check it reaches a MAVLink camera |
| `get_zoom_times` | - | - | **RESOLVED 2026-10-13 (Stage 3)** |
| `IR_Color_Change` | - | - | **no path, and none possible** |

- **`get_zoom_times`** - resolved. `AP_Camera_MAVLinkCamV2` now decodes `CAMERA_SETTINGS`
  (msg 260). The gap was bigger than first assumed: the message was not even *routed* to
  `AP_Camera`, so a backend decode alone would have been dead code. A genuine upstream gap, and
  the fix is written to be submittable.
- **`IR_Color_Change`** - MAVLink defines no thermal-palette message. Vendor-specific by nature;
  would need Gremsy's own extension or the camera's parameter protocol. Cannot be ported from the
  Viewpro implementation. It is now GCS-direct.

**A more expensive route was considered and is not needed**, recorded because the idea is sound
and will come up again: the VIO streams `EO_ZOOM` and `IR_ZOOM` separately as telemetry indexes 0
and 1 from the payload app on component 26, so the FC could have selected the right one itself.
That would have required discovering component 26 (ArduPilot has **no** reference to
`MAV_COMP_ID_USER2` anywhere), sending a `SET_MESSAGE_INTERVAL` whose param1 Gremsy repurposes as
a vendor index, decoding `PARAM_VALUE`/`DEBUG` from that component, and routing those to `AP_Q30`
- which has no message handler, so a **second** `GCS_Common.cpp` hook.

## Gremsy VIO integration reference

Supporting material for `D10` and `D11`. The fuller message reference extracted from Gremsy
PayloadSDK 3.2.0 source lives in `VIO_MAVLink_Messages.md` in the repository root; it is the
message list the VIO actually implements and **overrides Gremsy's own
`Mavlink_Command_List_v2.0.0.pdf` where the two differ**. Taken as given - it has not been
verified against a running payload beyond the bench results recorded in `CHANGELOG.md` V5.1.4.

**The VIO addresses three components, not two.** Much of what KGCS needs is not on the camera at
all:

| | Component | Default |
|---|---|---|
| **C** camera | 100-105 | **101** |
| **G** gimbal | 154 or 171-175 | 154 |
| **P** payload app | 26 (`USER2`) | fixed |

`AP_Camera_MAVLinkCamV2::find_camera()` locates the payload with
`find_by_mavtype_and_compid(MAV_TYPE_CAMERA, compid, _sysid)` - see the component ID trap in
section 3.

### How the three control paths work

| Path | GCS -> ArduPilot | ArduPilot -> Gremsy payload |
|:--:|---|---|
| FC-managed gimbal | `GIMBAL_MANAGER_SET_ATTITUDE`, `GIMBAL_MANAGER_SET_PITCHYAW`, or `COMMAND_LONG` containing `MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW` | `AP_Mount` processes the target; `AP_Mount_MAVLink` generates `GIMBAL_DEVICE_SET_ATTITUDE` |
| FC-managed camera | standard camera commands addressed to the FC | `AP_Camera` dispatches supported operations to `AP_Camera_MAVLinkCamV2` |
| Direct payload control | commands or `PARAM_EXT_*` addressed to the VIO's actual System/Component IDs | `MAVLink_routing::check_and_forward()` routes the message without converting its command semantics |

Direct routing requires a learned route to the VIO and enabled forwarding. **The parameter for
this moved in 4.7**: it is now `MAVn_OPTIONS` bit 1 (`NO_FORWARD`). The old `SERIALx_OPTIONS`
bit 10 is deprecated and raises a prearm failure (`AP_SerialManager.cpp:860`).

### Message lists

**Gimbal Protocol V2** - an integration list, not a claim that the VIO implements every feature:

| Direction | Messages |
|:--:|---|
| GCS -> FC | `GIMBAL_MANAGER_SET_ATTITUDE`, `GIMBAL_MANAGER_SET_PITCHYAW` |
| FC -> GCS | `GIMBAL_MANAGER_INFORMATION`, `GIMBAL_MANAGER_STATUS` |
| FC -> Gimbal | `GIMBAL_DEVICE_SET_ATTITUDE`, `AUTOPILOT_STATE_FOR_GIMBAL_DEVICE` |
| Gimbal -> FC/GCS | `GIMBAL_DEVICE_INFORMATION`, `GIMBAL_DEVICE_ATTITUDE_STATUS` |

Command-based manager control also uses `MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW` and
`MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE`.

**Camera** - transport `COMMAND_LONG` / `COMMAND_ACK`; control `MAV_CMD_SET_CAMERA_MODE`,
`SET_CAMERA_ZOOM`, `SET_CAMERA_FOCUS`, `IMAGE_START_CAPTURE`, `IMAGE_STOP_CAPTURE`,
`VIDEO_START_CAPTURE`, `VIDEO_STOP_CAPTURE`; information `CAMERA_INFORMATION`,
`CAMERA_SETTINGS`, `STORAGE_INFORMATION`, `CAMERA_CAPTURE_STATUS`, `VIDEO_STREAM_INFORMATION`;
extended parameters `PARAM_EXT_REQUEST_LIST`, `_REQUEST_READ`, `_VALUE`, `_SET`, `_ACK`.
Gremsy parameter examples: `C_SOURCE`, `C_V_REC`, `C_T_PALETTE`, `C_V_AE`, `GB_MODE`. These
parameters belong to the VIO, not to ArduPilot's parameter database.

### What the FC can actually see, verified against 4.7.1

Of the five camera information messages, ArduPilot originally had an inbound decode for exactly
**one**, `CAMERA_INFORMATION`. `CAMERA_SETTINGS` was added by D10 Stage 3 in 5.1.6.
`STORAGE_INFORMATION`, `CAMERA_CAPTURE_STATUS` and `VIDEO_STREAM_INFORMATION` still have **zero**
inbound decode sites - every occurrence in the tree is ArduPilot *sending* them as a camera to a
GCS. **So those three reach a GCS by direct routing only, never the FC.**

**`PARAM_EXT_*` is not implemented in ArduPilot at all** - no handler for `PARAM_EXT_SET`,
`_VALUE`, `_REQUEST_LIST`, `_REQUEST_READ` or `_ACK` anywhere in the tree. That is what settles
the D10 Stage 2 question for `C_SOURCE` and `C_T_PALETTE`: they do not belong in the FC.

`MAV_CMD_SET_CAMERA_MODE` (530) appears **nowhere** in ArduPilot - neither sent nor handled - so
there is no FC path for it either.

### Integer zoom without an explicit level command, if it is ever needed again

1. **`ZOOM_TYPE_RANGE`** - if it ACKs, map `EO_zoom_times` 1..30 onto 0..100%. One command,
   clean - but see the mode-dependent divisor in `CHANGELOG.md` V5.1.5, which is why this was
   rejected.
2. **`ZOOM_TYPE_FOCAL_LENGTH` (mm) or `ZOOM_TYPE_HORIZONTAL_FOV` (deg)** - also absolute and also
   one command, but both need the lens specification from Gremsy to convert.
3. **Dead-reckoning** - `AP_Q30` already counts steps into `EO_zoom_times`; send timed continuous
   pulses and trust the counter. Needs nothing from the VIO, but it drifts with no feedback.
   **Note the ICD consequence:** reporting that counter in TM2 would put a *commanded* value on
   the wire as though it were measured, partly undoing what D10 Stage 1 fixed.

Capability flags cannot answer whether absolute zoom works: there is **one** flag,
`CAMERA_CAP_FLAGS_HAS_BASIC_ZOOM`, covering all five `CAMERA_ZOOM_TYPE` values. Only a live
command can - send `MAV_CMD_SET_CAMERA_ZOOM` with `param1 = 2` and read the `COMMAND_ACK`. This
needs no firmware change; Mission Planner or pymavlink can send it.

### Also worth knowing from the reference

- **Focus supports only continuous (`p1=1`) and auto (`p1=4`)** - no range - which matches what
  ArduPilot sends for `FocusType::RATE`.
- The gimbal mode flags carry a Gremsy extension **`0x4000`** for mapping mode.
- **`DO_MOUNT_CONTROL` (205) is listed as legacy v1.**
- A laser rangefinder reports through **`DISTANCE_SENSOR` (132)**, for which TC2/TM2 have no
  field.
- **Rate commands expire after 3 s.** 4.7.x added `mnt_target.last_rate_request_ms` and a 3000 ms
  timeout that zeroes all three rate axes (`AP_Mount_Backend.cpp:1192`); 4.6.2 had no such
  timeout, so a rate persisted until replaced. **KGCS must keep sending TC2 while a rate is
  commanded** - confirmed harmless in practice, because KGCS streams, and confirmed to behave the
  same on a Gremsy as on a Viewpro.

### Bench checklist, in order - all disarmed

1. Power up with the VIO connected. Record the `"Mount: %s %s fw:..."` and
   `"Camera: %s %s fw:..."` statustexts. Seeing **both** confirms gimbal and camera are separate
   components.
2. Record the camera's actual **component ID** and whether it heartbeats as `MAV_TYPE_CAMERA`.
3. Record the **`CAMERA_CAP_FLAGS`** bitmask from `CAMERA_INFORMATION`.
4. Send `MAV_CMD_SET_CAMERA_ZOOM` with `ZOOM_TYPE_RANGE` and read the `COMMAND_ACK`.
5. Check whether `CAMERA_SETTINGS` (260) is emitted after a zoom command, and whether its
   `zoomLevel` extension field is populated rather than NaN.
6. List the VIO's `PARAM_EXT` parameters and look for a zoom-level entry. **If one exists, KGCS
   can read it directly** over the routing path it already uses.

## PMU-004 - the driver tick was slower than its nominal rate

| | |
|---|---|
| **Status** | **IMPLEMENTED IN V5.1.26, PENDING HARDWARE VERIFICATION.** The loop is fixed and verified in SITL. Nothing about the target is known |
| **Component** | `libraries/AP_PNU_CAN/AP_PNU_CAN.cpp` `loop()`, and every tick-derived rate above it |
| **Found** | 2026-11-11, while giving the V5.1.25 log records a 10 Hz interval |
| **Fixed** | 2026-11-11, V5.1.26, in SITL only |
| **Related** | `PNUCAN-001`, `PNUSAR-003`, `PMU-001`, `PMU-002`, `PNU-ISSUE D7` |

**What it was.** `AP_PNU_CAN::loop()` slept for a whole period and *then* did its work, so
one tick cost the period **plus** the body. Every rate in the CAN backends is derived from
the tick count, so every one of them was slow by the same factor.

**Measured in SITL before the fix**, `CAN_D1_PNU_OPTS` 1, 3 and 7, 45 s per run:

| | Nominal | Before | After |
|---|---|---|---|
| driver tick, mean | 10.00 ms | 13.09 - 13.53 ms | 10.41 - 10.46 ms |
| PMU RTR / command per id | 10 Hz (ICD) | 7.32 - 7.58 Hz | 9.49 - 9.54 Hz |
| gimbal command per axis | 100 Hz | 69.4 - 71.8 Hz | 90.0 - 90.2 Hz |
| D7 Start interlock | 1.0 s | 1.462 - 1.677 s | 1.161 - 1.347 s |
| D7 Stop interlock | 1.0 s | 1.625 - 1.688 s | 1.273 - 1.300 s |

The step 2c effect is the one that mattered: the KGCS Start burst is 14 messages at 10 Hz
and ends at about 1.4 s, so the interlock was completing **after the burst had already
finished** - the race `D7` explicitly rejects a threshold of 14 for causing. The fix
restores the intended margin rather than creating a new behaviour.

**The fix.** Sleep to the next deadline, so the body's execution time comes out of the next
sleep. **No tick constant was changed**; they became true. An overrun runs its tick
immediately and re-bases the deadline on *now*, never accumulating and never repaying a
stall with a burst - measured, the longest run of consecutive short ticks is 1.

**Why SITL cannot close this.** Two reasons, and both are mechanism, not margin.

1. `delay_microseconds()` on a non-main SITL thread spins on `usleep(1000)` until the
   *simulated* clock passes the target (`AP_HAL_SITL/SITL_State.cpp:118`), so it is
   quantised to the 0.833 ms FDM step and overshoots every request by 1.2 - 5.3 ms at the
   median. The shortest sleep obtainable is 1.67 ms however little is asked for. That is the
   whole of the residual 0.4 ms, and ChibiOS has no such floor.
2. **`select()` behaves differently on the two HALs, and that is what sets the loop rate on
   the aircraft.** `AP_HAL_SITL/CANSocketIface.cpp:262` always enters the semaphore wait and
   always returns `true`. `AP_HAL_ChibiOS/CANFDIface.cpp:954` calls `checkAvailable()` first
   and **returns immediately when a frame is already queued**, blocking only on an empty
   FIFO and returning `false` on timeout. On the target the 2 ms
   `AP_PNU_CAN_SELECT_TIMEOUT_US` is therefore paid only on ticks that find nothing waiting,
   so the pre-fix loop rate was a function of **bus traffic**, which SITL cannot reproduce.
   Whether the fix changes the target by 30 % or by 3 % depends entirely on that, and it is
   unmeasured.

**No pre-fix hardware measurement exists, and none was taken.** It was considered and
declined on 2026-11-11: the FC and PMU are on a completed CAN harness and fitting an
analyser would mean modifying the physical wiring. The decision to proceed on the structural
argument alone was explicit. **Do not infer target timing from any figure above.**

**Required on the bench, before this is closed.**

1. **Actual CAN message rates.** `0x10000100` RTR frames per second, at `PNU_OPTS` 1, 3 and
   7. `tick_rate = RTR_rate_per_id x 10`. The acceptance criterion is that the rate no
   longer varies with `PNU_OPTS` - that was the real defect - not the absolute number.
2. **Step 2c engine Start and Stop timing**, on the real PMU, with PNU present. This is the
   sign-off item. PNU's 2026-10-19 figure (~1 to 1.5 s against an expected ~1.2 s) was
   measured with the defect present, so it does not carry over.
3. **CPU utilisation and stack headroom** for the `pnu_can` thread at the corrected rate.
   `SCHED_DEBUG` plus thread stack high-water. Estimated under 3 % of a core from reading
   the code; unmeasured.
4. **Shared-bus operation at `PNU_OPTS` 7**, which has never been exercised on hardware at
   all. Bus utilisation is estimated to rise from roughly 8.5 % to 10.7 % at 1 Mbit/s.
5. **Whether the real PMU minds 10 Hz.** The ICD specifies it, but the device has run
   against 7.5 - 9.5 Hz in every session so far, so compliance has never actually been
   exercised.

**What V5.1.28 does and does not contribute.** `PMUE` records the step 2c interlock's own
decisions and `PMUC` records the PMU message counts, both from the flight log rather than
from a statustext, so item 2 becomes diagnosable after the fact and item 1 gains a
cross-check: `PMUC`'s `RtrTx` delta divided by 5 is the per-id rate the FC believes it
achieved. **Neither replaces the measurement.** `RtrTx` counts frames handed to the
interface, not frames on the wire, and nothing in either record measures the driver loop
interval directly. Items 1 and 3 still need a CAN analyser and `SCHED_DEBUG` respectively.

## PMU-005 - the ECU (2nd-generation PMU) protocol, implemented and hardware-validated in part

| | |
|---|---|
| **Status** | **FIRMWARE:** implemented in **V5.1.29** - all three ECU messages decoded, transmitted and commanded. **DOCUMENTATION:** ICD and `pnu_kal.xml` synchronised to ECU draft **r3**, 2026-11-17. **SITL:** covers the stage 0-5 message set against a fake built from the ICD - polling, generation gating, the ENERGYCFG transaction and its refusals, timeouts and cancellation. **The r3 additions have PARTIAL SITL coverage** - the fake now models the full-tank `GAS` placeholder and its four read-back scenarios, but neither `start_gate` 19 nor the over-RPM cut throttle, so those two are documented only. **HARDWARE: validated end to end 2026-11-19** - ground and flight on a real ECU reporting VERSTS 2.00, FC V5.1.29, `CAN_Dn_PNU_OPTS = 1`, 1 Mbps, against a *development* GCS V1.0.0-rc and not the production KGCS. **Integration, not conformance:** every edge case below is untouched by it |
| **Component** | `PMU CAN Comm Protocol.md` V2.0 (Draft); `AP_PMUCAN` + `AP_PMUCAN_ECU` speak both generations; `Forced Submodule File/pnu_kal.xml` carries the KGCS interface |
| **Source** | `ECU_CAN_Protocol_r3.pdf`, **not stored in this repository**. Its revision date is recorded in `PMU CAN Comm Protocol.md`; the page count is unverified and is deliberately not quoted here |
| **Related** | `PMU-001`, `PMU-003`, `PMU-005a`, `CHANGELOG.md` "Documents, 2026-11-12" and "V5.1.29" |

**What it is.** The second-generation PMU is an ECU whose software 2.00+ adds three messages -
`ENERGYCFG 0x10000050`, `MODESTS 0x10000150`, `ENERGYSTS 0x10000160` - and defines ECU-specific
behaviour for the five existing commands and the existing status fields. The ICD now covers both
generations, in **two compatibility classes keyed on `VERSTS`**: below 2.0 is legacy messages and
legacy behaviour, 2.0 or higher enables the new set, and a `VERSTS` that cannot be obtained or
decoded counts as below 2.0.

**Two of the three are implemented as of 2026-11-13, and reach KGCS as of 2026-11-16.**
`PMU-005a` stages 1-3 added the VERSTS generation selection, the HOURCNT width branch and
`AP_PMUCAN_ECU`, which polls and decodes `MODESTS 0x10000150` and `ENERGYSTS 0x10000160` into the
`ECUM`/`ECUE`/`ECUC` records; stage 4 put both on the link as `TM60 51060` and `TM61 51061`.
`ENERGYCFG 0x10000050` landed in stage 5 as `TC60 50060`. **All three met a real ECU on
2026-11-19**, along the paths that run in normal operation - see the next paragraph. Every
edge case recorded in this issue is still SITL-only, against a fake built from this document.
This issue exists so the decisions behind the ICD are not re-litigated from memory.

**What the 2026-11-19 hardware run established, and what it did not.** Ground and flight tests
on a real ECU. FC firmware **V5.1.29**, `CAN_Dn_PNU_OPTS = 1`, **1 Mbps**, dataflash BIN logs
saved and reviewed. The ground station was a **development build, V1.0.0-rc, written
to exercise `pnu_kal.xml`** - it is not the production KGCS, and nothing below is evidence
about KGCS. See `GCS-004`.

| Established | Not established by this run |
|---|---|
| VERSTS reports **2.00** from a device, so `PROTO_ECU_V2` is selected rather than fallen back to | That any undefined `MODESTS` code behaves as guessed, or that the field ORDER is right. The values read plausibly for a whole session, which is inference, not a capture |
| Engine Start, Stop, `Engine_CHK_CMD`, `Battery_Control_CMD`, `Engine_Manual` and `Engine_Throttle_CMD` all reach the ECU and act | That the step 2c refusals still refuse. Only the **permit** path ran - Start about 5 s after Stop, inside the 10 s window. The refusal cases were not repeated; this project's record for them is SITL (2026-10-29, 2026-11-11) and no hardware run of them is recorded here |
| ECU telemetry is received and decoded, and `TM1`/`TM3`/`TM60`/`TM61` reach a ground station and display | That any field is **calibrated or accurate**. Reception and correct display are not accuracy verification of the sensor behind the field |
| `TC60`/`ENERGYCFG` reaches a real ECU, and Tank and Fuel changes come back in the reported values | That arbitrary **Battery and SOC** values are accepted. Both were deliberately sent as `0xFFFF` (keep), because a wrong value there could make the ECU misbehave |
| A 15-minute flight from 3 L initial fuel ended with 2 L actual and 2 L estimated, agreeing at the reported resolution | That fuel estimation is accurate in general. **One flight, one condition, 1 L of resolution** |
| An independent implementation parses and displays the `pnu_kal.xml` definitions, `TM60`'s zero CRC_EXTRA included | That the production KGCS will do the same |

**Communication fault and recovery was not retested on 2026-11-19.** Its evidence remains the
bench run of **2026-10-19** - CAN connector pulled while armed, RTL taken immediately, clean
recovery on reconnect - which was a **legacy PMU**, not an ECU, and predates every ECU message.
Do not read it as ECU evidence.

**The shared bus is no closer.** That run was the PMU alone on the wire, with no gimbal and no
SAR, at 1 Mbps and with no analyser attached.

**The one thing worth knowing for the FC.** The ECU draft asked for `ENGONOFF` Stop to be repeated
every 500 ms until confirmed; that was **not adopted** - Start and Stop are each sent once when the
requested state changes. `engineonoffstate()` already behaves exactly that way, retrying only a
failed CAN send, and V5.1.28's `PMUC` measured it at `CmdTx`/`RtrTx` = 0.800. So the decision costs
no work, and a future ECU implementation must not add a retransmission loop.

**Three questions for the ECU author**, none of them blocking today:

1. **A reliable completed-stop indication.** With Stop sent once, the Host needs a status field
   that distinguishes a stop that *completed* from one that *started*. The draft itself says
   `PSTS` STOP_SEQUENCE may be too brief to catch and `operation_mode` STOP can pass between
   100 ms polls. Until this is answered, confirming a stop is best-effort. **Open after
   2026-11-19:** Stop was commanded and the engine stopped, but nothing in that run
   distinguishes a stop that completed from one that merely started, which is the question.
2. **`AUX1STS.GCMD`, requested or effective.** The scale is settled - 0.1 % per raw count, raw
   100 is 10.0%, confirmed against `BATSTS.GAGE`'s own example. What is open is whether `GCMD`
   reports the setpoint as requested or as clamped into the EMS's internal 54-90% range. Until
   answered, `GCMD` cannot be used to confirm that a `BATCTRL` value was accepted unchanged.
   **Open after 2026-11-19:** `Battery_Control_CMD` was exercised against a real ECU, but no
   requested-versus-reported comparison across the clamp was reported, which is what would
   settle it.
3. **Undefined `MODESTS` codes** - `operation_mode` 2, a zero nibble in either half of byte 0,
   `start_gate` 1-3 and 14, `initial_fail` bits `0x08`/`0x10`/`0x40`/`0x80` - and the fact that
   the frame carries **no layout version**. `MODESTS` is still under development, so its field
   order must be re-validated against a capture before any decoder is frozen. r3 narrowed the
   gap but did not close it: `start_gate` **19 BLOCKED_CURRENT_FAULT** is now defined, so the
   undefined set is 1-3, 14 and above 19, and `initial_fail` `0x20` gained a full definition.
   The four undefined bits and the missing layout version are unchanged. **2026-11-19 narrowed
   the field-order risk without closing it** - a real ECU's `MODESTS` gated a `TC60`
   transaction and displayed sensibly through ground and flight, so `operation_mode` at least
   is very likely where the decoder expects it. That is circumstantial. No undefined code was
   provoked and no field-by-field capture was taken.

**Decided, and not to be reopened without a reason:** choke polarity is `0 = open, 1 = close` with
the ECU's `choke_setpoint < 50%` rule informational only; `ENERGYSTS.endurance` is displayed as
encoded with `0xFFFF` shown as Unknown and no Host-side estimate; `PSTS` bit 9 is a maintenance
indication cleared through the ECU's own UART service shell, never over CAN; the bit rate is a bus
property on both generations and never a version marker; `MODESTS` and `initial_fail` are
informational while under development, with the ECU enforcing its own start permissions; and
`ENERGYCFG.fuel` is the current **total measured** tank quantity, `round(litres * 100)`, with no
incremental-addition path.

**Remaining limitation.** ECU hardware now exists on this project and the normal-operation paths
were exercised against it on 2026-11-19, but **the draft as a whole has not been
conformance-tested** against a device, here or at the vendor: the undefined codes, the edge cases
and the three questions above are all still open, and no field-by-field capture has been taken.
The source PDF is not in the repository, so the ECU sections cannot be re-checked from a clone
alone - keep a copy with the project records.

### PMU-005a - the approved implementation plan, Stages 0-5

Approved 2026-11-13. Status by stage is kept in this table; `CHANGELOG.md` carries the
per-stage record once a stage lands.

| Stage | Content | Status |
|---|---|---|
| **0** | Minimal fake ECU in `Tools/pnu/sitl_can/` - VERSTS 2.00, the new ids and DLCs, fixed ICD-example MODESTS/ENERGYSTS payloads, a 32-bit HOURCNT payload. Legacy stays the default. Protocol encode/decode only, no ECU behaviour model | **DONE 2026-11-13** |
| **1** | VERSTS-based protocol identification in `AP_PMUCAN`: `UNKNOWN` / `LEGACY_PMU` / `ECU_V2` | **DONE 2026-11-13**, hardware 2026-11-19 - a real ECU answers VERSTS **2.00** and selects `ECU_V2` |
| **2** | `AUX2STS` HOURCNT width by generation - UINT24 legacy, UINT32 ECU. One branch, no schema change | **DONE 2026-11-13**, bench-verified |
| **3** | `AP_PMUCAN_ECU.{h,cpp}`: MODESTS at 10 Hz, ENERGYSTS at 1 Hz, on the free scheduling phases, active only in `ECU_V2` | **DONE 2026-11-13**, hardware 2026-11-19 - polled and decoded from a real ECU |
| **4** | MAVLink telemetry for ECU status - `TM60 51060` MODESTS at 10 Hz, `TM61 51061` ENERGYSTS at 1 Hz, both suppressed unless VERSTS confirms ECU 2.00+ | **DONE 2026-11-16**, hardware 2026-11-19 - both received and displayed by a development GCS |
| **5** | MAVLink telecommand for `ENERGYCFG` - `TC60 50060`, one bounded transaction at a time, readback-verified, at most three frames | **DONE 2026-11-16**, hardware 2026-11-19 - **Tank and Fuel only**; Battery and SOC were sent as `0xFFFF` (keep) |
| **Docs** | `pnu_kal.xml` carries the complete KGCS interface - every enum, bitmask, input control and UI state - so a ground station needs no CAN document. Re-synchronised against ECU draft r3 | **DONE 2026-11-17.** An independent *development* GCS was written from it and exercised the ECU messages on 2026-11-19; the production KGCS has not been integrated - `GCS-004` |

**What stage 3 added, in one place.** `libraries/AP_PMUCAN/AP_PMUCAN_ECU.{h,cpp}` behind
`AP_PMUCAN_ECU_ENABLED` in a new `AP_PMUCAN_config.h`; polls on phases 1 and 3 of the
10-tick window; three dataflash records - `ECUM` (MODESTS, 10 Hz), `ECUE` (ENERGYSTS,
1 Hz) and `ECUC` (the ECU link's own counters plus the selected generation, 1 Hz, written
on both generations). The ECU polls deliberately bypass `pmucan_rtr()` and the ECU
replies deliberately do not feed `_pmu_frames_seen`, so PMUC's counters and the health
bucket keep the meanings they had. No FC logic reads any decoded ECU field.

**What stage 4 added, in one place.** Two messages in `Forced Submodule File/pnu_kal.xml` -
`TM60 51060 SYS_ICD_FLCC_GCS_ECU_MODE_STATUS` (12 B, 10 Hz) and `TM61 51061
SYS_ICD_FLCC_GCS_ECU_ENERGY_STATUS` (11 B base + 2 B of MAVLink2 extensions, 1 Hz) - produced by
`AP_PMUCAN_ECU::publish_mode_tm()` / `publish_energy_tm()` on the CAN thread and sent by
`GCS_PNU.cpp`, the same producer/sender split TM1 and TM50 use. `BATSTS.GAGE` is decoded for the
first time, for `TM61.Battery_SOC` and for stage 5's SOC readback; no existing record gains a
column for it.

**The compatibility gate is `protocol_raw()`, not `protocol()`.** The CAN fallback is unchanged -
a device that has not answered VERSTS is still polled as an ECU - but MAVLink requires VERSTS to
have POSITIVELY confirmed 2.00 or higher, so a legacy PMU and an unconfirmed fallback both emit
nothing new. An old KGCS reports an error on an id it does not know; a CAN poll to a device that
ignores it costs nothing. That asymmetry is deliberate and approved.

**The ID block is 60.** `TC 50060` / `TM 51060` / `TM 51061`, following the SAR block's "+50"
precedent rather than claiming single-digit ICD numbers. Verified clear of `pnu_kal.xml`,
`common.xml`, `ardupilotmega.xml` and every file it includes - `csAirLink.xml`'s `AIRLINK_AUTH`
at 52000/52001 is the nearest neighbour, and `cubepilot.xml` (50001-50005) is not staged.
**Every existing message's CRC_EXTRA is unchanged**, re-derived from the generated bindings before
and after: TC50 231 and TM50 7 among them. `TM60`'s own CRC_EXTRA is **0**, which is a legal value
- the C parser looks messages up by id in a sorted table and 0 is just a number there - but a tool
that calls `mavlink_get_crc_extra()` and treats 0 as "unknown message" would get it wrong.

**`Mode_Age` is about 80 ms and `Energy_Age` about 970 ms in steady state, and both are correct.**
MODESTS is polled on phase 1 of each 10-tick window and TM60 is published on phase 0 of the next,
so the data is one window old; ENERGYSTS is polled on phase 3 of each 100-tick window and TM61 is
published on phase 0, so it is nearly a whole window old. That is why TM61's freshness threshold
is **2500 ms**: a 1000 ms threshold would have flickered on ordinary jitter. Publishing TM61 a few
ticks after its poll instead would cut `Energy_Age` to about 20 ms without changing the rate - not
done, because it was not part of the approved design.

**What stage 5 added, in one place.** `TC60 50060 SYS_ICD_GCS_FLCC_ECU_ENERGY_CFG` (8 B, the
CAN payload itself), a handler in `GCS_PNU.cpp` that checks `sysid_is_gcs()` and does nothing
else, and a bounded transaction state machine in `AP_PMUCAN_ECU`. Two new records, `ECUT` (every
TC60 at ingress, with its sender) and `ECUX` (one per transaction state change, carrying both the
commanded values and the readbacks); `ECUC` gained `CfgAcc` and `CfgBsy`. No existing record
changed.

**One transaction at a time, and the second command is refused rather than queued.** There is no
queue and no transaction id. A TC60 that arrives while one is running is counted, announced and
dropped; the running transaction keeps its own payload, attempt count and deadline. `_cfg_seq_seen`
matches `gcs().ECU_Cfg_Seq` at boot, so nothing is replayed on reconnect or reboot, and the FC
holds no persistent copy of any command.

**The one-second wait is a deadline, not a sleep.** The ICD says "wait 1 second, then compare".
Taken literally that can compare against an ENERGYSTS that arrived *before* the command, because
ENERGYSTS is polled once a second - so a readback counts only if the frame carrying it arrived
after `tx + 1000 ms`. The timeout is **3500 ms**: 1000 ms of wait plus one whole ENERGYSTS period
is about 2010 ms with no margin at all, 2500 ms would fail on a single lost reply, and 3500 ms
absorbs exactly one while still bounding an unverifiable transaction at 3 x 3.5 s. **Measured:**
with the device silenced immediately after the command, three attempts and
`MISMATCH_AFTER_3` arrived **10.528 s** after the TC60.

**The mode gate is conditional on MODESTS being usable, deliberately.** MODESTS is still under
development and a real ECU may not answer it; refusing every ENERGYCFG in that case would make the
aircraft unconfigurable over a message the ICD itself calls informational. With no fresh MODESTS
the frame goes out and the ECU - the final authority - applies or ignores it. With a fresh one
showing anything but DO_NOTHING or STANDBY, the command is refused before transmitting, and a mode
change *during* a transaction cancels it. Neither is a Start interlock: nothing in stage 5 reads
or writes step 2c's state, counters or windows.

**`GAS` cannot verify 0.01 L and is never reported as if it could.** `ENERGYCFG.fuel` is checked
against `floor(100 * fuel / tank)` or one point less, which is all the ICD offers. A quarter of a
litre in an 8 L tank is three percent; a litre either way hides inside one count on a large tank.

**What ECU draft r3 changed, 2026-11-17, and where each change landed.** Four items, all
documentation - no firmware, no message definition, no CRC_EXTRA moved, and all 306 generated
MAVLink messages compare identical to commit `829ef5545f`, the baseline used for the check.

| r3 change | Where it landed |
|---|---|
| VERSTS polled every 100 ms, not once at connection | `PMU CAN Comm Protocol.md` message table; the FC already did exactly this, so no code change |
| Over-RPM cut drops the throttle to a bench-set value stored in the ECU, 8% by default, rather than to zero | ICD `rpm_target` paragraph. Nothing in the FC reads the throttle readback |
| `start_gate` **19 BLOCKED_CURRENT_FAULT**, self-clearing when both current readings recover | ICD table; `pnu_kal.xml` TM60 `Start_Gate`, whose "undefined above 18" would otherwise have had KGCS display a defined code as Unknown |
| `initial_fail 0x20` fully defined, and the full-tank `GAS` placeholder it implies | ICD ENGSTS section, `initial_fail` masks and acceptance rule 8; `pnu_kal.xml` TM1 `Fuel_Quantity`, TM60 `Initial_Fail`, TC60 and TM61 `Cfg_Result` |

**Documentation completion is not hardware validation.** Of the four r3 changes above, the
2026-11-19 ECU run bears on the first only - VERSTS was polled throughout and answered 2.00.
`start_gate` 19, the over-RPM cut throttle and the `initial_fail 0x20` full-tank placeholder
were not provoked on hardware, and the first two are still not modelled by the fake either, so
they remain documentation against this project's reading of the ICD. `ECU_CAN_Protocol_r3.pdf`
is not in the repository and could not be opened during this work, so the ICD transcription was
checked for internal consistency, not against its source.

**Architecture: hybrid, decided rather than assumed.** One `AP_PMUCAN` backend with a
latched protocol generation, one version branch in the AUX2STS decode, and a separate
compile-guarded module for the two genuinely new messages. No Legacy/ECU backend split, no
inheritance, no protocol abstraction layer, no code moved for symmetry. The decisive reason
against a backend split: `create_backends()` runs at `AP_PNU_CAN.cpp:349`, **before**
`thread_create()` at line 353, so backends are constructed before any CAN frame can exist
and therefore before VERSTS can be known. Selecting a backend by protocol is impossible;
constructing both would duplicate `_engineonoffmode`, the two step 2c windows and the health
bucket, and both would claim the same five ids in a dispatch that stops at the first claim.

**The whole existing-message delta is one memcpy length.** Every other ECU difference -
ICMD type, GCMD scaling, PSTS bit meanings - is interpretation, and the FC interprets
nothing: every use of `PMU_Status.*` outside the decoder is a logger argument or a MAVLink
argument. The FC is a relay for PMU status, so those differences belong to KGCS.

**Scheduling headroom already exists.** `update()` uses phases 0, 2, 4, 6 and 8 of each
10-tick window (`stride = (100/10)/5 = 2`); phases 1, 3, 5, 7 and 9 are free. The ECU polls
go there, so the five legacy slots and `engineonoffstate()`'s calibrated 10 Hz are untouched.

**No new VERSTS polling mechanism is needed.** Slot 4 of the existing rotation already polls
VERSTS at 10 Hz and must keep doing so - removing it would change the measured RTR rate and
PMUC's meaning. "Identification happens once" therefore means *the decision latches*, not
that the frames stop; late-arriving legacy detection comes free from the existing poll.

**Three decisions taken against the earlier analysis**, recorded so they are not silently
re-litigated:

1. **Missing VERSTS falls back to `ECU_V2`, not to legacy behaviour**, with a GCS message
   once a second until a version arrives, and no interlock or inhibition of engine control.
2. **No five-sample hysteresis** on a generation change, and no forced-generation parameter.
   A single valid-BCD frame can therefore flip the generation; DLC 8 and nibble validation
   are the only filters. Accepted as simple-until-proven-otherwise.
3. **A late legacy VERSTS switches live**, without reboot, disabling ECU polls and leaving
   every step 2c counter and the engine state exactly as they were.

**The three findings, decided 2026-11-13:**

1. **Missing-VERSTS warning - APPROVED and implemented in stage 1.** The 1 Hz message is
   gated on `PMUCAN_Fail_Status == CONNECTED`, the health this backend already keeps, so an
   aircraft flying with no PMU fitted (`PNU-ISSUE D9b`, a supported configuration) and a PMU
   that has stopped answering are both silent. `PMUCAN_Fail`'s own semantics, including the
   difference between never-detected and lost, are untouched.
2. **HOURCNT width during the fallback - WORKAROUND REJECTED, kept as a bench item.** The
   width follows the selected generation, fallback included: `ECU_V2` decodes 32 bits even
   when that generation was assumed rather than reported. No `version_confirmed` flag, no
   special HOURCNT path. The residual risk is a real legacy PMU that never answers VERSTS
   **and** puts a non-zero value in the AUX2STS `RSV` byte, which the V1.05 source leaves
   undefined: engine hours would then read up to 16.7 Ms high. It is bounded by the fact
   that a module needs overhaul long before 100 h, so a valid count stays inside UINT24 and
   the low three bytes still read correctly. **Bench-checked 2026-11-13: the real legacy PMU
   answers VERSTS v1.00 and its `RSV` byte is zero**, so neither half of that risk has an
   instance on this hardware. See the bench items below.
3. **Existing VERSTS polling - APPROVED, and the ICD now asks for exactly it.** Slot 4
   keeps polling at 10 Hz, the rotation is untouched, and no new polling mechanism was
   added. The selection latches on the first valid reply; the frames deliberately keep
   coming, which is what the late-switch path needs. The r2 draft asked for VERSTS once
   after connecting and the FC polled it continuously anyway; **r3 changed the request to
   "poll every 100 ms (used for compatibility-check)"**, so what was a deliberate excess
   is now the specified behaviour and no divergence remains to defend.

**Bench items - BOTH ANSWERED on the real legacy PMU, 2026-11-13.** The two questions below were
open because the decoder had only ever read three bytes of AUX2STS, so no log from any earlier
bench session could carry evidence about byte 3. They were checked on the real device and both
came back as the stage 1 and stage 2 code assumes. Recorded from the bench report; no capture file
is stored in this repository.

1. **Does the real legacy PMU answer VERSTS (`0x10000140`), and with what MJ/MN?** - **Yes,
   v1.00.** The device replies to the existing slot 4 poll, so `LEGACY_PMU` is selected on real
   hardware within a second of boot and the `ECU_V2` fallback is **not** the normal path for this
   aircraft. The fallback remains what it was designed to be: the behaviour for a device that
   stays silent.
2. **What is in AUX2STS (`0x10000130`) byte 3?** - **Zero.** The reserved byte reads zero on the
   real device, so the UINT24 decode and a UINT32 decode of the same frame agree, and finding 2's
   residual risk - a silent legacy PMU with a non-zero `RSV` byte - has no instance on this
   hardware.

**The stage 2 width branch stays as implemented.** Byte 3 reading zero would allow one common
UINT32 decoder, but the branch is kept: it is one ternary, it keeps the decode matching what each
generation's ICD actually defines, and V1.05 still leaves the byte undefined for any other unit.
Decided 2026-11-13, no further stage 2 modification.

**Open items:**

- **CLOSED in stage 3 - the generation is now in the flight log.** `ECUC`'s `Proto` column
  carries the raw latched selection and the record is written on both generations, so a
  flight with no GCS attached keeps the evidence that the statustext used to carry alone.
  **Stage 4 answered the MAVLink half by deciding not to answer it** (approved Q3): a
  legacy or unconfirmed aircraft transmits no new message at all, so the generation
  reaches KGCS only as the existing boot statustext. The durable record stays `ECUC`.
  TM3's `Reserved` uint32 remains unwritten and is the obvious carrier if that is ever
  wanted - it would cost no CRC_EXTRA change, but it would put a non-zero value on a
  legacy link for the first time.
- **MEASURED in stage 3, still a bench item - ECU-only RTR polls reach an unidentified
  device** during the fallback window. In SITL it is **exactly two frames at boot**, one
  MODESTS and one ENERGYSTS, before VERSTS answers and selects legacy; the legacy fake
  ignores both and nothing else changes. The ECU draft says the ECU ignores unexpected
  frames and the real legacy PMU's behaviour is still unspecified, so confirm on the bench
  that those two frames are harmless - now that VERSTS is known to answer at v1.00, the
  window is the boot gap and nothing more. **2026-11-19 does not cover this:** that run
  was an ECU, which is supposed to answer those polls, and the question is what a real
  *legacy* PMU does with them.
- **Stage 3 decoded MODESTS against a draft that is still under development.** The frame
  carries no layout version and VERSTS identifies software, not frame layout, so the field
  order must be re-validated against a real capture before the decoder is trusted.
  **PNU confirmed 2026-11-17 that the ECU transmits MODESTS at 10 Hz**, which settles its
  availability and retires the risk that a real ECU might never answer it: the stage 5 mode
  gate and the KGCS Apply gate can both require a fresh MODESTS without making the aircraft
  unconfigurable. The field ORDER is still unvalidated and still matters more than it did,
  because `operation_mode` now gates a transmitted command. **2026-11-19 weakened this and did
  not close it:** a real ECU's MODESTS drove that mode gate through a `TC60` transaction and
  displayed sensibly on the development GCS across ground and flight, so `operation_mode` is
  very likely where the decoder puts it. That is circumstantial evidence from plausible values,
  not a bit-level capture checked field by field, and it says nothing about the undefined codes.

- **DOCUMENTED IN r3, and it makes the fuel readback weaker than stage 5 assumed.**
  `initial_fail 0x20` now has a full definition - no good fuel quantity saved, whether it
  was never set, cannot be read, is below zero, or exceeds the tank - and r3 adds that
  **while that bit is set the ECU substitutes a full tank and reports `GAS` 100%**. That
  creates a case stage 5 cannot distinguish: a `fuel == tank` command expects exactly 100%
  back, which the placeholder already satisfies, so `Cfg_Result` reports **OK** whether the
  ECU applied the command or ignored it. The implemented algorithm is unchanged and no FC
  logic was added - `0x20` is not read by the FC and must not be, because the ICD forbids
  the Host evaluating it. The limitation is documented instead, in the ICD's acceptance
  rule 8 and in `pnu_kal.xml` under TC60, TM1 `Fuel_Quantity` and TM61 `Cfg_Result`, with
  the KGCS display rule that `0x20` may corroborate but never acknowledges: it says a valid
  quantity exists, not that a given command established it, and a bit that was already
  clear proves nothing by staying clear.

  **REPRODUCED IN SITL 2026-11-17, not merely inferred.** The limitation above was
  derived from reading the code; it is now measured. The fake PMU gained the r3
  fuel-initialisation state - `0x20` set while no quantity is stored, `GAS` 100% as the
  placeholder, both clearing together on an accepted ENERGYCFG - and a silent-ignore
  fault injection that drops the command while still answering every status request
  with a mode the FC accepts. That last part is what made the case reachable at all:
  the fake previously gated acceptance on the same `operation_mode` it reported in
  MODESTS, so the FC and the fake could never disagree about whether a command was
  allowed. Four scenarios:

  | Scenario | Measured `Cfg_Result` | Frames | `0x20` after |
  |---|---|---|---|
  | accepted, `fuel == tank` | **2 OK** | 1 | cleared |
  | **ignored, `fuel == tank`** | **2 OK** | 1 | **still set** |
  | ignored, `fuel < tank` | **3 MISMATCH_AFTER_3** | 3 | still set |
  | `start_gate` 19 | - | - | `TM60` and `ECUM` both carry 19 raw |

  Row 2 is the false OK: the FC announced "ENERGYCFG verified after 1 frame" while
  the ECU had dropped the command and its own status still said the fuel level had
  never been set. Row 3 bounds it - the comparison works whenever it can see a
  difference, so **only `fuel == tank` is blind**, exactly as documented and no wider.
  `TM60.Initial_Fail` 0x20 stayed set throughout both ignored runs, which demonstrates
  the corroboration `pnu_kal.xml` instructs KGCS to use.

  **Bench item, still open after 2026-11-19.** `ENERGYCFG` has now met a real ECU, and
  Tank and Fuel changes were reflected in the reported values, so the normal path works
  on hardware. **The blind spot itself was not provoked:** no `fuel == tank` command was
  reported, no silent-ignore case arose, and `0x20` was not observed setting or clearing.
  Confirm on real hardware that the placeholder behaves as r3 describes, that `0x20`
  clears on an accepted fuel setting, and that a brim-full setting is genuinely
  indistinguishable - the SITL result proves the FC's behaviour, not the device's.

- **The `GAS` fuel readback rule is documented, but the ECU's arithmetic behind it is
  not.** The ICD states the tolerance twice and identically - `floor(100 * fuel / tank)`,
  or one percentage point less "due to floating-point rounding" - and the FC implements
  exactly that, accepting the floor value or one below it and never one above. What is
  not documented is *why* one below can occur, so the real device's rounding must be
  confirmed on the bench before the tolerance is trusted in either direction. **2026-11-19
  does not settle it:** Fuel changes came back in the reported values, which says the
  tolerance held for the values used, not that the rounding was characterised at its edges.
- **`ENGSTS.GAS` is an estimate, not a fuel sensor.** The ICD calls it "a 0-100% estimate
  derived from RPM/load and its configured tank/fuel inventory". It is usable as an
  ENERGYCFG readback only because the ICD's own DO_NOTHING/STANDBY gate means nothing is
  being consumed while the comparison is taken. Confirm on the bench that `GAS` settles to
  the configured inventory, and how quickly, with the engine stopped. **The 2026-11-19 flight
  is not that measurement:** 3 L initial, 15 minutes, 2 L actual and 2 L estimated agreed at
  the reported resolution - one observation at one condition with 1 L of granularity, which
  says nothing about settling time or about the estimator across its range.
- **`ENERGYCFG` HAS been sent to an ECU as of 2026-11-19, in part.** Tank and Fuel
  changes went to a real device and came back in the reported values, so the bounded
  transaction, the mandatory one-second wait and the read-back comparison all work against
  real hardware. **Battery and SOC were deliberately sent as `0xFFFF` (keep) only**, because
  a wrong value there could make the ECU misbehave, so nothing is known about how the device
  accepts those two fields. Still unverified: the real device's `GAS` rounding at the edges,
  its retained fuel quantity across a power cycle, and the `initial_fail` bit
  `0x20 FUEL_LEVEL` clearing on a successful fuel setting - the FC does not read that bit,
  so nothing here depends on it.
- **The CAN bus-load estimate was recalculated and is still not a measurement.** r3's
  VERSTS cadence invalidated the ECU draft's 13.4 kbit/s figure, which a first-principles
  recalculation identifies as having assumed VERSTS once: the earlier table works out at
  **13.2 kbit/s** worst case, within 1.5% of the published number and rounding to the same
  1.3% and 2.7%. The r3 table gives **15.6 kbit/s** worst case - 1.56% of a 1.0 Mbps bus,
  **3.12% at 500 kbps**, which r3 confirms is a selectable rate. Both are estimates from
  the message table with stated assumptions, and both describe the ECU link alone. **Bench
  item:** this aircraft shares one wire with the gimbal and the SAR and that bus has never
  run on real CAN, so the only figure that settles it is an analyser capture - which
  `PMU-004` item 1 already needs for its own reasons. **2026-11-19 does not touch this.**
  That run was `CAN_Dn_PNU_OPTS = 1` at **1 Mbps** - the PMU alone on the wire, no gimbal, no
  SAR - and no analyser was attached, so neither the shared bus nor 500 kbps has any hardware
  evidence and both figures above are still estimates.
- **`TM60`'s CRC_EXTRA is 0.** Legal, and ArduPilot's own parser is unaffected, but KGCS
  must look the message up by id rather than testing `mavlink_get_crc_extra()` against
  zero. Renaming a field to avoid it was rejected: the field names are the approved ICD.

**Not in scope at any stage:** FC-side interlocks built on MODESTS or `initial_fail`, changes
to TM11/TM12/TM13/TM3/TM1/TC1, changes to PMUC's columns or meanings, changes to the health
leaky bucket's input set, and any periodic retransmission of `ENGONOFF`.


## PNUCAN-001 - the gimbal slew limiter divided by a nominal rate

| | |
|---|---|
| **Status** | **IMPLEMENTED IN V5.1.27, SITL-VERIFIED, PENDING CUBEMARS HARDWARE** |
| **Component** | `libraries/AP_PNUGimbal/AP_PNUGimbal_Backend.cpp`, `advance_commanded()` |
| **Related** | `PMU-004`, `GIMBAL-002`, `RISK - no gimbal hardware has ever been connected` |

The slew limiter computed its per-tick step as `_slew_rate_rads / float(AP_PNU_CAN_LOOP_HZ)`
- a constant, not the elapsed interval. It was correct only if the loop actually ran at that
rate. Before V5.1.26 it did not, so the realised limit was 0.70 - 0.72 of
`CAN_Dn_PNU_SLEW` in SITL; `PMU-004` made it accidentally correct, and it did not make it
right.

**V5.1.27 measures the interval between successive calls.** The first call after entering
`RUN` has nothing to measure from and uses the nominal period; a measured interval is
clamped to `AP_PNUGIMBAL_SLEW_DT_MAX_US`, five nominal periods, so a stalled thread cannot
repay its lateness in one command step. Measured per tick in SITL: the realised rate on a
slew-limited tick went from **25.7 - 180.1 deg/s** to **45.00 deg/s** against a 45 deg/s
parameter, with 0 steps over the limit in 3238 ticks, and a synthetic 1.3 s interval
producing one 2.2500 degree step and no catch-up. Nothing else changed - not the parameter,
the mechanical limits, homing, the state machine, the protocols or the driver loop.

**A defect in the first version of the fix was caught by measuring it.** The guard
`if (max_step_rad > 0.0f)` meant "the limit is enabled" while the step was a constant, but
a measured interval of zero reaches the same branch and means the opposite. SITL hands out
the same `micros()` twice when a tick overruns, and that build let up to **1038 deg/s**
onto the bus. The two cases are now separate tests. Anyone restructuring this function must
keep them separate.

**What the bench session must still establish.** No CubeMars motor has ever been connected
to this firmware, so every figure above is SITL against a fake whose joint is massless and
whose feedback trigger is an assumption. The first bench session must:

1. measure the realised slew rate at the motor and confirm it matches `CAN_Dn_PNU_SLEW`;
2. decide whether 45 deg/s is a sane default for this payload - it is still a provisional
   number, chosen with no measurement of the mount;
3. check that a clamped step taken after a stall does not upset the drive;
4. confirm that the loop interval seen on the target hardware keeps the step where SITL
   says it is, which is the same bench dependency `PMU-004` carries.

## PNUSAR-003 - `AP_PNUSAR_SNAPSHOT_MAX_AGE_MS` was widened to work around `PMU-004`

| | |
|---|---|
| **Status** | OPEN. Re-measure now that the loop is fixed; do not simply revert it |
| **Component** | `libraries/AP_PNUSAR/AP_PNUSAR.h`, `AP_PNUSAR_Nav.cpp` `send_bundle()` |
| **Related** | `PMU-004`, `SAR_ICD_PNU.md` 7.2 |

The ICD-aligned value was 50 ms - one bundle interval. It was raised to 100 ms because SITL
dropped 6 % of bundles at 50 ms, and the recorded reason was that "the driver thread's 10 ms
loop is not that regular". That was `PMU-004`.

The fix removes the **mean** component of the irregularity but not the **tail**: ticks over
50 ms fell from 15 - 19 per 45 s run to 7 - 13, and the worst single tick is still over
100 ms in SITL. Since that tail is SITL thread scheduling rather than the algorithm, the
question cannot be settled here either - it needs the same bench session as `PMU-004`
item 1. Measured at 100 ms after the fix: **100 bundles, 0 drops** over a 10 s observation,
against 99 bundles and 0 drops on V5.1.25.

## SAR-003 - the navigation bundle is longer than the hardware TX queue

| | |
|---|---|
| **Status** | Cause found and corrected in source. **The missing `0x406` is NOT explained** |
| **Found** | 2026-12-09, first CubeOrangePlus to real SAR bench test |
| **Evidence** | 402 bundles dropped out of 402 attempted, every one at `0x407` |

### What the bench saw

```text
11:28:28 SAR: bundle TX, 402 of 402
11:28:28 PNU_CAN: send 0x407 failed 0 (402 dropped)
```

`SAR: bundle %s, %lu of %lu` prints `_bundle_drop_cnt` of `(_bundle_tx_cnt +
_bundle_drop_cnt)`, so "402 of 402" means `_bundle_tx_cnt` was **zero**: not one
complete bundle had ever been transmitted. The 10 s spacing is the rate limiter
(`AP_PNU_CAN_TX_ERR_WARN_MS`), not the failure rate - the counter rose by exactly 100
per 10 s, which is one failed frame per bundle at 10 Hz.

### Cause, which is arithmetic

`AP_HAL_ChibiOS/CANFDIface.cpp` sizes the STM32H7 FDCAN Tx FIFO at
`FDCAN_TX_FIFO_BUFFER_SIZE` 126 words divided by `FDCAN_FRAME_BUFFER_SIZE` 18 = **seven
elements**, written to `TXBC` in `setupMessageRam()`. ICD 7.3's bundle is **nine**
frames and `send_bundle()` submitted them back to back. Submission costs a few
microseconds per frame; a standard 8-byte frame occupies a 1 Mbit/s bus for about 111 us,
up to 138 with stuffing. The eighth submission is refused before any slot can free -
deterministically, on a perfectly healthy bus, forever. `0x400 + 7` is `0x407`.

`send()` returning 0 is the `TXFQS_TFQF` branch: Tx FIFO full, nothing queued.

Registration order is PMU, gimbal, then SAR (`AP_PNU_CAN.cpp`), all in one `tx_spin()`.
With `CAN_D1_PNU_OPTS = 7` the PMU's RTR poll and the gimbal's three axis frames take
slots first, so the same defect would have failed at **`0x403`** in production. The
bench saw `0x407` because `OPTS = 4` left the queue empty - which is also independent
confirmation that the parameter was set correctly.

### Why no test caught it

Neither available test layer can model a seven-element hardware FIFO:

- **SITL** - `AP_HAL_SITL/CANSocketIface.h` has `ObjectArray<CanTxItem> _tx_queue{100}`,
  and its `select()` sets `write_select = true` unconditionally, commented "Write queue
  is infinite". Nine frames fit trivially; a SITL run passes either way.
- **gtest** - the existing SAR tests never construct a `CANIface`, and `_can_iface` is
  nullptr in a test binary, so the transmit path was not exercised at all.

`libraries/AP_PNUSAR/tests/test_pnusar_tx.cpp` now supplies a fake interface with a
settable capacity. This is the gap the fix had to close before the fix itself mattered.

### The correction

`AP_PNU_CAN::send_frame_wait()` waits for TX space through `CANIface::select()` and
retries the same frame, under **one budget for the whole bundle**
(`AP_PNUSAR_TX_WAIT_BUDGET_US`, 1500 us). The budget is deliberately below
`AP_PNU_CAN_SEND_TIMEOUT_US` (2000 us): `select()` discards expired TX mailboxes when it
is entered, so a longer budget would let the wait cancel frames the same bundle had
already queued. `send_frame()` is now `send_frame_wait()` with a zero budget, so PMU and
PNUGimbal are unchanged by construction.

A refused frame is never queued - `CANFDIface::send()` returns at its `TFQF` test before
writing message RAM - so a retry cannot duplicate it on the bus.

### STILL OPEN: the receiver saw only `0x400` through `0x405`

The SAR reports receiving `0x400`-`0x405`, `0x501` and `0x502`, and **not** `0x406`.
The analysis above says seven frames reached the FIFO, which includes `0x406`.
Acceptance into the FIFO is not transmission, and these four events are distinct:

1. accepted into the hardware TX FIFO (`send()` returned 1),
2. physically transmitted and acknowledged (`TXBTO` set, `tx_success` incremented),
3. observed by the SAR's CAN controller,
4. delivered through the SAR's filtering and application layers.

The FC log proves only (1). Candidate causes, with what each would look like:

| Candidate | Source | Signature |
|---|---|---|
| Abort-on-error cancelled it | `pollErrorFlagsFromISR()` runs at the end of **every** FDCAN interrupt and cancels **all** pending `abort_on_error` frames when `ECR.CEL` is non-zero. `AP_PNU_CAN::send_frame()` passes `AbortOnError` on every frame | `tx_abort` climbing, `tx_success` about 6x bundles rather than 7x |
| Deadline expiry | **RULED OUT.** `discardTimedOutTxMailboxes()` is called only from `select()`, which nothing called before this change, so `tx_timedout` was structurally unreachable. The 2000 us deadline was inert | `tx_timedout` was necessarily 0 |
| Receiver RX overflow | Seven frames arrive back to back in about 0.8 ms. A shallow RX FIFO or slow service at the far end would lose the tail of the burst first | Lumir-side counters; nothing visible on the FC |
| Receiver acceptance filter | A filter configured for `0x400`-`0x405` | Lumir-side configuration |
| Bus error or missing ACK | **RULED OUT for the bus as a whole.** `0x501` was transmitted and answered with `0x521` | `num_busoff_err` and `ECR` would be non-zero |

`tx_success` is incremented from `TXBTO` in `handleTxCompleteInterrupt()`, and automatic
retransmission is left enabled (`CCCR.DAR` is never set), so `tx_success` counts frames
that were transmitted **and acknowledged**. `tx_requests` against `tx_success` therefore
does separate (1) from (2) - but only in aggregate, never per id. **Proving `0x406`
specifically requires a CAN analyser on the bus.**

This item stays open until all nine ids are observed on the wire.

## GCS-002 - KGCS must send TC50 from a permitted system id

| | |
|---|---|
| **Status** | OPEN - operational, needs PNU-GCS/KGCS work |
| **Component** | `GCS_PNU.cpp`, TC 50050 |
| **Versions** | since 5.1.20 |

TC50 has no `target_system` field, so ICD 3.1 asks the FC to check the sender, and
`sysid_is_gcs()` is that gate - `MAV_GCS_SYSID`, default 255. A refusal says
`SAR: TC50 sysid N not MAV_GCS_SYSID`, which names the parameter to fix.

**TC1 never checked its sender** - an accepted residual of D7 - so nothing before TC50 depended
on that parameter being right. Both endpoints must also agree on **CRC_EXTRA 231 (TC50) and
7 (TM50)**.

The component id is deliberately **not** filtered - the ICD names no permitted value - and is
logged instead.

## GCS-004 - the ECU interface is validated against a development GCS, not the production KGCS

| | |
|---|---|
| **Status** | OPEN - needs PNU-GCS/KGCS work. The FC side has nothing outstanding |
| **Component** | `Forced Submodule File/pnu_kal.xml`; `TM1`, `TM3`, `TM60`, `TM61`, `TC1`, `TC60` |
| **Versions** | since 5.1.29 |
| **Related** | `PMU-005`, `PMU-005a`, `GCS-002` |

The 2026-11-19 ground and flight tests put every ECU message on a real link and a ground
station displayed them correctly. **That ground station was a development build, V1.0.0-rc**,
written specifically to exercise `pnu_kal.xml`. It is not the production KGCS.

**What it does prove, and it is not nothing.** An implementation written from `pnu_kal.xml`
alone, without the CAN ICD, parsed and displayed `TM1`, `TM3`, `TM60` and `TM61` and sent the
engine commands and `TC60`. That is the dialect file doing the job it was written for, and it
is the first evidence that `TM60`'s **CRC_EXTRA of 0** is navigable by a receiver that looks
the message up by id rather than testing `mavlink_get_crc_extra()` against zero.

**What it does not prove.** Nothing about KGCS. Two implementations written from the same XML
can still differ on the parts the XML describes in prose rather than in structure - the
`Start_Gate` 19 display rule, the `Initial_Fail` corroboration rule, `endurance` `0xFFFF`
shown as Unknown, the `0xFFFF`-means-keep convention on `TC60`, and the Apply gate that
requires a fresh `MODESTS`. None of those are enforced by the wire format.

**`GCS-002` still applies and was not exercised.** `TC50` must come from a sysid that
`MAV_GCS_SYSID` covers, and both endpoints must agree on CRC_EXTRA 231 and 7. The 2026-11-19
run was PMU and ECU only; no `TC50` was sent, by either ground station.

**To close this**, integrate the production KGCS against the same firmware and repeat the
message set, or record in writing that KGCS is built from `pnu_kal.xml` and which of the prose
rules above it implements.

**2026-11-20 added a second implementation, not the production one.** PNU-GCS `V1.0.0-rc`
entered an ECU fuel quantity through `TC60` and read the result back, on the **bench and then
in flight**, so two independently written ground stations now parse this dialect and the ECU
telemetry path has been flown with one of them displaying it. It is a release candidate, not
the production KGCS, and this issue stays open.

## GCS-005 - a V5.1.0-era KGCS rejects unknown MAVLink message ids

| | |
|---|---|
| **Status** | **MITIGATED in V5.1.31** by `PNU_GCS_COMPAT`. The limitation is in the ground station and is not fixable from the FC |
| **Component** | `PNU_GCS_COMPAT` (`libraries/AP_PNU_GCS/`); the three senders in `GCS_PNU.cpp` |
| **Versions** | limitation since 5.1.20 (`TM50`); parameter since 5.1.31 |
| **Related** | `GCS-004`, `PMU-005a`, README "Dual-GCS design rules" rule 5 |

**What it is.** Three FC-to-GCS messages have been added since FC V5.1.0 - `TM50 51050`
(SAR status), `TM60 51060` and `TM61 51061` (ECU). The design rule was that anything new on
the wire is additive and ignorable. **A V5.1.0-era KGCS does not ignore them**, and that was
measured on the aircraft on **2026-11-20**, not inferred: a flight with the old KGCS succeeded
only with the three suppressed.

**Why the FC cannot fix it properly.** MAVLink2 already makes the messages skippable - correct
length, correct CRC - so a receiver that cannot handle them is not following the protocol.
Nothing the FC sends can make an unknown id parseable by a parser that refuses unknown ids.
The only lever on this side is not to send them.

**The mitigation.** `PNU_GCS_COMPAT`, an enum and deliberately not a bitmask: the two values
are the two ground stations this aircraft is flown from.

| Value | Effect |
|---|---|
| **0** (default) | Every message this firmware defines is transmitted. Byte-identical to V5.1.30 |
| **1** | `TM50`, `TM60` and `TM61` are not transmitted |
| 2+ | Undefined, and behaves as 0 - an undefined setting must not silently drop telemetry |

**It gates transmission only.** The gate is three early returns in the senders, after the
producers have run - all three are `const` and contain no assignment and no logging, so there
is no state update for it to pre-empt. CAN polling, ECU decoding, the `ECU_*_Status` structs,
engine commands, the step 2c interlock, the `ENERGYCFG` transaction and every dataflash record
are identical at either setting. **Measured, not assumed:** with `PNU_GCS_COMPAT = 1` a `TC60`
Tank=900 produced `ECUT`, then `ECUX` `Res=1` and `Res=2 OK` with `Att=1`, and the latched
`Cfg_Result` was on the wire as soon as the parameter went back to 0.

**The dataflash is NOT a substitute for the suppressed messages.** `ECUM` and `ECUE` carry the
*decoded ECU fields*, not the `TM60`/`TM61` payloads, and nothing records those payloads
serialized. Four values exist only in the messages: `TM60.Mode_Age`, `TM61.Energy_Age`, both
`Data_Valid` bytes - the SEEN/FRESH/SOC bits are at best inferable from record cadence - and
**`TM61.Battery_SOC`**, which is `BATSTS.GAGE` and appears in no periodic record at all
(`TM11.BSTS` is a different field and is permanently zero; `ECUX.rSOC` exists only at a
transaction). Flying with `1` therefore loses those from the flight record as well as from the
link. README section 9.3 has the field-by-field mapping. `TM1`, `TM2`, `TM3` and `TM5` are never affected - their field sets are
unchanged since V5.1.0, which was checked field by field against `ccf1f0f60a`.

**Why the parameter is in a new `PNU_` group** rather than `CAN_Dn_PNU_` or `MAV_`:
`AP_PNU_GCS.h` records the reasons. In short, `TM50` is transmitted by an unconditional
scheduler task whose sender sits outside every `AP_PNU_CAN_ENABLED` guard, so a parameter
inside the CAN driver could not reach it in a build with the driver compiled out; and the
`GCS` group's `MAV` prefix would have produced an 18-character name.

**What is NOT verified.** The 2026-11-20 field tests used a **temporary compile-time macro**,
not this parameter. The parameter reproduces that behaviour at the same three call sites and
SITL confirms the equivalence, but **the V5.1.31 build has not flown**. Repeat one ground run
with `PNU_GCS_COMPAT = 1` against the old KGCS before trusting it in the air.

**Global, not per-channel.** One setting covers every MAVLink channel. If KGCS and PNU-GCS are
ever attached at the same time - a telemetry radio and an LTE link together - this is the wrong
shape and the per-channel form belongs in `GCS_MAVLink_Parameters.cpp` beside `SRx_*`. That
configuration has never been flown and the parameter was not built for it.

## CAM-001 - the Viewpro tracking freeze can strand the operator

| | |
|---|---|
| **Status** | OPEN, untested. From the Viewpro bench notes, 2026-09-29 |
| **Component** | `AP_Mount_Viewpro.cpp:290`, `update()` |

`AP_Mount_Viewpro::update()` returns early while the tracking status is `SEARCHING` **or**
`TRACKING`, sending the gimbal no angle, rate or hold target at all. **Tracking status comes from
the camera, not from KGCS** - `_last_tracking_status` is written in exactly one place, parsing
bits 3-4 of the gimbal's `T1_F1_B1_D1` telemetry frame. So that freeze can begin **with no KGCS
action** - the camera re-acquiring after losing a target, for example - and the operator loses
gimbal control with only a statustext to explain it. `LOST` is *not* in the freeze condition, so
control returns on a lost target.

**Required verification.** Test a target-lost / re-acquire cycle and confirm the operator is
never stranded without gimbal control.

## CAM-002 - the Viewpro zoom maxima are hard-coded and unverified

| | |
|---|---|
| **Status** | OPEN |
| **Component** | `AP_Q30.h:89-90` |

`_Max_zoom_EO = 30` and `_Max_zoom_IR = 4` clamp the absolute-zoom command and have never been
checked against the new camera's real maxima. Note that `_Max_zoom_EO = 30` matches the Gremsy
VIO's super-resolution maximum exactly, **which suggests that constant never described the
Viewpro at all**.

---

# 2. Pending Engineering Decisions

## PMU-001 - two step 2c decisions awaiting PNU's sign-off

Both are deliberate deviations recorded at the time, not oversights. See `CHANGELOG.md` V5.1.18.

1. **The Stop window is measured from the START PRESS**, not from the moment permission is
   checked. The guard asks "did a Stop precede this Start by less than 10 s". The counter
   threshold of 10 is a tick timer at 10 Hz, so it consumes about 1.0 s of the window on its own,
   and testing at the completion instant charges the operator for the FC's own interlock delay on
   top of KGCS's ~5 s button lockout. `_start_pair_first_ms` records when this attempt's first
   valid alternation arrived, and the staleness guard bounds how stale that can be. **It does not
   weaken the guard**: a Start queued during an outage arrives late, so its first alternation is
   late too. The design note fixed the other end of the window - "measure from the LAST Stop
   message seen" - and said nothing about this end.
2. **The staleness guard is symmetric, so a STOP burst cut off mid-way no longer completes
   either.** `engineonoffstate()` returns early while TC1 is stale, which zeroes both counters.
   An operator whose link dies during a Stop press must press Stop again. On the ground that is
   an annoyance; **in the air an engine that declines to stop on a comms glitch is the safer of
   the two failures**, which is why this is recorded rather than special-cased. **If PNU wants
   Stop exempted, say so** - it is one condition, but it reopens exactly the mechanism step 2c
   exists to close.

## PMU-003 - five write-only counters: surface or delete

| | |
|---|---|
| **Status** | **CLOSED IN V5.1.28.** Surfaced as `PMUC`, not deleted |

D6 residual. `_handleFrame_cnt`, `_rtr_tx_cnt`, `_cmd_tx_cnt`, `_rtr_tx_err` and `_cmd_tx_err`
were incremented but **never read anywhere in the tree** - they cost RAM and told nobody
anything. The choice was to surface them or delete them, and they are surfaced: `_rtr_tx_err`
and `_cmd_tx_err` are what you want when chasing an intermittent PMU link, and the D7
send-result fix already depends on `_cmd_tx_err` for diagnosis.

V5.1.28 writes all five, plus `_short_frame_cnt`, as a cumulative `PMUC` record at 1 Hz from
`AP_PMUCAN::log_counters()`, beside the `log_status()` that V5.1.25 created.
`_short_frame_cnt` had been left out of this issue because it already had a reader - a
rate-limited statustext - but a statustext nobody is attached to receive is not a record.

**Two of the six columns have never been seen move.** `RtrErr` and `CmdErr` count CAN send
failures, and `AP_HAL_SITL`'s `CANIface::send()` returns the base class's unconditional `1`
(`AP_HAL/CANIface.cpp:103`), so **no send can fail in SITL**. They were exercised by forcing
`ENGONOFF` to fail in a temporary build. On ChibiOS `send()` returns 0 for a full queue and
negative for an interface error, so both are reachable on the target; the bench session is
the first chance to see either one non-zero, and a non-zero `RtrErr` there would be the
first real evidence of a bus problem rather than a PMU problem.

The same keep-or-delete question still applies to `_current_zoom_EO` / `_current_zoom_IR` in
`AP_Q30`, added by D10 Stage 1. If they are ever read, note they are `uint8_t` holding a
`float` zoom.

## PNU-ISSUE D1 residual - is the IR prelude needed at all?

The deferral mechanism was hardware-verified and the three races it had were fixed. What was
never tested is whether the prelude is needed at all: that requires **removing it and retesting
on hardware**.

## PNU-ISSUE D12 residual - confirm the two operator thresholds

Confirm that 10 m / 15 m are the intended operator thresholds
(`PNU_OA_ALERT_DISTANCE_CM` / `PNU_OA_WARN_DISTANCE_CM`). They are hard-coded and unrelated to
`AVOID_MARGIN`. The ICD decision that accompanies them - no `Object_Avoidance_Status = 3` for
"sensor unhealthy" - is **provisional and PNU will revisit it**.

## Should KGCS time out TM2?

**TM2 reports a dead gimbal as perfectly level.** If `get_attitude_euler()` fails,
`send_message_gcs_flcc_cam_status()` zeroes all angles, so a gimbal that has stopped reporting is
indistinguishable from one pointing straight ahead - the same pattern as D12. Decide whether KGCS
should time out TM2.

## The NMEA output rewrite

Is any serial port on the aircraft set to `SERIALn_PROTOCOL = 20` (NMEAOutput)? If not, the
V5.0.8 NMEA rewrite is dead code and the question closes. If it is, the rewrite must be
re-specified as separate PNU work - see `CHANGELOG.md` Appendix A for why it was not applied.

## `0x503` and `0x523` stay reserved

Lumir expects to define them soon, which is why they are named rather than left as holes.
**Interfaces and names only; no transmission, no invented payload, no parsing** - ICD sections 5
and 13 both say so explicitly. The eight bytes stay opaque. `Observation_Mode` is retained whole
and never interpreted for the same reason: its CAN encoding depends on `0x503`.

## Whether to suppress MAVLink msg 285

**Recommendation on record: do not suppress it.** PNU-GCS handles it, the payload's copies arrive
regardless, and the only real decision is which source of gimbal attitude PNU-GCS reads - msg 285
(standard, and arriving anyway) or TM2 (the KGCS convention). The per-backend suppression stays
as it is for Viewpro/KGCS, which cannot send the suppression command at all. The mechanics are in
`README.md`.

---

# 3. Known Risks and Unverified Assumptions

## RISK - no gimbal hardware has ever been connected

**No CubeMars motor has ever turned.** The protocol backend, the `AP_Mount` backend, the
lifecycle state machine and the Appendix 1 homing sequence are all written, and every one of
them has only ever run against the fake gimbal in SITL. The fake found a blocking firmware
defect on its first run (`CHANGELOG.md` V5.1.23), which is evidence that SITL is useful and
**not** evidence that the driver works.

## RISK - a PMAX mismatch does not fail, it silently rescales everything

The five encoding limits (`PNU_PMAX`/`VMAX`/`KPMAX`/`KDMAX`/`TMAX`) **must** match what the
vendor PC utility wrote to the motors. A host/device mismatch produces no error - it rescales
every command and every reading. This is the worst failure mode the CubeMars protocol has.

**Travel validation during homing is the only runtime check in the whole design that can detect
it**, because it is the only place an encoder-derived number is compared against a known physical
quantity:

| Measured travel | What it means |
|---|---|
| about 60 deg | normal |
| **much less**, e.g. 45 deg | **something is obstructing** - the SAR fouling a skid strut, a snagged cable, a bolt, ice. The case the limits exist for, caught on the ground |
| **much more**, e.g. 90 deg | the endpoint was not an endpoint - stall detection fired early on friction or a cable drag point |
| **about 2x or 0.5x**, e.g. 120 or 30 deg | **`PNU_PMAX` does not match the range configured in the motor** |
| 58 or 62 deg | normal variation - stop compliance under a heavy payload, stall detection firing just before true contact, encoder quantisation |

Set the range tolerance too tight and every boot aborts; too loose and a partially obstructed
axis passes, and the aircraft flies with a reduced range the mechanical clamp does not know about.

**In Pos-Vel mode the failure becomes asymmetric and harder to see** - `GIMBAL-005`. The position
and speed-limit fields are raw float32, so a mismatch no longer touches the command: the mount goes
exactly where it was told **while reporting the wrong angle**. Feedback is still packed and still
scaled by `PMAX`, so the clamp and step 3f's `0x404` are fed a lie that nothing contradicts. The
travel check below remains the only runtime detector, and it does not run while `PNU_HOME` is 0.

## CONFIRMED - the gimbal zero does not persist across a power cycle

**Confirmed by PNU 2026-11-24 as a hardware operating characteristic.** It was recorded here as a
pessimistic assumption until then; it is now a fact, and the one-hour bench test it used to call
for is no longer needed. The motor's zero reference must be established again after startup, and a
zero established during a previous boot must never be treated as valid. Consequences:

- **HOMING runs on every boot**, so it is on the critical path to being flight-ready and arming
  must be blocked until it completes - `healthy()` returns false in every state but RUN.
- **At power-up the encoder reads 0 wherever the mount happens to be sitting**, so the boot
  feedback angle is meaningless as an absolute angle.
- Therefore **the mechanical-limit clamp protects nothing until homing completes**.
- **A motor reboot during an FC session invalidates the origin exactly as a power cycle does**, and
  so does an FC reboot, which loses the host-side offset with RAM. Whether the FC can *detect*
  either is a separate and much weaker question - `GIMBAL-007`.

## EXPECTED BEHAVIOUR, not a defect - stabilisation will saturate in normal flight

With roll and pitch operating at +/-25 degrees, a vehicle leaning 25 degrees consumes the entire
range, and a multicopter in forward flight leans 15-25 degrees routinely. Yaw is tighter still:
an earth-frame yaw lock breaks as soon as the vehicle heading moves more than 15 degrees from
where the lock was set. **Clipping at the limit is correct behaviour.** Recorded here so nobody
reports it as a bug. The mount should be able to say that it is on a limit rather than silently
appearing to stop tracking.

## RISK - the shared bus has never been exercised on hardware

Every PMU bench run had `CAN_Dn_PNU_OPTS = 1`, the ECU ground and flight tests of 2026-11-19
included. The id-based health rewrite of 5.1.15 - the thing step 2 exists for - has only ever
run in SITL. The 2026-10-30 and 2026-11-03 SITL runs with
`OPTS = 5` and `OPTS = 7` are real executions of the demultiplexing logic and are **not**
hardware.

**`vcan` performs no arbitration.** None of the SITL shared-bus evidence says anything about
contention on a real 1 Mbit/s wire. The calculated load is about 11%:

| Source | Frames/s | Share of 1 Mbit/s |
|---|---:|---:|
| SAR navigation, 9 frames at 10 Hz | 90 | ~1.2% |
| PMU, 5 RTR + 5 responses + 5 commands at 10 Hz | ~150 | ~2.2% |
| Gimbal, 3 axes command and feedback at 100 Hz | ~600 | ~7.8% |

The nine-frame bundle takes roughly 1.2 ms of a 100 ms period, so the ICD's "do not overlap or
interleave navigation bundles" is comfortable. **What does need care is that all nine frames are
enqueued in one driver tick**: a full TX queue would publish a partial bundle, which the receiver
must discard. That is counted, never papered over.

## PMU-002 - LTE message bunching, which no window size fixes

The FC samples TC1 at 50 Hz in `transmit_slot()` - one `prv = cmd; cmd = latest` per sample,
however many messages arrived. D7 records the assumption behind that: *"TC1 at <=11 Hz against
TXspin's 50 Hz sampling means no alternation is missed at the sequence check."* **That holds for
a clean link and breaks under bunching.** If a cellular stall delivers four messages inside one
20 ms sample, the FC sees only the last, so `2,3,2,3` can read as `3` then `3` - not an
alternation - and the counter **resets to zero**.

Symptom: Start occasionally doing nothing on a poor link and needing a second press. It fails
safe, so this is a usability sensitivity rather than a hazard. **Measured 2026-10-19 at ~1 to
1.5 s, consistent with the expected ~1.2 s, so bunching is not severe today.** If Start ever
becomes flaky over LTE, look here first - and the fix is on the **ingest** side, by latching
alternations as they arrive in `handle_gcs_flcc_pmu_ctrl()` rather than sampling at 50 Hz.
Neither of the step 2c windows helps.

## ASSUMPTION - the step 2c numbers behave as designed, not that they are right

500 ms and 10 s are PNU's numbers, derived from the KGCS operating procedure. Both are bounded
from opposite directions and neither has much room to move:

| threshold | counter reaches before the reset | protects? |
|---|---|---|
| 300 ms | 3 of 10 | yes, large margin |
| **500 ms** | **5 of 10** | **yes - chosen** |
| 800 ms | 8 of 10 | marginal |
| >=1000 ms | 10, so the start fires first | **no, useless** |

500 ms must exceed the genuine inter-message gap and land before the counter reaches 10; it was
raised from 300 ms by PNU 2026-10-19 to absorb LTE server and network delay. **Do not go past
~700 ms.** 10 s must exceed KGCS's ~5 s button lockout (it disables **both** Start and Stop for
about 5 s after either is pressed, so a 5 s FC window would have expired before the button became
available again) and stay short enough that a comms outage spanning more than one button cycle
invalidates the sequence.

**A real KGCS and the LTE link are still unsimulated.** The injector sends what the KGCS
protocol specifies, not what KGCS actually emits. A real engine and a real ECU are no longer on
that list: on **2026-11-19** a Start about 5 s after a Stop was accepted on hardware, which is
the case the 10 s window exists to allow, so the window does accommodate the ~5 s button lockout
from the permitting side. **The refusing side was not retested**, and the ground station was a
development build, not KGCS, so what KGCS actually emits remains open.

## ASSUMPTION - `CAMERA_SETTINGS.zoomLevel` means zoom times

Accepted risk, recorded at the code site. A spec-compliant camera reporting a true percentage
would be misreported as times. TM2 is a PNU message on PNU aircraft with known payloads. Revisit
if a third camera type is ever fitted. The reference also leaves it **unknown** whether the field
holds a percentage per the MAVLink spec or times as a vendor deviation; moot if KGCS reads the
`EO_ZOOM` telemetry index instead.

## UNVERIFIED - the Gremsy `CAMERA_CAP_FLAGS` value

The PayloadSDK reference gives the expected value as `0x1C7` = 455 and **says explicitly that it
is unverified**. It should be read off the device - one line in Mission Planner's MAVLink
Inspector, the `flags` field of `CAMERA_INFORMATION` from the camera component.

| Bit | Flag | Gates, in `AP_Camera_MAVLinkCamV2` |
|:--:|---|---|
| 1 | `CAPTURE_VIDEO` | `record_video()` - passes |
| 2 | `CAPTURE_IMAGE` | `trigger_pic()` - passes |
| 4 | `HAS_MODES` | `MAV_CMD_SET_CAMERA_MODE`, which ArduPilot never sends - unreachable from the FC either way |
| 64 | `HAS_BASIC_ZOOM` | `set_zoom()` - passes, and independently proven on the bench |
| 128 | `HAS_BASIC_FOCUS` | `set_focus()` - passes |
| 256 | `HAS_VIDEO_STREAM` | not used by ArduPilot |

The tracking bits (512 / 1024) are expected to be clear, consistent with VIO tracking living on
`USER_4` to the payload app - and moot regardless, since `AP_Camera_MAVLinkCamV2` implements no
`set_tracking()`.

**With Viewpro the cap flags are pure advertising** - `AP_Mount_Viewpro::set_zoom()` checks only
`_initialised` and never reads the flags it advertises. **With Gremsy they are a hard gate**:
`set_zoom`/`set_focus`/`trigger_pic`/`record_video` each return false **before transmitting** if
their flag is clear.

## RISK - the Gremsy camera component ID trap

`AP_Camera_MAVLinkCamV2::find_camera()` uses
`compid = MIN(MAV_COMP_ID_CAMERA + _instance, MAV_COMP_ID_CAMERA6)`:

| `AP_Camera` instance | Parameter | compid it looks for |
|:--:|:--:|:--:|
| 0 | `CAM1_TYPE=6` | **100** |
| 1 | `CAM2_TYPE=6` | **101** |

**The VIO ships on 101.** Resolved by setting the VIO's camera component to 100, which its
configuration allows and which needs no firmware change. The alternative - driving it as
`CAM2_TYPE=6` - **would not work without code changes**, because all 17 of `AP_Q30`'s camera
calls hardcode instance 0. If a future payload has a fixed component ID, that is the change
required: an instance selector in `AP_Q30`.

Two further conditions, both easy to miss: the camera must emit a **HEARTBEAT with
`MAV_TYPE_CAMERA`** (the only thing that populates `mavtype` in the routing table), and the
search **starts 10 s after boot, runs for 60 s, and stops once armed** - so it has to work on the
bench, disarmed.

A malformed `model_name` is harmless - it is used only in a statustext and in
`AP_Mount_MAVLink::natively_supported_mount_target_types()` for the AVTA/CM41 special case, and a
failed `strncmp` just takes the normal conversion path. **A missing `CAMERA_INFORMATION` is not
harmless**, because then `_cam_info.flags` stays 0 and every camera call fails. The two failure
modes look similar at the GCS and must not be confused.

## GCS-003 - the Gremsy firmware sends yaw limits in degrees, not radians

`MNT1_YAW_MAX` took a default of **18334**, which is `degrees(320)`. Msg 283 specifies
`yaw_min`/`yaw_max` as `units="rad"`, so ArduPilot's conversion is correct and **the VIO is
sending 320 - a sensible degrees yaw range - in a radians field.** The bug is confined to the yaw
fields; roll and pitch arrive correctly. Worth reporting to Gremsy against gimbal firmware
7.8.7.0.

| Use of `yaw_angle_max` | Effect at 18334 |
|---|---|
| RC targeting (`AP_Mount_Backend.cpp:138`) | **broken** - a *centred* stick commands `0.5 x (18334 + 180) - 180 = 9077 deg`. PNU does not use RC gimbal control |
| `GIMBAL_MANAGER_INFORMATION` | **wrong data to a standard GCS** - advertises `radians(18334)` = 320 rad as the yaw limit |
| `set_angle_target()` | harmless - yaw is wrapped to <= 180 *before* the constraint |

**Workaround: set the parameters explicitly.** `set_default()` only applies `if (!configured())`,
so any saved value is permanent. Verified on the bench - `MNT1_YAW_MIN/MAX` = -180/180 works, as
do `MNT1_ROLL_MIN/MAX` = -15/15 and `MNT1_PITCH_MIN/MAX` = -90/15 for this gimbal.

**Residual trap.** `set_default()` calls `add_default()` **before** the `configured()` check, and
`AP_PARAM_DEFAULTS_ENABLED` is on for this build. So 18334 remains registered as the parameter's
*default* even while the live value is 180. Mission Planner will show `MNT1_YAW_MAX` as
modified-from-default, parameter diff tooling will flag the correct value as the anomaly, and
**a "reset to defaults" would restore 18334.**

## ACCEPTED - this branch builds ArduCopter only

ArduPlane, Rover and Sub have been unbuildable since `ed055d2f24` (5.0.10) because two shared
libraries reference PNU-only code that only `ArduCopter/wscript` lists:

| Library | Undefined symbols |
|---|---|
| `AP_CANManager.cpp` | `AP_PMUCAN::AP_PMUCAN()` - the PMUCAN case in the driver factory |
| `GCS_MAVLink/GCS_PNU.cpp` | `AP::Q30()`, `AP_Q30::*`, `CAM_ATTITUDE_STATUS`, `debug_cam_*` |

5.1.11 added `AP_PNU_CAN::var_info` to the same list. This is **by construction, not an
accident** - but it means **a vehicle gate on PNU code in a shared library protects nothing, so
do not add one.** Fixing it would mean an `AP_PMUCAN_ENABLED`-style flag on both libraries, the
same shape as D13's `AP_Q30_ENABLED` - worth doing only if a non-Copter vehicle is ever needed
from this branch. Deliberately **not** raised as a PNU-ISSUE.

## ACCEPTED - gimbal commands are last-writer-wins with two GCSs connected

Inherent to MAVLink, not a defect. MAVLink's own arbitration is
`MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE` (primary/secondary control); adopt it only if simultaneous
connection is a real operating case rather than a bench convenience.

## ACCEPTED - with `PNU_OPTS` bit 0 clear, KGCS is told the PMU is healthy

With no PMU backend, nothing ever writes `PMU_Ctrl_Echo.PMUCAN_Fail`, so it stays at its
static-init value of **0**, `failsafe_pmucan_check()` takes the `== 0` branch and returns, and
`pmucan_checks()` likewise returns true. So **no failsafe and no prearm warning**, which is
correct for an aircraft deliberately flown without a PMU - but KGCS is told
`PMUCAN_Fail = 0`, i.e. a healthy PMU that is not fitted.

That is exactly today's behaviour when `CAN_Dn_PROTOCOL` is not 15, so it is not a regression -
but **one forgotten bit now produces it where a whole wrong protocol number used to be needed.**
The mitigation is the startup report naming the enabled backends once per boot.

That safety rests on `PMUCAN_Fail` only ever becoming 1 from inside the PMU backend's own code.
True by construction, and commented at the site: **raising the global's static initialiser to 2
"for honesty" would fire `"PMU not healthy (state 2)"` on every prearm of a PMU-less aircraft** -
the permanent-warning-crowds-out-real-faults problem 5.1.8 removed.

## UNVERIFIED - calling `AP::ahrs()` from the CAN thread

A split-rate option was considered for gimbal stabilisation: `AP_Mount` hands over an
*earth-frame* target at 50 Hz and the `AP_PNU_CAN` thread subtracts AHRS at 100 Hz just before
transmitting, giving fresh compensation without raising the mount task rate. **Nothing has
checked that calling `AP::ahrs()` from the CAN thread is safe.** Verify before relying on it. The
fallback costs nothing and is what the code does today: do the subtraction in the mount task and
let the CAN thread transmit the latched body-frame value.

## UNVERIFIED - protocol enum values may collide with upstream

`PMUCAN/PNU_CAN = 15`, the deprecated `PNU_CAN_LEGACY = 16` and the retired 17 could collide with
future upstream `AP_CAN::Protocol` numbers. **Watch this on the next ArduPilot bump.** Adding
enum values also breaks exhaustive switches under `-Werror=switch`, which is how `AP_Arming.cpp`
came to list them.

## The CubeMars manual's own errors, pinned deliberately

Five protocol facts worth not rediscovering, all from
`PNUGimbal_CAN_Protocol_Type_CubeMars.md`:

1. **The encoding limits are device configuration, not constants.** See the PMAX risk above.
2. **MIT fields are unsigned offset integers**, not two's complement and not float32. Packed zero
   sits near the middle of the range, so an all-zero MIT payload is *not* a zero command.
3. **The manual's transmit function uses `1 << bits` and its receive function
   `(1 << bits) - 1`.** This driver uses the receive form in both directions, so encode and
   decode are inverses and the maximum saturates instead of overflowing into the next field.
   **One fake-gimbal test deliberately asserts the manual's wrong values** (4.74 and -4.84 where
   it claims +/-6), so that a future session cannot "fix" the codec until those rows pass and
   thereby break agreement with everything else in the document.
4. **Feedback carries only four bits of motor identity** - D0's upper nibble is the status code.
   Motor IDs are restricted to 1..15 and required distinct, which makes that nibble a complete
   demultiplexer. The prose claims eight bits; its own table does not.
5. **Position feedback must be read through an unsigned intermediate.** The manual's `int16_t`
   example misrepresents every value at or above 0x8000, which is half the travel.
6. **The status field is an encoded value, not independent bits.** `D0`'s upper nibble carries one
   of nine defined codes, so **a drive that is both overloaded and overcurrent can report only one
   of them**, and `enabled` cannot co-occur with a fault in the same frame. That makes fault
   precedence structural rather than a matter of check ordering - but it also means the FC can
   never see two conditions at once. Codes the table does not list are reported by their raw value
   rather than guessed at.

## SITL facts that are not aircraft facts

- **SITL's simulated u-blox reports `GPS.Status = 6` (RTK Fixed).** That is what made the
  *permitted* Start path testable rather than only the refusals - and it is also why the first
  attempt at that measurement looked like a bug.
- **Copter's default stream rates are all zero.** A passive MAVLink listener receives HEARTBEAT
  and nothing else.
- **SERIAL1 and SERIAL2 (TCP 5762, 5763) do not exist until something connects to SERIAL0**,
  because SERIAL0 is `tcp:0:wait`. `--serial0 tcp:0` removes the dependency.
- **The dataflash logger opens about six seconds after boot**, so earlier statustexts appear in
  neither the log nor a late-connecting GCS.
- `SIM_CAN_TYPE1 = 2` selects SocketCAN and the interface name is hard-coded as `vcan<instance>`
  (`CAN_SocketCAN.cpp:32`); the default 1 is multicast UDP. SITL is configured here with
  `HAL_NUM_CAN_IFACES 2`, so the CAN driver really does run in simulation.

---

# 4. Resolved Issues

Resolved issues keep their engineering history: the original defect, the root cause, the solution,
the verification evidence and any accepted residual. **A resolved issue with a residual is listed
in section 2 as well.**

## PNU-ISSUE D1 - IR palette deferral races

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30. **Residual open** - see section 2 |
| **Component** | `AP_Mount_Viewpro.{h,cpp}` |

**Original.** For colour codes >= `IR_COLOR_1` the driver sends an `IR_RAINBOW` prelude and defers
the colour itself to a later `update()` tick, because the gimbal MCU services at most one C1
command per its own scheduler cycle. The mechanism was hardware-verified; three races remained.

**Why it mattered.** A bench test confirmed **KGCS streams TC2**, so the races were reachable.

**Applied.** (a) the display is **captured at defer time** into `_palette_pending_sensor`, so the
colour reaches the sensor it was meant for even if gimbal telemetry changes `_image_sensor`
inside the window; (b) the pending colour is **cleared only on a successful send**, so a
momentarily full UART retries next tick instead of dropping the command; (c) a **400 ms
deadline** bounds those retries so a stale colour is never sent late; (d) a duplicate request for
the palette already in flight no longer restarts the sequence - relevant precisely because KGCS
streams.

**Also fixed while here.** `_palette_pending_color` had **no initialiser** in a heap-allocated
class with an inherited constructor. All three members now carry initialisers, with a comment
saying they must keep them.

**Correction, 2026-10-13.** This note, and the matching one beside `AP_Mount_Viewpro::_zoom_times`
in D10 Stage 1, both said such a member is *indeterminate* at boot. **That is wrong in this
codebase**: mount and camera backends are allocated with `NEW_NOTHROW`, and
`AP_Common/c++.cpp:45` implements `operator new(nothrow)` as **`calloc`**, so the whole object
arrives zeroed. The initialisers are therefore **defensive hygiene, not bug fixes** - they remove
a dependency on allocator behaviour that nothing states as a contract, and they keep working if
an object is ever placed on the stack or allocated another way. Keep them; just do not go hunting
for the boot-time garbage the earlier wording implied.

**Follow-up, decided and deliberately NOT done.** `AP_Q30::IR_operation()` fires
`IR_Color_Change()` on every TC2 whose `Tracking_CMD` names a palette, unlike zoom which guards
on `prev_EO_zoom_cmd` / `prev_IR_zoom_cmd`. With KGCS streaming, a **held** palette value
re-requests it ~10x a second. The D1 fix absorbs the harm, so this is traffic, not a defect.
**Adding change detection was considered and rejected**: if KGCS *holds* the value, change
detection would suppress a re-press of the **same** palette, which is exactly the recovery action
D1's original note assumed the operator would take. Before revisiting, settle the fact: **does
KGCS hold `Tracking_CMD` at the palette value, or return it to 0 after the button press?**
`TC_C.TRAK` shows it directly - a held value is a constant run, a momentary one a single sample.
Palette changes work today, which suggests momentary.

## PNU-ISSUE D2 - PNU-KAL messages need MAVLink2

| | |
|---|---|
| **Status** | RESOLVED 2026-09-29 - documented as a setup constraint, no code change |
| **Component** | `Forced Submodule File/common.xml` |

All 7 PNU-KAL ICD messages are id >= 50001, so a link set to `SERIALn_PROTOCOL=1` silently
carries no PNU-KAL telemetry or commands.

**A runtime warning was designed and rejected as unnecessary**: a MAVLink1 link means *no* PMU
messages at all, which is self-evident at the GCS; the port parameter is checked regardless; and
PNU's offline preflight procedure already fixes the protocol.

**Verified mechanism, so nobody need re-investigate:** the failure is a clean drop, not
corruption - `mavlink_helpers.h:339` refuses msgid > 255 and counts a parse error, so a
misconfigured link also shows a rising parse-error count. Such a channel never self-upgrades
either, since the auto-upgrade in `packetReceived()` (`GCS_Common.cpp:1904`) requires the
configured protocol to already be MAVLink2.

## PNU-ISSUE D3 - the mavlink submodule must stay pristine

| | |
|---|---|
| **Status** | RESOLVED 2026-09-29 |
| **Component** | `Forced Submodule File/`, `Tools/pnu/stage_mavlink_defs.sh`, `wscript` |

**The problem.** The parent repo cannot track submodule file contents, so any edit inside
`modules/mavlink` is invisible to git and is silently reverted by `git submodule update`, a fresh
clone or a submodule bump - and the build then fails with ~21 unknown-type errors.

**How it used to be.** The 7 PNU messages were appended to the submodule's `common.xml`, which
meant keeping a full **7579-line copy** of `common.xml` in `Forced Submodule File/` and
overwriting the upstream file with it - so every ArduPilot bump would have **silently reverted
upstream's `common.xml` changes**. `cubepilot.xml` also had 5 ids renumbered 50001-50005 ->
70001-70005 to dodge an id collision.

**How it works now.** Nothing inside the submodule is touched. The definitions are staged beside
it and the build reads the staged copy.

| Piece | Tracked? | Role |
|---|:--:|---|
| `Forced Submodule File/pnu_kal.xml` | yes | the 12 message definitions (7 PNU-KAL, the SAR's TC50/TM50 from 5.1.20, and the ECU's TC60/TM60/TM61 from 5.1.29) |
| `Tools/pnu/stage_mavlink_defs.sh` | yes | copies the 19 upstream XMLs + `pnu_kal.xml` into the staging dir, drops `cubepilot.xml`, stamps the source commit |
| `Tools/pnu/mavlink_defs/` | **no - gitignored** | the staged copy (~944 KB), regenerated, never committed |
| `wscript` (1 line) | yes | builds from `Tools/pnu/mavlink_defs/all.xml` |
| `modules/mavlink` | - | **pristine** |

`cubepilot.xml` is simply not staged rather than renumbered: its ids collide with the PNU-KAL
ICD, nothing in ArduPilot references `CUBEPILOT_*` or `HERELINK_*`, and PNU uses no Herelink or
CubePilot raw RC. It must be dropped from **both** `all.xml` and `ardupilotmega.xml`, which
includes it directly as well.

**Three failure paths, each verified by reproducing it:**

| Failure | What you get |
|---|---|
| nothing staged (fresh clone) | waf stops: `Tools/pnu/mavlink_defs/all.xml is missing - run Tools/pnu/stage_mavlink_defs.sh` |
| stale stage | `--check` exits 1, printing both commits |
| staged but PNU messages absent | compile stops at `GCS.h`: `PNU-KAL MAVLink dialect missing` |

That last guard has to live in `GCS.h`, not `AP_Q30.h` - `GCS.h` declares the PNU message types
itself and is compiled first, so a guard placed later never fires. The waf-level check is not
optional either: without it, a missing staging dir fails with
`TypeError: 'NoneType' object is not iterable` out of waf's node resolution, which says nothing
about the cause.

**Alternatives tested and rejected.** Keeping the definitions in the submodule and scripting the
re-apply worked but still needed 3 lines inside the submodule. Pointing `wscript` at the
submodule's `all.xml` plus a PNU root file also worked for mavgen, but `ardupilotmega.xml`
includes `cubepilot.xml` itself, so the id collision returns and cannot be avoided without either
editing the submodule or renumbering the three colliding PNU ids (50001, 50002, 50004), which is
an ICD change requiring KGCS work.

**Residual risk, accepted and mitigated.** A stale stage still contains the PNU messages, so it
builds happily against *last month's* upstream definitions with nothing to show for it. The stage
records the submodule commit in `.source-commit` and `--check` compares it against HEAD. **Worth
wiring into CI.**

## PNU-ISSUE D4 - two hand-maintained copies of the version

| | |
|---|---|
| **Status** | RESOLVED (step 4). **A third copy was found open in 2026-11-03 - see `GCS-001`** |
| **Component** | `GCS.h`, `version.h`, `Copter.cpp` |

`OFP_VER_MAIN/SUB/REV` in `GCS.h` and `FW_MAJOR/MINOR/PATCH` in `version.h` had nothing enforcing
agreement. Resolved with `static_assert`s in `Copter.cpp` - the only translation unit that sees
both, since `AP_PMUCAN.cpp` cannot include the vehicle `version.h`.

## PNU-ISSUE D5 - the GCS_Common.cpp merge cost

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30 |
| **Component** | `GCS_Common.cpp` -> `libraries/GCS_MAVLink/GCS_PNU.cpp` |

The 356-line block appended at `GCS_Common.cpp`'s EOF was the main recurring merge cost on every
ArduPilot bump, and **the only issue here whose cost grew with time**.

**Result.** `GCS_Common.cpp` vs pristine 4.7.1 went from **429 added lines in 7 hunks to 45 in
3** - better than the 72 estimated, because the two includes and the extern/macro block moved out
too. The three survivors are unavoidable: they insert into upstream's
`mavlink_id_to_ap_message_id()` map, `handle_message()` and `try_send_message()` switches. Moved
code is **byte-identical**. Costs **+136 bytes** of flash, since the handlers are no longer in the
same translation unit as their callers.

## PNU-ISSUE D6 - no DLC validation in the PMU decoder

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30. **Residual open** - the write-only counters, see `PMU-003` |
| **Component** | `AP_PMUCAN.cpp` |

**Original.** `handleFrame()` performed no DLC validation - every case `memcpy`d from fixed
offsets up to `data[7]` whatever `can_rxframe.dlc` said. No out-of-bounds read (`data[]` is a
fixed 8 bytes), but a short or malformed PMU frame was parsed silently and yielded stale values
for battery current, RPM, fuel quantity and so on.

**Resolution.** The ICD confirms **DLC 8 for all five status messages** (BATSTS, ENGSTS, AUX1STS,
AUX2STS, VERSTS), which also confirms every field the code reads is present. **TX confirmed too**:
4 for all five commands, matching `PMUCAN_CMD_DLC`; all five route through the single
`pmucan_cmd()` path. RTR is N/A in the ICD, so `pmucan_rtr()`'s 8 is unconstrained. No TX change
needed. Frames shorter than `PMUCAN_STS_DLC` are now rejected before parsing, counted in
`_short_frame_cnt`, and reported as `PMUCAN: short frame 0x<id> dlc <n> (<count> dropped)`, rate
limited to one message per 10 s with the first always reported. Unknown ids now return early
rather than falling through the switch.

**D6 is the project's standing rule**, and the later work keeps citing it: no write-only
counters, no silent failures, no rejection the operator cannot see.

## PNU-ISSUE D7 - the engine ON/OFF interlock counters

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30 - one defect fixed, the rest analysed and accepted. **Tightened by step 2c in 5.1.18**; residuals in section 2 |
| **Component** | `AP_PMUCAN.cpp` |

**Original.** The interlock's counters are not a count of operator alternations: the pair they
inspect only changes when a new TC1 arrives, but `engineonoffstate()` runs at ~10 Hz regardless,
so a frozen valid pair keeps incrementing. **They are a ~100 ms tick timer** - threshold 10 means
*~1.0 s after the first valid alternating pair*.

**Fixed.** The state no longer advances on a failed CAN send. It previously set
`_engineonoffmode` unconditionally, so a send failure left the FC believing the engine was running
while the PMU had never been told - and KGCS blocks Start from that point, leaving the operator
only Stop to resolve a divergence they could not see. On failure the state now holds and the
still-valid pair retries on the next tick.

**KGCS behaviour, supplied by PNU 2026-09-30.** KGCS is a closed project, so this is its
*specified* behaviour, not a bench measurement. A bench matrix is impractical for the same reason.

| | |
|---|---|
| When TC1 is sent | **only while a button is pressed** - never unsolicited |
| Start gesture | `Engine_OnOff` alternating **2/3 for 14 messages**, then stops |
| Stop gesture | `Engine_OnOff` alternating **4/5 for 14 messages**, then stops |
| Burst rate | constant, **~10 Hz, never above 11 Hz** |
| After a start | KGCS **blocks its Start button**; only Stop remains available |

*Why the timing works out.* The burst lasts ~1.4 s; the threshold of 10 fires at ~1.0 s, around
message 10 of 14. At the original threshold of 14 it landed at ~1.4 s - exactly where the burst
ends - which raced the FC's ~10 Hz sample clock against KGCS's ~10 Hz send clock and left the
outcome to drift. **Do not raise the threshold back to 14.**

*Why message loss does not matter.* A frozen pair keeps counting through a dropout, so a lost TC1
neither aborts nor delays the gesture. This is the same mechanism as the timer behaviour - it is
not independent robustness.

**Residuals, accepted rather than fixed** (deliberately not raised as separate PNU-ISSUEs):

- **The interlock is satisfied by two messages plus ~1 s of silence**, not by ten alternations.
  Sound only because KGCS never sends TC1 unsolicited - a contract that lives in a closed project
  and is not enforced anywhere in the firmware. **Step 2c addresses this**: the 500 ms staleness
  reset deliberately **tightens D7's unlimited loss tolerance**, recorded here rather than left as
  a silent change.
- **`handle_gcs_flcc_pmu_ctrl()` does not check the sender.** Any MAVLink source on any channel -
  a second GCS, a test tool, a log replay - can supply engine-start authority, against an
  effective bar of two messages and a second. (TC50 does check, from 5.1.20 - see `GCS-002`.)
- **`_cmd_tx_err` is write-only** - the strongest candidate in `PMU-003`.

*If this is ever revisited*, the sound form is to count alternations on arrival, treat a repeated
value as **hold** rather than reset (so a dropped TC1 neither advances nor aborts), and reset on
staleness. 14 messages give 13 alternations against a threshold of 10, so up to 3 may be lost. It
needs no KGCS change and is testable without KGCS or the engine: pymavlink with `pnu_kal.xml` can
emit TC1 bursts at any rate while you watch `Engine_OnOff_Echo` in TM3.

## PNU-ISSUE D8 - mount scheduler rate and msg 285 suppression

| | |
|---|---|
| **Status** | RESOLVED (step 5), both parts |
| **Component** | `Copter.cpp`, `AP_Mount_Backend`, `AP_Mount_Viewpro` |

**(a)** msg 285 suppression is now an **opt-in backend capability**
(`suppress_gimbal_device_attitude_status()`), so only Viewpro suppresses it; every other gimbal
keeps standard MAVLink behaviour. **Confirmed correctly keyed 2026-10-14** - KGCS only ever flies
a Viewpro, so it never sees 285.

**(b)** V5.0.8 lowered the `AP_Mount` task 50 -> 10 Hz; **deliberately reverted to 50 Hz**.
`AP_Mount_Viewpro::update()` self-throttles to 100 ms (upstream), so gimbal traffic is 10 Hz at
*either* scheduler rate - the scheduler does not control it. At 10 Hz the scheduler period
**equals** that throttle interval, so any late tick defers the update a full period (200 ms ->
5 Hz bursts); 50 Hz oversamples it 5x (worst case 120 ms). 50 Hz also keeps
`AP_Mount_Backend::update()` - servo retract and `update_poi_lock_target()`, which run *before*
the throttle - at full rate.

**To reduce gimbal traffic, raise `AP_MOUNT_VIEWPRO_UPDATE_INTERVAL_MS`, not the scheduler rate.**

## PNU-ISSUE D9 - the PMU failsafe

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30, both parts. **(b) CORRECTED 2026-10-19** - the `ARMING_SKIPCHK` bypass it relied on never worked; fixed in 5.1.16 |
| **Component** | `events.cpp`, `AP_Arming_Copter.{h,cpp}`, `Copter.h` |

Both "no PMU" paths correctly avoid a false trigger: `PMUCAN_Fail` stays 2 when the driver runs
with no PMU, and stays 0 from static init when `CAN_Dn_PROTOCOL` is not 15.

**(a)** `failsafe.pmucan` was set but never cleared, so the failsafe could fire at most once per
power cycle. It now clears on recovery with `ERROR_RESOLVED`, matching `failsafe.terrain` /
`.deadreckon` / `.ekf`. The mode change is deliberately **not** undone, matching upstream
precedent.

**(b)** The failsafe could not tell "PMU lost in flight" from "armed without one", so an
emergency launch after a PMU dropout was disarmed ~100 ms after arming, with no prearm warning.
Implemented as designed, **with no new parameter** - `FS_PMU_ENABLE` was considered and rejected:

| Scenario | Prearm | In flight |
|---|---|---|
| PMU healthy, arm, PMU dies | passes | latch set -> failsafe fires as before |
| PMU dead, emergency launch | fails `"PMU not healthy (state n)"`; operator sets `ARMING_SKIPCHK` = 8192 or force-arms | latch clear -> no failsafe, flight proceeds |
| No PMU configured at all | `PMUCAN_Fail == 0` from static init -> passes | `== 0` early return, unchanged |

`AP_Arming_Copter::arm()` latches `failsafe.pmucan_armed_healthy = (PMUCAN_Fail == 0)`, and
`failsafe_pmucan_check()` returns early unless it is set. `failsafe.pmucan_armed_healthy` is one
bit in the existing `failsafe` struct; `Copter` is a global, so the bit is zero-initialised and
the failsafe is inert until something arms.

**`ARMING_CHECK` no longer exists in 4.7:** it was replaced by `ARMING_SKIPCHK` with the
*inverted* sense - you SET a bit to skip a check, where the old parameter had you clear one. A
migration at `AP_Arming.cpp:230` converts existing values on first boot, so only hand-entered
parameters are affected. **Bit 13 skips all System checks, not just this one** - inherent to
`Check::SYSTEM`, and the trade D9(b) accepted when it rejected a dedicated parameter.

**One deviation from the written design:** it lives in `AP_Arming_Copter`, not
`AP_Arming::can_checks()` - `AP_PMUCAN` is listed only in `ArduCopter/wscript`, so referencing
`PMU_Ctrl_Echo` from the shared library would fail to link for Plane, Rover and Sub.

**Verification.** Bench 2026-10-19: pulling the CAN connector while armed took the
`set_mode_RTL_or_land_with_pause()` branch immediately and recovered cleanly on reconnect. SITL
2026-10-29: the fake PMU's `silent` console command trips the failsafe to RTL and `resume` clears
it, with no connector pulled.

## PNU-ISSUE D12 - TM5 could not distinguish "nothing nearby" from "sensor dead"

| | |
|---|---|
| **Status** | RESOLVED (step 7). **The ICD decision is provisional and PNU will revisit** - see section 2 |
| **Component** | `GCS_Common.cpp` |

**Original.** The V5.0.8 code ignored the return of `get_horizontal_distances()`, which fills
every sector with `dist_max` on failure (`AP_Proximity_Boundary_3D.cpp:434`) and reads back as "no
object" - **so a dead sensor was byte-identical to open sky.**

**Fixed.** Sector scanning is gated on `sensor_failed()`, the return value is checked, and
`dist_array.valid(i)` excludes sectors that never reported.

**Decided for now: no ICD change.** `Object_Avoidance_Status = 3` ("sensor unhealthy") was
considered and **rejected** - it would need a KGCS update, and the failure already reaches KGCS
two other ways. TM5 stays all-zero when the sensor is dead; the health signal is the
`MAV_SEVERITY_CRITICAL` statustext on the healthy->failed edge (plus one if avoidance is switched
on while already failed) and the `MAV_SYS_STATUS_SENSOR_PROXIMITY` bit, which `GCS_Copter.cpp:67`
drives from the *same* `sensor_failed()` predicate - **so TM5 and `SYS_STATUS` cannot contradict
each other.**

## PNU-ISSUE D13 - the KGCS camera path hard-depended on `HAL_MOUNT_ENABLED`

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30 |
| **Component** | `AP_Q30_config.h`, `AP_Q30.{h,cpp}`, `GCS_PNU.cpp`, `GCS_Common.cpp`, `Copter.h`, `UserCode.cpp`, `build_options.py` |

`AP::mount()` is declared only inside `#if HAL_MOUNT_ENABLED`, but `AP_Q30` called it unguarded
and `AP_Q30.h` had no `#if` at all, **so a MOUNT-disabled build failed to compile rather than
degrading.**

New `AP_Q30_ENABLED` flag in `AP_Q30/AP_Q30_config.h`, defaulting to `HAL_MOUNT_ENABLED`, guards
the library and all six call sites, and is registered in `build_options.py` (`Camera / Q30`,
depends on `MOUNT`) so the custom build server can drop it. **Verified by building with
`--define HAL_MOUNT_ENABLED=0`**: previously a compile failure, now succeeds at 1,653,036 B
(67 KB smaller). The normal build is byte-identical at 1,720,608 B, so the guards cost nothing
when enabled.

**This invariant is checked on every subsequent build** and is one of the five optional-feature
guards the CAN work also maintains.

## PNU-ISSUE D14 - globals shared by hand-written `extern`s

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30 |
| **Component** | `AP_Q30.h`, `AP_PMUCAN.h`, `GCS_PNU.cpp`, `events.cpp` |

11 declarations across `GCS_PNU.cpp` and `ArduCopter/events.cpp`, with `PMU_Ctrl_Echo` declared
independently in both and nothing checking them against their definitions. **A type change at a
definition would have compiled silently in every translation unit and become memory
misinterpretation at link time.**

Each library now declares its own globals in its header, beside the definition: `AP_Q30.h` for
`tracking_counter`, the six `debug_cam_*`, `PREV_CAM_CMD` and `CAM_ATTITUDE_STATUS`;
`AP_PMUCAN.h` for `PMU_Status` and `PMU_Ctrl_Echo`. Both defining `.cpp` files include their own
header, so the compiler now checks declaration against definition and a mismatch is a build error.
All hand-written `extern`s removed.

**This rule is load-bearing for the later CAN work.** Keeping the globals' names and keeping them
declared in `AP_PMUCAN/AP_PMUCAN.h` is what let step 2 convert the PMU to a backend with **no
change at all** to `events.cpp`, `AP_Arming_Copter.cpp` or `GCS_PNU.cpp` - verified by diff. Both
globals and their definitions sit *outside* the `AP_PNU_CAN_ENABLED` guard, because those files
reference them unconditionally; that is also why TM50 still compiles and reports Disconnected with
`AP_PNU_CAN_ENABLED=0`. **Do not "tidy" the layout.**

## PNU-ISSUE D15 - PMU byte order

| | |
|---|---|
| **Status** | RESOLVED 2026-09-30 - no code change; the implementation was already correct |
| **Component** | `AP_PMUCAN.cpp` |

Every field in `handleFrame()` is read by `memcpy` straight into a native integer, which assumes
the PMU transmits little-endian. **The ICD confirms the PMU is little-endian (LSB first)**, which
matches the STM32, so no byte swap is needed on read or write.

Verified end to end: RX `memcpy` into native ints; the 24-bit `Engine_Hour_Count`, where LSB-first
puts the three bytes in the uint32's low three and the explicit `uint32_temp = 0U` supplies the
top byte; and TX `pmucan_cmd()`, which packs a `uint32` straight into the frame. ArduPilot has no
big-endian targets. **Commented at all three sites so nobody "fixes" it with `be16toh`/`be32toh` -
the pre-zero in particular looks removable and is not.**

## GCS-001 - the firmware version had not been bumped since 5.1.16

| | |
|---|---|
| **Status** | RESOLVED 2026-11-03 |
| **Component** | `ArduCopter/version.h`, `libraries/GCS_MAVLink/GCS.h` |
| **Related** | `D4`, which this was a residual of |

**Original.** `THISFIRMWARE` read `"PNU_OFP V5.1.23"`, but `FIRMWARE_VERSION`, `FW_PATCH` and
`OFP_VER_REV` all still read **16**.

**Impact.** `OFP_VER_MAIN/SUB/REV` are what `AP_PMUCAN.cpp:94-96` put into
`PMU_Status.Version_FLCC_*`, which TM13 reports to KGCS, and `FW_*` is what MAVLink
`AUTOPILOT_VERSION` reports. **Both told the ground station the aircraft was running 5.1.16 while
the firmware string said 5.1.23** - seven development versions of drift.

**Root cause.** D4 added `static_assert`s tying `OFP_VER_*` to `FW_*`, and those two always
agreed. **Nothing checked either of them against `THISFIRMWARE`**, which is the string every
version entry in `CHANGELOG.md` is named after, so the drift was invisible to the build.

**Fixed.** `FIRMWARE_VERSION`, `FW_PATCH` and `OFP_VER_REV` set to 23. Verified at runtime
against a live SITL: `AUTOPILOT_VERSION.flight_sw_version` now reads **5.1.23, type DEV**.

**Remaining limitation - the drift can recur.** A `static_assert` cannot parse `THISFIRMWARE`, so
there is still no build-time check that the three numeric defines agree with the version string.
**Bumping `THISFIRMWARE` must now be accompanied by `FIRMWARE_VERSION`, `FW_PATCH` and
`OFP_VER_REV`**, and that is a procedural rule, not an enforced one. Making it enforced would
need a build-time check or a release-procedure step. **TM13's FLMJ/FLMN/FLREV now report 5/1/23
to KGCS**, where they previously reported 5/1/16.

## SAR-002 - the navigation bundle was not observable from the FC

| | |
|---|---|
| **Status** | RESOLVED in 5.1.24. **Residual: the drop paths are unexercised** |
| **Component** | `libraries/AP_PNUSAR/AP_PNUSAR_Nav.cpp`, `libraries/AP_PNU_CAN/AP_PNU_CAN.{h,cpp}` |
| **Related** | `SAR-001`; found while planning the Lumir connection test, 2026-11-03 |

**Original.** `AP_PNUSAR` wrote nothing to the dataflash - `SARS` and `SARC` are both written
from `GCS_PNU.cpp` and cover the MAVLink side only. `_bundle_tx_cnt` and `_bundle_drop_cnt`
were read in exactly one place, inside `report_bundle_drop()`, which speaks only when
something is wrong.

**Impact.** A session in which every bundle flowed produced **no FC-side evidence at all**.
Silence meant either "all of them went out" or "it never started", and the only way to tell
them apart was `TM50` reaching state 3 - which says the observation was *started*, not that
nine frames left the bus ten times a second. For a first integration with Lumir that failed
twice over: nothing to answer "we are not receiving" with, and nothing to compare against
their log afterwards. **This is PNU-ISSUE(D6)'s silence pointing the other way** - not a
failure nobody sees, but a success nobody can prove.

**Fixed** by the `SARN` record, the per-cause drop counters, `get_last_tx_error()` and the
session summary statustext. See `CHANGELOG.md` V5.1.24.

**Remaining limitation - and SITL cannot close it.** The run that verified the record dropped
nothing, 0 of 200. Two deliberate attempts were then made to force a TX failure during an
active observation, inside the `--no-root` namespace where the bus can be manipulated:
`ip link set vcan0 down`, and then `ip link del vcan0`. **Neither produced a single send
failure** - SocketCAN accepted the writes in both cases, so `CANIface::send()` never returned
anything but success and `TxF` stayed 0. So `Ovr`, `Stale`, `TxF` and `TxErr` have never been
observed carrying a non-zero value.

The drop *detection* was measured in 5.1.22, when a 50 ms staleness window was losing 6% of
bundles; what has not been exercised is the per-cause accounting built on top of it. **Confirm
it on the bench**, where a disconnected transceiver, a bus-off condition or a congested
1 Mbit/s wire produces `TxF` and a negative `TxErr` naturally. Both attempts did confirm one
thing: `TxErr` held its sentinel of 1 throughout, which is what distinguishes "no SAR frame has
ever been refused" from the legitimate `0` meaning "TX queue full".

## GIMBAL-010 - there is no operator-accessible normal shutdown from a healthy RUN

| | |
|---|---|
| **Status** | OPEN, **found by source review 2026-12-15**, GIMBAL-001 P4. **No firmware change is proposed here.** Registered because a C2-A bench session currently ends by cutting power, and because the DISABLE evidence collected so far all comes from the fault path |
| **Component** | `AP_PNUGimbal_Backend::set_state()` FAULT/MAINTENANCE branch - the only place in the driver that disables; `request_clear_errors()`; `CAN_Dn_PNU_MAINT` |
| **Versions** | present for the whole life of the driver. Not a regression |
| **Related** | `GIMBAL-007` (the origin is lost on any disable), `GIMBAL-008` (FAULT cannot be cleared), `GIMBAL-001` (C2-A, where it was noticed) |

### What the source actually offers

`set_state(FAULT)` and `set_state(MAINTENANCE)` are the **only** paths that disable the motors; the
comment at that branch says so explicitly. Of the two:

- **FAULT** is reached by a failure - a lost axis, a bad status, an arming, a movement abort. It is
  not something an operator asks for, and `request_clear_errors()` goes the other way, back towards
  INIT.
- **MAINTENANCE** is reached only by setting `CAN_Dn_PNU_MAINT` **and rebooting**, and exists so a PC
  can have the UART. It is not a way to stop a running mount.

**So there is no command, parameter or MAVLink action that takes a healthy RUN to a clean stop.** In
practice a session ends by removing motor power.

### Three things that must not be conflated

| | What it is | What it would have to guarantee |
|---|---|---|
| **Normal operational shutdown** | an intentional, operator-initiated end to a session from a healthy RUN | the payload is brought somewhere safe, or known to be supported, **before** torque is removed. Nothing like this exists today |
| **FAULT-triggered emergency disable** | the existing path. Something has already gone wrong | stop driving immediately. It is correct for its purpose and **must not be softened** to serve as a shutdown |
| **Torque removal and gravity** | what physically happens at the instant of either | **nothing.** `AP_PNUGimbal_Backend.cpp:1282` already records it: *"THE DISABLE REMOVES HOLDING TORQUE... an axis carrying a payload will move under gravity"* |

> **The third is why the first is not simply the second with a nicer name.** An emergency disable
> accepts gravity-driven movement because the alternative is worse. A normal shutdown has no such
> excuse: it happens when nothing is wrong, at a moment the operator chose, and dropping a payload
> then would be a defect rather than a trade-off. **A shutdown that is just "call the fault path on
> purpose" would therefore be a regression disguised as a feature.**

### What this costs today

**The all-axis DISABLE has only ever been verified through the fault path** - on hardware in the
aborted 2026-12-15 13:33 run, and in SITL in the GIMBAL-001 A19 cases that end in FAULT. The
successful 2026-12-15 16:59 run **ends while still in RUN**, so nothing in the record shows this
firmware stopping cleanly on request. That gap is noted in A18.5 and is not closed by anything here.

### Not proposed, and deliberately

No mechanism is designed in this entry. Doing it properly needs decisions that are not the driver's
to make: whether a shutdown must first move the payload (which is C2-B work and therefore gated on
`GIMBAL-007`), whether it must refuse while a payload is unsupported, and what it does about the
origin, which `GIMBAL-007` says is lost at every disable regardless. **Those decisions come first.**

## GIMBAL-001a - the ALIGN stale-seed deadline hides the zero-confirmation diagnostic

| | |
|---|---|
| **Status** | OPEN, **pre-existing**. A clearly identified sub-issue of `GIMBAL-001`, because it is a property of the C2-A initialisation this project added, not of C2-B |
| **Found** | 2026-12-16, while reproducing A19 case S8 for the C2-B stage 2 work |
| **Component** | `AP_PNUGimbal_Backend::run_state_machine()` ALIGN branch, `.cpp:590-597`; `zero_diag_run()` `.cpp:1512` |
| **Not caused by** | stage 1 or stage 2. **All four constants are untouched by both** - `git diff` confirms |

### The interaction

| Constant | Value | Measured from |
|---|---|---|
| `AP_PNUGIMBAL_ALIGN_FRESH_MS` | 1000 ms | **ALIGN entry** |
| `AP_PNUGIMBAL_ZERODIAG_WAIT_MS` | 1000 ms | **zero start**, which is the first ALIGN tick with a fresh sample |
| `AP_PNUGIMBAL_PROBE_PERIOD_MS` | 100 ms | - |
| `AP_PNUGIMBAL_SEED_MAX_AGE_MS` | 20 ms | - |

The stale-seed check runs on ticks where `align_fresh()` is **false**. The zero timeout is inside
the block that only runs when it is **true**. With **per-command feedback** - what the installed
drives have demonstrated - a probe goes out every 100 ms and its answer is fresh for 20 ms, so
`align_fresh()` is false on roughly **80 % of ticks**. The stale deadline also expires first,
because zero start is later than ALIGN entry by the time it took to get the first fresh sample.

**So when a zero never confirms, the stale-seed fault wins almost every time.**

### Measured, both conditions, 2026-12-16

**These are different test conditions and the results are not interchangeable.**

| Condition | ALIGN | zero req | Fault | Reason reported |
|---|---|---|---|---|
| **Per-command** (what the hardware does) | 3.562 | 3.582 | 4.585 = **ALIGN + 1023 ms** | `no fresh measurement to seed - measurement stale` |
| **Periodic 100 Hz** | 3.598 | 3.604 | 4.606 = **zero start + 1002 ms** | `C2 zero roll FAILED at 0.994 deg` + `zero confirmation timeout` |

> **A19.5's S8 PASS was obtained under periodic feedback and is NOT evidence about per-command
> behaviour.** The installed motors answer commands; they do not stream. A19.5 is annotated
> accordingly.

### Consequence, against the four possibilities

| | Verdict |
|---|---|
| **A. Ambiguity in the reported fault reason** | **YES - and this is the real harm.** Under per-command feedback the operator is told the measurement is stale. **The per-axis diagnostic never prints**: not which axis failed, not at what angle, and not whether any post-zero data arrived at all. That message is the one piece of evidence a zero failure produces, and it is lost in exactly the configuration the hardware runs |
| **B. Reduction of the zero-confirmation window** | **YES, and measured rather than bounded.** The effective budget is `1000 - delta`, where delta is ALIGN entry to zero start: **20 ms measured per-command, 6 ms periodic, in these two runs.** Delta is however long the first fresh sample takes to arrive, so **these are measurements under the tested conditions and NOT a proven universal upper bound** - a slower or busier bus would make it larger |
| **C. Rejection of otherwise valid initialisation** | **NOT OBSERVED. Not shown to be impossible, and not claimed to be.** P4 confirmed in about 118 ms against a budget of roughly 980 ms. Rejection needs confirmation to take longer than that budget, which nothing recorded has come close to - but the margin is an observation from the runs performed, not a guarantee |
| **D. Other state-machine consequence** | **NONE.** Both routes call `set_state(FAULT)`, which disables all three axes and invalidates the origin. **The safety outcome is identical** - only the message differs |

### Not fixed here, deliberately

This is C2-A initialisation timing, and it is **hardware-verified code**. No correction is made as
part of stage 2.

**If a correction is wanted**, the smallest one is to suspend the stale-seed deadline while the zero
sequence is in progress, so the zero timeout owns that window and reports its own diagnostic. That
is a change to the path P4 exercised, so it would need: the A19 matrix rerun, a fresh look at what
happens when feedback genuinely dies *during* zeroing - the case the stale deadline exists for - and
**a hardware repeat before it could be trusted**, because no SITL result substitutes for the timing
of real drives. **Proposed as a separate reviewable change, not taken.**

## GIMBAL-011 - nothing checks whether the reference currently in use is still valid

| | |
|---|---|
| **Status** | OPEN, **found by source review 2026-12-15** during the C2-B design work. **No firmware change is proposed here.** Registered separately from `GIMBAL-007` because it survives that issue's resolution |
| **Component** | `AP_PNUGimbal_Backend::hold_seed_targets()` `.cpp:1584`; `enter_hold()`; `init_advance()` `.cpp:645`; `invalidate_origin()` `.cpp:2296`; `_homed_this_boot`, `_zero_diag_done` |
| **Versions** | present for the whole life of the driver. Not a regression |
| **Related** | `GIMBAL-007` (**having** a reference), `GIMBAL-002` (homing), `GIMBAL-001` (C2-A), A20, A21, `P5_temporary_mechanical_center.md` section 6 |

### The distinction from GIMBAL-007, which is the reason this exists

| | `GIMBAL-007` | **`GIMBAL-011`** |
|---|---|---|
| Question | **How do we establish a calibrated mechanical reference?** | **Is the reference we are using right now still the one we think it is?** |
| Answered by | homing, commissioning, or another validated calibration | a validity state and the checks that maintain it |
| After homing exists | **closed** | **still open** - homing produces a better origin; it adds no check that the origin is still valid at the next boot |

> **A good reference and a trusted reference are different problems.** `GIMBAL-007` is about quality.
> **This one is about whether anything notices when the answer goes stale** - and today nothing does.

### What the source actually does

**With `GZRO = 0`, the firmware seeds the hold target from the measured position** -
`.cpp:1584`, `measured_rad = _zero_diag_done ? 0.0f : state.feedback.position_rad` - and
**`allow_motion()` is true in HOLD** (`.h:541`), so the first positive `PVEL` leaves on the next
transmit tick. **That is the path that preceded the 2026-12-14 unintended movement.**

Nothing persists across an FC boot. `_zero_diag_done` is `= false` at `.h:889` and written `true` at
exactly one place, `.cpp:1531`. `_homed_this_boot` and `_mid_offset_valid[]` are volatile and cleared
by `clear_origin_state()`. **No `AP_Param` stores an origin** - `AP_PNU_CAN.cpp` has `HOME` (18) and
`GZRO` (36) and nothing else.

**What is checked before positive `PVEL`:**

| Check | Exists? |
|---|---|
| Feedback is fresh | **yes** - FAULT `"stale seed"`, `.cpp:557-563` |
| All axes enabled and verified | **yes** |
| Angle inside the configured mechanical bound | **WARNING ONLY** - `enter_hold()`'s own comment: *"it changes nothing here"* |
| Position is calibrated | **ANNOUNCED, NOT ENFORCED** - `"position UNCALIBRATED, stops not protected"`, `.cpp:662-675` |
| **The reference in use is still valid** | **NO** |

### The scenarios this has to cover

| Scenario | Today |
|---|---|
| **FC reboot** | all FC-side state lost; seeds from measured; **no check** |
| **Motor reboot** | drive-side origin fate **unknown** - vendor question, deferred. **No check either way** |
| **CAN loss and recovery** | `invalidate_origin("feedback lost")` `.cpp:2252` clears FC state - **the one case partly handled** |
| **Unexpected motor-reference change** | **invisible.** Nothing would report it |
| **Unauthorised zero-setting** | the `zero_allowed()` lockout guards the paths it knows; **`GZRO = 1` left set re-zeroes every boot and reports success each time** |
| **Stale feedback** | freshness faults exist; **a fresh reading in a wrong frame is not stale** |
| **Invalidation after fault** | `set_state(FAULT)` disables and invalidates FC-side state |
| **Future homing or commissioning** | would establish a reference; **would not check it later** |

> **The quiet case is the dangerous one.** An invalid origin produces **no error, no warning, and no
> difference from a valid one.** The zero sequence succeeds identically. Neither the operator nor the
> firmware can tell them apart from the GCS.

### Dependency on the session-local C2-B strategy

`P5_temporary_mechanical_center.md` proposes that each authorised bench session establish its own
zero through the hardware-verified `GZRO` sequence and expect nothing to persist.

**That narrows the exposure. It does not close this issue.**

- A reference that is not expected to survive cannot be invalidated by an undetected persistence
  failure - **the dependency is removed, not the gap**.
- **The firmware still has no validity state**, so anyone running `GZRO = 0` after a previous zero is
  still on the path above.
- **It is a property of the code, not of the procedure.** A procedure can be followed carefully and
  still leave the firmware unable to tell a good reference from a lost one.

### Not proposed, and deliberately

No mechanism is designed here. **And no powered test is proposed to find out whether an origin
survived a reboot**: the obvious experiment - boot, command the measured position, see whether it
moves - **is the 2026-12-14 event performed on purpose**, and must never be used as a diagnostic.

**Neither this issue nor `GIMBAL-007` is closed by anything in the current work.**

## GIMBAL-003 - yaw looked broken on the first bench log and is not

| | |
|---|---|
| **Status** | RESOLVED by explanation, 2026-10-16. No code change |
| **Component** | `AP_Mount_PNUGimbal`, `AP_Mount_Backend.cpp:120`, `:1013` |

Roll and pitch were confirmed on the first bench log: `MNT0.Roll` and `MNT0.Pitch` move opposite
vehicle roll and pitch, which is the AHRS correction and the whole of what step 1b set out to
prove. **`MNT0.YawB` did not move, and `MNT0.YawE` read the same as `ANG.Yaw`.** Both are one
cause.

`AP_Mount_Backend::write_log()` computes `yaw_ef = wrap_180(yaw_bf + degrees(ahrs_yaw))`, so with
`YawB` at zero, `YawE` equals the vehicle heading **by construction**. And `YawB` is zero because
**yaw stabilisation is not in `AP_Mount_PNUGimbal` at all** - roll and pitch subtract AHRS
explicitly, but yaw goes through `MountAngleTarget::get_bf_yaw()`, which subtracts heading **only
when `yaw_is_ef` is set**:

```text
if (yaw_is_ef) { return wrap_PI(yaw - AP::ahrs().get_yaw_rad()); }   // earth -> body
return yaw;                                                          // already body-frame
```

and `yaw_is_ef` comes straight from the yaw lock. With the lock off - "follow", the default - the
target is body-frame, nothing subtracts heading, and `YawB` sits at the target forever. **That is
the "yaw fix" not being switched on, not a defect.**

*Diagnosing it from a log without touching the code:* `write_log()` puts the desired yaw in
`DYawB` **or** `DYawE` depending on the frame, leaving the other NaN. `DYawB` populated and
`DYawE` NaN means the target is body-frame, so the lock is off.

*Turning it on:* `RCn_OPTION = 163` (`MOUNT_YAW_LOCK`), switch HIGH, with the mount in
RC_TARGETING (`MNT1_DEFLT_MODE = 3`). Or `GIMBAL_MANAGER_FLAGS_YAW_LOCK` over MAVLink. Note that
`set_yaw_lock()` **captures the heading at the moment it is switched** - the lock holds whatever
direction you were facing, not north - and that at `MNT1_YAW_MIN/MAX` of +/-15 degrees it clips
after about 15 degrees of heading change, which is the expected saturation recorded in section 3.

## Resolved design questions

Kept because the reasoning is worth more than the answer.

**Does `AP_PNUGimbal` back an `AP_Mount` backend? YES** - answered 2026-10-16, implemented in
5.1.12. `AP_Mount` already stabilises against FC attitude and the precedent is camera-less:
`AP_Mount_Servo::update_angle_outputs()` is the whole of it in about 40 lines - take the
earth-frame target, rotate the AHRS lean angles into the gimbal's yaw frame, subtract them from
roll and pitch, then apply a gyro lead filter. The `requires_stabilization` constructor flag is
what separates the two cases: `Type::Servo` passes **true** and `Type::BrushlessPWM` passes
**false**, because a self-stabilising brushless gimbal does its own. **We are the `true` case** -
the CubeMars drives have no attitude reference of their own. **A camera is not required**: the
only pure virtuals in `AP_Mount_Backend` are `has_pan_control()` and
`get_attitude_quaternion()`; every camera method has a `return false` default.

**Is 50 Hz fast enough? Very likely yes.** The framing matters more than the numbers: **the
CubeMars closes its own position, velocity and current loops at the motor.** The FC feeds
setpoints, it does not close a servo loop. `AP_Mount_Servo` does exactly this at 50 Hz into real
RC servos. `AP_Mount::update()` is a 50 Hz `SCHED_TASK`; `update_fast()` is a FAST_TASK at 400 Hz
on Copter, used only by SoloGimbal. **The bus is not the constraint** - three command frames is
~0.4 ms at 1 Mbit/s, so 100 Hz costs ~4% and even 400 Hz ~16%.

**Where does the state machine live? In the gimbal layer under `AP_PNU_CAN`** - not in
`AP_Mount_Backend`, which is a shared library where AGENTS.md forbids PNU-specific logic, and not
in `AP_PNUGimbal_CubeMars`, because a second motor protocol would need the same lifecycle. Three
reasons: it runs in the CAN thread where the feedback actually arrives, so transitions happen
immediately rather than waiting for the next 50 Hz tick; it survives `HAL_MOUNT_ENABLED=0` (D13);
and it stays protocol-neutral.

**Why one driver and not three? Because `AP_CANManager` allows nothing else.**
`AP_CANManager::init()` loops over *interfaces*, and each interface carries exactly one driver
number (`AP_CANManager.cpp:139-152`). Many interfaces to one driver is supported; **one interface
to many drivers is not**, and a driver with no interface is never allocated at all, so it fails
silently. `CAN_Dn_PROTOCOL2` does not help: it is a DroneCAN-hosted auxiliary slot, it requires
the primary driver to implement `add_11bit_driver()` - **only `AP_DroneCAN` does** - it accepts
**one** aux driver, and that driver must be a `CANSensor` with no thread of its own.

**Are the two limit sets one or two? Two**, answered by PNU 2026-10-16. Mechanical
(+/-30 / +/-30 / +/-20) and operating (+/-25 / +/-25 / +/-15), both in the gimbal frame. The
payload is bulky and can foul the landing skid struts. `AP_Mount` has only one set, so they are
split by layer: `MNT1_*_MIN/MAX` carry the **operating** limits and `AP_Mount` clamps to them,
while the **mechanical limits live in the PNU gimbal backend as the last clamp before a frame is
transmitted**. The 5 degree margin absorbs stabilisation overshoot.

**Are operating limits derived from measured travel? NO** - answered 2026-10-19. As long as the
measured travel is at least twice (mechanical - `PNU_MARG`) - 50 degrees on a 60 degree axis -
`MNT1_*` keeps its +/-25 and homing passes. Below that it aborts as obstructed. Deriving tighter
limits from each boot's measurement was rejected: **stop compliance under a heavy payload would
make the mount's usable reach vary with how hard it happened to press on its stops**, which is
worse than a fixed number everyone can reason about.

**Which axis order? Roll, then pitch, then yaw** - answered by PNU 2026-10-16. Roll first because
**the mass offset is on the roll axis only**, so it is the axis that sags and swings under gravity
and wants to be under control first. Yaw last because it is safer to swing the payload in yaw with
pitch already neutral, which keeps the swept volume small. **The two idle axes must be HELD, not
left floppy** - the manual does not define what an enabled motor does with no command outstanding.

**How is MAINTENANCE entered and left?** By parameter, not an RC switch, because a stray RC glitch
must not be able to drop the FC off the bus. Its purpose is connecting a PC to one motor's UART,
so in MAINTENANCE the FC must **transmit nothing at all** - CAN has priority over PWM on these
drives (manual p.38). Receiving is harmless and useful, so the driver keeps listening.
**The hazard is leaving MAINTENANCE, not entering it**: the utility can change the CAN ID, the
control mode and the P/V/T/KP/KD ranges, so **leaving requires a reboot**, which forces a fresh
INIT and a fresh homing run against whatever the motor now believes.

**What does FAULT do? A policy PNU still has to choose.** Status codes 0x8-0xE are all faults but
they are not equivalent: comms loss (0xD) and MOS overtemperature (0xB) are recoverable,
overcurrent (0xA) and overload (0xE) may not be. Feedback staleness belongs here too. **This one
is still open** and is tracked under `GIMBAL-004`'s bench checklist item 5.
