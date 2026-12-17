# PNUGimbal bench movement builds - a RETAINED engineering facility

**Status changed 2026-12-16.** This was written as a temporary campaign fixture with a
deletion procedure. **It is now a maintained, compile-time-gated engineering and
motor-tuning facility that stays in the source tree.** The deletion instructions in the
header of `AP_PNUGimbal_BenchMove.h` remain accurate, but they are no longer the plan.

**Why the change.** The facility is what makes per-axis gain tuning possible at all: one
axis commanded, the other two held and supervised, a repeatable trajectory, and existing
logs sufficient to measure the response. That need recurs - after a drive is replaced,
after gains are revised, after the structure is stiffened. **Rebuilding a deleted fixture
from a changelog entry is how a tuning campaign loses its baseline**, so it stays.

It follows the SAR BenchDebug precedent: in the repository, **off by default**, explicitly
enabled for engineering builds, isolated from production, never a runtime-selectable
movement interface, and documented here.

---

## The macros

| Macro | Default | What it does |
|---|---|---|
| `PNU_GIMBAL_BENCH_MOVE` | **0** | compiles the profile in. **On hardware, alone, this is a DRY RUN** |
| `PNU_GIMBAL_BENCH_HW_MOVE` | **0** | authorises output on a real board. **This is the one that moves motors** |
| `PNU_GIMBAL_BENCH_ROLL_ONLY` | **0** | single axis: Roll, one cycle |
| `PNU_GIMBAL_BENCH_YAW_ONLY` | **0** | single axis: Yaw, one cycle |
| `PNU_GIMBAL_BENCH_PITCH_ONLY` | **0** | single axis: Pitch, one cycle |
| `PNU_GIMBAL_BENCH_NEGATIVE` | **0** | sweep goes `0 -> -10 -> 0` instead of `0 -> +10 -> 0` |

`PNU_GIMBAL_BENCH_OUTPUT` is **derived** and defining it externally is a compile error.
`PNU_GIMBAL_BENCH_SINGLE` is derived as the sum of the three selectors.

**The three selectors are mutually exclusive**: asking for two is a configuration mistake,
not a two-axis profile, so it **stops the build**. Verified for all four combinations.
With none set, the default three-axis profile runs unchanged.

## The waveform, revised 2026-12-17

    theta(t) = DIR * 5.0 * (1 - cos(2*pi*t/T))      DIR = +1, or -1 with _NEGATIVE
    T        = 2*pi*sqrt(10*5)/SLEW                 = 0.70710678 * the old period

It travels `0 -> +/-10 -> 0` and is **stationary at both ends**, which the centred sine
it replaces was not: that one was at its fastest wherever it was at zero, so it both
started and finished at full commanded rate and the finish was a step of up to 30 deg/s.

The period is chosen to hold the **peak commanded acceleration** at what the old waveform
produced at the same `SLEW`, because acceleration is what the position loop has to find
torque for. Matching peak velocity instead would have made the new sweep, which covers the
same 10 deg in half a cycle, accelerate harder than anything the drives have been shown to
follow.

| `SLEW` | `T` (s) | peak rate (deg/s) | peak accel (deg/s2) |
|---:|---:|---:|---:|
| 2 | 22.2144 | 1.4142 | 0.4 |
| 3 | 14.8096 | 2.1213 | 0.9 |
| 5 | 8.8858 | 3.5355 | 2.5 |
| 10 | 4.4429 | 7.0711 | 10.0 |
| 20 | 2.2214 | 14.1421 | 40.0 |
| 30 | 1.4810 | 21.2132 | 90.0 |

`SLEW` keeps its meaning everywhere else in the driver. This is the bench profile's own
reading of it; the general slew limiter is untouched.

**The moving-axis tracking bound is 3.0 deg** as of the same date, against 1.0 deg for an
axis holding its stationary target; the 200 ms dwell is unchanged for both. It applies only
while a trajectory is **actually executing** on that axis in a build whose output gate is
open - so a **dry run keeps 1.0 deg on every axis**, as does the settle window. It is an
authorised bench tuning bound, **not** a tracking acceptance criterion, and it is
unreachable in a production build. Note that the **overrun** rule - unchanged at 0.5 deg -
binds before it on every axis measured so far: it bounds roughly `tau^2 * alpha` at the
command reversal, which puts a ceiling near `SLEW 6.9` on an axis lagging 325 ms. See
section 19 of `C2B_bench_movement_readiness.md`.

## The six supported configurations

| | `MOVE` | `HW_MOVE` | selector | profile | moves a motor? |
|---|---|---|---|---|---|
| **A** production | - | - | - | none compiled in | no |
| **B** dry run | 1 | - | - | three-axis | **no** |
| **C** Roll-only | 1 | 1 | `ROLL_ONLY` | Roll, 1 cycle | yes |
| **D** Yaw-only | 1 | 1 | `YAW_ONLY` | Yaw, 1 cycle | yes |
| **E** Pitch-only | 1 | 1 | `PITCH_ONLY` | Pitch, 1 cycle | yes |
| **F** All-Axes | 1 | 1 | - | Roll->Yaw->Pitch, 2 cycles each | yes |

Any of C-F with `HW_MOVE` omitted is the same profile as a dry run.

## Build commands

```sh
./waf distclean                       # ALWAYS - see "Why distclean" below
./waf configure --board CubeOrangePlus \
     --define PNU_GIMBAL_BENCH_MOVE=1 \
     --define PNU_GIMBAL_BENCH_HW_MOVE=1 \
     --define PNU_GIMBAL_BENCH_YAW_ONLY=1      # or _PITCH_ONLY, _ROLL_ONLY, or omit
./waf copter
```

Production is `./waf configure --board CubeOrangePlus` with **no defines**.

### Why distclean, every time

Waf has twice in this project reported success without relinking, leaving a **byte-identical
binary from the previous configuration**. One of those builds hid a real `-Werror=comment`
failure; a unit-test sweep in this very task reported a phantom failure from a stale test
binary. **A build whose provenance is uncertain settles nothing**, which matters most for
the run whose purpose is to establish a number.

### Use the wrapper, which does all of this for you

```sh
Tools/pnu/bench_build.sh sweep                      # all six profiles, each fresh + verified
Tools/pnu/bench_build.sh test  yaw                  # one profile's unit tests, verified
Tools/pnu/bench_build.sh build pitch CubeOrangePlus # distclean, build, verify the artifact
```

It deletes the artifact, builds, and then **proves from the artifact itself** which profile it
contains before anything is run or flashed. It does not trust waf's exit status.

**A test executable needs a different check from a firmware.** A firmware is identified by its
strings. A test executable cannot be - it contains **every** profile label as a literal, because
B25 compares against all four. So `B30` prints what the executable was compiled as and the script
compares that against what was asked for. **That is the only check whose expectation does not come
from inside the binary**, and so the only one that can catch staleness: a planted Yaw-only
executable reports `PASSED 145 tests` under a Pitch-only request, because its own macros are stale
too and it agrees with itself.

### Verify the profile, not the exit status

A successful compile does not tell you which profile you built. Check the binary:

```sh
strings build/CubeOrangePlus/bin/arducopter | grep -E "only, |roll-yaw-pitch|authorised"
```

| Expect to see | In |
|---|---|
| `yaw only, TUNING` + `nonzero commands are authorised` | D |
| `pitch only, TUNING` + `nonzero commands are authorised` | E |
| `roll only, PRELIMINARY` + `nonzero commands are authorised` | C |
| `roll-yaw-pitch` + `nonzero commands are authorised` | F |
| `C2B supervision only - no movement can be requested` | A and B |

**`roll only, PRELIMINARY` is deliberately NOT retitled** now that Roll is complete: that
exact string is in the hardware-tested firmware of 2026-12-16, and rebuilding that build
must still reproduce that binary.

## Archiving

`build/` is destroyed by the next `distclean`, so **archive outside it**:

```
/home/jbsong/pnu_firmware/<date>_C2B_<Profile>_HWBENCH/
    arducopter.apj  arducopter.abin  arducopter (ELF)  BUILD_RECORD.txt
```

`BUILD_RECORD.txt` carries the exact configure command, git hash, working-tree status,
SHA-256 of the APJ, and flash usage.

> **Build from a COMMITTED tree.** The firmware stamps `HEAD`, not the working tree, so a
> build from a dirty tree stamps the previous commit and **claims to be source it is not**.
> That is defect `A18.8` and it has already cost this project one untraceable test.
> **Never archive a binary built from a modified tree.**

**Do not overwrite an archived firmware that has been flown.** The Roll-only archive of
2026-12-16 is hardware-tested evidence.

## What the facility never does

No runtime axis selection, no movement-request parameter, no MAVLink command, no GCS
interface, no automatic gain tuning. Movement authorisation is compile-time only. Every
runtime prerequisite still applies: `GMOV`, `GZRO` confirmation on all three axes, session
reference validity, mount-target refusal, the arming restrictions, and the whole of the
stage 2 supervision. **A bench build changes which axis is commanded. It changes no
protection.**
