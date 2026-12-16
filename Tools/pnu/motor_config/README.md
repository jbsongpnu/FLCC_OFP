# PNU gimbal drive configuration records

Motor-side settings for the three CubeMars GL60 II drives in the KAL gimbal, as set with the
CubeMars PC utility (V1.6.8.5). **These are NOT flight controller parameters.** They live only in
each drive's own non-volatile memory, the FC cannot read them back, and no DataFlash log records
them - which is why they are written down here. See `ISSUES.md` GIMBAL-001 A18.2.

One file per recorded configuration, newest first:

| File | Date | Why it exists |
|---|---|---|
| `2026-12-16_readback.md` | 2026-12-16 | Full per-drive readback: gains confirmed, motor model parameters, fault codes and temperature bytes confirmed, SpeedLimit found to differ per drive |
| `2026-12-15_c2a_hold_pass.md` | 2026-12-15 | The gain set under which C2-A stationary holding PASSED on hardware |

## How to read these

Each record separates three levels of evidence, and they must not be promoted:

- **CONFIRMED** - stated by the operator for that specific configuration, on that date.
- **RECORDED <date>** - read from the utility on an earlier date and not re-confirmed since. It is
  what was true then. If a tuning session has happened in between, a value in this class may have
  been changed without being reported.
- **UNCONFIRMED** - never read, or no record survives.

## What a record does not do

It does not replace a utility export. If the CubeMars utility can write a configuration file, those
exports should be collected later and committed beside these notes - a structured text record is a
transcription, and a transcription cannot be flashed.

**No restore has been tested.** Nothing in this directory has been written back to any drive, and
no claim is made that these values are sufficient to reconstruct a drive without a re-tune.
