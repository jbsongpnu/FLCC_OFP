#!/bin/bash
# Build and VERIFY a PNUGimbal bench movement profile.
#
# WHY THIS EXISTS.  ArduPilot's own wscript carries the TODO: "replace defines with the
# use of the generated ap_config.h file - this makes recompilation at least when defines
# change."  --define values become compiler flags, and their propagation into every task
# signature is not guaranteed.  Changing a profile and rebuilding can therefore leave the
# PREVIOUS profile's artifact in place while waf reports success.
#
# That has bitten this project three times: a CubeOrangePlus binary that hid a real
# -Werror=comment failure, a second byte-identical hardware binary, and a phantom
# Pitch-only unit-test failure that was the Yaw-only executable being run.
#
# A STALE ARTIFACT PRODUCES A FALSE FAILURE AND A FALSE PASS WITH EQUAL EASE, so this is a
# verification-integrity problem, not an inconvenience.  The remedy is not to trust waf's
# exit status: delete the artifact, build, then PROVE from the artifact itself which
# profile it contains before anything is run or flashed.
#
# Usage:
#   Tools/pnu/bench_build.sh build  <profile> [board]   clean build + verify
#   Tools/pnu/bench_build.sh test   <profile>           fresh unit tests on SITL + verify
#   Tools/pnu/bench_build.sh sweep                      test every profile, each fresh
#
#   profile: production | dryrun | roll | yaw | pitch | allaxes
#   board:   sitl (default) | CubeOrangePlus
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO" || exit 2
PROFILES="production dryrun roll yaw pitch allaxes"

defines_for() {
    case "$1" in
    production) echo "" ;;
    dryrun)     echo "--define PNU_GIMBAL_BENCH_MOVE=1" ;;
    allaxes)    echo "--define PNU_GIMBAL_BENCH_MOVE=1 --define PNU_GIMBAL_BENCH_HW_MOVE=1" ;;
    roll|yaw|pitch)
        u=$(echo "$1" | tr a-z A-Z)
        echo "--define PNU_GIMBAL_BENCH_MOVE=1 --define PNU_GIMBAL_BENCH_HW_MOVE=1 --define PNU_GIMBAL_BENCH_${u}_ONLY=1" ;;
    *) echo "UNKNOWN" ;;
    esac
}

# The string order_str() compiles to.  Board-independent: it says WHICH profile was built.
marker_for() {
    case "$1" in
    production) echo "" ;;
    dryrun|allaxes) echo "roll-yaw-pitch" ;;
    roll)  echo "roll only, PRELIMINARY" ;;
    yaw)   echo "yaw only, TUNING" ;;
    pitch) echo "pitch only, TUNING" ;;
    esac
}

# What order_str() RETURNS when run.  Deliberately different from marker_for(): the
# profile class is compiled even in production - the backend just never calls it - so a
# production TEST executable legitimately reports the default label while a production
# FIRMWARE must not contain it anywhere.
label_for() {
    case "$1" in
    roll)  echo "roll only, PRELIMINARY" ;;
    yaw)   echo "yaw only, TUNING" ;;
    pitch) echo "pitch only, TUNING" ;;
    *)     echo "roll-yaw-pitch" ;;
    esac
}

AUTH="C2B BENCH BUILD - nonzero commands are authorised"
SHUT="C2B supervision only - no movement can be requested"

# Does this profile authorise output ON THIS BOARD?  SITL authorises from the board alone,
# so "dryrun" is a hardware-only distinction and is expected to move in SITL.
auth_expected() {
    local p=$1 b=$2
    [ "$p" = production ] && { echo no; return; }
    [ "$b" = sitl ] && { echo yes; return; }
    [ "$p" = dryrun ] && { echo no; return; }
    echo yes
}

verify_artifact() {        # $1 path  $2 profile  $3 board
    local bin=$1 p=$2 b=$3 m fail=0 want
    [ -x "$bin" ] || { echo "    FAIL artifact missing: $bin"; return 1; }
    m=$(marker_for "$p")
    # the built profile must be the one asked for, and NO other profile's label present
    for other in "roll only, PRELIMINARY" "yaw only, TUNING" "pitch only, TUNING" "roll-yaw-pitch"; do
        if strings "$bin" | grep -qF "$other"; then
            if [ "$other" != "$m" ]; then
                echo "    FAIL artifact contains a FOREIGN profile label: $other"; fail=1
            fi
        elif [ "$other" = "$m" ]; then
            echo "    FAIL artifact is missing its own profile label: $m"; fail=1
        fi
    done
    want=$(auth_expected "$p" "$b")
    if strings "$bin" | grep -qF "$AUTH"; then
        [ "$want" = yes ] || { echo "    FAIL output AUTHORISED and must not be"; fail=1; }
    else
        [ "$want" = no ] || { echo "    FAIL output NOT authorised and should be"; fail=1; }
    fi
    if [ "$p" = production ] && strings "$bin" | grep -qF "C2B bench %s start"; then
        echo "    FAIL production artifact contains the bench profile"; fail=1
    fi
    if [ "$want" = no ] && ! strings "$bin" | grep -qF "$SHUT"; then
        echo "    FAIL expected the movement-shut message and it is absent"; fail=1
    fi
    return $fail
}

do_build() {               # $1 profile  $2 board
    local p=$1 b=${2:-sitl} d bin
    d=$(defines_for "$p"); [ "$d" = UNKNOWN ] && { echo "unknown profile: $p"; return 2; }
    bin="build/$b/bin/arducopter"
    echo "== build $p on $b"
    echo "   configure: ./waf configure --board $b $d"
    if [ "$b" != sitl ]; then ./waf distclean >/dev/null 2>&1 || return 1; fi
    rm -f "$bin"
    ./waf configure --board "$b" $d >/dev/null 2>&1 || { echo "    FAIL configure"; return 1; }
    ./waf copter >/dev/null 2>&1 || { echo "    FAIL build"; return 1; }
    verify_artifact "$bin" "$p" "$b" || return 1
    echo "    OK   profile and gate verified in the artifact"
    return 0
}

do_test() {                # $1 profile - unit tests on SITL, fresh executable
    local p=$1 d t out n
    d=$(defines_for "$p"); [ "$d" = UNKNOWN ] && { echo "unknown profile: $p"; return 2; }
    t="build/sitl/tests/test_pnugimbal_backend"
    rm -f "$t"                                  # never inherit another profile's executable
    ./waf configure --board sitl $d >/dev/null 2>&1 || { echo "    FAIL configure"; return 1; }
    ./waf --targets tests/test_pnugimbal_backend >/dev/null 2>&1
    [ -x "$t" ] || { echo "    FAIL no test executable was produced"; return 1; }
    # A TEST EXECUTABLE CANNOT BE CHECKED BY ITS STRINGS: it contains every profile label
    # as a literal, because B25 compares against all of them.  Ask it what it is instead.
    local got want
    got=$("$t" --gtest_filter='*B30*' 2>&1 | grep -oP 'COMPILED_PROFILE=\K.*')
    want="$(label_for "$p")|MOVE=$([ "$p" = production ] && echo 0 || echo 1)"
    want="$want|HW=$(case $p in production|dryrun) echo 0;; *) echo 1;; esac)"
    want="$want|OUT=$([ "$p" = production ] && echo 0 || echo 1)"
    if [ "$got" != "$want" ]; then
        echo "    FAIL executable is not the profile requested (STALE?)"
        echo "         asked for : $want"
        echo "         it says   : ${got:-<no answer>}"
        return 1
    fi
    out=$("$t" 2>&1); n=$(echo "$out" | grep -oP '\[  PASSED  \] \K\d+' | tail -1)
    if echo "$out" | grep -q "FAILED"; then
        echo "    FAIL unit tests"; echo "$out" | grep -oP 'FAILED  \] \K\S+' | sort -u | sed 's/^/        /'
        return 1
    fi
    printf "    OK   %s tests, profile verified in the executable\n" "${n:-?}"
    return 0
}

case "${1:-}" in
build) do_build "${2:?profile}" "${3:-sitl}" ;;
test)  echo "== test ${2:?profile}"; do_test "$2" ;;
sweep)
    rc=0
    for p in $PROFILES; do
        echo "== $p   $(defines_for "$p" | sed 's/--define //g;s/^$/(no defines)/')"
        do_test "$p" || rc=1
    done
    echo; [ $rc = 0 ] && echo "SWEEP PASSED - every profile built fresh and verified" \
                      || echo "SWEEP FAILED"
    exit $rc ;;
*) sed -n '/^# Usage:/,/^#   board:/p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
