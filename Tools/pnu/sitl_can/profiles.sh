#!/bin/bash
# PNUGimbal SITL verification profiles.  See ISSUES.md A34.
#
#   ./Tools/pnu/sitl_can/profiles.sh fast      [outdir]
#   ./Tools/pnu/sitl_can/profiles.sh hwequiv   [outdir]
#
# fast      For iterating.  GDLY 1000 ms, and the RUN cases batched behind ONE homing
#           sequence instead of one each.  Same firmware, same plant, same assertions -
#           only the startup delay and the number of boots change.
#
# hwequiv   The regression of record.  GDLY 14000 ms, HVEL 2 deg/s, the aircraft's own
#           mechanical travel and the production parameter set, with PMAX/VMAX/TMAX matched
#           on both sides.  Run this before a firmware build, and after anything that
#           touches homing, the transforms or the wire format.
#
# SPEEDUP IS 1 IN BOTH AND MUST STAY THERE.  fake_gimbal.py integrates WALL-CLOCK dt and
# talks over SocketCAN, which carries no clock, so there is no channel by which the fake
# could learn that simulated time is running faster.  At speedup N the FC's dwells and
# timeouts still elapse in simulated ms while the drive moves N times slower per simulated
# second, its feedback arrives at 1/N the simulated rate, and a 300 ms wall-clock reversal
# delay becomes 300*N ms of simulated time - 3000 ms at 10x, not 30.  Every quantity homing
# reasons about would be wrong, and wrong in different directions.  Making speedup safe
# means giving the fake a synchronised clock, which is its own task.
#
# One run at a time: they share vcan0.

set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
PROFILE="${1:-}"
OUT="${2:-/tmp/pnu_profiles_$$}"
PARAMS="$HERE/params"
RUN="$HERE/run_all3.sh"
G012="$HERE/check_gimbal012.py"
RTRQ="$HERE/check_stage5_rtrq.py"

mkdir -p "$OUT"
PASS=0
FAIL=0
T0=$(date +%s)

# name, parameter file, G012_CASE list, timeout, extra fake-gimbal arguments
g012() {
    local name=$1 parm=$2 cases=$3 budget=$4 extra=${5:-}
    echo "=============== $name  [$cases] ==============="
    local t=$(date +%s)
    G012_CASE="$cases" timeout -k 10 "$budget" "$RUN" \
        --out "$OUT/$name" --opts 2 --gimbal-mode posvel --gimbal-home \
        --fb-mode periodic --p-max 1.2 --v-max 3 --t-max 10 --speedup 1 \
        --param "$parm" --gimbal-extra "$extra" \
        --scenario "$G012" > "$OUT/$name.log" 2>&1
    local rc=$?
    local took=$(( $(date +%s) - t ))
    if grep -aq "ALL PASS" "$OUT/$name/scenario.log" 2>/dev/null; then
        echo "  PASS  ${took}s"; PASS=$((PASS+1))
    else
        echo "  FAIL  ${took}s  rc=$rc"; FAIL=$((FAIL+1))
        grep -aE "got |case .*: (PASS|FAIL)" "$OUT/$name/scenario.log" 2>/dev/null | tail -8
    fi
}

# A homing case, judged by the state it ends in rather than by a scenario script.
#
# IT STOPS WHEN THE ANSWER ARRIVES.  The A32 runs passed --duration and then sat out the
# whole budget: J_C had its verdict at 34.7 s and still occupied 151 s, and across the nine
# cases that idling was most of the 34 minutes.  Here the statustext is watched for a
# terminal transition and the run is torn down as soon as one lands.
homing() {
    local name=$1 parm=$2 budget=$3 want=$4 needle=$5 extra=${6:-}
    echo "=============== $name  ($want) ==============="
    local t=$(date +%s)
    setsid timeout -k 10 "$budget" "$RUN" \
        --out "$OUT/$name" --opts 2 --gimbal-mode posvel --gimbal-home \
        --fb-mode periodic --p-max 1.2 --v-max 3 --t-max 10 --speedup 1 \
        --param "$parm" --duration "$budget" --gimbal-extra "$extra" \
        > "$OUT/$name.log" 2>&1 &
    local pid=$!
    local pgid
    pgid=$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d ' ')
    local st="$OUT/$name/statustext.log"
    local deadline=$(( $(date +%s) + budget ))

    while [ "$(date +%s)" -lt "$deadline" ]; do
        if [ -f "$st" ] && grep -aqE "HOMING -> ALIGN|-> FAULT" "$st" 2>/dev/null; then
            sleep 2                     # let the trailing lines land
            break
        fi
        kill -0 "$pid" 2>/dev/null || break
        sleep 2
    done
    # only our own process group, never a broad pattern kill
    [ -n "$pgid" ] && kill -TERM -"$pgid" 2>/dev/null
    wait "$pid" 2>/dev/null
    sleep 1

    local took=$(( $(date +%s) - t ))
    if grep -aq "$needle" "$st" 2>/dev/null; then
        echo "  PASS  ${took}s"; PASS=$((PASS+1))
    else
        echo "  FAIL  ${took}s  expected '$needle'"; FAIL=$((FAIL+1))
        grep -a CRIT "$st" 2>/dev/null | grep -v PreArm | tail -3
    fi
}

case "$PROFILE" in
fast)
    # ONE boot for every case that can share one.  A changes only MNT1_PITCH_MIN/MAX and
    # C only AHRS_TRIM, both read live; D, F, G and H change nothing that persists.  E
    # needs CAN_D1_PNU_MPIT, which is @RebootRequired, and the RTRQ case destroys the
    # homing origin, so those two keep a boot of their own.
    # NO "H" IN THIS LIST.  H's assertions live inside case D, there is no H branch, and
    # naming one used to fall through the chain and report PASS having run nothing.
    g012 FAST_BATCH   "$PARAMS/comm_fast.parm"   "B,A,C,D,G,F" 1200 "--stall-torque 0.25"
    # E needs the fake's pitch stops narrowed to match MPIT 22, or the axis sweeps its full
    # 60 deg against a 34-47 deg expectation and aborts on PNU_PMAX.
    g012 FAST_NARROW  "$PARAMS/narrow_fast.parm" "E"            600 \
         "--stall-torque 0.25 --travel=-30:30,-20:20,-20:20"
    echo "=============== FAST_RTRQ ==============="
    t=$(date +%s)
    timeout -k 10 600 "$RUN" --out "$OUT/FAST_RTRQ" --opts 2 --gimbal-mode posvel \
        --gimbal-home --fb-mode periodic --p-max 1.2 --v-max 3 --t-max 10 --speedup 1 \
        --param "$PARAMS/comm_fast.parm" --scenario "$RTRQ" > "$OUT/FAST_RTRQ.log" 2>&1
    took=$(( $(date +%s) - t ))
    if grep -aq "RESULT: PASS" "$OUT/FAST_RTRQ/scenario.log" 2>/dev/null; then
        echo "  PASS  ${took}s"; PASS=$((PASS+1))
    else
        echo "  FAIL  ${took}s"; FAIL=$((FAIL+1))
    fi
    ;;

hwequiv)
    # The full set, at the aircraft's parameters, one case per boot.
    g012 HW_BATCH  "$PARAMS/comm.parm"   "B,A,C,D,G,F" 2400 "--stall-torque 0.25"
    g012 HW_NARROW "$PARAMS/narrow.parm" "E"           900 \
         "--stall-torque 0.25 --travel=-30:30,-20:20,-20:20"

    # The A30/A31 reproductions.  Each is a FAILURE that must stay reproducible: an
    # expected-abort case is only evidence while it still aborts for its own reason.
    homing HW_J_A "$PARAMS/comm.parm" 300 "homes normally"      "HOMING -> ALIGN" \
           "--stall-torque 0.25"
    homing HW_J_B "$PARAMS/comm.parm" 320 "slow reversal"       "HOMING -> ALIGN" \
           "--stall-torque 0.11 --reversal-stick 1500"
    homing HW_J_C "$PARAMS/comm.parm" 150 "blocked"             "did not release CW stop" \
           "--stall-torque 0.11 --reversal-stick -1"
    homing HW_J_D "$PARAMS/comm.parm" 300 "endpoint under HTRQ" "HOMING -> ALIGN" \
           "--stall-torque 0.11"
    homing HW_J_E "$PARAMS/comm.parm" 150 "contact sticks"      "contact did not release" \
           "--stall-torque 0.25 --reversal-stick 5000 --reversal-torque hold"
    homing HW_J_F "$PARAMS/comm.parm" 160 "obstructed"          "too close to CW" \
           "--stall-torque 0.11 --travel=-1:30,-30:30,-20:20"
    homing HW_J_G "$PARAMS/comm.parm" 310 "reconfirm"           "HOMING -> ALIGN" \
           "--stall-torque 0.11 --reversal-stick 600"
    homing HW_J_H "$PARAMS/comm.parm" 120 "boots on a stop"     "did not set off" \
           "--stall-torque 0.11 --travel=-60:0,-30:30,-20:20"
    homing HW_J_I "$PARAMS/comm.parm" 240 "residual torque"     "HOMING -> ALIGN" \
           "--stall-torque 0.25 --reversal-stick 300 --reversal-torque hold"
    ;;

*)
    echo "usage: $0 fast|hwequiv [outdir]" >&2
    exit 2
    ;;
esac

echo "=============== $PROFILE: $PASS passed, $FAIL failed, $(( $(date +%s) - T0 ))s ==============="
echo "logs under $OUT"
[ "$FAIL" -eq 0 ]
