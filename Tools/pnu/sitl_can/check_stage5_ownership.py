#!/usr/bin/env python3
'''GIMBAL-005a stage 5: the homing search owns the motor commands, and hands them back.

Two claims, in the order they matter:

  1. DURING HOMING an AP_Mount target change must not move the axes off the search.  The
     search is measuring physical stops; a target that reached the motors mid-sweep would
     corrupt the midpoint silently and nothing downstream would know.
  2. AFTER RUN the same target change must reach them, or the handback never happened.

Run as a --scenario: <mavlink url> <gimbal fifo> <sar fifo> <pmu fifo>

AP_FLAKE8_CLEAN
'''
import os
import re
import sys
import time

from pymavlink import mavutil

TARGET_DEG = 12.0
SECOND_DEG = -8.0


def beat(m):
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                         mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def ask_axes(gimbal_fifo, log_path, axis_name):
    before = os.path.getsize(log_path) if os.path.exists(log_path) else 0
    with open(gimbal_fifo, 'w') as f:
        f.write('axes\n')
        f.flush()
    time.sleep(1.5)
    with open(log_path) as f:
        f.seek(before)
        for line in f:
            m = re.search(axis_name + r'\s+id \d+\s+\S+\s+mech\s+([-+0-9.]+)', line)
            if m:
                return float(m.group(1))
    return None


def send_mount_target(m, pitch_deg):
    '''DO_GIMBAL_MANAGER_PITCHYAW, so the target arrives the way a GCS sends one.

    Pitch rather than roll only because this command carries pitch and yaw and not roll;
    the axis is immaterial, the path under test is the same one.  DO_MOUNT_CONTROL is
    handled as a COMMAND_INT and is the deprecated spelling, so it is not used here.
    '''
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, 0,
                            pitch_deg, 0, float('nan'), float('nan'), 0, 0, 0)


def wait_for(m, needle, timeout):
    deadline = time.time() + timeout
    last_beat = 0.0
    while time.time() < deadline:
        if time.time() - last_beat > 1.0:
            beat(m)
            last_beat = time.time()
        msg = m.recv_match(type='STATUSTEXT', blocking=True, timeout=2)
        if msg is not None and needle in msg.text:
            return msg.text
    return None


def main(url, gimbal_fifo):
    log_path = os.path.join(os.path.dirname(gimbal_fifo), 'gimbal.log')
    m = mavutil.mavlink_connection(url)
    m.wait_heartbeat(timeout=60)

    failures = []

    # ---- 1. during the search -------------------------------------------------------
    if wait_for(m, 'roll endpoint', 120) is None:
        print('FAIL: homing never started an endpoint search')
        return 1
    print('search under way; commanding a mount pitch target of %.1f deg' % TARGET_DEG)

    for _ in range(6):
        send_mount_target(m, TARGET_DEG)
        time.sleep(0.4)

    # the search must still be running and must still reach a sane travel
    travel = wait_for(m, 'roll travel', 180)
    print('roll travel line: %s' % travel)
    if travel is None:
        failures.append('roll never completed its travel measurement')
    else:
        got = re.search(r'travel ([0-9.]+) deg, mid ([-0-9.]+)', travel)
        if got is None:
            failures.append('could not parse the travel line')
        else:
            span, mid = float(got.group(1)), float(got.group(2))
            if abs(span - 62.0) > 2.0:
                failures.append('a mount target corrupted the measured travel: %.1f' % span)
            if abs(mid) > 2.0:
                failures.append('a mount target corrupted the midpoint: %.1f' % mid)

    pitch_travel = wait_for(m, 'pitch travel', 180)
    print('pitch travel line: %s' % pitch_travel)
    if pitch_travel is None:
        failures.append('pitch never completed its travel measurement')
    else:
        got = re.search(r'travel ([0-9.]+) deg, mid ([-0-9.]+)', pitch_travel)
        if got is not None and abs(float(got.group(1)) - 62.0) > 2.0:
            failures.append('a mount target corrupted pitch travel: %s' % got.group(1))

    # ---- 2. after the handback ------------------------------------------------------
    if wait_for(m, 'ALIGN -> RUN', 240) is None:
        failures.append('never reached RUN')
        print('RESULT: FAIL')
        return 1
    time.sleep(3.0)

    before = ask_axes(gimbal_fifo, log_path, 'pitch')
    print('at RUN entry, pitch sits at %s (the target sent DURING the search, held back'
          ' from it and applied only at handback)' % before)
    if before is None:
        failures.append('no axis report available after RUN')
    elif abs(before - TARGET_DEG) > 2.0:
        failures.append('the target standing at handback was not applied: %.2f, wanted %.1f'
                        % (before, TARGET_DEG))

    # now a DIFFERENT angle, so the move itself is what is measured
    for _ in range(8):
        send_mount_target(m, SECOND_DEG)
        time.sleep(0.4)
    time.sleep(6.0)
    after = ask_axes(gimbal_fifo, log_path, 'pitch')
    print('then a fresh target of %.1f deg: %s -> %s' % (SECOND_DEG, before, after))

    if after is None:
        failures.append('no axis report available after the second target')
    elif abs(after - SECOND_DEG) > 2.0:
        failures.append('a fresh mount target did not reach the motors: %.2f, wanted %.1f'
                        % (after, SECOND_DEG))

    for f in failures:
        print('FAIL: %s' % f)
    print('RESULT: %s' % ('FAIL' if failures else 'PASS'))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
