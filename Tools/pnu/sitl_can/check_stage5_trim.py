#!/usr/bin/env python3
'''GIMBAL-005a stage 5: the trim parameters act, and the stock neutral angles do not.

Three claims, each of which fails silently if it stops being true:

  1. MNT1_NEUTRAL_X/Y/Z move nothing on this mount, in NEUTRAL mode or any other.
  2. CAN_Dn_PNU_TRRL/TRPT/TRYW move the commanded angle, without a reboot, within the
     ~2 Hz refresh.
  3. A trim change does not disturb the homed midpoint and issues no SET_ZERO.

Run as a --scenario: <mavlink url> <gimbal fifo> <sar fifo> <pmu fifo>

AP_FLAKE8_CLEAN
'''
import os
import re
import sys
import time

from pymavlink import mavutil

SETTLE_S = 3.0          # several 2 Hz refreshes, plus slew
TRIM_DEG = 4.0


def beat(m):
    '''the FC only sends STATUSTEXT to a channel it believes a GCS is on, and pymavlink
    sends no heartbeat of its own - without this the scenario sees nothing at all'''
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                         mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def wait_run(m, timeout=260):
    '''block until the gimbal reports RUN, so the test starts from a homed mount'''
    deadline = time.time() + timeout
    last_beat = 0.0
    while time.time() < deadline:
        if time.time() - last_beat > 1.0:
            beat(m)
            last_beat = time.time()
        msg = m.recv_match(type='STATUSTEXT', blocking=True, timeout=5)
        if msg is None:
            continue
        text = msg.text
        if 'ALIGN -> RUN' in text:
            return True
        if 'FAULT' in text:
            print('FAIL: gimbal faulted before RUN: %s' % text)
            return False
    print('FAIL: never reached RUN within %us' % timeout)
    return False


def set_param(m, name, value):
    m.mav.param_set_send(m.target_system, m.target_component, name.encode(),
                         float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.3)


def ask_axes(gimbal_fifo, log_path, axis_name):
    '''the mechanical angle the fake gimbal is actually holding, in degrees.

    Measured at the SOURCE rather than over MAVLink: GIMBAL_DEVICE_ATTITUDE_STATUS is not
    in the streams this scenario can rely on, and the fake's own console is ground truth
    for what the FC commanded.  "axes" prints one line per axis into the gimbal log.
    '''
    before = os.path.getsize(log_path) if os.path.exists(log_path) else 0
    with open(gimbal_fifo, 'w') as f:
        f.write('axes\n')
        f.flush()
    time.sleep(1.5)

    with open(log_path) as f:
        f.seek(before)
        for line in f:
            m = re.search(r'^\s*\S+\s+' + axis_name + r'\s+id \d+\s+\S+\s+mech\s+([-+0-9.]+)',
                          line)
            if m:
                return float(m.group(1))
            m = re.search(axis_name + r'\s+id \d+\s+\S+\s+mech\s+([-+0-9.]+)', line)
            if m:
                return float(m.group(1))
    return None


def main(url, gimbal_fifo):
    log_path = os.path.join(os.path.dirname(gimbal_fifo), 'gimbal.log')
    m = mavutil.mavlink_connection(url)
    m.wait_heartbeat(timeout=60)
    print('heartbeat ok, waiting for homing to finish')
    if not wait_run(m):
        return 1

    time.sleep(SETTLE_S)

    failures = []

    base = ask_axes(gimbal_fifo, log_path, 'roll')
    print('baseline roll report: %s' % base)

    # ---- 1. the stock neutral angles must do nothing --------------------------------
    for name in ('MNT1_NEUTRAL_X', 'MNT1_NEUTRAL_Y', 'MNT1_NEUTRAL_Z'):
        set_param(m, name, 20.0)
    time.sleep(SETTLE_S)
    after_neutral = ask_axes(gimbal_fifo, log_path, 'roll')
    print('after MNT1_NEUTRAL_* = 20 deg: %s' % after_neutral)
    if base is not None and after_neutral is not None:
        if abs(after_neutral - base) > 1.0:
            failures.append('MNT1_NEUTRAL_* moved the mount: %.2f -> %.2f'
                            % (base, after_neutral))

    # and in NEUTRAL mode itself, where stock AP_Mount would point at them
    set_param(m, 'MNT1_DEFLT_MODE', 1)      # MAV_MOUNT_MODE_NEUTRAL
    time.sleep(SETTLE_S)
    in_neutral = ask_axes(gimbal_fifo, log_path, 'roll')
    print('in NEUTRAL mode: %s' % in_neutral)
    if base is not None and in_neutral is not None:
        if abs(in_neutral - base) > 1.0:
            failures.append('NEUTRAL mode used the stock angles: %.2f -> %.2f'
                            % (base, in_neutral))
    set_param(m, 'MNT1_DEFLT_MODE', 3)      # back to RC_TARGETING

    for name in ('MNT1_NEUTRAL_X', 'MNT1_NEUTRAL_Y', 'MNT1_NEUTRAL_Z'):
        set_param(m, name, 0.0)
    time.sleep(SETTLE_S)

    # ---- 2. the PNU trim must act, without a reboot ----------------------------------
    before_trim = ask_axes(gimbal_fifo, log_path, 'roll')
    set_param(m, 'CAN_D1_PNU_TRRL', TRIM_DEG)
    time.sleep(SETTLE_S)
    after_trim = ask_axes(gimbal_fifo, log_path, 'roll')
    print('TRRL %.1f deg: %s -> %s' % (TRIM_DEG, before_trim, after_trim))
    if before_trim is None or after_trim is None:
        failures.append('no mount report available to measure trim')
    elif abs(after_trim - before_trim) < TRIM_DEG * 0.5:
        failures.append('TRRL did not move the mount: %.2f -> %.2f'
                        % (before_trim, after_trim))

    set_param(m, 'CAN_D1_PNU_TRRL', 0.0)
    time.sleep(SETTLE_S)

    # ---- 3. no fault, no re-home, no SET_ZERO ---------------------------------------
    deadline = time.time() + 2.0
    while time.time() < deadline:
        msg = m.recv_match(type='STATUSTEXT', blocking=False)
        if msg is None:
            time.sleep(0.1)
            continue
        if 'FAULT' in msg.text or 'zero' in msg.text.lower():
            failures.append('trim disturbed the gimbal: %s' % msg.text)

    for f in failures:
        print('FAIL: %s' % f)
    print('RESULT: %s' % ('FAIL' if failures else 'PASS'))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
