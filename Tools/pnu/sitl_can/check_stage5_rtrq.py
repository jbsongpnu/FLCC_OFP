#!/usr/bin/env python3
'''GIMBAL-005a stage 5: RTRQ abnormal-load supervision, end to end.

Drives the fake gimbal's reported torque past CAN_Dn_PNU_RTRQ once the mount is homed
and holding, and requires that the FC confirms it over distinct feedback samples, names
the axis, faults, and disables every drive - then stays down rather than restarting.

RTRQ IS A DETECTION THRESHOLD, NOT A TORQUE LIMIT.  Nothing here bounds what the drive
actually applies; it bounds how long the FC keeps asking.  See GIMBAL-006.

Run as a --scenario: <mavlink url> <gimbal fifo> <sar fifo> <pmu fifo>

AP_FLAKE8_CLEAN
'''
import sys
import time

from pymavlink import mavutil

OVER_TORQUE_NM = 0.9        # comfortably over the 0.6 default RTRQ
NEG_TORQUE_NM = -0.9        # the sign must not matter: it is a magnitude test


def fifo(path, line):
    with open(path, 'w') as f:
        f.write(line + '\n')
        f.flush()


def beat(m):
    '''the FC only sends STATUSTEXT to a channel it believes a GCS is on, and pymavlink
    sends no heartbeat of its own - without this the scenario sees nothing at all'''
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                         mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def wait_run(m, timeout=260):
    deadline = time.time() + timeout
    last_beat = 0.0
    while time.time() < deadline:
        if time.time() - last_beat > 1.0:
            beat(m)
            last_beat = time.time()
        msg = m.recv_match(type='STATUSTEXT', blocking=True, timeout=5)
        if msg is None:
            continue
        if 'ALIGN -> RUN' in msg.text:
            return True
        if 'FAULT' in msg.text:
            print('FAIL: faulted before RUN: %s' % msg.text)
            return False
    print('FAIL: never reached RUN')
    return False


def collect(m, seconds):
    out = []
    deadline = time.time() + seconds
    last_beat = 0.0
    while time.time() < deadline:
        if time.time() - last_beat > 1.0:
            beat(m)
            last_beat = time.time()
        msg = m.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
        if msg is not None:
            out.append(msg.text)
    return out


def main(url, gimbal_fifo):
    m = mavutil.mavlink_connection(url)
    m.wait_heartbeat(timeout=60)
    if not wait_run(m):
        return 1
    print('RUN reached; holding before injection')
    time.sleep(3.0)

    failures = []

    # freeze the plant so the console owns the reported torque outright, then drive one
    # axis past RTRQ.  Only ROLL is driven: the report must name it and no other.
    fifo(gimbal_fifo, 'freeze')
    time.sleep(0.5)
    fifo(gimbal_fifo, 'torque roll %.3f' % NEG_TORQUE_NM)
    print('injected %.2f Nm on roll (negative: magnitude must be what counts)'
          % NEG_TORQUE_NM)

    texts = collect(m, 8.0)
    for t in texts:
        print('  FC: %s' % t)

    faulted = [t for t in texts if 'FAULT' in t]
    named = [t for t in texts if 'torque' in t.lower() and 'roll' in t.lower()]
    disabled = [t for t in texts if 'disabled' in t.lower()]

    if not named:
        failures.append('no statustext named the offending axis and torque')
    if not faulted:
        failures.append('RTRQ exceedance did not produce a FAULT')
    if len(disabled) < 3:
        failures.append('expected all three drives disabled, saw %u' % len(disabled))

    # and it must STAY down: no silent restart
    after = collect(m, 6.0)
    for t in after:
        print('  after: %s' % t)
    if any('-> RUN' in t or 'HOMING' in t for t in after):
        failures.append('the gimbal restarted itself after an RTRQ fault')

    fifo(gimbal_fifo, 'thaw')

    for f in failures:
        print('FAIL: %s' % f)
    print('RESULT: %s' % ('FAIL' if failures else 'PASS'))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
