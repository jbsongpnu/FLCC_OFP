#!/usr/bin/env python3
'''GIMBAL-012: the RUN soft limit is measured, and an unassigned RC axis means zero.

Two faults, from the 2026-12-18 Homing02 flight, verified here against the fake drives:

  F2  MNT1_DEFLT_MODE 3 with no RC channel assigned fed mid-stick into
      (in + 1) * 0.5 * (max - min) + min, which is the MIDPOINT OF THE RANGE.  With the
      ArduPilot default pitch range of -90/+30 that is -30 deg, and the mount ramped
      there at SLEW and held.  Roll and yaw sat still only because their ranges were
      symmetric.
  F1  the clamp used the NOMINAL MPIT of 30 while the axis had measured 29.63 of
      half-travel, so RUN was free to command 0.37 deg past the stop.

Which case to run comes from G012_CASE, which takes a COMMA-SEPARATED LIST.  Homing is
about 190 s of a 200 s single-case run, so running several cases behind one homing
sequence is most of what the fast profile saves - see Tools/pnu/sitl_can/profiles.sh and
ISSUES.md A34.  Cases needing a @RebootRequired parameter (E, which sets MPIT) or that
invalidate the homing origin still want a boot of their own.

Run as a --scenario:
    <mavlink url> <gimbal fifo> <sar fifo> <pmu fifo>

AP_FLAKE8_CLEAN
'''
import os
import re
import sys
import threading
import time

from pymavlink import mavutil

SETTLE_S = 6.0          # slew at 2 deg/s plus the ~2 Hz trim refresh

# AUX_FUNC, RC_Channel.h
MOUNT1_PITCH = 213


def beat(m):
    '''the FC sends STATUSTEXT only to a channel it believes a GCS is on'''
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                         mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def wait_run(m, timeout=300):
    deadline = time.time() + timeout
    last_beat = 0.0
    limits = {}
    travel = {}
    while time.time() < deadline:
        if time.time() - last_beat > 1.0:
            beat(m)
            last_beat = time.time()
        msg = m.recv_match(type='STATUSTEXT', blocking=True, timeout=5)
        if msg is None:
            continue
        text = msg.text
        hit = re.search(r'(\w+) travel ([0-9.]+) deg, mid', text)
        if hit:
            travel[hit.group(1)] = float(hit.group(2))
        hit = re.search(r'(\w+) homed, run limit \+-([0-9.]+)', text)
        if hit:
            limits[hit.group(1)] = float(hit.group(2))
            print('    latched %s' % text)
        if 'ALIGN -> RUN' in text:
            return limits, travel
        if 'HOMING -> FAULT' in text or 'no run limit' in text:
            print('FAIL: %s' % text)
            return None, None
    print('FAIL: never reached RUN within %us' % timeout)
    return None, None


def set_param(m, name, value):
    m.mav.param_set_send(m.target_system, m.target_component, name.encode(),
                         float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.4)


def get_param(m, name, timeout=5.0):
    """Read a parameter, so an expectation can be DERIVED rather than assumed.

    The first version of case F assumed an RC range of 1100-1900 and asserted full
    deflection.  SITL calibrates 1000-2000, so a 1900 override is 0.8 of the stick and the
    mount correctly went to 20 deg, not 25.  The firmware was right and the test was wrong,
    so the stick fraction is now computed from the actual calibration.
    """
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg is not None and msg.param_id.strip('\x00') == name:
            return float(msg.param_value)
    return None


def ask_axis(gimbal_fifo, log_path, axis_name):
    '''the angle the fake drive is holding, in the frame the FC works in.

    REPORTED, not mech.  "mech" is the true mechanical angle; "reported" is what the drive
    sends back after the homing re-zero moved its origin to the measured midpoint, and
    that is the frame every limit here is expressed in.  They differ by the midpoint, which
    on real hardware was 3.863 deg for pitch.
    '''
    # RETRIED, because one slow answer is not a measurement.  A single 1.5 s wait made a
    # busy fake read as None, and None propagates into check() as a FAIL that looks like a
    # firmware verdict.  A read that cannot be taken is a TIMEOUT and has to be
    # distinguishable from a reading that came back wrong.
    for attempt in range(3):
        before = os.path.getsize(log_path) if os.path.exists(log_path) else 0
        try:
            with open(gimbal_fifo, 'w') as f:
                f.write('axes\n')
                f.flush()
        except OSError as exc:
            print('    ask_axis(%s): fifo write failed, %s' % (axis_name, exc))
            time.sleep(1.0)
            continue
        time.sleep(1.5 + attempt)
        with open(log_path) as f:
            f.seek(before)
            for line in f:
                hit = re.search(axis_name + r'\s+id \d+\s+\S+\s+mech\s+[-+0-9.]+\s+deg'
                                r'\s+reported\s+([-+0-9.]+)', line)
                if hit:
                    return float(hit.group(1))
        print('    ask_axis(%s): no answer, attempt %d of 3' % (axis_name, attempt + 1))
    return None


class RCHolder(object):
    """Keeps an RC override alive.

    RC_CHANNELS_OVERRIDE EXPIRES - RC_OVRD_TIME, about 3 s - so a burst of them followed
    by a measurement measures the axis on its way BACK to the un-overridden target, not
    the target under test.  This holds the stick down until told to stop.
    """

    def __init__(self, m, values):
        self.m = m
        self.values = values
        self.running = True
        self.thread = threading.Thread(target=self._pump)
        self.thread.daemon = True
        self.thread.start()

    def _pump(self):
        while self.running:
            try:
                self.m.mav.rc_channels_override_send(self.m.target_system,
                                                     self.m.target_component,
                                                     *self.values)
            except Exception:          # the link closing under us is not a failure
                return
            time.sleep(0.2)

    def stop(self):
        self.running = False
        self.thread.join(timeout=2.0)


def check(name, got, want, tol, note=''):
    # TIMEOUT is not FAIL.  Both stop the run, but one says the firmware gave a wrong
    # answer and the other says the harness never got one, and reading the second as the
    # first sends you looking for a bug in the wrong place.
    if got is None:
        print('    %-26s NO READING - the drive never answered, this is a harness '
              'TIMEOUT and not a firmware verdict' % name)
        return False
    ok = abs(got - want) <= tol
    print('    %-26s got %8.3f want %7.2f +-%.2f  %s%s'
          % (name, got, want, tol,
             'PASS' if ok else 'FAIL', (' : ' + note) if note else ''))
    return ok


def run_case(case, m, gimbal_fifo, log_path, limits, travel):
    """One case, against a mount that is already homed and in RUN."""
    ok = True

    if case == 'A':
        # the 2026-12-18 configuration: pitch range -90/+30, no RC channel assigned.
        # Pre-fix the mount ramped to motor +30.  The target must now be zero.
        pitch = ask_axis(gimbal_fifo, log_path, 'pitch')
        ok &= check('A pitch, asym range', pitch, 0.0, 1.0,
                    'mid-stick would be -30 mount, +30 motor')
        ok &= check('A roll', ask_axis(gimbal_fifo, log_path, 'roll'), 0.0, 1.0)
        ok &= check('A yaw', ask_axis(gimbal_fifo, log_path, 'yaw'), 0.0, 1.0)

    elif case == 'B':
        for axis in ('roll', 'pitch', 'yaw'):
            ok &= check('B %s at midpoint' % axis,
                        ask_axis(gimbal_fifo, log_path, axis), 0.0, 1.0)

    elif case == 'C':
        # AHRS_TRIM rotates the reported attitude by a known amount, which is the
        # cleanest way to hand the stabiliser a non-zero lean without flying.
        set_param(m, 'AHRS_TRIM_Y', 0.1)        # +5.73 deg of pitch
        time.sleep(SETTLE_S)
        pitch = ask_axis(gimbal_fifo, log_path, 'pitch')
        # AHRS_TRIM_Y = +0.1 makes the AHRS REPORT the aircraft pitched DOWN 5.73 deg
        # (reported = actual - trim).  The earth-frame target is 0, so the mount subtracts
        # that lean - bf = 0 - (-5.73) = +5.73, rotating AGAINST the believed lean - and
        # DPIT = 1 reverses it into the motor frame, which is what ask_axis() reads.
        ok &= check('C pitch opposes lean', pitch, -5.73, 1.5,
                    'mount bf +5.73 against a -5.73 lean, motor -5.73 via DPIT')
        set_param(m, 'AHRS_TRIM_Y', 0.0)

    elif case == 'D':
        # MAVLink angle targeting, which is case H, then a target far beyond every limit
        set_param(m, 'MNT1_DEFLT_MODE', 2)
        time.sleep(2.0)
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                                -10.0, 0, 0, 0, 0, 0,
                                mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
        time.sleep(SETTLE_S + 4.0)
        ok &= check('H mavlink -10 deg', ask_axis(gimbal_fifo, log_path, 'pitch'),
                    10.0, 1.5, 'ordinary targeting still works')

        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                                -80.0, 0, 0, 0, 0, 0,
                                mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
        time.sleep(SETTLE_S + 8.0)
        want = limits.get('pitch', 24.63)
        ok &= check('D pitch beyond everything', ask_axis(gimbal_fifo, log_path, 'pitch'),
                    want, 0.6, 'past MNT1_PITCH_MIN and past MPIT')

    elif case == 'E':
        # the fake's pitch travel is narrower than nominal, so the MEASURED side wins
        # MPIT is 22 here and the fake's pitch stops are narrower, so the MEASURED side
        # must win.  The number is not hard-coded: the fake models a COMPLIANT stop, so
        # the axis settles past its nominal limit by |tau|/stiffness and the FC measures
        # that deflected position.  What is asserted is the rule, from the travel the
        # firmware itself reported.
        measured_half = travel.get('pitch', 0.0) * 0.5
        nominal_would_be = 22.0 - 5.0
        print('    pitch travel %.2f, half %.2f, nominal would give %.2f'
              % (travel.get('pitch', 0.0), measured_half, nominal_would_be))
        ok &= check('E pitch limit measured', limits.get('pitch'),
                    measured_half - 5.0, 0.1, 'measured_half - MARG')
        got = limits.get('pitch')
        strictly_tighter = (got is not None) and (got < nominal_would_be - 0.5)
        print('    %-26s %s : measured %.2f beats nominal %.2f'
              % ('E measured beats nominal', 'PASS' if strictly_tighter else 'FAIL',
                 got if got is not None else -1.0, nominal_would_be))
        ok &= strictly_tighter
        set_param(m, 'MNT1_DEFLT_MODE', 2)
        time.sleep(2.0)
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                                -25.0, 0, 0, 0, 0, 0,
                                mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
        time.sleep(SETTLE_S + 6.0)
        ok &= check('E pitch held inside', ask_axis(gimbal_fifo, log_path, 'pitch'),
                    limits.get('pitch', 15.0), 0.6)

    elif case == 'F':
        # pitch gets a real channel; roll and yaw keep none
        set_param(m, 'RC6_OPTION', MOUNT1_PITCH)
        time.sleep(1.0)
        # full stick, held.  MNT1_PITCH_MAX is 25 and SLEW is 2 deg/s, so the axis needs
        # about 13 s to get there - well past the override timeout.
        pwm = 1900
        rc_trim = get_param(m, 'RC6_TRIM') or 1500.0
        rc_max = get_param(m, 'RC6_MAX') or 2000.0
        norm = (pwm - rc_trim) / max(1.0, (rc_max - rc_trim))
        ang_min = get_param(m, 'MNT1_PITCH_MIN') or -25.0
        ang_max = get_param(m, 'MNT1_PITCH_MAX') or 25.0
        commanded = (norm + 1.0) * 0.5 * (ang_max - ang_min) + ang_min
        print('    RC6 trim %.0f max %.0f, pwm %d -> norm %.2f -> %.2f deg'
              % (rc_trim, rc_max, pwm, norm, commanded))
        holder = RCHolder(m, (0, 0, 0, 0, 0, pwm, 0, 0))
        time.sleep(22.0)
        want = -min(commanded, limits.get('pitch', 24.63))
        pitch = ask_axis(gimbal_fifo, log_path, 'pitch')
        roll = ask_axis(gimbal_fifo, log_path, 'roll')
        yaw = ask_axis(gimbal_fifo, log_path, 'yaw')
        holder.stop()
        ok &= check('F pitch follows RC', pitch, want, 1.0,
                    'full stick to MNT1_PITCH_MAX, then the soft limit')
        ok &= check('F roll still zero', roll, 0.0, 1.0,
                    'an unassigned axis is unaffected by an assigned one')
        ok &= check('F yaw still zero', yaw, 0.0, 1.0)

    elif case == 'G':
        set_param(m, 'CAN_D1_PNU_TRPT', 10.0)
        time.sleep(SETTLE_S + 4.0)
        ok &= check('G trim applied once', ask_axis(gimbal_fifo, log_path, 'pitch'),
                    -10.0, 1.0, 'motor = dir * (0 + trim), DPIT 1')
        set_param(m, 'CAN_D1_PNU_TRPT', 30.0)
        time.sleep(SETTLE_S + 10.0)
        want = -limits.get('pitch', 24.63)
        ok &= check('G big trim soft limited', ask_axis(gimbal_fifo, log_path, 'pitch'),
                    want, 0.6, 'the clamp is after the trim')
        set_param(m, 'CAN_D1_PNU_TRPT', 0.0)

    else:
        # AN UNKNOWN CASE MUST NOT PASS.  Before this guard the chain simply fell through
        # and returned ok=True, so G012_CASE=H - whose assertions actually live inside case
        # D - reported PASS having run nothing at all.  A test that passes without
        # executing is worse than one that fails.
        print('    UNKNOWN CASE %r - nothing was run' % case)
        return False

    return ok


def reset_between(m, gimbal_fifo, log_path):
    """Put the vehicle back to the commissioning baseline between cases, and CHECK IT GOT
    THERE.

    The first version of this reset restored parameters and slept.  It was not enough and
    the batch said so: case D leaves the mount in MNT1_DEFLT_MODE 2 holding a MAVLink
    target of -80 deg, clamped to the measured limit, and neither the mode nor the target
    is a parameter.  Case G then measured that leftover plus its own trim - 24.63 - 10,
    about 14.93 - and reported a trim fault that was nothing of the kind.

    So the MODE and the TARGET are restored too, and then the axes are WAITED FOR rather
    than assumed: a fixed sleep is a guess about slew rate and starting position, and at
    SLEW 2 deg/s a case that starts 25 deg away from where it thinks it starts has already
    lost.  Sharing one boot is only cheaper if the state between cases is actually clean.
    """
    for name, value in (('MNT1_PITCH_MIN', -25.0), ('MNT1_PITCH_MAX', 25.0),
                        ('MNT1_ROLL_MIN', -25.0), ('MNT1_ROLL_MAX', 25.0),
                        ('MNT1_YAW_MIN', -15.0), ('MNT1_YAW_MAX', 15.0),
                        ('AHRS_TRIM_X', 0.0), ('AHRS_TRIM_Y', 0.0),
                        ('CAN_D1_PNU_TRRL', 0.0), ('CAN_D1_PNU_TRPT', 0.0),
                        ('CAN_D1_PNU_TRYW', 0.0),
                        ('RC6_OPTION', 0), ('RC7_OPTION', 0), ('RC8_OPTION', 0),
                        ('MNT1_DEFLT_MODE', 3)):
        set_param(m, name, value)

    # Back to RC targeting with nothing assigned, which under GIMBAL-012 F2 is a zero
    # target - and send a zero MAVLink angle first so nothing is left latched.
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                            0, 0, 0, 0, 0, 0,
                            mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)
    time.sleep(1.0)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                            0, 0, 0, 0, 0, 0,
                            mavutil.mavlink.MAV_MOUNT_MODE_RC_TARGETING)

    # release the override, and outlast RC_OVRD_TIME so it cannot come back
    m.mav.rc_channels_override_send(m.target_system, m.target_component,
                                    0, 0, 0, 0, 0, 0, 0, 0)
    time.sleep(4.0)
    return wait_zero(gimbal_fifo, log_path)


def wait_zero(gimbal_fifo, log_path, tol=0.5, timeout=60.0):
    """Wait until all three axes are back at the midpoint, or say that they are not."""
    deadline = time.time() + timeout
    worst = None
    while time.time() < deadline:
        vals = {a: ask_axis(gimbal_fifo, log_path, a)
                for a in ('roll', 'pitch', 'yaw')}
        worst = max(vals.items(), key=lambda kv: abs(kv[1] if kv[1] is not None else 99))
        if all((v is not None) and (abs(v) <= tol) for v in vals.values()):
            print('    reset: axes at zero %s' % {k: round(v, 3) for k, v in vals.items()})
            return True
    print('    RESET FAILED: %s still at %s - the next case would measure this, not itself'
          % (worst[0], worst[1]))
    return False


def run_cases(spec, m, gimbal_fifo, log_path, limits, travel):
    names = [c.strip() for c in spec.split(',') if c.strip()]
    failed = []
    for i, name in enumerate(names):
        if i > 0:
            print('--- reset before case %s ---' % name)
            if not reset_between(m, gimbal_fifo, log_path):
                # Do not run a case on dirty state and report its verdict as if it meant
                # something.  Fail the reset, by name, and stop.
                failed.append('%s(reset)' % name)
                break
        if not run_case(name, m, gimbal_fifo, log_path, limits, travel):
            failed.append(name)
        print('case %s: %s' % (name, 'FAIL' if name in failed else 'PASS'))
    print('cases %s: %s' % (spec, 'FAIL %s' % failed if failed else 'ALL PASS'))
    return 1 if failed else 0


def main(url, gimbal_fifo):
    # ONE BOOT, SEVERAL CASES.  G012_CASE takes a comma-separated list, and the homing
    # sequence in front of it - 190 s of the 200 s a single-case run costs - is paid once
    # for all of them.  Cases that need a reboot-required parameter, or that invalidate the
    # homing origin, still get a boot of their own; profiles.sh decides which is which.
    case = os.environ.get('G012_CASE', 'B')
    log_path = os.path.join(os.path.dirname(gimbal_fifo), 'gimbal.log')
    m = mavutil.mavlink_connection(url)
    m.wait_heartbeat(timeout=60)
    print('case %s: waiting for homing' % case)

    limits, travel = wait_run(m)
    if limits is None:
        return 1
    print('case %s: RUN, measured limits %s' % (case, limits))
    time.sleep(SETTLE_S)

    return run_cases(case, m, gimbal_fifo, log_path, limits, travel)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], sys.argv[2]))
