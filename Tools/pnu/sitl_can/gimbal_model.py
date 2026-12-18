#!/usr/bin/env python3
'''
PNU : a three-axis gimbal as a KINEMATIC model with compliant hard stops.

WHAT THIS MODEL IS, AND WHAT IT DELIBERATELY IS NOT.

The fake PMU carries a real engine model because an engine has physics the project knows:
a choke, a starter, an RPM curve, a generator.  A gimbal motor does not come with that.
The GLII manual gives no inertia, no friction, no thermal coefficients and no current
model, and PNUGimbal_CAN_Protocol_Type_CubeMars.md sec 9 keeps saying the same thing -
measure it, do not invent it.  So this model covers EXACTLY what the Appendix 1 homing
sequence needs in order to be exercised, and no more:

  - where each axis is, and how fast it is moving
  - where its mechanical stops are, and what happens when it is pushed into one
  - the encoder zero, and what the set-zero command does to it
  - which status code the motor is reporting

Temperatures, currents and fault conditions are NOT simulated.  They are set from the
console, because a fault that fires on invented physics teaches the wrong lesson.

AND AN AXIS CAN BE FROZEN, which turns the console into the whole physics.  A frozen axis
keeps whatever position, velocity and torque were scripted into it, answers commands and
reports feedback as usual, and never integrates.  That exists because the FC logic worth
testing - a stall that is only a stall when torque backs it up, a torque window that must
reject an isolated spike, a contact timer that must expire - is logic about a SEQUENCE OF
SAMPLES, and deriving that sequence from a motion model means testing the model.  Freeze
the axis and state the sequence instead.

THE MOTION LAW.  MIT mode's conceptual impedance law is

    tau = kp * (p_des - p) + kd * (v_des - v) + t_ff

(sec 4.3, itself labelled an interpretation).  A massless joint settles where tau is
zero, which gives the velocity this model follows:

    v_target = v_des + (kp / kd) * (p_des - p)          for kd > 0

That is KINEMATICS, not dynamics: there is no mass, so there is no overshoot, no settling
time and no torque ripple, and the fake must not be read as evidence about any of them.
It is enough for homing, whose endpoint detection is "the angle stopped changing while
motion was still commanded" - Appendix 1 item 4, angle only.

THE STOPS ARE COMPLIANT, and that is the point.  A real heavy SAR payload gives a little
when a motor leans on its stop, and the README already warns that stop compliance may
consume most of CAN_Dn_PNU_HTOL.  A rigid stop would make homing look easier in SITL than
it will be on the bench and would leave PNU_HRTOL untested.  The deflection is

    deflection = clamp(|tau|, 0, t_max) / stop_stiffness

and stop_stiffness is a KNOB FOR TESTING, not a measurement - nobody has measured this
mount.  Lower it until homing fails, which is the useful experiment.

AP_FLAKE8_CLEAN
'''

import math

import gimbal_frames as icd

AXIS_NAMES = ('roll', 'pitch', 'yaw')

# Appendix 1 item 3, and also the CAN_Dn_PNU_MRLL/MPIT/MYAW defaults: the MECHANICAL
# limits, as a symmetric half-range in degrees.  Appendix 1 item 7's operating limits
# (25/25/15) are the driver's business, not the motor's, and are not modelled here.
DEFAULT_TRAVEL_DEG = (30.0, 30.0, 20.0)

# roll, pitch, yaw - the CAN_Dn_PNU_ROLID/PITID/YAWID defaults.  The FC addresses a
# motor by the id written into it with the vendor PC utility, so a fake that assumed
# a different allocation would drive the wrong axis and look plausible doing it.
DEFAULT_MOTOR_IDS = (3, 2, 1)

# N.m/rad.  See the header: a knob, not a measurement.  At the homing defaults
# (HKD 0.5, HVEL 10 deg/s) the stall torque is about 0.087 N.m, so this gives roughly a
# quarter of a degree of deflection - visible, and half of PNU_HRTOL's default.
DEFAULT_STOP_STIFFNESS = 20.0

# N.m reported by a NON-MIT axis leaning on a stop.  In MIT the fake can derive the stall
# torque from the command, because the host sets kd and v and sec 4.3 gives the law.  In
# position/velocity and velocity modes it cannot: sec 5 says the cascaded loops' torque is
# not host-visible at all, so there is nothing in the frame to derive it from.
#
# This value is therefore A SIMULATOR ABSTRACTION, not a model of a CubeMars drive.  It is
# NOT the drive's output limit, NOT TMAX and NOT a measurement of anything - see GIMBAL-006,
# where the real limit is a commissioning value the FC has no readback for.  Nothing
# observed here is evidence about what a real motor produces at a stop.
#
# The default is chosen to sit near the MIT path's 0.087 N.m at the shipped homing
# defaults, so that changing CAN_Dn_PNU_MODE does not silently change how hard the fake
# leans on its stops.  Set it deliberately when testing a torque threshold,
# or script the torque directly and freeze the axis.
DEFAULT_STALL_TORQUE_NM = 0.1


class Axis(object):
    def __init__(self, name, motor_id, travel_deg, limits, stop_stiffness,
                 stall_torque_nm=DEFAULT_STALL_TORQUE_NM):
        self.name = name
        self.motor_id = motor_id
        self.limits = limits
        self.stop_stiffness = stop_stiffness
        self.stall_torque_nm = stall_torque_nm

        # scripted mode: step() does nothing and the console owns the reported state
        self.frozen = False

        if isinstance(travel_deg, tuple):
            low_deg, high_deg = travel_deg
        else:
            low_deg, high_deg = -travel_deg, travel_deg
        self.stop_low = math.radians(low_deg)
        self.stop_high = math.radians(high_deg)

        # true mechanical angle, zero at the mechanical centre of the modelled travel
        self.pos_rad = 0.0
        # the encoder's zero reference.  Reported position is pos_rad - zero_rad, which
        # is why a motor that has never been homed reports an angle with no physical
        # meaning - the whole reason Appendix 1 exists.
        self.zero_rad = 0.0
        self.vel_rads = 0.0
        self.torque_nm = 0.0

        # sec 1 : "Motor is enabled at power-up per manual."
        self.enabled = True
        self.status = icd.STATUS_ENABLED
        self.driver_temp_c = 35
        self.motor_temp_c = 30

        self.cmd = None             # last decoded command, for reporting
        self.cmd_count = 0
        self.fb_count = 0

        # ---- GIMBAL-001 A19 : post-zero reporting bias.  OPT-IN, OFF BY DEFAULT. -----
        # Exists so the GZRO confirmation window can be exercised in SITL.  set_zero()
        # otherwise makes the reported angle exactly 0 on the very next frame, which means
        # the window never has to wait and the out-of-tolerance branches never run.
        #
        # THE BIAS IS APPLIED ON THE WIRE ONLY, in reported_tx_rad(), never in
        # reported_rad().  The control loop keeps reading the true value, so turning this
        # on does not make the simulated shaft chase the bias - it simulates a drive that
        # REPORTS something other than where it is, not one that moves.
        #
        # With all three left at their defaults reported_tx_rad() == reported_rad() and
        # nothing anywhere behaves differently.
        self.zero_bias_rad = 0.0        # reported extra, for the first N frames after zero
        self.zero_bias_frames = 0       # N.  0 disables the first-phase bias entirely
        self.post_zero_bias_rad = 0.0   # reported extra, from frame N onwards
        self._zero_fb_mark = None       # fb_count when set_zero() ran; None = never zeroed
        self.at_stop = None         # 'low', 'high' or None

        # ---- A30 : THE REVERSAL DELAY.  OPT-IN, OFF BY DEFAULT. -----------------------
        # Reproduces what three GL60 II drives did on 2026-12-18 and nothing more: told to
        # reverse away from a stop they had been pushing into, they stayed within 0.05 deg
        # of it for at least a second while reported torque fell from 0.110 to 0.042 N.m.
        #
        # THIS IS NOT A MODEL OF THE DRIVE.  There is still no position loop, no velocity
        # PI and no integrator in this file - see impedance_torque().  Why the real drive
        # behaves this way is unknown and unmeasured; this reproduces the OBSERVATION so
        # the FC's endpoint logic can be tested against it, and a run here is evidence
        # about the FC only.
        self.reversal_stick_s = 0.0     # how long to hold.  0 disables it entirely
        self.reversal_stick_forever = False   # a jam: never let go
        # 'decay' as observed, or 'hold' for a contact that never releases
        self.reversal_torque_mode = 'decay'
        self.reversal_decay_s = 1.0     # 0.110 -> 0.042 in 1.0 s is a 1.04 s time constant
        self._push_sign = 0             # +1/-1 while leaning into a stop, 0 otherwise
        self._stick_left_s = 0.0
        self._stick_elapsed_s = 0.0
        self._stick_torque0 = 0.0
        self._sticking = False

    # ---- reporting ----------------------------------------------------------------
    def reported_rad(self):
        return self.pos_rad - self.zero_rad

    def reported_tx_rad(self):
        '''What goes on the wire: reported_rad() plus the opt-in post-zero bias.

        Frames are counted from the set_zero() that armed the schedule.  feedback()
        increments fb_count before reading this, so the FIRST frame after a zero sees
        since == 1 - the bias therefore covers frames 1..zero_bias_frames inclusive.
        '''
        base = self.reported_rad()
        if self._zero_fb_mark is None:
            return base
        since = self.fb_count - self._zero_fb_mark
        if since <= self.zero_bias_frames:
            return base + self.zero_bias_rad
        return base + self.post_zero_bias_rad

    def set_zero(self):
        '''sec 3 : set current position to zero.  Persistence is unspecified (sec 9.7).'''
        self.zero_rad = self.pos_rad
        # arms the opt-in bias schedule above; harmless when it is left at its defaults
        self._zero_fb_mark = self.fb_count

    def set_status(self, status):
        self.status = status
        # Status 0 and 1 are normal states; anything else is a fault and the axis stops.
        # Appendix 1 item 6 aborts initialisation on any status that is not 1.
        if status not in (icd.STATUS_DISABLED, icd.STATUS_ENABLED):
            self.vel_rads = 0.0

    def enable(self, on):
        self.enabled = on
        if self.status in (icd.STATUS_DISABLED, icd.STATUS_ENABLED):
            self.status = icd.STATUS_ENABLED if on else icd.STATUS_DISABLED
        if not on:
            self.vel_rads = 0.0

    # ---- motion -------------------------------------------------------------------
    def target_velocity(self):
        '''(v_target, tau_stall) - see the header

        tau_stall is the impedance torque the axis would feel IF IT WERE HELD STILL, so
        it is evaluated at v = 0.  That is the physically meaningful quantity at a hard
        stop, and it is what the driver's own homing comment derives:

            tau_stall = HKD * HVEL

        It must NOT be computed from the achieved velocity.  Doing that makes the stop's
        deflection depend on the motion the deflection itself produces, and the axis
        chatters in and out of the stop forever instead of settling - which is exactly
        what the first version of this model did, and what the stop tests caught.
        '''
        if self.cmd is None:
            return 0.0, 0.0

        kind = self.cmd[0]
        if kind == 'mit':
            _, p_des, v_des, kp, kd, t_ff = self.cmd
            err = p_des - self.reported_rad()
            tau = kp * err + kd * v_des + t_ff
            if kd > 0.0:
                v_target = v_des + (kp / kd) * err
            elif kp > 0.0:
                # sec 4.3 warns against kd = 0 for position control.  Modelled as a move
                # toward the target at full speed, which is roughly what an undamped
                # position loop does, and flagged rather than silently smoothed.
                v_target = math.copysign(self.limits.v_max, err) if err else 0.0
            else:
                # pure torque command: a massless joint has no equilibrium velocity, so
                # there is nothing honest to compute.  The axis holds.
                v_target = 0.0
            return v_target, tau

        if kind == 'posvel':
            _, p_des, v_limit = self.cmd
            err = p_des - self.reported_rad()
            v_limit = abs(v_limit)
            v_target = math.copysign(min(abs(err) * 10.0, v_limit), err) if err else 0.0
            # The cascaded loop's torque is not host-visible at all (sec 5), so there is
            # nothing in the frame to derive tau from.  The knob is the honest answer; see
            # DEFAULT_STALL_TORQUE_NM for why it is NOT t_max.
            return v_target, self.stall_torque_nm

        if kind == 'vel':
            return self.cmd[1], self.stall_torque_nm

        return 0.0, 0.0

    def commanded_sign(self):
        '''+1, -1 or 0 : which way the current command is asking the axis to go.

        Position error for the two position modes, the velocity itself for 'vel'.  None of
        this is new behaviour - it is the sign of the same quantity target_velocity()
        already computes - it is simply needed before the kinematics rather than after.
        '''
        if self.cmd is None:
            return 0
        kind = self.cmd[0]
        if kind == 'posvel':
            err = self.cmd[1] - self.reported_rad()
        elif kind == 'mit':
            err = self.cmd[1] - self.reported_rad()
        elif kind == 'vel':
            err = self.cmd[1]
        else:
            return 0
        if err > 0.0:
            return 1
        if err < 0.0:
            return -1
        return 0

    def _stop_sign(self):
        if self.at_stop == 'high':
            return 1
        if self.at_stop == 'low':
            return -1
        return 0

    def update_reversal_stick(self, dt):
        '''A30 : decide whether this tick is held.  Returns True while stuck.

        Armed only by an actual reversal: the axis must have been LEANING INTO a stop and
        then be told to go the other way.  A command that reverses in free air does
        nothing here, which is the point - the observation was about leaving a loaded stop.
        '''
        stop_sign = self._stop_sign()
        cmd_sign = self.commanded_sign()

        if self._sticking:
            self._stick_elapsed_s += dt
            if self.reversal_stick_forever:
                return True
            if self._stick_elapsed_s < self._stick_left_s:
                return True
            self._sticking = False
            self._push_sign = 0
            return False

        if stop_sign != 0 and cmd_sign == stop_sign:
            # leaning into the stop: remember which way, so a later reversal is detectable
            self._push_sign = stop_sign
            return False

        enabled = self.reversal_stick_forever or (self.reversal_stick_s > 0.0)
        if (enabled and self._push_sign != 0 and cmd_sign == -self._push_sign):
            self._sticking = True
            self._stick_elapsed_s = 0.0
            self._stick_left_s = self.reversal_stick_s
            self._stick_torque0 = self.torque_nm
            return True
        if cmd_sign != 0 and stop_sign == 0:
            # moving freely somewhere else; the memory of the stop is spent
            self._push_sign = 0
        return False

    def stick_torque(self):
        '''What a held axis reports.  'decay' reproduces the observed fall; 'hold' is a
        contact that never releases, which is what the backoff release check exists for.'''
        if self.reversal_torque_mode == 'hold':
            return self._stick_torque0
        return self._stick_torque0 * math.exp(-self._stick_elapsed_s / self.reversal_decay_s)

    def step(self, dt):
        if self.frozen:
            # SCRIPTED.  The console owns position, velocity and torque; the kinematics
            # must not overwrite them, which is the whole point.  Commands are still
            # decoded and counted and feedback is still sent, so the driver sees a motor
            # that answers and reports exactly what the test said it reports.
            return
        if not self.enabled or self.status not in (icd.STATUS_DISABLED, icd.STATUS_ENABLED):
            self.vel_rads = 0.0
            self.torque_nm = 0.0
            return
        if self.status == icd.STATUS_DISABLED:
            self.vel_rads = 0.0
            self.torque_nm = 0.0
            return

        v_target, tau_stall = self.target_velocity()
        v_target = min(max(v_target, self.limits.v_min), self.limits.v_max)

        # A30 : a held axis does not move, whatever it was told.  Decided before the
        # kinematics so the clamp below still sees it resting on the stop it is held at.
        stuck = self.update_reversal_stick(dt)
        if stuck:
            v_target = 0.0

        new_pos = self.pos_rad + v_target * dt

        # the compliant stop: the axis may pass the mechanical limit by the deflection
        # the STALL torque produces against the stop's stiffness, and no further
        deflection = min(abs(tau_stall), self.limits.t_max) / self.stop_stiffness
        high = self.stop_high + deflection
        low = self.stop_low - deflection

        self.at_stop = None
        if new_pos >= high:
            new_pos = high
            self.at_stop = 'high'
        elif new_pos <= low:
            new_pos = low
            self.at_stop = 'low'

        # The reported velocity is the one actually achieved, so an axis leaning on a
        # stop reports zero - which is what the driver's angle-only stall detector sees.
        self.vel_rads = (new_pos - self.pos_rad) / dt if dt > 0.0 else 0.0
        self.pos_rad = new_pos

        # ...and the reported torque follows from that achieved velocity, so it is near
        # zero while the axis runs free and settles at tau_stall once it is held.
        raw = self.stick_torque() if stuck else self.impedance_torque()
        self.torque_nm = min(max(raw, self.limits.t_min), self.limits.t_max)

    def impedance_torque(self):
        if self.cmd is None:
            return 0.0
        if self.cmd[0] != 'mit':
            # sec 5 and sec 6 : the cascaded loops' torque is not host-visible, so the
            # shape is all the fake can honestly offer - near zero running free, the stall
            # knob once the axis is held against something.
            #
            # THIS USED TO RETURN t_max, AND THAT WAS A TRAP.  t_max is the ENCODING range,
            # the very number GIMBAL-006 says a torque threshold must never be derived
            # from - so an 80% threshold would have been satisfied on the first tick of
            # every approach, before the axis had touched anything, and a Pos-Vel homing
            # run would have gone green while testing nothing at all.
            #
            # The step to the knob is deliberate and has NO time constant: the real drive's
            # velocity-loop integral winds up over a time nobody has measured, so HTMS
            # cannot be tuned here.  Freeze the axis and script the ramp for that.
            #
            # This is a SIMULATOR ABSTRACTION, not a cascade model.  There is no position
            # loop, no velocity PI and no integrator in this file, and a run against it is
            # evidence about the FC's logic only - never about drive behaviour.
            return self.stall_torque_nm if self.at_stop is not None else 0.0
        _, p_des, v_des, kp, kd, t_ff = self.cmd
        return kp * (p_des - self.reported_rad()) + kd * (v_des - self.vel_rads) + t_ff

    # ---- the wire -----------------------------------------------------------------
    def feedback(self):
        self.fb_count += 1
        return icd.build_feedback(self.motor_id, self.status, self.reported_tx_rad(),
                                  self.vel_rads, self.torque_nm,
                                  self.driver_temp_c, self.motor_temp_c, self.limits)

    def describe(self):
        return ('%-5s id %u %-10s mech %+7.2f deg  reported %+7.2f deg  vel %+7.2f deg/s'
                '  tau %+6.3f Nm  stops %+.1f/%+.1f%s  cmds %u  fb %u'
                % (self.name, self.motor_id, icd.status_name(self.status),
                   math.degrees(self.pos_rad), math.degrees(self.reported_rad()),
                   math.degrees(self.vel_rads), self.torque_nm,
                   math.degrees(self.stop_low), math.degrees(self.stop_high),
                   '' if self.at_stop is None else '  AT %s STOP' % self.at_stop.upper(),
                   self.cmd_count, self.fb_count)
                + ('  FROZEN' if self.frozen else '')
                + ('  STUCK %.2fs' % self._stick_elapsed_s if self._sticking else ''))


class GimbalModel(object):
    def __init__(self, motor_ids=DEFAULT_MOTOR_IDS, travel_deg=DEFAULT_TRAVEL_DEG,
                 limits=None, stop_stiffness=DEFAULT_STOP_STIFFNESS,
                 stall_torque_nm=DEFAULT_STALL_TORQUE_NM):
        self.limits = limits or icd.Limits()
        self.axes = []
        for i, name in enumerate(AXIS_NAMES):
            self.axes.append(Axis(name, motor_ids[i], travel_deg[i],
                                  self.limits, stop_stiffness, stall_torque_nm))
        self.by_motor_id = {axis.motor_id: axis for axis in self.axes}

    def axis_by_name(self, name):
        for axis in self.axes:
            if axis.name.startswith(name.lower()):
                return axis
        return None

    def step(self, dt):
        for axis in self.axes:
            axis.step(dt)

    def freeze(self, frozen, axis=None):
        '''scripted mode, on one axis or all of them'''
        for a in (self.axes if axis is None else [axis]):
            a.frozen = frozen

    def any_frozen(self):
        return [a.name for a in self.axes if a.frozen]
