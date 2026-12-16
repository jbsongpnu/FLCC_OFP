'''GIMBAL-001 stage C2-B stage 1: assert that GMOV = 1 commanded no movement.

The claim being tested is an ABSENCE, which is exactly the kind of property that stops
being true without anyone noticing.  It reads a vcan0 capture of a GMOV = 1 run and
requires that every Pos-Vel position command in it was exactly zero.

AP_FLAKE8_CLEAN
'''
import re
import sys

CMD_IDS = ('0x101', '0x102', '0x103')      # Pos-Vel to motor ids 1, 2, 3
POSVEL = re.compile(r'CMD id=(0x\S+) p_des=(\S+) v_des=(\S+)')
# A universal - CLEAR, ENABLE or SET_ZERO - is eight bytes of 0xFF and a command byte.
# Some captures render it as its own UNI line and some as a Pos-Vel whose p_des unpacks
# as nan; both are counted, because a checker that silently sees zero universals reports
# a FAIL that is about the capture format rather than about the firmware.
UNIVERSAL = re.compile(r'UNI id=(0x\S+) cmd=')


def main(path):
    posvel = 0
    universal = 0
    nonzero = []
    speeds = set()
    for line in open(path):
        u = UNIVERSAL.search(line)
        if u and u.group(1) in CMD_IDS:
            universal += 1
            continue
        m = POSVEL.search(line)
        if not m or m.group(1) not in CMD_IDS:
            continue
        p_des, v_des = m.group(2), m.group(3)
        if p_des == 'nan':
            # a universal - CLEAR, ENABLE or SET_ZERO - is eight bytes of 0xFF and a
            # command byte, which unpacks as nan.  Not a Pos-Vel frame.
            universal += 1
            continue
        posvel += 1
        speeds.add(v_des)
        if float(p_des) != 0.0:
            nonzero.append(line.strip())

    print('Pos-Vel commands : %u' % posvel)
    print('universals       : %u  (expect 9 - CLEAR, ENABLE, SET_ZERO per axis)' % universal)
    print('distinct v_des   : %s' % ', '.join(sorted(speeds)))
    print('nonzero p_des    : %u' % len(nonzero))
    for line in nonzero[:5]:
        print('   %s' % line)

    ok = True
    if posvel == 0:
        print('FAIL  no Pos-Vel commands captured - the run proves nothing')
        ok = False
    if nonzero:
        print('FAIL  GMOV = 1 commanded a nonzero position')
        ok = False
    if universal != 9:
        print('FAIL  expected exactly one CLEAR, ENABLE and SET_ZERO per axis')
        ok = False
    print('PASS  every commanded position was 0.0' if ok else 'FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
