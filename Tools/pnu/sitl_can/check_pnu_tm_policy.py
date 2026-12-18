#!/usr/bin/env python3
'''PNU : which PNU telemetry messages actually go out, and are their frames well formed?

WHY A HAND PARSER AGAIN.  pymavlink knows only the standard dialect and hands every PNU
message back as BAD_DATA, which is precisely the behaviour under investigation - it is
what Mission Planner does too.  To tell "the frame is malformed" apart from "the receiver
does not know this id", the parser has to validate the CRC with the PNU dialect's own
CRC_EXTRA.  That table is below, lifted from the generated headers.

So this script answers three separate questions that the hardware reports confuse:

  1. Are PNU frames VALID?            -> CRC checked against the PNU CRC_EXTRA
  2. WHICH PNU messages are sent?     -> per-id counts
  3. At WHAT RATE?                    -> per-id Hz over the sample window

Usage: check_pnu_tm_policy.py <udp:host:port> [seconds]

AP_FLAKE8_CLEAN
'''

import socket
import sys
import time

# From the generated pnu_kal headers.  Note 51060: a CRC_EXTRA of 0 is a legitimate
# result of the algorithm, not a missing entry.
PNU = {
    51001: ('TM1  PMU status', 40, 166),
    51002: ('TM2  cam attitude', 25, 91),
    51003: ('TM3  PMU echo', 11, 96),
    51005: ('TM5  avoidance', 3, 196),
    51050: ('TM50 SAR status', 5, 7),
    51060: ('TM60 ECU modes', 12, 0),
    51061: ('TM61 ECU energy', 13, 115),
}

X25_INIT = 0xFFFF

# a MAVLink1 GCS heartbeat; the FC only streams to a channel it has heard from
HEARTBEAT = (b'\xfe\x09\x00\xff\xbe\x00\x00\x00\x00\x00\x06\x08\xc0\x00\x00\x00\x00')


def crc_accum(data, crc=X25_INIT):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def main(url, seconds):
    kind, host, port = url.split(':')
    if kind == 'tcp':
        s = socket.create_connection((host, int(port)), timeout=10.0)
    else:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(('0.0.0.0', 0))
        s.connect((host, int(port)))
    s.settimeout(1.0)

    counts, bad_crc, total = {}, {}, [0]
    buf = bytearray()
    start = time.time()
    last_beat = 0.0

    while time.time() - start < seconds:
        if time.time() - last_beat > 1.0:
            try:
                s.send(HEARTBEAT)
            except OSError:
                pass
            last_beat = time.time()
        try:
            data = s.recv(4096)
        except socket.timeout:
            continue
        if not data:
            break
        buf.extend(data)

        while len(buf) >= 12:
            if buf[0] != 0xFD:
                del buf[0]
                continue
            plen = buf[1]
            incompat = buf[2]
            frame = 12 + plen + (13 if (incompat & 0x01) else 0)
            if len(buf) < frame:
                break
            msgid = buf[7] | (buf[8] << 8) | (buf[9] << 16)
            total[0] += 1
            if msgid in PNU:
                counts[msgid] = counts.get(msgid, 0) + 1
                _, _, extra = PNU[msgid]
                crc = crc_accum(buf[1:10 + plen])
                crc = crc_accum(bytes([extra]), crc)
                got = buf[10 + plen] | (buf[11 + plen] << 8)
                if crc != got:
                    bad_crc[msgid] = bad_crc.get(msgid, 0) + 1
            del buf[:frame]

    elapsed = time.time() - start
    print('sampled %.1f s, %u MAVLink2 frames total' % (elapsed, total[0]))
    print()
    print('%-20s %8s %8s %10s' % ('PNU message', 'count', 'Hz', 'bad CRC'))
    for msgid in sorted(PNU):
        name = PNU[msgid][0]
        n = counts.get(msgid, 0)
        print('%-5u %-14s %8u %8.2f %10u'
              % (msgid, name, n, n / elapsed, bad_crc.get(msgid, 0)))
    pnu_total = sum(counts.values())
    print()
    print('PNU share of the packet rate: %u of %u = %.1f%%'
          % (pnu_total, total[0], 100.0 * pnu_total / max(total[0], 1)))
    print('A receiver without the PNU dialect counts every one of those as a lost packet,')
    print('so its reported link quality would be about %.0f%%.'
          % (100.0 * (total[0] - pnu_total) / max(total[0], 1)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 10.0))
