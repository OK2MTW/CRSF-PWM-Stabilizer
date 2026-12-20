#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 OK2MTW
"""Read or set the module ID of a board (CRSF-PWM Stabilizer, FC IO module).

  python tools/modid.py --port COM12 get
  python tools/modid.py --port COM12 set 2 --yes

USB-UART adapter on Tx2/Rx2/G (115200 Bd, CRSF frames from the PC), or the
receiver port UART1 with --baud 420000. The firmware must be running.

The ID lives in the OTP area of the STM32G0: it survives every firmware
update, the bootloader and a reflash with the ST-Link. Each change uses one
of 128 write-once double words, so `set` needs --yes. Set it only with the
board on the ground (disarmed, throttle low).
"""
import argparse, sys, time
import serial

STATUS = {0: 'OK', 1: 'refused: not on the ground (disarm, throttle low)', 2: 'invalid ID',
          3: 'OTP full - no more changes possible', 4: 'flash write error'}


def crc8(data, poly=0xD5, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def command_frame(sub, payload=b''):
    """CRSF 0x32 command: dest C8, orig EA, ID 0xA5, sub, payload, crc8 poly 0xBA."""
    inner = bytes([0x32, 0xC8, 0xEA, 0xA5, sub]) + payload
    body = inner + bytes([crc8(inner, poly=0xBA)])
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8(body)])


def wait_reply(ser, sub, timeout=1.5):
    """Collect CRSF frames until a 0x32 reply with the given sub arrives."""
    buf = b''
    end = time.time() + timeout
    while time.time() < end:
        buf += ser.read(256)
        while len(buf) >= 4:
            if buf[0] not in (0xC8, 0xEA, 0xEE, 0xEC):
                buf = buf[1:]
                continue
            n = buf[1]
            if n < 2 or n > 62:
                buf = buf[1:]
                continue
            if len(buf) < n + 2:
                break
            fr, buf = buf[2:n + 2], buf[n + 2:]
            if crc8(fr[:-1]) != fr[-1]:
                continue
            if fr[0] == 0x32 and len(fr) >= 6 and fr[3] == 0xA5 and fr[4] == sub:
                return fr[5:-2]
    return None


def show(d):
    mid = d[1] | d[2] << 8
    uid = '-'.join('%08X' % int.from_bytes(d[4 + 4 * i:8 + 4 * i], 'little') for i in range(3))
    print('module ID : %s' % (mid if mid else 'not set'))
    print('chip UID  : %s' % uid)
    print('OTP free  : %d of 128 double words' % d[3])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True)
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--yes', action='store_true', help='confirm writing the OTP')
    ap.add_argument('action', choices=['get', 'set'])
    ap.add_argument('id', nargs='?', type=int)
    a = ap.parse_args()
    ser = serial.Serial(a.port, a.baud, timeout=0.05)
    time.sleep(0.1)
    ser.reset_input_buffer()
    if a.action == 'get':
        ser.write(command_frame(0x30))
        d = wait_reply(ser, 0xB0)
        if not d or len(d) < 16:
            sys.exit('no answer - firmware running? TX/RX crossed? (firmware 1.1.0+ / FC IO 0.4.0+)')
        show(d)
        return
    if a.id is None or not 1 <= a.id <= 65534:
        sys.exit('set needs an ID 1..65534')
    if not a.yes:
        sys.exit('writing the ID uses a write-once OTP double word - repeat with --yes')
    ser.write(command_frame(0x31, bytes([a.id & 0xFF, a.id >> 8, ord('I'), ord('D')])))
    d = wait_reply(ser, 0xB1, timeout=2.0)
    if not d or len(d) < 16:
        sys.exit('no answer - firmware running? (firmware 1.1.0+ / FC IO 0.4.0+)')
    print('result    : %s' % STATUS.get(d[0], 'status %d' % d[0]))
    show(d)
    sys.exit(0 if d[0] == 0 else 1)


if __name__ == '__main__':
    main()
