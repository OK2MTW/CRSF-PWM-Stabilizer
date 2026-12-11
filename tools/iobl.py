#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""iobl - flash firmware over the FCBL bootloader (UART 115200 8N1, USB-UART adapter).

Usage:
  python iobl.py --port COM7 info
  python iobl.py --port COM7 flash mstab-1.0.0.bin [--addr 0x08003000] [--go]
  python iobl.py --port COM7 --enter flash mstab-1.0.0.bin --go
  python iobl.py --port COM7 go

With a valid application the bootloader answers only in a ~300 ms window
after power-up. The tool therefore keeps sending HELLO (--wait seconds);
power-cycle / reset the module meanwhile, or use --enter to ask the running
firmware to jump into the bootloader (CRSF command over the same UART).
"""
import argparse, struct, sys, time, zlib
import serial

CMD_HELLO, CMD_ERASE, CMD_WRITE, CMD_CRC32, CMD_READ, CMD_GO = 1, 2, 3, 4, 5, 6
STATUS = {0: 'OK', 2: 'unknown command', 3: 'bad address', 4: 'flash error',
          5: 'bad length', 6: 'no valid application'}


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Bl:
    def __init__(self, port, baud=115200):
        self.s = serial.Serial(baudrate=baud, timeout=0.05)
        self.s.port = port

    def send(self, cmd, payload=b''):
        body = bytes([cmd]) + struct.pack('<H', len(payload)) + payload
        self.s.write(b'\xA5' + body + struct.pack('<H', crc16(body)))

    def recv(self, timeout=1.0):
        end = time.time() + timeout
        buf = b''
        while time.time() < end:
            buf += self.s.read(512)
            i = buf.find(b'\x5A')
            if i < 0:
                buf = b''
                continue
            buf = buf[i:]
            if len(buf) >= 4:
                n = struct.unpack_from('<H', buf, 2)[0]
                if n > 300:
                    buf = buf[1:]
                    continue
                if len(buf) >= 6 + n:
                    body = buf[1:4 + n]
                    rx = struct.unpack_from('<H', buf, 4 + n)[0]
                    if rx == crc16(body):
                        return buf[1], buf[4:4 + n]
                    buf = buf[1:]
        return None

    def cmd(self, cmd, payload=b'', timeout=1.0):
        self.send(cmd, payload)
        r = self.recv(timeout)
        if r is None:
            raise RuntimeError('no reply from the bootloader')
        if r[0] != 0:
            raise RuntimeError('error: ' + STATUS.get(r[0], hex(r[0])))
        return r[1]

    def hello(self, wait):
        end = time.time() + wait
        while time.time() < end:
            try:
                if not self.s.is_open:
                    self.s.open()
                self.s.reset_input_buffer()
                self.send(CMD_HELLO)
                r = self.recv(0.1)
            except (serial.SerialException, OSError):
                # adapter disconnected (e.g. module powered off) - try again
                try:
                    self.s.close()
                except Exception:
                    pass
                time.sleep(0.05)
                continue
            if r and r[0] == 0 and r[1][:4] == b'FCBL':
                p = r[1]
                ver = struct.unpack_from('<H', p, 4)[0]
                app, fend = struct.unpack_from('<II', p, 6)
                page = struct.unpack_from('<H', p, 14)[0]
                idc = struct.unpack_from('<I', p, 16)[0]
                return dict(ver=ver, app=app, end=fend, page=page, idcode=idc,
                            flag=p[20], app_valid=p[21])
        raise RuntimeError('the bootloader did not answer (power-cycle / reset the module)')


def flash_image(bl, info, data, addr=0x08003000, progress=None):
    """Erase, write and verify the firmware. progress(percent) is optional."""
    if addr < info['app'] or addr + len(data) > info['end']:
        raise RuntimeError('the firmware does not fit into the application area')
    data = data + b'\xFF' * (-len(data) % 8)
    pages = (len(data) + info['page'] - 1) // info['page']
    bl.cmd(CMD_ERASE, struct.pack('<IH', addr, pages), timeout=5)
    for off in range(0, len(data), 256):
        chunk = data[off:off + 256]
        bl.cmd(CMD_WRITE, struct.pack('<I', addr + off) + chunk)
        if progress:
            progress((off + len(chunk)) * 100 // len(data))
    crc = struct.unpack('<I', bl.cmd(CMD_CRC32, struct.pack('<II', addr, len(data)), timeout=3))[0]
    if crc != zlib.crc32(data) & 0xFFFFFFFF:
        raise RuntimeError('checksum mismatch')
    return crc


def crc8(data, poly=0xD5, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def command_frame(sub):
    """CRSF 0x32 Command frame: dest C8 (FC), orig EA (handset), ID 0xA5, sub, crcBA."""
    inner = bytes([0x32, 0xC8, 0xEA, 0xA5, sub])
    body = inner + bytes([crc8(inner, poly=0xBA)])
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8(body)])


def enter_from_app(bl):
    """Ask the running firmware to jump into the bootloader (CRSF command)."""
    if not bl.s.is_open:
        bl.s.open()
    bl.s.write(command_frame(0x01))
    bl.s.flush()
    time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--wait', type=float, default=15, help='how long to wait for the bootloader [s]')
    sp = ap.add_subparsers(dest='op', required=True)
    sp.add_parser('info')
    f = sp.add_parser('flash')
    f.add_argument('file')
    f.add_argument('--addr', default='0x08003000')
    f.add_argument('--go', action='store_true', help='start the application after flashing')
    sp.add_parser('go')
    ap.add_argument('--enter', action='store_true', help='first ask the running firmware to enter the bootloader')
    a = ap.parse_args()

    bl = Bl(a.port)
    if a.enter:
        enter_from_app(bl)
    print('waiting for the bootloader ...')
    i = bl.hello(a.wait)
    print('FCBL v%d, chip ID 0x%03X (rev 0x%04X), application at 0x%08X, page %d B, '
          'update flag %d, valid application %s' %
          (i['ver'], i['idcode'] & 0xFFF, i['idcode'] >> 16, i['app'], i['page'],
           i['flag'], 'yes' if i['app_valid'] else 'no'))

    if a.op == 'flash':
        data = open(a.file, 'rb').read()
        crc = flash_image(bl, i, data, int(a.addr, 0),
                          lambda p: print('\rwriting %3d %%' % p, end='', flush=True))
        print('\nchecksum OK (0x%08X)' % crc)
        if a.go:
            bl.cmd(CMD_GO)
            print('application started')
    elif a.op == 'go':
        bl.cmd(CMD_GO)
        print('application started')


if __name__ == '__main__':
    try:
        main()
    except RuntimeError as e:
        sys.exit(str(e))
