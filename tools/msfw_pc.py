#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Run the transmitter script msfw.lua on a PC (lupa) against a module on a COM port.

USART2 of the module (115200 Bd) replaces the ELRS link: the application and
the FCBL v2 bootloader accept the same CRSF 0x32 frames there as from the
receiver. A slow link and lost frames are simulated to test the recovery
after a loss (go-back-N). Needs: pip install pyserial lupa

  python msfw_pc.py --port COM12 --file ../firmware/build/mstab.bin [--drop 0.05] [--bps 300]
"""
import argparse, os, random, sys, time
import serial
from lupa import LuaRuntime

HERE = os.path.dirname(os.path.abspath(__file__))
LUA = os.path.join(HERE, '..', 'transmitter', 'en', 'SCRIPTS', 'TOOLS', 'msfw.lua')


def crc8(poly, data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--file', required=True)
    ap.add_argument('--drop', type=float, default=0.0, help='fraction of DATA frames to drop')
    ap.add_argument('--bps', type=int, default=0, help='uplink rate limit [B/s], 0 = none')
    ap.add_argument('--timeout', type=float, default=600)
    a = ap.parse_args()

    s = serial.Serial(a.port, 115200, timeout=0)
    rxbuf = bytearray()
    t_start = time.time()
    next_free = [0.0]
    stats = dict(tx=0, drop=0, rx=0)

    def push(cmd=None, tbl=None):
        if cmd is None:
            return time.time() >= next_free[0]
        if time.time() < next_free[0]:
            return False
        p = [tbl[i] for i in range(1, len(tbl) + 1)]
        body = bytes([cmd] + p)
        if cmd == 0x32:
            body += bytes([crc8(0xBA, body)])
        frame = bytes([0xEE, len(body) + 1]) + body + bytes([crc8(0xD5, body)])
        if a.bps:
            next_free[0] = time.time() + len(frame) / a.bps
        if p and p[3] == 0x12 and random.random() < a.drop:
            stats['drop'] += 1
            return True                     # "lost in the air"
        s.write(frame)
        stats['tx'] += 1
        return True

    def pop():
        rxbuf.extend(s.read(4096))
        while rxbuf:
            if rxbuf[0] not in (0xC8, 0xEA, 0xEE, 0xEC):
                del rxbuf[0]; continue
            if len(rxbuf) < 2:
                return None
            ln = rxbuf[1]
            if ln < 2 or ln > 62:
                del rxbuf[0]; continue
            if len(rxbuf) < ln + 2:
                return None
            fr = bytes(rxbuf[:ln + 2]); del rxbuf[:ln + 2]
            if crc8(0xD5, fr[2:-1]) != fr[-1]:
                continue
            stats['rx'] += 1
            t = lua.table(*fr[3:-1])
            return fr[2], t
        return None

    def pop_lua():
        r = pop()
        if r is None:
            return None
        return r

    lua = LuaRuntime(unpack_returned_tuples=True)
    g = lua.globals()
    fw_dir = os.path.dirname(os.path.abspath(a.file))
    fw_name = os.path.basename(a.file)
    files = {}

    def dir_(path):
        it = iter([fw_name])
        return lambda *x: next(it, None)

    def io_open(path, mode):
        fh = open(os.path.join(fw_dir, os.path.basename(path)), 'rb')
        k = len(files) + 1; files[k] = fh
        return k

    def io_read(k, n):
        return files[k].read(int(n))

    def io_seek(k, off):
        files[k].seek(int(off))

    def io_close(k):
        files.pop(k).close()

    screen = []
    def text(x, y, t, fl=0):
        screen.append((y, x, str(t)))
    noop = lambda *x: None

    g.dir = dir_
    g.crossfireTelemetryPush = push
    g.crossfireTelemetryPop = pop_lua
    g.getTime = lambda: int((time.time() - t_start) * 100)
    g.LCD_W, g.LCD_H = 128, 64
    for n in ('SMLSIZE', 'INVERS', 'MIDSIZE', 'BLINK'):
        g[n] = 0
    g.EVT_VIRTUAL_EXIT, g.EVT_VIRTUAL_ENTER, g.EVT_VIRTUAL_NEXT, g.EVT_VIRTUAL_PREV = 1, 2, 3, 4
    lua.execute('lcd = {}; io = io or {}')
    g.lcd.clear = lambda *x: screen.clear()
    g.lcd.drawText = text
    for n in ('drawFilledRectangle', 'drawRectangle', 'drawLine'):
        g.lcd[n] = noop
    g.io.open, g.io.read, g.io.seek, g.io.close = io_open, io_read, io_seek, io_close
    # Lua 5.3 // and string.lower etc. behave the same in lupa (Lua 5.4/5.5)
    script = lua.execute(open(LUA, encoding='utf-8').read())
    script.init()

    events = [2]          # ENTER = select the file
    last = ''
    confirmed = False
    while time.time() - t_start < a.timeout:
        ev = events.pop(0) if events else 0
        script.run(ev)
        cur = ' | '.join(t for _, _, t in sorted(screen) if t)
        if 'ENTER nahrat' in cur and not confirmed:
            confirmed = True; events.append(2)
        if cur != last:
            print('%6.1f s  %s' % (time.time() - t_start, cur)); last = cur
        if 'Hotovo' in cur or 'EXIT zpet' in cur and not 'ENTER' in cur:
            break
        time.sleep(0.01)
    print('frames sent %d, dropped %d, received %d' % (stats['tx'], stats['drop'], stats['rx']))


if __name__ == '__main__':
    main()
