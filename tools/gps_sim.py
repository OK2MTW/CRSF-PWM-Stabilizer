#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""GPS simulator on USART2 of the module (instead of the USB-UART adapter).

u-blox (default): 9600 Bd NMEA, switches to 115200 after $PUBX,41 and sends
UBX NAV-PVT at 10 Hz. --nmea: ignores configuration, sends NMEA 9600 only.
--casic: behaves like an ATGM336H ($PCAS commands).
Start (reset) the module after the simulator - it searches for a GPS at start-up.

  python gps_sim.py --port COM12 [--nmea] [--time 30]
"""
import argparse, struct, time
import serial

LAT, LON, ALT = 50.0000000, 10.0000000, 300.0     # test position


def nmea(body):
    cs = 0
    for c in body.encode():
        cs ^= c
    return ('$%s*%02X\r\n' % (body, cs)).encode()


def ddmm(v, lat):
    d = int(abs(v)); m = (abs(v) - d) * 60
    s = ('%02d%08.5f' if lat else '%03d%08.5f') % (d, m)
    return s, ('N' if v >= 0 else 'S') if lat else ('E' if v >= 0 else 'W')


def nmea_epoch(t):
    la, ns = ddmm(LAT, True); lo, ew = ddmm(LON, False)
    hh = time.strftime('%H%M%S', time.gmtime(t)) + '.00'
    return (nmea('GPGGA,%s,%s,%s,%s,%s,1,08,0.9,%.1f,M,45.0,M,,' % (hh, la, ns, lo, ew, ALT)) +
            nmea('GPRMC,%s,A,%s,%s,%s,%s,12.50,87.30,111226,,,A' % (hh, la, ns, lo, ew)))


def ubx(cls, mid, p):
    h = bytes([cls, mid]) + struct.pack('<H', len(p)) + p
    a = b = 0
    for c in h:
        a = (a + c) & 0xFF; b = (b + a) & 0xFF
    return b'\xb5\x62' + h + bytes([a, b])


def nav_pvt(i):
    p = bytearray(92)
    p[20] = 3; p[21] = 1; p[23] = 11                       # 3D, gnssFixOK, 11 sat
    struct.pack_into('<iiii', p, 24, int(LON * 1e7), int(LAT * 1e7), int(ALT * 1000) + 45000, int(ALT * 1000))
    struct.pack_into('<i', p, 60, 15000)                   # 15 m/s = 54 km/h
    struct.pack_into('<i', p, 64, 27012345)                # 270.12345 deg
    return ubx(0x01, 0x07, bytes(p))


def parse_ubx(buf):
    out = []
    i = 0
    end = 0
    while True:
        i = buf.find(b'\xb5\x62', i)
        if i < 0 or i + 6 > len(buf):
            break
        n = struct.unpack_from('<H', buf, i + 4)[0]
        if i + 8 + n > len(buf):
            break
        out.append((buf[i + 2], buf[i + 3], bytes(buf[i + 6:i + 6 + n])))
        i += 8 + n
        end = i
    del buf[:end]
    return out


def crc8(data, poly=0xD5, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def reboot_frame():
    """CRSF 0x32 Command frame: dest C8 (FC), orig EA, ID 0xA5, sub 0x02 = restart."""
    inner = bytes([0x32, 0xC8, 0xEA, 0xA5, 0x02])
    body = inner + bytes([crc8(inner, poly=0xBA)])
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8(body)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--nmea', action='store_true')
    ap.add_argument('--casic', action='store_true', help='behave like an ATGM336H (PCAS)')
    ap.add_argument('--reboot', action='store_true', help='restart the module first (CRSF command at 115200)')
    ap.add_argument('--time', type=float, default=30)
    a = ap.parse_args()
    if a.reboot:
        r = serial.Serial(a.port, 115200); r.write(reboot_frame()); r.flush(); r.close()
        print('module restarted')
    s = serial.Serial(a.port, 9600, timeout=0)
    casic_hz = 0
    t0 = time.time(); t_ep = 0; rx = bytearray(); mode = 'nmea9600'; n_pvt = 0
    print('GPS simulator: NMEA 9600 Bd, reset the module now')
    while time.time() - t0 < a.time:
        now = time.time()
        rx.extend(s.read(512))
        if mode == 'nmea9600' and a.casic and b'$PCAS01,5*19' in rx:
            print('%5.1f s  from module: %r' % (now - t0, bytes(rx[rx.find(b'$PCAS'):][:40])))
            rx.clear(); time.sleep(0.05); s.baudrate = 115200; mode = 'casic'
            print('%5.1f s  CASIC: switched to 115200' % (time.time() - t0)); continue
        if mode == 'casic':
            for m in (b'$PCAS03', b'$PCAS02', b'$PCAS10'):
                k = rx.find(m)
                if k >= 0 and b'\n' in rx[k:]:
                    line = bytes(rx[k:rx.index(b'\n', k)]).decode(errors='replace').strip(); print('%5.1f s  from module: %s' % (now - t0, line)); del rx[:rx.index(b'\n', k) + 1]
                    if m == b'$PCAS02': casic_hz = 10
            if now - t_ep >= (0.1 if casic_hz else 1.0):
                t_ep = now; s.write(nmea_epoch(now)); n_pvt += 1
            time.sleep(0.005); continue
        if mode == 'nmea9600':
            if now - t_ep >= 1.0:
                t_ep = now; s.write(nmea_epoch(now))
            k = rx.find(b'$PUBX,41')
            if k >= 0 and b'\n' in rx[k:]:
                line = rx[k:rx.index(b'\n', k) + 1]
                print('%5.1f s  from module: %s' % (now - t0, line.decode(errors='replace').strip()))
                for c, m, p in parse_ubx(rx):
                    print('%5.1f s  from module UBX %02X %02X %s' % (now - t0, c, m, p.hex()))
                rx.clear()
                if not a.nmea and not a.casic:
                    time.sleep(0.05); s.baudrate = 115200; mode = 'ubx115200'
                    print('%5.1f s  switched to 115200, waiting for configuration' % (time.time() - t0))
        else:
            for c, m, p in parse_ubx(rx):
                print('%5.1f s  from module UBX %02X %02X %s' % (now - t0, c, m, p.hex()))
            if len(rx) > 400:
                rx.clear()
            if now - t_ep >= 0.1:
                t_ep = now; s.write(nav_pvt(n_pvt)); n_pvt += 1
        time.sleep(0.005)
    print('end, NAV-PVT sent %d' % n_pvt)


if __name__ == '__main__':
    main()
