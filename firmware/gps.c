// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "gps.h"
#include "uart.h"

gps_t gps;

#define DWELL_MS        1100u       // NMEA arrives at least once per second
#define SEARCH_ROUNDS   2u          // 2 rounds over all baud rates (~11 s)
#define UBX_WAIT_MS     3000u       // after configuring wait for NAV-PVT, otherwise NMEA
#define LOST_MS         5000u       // no messages -> search again (no return to the PC any more)

static const uint32_t BAUDS[] = { 115200, 9600, 38400, 57600, 230400 };
#define NBAUD (sizeof BAUDS / sizeof BAUDS[0])

static uint8_t  bi, rounds, cfg_step, found_once, casic, casic_rst;
static uint32_t t_rate, rate_msgs;
static uint32_t t_step;

// ---------- detection: "$G?xxx," (NMEA) or B5 62 01 07 (UBX NAV-PVT) ----------
static uint8_t det;            // NMEA detection state
static uint8_t udet;           // UBX detection state

static int detect_byte(uint8_t c) {
    // NMEA: $ G [A-Z] [A-Z][A-Z][A-Z] ,
    if (c == '$') det = 1;
    else if (det == 1) det = c == 'G' ? 2 : 0;
    else if (det >= 2 && det <= 5) det = (c >= 'A' && c <= 'Z') ? det + 1 : 0;
    else if (det == 6) { det = 0; if (c == ',') return 1; }
    // UBX
    static const uint8_t U[4] = { 0xB5, 0x62, 0x01, 0x07 };
    if (c == U[udet]) { if (++udet == 4) { udet = 0; return 2; } }
    else udet = c == 0xB5 ? 1 : 0;
    return 0;
}

// ---------- transmit to the GPS ----------
static void put(const uint8_t *d, unsigned n) { uart_write(&uart2, d, n); }
static void puts_(const char *s) { unsigned n = 0; while (s[n]) n++; put((const uint8_t *)s, n); }

static void ubx_send(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t n) {
    uint8_t h[6] = { 0xB5, 0x62, cls, id, (uint8_t)n, (uint8_t)(n >> 8) };
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6; i++) { a += h[i]; b += a; }
    for (uint16_t i = 0; i < n; i++) { a += p[i]; b += a; }
    put(h, 6); put(p, n);
    uint8_t ck[2] = { a, b };
    put(ck, 2);
}

// NMEA command with computed checksum: "$<body>*CS\r\n"
static void nmea_cmd(const char *body) {
    static const char H[] = "0123456789ABCDEF";
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
    char t[4] = { '*', H[cs >> 4], H[cs & 15], 0 };
    puts_("$"); puts_(body); puts_(t); puts_("\r\n");
}

// CFG-VALSET to RAM: version 0, layers 1 (RAM), 2 B reserved, key (LE) + value (LE)
static void valset(uint32_t key, uint32_t val, unsigned vlen) {
    uint8_t p[12] = { 0, 1, 0, 0,
                      (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16), (uint8_t)(key >> 24),
                      (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24) };
    ubx_send(0x06, 0x8A, p, (uint16_t)(8 + vlen));
}

// ---------- UBX reception ----------
static uint8_t  us, ucls, uid, ubuf[92], ua, ub;
static uint16_t ulen, uidx;

static int32_t le32(const uint8_t *p) { return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)); }

static void nav_pvt(uint32_t now) {
    const uint8_t *p = ubuf;
    uint8_t type = p[20], ok = p[21] & 1u;
    gps.fix = !ok ? 0 : (type == 3 || type == 4) ? 3 : type == 2 ? 2 : 0;
    gps.sats = p[23];
    gps.lon = le32(p + 24);
    gps.lat = le32(p + 28);
    gps.alt_m = le32(p + 36) / 1000;                        // hMSL mm -> m
    int32_t gs = le32(p + 60);                              // mm/s
    if (gs < 0) gs = 0;
    uint32_t kmh10 = (uint32_t)gs * 36u / 1000u;            // km/h * 10
    gps.spd = (uint16_t)(kmh10 > 65535u ? 65535u : kmh10);
    int32_t h = le32(p + 64) / 1000;                        // 1e-5 deg -> 0.01 deg
    while (h < 0) h += 36000;
    gps.hdg = (uint16_t)(h % 36000);
    gps.last_ms = now;
    gps.msgs++;
    gps.fresh = 1;
    if (gps.mode == GPS_CONFIG) gps.mode = GPS_UBX;
}

static void ubx_byte(uint8_t c, uint32_t now) {
    switch (us) {
    case 0: if (c == 0xB5) us = 1; break;
    case 1: us = c == 0x62 ? 2 : 0; break;
    case 2: ucls = c; ua = c; ub = ua; us = 3; break;
    case 3: uid = c; ua += c; ub += ua; us = 4; break;
    case 4: ulen = c; ua += c; ub += ua; us = 5; break;
    case 5:
        ulen |= (uint16_t)c << 8; ua += c; ub += ua; uidx = 0;
        us = ulen ? 6 : 7;
        if (ulen > 512) us = 0;
        break;
    case 6:
        if (uidx < sizeof ubuf) ubuf[uidx] = c;
        uidx++; ua += c; ub += ua;
        if (uidx >= ulen) us = 7;
        break;
    case 7: us = c == ua ? 8 : 0; break;
    case 8:
        us = 0;
        if (c == ub && ucls == 0x01 && uid == 0x07 && ulen == 92) nav_pvt(now);
        break;
    }
}

// ---------- NMEA reception (GGA + RMC) ----------
static char    nl[84];
static uint8_t nn, nst;          // length, state: 0 outside, 1 data, 2-3 checksum
static uint8_t ncs, nrx;

static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

// field k (0 = sentence type); returns a pointer to the field start, terminated by ',' or 0
static const char *field(unsigned k) {
    const char *s = nl;
    while (k && *s) { if (*s++ == ',') k--; }
    return k ? 0 : s;
}
// number with at most d decimals -> integer * 10^d
static int32_t num(const char *s, int d) {
    int32_t v = 0; int neg = 0, dec = -1;
    if (!s) return 0;
    if (*s == '-') { neg = 1; s++; }
    for (; *s && *s != ','; s++) {
        if (*s == '.') { dec = 0; continue; }
        if (*s < '0' || *s > '9') break;
        if (dec >= d) continue;
        v = v * 10 + (*s - '0');
        if (dec >= 0) dec++;
    }
    if (dec < 0) dec = 0;
    for (; dec < d; dec++) v *= 10;
    return neg ? -v : v;
}
// ddmm.mmmmm -> 1e-7 deg
static int32_t coord(const char *s, const char *hemi) {
    if (!s || *s == ',' || !*s) return 0;
    int32_t m5 = num(s, 5);                     // ddmm * 1e5 + fraction
    int32_t deg = m5 / 10000000, min5 = m5 % 10000000;
    int32_t v = deg * 10000000 + min5 * 10 / 6; // min * 1e5 * 1e7 / (60 * 1e5)
    if (hemi && (*hemi == 'S' || *hemi == 'W')) v = -v;
    return v;
}

static void nmea_line(uint32_t now) {
    const char *t = nl + 2;                     // after "GP" / "GN" ...
    if (t[0] == 'G' && t[1] == 'G' && t[2] == 'A') {
        int q = (int)num(field(6), 0);
        gps.sats = (uint8_t)num(field(7), 0);
        gps.fix = q > 0 ? 3 : 0;
        if (q > 0) {
            gps.lat = coord(field(2), field(3));
            gps.lon = coord(field(4), field(5));
            gps.alt_m = num(field(9), 0);
        }
        gps.last_ms = now;
        gps.msgs++;
        gps.fresh = 1;
    } else if (t[0] == 'R' && t[1] == 'M' && t[2] == 'C') {
        const char *st = field(2);
        if (st && *st == 'A') {
            uint32_t kn100 = (uint32_t)num(field(7), 2);
            gps.spd = (uint16_t)(kn100 * 1852u / 10000u);           // knots -> km/h * 10
            gps.hdg = (uint16_t)((uint32_t)num(field(8), 2) % 36000u);
        }
    }
}

static void nmea_byte(uint8_t c, uint32_t now) {
    if (c == '$') { nst = 1; nn = 0; ncs = 0; return; }
    if (nst == 1) {
        if (c == '*') { nst = 2; nl[nn] = 0; return; }
        if (c < 32 || nn >= sizeof nl - 1) { nst = 0; return; }
        nl[nn++] = (char)c; ncs ^= c;
    } else if (nst == 2) {
        int v = hexv((char)c); if (v < 0) { nst = 0; return; }
        nrx = (uint8_t)(v << 4); nst = 3;
    } else if (nst == 3) {
        int v = hexv((char)c); nst = 0;
        if (v >= 0 && (uint8_t)(nrx | v) == ncs && nn > 5) nmea_line(now);
    }
}

// ---------- control ----------
static void set_baud(uint32_t b) { uart_set_baud(&uart2, b); det = udet = 0; us = 0; nst = 0; }

void gps_init(uint32_t now) {
    gps.mode = GPS_SEARCH;
    bi = 0; rounds = 0;
    set_baud(BAUDS[0]);
    t_step = now;
}

static void start_config(uint32_t now) {
    gps.mode = GPS_CONFIG;
    found_once = 1;
    cfg_step = 0;
    t_step = now;
    // at the original baud rate: UART1 115200 Bd, input UBX+NMEA, output UBX
    puts_("$PUBX,41,1,0003,0001,115200,0*1E\r\n");
    valset(0x40520001u, 115200u, 4);                    // CFG-UART1-BAUDRATE (M10)
}

void gps_poll(uint32_t now) {
    int c;
    while ((c = uart_getc(&uart2)) >= 0) {
        uint8_t d = (uint8_t)c;
        if (gps.mode == GPS_SEARCH) {
            int r = detect_byte(d);
            if (r) { gps.baud = BAUDS[bi]; start_config(now); }
        } else if (gps.mode == GPS_NMEA || (gps.mode == GPS_CONFIG && cfg_step >= 5)) {
            nmea_byte(d, now);
        } else if (gps.mode == GPS_UBX || (gps.mode == GPS_CONFIG && cfg_step >= 2)) {
            ubx_byte(d, now);
        }
    }

    // actual position rate (for INFO)
    static uint32_t t_hz, m_hz;
    if (now - t_hz >= 2000) { gps.hz = (uint8_t)((gps.msgs - m_hz) / 2u); m_hz = gps.msgs; t_hz = now; }

    switch (gps.mode) {
    case GPS_SEARCH:
        if (now - t_step >= DWELL_MS) {
            t_step = now;
            if (++bi >= NBAUD) {
                bi = 0;
                if (++rounds >= SEARCH_ROUNDS && !found_once) { gps.mode = GPS_NONE; set_baud(BAUDS[0]); return; }
            }
            set_baud(BAUDS[bi]);
        }
        break;
    case GPS_CONFIG:
        if (cfg_step == 0 && uart_tx_idle(&uart2) && now - t_step >= 120) {
            set_baud(115200); cfg_step = 1; t_step = now;
        } else if (cfg_step == 1 && now - t_step >= 150) {
            static const uint8_t rate[6] = { 100, 0, 1, 0, 1, 0 };   // CFG-RATE: 100 ms, nav 1, GPS time
            static const uint8_t msg[3] = { 0x01, 0x07, 1 };         // CFG-MSG: NAV-PVT every solution
            ubx_send(0x06, 0x08, rate, 6);
            ubx_send(0x06, 0x01, msg, 3);
            valset(0x30210001u, 100u, 2);                            // CFG-RATE-MEAS (M10)
            valset(0x20910007u, 1u, 1);                              // CFG-MSGOUT-UBX_NAV_PVT_UART1 (M10)
            cfg_step = 2; t_step = now;
        } else if (cfg_step == 2 && now - t_step >= UBX_WAIT_MS) {
            // no UBX answer -> try CASIC (ATGM336H etc., AT6558): back to the original
            // baud rate, $PCAS01,5 = 115200 Bd (enum 0-5 = 4800..115200, gpsd driver_casic.h)
            set_baud(gps.baud);
            nmea_cmd("PCAS01,5");
            cfg_step = 3; t_step = now;
        } else if (cfg_step == 3 && uart_tx_idle(&uart2) && now - t_step >= 120) {
            set_baud(115200); cfg_step = 4; t_step = now;
        } else if (cfg_step == 4 && now - t_step >= 150) {
            nmea_cmd("PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0");   // GGA + RMC only (Meshtastic GPS.cpp)
            nmea_cmd("PCAS02,100");                         // fix every 100 ms (Betaflight #12008)
            cfg_step = 5; t_step = now; gps.msgs = 0;
        } else if (cfg_step == 5 && gps.msgs >= 2) {
            gps.mode = GPS_NMEA; casic = 1;                 // answers at 115200 -> CASIC
            t_rate = now; rate_msgs = gps.msgs;
        } else if (cfg_step == 5 && now - t_step >= 2500) {
            // not CASIC either: generic NMEA GPS at the original baud rate
            set_baud(gps.baud);
            gps.mode = GPS_NMEA;
            gps.last_ms = now;
        }
        break;
    case GPS_NMEA:
        // CASIC: measure the rate after 3 s; still 1 Hz -> one hot restart
        // ($PCAS10,0, Betaflight sends it after $PCAS02), the RAM settings are kept
        if (casic && t_rate && now - t_rate >= 3000) {
            uint32_t n = gps.msgs - rate_msgs;
            t_rate = 0;
            if (n < 9 && !casic_rst) { casic_rst = 1; nmea_cmd("PCAS02,100"); nmea_cmd("PCAS10,0"); }
        }
        // fallthrough
    case GPS_UBX:
        if (now - gps.last_ms > LOST_MS) {                  // lost -> search again
            gps.fix = 0; gps.sats = 0;
            gps.mode = GPS_SEARCH; bi = 0; rounds = 0;
            set_baud(BAUDS[0]); t_step = now;
        }
        break;
    default:
        break;
    }
}

static unsigned tput(char *b, unsigned i, unsigned sz, const char *s) { while (*s && i < sz - 1) b[i++] = *s++; return i; }
static unsigned tnum(char *b, unsigned i, unsigned sz, uint32_t v) {
    char d[10]; int k = 0;
    do { d[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k && i < sz - 1) b[i++] = d[--k];
    return i;
}

void gps_text(char *b, unsigned sz) {
    unsigned i = 0;
    switch (gps.mode) {
    case GPS_SEARCH: i = tput(b, i, sz, found_once ? "lost, searching" : "searching"); break;
    case GPS_NONE:   i = tput(b, i, sz, "none (UART2 = PC)"); break;
    case GPS_CONFIG: i = tput(b, i, sz, "configuring"); break;
    default:
        i = tput(b, i, sz, gps.mode == GPS_UBX ? "UBX " : casic ? "CAS " : "NMEA ");
        i = tnum(b, i, sz, gps.sats); i = tput(b, i, sz, " sat ");
        i = tput(b, i, sz, gps.fix == 3 ? "3D " : gps.fix == 2 ? "2D " : "no fix ");
        i = tnum(b, i, sz, gps.hz); i = tput(b, i, sz, "Hz");
        break;
    }
    b[i] = 0;
}
