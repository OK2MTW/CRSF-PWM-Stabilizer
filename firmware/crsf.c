// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "crsf.h"
#include "modid.h"
#include "board.h"
#include "systime.h"
#include "params.h"

volatile uint16_t crsf_ch_us[16];
volatile uint32_t crsf_rc_ms;
volatile uint32_t crsf_rc_count;
uart_t *crsf_active;
uint8_t crsf_command;
uart_t *crsf_command_uart;
uint16_t crsf_command_arg;

uint8_t crc8(uint8_t poly, uint8_t crc, const uint8_t *d, unsigned n) {
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ poly) : (uint8_t)(crc << 1);
    }
    return crc;
}

void crsf_send(uart_t *u, uint8_t type, const uint8_t *payload, uint8_t n) {
    uint8_t f[64];
    if (n > 60) return;
    f[0] = CRSF_SYNC;
    f[1] = (uint8_t)(n + 2);
    f[2] = type;
    for (uint8_t i = 0; i < n; i++) f[3 + i] = payload[i];
    f[3 + n] = crc8(0xD5, 0, &f[2], n + 1u);
    uart_write(u, f, n + 4u);
}

void crsf_send_battery(uart_t *u, uint16_t dv, uint16_t da, uint32_t mah, uint8_t pct) {
    uint8_t p[8] = {
        (uint8_t)(dv >> 8), (uint8_t)dv,
        (uint8_t)(da >> 8), (uint8_t)da,
        (uint8_t)(mah >> 16), (uint8_t)(mah >> 8), (uint8_t)mah,
        pct };
    crsf_send(u, CRSF_FRAME_BATTERY, p, sizeof p);
}

void crsf_send_text(uart_t *u, const char *s) {
    uint8_t p[24];
    uint8_t n = 0;
    while (s[n] && n < sizeof p - 1) { p[n] = (uint8_t)s[n]; n++; }
    p[n++] = 0;
    crsf_send(u, CRSF_FRAME_FLIGHT_MODE, p, n);
}

void crsf_send_attitude(uart_t *u, int16_t pitch, int16_t roll, int16_t yaw) {
    uint8_t p[6] = {
        (uint8_t)((uint16_t)pitch >> 8), (uint8_t)pitch,
        (uint8_t)((uint16_t)roll >> 8),  (uint8_t)roll,
        (uint8_t)((uint16_t)yaw >> 8),   (uint8_t)yaw };
    crsf_send(u, CRSF_FRAME_ATTITUDE, p, sizeof p);
}

// 0x32 Command reply: dest EA, orig C8, A5, sub, data, crcBA (poly 0xBA)
void crsf_cmd_reply(uart_t *u, uint8_t sub, const uint8_t *d, uint8_t n) {
    uint8_t p[48];
    if (n > 40) return;
    p[0] = 0xEA; p[1] = CRSF_ADDR_SELF; p[2] = CMD_ID_FCIO; p[3] = sub;
    for (uint8_t i = 0; i < n; i++) p[4 + i] = d[i];
    uint8_t t = CRSF_FRAME_COMMAND;
    uint8_t c = crc8(0xBA, 0, &t, 1);
    p[4 + n] = crc8(0xBA, c, p, n + 4u);
    crsf_send(u, CRSF_FRAME_COMMAND, p, n + 5u);
}

// reply to the module ID commands: status, ID (LE), free OTP double words, 96-bit UID
void crsf_id_reply(uart_t *u, uint8_t sub, uint8_t status) {
    uint8_t d[16];
    uint16_t id = modid_get();
    d[0] = status; d[1] = (uint8_t)id; d[2] = (uint8_t)(id >> 8); d[3] = (uint8_t)modid_free();
    modid_uid(&d[4]);
    crsf_cmd_reply(u, sub, d, sizeof d);
}

unsigned crsf_bl_version(void) {
    const volatile uint8_t *b = (const volatile uint8_t *)BL_INFO_ADDR;
    return (b[0] == 'F' && b[1] == 'C' && b[2] == 'B' && b[3] == 'L') ? b[4] : 0;
}

// 0x02 GPS: lat, lon int32 1e-7 deg, speed km/h*10, course 0.01 deg, altitude m+1000, satellites (BE)
void crsf_send_gps(uart_t *u, int32_t lat, int32_t lon, uint16_t spd, uint16_t hdg, int32_t alt_m, uint8_t sats) {
    int32_t a = alt_m + 1000;
    if (a < 0) a = 0;
    if (a > 65535) a = 65535;
    uint8_t p[15] = {
        (uint8_t)((uint32_t)lat >> 24), (uint8_t)((uint32_t)lat >> 16), (uint8_t)((uint32_t)lat >> 8), (uint8_t)lat,
        (uint8_t)((uint32_t)lon >> 24), (uint8_t)((uint32_t)lon >> 16), (uint8_t)((uint32_t)lon >> 8), (uint8_t)lon,
        (uint8_t)(spd >> 8), (uint8_t)spd, (uint8_t)(hdg >> 8), (uint8_t)hdg,
        (uint8_t)(a >> 8), (uint8_t)a, sats };
    crsf_send(u, 0x02, p, sizeof p);
}

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static void send_device_info(uart_t *u, uint8_t dest) {
    uint8_t p[40];
    uint8_t n = 0;
    p[n++] = dest;
    p[n++] = CRSF_ADDR_SELF;
    for (const char *s = FW_NAME; *s; s++) p[n++] = (uint8_t)*s;
    p[n++] = 0;
    put32(&p[n], FW_SERIAL); n += 4;                          // serial number "MSTB"
    put32(&p[n], REG(DBGMCU_IDCODE) & 0xFFFu); n += 4;         // HW: chip ID
    put32(&p[n], (FW_VERSION_MAJ << 16) | (FW_VERSION_MIN << 8) | FW_VERSION_PAT); n += 4;
    p[n++] = PARAM_COUNT;                                      // parameter count
    p[n++] = 0;                                                // parameter version
    crsf_send(u, CRSF_FRAME_DEVICE_INFO, p, n);
}

static void handle(crsf_port_t *p) {
    uint8_t type = p->buf[0];
    const uint8_t *pl = &p->buf[1];
    uint8_t n = (uint8_t)(p->len - 2);      // payload length

    switch (type) {
    case CRSF_FRAME_RC_CHANNELS: {
        if (n < 22) break;
        uint32_t bits = 0; unsigned nb = 0, k = 0;
        for (unsigned ch = 0; ch < 16; ch++) {
            while (nb < 11) { bits |= (uint32_t)pl[k++] << nb; nb += 8; }
            int v = (int)(bits & 0x7FFu);
            bits >>= 11; nb -= 11;
            crsf_ch_us[ch] = (uint16_t)(1500 + ((v - 992) * 5) / 8);
        }
        crsf_rc_ms = millis();
        crsf_rc_count++;
        crsf_active = p->uart;
        break;
    }
    case CRSF_FRAME_DEVICE_PING:
        if (n >= 2 && (pl[0] == 0x00 || pl[0] == CRSF_ADDR_SELF)) send_device_info(p->uart, pl[1]);
        break;
    case CRSF_FRAME_PARAM_READ:
        params_read(p->uart, pl, n);
        break;
    case CRSF_FRAME_PARAM_WRITE:
        params_write(p->uart, pl, n);
        break;
    case CRSF_FRAME_COMMAND:
        // dest, orig, Command_ID, payload..., CRC8 (poly 0xBA over type..payload)
        if (n >= 5 && pl[0] == CRSF_ADDR_SELF && pl[2] == CMD_ID_FCIO &&
            crc8(0xBA, 0, p->buf, n) == pl[n - 1]) {
            if (pl[3] == CMD_FCIO_PING) {               // reply right away: application, FW version, FCBL version
                // ... then device byte and module ID (LE, 0 = none), added in 1.1.0
                uint16_t id = modid_get();
                uint8_t d[8] = { 0, FW_VERSION_MAJ, FW_VERSION_MIN, FW_VERSION_PAT, (uint8_t)crsf_bl_version(),
                                 DEVICE_BYTE, (uint8_t)id, (uint8_t)(id >> 8) };
                crsf_cmd_reply(p->uart, 0x90, d, sizeof d);
            } else if (pl[3] == CMD_FCIO_ID_GET) {
                crsf_id_reply(p->uart, 0xB0, 0);
            } else {
                if (pl[3] == CMD_FCIO_ID_SET)       // payload: id lo, id hi, 'I', 'D'
                    crsf_command_arg = (n >= 9 && pl[6] == 'I' && pl[7] == 'D') ? (uint16_t)(pl[4] | pl[5] << 8) : 0;
                crsf_command = pl[3];
                crsf_command_uart = p->uart;
            }
        }
        break;
    default:
        break;
    }
}

void crsf_poll(crsf_port_t *p) {
    int c;
    while ((c = uart_getc(p->uart)) >= 0) {
        uint8_t d = (uint8_t)c;
        switch (p->state) {
        case 0:
            if (d == CRSF_SYNC || d == 0xEE || d == 0xEA || d == 0xEC) p->state = 1;
            break;
        case 1:
            if (d < 2 || d > 62) { p->state = 0; break; }
            p->len = d; p->idx = 0; p->state = 2;
            break;
        case 2:
            p->buf[p->idx++] = d;
            if (p->idx >= p->len) {
                p->state = 0;
                if (crc8(0xD5, 0, p->buf, p->len - 1u) == p->buf[p->len - 1]) handle(p);
            }
            break;
        }
    }
}
