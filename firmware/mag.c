// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "mag.h"
#include "i2c.h"
#include "systime.h"
#include "settings.h"
#include "attitude.h"
#include "params.h"
#include "calib.h"

// Registers per the Honeywell HMC5883L datasheet
#define REG_CRA     0x00
#define REG_CRB     0x01
#define REG_MODE    0x02
#define REG_DATA    0x03            // X MSB, X LSB, Z MSB, Z LSB, Y MSB, Y LSB
#define REG_ID      0x0A            // "H43"
#define READ_MS     20u

enum { CS_READY = 0, CS_START = 1, CS_PROGRESS = 2, CS_CONFIRM_NEEDED = 3,
       CS_CONFIRM = 4, CS_CANCEL = 5 };

mag_t mag;

// 8 possible rotations of the chip relative to the MPU on the same board (proper rotations):
// sensor axis i = SG[k][i] * chip axis PM[k][i]
static const uint8_t PM[8][3] = { {0,1,2}, {1,0,2}, {0,1,2}, {1,0,2}, {0,1,2}, {1,0,2}, {0,1,2}, {1,0,2} };
static const int8_t  SG[8][3] = { {1,1,1}, {-1,1,1}, {-1,-1,1}, {1,-1,1},
                                  {1,-1,-1}, {1,1,-1}, {-1,1,-1}, {-1,-1,-1} };

static uint32_t t_read;

static void wait_ms(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) {} }

// mounting signs (same as sensor_correct in main.c)
static void mount_signs(int s[3]) {
    s[0] = s[1] = s[2] = 1;
    switch (cfg.mount) {
    case MOUNT_UP_AFT:   s[0] = -1; s[1] = -1; break;
    case MOUNT_DOWN_FWD: s[1] = -1; s[2] = -1; break;
    case MOUNT_DOWN_AFT: s[0] = -1; s[2] = -1; break;
    default: break;
    }
}

// vector in chip axes -> model axes for rotation k
static void to_body(const int32_t c[3], unsigned k, int32_t b[3]) {
    int ms[3];
    mount_signs(ms);
    for (int i = 0; i < 3; i++) b[i] = ms[i] * SG[k][i] * c[PM[k][i]];
}

int mag_init(void) {
    mag.ok = 0; mag.valid = 0;
    uint8_t id[3];
    if (i2c_read_regs(MAG_ADDR, REG_ID, id, 3) || id[0] != 'H' || id[1] != '4' || id[2] != '3') return -1;
    int e = 0;
    e |= i2c_write_reg(MAG_ADDR, REG_CRA, 0x78);       // 8 averages, 75 Hz, normal measurement
    e |= i2c_write_reg(MAG_ADDR, REG_CRB, 0x20);       // +-1.3 Ga, 1090 LSB/Ga
    e |= i2c_write_reg(MAG_ADDR, REG_MODE, 0x00);      // continuous measurement
    if (e) return -2;
    wait_ms(10);
    mag.ok = 1;
    return 0;
}

// ================= calibration by rotation =================
#define MC_SPAN      700            // min. axis span [LSB] (field in Central Europe ~0.49 Ga = ~530 LSB, span ~1060)
#define MC_NROT      150            // min. samples while rotating (axis detection)
#define MC_RATE      1000           // rotation above ~30 deg/s (sum of |gyro| in LSB)
#define MC_TIMEOUT   120000u

static uint8_t  mc_run;
static uint32_t mc_t, mc_info_t, mc_prev_t;
static int16_t  mc_min[3], mc_max[3];
static int32_t  mc_prev[3];
static uint8_t  mc_have_prev;
static uint32_t mc_err[8];
static uint16_t mc_nrot;
static char     mc_txt[24];

static void mc_set(uint8_t st, const char *s) { param_cmd_set(CMD_MCAL, st, s); }

void mag_cmd(unsigned action) {
    if (action == CS_START) {
        mc_run = 0;
        mc_set(CS_CONFIRM_NEEDED, mag.ok ? "OK, rotate the model" : "No compass, OK");
    } else if (action == CS_CONFIRM) {
        if (!mag.ok || param_cmd_info_is(CMD_MCAL, "Done, saved. OK") ||
            param_cmd_info_is(CMD_MCAL, "No compass, OK")) { mc_set(CS_READY, ""); return; }
        mc_run = 1;
        mc_t = mc_info_t = millis();
        mc_have_prev = 0; mc_nrot = 0;
        for (int i = 0; i < 8; i++) mc_err[i] = 0;
        for (int i = 0; i < 3; i++) mc_min[i] = mc_max[i] = mag.raw[i];
        mc_set(CS_PROGRESS, "Rotate in all axes");
    } else if (action == CS_CANCEL) {
        mc_run = 0;
        mc_set(CS_READY, "");
    }
}

void mag_cal_tick(uint32_t now) {
    if (mc_run && now - mc_t > MC_TIMEOUT) { mc_run = 0; mc_set(CS_CONFIRM_NEEDED, "Timed out, OK"); }
}

static unsigned pct(int i) {
    int32_t p = ((int32_t)mc_max[i] - mc_min[i]) * 100 / MC_SPAN;
    return p > 99 ? 99u : (unsigned)p;
}

static void mc_sample(uint32_t now) {
    int32_t c[3] = { mag.raw[0], mag.raw[1], mag.raw[2] };
    int span_ok = 1;
    for (int i = 0; i < 3; i++) {
        if (c[i] < mc_min[i]) mc_min[i] = (int16_t)c[i];
        if (c[i] > mc_max[i]) mc_max[i] = (int16_t)c[i];
        if (mc_max[i] - mc_min[i] < MC_SPAN) span_ok = 0;
    }
    // axis rotation detection: the field change must match the gyro rotation (dB/dt = B x w)
    int32_t w[3] = { att.rate[0], att.rate[1], att.rate[2] };
    int32_t wsum = (w[0] < 0 ? -w[0] : w[0]) + (w[1] < 0 ? -w[1] : w[1]) + (w[2] < 0 ? -w[2] : w[2]);
    uint32_t dt = now - mc_prev_t;
    int half = (mc_max[0] - mc_min[0] >= MC_SPAN / 2) && (mc_max[1] - mc_min[1] >= MC_SPAN / 2) &&
               (mc_max[2] - mc_min[2] >= MC_SPAN / 2);
    if (mc_have_prev && half && wsum > MC_RATE && dt > 0 && dt < 60) {
        int32_t d[3], m[3];
        for (int i = 0; i < 3; i++) {
            d[i] = c[i] - mc_prev[i];                                   // the offset cancels out
            m[i] = (c[i] + mc_prev[i]) / 2 - (mc_min[i] + mc_max[i]) / 2;   // offset estimate
        }
        for (unsigned k = 0; k < 8; k++) {
            int32_t bd[3], bm[3];
            to_body(d, k, bd);
            to_body(m, k, bm);
            // prediction: (B x w) * dt; w in LSB (32.8 LSB = 1 deg/s) -> rad: / 1 879 350 per ms
            int64_t p0 = ((int64_t)bm[1] * w[2] - (int64_t)bm[2] * w[1]) * (int32_t)dt / 1879350;
            int64_t p1 = ((int64_t)bm[2] * w[0] - (int64_t)bm[0] * w[2]) * (int32_t)dt / 1879350;
            int64_t p2 = ((int64_t)bm[0] * w[1] - (int64_t)bm[1] * w[0]) * (int32_t)dt / 1879350;
            int64_t e0 = bd[0] - p0, e1 = bd[1] - p1, e2 = bd[2] - p2;
            mc_err[k] += (uint32_t)((e0 < 0 ? -e0 : e0) + (e1 < 0 ? -e1 : e1) + (e2 < 0 ? -e2 : e2));
        }
        mc_nrot++;
    }
    for (int i = 0; i < 3; i++) mc_prev[i] = c[i];
    mc_have_prev = 1;
    mc_prev_t = now;

    if (span_ok && mc_nrot >= MC_NROT) {
        unsigned best = 0, second = 1;
        if (mc_err[1] < mc_err[0]) { best = 1; second = 0; }
        for (unsigned k = 2; k < 8; k++) {
            if (mc_err[k] < mc_err[best]) { second = best; best = k; }
            else if (mc_err[k] < mc_err[second]) second = k;
        }
        mc_run = 0;
        if ((uint64_t)mc_err[best] * 10 > (uint64_t)mc_err[second] * 8) {   // axes ambiguous
            mc_set(CS_CONFIRM_NEEDED, "Unclear, retry OK");
            return;
        }
        int32_t avg = ((mc_max[0] - mc_min[0]) + (mc_max[1] - mc_min[1]) + (mc_max[2] - mc_min[2])) / 3;
        for (int i = 0; i < 3; i++) {
            cfg.mag_off[i] = (int16_t)((mc_min[i] + mc_max[i]) / 2);
            cfg.mag_scale[i] = (int16_t)(avg * 4096 / (mc_max[i] - mc_min[i]));
        }
        cfg.mag_map = (uint8_t)best;
        cfg.mag_valid = 1;
        settings_changed();
        mc_set(CS_CONFIRM_NEEDED, "Done, saved. OK");
        return;
    }
    if (now - mc_info_t >= 300) {
        mc_info_t = now;
        // "Rot X80 Y45 Z99 R60": axis span in %, R = rotation samples in %
        unsigned n = 0;
        const char *h = "Rot";
        while (*h) mc_txt[n++] = *h++;
        for (int i = 0; i < 3; i++) {
            unsigned p = pct(i);
            mc_txt[n++] = ' '; mc_txt[n++] = (char)('X' + i);
            mc_txt[n++] = (char)('0' + p / 10); mc_txt[n++] = (char)('0' + p % 10);
        }
        unsigned r = mc_nrot * 100u / MC_NROT; if (r > 99) r = 99;
        mc_txt[n++] = ' '; mc_txt[n++] = 'R';
        mc_txt[n++] = (char)('0' + r / 10); mc_txt[n++] = (char)('0' + r % 10);
        mc_txt[n] = 0;
        mc_set(CS_PROGRESS, mc_txt);
    }
}

// ================= heading =================
static void heading_update(void) {
    if (!cfg.mag_valid || cfg.mag_map > 7) { mag.valid = 0; return; }
    int32_t c[3], b[3];
    for (int i = 0; i < 3; i++) c[i] = ((int32_t)(mag.raw[i] - cfg.mag_off[i]) * cfg.mag_scale[i]) >> 12;
    to_body(c, cfg.mag_map, b);
    for (int i = 0; i < 3; i++) mag.body[i] = (int16_t)b[i];
    // U = gravity (accelerometer, up), E = B x U (east), N = U x E (north)
    const int32_t *U = att.g;
    int64_t E[3] = { (int64_t)b[1] * U[2] - (int64_t)b[2] * U[1],
                     (int64_t)b[2] * U[0] - (int64_t)b[0] * U[2],
                     (int64_t)b[0] * U[1] - (int64_t)b[1] * U[0] };
    int64_t nx = U[1] * E[2] - U[2] * E[1];                 // N.x
    int64_t ex = E[0] * 4096;                               // E.x * |U| (|U| ~ 1 g = 4096)
    while (ex > (1 << 20) || ex < -(1 << 20) || nx > (1 << 20) || nx < -(1 << 20)) { ex >>= 1; nx >>= 1; }
    if (ex == 0 && nx == 0) { mag.valid = 0; return; }
    int32_t h = cordic_atan2((int32_t)ex, (int32_t)nx, 0) + (int32_t)cfg.mag_decl * ATT_DEG;
    if (h > 180 * ATT_DEG) h -= 360 * ATT_DEG;
    if (h <= -180 * ATT_DEG) h += 360 * ATT_DEG;
    mag.heading = h;
    mag.valid = 1;
}

int mag_tick(uint32_t now) {
    if (!mag.ok || now - t_read < READ_MS) return 0;
    t_read = now;
    uint8_t d[6];
    if (i2c_read_regs(MAG_ADDR, REG_DATA, d, 6)) { mag.errors++; return 1; }
    int16_t x = (int16_t)((d[0] << 8) | d[1]), z = (int16_t)((d[2] << 8) | d[3]), y = (int16_t)((d[4] << 8) | d[5]);
    if (x == -4096 || y == -4096 || z == -4096) { mag.errors++; return 1; }   // overflow
    mag.raw[0] = x; mag.raw[1] = y; mag.raw[2] = z;
    if (mc_run) mc_sample(now);
    heading_update();
    return 1;
}
