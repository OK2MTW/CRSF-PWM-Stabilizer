// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "attitude.h"

#define CAL_SAMPLES     512         // ~1 s at 500 Hz
#define CAL_SPREAD      80          // max. gyro spread at rest [LSB] (~2.4 dps)
#define ACC_SHIFT       10          // pull towards the accelerometer: 1/1024 per sample (~2 s)
#define G_SCALE         8           // gravity vector = accelerometer << 8 (1 g = 1 048 576)
#define DT_MAX_US       20000u

// atan(2^-i) in 1e-5 degree
static const int32_t ATAN_T[16] = {
    4500000, 2656505, 1403624, 712502, 357633, 178991, 89517, 44761,
    22381, 11191, 5595, 2798, 1399, 699, 350, 175 };

att_t att;

static int32_t G[3];
static uint8_t init;
static int32_t bias[3];
static int32_t cal_sum[3];
static int16_t cal_min[3], cal_max[3];
static uint16_t cal_n;

int32_t cordic_atan2(int32_t y, int32_t x, int32_t *mag) {
    int32_t off = 0;
    if (x < 0) { off = (y >= 0) ? 180 * ATT_DEG : -180 * ATT_DEG; x = -x; y = -y; }
    if (x == 0 && y == 0) { if (mag) *mag = 0; return 0; }
    int32_t a = 0;
    for (int i = 0; i < 16; i++) {
        int32_t xs = x >> i, ys = y >> i;
        if (y > 0) { x += ys; y -= xs; a += ATAN_T[i]; }
        else       { x -= ys; y += xs; a -= ATAN_T[i]; }
    }
    if (mag) *mag = (int32_t)(((int64_t)x * 39797) >> 16);   // / 1.64676 (CORDIC gain)
    a += off;
    if (a > 180 * ATT_DEG) a -= 360 * ATT_DEG;
    if (a <= -180 * ATT_DEG) a += 360 * ATT_DEG;
    return a;
}

void att_reset(void) {
    cal_n = 0;
    att.cal_done = 0;
    init = 0;
}

static void calibrate(const int16_t g[3]) {
    if (cal_n == 0) {
        for (int i = 0; i < 3; i++) { cal_sum[i] = 0; cal_min[i] = cal_max[i] = g[i]; }
    }
    for (int i = 0; i < 3; i++) {
        cal_sum[i] += g[i];
        if (g[i] < cal_min[i]) cal_min[i] = g[i];
        if (g[i] > cal_max[i]) cal_max[i] = g[i];
        if (cal_max[i] - cal_min[i] > CAL_SPREAD) { cal_n = 0; return; }   // movement -> restart
    }
    if (++cal_n >= CAL_SAMPLES) {
        for (int i = 0; i < 3; i++) bias[i] = cal_sum[i] / CAL_SAMPLES;
        att.cal_done = 1;
    }
}

void att_update(const mpu_raw_t *r, uint32_t dt_us) {
    const int16_t g[3] = { r->gx, r->gy, r->gz };
    const int32_t A[3] = { r->ax, r->ay, r->az };

    if (!att.cal_done) calibrate(g);

    int32_t w[3];
    for (int i = 0; i < 3; i++) {
        w[i] = att.cal_done ? g[i] - bias[i] : 0;
        att.rate[i] = (int16_t)w[i];
    }

    uint32_t a2 = (uint32_t)(A[0] * A[0]) + (uint32_t)(A[1] * A[1]) + (uint32_t)(A[2] * A[2]);
    const uint32_t g2 = (uint32_t)MPU_ACC_1G * MPU_ACC_1G;
    att.acc_ok = a2 > g2 / 16u * 9u && a2 < g2 / 16u * 25u;     // 0.75-1.25 g

    if (!init || !att.cal_done) {
        for (int i = 0; i < 3; i++) G[i] = A[i] << G_SCALE;     // accelerometer only until calibrated
        init = 1;
    } else {
        // Rotate the gravity vector by the gyro: dG/dt = G x w.
        // w [LSB] -> rad/s: 1/32.8 * pi/180 = 5.3211e-4; * dt [us] * 1e-6 -> * 585 / 2^40
        if (dt_us > DT_MAX_US) dt_us = DT_MAX_US;
        int64_t c0 = (int64_t)G[1] * w[2] - (int64_t)G[2] * w[1];
        int64_t c1 = (int64_t)G[2] * w[0] - (int64_t)G[0] * w[2];
        int64_t c2 = (int64_t)G[0] * w[1] - (int64_t)G[1] * w[0];
        int64_t k = (int64_t)dt_us * 585;
        G[0] += (int32_t)((c0 * k) >> 40);
        G[1] += (int32_t)((c1 * k) >> 40);
        G[2] += (int32_t)((c2 * k) >> 40);
        if (att.acc_ok)
            for (int i = 0; i < 3; i++) G[i] += ((A[i] << G_SCALE) - G[i]) >> ACC_SHIFT;
    }

    int32_t m;
    for (int i = 0; i < 3; i++) att.g[i] = G[i] >> G_SCALE;
    att.roll = cordic_atan2(G[1], G[2], &m);
    att.pitch = cordic_atan2(G[0], m, 0);
}
