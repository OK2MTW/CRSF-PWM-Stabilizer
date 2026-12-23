// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "attitude.h"

#define CAL_SAMPLES     512         // ~1 s at 500 Hz
#define CAL_SPREAD      80          // max. gyro spread at rest [LSB] (~2.4 dps)
#define DT_MAX_US       20000u
#define ONE             (1L << 20)  // |G| = 1 g (accelerometer LSB << 8)

// --- parameters (verified by the simulation tools/att-sim, same as FlightControler FW 1.7.0) ---
// accelerometer in 1/1024 g, gyro in LSB (32.8 LSB = 1 dps), times in us
#define ACC_LPF_SHIFT   4           // accelerometer low-pass ~32 ms at 500 Hz (motor vibration)
#define ACC_GATE_LO     20          // | |a| - 1 g | below 0.02 g: full trust
#define ACC_GATE_HI     82          // above 0.08 g: none (0.3 g forward = 1.044 g)
#define RATE_GATE_LO    656         // rotation below 20 dps: full trust
#define RATE_GATE_HI    1968        // above 60 dps: none (turn, loop)
#define TURN_LO         98          // heading change below 3 dps = straight flight (roll from the accelerometer)
#define TURN_HI         328         // above 10 dps = turn: the accelerometer reads "level", roll from the gyro only
#define DYN_ACC         358         // shock / throw: | |a| - 1 g | above 0.35 g ...
#define DYN_HOLD_US     2500000     // ... gyro only for 2.5 s (also after a throttle burst)
#define THR_RISE_US     150         // throttle up by 150 us (~30 % of -100..100 %) ...
#define THR_WIN_US      500000      // ... within 0.5 s = climb-out
#define STILL_RATE      164         // at rest: below 5 dps ...
#define STILL_ACC       51          // ... and 0.05 g
#define GROUND_STILL_US 3000000     // no ARM / motor and at rest this long = on the ground again
#define ACC_MIN         307         // below 0.3 g the accelerometer has no direction

// correction [1/16 LSB] = e [Q14 rad] * K >> 12;   K = Kp [1/s] * 1879.3 * 16 / 16384 * 4096
#define K_GROUND        15034       // Kp 2.0: on the ground the error settles in ~0.5 s
#define K_ROLL          2255        // Kp 0.30: in flight roll ~3 s
#define K_PITCH         752         // Kp 0.10: in flight pitch ~10 s (spoiled by forward / backward acceleration)
#define CORR_MAX        1050        // in flight max. 2 dps per axis [1/16 LSB]
// gyro zero trim on the ground at rest, Ki 0.3 /s: bias [LSB << 16] -= e * dt_us * KI >> 20
#define KI_GROUND       2365
#define BIAS_TRIM       (98L << 16) // +-3 dps around the start-up calibration

// atan(2^-i) in 1e-5 degree
static const int32_t ATAN_T[16] = {
    4500000, 2656505, 1403624, 712502, 357633, 178991, 89517, 44761,
    22381, 11191, 5595, 2798, 1399, 699, 350, 175 };

att_t att;

static int32_t G[3];                // gravity (up) in sensor axes, |G| = ONE
static int32_t Af[3];               // low-pass accelerometer, LSB << 8
static uint8_t init;
static int32_t bias[3], bias0[3];   // gyro zero [LSB << 16]; bias0 = start-up calibration
static int32_t cal_sum[3];
static int16_t cal_min[3], cal_max[3];
static uint16_t cal_n;

static uint8_t ctrl_flight;         // from the main loop
static uint16_t ctrl_thr = 988;
static uint16_t thr_ref = 988;
static int32_t thr_win_us, hold_us, still_us;
static uint8_t in_flight;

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

static uint32_t isqrt32(uint32_t x) {
    uint32_t r = 0, b = 1u << 30;
    while (b > x) b >>= 2;
    while (b) {
        if (x >= r + b) { x -= r + b; r = (r >> 1) + b; }
        else r >>= 1;
        b >>= 2;
    }
    return r;
}

static int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
static int32_t absi(int32_t v) { return v < 0 ? -v : v; }
// linear weight 1024 at v <= lo ... 0 at v >= hi
static int32_t ramp_w(int32_t v, int32_t lo, int32_t hi) { return clampi((hi - v) * 1024 / (hi - lo), 0, 1024); }

void att_reset(void) {
    cal_n = 0;
    att.cal_done = 0;
    init = 0;
    in_flight = 0;
    hold_us = still_us = 0;
}

void att_set_ctrl(uint8_t flight, uint16_t thr_us) {
    ctrl_flight = flight;
    ctrl_thr = thr_us;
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
        for (int i = 0; i < 3; i++) bias[i] = bias0[i] = (int32_t)((int64_t)cal_sum[i] * 65536 / CAL_SAMPLES);
        att.cal_done = 1;
    }
}

static void angles(void) {
    int32_t m;
    for (int i = 0; i < 3; i++) att.g[i] = G[i] >> 8;
    att.roll = cordic_atan2(G[1], G[2], &m);
    att.pitch = cordic_atan2(G[0], m, 0);
}

void att_update(const mpu_raw_t *r, uint32_t dt_us) {
    const int16_t g[3] = { r->gx, r->gy, r->gz };
    const int32_t A[3] = { r->ax, r->ay, r->az };
    if (dt_us > DT_MAX_US) dt_us = DT_MAX_US;

    if (!att.cal_done) calibrate(g);

    // ---- accelerometer: low-pass, |a| [1/1024 g], unit vector U [Q14] ----
    uint32_t s = 0;
    for (int i = 0; i < 3; i++) {
        if (!init) Af[i] = A[i] << 8;
        else Af[i] += ((A[i] << 8) - Af[i]) >> ACC_LPF_SHIFT;
        int32_t a = Af[i] >> 10;
        s += (uint32_t)(a * a);
    }
    const int32_t aN = (int32_t)isqrt32(s);
    const int32_t dev = absi(aN - 1024);
    const int a_ok = aN >= ACC_MIN;
    int32_t U[3] = { 0, 0, 1 << 14 };
    if (a_ok) for (int i = 0; i < 3; i++) U[i] = (Af[i] << 4) / aN;

    // ---- gyro without bias [1/16 LSB] ----
    int32_t w16[3];
    uint32_t r2 = 0;
    for (int i = 0; i < 3; i++) {
        w16[i] = att.cal_done ? ((int32_t)g[i] << 4) - (bias[i] >> 12) : 0;
        int32_t w = w16[i] >> 4;
        att.rate[i] = (int16_t)clampi(w, -32768, 32767);
        r2 += (uint32_t)(w * w);
    }
    const int32_t rate = (int32_t)isqrt32(r2);

    if (!init || !att.cal_done) {                   // accelerometer only until calibrated
        for (int i = 0; i < 3; i++) G[i] = U[i] << 6;
        init = 1;
        att.aw = 100; att.acc_ok = 1; att.flight = 0; att.hold = 0;
        angles();
        return;
    }

    // ---- phase: on the ground / in flight ----
    const int still = rate < STILL_RATE && dev < STILL_ACC;
    if (!still) still_us = 0;
    else if (still_us < GROUND_STILL_US) still_us += (int32_t)dt_us;
    const int shock = dev > DYN_ACC;
    if (ctrl_flight || shock) in_flight = 1;        // ARM / motor / throw (also a glider without motor)
    else if (in_flight && still_us >= GROUND_STILL_US) in_flight = 0;

    // ---- gyro only after a shock / throw or a throttle burst ----
    if (shock) hold_us = DYN_HOLD_US;
    thr_win_us += (int32_t)dt_us;
    if (thr_win_us >= THR_WIN_US) { thr_ref = ctrl_thr; thr_win_us = 0; }
    if (ctrl_flight && ctrl_thr > thr_ref + THR_RISE_US) { hold_us = DYN_HOLD_US; thr_ref = ctrl_thr; thr_win_us = 0; }
    const int hold = hold_us > 0;
    if (hold) hold_us -= (int32_t)dt_us;

    // ---- trust in the accelerometer [0-1024] ----
    int32_t wt = (ramp_w(dev, ACC_GATE_LO, ACC_GATE_HI) * ramp_w(rate, RATE_GATE_LO, RATE_GATE_HI)) >> 10;
    if (!a_ok || (in_flight && hold)) wt = 0;

    // estimated gravity direction [Q14]
    const int32_t V[3] = { G[0] >> 6, G[1] >> 6, G[2] >> 6 };

    // turn: in a coordinated turn the accelerometer always reads "level" (gravity + centrifugal
    // force point along Z), so roll from the gyro only. Heading rate = rotation about vertical.
    const int32_t psi = absi((att.rate[0] * V[0] + att.rate[1] * V[1] + att.rate[2] * V[2]) >> 14);
    const int32_t wturn = ramp_w(psi, TURN_LO, TURN_HI);

    // error e = U x V [Q14 rad]: rotates the estimate towards the measured gravity
    int32_t c[3] = { 0, 0, 0 };
    if (wt > 0) {
        int32_t e[3] = { (U[1] * V[2] - U[2] * V[1]) >> 14,
                         (U[2] * V[0] - U[0] * V[2]) >> 14,
                         (U[0] * V[1] - U[1] * V[0]) >> 14 };
        // fast correction only on the ground at rest; a model moved by hand (or a steady glide
        // that looked like the ground) gets the weak flight correction
        if (in_flight || !still) {
            c[0] = clampi(((((e[0] * K_ROLL) >> 12) * wt) >> 10) * wturn >> 10, -CORR_MAX, CORR_MAX);
            c[1] = clampi((((e[1] * K_PITCH) >> 12) * wt) >> 10, -CORR_MAX, CORR_MAX);
            c[2] = clampi(((((e[2] * K_ROLL) >> 12) * wt) >> 10) * wturn >> 10, -CORR_MAX, CORR_MAX);
        } else {
            for (int i = 0; i < 3; i++) c[i] = (((e[i] * K_GROUND) >> 12) * wt) >> 10;
            for (int i = 0; i < 2; i++)             // gyro zero (roll / pitch; the accelerometer can't see yaw)
                    bias[i] = clampi(bias[i] - (int32_t)(((int64_t)e[i] * (int32_t)dt_us * KI_GROUND) >> 20),
                                     bias0[i] - BIAS_TRIM, bias0[i] + BIAS_TRIM);
        }
    }

    // ---- rotate the gravity vector: dG/dt = G x w ----
    // w [1/16 LSB] -> rad/s: 1/16 * 1/32.8 * pi/180; * dt [us] * 1e-6 -> * 585 / 2^44
    int32_t w[3];
    for (int i = 0; i < 3; i++) w[i] = w16[i] + c[i];
    int64_t x0 = (int64_t)G[1] * w[2] - (int64_t)G[2] * w[1];
    int64_t x1 = (int64_t)G[2] * w[0] - (int64_t)G[0] * w[2];
    int64_t x2 = (int64_t)G[0] * w[1] - (int64_t)G[1] * w[0];
    const int64_t k = (int64_t)dt_us * 585;
    const int64_t rnd = 1LL << 41;
    G[0] += (int32_t)(((x0 >> 2) * k + rnd) >> 42);
    G[1] += (int32_t)(((x1 >> 2) * k + rnd) >> 42);
    G[2] += (int32_t)(((x2 >> 2) * k + rnd) >> 42);

    // ---- keep |G| = ONE (first-order renormalization) ----
    int64_t n2 = ((int64_t)G[0] * G[0] + (int64_t)G[1] * G[1] + (int64_t)G[2] * G[2]) >> 20;
    if (n2 < ONE / 2 || n2 > 2 * ONE) {
        for (int i = 0; i < 3; i++) G[i] = U[i] << 6;
    } else {
        const int64_t f = (3 * (int64_t)ONE - n2) >> 1;
        for (int i = 0; i < 3; i++) G[i] = (int32_t)(((int64_t)G[i] * f + (1L << 19)) >> 20);
    }

    att.aw = (uint8_t)((wt * 100 + 512) >> 10);
    att.acc_ok = wt > 0;
    att.flight = in_flight;
    att.hold = (uint8_t)hold;
    angles();
}
