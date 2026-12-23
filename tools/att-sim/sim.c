// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Flight simulation of the attitude estimate (firmware/attitude.c): compares
// the old complementary filter (firmware up to 1.1.0) with the current one
// on typical manoeuvres. Same scenarios as tools/ahrs-sim in FlightControler.
//
//   gcc -O2 -o sim tools/att-sim/sim.c -lm && ./sim [--csv] [--bias N] [--vib N]
//
// Model: true attitude from Euler angles, speed V along the body X axis (no
// slip). Accelerometer = specific force (up) in body axes, body acceleration =
// (dV/dt, r*V, -q*V). Sensor values are integers as from the MPU-6050
// (4096 LSB/g, 32.8 LSB/dps), with noise, motor vibration by throttle and a
// residual gyro zero error.
#include "../../firmware/attitude.c"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double DT = 0.002, GRAV = 9.81;
static const double D2R = 0.017453292519943, R2D = 57.295779513082;

typedef struct { double roll, pitch, V, thr; int armed; } truth_t;
typedef void (*scenario_t)(double t, truth_t *s);

static double ramp(double t, double t0, double t1, double a, double b) {
    if (t <= t0) return a;
    if (t >= t1) return b;
    return a + (b - a) * (t - t0) / (t1 - t0);
}

// 1) hand launch: rest, ARM, throttle, throw (0 -> 9 m/s in 0.3 s), climb-out at 15 deg
static void sc_launch(double t, truth_t *s) {
    s->armed = t > 4; s->thr = t > 5 ? 100 : -100; s->roll = 0;
    if (t < 6) { s->V = 0; s->pitch = 0; return; }
    s->V = t < 6.3 ? ramp(t, 6, 6.3, 0, 9) : ramp(t, 6.3, 10, 9, 16);
    s->pitch = ramp(t, 6.3, 7.3, 0, 15);
    if (t > 14) s->pitch = ramp(t, 14, 15, 15, 0);
}
// 2) coordinated 30 deg turn (20 s)
static void sc_turn(double t, truth_t *s) {
    s->armed = 1; s->thr = 40; s->V = 15; s->pitch = 2;
    s->roll = t < 5 ? 0 : (t < 6 ? ramp(t, 5, 6, 0, 30) : (t < 26 ? 30 : ramp(t, 26, 27, 30, 0)));
}
// 3) long level acceleration 8 -> 26 m/s in 6 s (0.3 g), then braking 0.5 g
static void sc_accel(double t, truth_t *s) {
    s->armed = 1; s->thr = t < 11 ? 100 : -100; s->roll = 0; s->pitch = 0;
    s->V = t < 5 ? 8 : (t < 11 ? ramp(t, 5, 11, 8, 26) : (t < 14.7 ? ramp(t, 11, 14.7, 26, 8) : 8));
}
// 4) tail slide: steep 70 deg climb, speed lost, sliding back, the nose drops
static void sc_tail(double t, truth_t *s) {
    s->armed = 1; s->thr = t < 8 ? 100 : -100; s->roll = 0;
    s->pitch = t < 5 ? 0 : (t < 6 ? ramp(t, 5, 6, 0, 70) : (t < 9 ? 70 : (t < 10.5 ? ramp(t, 9, 10.5, 70, -60) : ramp(t, 10.5, 13, -60, 0))));
    s->V = t < 5 ? 15 : (t < 9 ? ramp(t, 5, 9, 15, -3) : (t < 10.5 ? ramp(t, 9, 10.5, -3, 5) : ramp(t, 10.5, 13, 5, 18)));
}
// 5) loop (circle in 3 s at 15 m/s)
static void sc_loop(double t, truth_t *s) {
    s->armed = 1; s->thr = 80; s->V = 15; s->roll = 0;
    s->pitch = (t > 5 && t < 8) ? (t - 5) / 3 * 360 : 0;
}
// 6) glider: DISARM in the air, steady glide -5 deg, gentle turns
static void sc_glide(double t, truth_t *s) {
    s->armed = t < 5; s->thr = -100; s->V = 12; s->pitch = -5;
    s->roll = 20 * sin(t * 0.3);
}
// 7) hand-launched glider without motor and without ARM (throw only)
static void sc_glider_throw(double t, truth_t *s) {
    s->armed = 0; s->thr = -100; s->roll = 0;
    if (t < 1) { s->V = 0; s->pitch = 0; return; }
    s->V = t < 1.25 ? ramp(t, 1, 1.25, 0, 12) : ramp(t, 1.25, 4, 12, 10);
    s->pitch = t < 1.25 ? ramp(t, 1, 1.25, 0, 10) : ramp(t, 1.25, 3, 10, -4);
    if (t > 8) s->roll = t < 9 ? ramp(t, 8, 9, 0, 25) : (t < 20 ? 25 : ramp(t, 20, 21, 25, 0));
}
// 8) 5 min flight: straight, 25 deg turns, climbs with throttle, descents without
static void sc_long(double t, truth_t *s) {
    s->armed = 1;
    int ph = ((int)t / 20) % 4; double u = fmod(t, 20);
    s->thr = ph == 2 ? 100 : (ph == 3 ? -100 : 40);
    s->V = ph == 2 ? ramp(u, 0, 5, 14, 18) : (ph == 3 ? ramp(u, 0, 5, 18, 13) : 14);
    s->pitch = ph == 2 ? ramp(u, 0, 2, 0, 12) - (u > 18 ? (u - 18) * 6 : 0) : (ph == 3 ? -6 + (u > 18 ? (u - 18) * 3 : 0) : 0);
    double b = ((int)t / 80) % 2 ? -25. : 25.;
    s->roll = ph == 1 ? (u < 2 ? ramp(u, 0, 2, 0, b) : (u > 18 ? ramp(u, 18, 20, b, 0) : b)) : 0;
}

static double g_bias_mul = 1, g_vib_mul = 1;
static unsigned long long rng_s = 1;
static double gauss(void) {         // Box-Muller, own LCG (reproducible on every platform)
    double u1, u2;
    rng_s = rng_s * 6364136223846793005ULL + 1442695040888963407ULL; u1 = ((rng_s >> 11) + 1.0) / 9007199254740993.0;
    rng_s = rng_s * 6364136223846793005ULL + 1442695040888963407ULL; u2 = (rng_s >> 11) / 9007199254740992.0;
    return sqrt(-2 * log(u1)) * cos(2 * 3.14159265358979 * u2);
}
static double wrap(double d) { while (d > 180) d -= 360; while (d < -180) d += 360; return d; }
static int16_t sat16(double v) { v = floor(v + 0.5); return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }

// old filter (attitude.c up to 1.1.0): gravity vector rotated by the gyro, pulled 1/1024 per sample
// towards the accelerometer when it reads 0.75-1.25 g
typedef struct { double G[3]; int init; } old_t;
static void old_update(old_t *o, const double a[3], const double w[3]) {
    if (!o->init) { for (int i = 0; i < 3; i++) o->G[i] = a[i]; o->init = 1; return; }
    double *G = o->G, c[3] = { G[1] * w[2] - G[2] * w[1], G[2] * w[0] - G[0] * w[2], G[0] * w[1] - G[1] * w[0] };
    for (int i = 0; i < 3; i++) G[i] += c[i] * DT;
    double n = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (n > 0.75 && n < 1.25) for (int i = 0; i < 3; i++) G[i] += (a[i] - G[i]) / 1024;
}

typedef struct { double max_roll, max_pitch; } result_t;

static result_t run(scenario_t sc, double T, int use_new, int csv, const char *name) {
    rng_s = 1;
    old_t of = { { 0 }, 0 };
    att_reset();
    truth_t p, s, start;
    memset(&start, 0, sizeof start);
    sc(0, &start);
    truth_t ground = { start.roll, start.pitch, 0, -100, 0 };   // on the ground in the start attitude
    p = ground;
    // residual zero error (temperature drift) after the 1 s start-up calibration
    const double gbias[3] = { 0.3 * g_bias_mul, -0.25 * g_bias_mul, 0.2 * g_bias_mul };
    double vib_ph = 0;
    result_t r = { 0, 0 };
    FILE *f = 0;
    if (csv && use_new) {
        char fn[96]; snprintf(fn, sizeof fn, "out-%s.csv", name); f = fopen(fn, "w");
        if (f) fprintf(f, "t,pitch,old,new,roll,oldr,newr,aw,fl,hold\n");
    }
    for (long i = 1; i * DT <= T; i++) {
        double t = i * DT;
        if (t < 5) s = ground; else sc(t - 5, &s);     // first 5 s at rest on the ground, then the manoeuvre
        double dphi = wrap(s.roll - p.roll) * D2R / DT, dth = wrap(s.pitch - p.pitch) * D2R / DT;
        double ph = s.roll * D2R, th = s.pitch * D2R, yaw_rate = 0;
        if (s.V > 3 && fabs(s.roll) > 0.1) yaw_rate = GRAV * tan(ph) / s.V;   // coordinated turn
        // body rates in FRD (x forward, y right, z down)
        double P = dphi - yaw_rate * sin(th);
        double Q = dth * cos(ph) + yaw_rate * sin(ph) * cos(th);
        double R = -dth * sin(ph) + yaw_rate * cos(ph) * cos(th);
        if (sc == sc_loop) { P = 0; Q = dth; R = 0; }   // pitch through +-90: Euler model invalid
        double dV = (s.V - p.V) / DT;
        double ab[3] = { dV, R * s.V, -Q * s.V };
        double gb[3] = { -sin(th), sin(ph) * cos(th), cos(ph) * cos(th) };
        double vib = s.thr > -90 ? 0.15 * g_vib_mul * (s.thr + 100) / 200 : 0;
        vib_ph += 2 * 3.14159265 * 37 * DT;
        double a_frd[3], w_frd[3];
        for (int k = 0; k < 3; k++) a_frd[k] = gb[k] - ab[k] / GRAV + 0.02 * gauss() + vib * sin(vib_ph + k);
        double tb[3] = { P, Q, R };
        for (int k = 0; k < 3; k++) w_frd[k] = tb[k] * R2D + (t > 1.5 ? gbias[k] : 0) + 0.15 * gauss() + vib * 4 * sin(vib_ph * 1.3 + k);
        // FRD -> model axes of the stabilizer (x forward, y left, z up; accelerometer = specific force up)
        double a[3] = { -a_frd[0], a_frd[1], a_frd[2] };
        double w[3] = { w_frd[0], -w_frd[1], -w_frd[2] };          // dps
        mpu_raw_t raw = { sat16(a[0] * 4096), sat16(a[1] * 4096), sat16(a[2] * 4096),
                          sat16(w[0] * 32.8), sat16(w[1] * 32.8), sat16(w[2] * 32.8), 0 };
        double ai[3] = { raw.ax / 4096.0, raw.ay / 4096.0, raw.az / 4096.0 };
        double wi[3] = { raw.gx / 32.8 * D2R, raw.gy / 32.8 * D2R, raw.gz / 32.8 * D2R };
        // the main loop: flight = ARM, throttle output
        uint16_t thr_us = s.armed ? (uint16_t)(988 + (s.thr + 100) / 200 * 1024) : 988;
        att_set_ctrl((uint8_t)s.armed, thr_us);
        att_update(&raw, 2000);
        old_update(&of, ai, wi);
        double old_r = atan2(of.G[1], of.G[2]) * R2D;
        double old_p = atan2(of.G[0], sqrt(of.G[1] * of.G[1] + of.G[2] * of.G[2])) * R2D;
        double new_r = att.roll / 1e5, new_p = att.pitch / 1e5;
        double est_r = use_new ? new_r : old_r, est_p = use_new ? new_p : old_p;
        int skip = sc == sc_loop && t > 10 && t < 13.5;            // Euler angles jump inside the loop
        double er = wrap(est_r - s.roll), ep = wrap(est_p - (sc == sc_loop ? wrap(s.pitch) : s.pitch));
        if (!skip && t > 4) {
            if (fabs(er) > r.max_roll) r.max_roll = fabs(er);
            if (fabs(ep) > r.max_pitch) r.max_pitch = fabs(ep);
        }
        if (f && i % 10 == 0)
            fprintf(f, "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d\n", t, s.pitch, old_p, new_p,
                    s.roll, old_r, new_r, att.aw, att.flight, att.hold);
        p = s;
    }
    if (f) fclose(f);
    return r;
}

int main(int argc, char **argv) {
    int csv = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--csv")) csv = 1;
        if (!strcmp(argv[i], "--bias") && i + 1 < argc) g_bias_mul = atof(argv[++i]);
        if (!strcmp(argv[i], "--vib") && i + 1 < argc) g_vib_mul = atof(argv[++i]);
    }
    printf("residual gyro zero x%.1f, vibration x%.1f\n", g_bias_mul, g_vib_mul);
    struct { const char *name; scenario_t sc; double T; } list[] = {
        { "hand-launch", sc_launch, 20 }, { "turn-30", sc_turn, 35 }, { "accel-brake", sc_accel, 20 },
        { "tail-slide", sc_tail, 18 }, { "loop", sc_loop, 15 }, { "glide-disarmed", sc_glide, 90 },
        { "glider-throw", sc_glider_throw, 30 }, { "long-5min", sc_long, 300 },
    };
    printf("%-16s | %21s | %21s\n", "manoeuvre", "old: roll/pitch max", "new: roll/pitch max");
    int fails = 0;
    for (unsigned i = 0; i < sizeof list / sizeof list[0]; i++) {
        result_t o = run(list[i].sc, list[i].T + 5, 0, 0, list[i].name);
        result_t n = run(list[i].sc, list[i].T + 5, 1, csv, list[i].name);
        printf("%-16s | %7.1f / %6.1f deg | %7.1f / %6.1f deg\n", list[i].name, o.max_roll, o.max_pitch, n.max_roll, n.max_pitch);
        if (n.max_pitch > 5 || n.max_roll > 5) fails++;
    }
    printf(fails ? "\nWARNING: %d manoeuvres with an error above 5 deg\n" : "\nall within 5 deg\n", fails);
    return fails ? 1 : 0;
}
