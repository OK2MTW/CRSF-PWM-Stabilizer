// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "stab.h"
#include "attitude.h"
#include "settings.h"
#include "crsf.h"

// 100 % gain = full deflection (512 us):
//   Stabilize AIL/ELE at 250 deg/s, RUD at 50 deg/s (as in the ESP32 project),
//   Level at an error of 15 deg.
// correction = rate[LSB] * gain[%] / K   (32.8 LSB = 1 deg/s)
#define K_RATE_RP   1602            // 100*250*32.8/512
#define K_RATE_Y    320             // 100*50*32.8/512
// correction = angle[1e-3 deg] * gain[%] / K   (15 000 * 100 / 512)
#define K_ANGLE     2930
#define RESC_LVL_IN     15000       // Rescue: level when the error is < 15 deg (1e-3 deg)...
#define RESC_LVL_OUT    30000       // ...lost above 30 deg
#define RESC_LVL_MS     1000u       // ...for 1 s

// ---- the whole flight from the throw to the landing (firmware 1.3.0) ----
#define SOFT_LIMIT      10000       // beyond a bank / pitch limit the outward stick fades out over 10 deg [1e-3 deg]
#define LAUNCH_ACC      512         // throw: forward acceleration above 0.5 g ...
#define LAUNCH_ACC_MS   60u         // ... for this long, motor above 20 %
#define LAUNCH_THR_US   1193
#define LAUNCH_FULL_MS  3000u       // full assistance, then fades out
#define LAUNCH_END_MS   5000u
#define LAUNCH_PITCH    6000        // Leveling after the throw: nose at least 6 deg up [1e-3 deg]
#define LAUNCH_UP_MAX   154         // ... with at most 30 % up elevator
#define LAUNCH_DOWN_MAX 77          // after the throw the stabilizer may push down by 15 % at most
#define LANDED_MS       3000u
#define LOAD_SOFT       3072        // load factor where the up correction starts to fade: 3 g ...
#define LOAD_HARD       4608        // ... and ends: 4.5 g
#define PULL_SOFT       1968        // the same by pitch rate (servo and sensor lag): 60 dps
#define PULL_HARD       4592        // 140 dps
#define DIVE_SOFT       (-25000)    // pitch below this: gentler pull ... [1e-3 deg]
#define DIVE_HARD       (-60000)    // ... 35 % here
#define SPIN_RATE       3936        // spin: yaw rate above 120 dps ...
#define SPIN_MS         300u

stab_out_t st;

static int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
static int32_t absi(int32_t v) { return v < 0 ? -v : v; }

static const uint8_t ST_CH[3] = { 0, 1, 3 };        // CH1 AIL, CH2 ELE, CH4 RUD

// stick normalized by the Self Check: -1000..1000
static int32_t stick_norm(int ax) {
    int32_t v = crsf_ch_us[ST_CH[ax]];
    int32_t mid = cfg.stick[ax][1], lo = cfg.stick[ax][0], hi = cfg.stick[ax][2];
    int32_t r = v >= mid ? (hi > mid ? (v - mid) * 1000 / (hi - mid) : 0)
                         : (mid > lo ? (v - mid) * 1000 / (mid - lo) : 0);
    return clampi(r, -1000, 1000);
}

// stick priority: 1000 with the stick released -> 0 at deflection prio[%]
static int32_t prio_factor(int ax) {
    int32_t p = cfg.prio[ax] < 10 ? 10 : cfg.prio[ax];
    return clampi(1000 - absi(stick_norm(ax)) * 100 / p, 0, 1000);
}

// function channel (1-16, 0 = off) -> us
static uint16_t ch_us(uint8_t ch) { return ch ? crsf_ch_us[(ch - 1u) & 15u] : 1500; }

static uint32_t resc_t;

// Launch assistance: motor running and a sustained forward acceleration (gravity removed).
// One launch per flight; ready again after DISARM or 3 s at rest with the motor off.
static void launch_run(int armed, uint32_t now) {
    static uint8_t active, flown, high;
    static uint32_t t_high, t_launch, t_still;
    const int motor = armed && st.thr_us > LAUNCH_THR_US;
    if (!att.still || motor) t_still = now;
    if (!armed || now - t_still >= LANDED_MS) { flown = active = high = 0; }
    if (!motor || flown || att.fwd < LAUNCH_ACC) high = 0;
    else if (!high) { high = 1; t_high = now; }
    else if (now - t_high >= LAUNCH_ACC_MS) { flown = active = 1; t_launch = now; }
    st.launch = 0;
    if (active) {
        uint32_t t = now - t_launch;
        if (t >= LAUNCH_END_MS) active = 0;
        else if (motor) st.launch = t <= LAUNCH_FULL_MS ? 1000 : (uint16_t)((LAUNCH_END_MS - t) / 2u);   // no motor = do not raise the nose
    }
}

void stab_run(int link_ok, int sens_ok, int armed, uint32_t now) {
    int acc = cfg.acc_valid != 0;
    uint8_t mode;
    st.req_level_nocal = 0;

    // ---- mode ----
    if (!link_ok) mode = (sens_ok && acc) ? M_FAILSAFE : M_OFF;
    else {
        uint16_t m = ch_us(cfg.ch_mode);
        // order: down Off, middle Level
        // (beginner), up Stabilize (experienced pilot, aerobatics)
        mode = m < 1300 ? M_OFF : m > 1700 ? M_STAB : M_LEVEL;
        if (cfg.ch_rescue && ch_us(cfg.ch_rescue) > 1700) mode = M_RESCUE;
        if ((mode == M_LEVEL || mode == M_RESCUE) && !acc) { mode = M_STAB; st.req_level_nocal = 1; }
        if (!sens_ok) mode = M_OFF;
    }
    if (mode != M_RESCUE) { st.rescue_level = 0; resc_t = now; }

    // ---- gain knob: -100 % (988 us) = 0, +100 % (2012 us) = full gain, linear
    //      (unlike the SR6, where center = 0) ----
    int32_t gk = 1000;
    if (cfg.ch_gain && link_ok) gk = clampi(((int32_t)ch_us(cfg.ch_gain) - 988) * 1000 / 1024, 0, 1000);
    if (mode == M_RESCUE || mode == M_FAILSAFE) gk = 1000;
    st.gain_k = (uint16_t)gk;

    // ---- pilot command [us from center] ----
    int32_t stick[3];
    for (int ax = 0; ax < 3; ax++) {
        if (!link_ok) stick[ax] = (int32_t)cfg.stick[ax][1] - 1500;          // center from the Self Check
        else stick[ax] = (int32_t)crsf_ch_us[ST_CH[ax]] - 1500;
    }
    if (mode == M_RESCUE) { stick[AX_AIL] = (int32_t)cfg.stick[AX_AIL][1] - 1500; stick[AX_ELE] = (int32_t)cfg.stick[AX_ELE][1] - 1500; }

    // ---- rates in the "command sense" ----
    int32_t rate[3] = { att.rate[0], att.rate[1], -(int32_t)att.rate[2] };   // roll right, nose down, nose right
    // ---- angles in 1e-3 deg in the "command sense" (roll right +, nose down +) ----
    int32_t ang[2] = { att.roll / 100, -(att.pitch / 100) };

    // trust in the angles: after a sensor outage only the rates are damped until the attitude settles.
    // Near vertical bank is undefined; elevator changes pitch only with the wings level (inverted it
    // would pull the nose to the ground) - level the wings first.
    const int32_t ka[2] = { att.conf * clampi(att.cos_pitch * 2, 0, 1024) / 1024,
                            att.conf * clampi(att.cos_roll, 0, 1024) / 1024 };
    launch_run(armed, now);
    if ((mode != M_LEVEL && mode != M_STAB) || !acc) st.launch = 0;

    // spin (Rescue, link loss only)
    static uint32_t spin_t;
    if (mode != M_RESCUE && mode != M_FAILSAFE) { st.spin = 0; spin_t = now; }
    else if (absi(rate[2]) < SPIN_RATE / 2) { st.spin = 0; spin_t = now; }
    else if (absi(rate[2]) < SPIN_RATE) { if (!st.spin) spin_t = now; }
    else if (now - spin_t >= SPIN_MS) st.spin = 1;

    int32_t corr[3] = { 0, 0, 0 };
    if (mode != M_OFF) {
        int full = (mode == M_RESCUE || mode == M_FAILSAFE);
        for (int ax = 0; ax < 3; ax++) {
            int32_t pf = full || (mode == M_RESCUE && ax == AX_RUD) ? 1000 : prio_factor(ax);
            if (!link_ok) pf = 1000;
            int32_t k = ax == AX_RUD ? K_RATE_Y : K_RATE_RP;
            int32_t c = -rate[ax] * cfg.g_stab[ax] / k;                       // damping
            int32_t lim_term = 0;
            if (ax != AX_RUD && mode != M_STAB) {
                // target: Level = offset; Rescue / no link = roll 0, pitch resc_pitch
                int32_t tgt = (ax == AX_AIL) ? (full ? 0 : cfg.offs[0] * 1000) : -(full ? cfg.resc_pitch : cfg.offs[1]) * 1000;
                int32_t e = ang[ax] - tgt;
                c += -e * cfg.g_lvl[ax] / K_ANGLE * ka[ax] / 1000;
                // angle limit: above the limit correct the excess regardless of stick priority
                int32_t lim = cfg.lim[ax] >= 10 ? cfg.lim[ax] * 1000 : 0;
                if (lim && !full) {
                    if (ang[ax] > lim) lim_term = -(ang[ax] - lim) * cfg.g_lvl[ax] / K_ANGLE * ka[ax] / 1000;
                    else if (ang[ax] < -lim) lim_term = -(ang[ax] + lim) * cfg.g_lvl[ax] / K_ANGLE * ka[ax] / 1000;
                    // beyond the limit also the stick that leads further out fades (Leveling)
                    int32_t over = ang[ax] > lim ? ang[ax] - lim : ang[ax] < -lim ? ang[ax] + lim : 0;
                    int32_t mid = (int32_t)cfg.stick[ax][1] - 1500, dev = stick[ax] - mid;
                    int32_t out = (cfg.corr_rev & (1u << ax)) ? -dev : dev;
                    if (over && ka[ax] > 300 && (over > 0) == (out > 0))
                        stick[ax] = mid + dev * (1000 - clampi(absi(over) * 1000 / SOFT_LIMIT, 0, 1000) * att.conf / 1000) / 1000;
                }
            }
            c = c * pf / 1000 * gk / 1000 + lim_term * gk / 1000;
            // Stabilization after a throw: level the wings too (motor torque), then only the rates again
            if (st.launch && mode == M_STAB && ax == AX_AIL)
                c -= ang[ax] * cfg.g_lvl[ax] / K_ANGLE * ka[ax] / 1000 * pf / 1000 * st.launch / 1000;
            if (ax == AX_ELE) {
                if (st.launch) {                    // command sense: - = nose up
                    int32_t err = LAUNCH_PITCH + ang[AX_ELE];                 // how much below 6 deg up
                    if (err > 0) c -= clampi(err * 100 / K_ANGLE, 0, LAUNCH_UP_MAX) * pf / 1000 * ka[1] / 1000 * st.launch / 1000;
                    c = clampi(c, -512, 512 + (LAUNCH_DOWN_MAX - 512) * st.launch / 1000);
                }
                {                                   // pulling out of a dive must not break the wing:
                    static int32_t load_k = 1000;   // fast down, slow back (no oscillation)
                    int32_t k = clampi((LOAD_HARD - att.load) * 1000 / (LOAD_HARD - LOAD_SOFT), 0, 1000);
                    if (att.load > 1536) {
                        int32_t kr = clampi((PULL_HARD + rate[AX_ELE]) * 1000 / (PULL_HARD - PULL_SOFT), 0, 1000);
                        if (kr < k) k = kr;
                    }
                    int32_t dive = 1000 - clampi((DIVE_SOFT + ang[AX_ELE]) * 650 / (DIVE_SOFT - DIVE_HARD), 0, 650);
                    if (dive < k) k = dive;         // steep dive = high speed: start gently
                    if (k < load_k) load_k = k;
                    else if (load_k < k) load_k += (now & 1u) ? 2 : 1;      // 1.5 /s
                    if (c < 0) c = c * load_k / 1000;
                }
                if (st.spin && c < 0) c = 0;        // stop the rotation with the rudder first, do not pull
            }
            if (st.spin && ax == AX_AIL) c = 0;     // stalled wing: ailerons make the spin worse
            c = clampi(c, -512, 512);
            if (cfg.corr_rev & (1u << ax)) c = -c;
            corr[ax] = c;
        }
    }
    for (int ax = 0; ax < 3; ax++) {
        st.corr[ax] = (int16_t)corr[ax];
        st.d[ax] = (int16_t)clampi(stick[ax] + corr[ax], -512, 512);
    }

    // ---- throttle ----
    uint16_t thr = link_ok ? crsf_ch_us[2] : 988;
    if (mode == M_RESCUE) {
        int32_t er = absi(ang[0]), ep = absi(ang[1] + cfg.resc_pitch * 1000);
        if (st.rescue_level) { if (er > RESC_LVL_OUT || ep > RESC_LVL_OUT) { st.rescue_level = 0; resc_t = now; } }
        else if (er > RESC_LVL_IN || ep > RESC_LVL_IN) resc_t = now;
        else if (now - resc_t >= RESC_LVL_MS) st.rescue_level = 1;
        uint16_t cap = (uint16_t)(988 + 1024u * cfg.resc_thr / 100u);
        thr = (st.rescue_level && cfg.resc_thr) ? (thr < cap ? thr : cap) : 988;
    }
    if (!link_ok || !armed || mode == M_FAILSAFE) thr = 988;   // always cut the motor
    st.thr_us = thr;
    st.mode = mode;
}
