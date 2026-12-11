// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "calib.h"
#include "params.h"
#include "settings.h"
#include "crsf.h"
#include "systime.h"
#include "mag.h"

enum { CS_READY = 0, CS_START = 1, CS_PROGRESS = 2, CS_CONFIRM_NEEDED = 3,
       CS_CONFIRM = 4, CS_CANCEL = 5 };

// ---------- text ----------
static char txt[28];
static unsigned tn;
static void t0(void) { tn = 0; txt[0] = 0; }
static void ts(const char *s) { while (*s && tn < sizeof txt - 1) txt[tn++] = *s++; txt[tn] = 0; }
static void tdig(unsigned v) { if (tn < sizeof txt - 1) { txt[tn++] = (char)('0' + v % 10u); txt[tn] = 0; } }

// ================= accelerometer calibration =================
// Positions: +X -X +Y -Y +Z -Z = the sensor axis points up (reads +1 g).
// Measuring while held by hand: averages of 32-sample blocks (64 ms) smooth
// out the tremor; result = average of the last 8 blocks (0.5 s) when the blocks
// differ by at most AC_TOL on each axis (120 LSB ~ 1.7 deg of tilt wobble).
// Movement does not restart the measurement, old blocks drop out of the window.
// After AC_TIMEOUT the calmest window is used if it wobbled less than AC_TOL_MAX (~4 deg).
#define AC_BLK       32
#define AC_NBLK      8
#define AC_TOL       120
#define AC_TOL_MAX   300
#define AC_TIMEOUT   10000u

static const char *const POS[6] = { "+X", "-X", "+Y", "-Y", "+Z", "-Z" };
static int16_t  ac_val[6][3];       // average in each position
static uint8_t  ac_mask;
static uint8_t  ac_run;             // 1 = measuring
static uint8_t  ac_n, ac_bi, ac_bn; // sample in block, block index, number of valid blocks
static int32_t  ac_sum[3];
static int16_t  ac_blk[AC_NBLK][3];
static int16_t  ac_best[3];
static int32_t  ac_best_dev;
static uint32_t ac_t;

static unsigned ac_count(void) { unsigned n = 0; for (int i = 0; i < 6; i++) n += (ac_mask >> i) & 1u; return n; }

static void ac_missing(void) {
    ts(" need");
    for (int i = 0; i < 6; i++) if (!(ac_mask & (1u << i))) ts(POS[i]);
}

static void ac_ask(const char *head) {
    (void)head;
    t0();
    if (ac_count() == 0) ts("Place, then OK (0/6)");
    else { tdig(ac_count()); ts("/6"); ac_missing(); }
    param_cmd_set(CMD_ACAL, CS_CONFIRM_NEEDED, txt);
}

static void ac_start_measure(void) {
    ac_run = 1; ac_n = 0; ac_bi = 0; ac_bn = 0; ac_t = millis();
    ac_best_dev = 0x7FFFFFFF;
    for (int i = 0; i < 3; i++) ac_sum[i] = 0;
    param_cmd_set(CMD_ACAL, CS_PROGRESS, "Hold still...");
}

static void ac_finish(void) {
    int16_t off[3], gain[3];
    for (int i = 0; i < 3; i++) {
        int32_t p = ac_val[2 * i][i], n = ac_val[2 * i + 1][i];
        int32_t span = p - n;                           // 2 g ~ 8192 LSB
        if (span < 6000 || span > 11000) {
            ac_mask = 0;
            t0(); ts("Axis "); ts(POS[2 * i] + 1); ts(" error, retry");
            param_cmd_set(CMD_ACAL, CS_CONFIRM_NEEDED, txt);
            return;
        }
        off[i] = (int16_t)((p + n) / 2);
        gain[i] = (int16_t)((2 * 4096 * 4096 + span / 2) / span);
    }
    for (int i = 0; i < 3; i++) { cfg.acc_off[i] = off[i]; cfg.acc_gain[i] = gain[i]; }
    cfg.acc_valid = 1;
    settings_changed();
    ac_mask = 0;
    param_cmd_set(CMD_ACAL, CS_CONFIRM_NEEDED, "Done, saved. OK");
}

// store the measured position (average vector), find the up axis, announce the next step
static void ac_store(const int16_t v[3]) {
    ac_run = 0;
    // up axis: clearly the largest component (tilt up to ~25 deg)
    int ax = 0;
    for (int i = 1; i < 3; i++) if ((v[i] < 0 ? -v[i] : v[i]) > (v[ax] < 0 ? -v[ax] : v[ax])) ax = i;
    int32_t big = v[ax] < 0 ? -v[ax] : v[ax];
    for (int i = 0; i < 3; i++) {
        int32_t o = v[i] < 0 ? -v[i] : v[i];
        if (i != ax && o * 2 > big) { param_cmd_set(CMD_ACAL, CS_CONFIRM_NEEDED, "Tilted! Align, OK"); return; }
    }
    int slot = 2 * ax + (v[ax] < 0 ? 1 : 0);
    for (int i = 0; i < 3; i++) ac_val[slot][i] = v[i];
    ac_mask |= (uint8_t)(1u << slot);
    if (ac_count() == 6) { ac_finish(); return; }
    t0(); tdig(ac_count()); ts("/6"); ac_missing();      // e.g. "2/6 need-X+Y-Y+Z"
    param_cmd_set(CMD_ACAL, CS_CONFIRM_NEEDED, txt);
}

static void ac_sample(const mpu_raw_t *r) {
    if (!ac_run) return;
    ac_sum[0] += r->ax; ac_sum[1] += r->ay; ac_sum[2] += r->az;
    if (++ac_n < AC_BLK) return;
    // block done
    for (int i = 0; i < 3; i++) { ac_blk[ac_bi][i] = (int16_t)(ac_sum[i] / AC_BLK); ac_sum[i] = 0; }
    ac_n = 0;
    ac_bi = (uint8_t)((ac_bi + 1u) % AC_NBLK);
    if (ac_bn < AC_NBLK) ac_bn++;
    if (ac_bn < AC_NBLK) return;
    // window of 8 blocks: average and the largest block deviation from it
    int16_t avg[3];
    int32_t dev = 0;
    for (int i = 0; i < 3; i++) {
        int32_t s = 0;
        for (int b = 0; b < AC_NBLK; b++) s += ac_blk[b][i];
        avg[i] = (int16_t)(s / AC_NBLK);
        for (int b = 0; b < AC_NBLK; b++) {
            int32_t d = ac_blk[b][i] - avg[i];
            if (d < 0) d = -d;
            if (d > dev) dev = d;
        }
    }
    if (dev < ac_best_dev) { ac_best_dev = dev; for (int i = 0; i < 3; i++) ac_best[i] = avg[i]; }
    if (dev <= AC_TOL) ac_store(avg);
}

// on timeout: the calmest window, if still acceptable
static void ac_timeout(void) {
    ac_run = 0;
    if (ac_best_dev <= AC_TOL_MAX) ac_store(ac_best);
    else param_cmd_set(CMD_ACAL, CS_CONFIRM_NEEDED, "Moving! Rest it, OK");
}

static void ac_cmd(unsigned action) {
    if (action == CS_START) {
        ac_run = 0;
        ac_ask("Place, OK=measure");
    } else if (action == CS_CONFIRM) {
        if (param_cmd_info_is(CMD_ACAL, "Done, saved. OK")) { param_cmd_set(CMD_ACAL, CS_READY, ""); return; }
        ac_start_measure();
    } else if (action == CS_CANCEL) {
        ac_run = 0;
        param_cmd_set(CMD_ACAL, CS_READY, "");
    }
}

// ================= stick Self Check =================
// Move the AIL (CH1), ELE (CH2), RUD (CH4) sticks to all ends, then release:
// min, max and center (rest position after release) are stored.
#define SC_RANGE     300            // min. deflection to each side [us]
#define SC_STILL     8              // still: change up to [us]
#define SC_STILL_MS  1000u
#define SC_TIMEOUT   30000u
static const uint8_t SC_CH[3] = { 0, 1, 3 };
static const char *const SC_NAME[3] = { "AIL", "ELE", "RUD" };

static uint8_t  sc_run;
static uint16_t sc_min[3], sc_max[3], sc_last[3];
static uint32_t sc_t, sc_still_t, sc_info_t;
static uint32_t wig_until;

static void sc_cmd(unsigned action) {
    if (action == CS_START) {
        sc_run = 0;
        param_cmd_set(CMD_SCHK, CS_CONFIRM_NEEDED, "OK, then move sticks");
    } else if (action == CS_CONFIRM) {
        if (param_cmd_info_is(CMD_SCHK, "Done, saved. OK")) { param_cmd_set(CMD_SCHK, CS_READY, ""); return; }
        for (int i = 0; i < 3; i++) sc_min[i] = sc_max[i] = sc_last[i] = crsf_ch_us[SC_CH[i]];
        sc_run = 1;
        sc_t = sc_still_t = sc_info_t = millis();
        param_cmd_set(CMD_SCHK, CS_PROGRESS, "Sticks to all ends");
    } else if (action == CS_CANCEL) {
        sc_run = 0;
        param_cmd_set(CMD_SCHK, CS_READY, "");
    }
}

static void sc_tick(uint32_t now, int link_ok) {
    if (!sc_run) return;
    if (!link_ok || now - sc_t > SC_TIMEOUT) {
        sc_run = 0;
        param_cmd_set(CMD_SCHK, CS_CONFIRM_NEEDED, link_ok ? "Timed out, OK" : "No link, OK");
        return;
    }
    int all = 1, still = 1;
    for (int i = 0; i < 3; i++) {
        uint16_t v = crsf_ch_us[SC_CH[i]];
        if (v < sc_min[i]) sc_min[i] = v;
        if (v > sc_max[i]) sc_max[i] = v;
        if (sc_min[i] > 1500 - SC_RANGE || sc_max[i] < 1500 + SC_RANGE) all = 0;
        int d = (int)v - (int)sc_last[i];
        if (d > SC_STILL || d < -SC_STILL) still = 0;
        // released stick = near the middle of the range
        int c = ((int)sc_min[i] + (int)sc_max[i]) / 2;
        if ((int)v - c > 150 || c - (int)v > 150) still = 0;
    }
    if (now - sc_still_t >= 50) {                       // evaluate stillness every 50 ms
        for (int i = 0; i < 3; i++) sc_last[i] = crsf_ch_us[SC_CH[i]];
        if (!still || !all) sc_still_t = now;
    }
    if (all && still && now - sc_still_t >= SC_STILL_MS) {
        for (int i = 0; i < 3; i++) {
            cfg.stick[i][0] = sc_min[i];
            cfg.stick[i][1] = crsf_ch_us[SC_CH[i]];
            cfg.stick[i][2] = sc_max[i];
        }
        cfg.stick_valid = 1;
        settings_changed();
        sc_run = 0;
        wig_until = now + 1000u;
        param_cmd_set(CMD_SCHK, CS_CONFIRM_NEEDED, "Done, saved. OK");
        return;
    }
    if (now - sc_info_t >= 300) {                       // progress: which axes already have the full range
        sc_info_t = now;
        t0(); ts(all ? "Release sticks" : "Ends");
        if (!all) for (int i = 0; i < 3; i++) {
            ts(" "); ts(SC_NAME[i]);
            ts((sc_min[i] <= 1500 - SC_RANGE && sc_max[i] >= 1500 + SC_RANGE) ? "+" : "-");
        }
        param_cmd_set(CMD_SCHK, CS_PROGRESS, txt);
    }
}

int calib_wiggle(void) {
    uint32_t now = millis();
    if ((int32_t)(wig_until - now) <= 0) return 0;
    return ((wig_until - now) / 250u) & 1u ? 1 : -1;
}

// ================= common =================
void calib_cmd(unsigned k, unsigned action) {
    if (k == CMD_ACAL) ac_cmd(action);
    else if (k == CMD_SCHK) sc_cmd(action);
    else if (k == CMD_MCAL) mag_cmd(action);
}

void calib_sample(const mpu_raw_t *r) { ac_sample(r); }

void calib_tick(uint32_t now, int link_ok) {
    if (ac_run && now - ac_t > AC_TIMEOUT) ac_timeout();
    sc_tick(now, link_ok);
}
