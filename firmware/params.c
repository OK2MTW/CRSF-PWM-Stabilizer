// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// CRSF parameters: entries 0x2B on read 0x2C, write 0x2D.
// Format per the ExpressLRS Lua (src/lua/elrsV3.lua, version 3.6.3):
//   0x2B: dest, orig, id, chunks_left, | parent, type, name\0, type data...
//   UINT8:  value, min, max, default, unit\0
//   FLOAT:  value, min, max, default (int32 BE), decimals (1), step (int32), unit\0
//   SELECT: options "a;b"\0, value, min, max, default, unit\0
//   FOLDER: name\0, children..., 0xFF
//   INFO:   text\0
//   COMMAND: status, timeout (x10 ms = polling interval), info\0
//   0x2D: dest, orig, id, value (1 B, FLOAT 4 B BE)
// Commands: confirm (3) waits for OK, progress (2) Lua polls, ready (0) closes the box.
#include "params.h"
#include "modid.h"
#include "crsf.h"
#include "settings.h"
#include "board.h"
#include "calib.h"
#include "mag.h"
#include "attitude.h"
#include "gps.h"

enum { T_UINT8 = 0, T_FLOAT = 8, T_SELECT = 9, T_FOLDER = 11, T_INFO = 12, T_COMMAND = 13 };

enum {
    P_FW = 1, P_VBAT, P_SENS, P_ACC_INFO, P_STICK_INFO, P_MAG_INFO, P_GPS_INFO,
    P_F_CH, P_CH_MODE, P_CH_RESCUE, P_CH_GAIN, P_CH_ARM,
    P_F_SENS, P_MOUNT, P_CMD_ACAL, P_CMD_SCHK, P_CMD_MCAL, P_DECL,
    P_F_SERVO, P_SERVO_HZ, P_THR_HZ,
    P_F_STAB, P_WING, P_G_STAB, P_G_LVL = P_G_STAB + 3, P_PRIO = P_G_LVL + 2,
    P_LIM = P_PRIO + 3, P_OFFS = P_LIM + 2, P_REV = P_OFFS + 2,
    P_RESC_PITCH = P_REV + 3, P_RESC_THR,
    P_OUT,                                          // 6 entries per output
    P_FS_MS = P_OUT + 6 * OUT_COUNT,
    P_F_BAT, P_VSCALE, P_CUR_ON, P_CUR_SCALE, P_CUR_OFFS, P_CUR_INFO, P_CAP_INFO, P_CMD_CAP,
    P_CMD_RESTART, P_CMD_DEFAULTS, P_CMD_BL,
    P_END
};
#define P_OUT_N     6
_Static_assert(P_END - 1 == PARAM_COUNT, "PARAM_COUNT mismatch");

#define CHUNK       52                              // data bytes in one 0x2B frame

enum { CS_READY = 0, CS_START = 1, CS_PROGRESS = 2, CS_CONFIRM_NEEDED = 3,
       CS_CONFIRM = 4, CS_CANCEL = 5, CS_POLL = 6 };

uint32_t param_vbat_mv;
uint8_t  param_action;
const char *param_sens = "";
int32_t  param_cur_ma;
uint32_t param_cap_mah;
uint8_t  param_cap_reset;
uint8_t  param_ground;

static uint8_t cmd_status[CMD_COUNT];
static char    cmd_info[CMD_COUNT][28];
static const uint8_t CMD_ID[CMD_COUNT] = { P_CMD_ACAL, P_CMD_SCHK, P_CMD_MCAL, P_CMD_RESTART, P_CMD_DEFAULTS, P_CMD_BL, P_CMD_CAP };
#define NOT_GROUND  "Disarm, thr low! OK"  // <= 20 chars (ELRS Lua window)

static const char *const CMD_NAME[CMD_COUNT] = { "ACC calibration", "Self Check", "Compass cal.", "Restart", "Defaults", "Bootloader", "Reset capacity" };
static const char *const OUT_NAME[OUT_COUNT] = { "1 AIL1", "2 ELE", "3 THR", "4 RUD", "5 AIL2", "6 CH6" };

void param_cmd_set(unsigned k, uint8_t status, const char *info) {
    if (k >= CMD_COUNT) return;
    cmd_status[k] = status;
    unsigned i = 0;
    while (info[i] && i < sizeof cmd_info[k] - 1) { cmd_info[k][i] = info[i]; i++; }
    cmd_info[k][i] = 0;
}
uint8_t param_cmd_status(unsigned k) { return k < CMD_COUNT ? cmd_status[k] : 0; }
int param_cmd_info_is(unsigned k, const char *s) {
    if (k >= CMD_COUNT) return 0;
    const char *a = cmd_info[k];
    while (*a && *a == *s) { a++; s++; }
    return *a == *s;
}

typedef struct { uint8_t b[110]; unsigned n; } ent_t;

static void put8(ent_t *e, unsigned v) { if (e->n < sizeof e->b) e->b[e->n++] = (uint8_t)v; }
static void put32(ent_t *e, int32_t v) {
    put8(e, (uint32_t)v >> 24); put8(e, (uint32_t)v >> 16); put8(e, (uint32_t)v >> 8); put8(e, (uint32_t)v);
}
static void putstr(ent_t *e, const char *s) { while (*s) put8(e, (uint8_t)*s++); }
static void putz(ent_t *e, const char *s) { putstr(e, s); put8(e, 0); }
static void putnum(ent_t *e, unsigned v) {
    char t[10]; int k = 0;
    do { t[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k) put8(e, (uint8_t)t[--k]);
}

static void head(ent_t *e, unsigned parent, unsigned type, const char *name) {
    put8(e, parent); put8(e, type); putz(e, name);
}
static void ent_float(ent_t *e, unsigned parent, const char *name, int32_t v, int32_t mn, int32_t mx,
                      int32_t def, unsigned prec, int32_t step, const char *unit) {
    head(e, parent, T_FLOAT, name);
    put32(e, v); put32(e, mn); put32(e, mx); put32(e, def);
    put8(e, prec); put32(e, step); putz(e, unit);
}
static void ent_select(ent_t *e, unsigned parent, const char *name, const char *opts, unsigned v,
                       unsigned mx, unsigned def) {
    head(e, parent, T_SELECT, name);
    putz(e, opts); put8(e, v); put8(e, 0); put8(e, mx); put8(e, def); putz(e, "");
}
static void ent_folder(ent_t *e, unsigned parent, const char *name, unsigned first, unsigned count) {
    head(e, parent, T_FOLDER, name);
    for (unsigned k = 0; k < count; k++) put8(e, first + k);
    put8(e, 0xFF);
}

#define OPT_CH      "CH7;CH8;CH9;CH10;CH11;CH12;CH13;CH14;CH15;CH16"
#define OPT_CH_OFF  "Off;" OPT_CH
#define OPT_HZ      "50 Hz;100 Hz;200 Hz;333 Hz"

#define OPT_ARM     "Off;CH5;" OPT_CH

static unsigned ch_sel(uint8_t ch) { return ch >= 7 ? ch - 6u : 0u; }    // 0 = Off, 1 = CH7
static unsigned arm_sel(uint8_t ch) { return ch == 5 ? 1u : ch >= 7 ? ch - 5u : 0u; }   // 0 Off, 1 CH5, 2 CH7

static const char *const AX3[3] = { "AIL", "ELE", "RUD" };
static const char *const AX2[2] = { "roll", "pitch" };

static void name2(ent_t *e, unsigned parent, unsigned type, const char *a, const char *b) {
    put8(e, parent); put8(e, type); putstr(e, a); put8(e, ' '); putz(e, b);
}
static void float_tail(ent_t *e, int32_t v, int32_t mn, int32_t mx, int32_t def, int32_t step, const char *unit) {
    put32(e, v); put32(e, mn); put32(e, mx); put32(e, def); put8(e, 0); put32(e, step); putz(e, unit);
}

static void build(unsigned id, ent_t *e) {
    e->n = 0;
    if (id == P_FW) {
        head(e, 0, T_INFO, "FW");
        putnum(e, FW_VERSION_MAJ); put8(e, '.'); putnum(e, FW_VERSION_MIN); put8(e, '.');
        putnum(e, FW_VERSION_PAT);
        uint16_t mid = modid_get();                 // module ID from the OTP (modid.c)
        if (mid) { put8(e, ' '); put8(e, 'I'); put8(e, 'D'); putnum(e, mid); }
        put8(e, 0);
    } else if (id == P_VBAT) {
        head(e, 0, T_INFO, "Voltage");
        uint32_t dv = (param_vbat_mv + 50u) / 100u;
        putnum(e, dv / 10u); put8(e, '.'); putnum(e, dv % 10u); putz(e, "V");
    } else if (id == P_SENS) {
        head(e, 0, T_INFO, "Sensors"); putz(e, param_sens);
    } else if (id == P_ACC_INFO) {
        head(e, 0, T_INFO, "ACC cal."); putz(e, cfg.acc_valid ? "yes" : "NO");
    } else if (id == P_STICK_INFO) {
        head(e, 0, T_INFO, "Self Check"); putz(e, cfg.stick_valid ? "yes" : "NO");
    } else if (id == P_MAG_INFO) {
        head(e, 0, T_INFO, "Compass cal.");
        if (!mag.ok) putz(e, "missing");
        else if (!cfg.mag_valid) putz(e, "NO");
        else if (!mag.valid) putz(e, "yes");
        else { int32_t h = mag.heading / ATT_DEG; if (h < 0) h += 360; putstr(e, "yes, hdg "); putnum(e, (unsigned)h); putz(e, ""); }
    } else if (id == P_GPS_INFO) {
        char t[28];
        gps_text(t, sizeof t);
        head(e, 0, T_INFO, "GPS"); putz(e, t);
    } else if (id == P_DECL) {
        ent_float(e, P_F_SENS, "Declination", cfg.mag_decl, -30, 30, 5, 0, 1, "deg");
    } else if (id == P_F_CH) {
        ent_folder(e, 0, "Channels", P_CH_MODE, 4);
    } else if (id == P_CH_MODE) {
        ent_select(e, P_F_CH, "Mode", OPT_CH, cfg.ch_mode - 7u, 9, 0);
    } else if (id == P_CH_RESCUE) {
        ent_select(e, P_F_CH, "Rescue", OPT_CH_OFF, ch_sel(cfg.ch_rescue), 10, 2);
    } else if (id == P_CH_GAIN) {
        ent_select(e, P_F_CH, "Gain", OPT_CH_OFF, ch_sel(cfg.ch_gain), 10, 3);
    } else if (id == P_CH_ARM) {
        ent_select(e, P_F_CH, "ARM", OPT_ARM, arm_sel(cfg.ch_arm), 11, 1);
    } else if (id == P_F_STAB) {
        ent_folder(e, 0, "Stabilization", P_WING, P_RESC_THR - P_WING + 1u);
    } else if (id == P_WING) {
        ent_select(e, P_F_STAB, "Wing type", "Normal;Delta;V-tail", cfg.wing, 2, 0);
    } else if (id >= P_G_STAB && id < P_G_LVL) {
        unsigned k = id - P_G_STAB;
        name2(e, P_F_STAB, T_FLOAT, "Stab", AX3[k]); float_tail(e, cfg.g_stab[k], 0, 200, 40, 5, "%");
    } else if (id >= P_G_LVL && id < P_PRIO) {
        unsigned k = id - P_G_LVL;
        name2(e, P_F_STAB, T_FLOAT, "Level", AX3[k]); float_tail(e, cfg.g_lvl[k], 0, 200, 40, 5, "%");
    } else if (id >= P_PRIO && id < P_LIM) {
        unsigned k = id - P_PRIO;
        name2(e, P_F_STAB, T_FLOAT, "Prio", AX3[k]); float_tail(e, cfg.prio[k], 10, 100, 50, 5, "%");
    } else if (id >= P_LIM && id < P_OFFS) {
        unsigned k = id - P_LIM;
        name2(e, P_F_STAB, T_FLOAT, "Limit", AX2[k]); float_tail(e, cfg.lim[k], 0, 80, k ? 30 : 45, 5, "deg");
    } else if (id >= P_OFFS && id < P_REV) {
        unsigned k = id - P_OFFS;
        name2(e, P_F_STAB, T_FLOAT, "Offset", AX2[k]); float_tail(e, cfg.offs[k], -10, 10, 0, 1, "deg");
    } else if (id >= P_REV && id < P_RESC_PITCH) {
        unsigned k = id - P_REV;
        name2(e, P_F_STAB, T_SELECT, "Dir", AX3[k]);
        putz(e, "Normal;Reverse"); put8(e, (cfg.corr_rev >> k) & 1u); put8(e, 0); put8(e, 1); put8(e, 0); putz(e, "");
    } else if (id == P_RESC_PITCH) {
        head(e, P_F_STAB, T_FLOAT, "Rescue pitch"); float_tail(e, cfg.resc_pitch, -10, 10, -3, 1, "deg");
    } else if (id == P_RESC_THR) {
        head(e, P_F_STAB, T_FLOAT, "Rescue thr"); float_tail(e, cfg.resc_thr, 0, 100, 40, 5, "%");
    } else if (id == P_F_SENS) {
        ent_folder(e, 0, "Sensor", P_MOUNT, 5);
    } else if (id == P_MOUNT) {
        ent_select(e, P_F_SENS, "Mounting", "Up X fwd;Up X back;Down X fwd;Down X back", cfg.mount, 3, 0);
    } else if (id == P_F_SERVO) {
        ent_folder(e, 0, "Frequency", P_SERVO_HZ, 2);
    } else if (id == P_SERVO_HZ) {
        ent_select(e, P_F_SERVO, "Servos", OPT_HZ, cfg.servo_hz, 3, 0);
    } else if (id == P_THR_HZ) {
        ent_select(e, P_F_SERVO, "Throttle", OPT_HZ, cfg.thr_hz, 3, 0);
    } else if (id >= P_OUT && id < P_FS_MS) {
        unsigned i = (id - P_OUT) / P_OUT_N, j = (id - P_OUT) % P_OUT_N;
        unsigned folder = P_OUT + i * P_OUT_N;
        const out_cfg_t *c = &cfg.out[i];
        switch (j) {
        case 0:
            put8(e, 0); put8(e, T_FOLDER);
            putstr(e, "Output "); putstr(e, OUT_NAME[i]); put8(e, 0);
            for (unsigned k = 1; k < P_OUT_N; k++) put8(e, folder + k);
            put8(e, 0xFF);
            break;
        case 1: ent_select(e, folder, "Reverse", "No;Yes", OUT_REV(c), 1, 0); break;
        case 2: ent_float(e, folder, "Min", c->min, 800, 1500, 988, 0, 5, "us"); break;
        case 3: ent_float(e, folder, "Center", c->mid, 1300, 1700, 1500, 0, 5, "us"); break;
        case 4: ent_float(e, folder, "Max", c->max, 1500, 2200, 2012, 0, 5, "us"); break;
        case 5:
            if (i == OUT_THROTTLE) ent_select(e, folder, "Failsafe", "Motor off", 0, 0, 0);
            else ent_select(e, folder, "Failsafe", "Hold;Center;No pulses", OUT_FS(c), 2, FS_HOLD);
            break;
        }
    } else if (id == P_FS_MS) {
        ent_float(e, 0, "Failsafe after", cfg.fs_ms, 100, 2000, FAILSAFE_MS, 0, 50, "ms");
    } else if (id == P_F_BAT) {
        ent_folder(e, 0, "Battery", P_VSCALE, P_CMD_CAP - P_VSCALE + 1u);
    } else if (id == P_VSCALE) {
        ent_float(e, P_F_BAT, "Vbat divider", cfg.vbat_scale, 10, 2000, VBAT_DIV_X10, 1, 1, "");
    } else if (id == P_CUR_ON) {
        ent_select(e, P_F_BAT, "Current sensor", "Off;On", cfg.cur_on, 1, 0);
    } else if (id == P_CUR_SCALE) {
        ent_float(e, P_F_BAT, "Current scale", cfg.cur_scale, 1, 2000, 400, 1, 1, "A/V");
    } else if (id == P_CUR_OFFS) {
        ent_float(e, P_F_BAT, "Current offset", cfg.cur_offs, -3300, 3300, 0, 0, 5, "mV");
    } else if (id == P_CUR_INFO) {
        head(e, P_F_BAT, T_INFO, "Current");
        if (!cfg.cur_on) putz(e, "off");
        else { uint32_t da = (uint32_t)(param_cur_ma + 50) / 100u; putnum(e, da / 10u); put8(e, '.'); putnum(e, da % 10u); putz(e, "A"); }
    } else if (id == P_CAP_INFO) {
        head(e, P_F_BAT, T_INFO, "Capacity"); putnum(e, param_cap_mah); putz(e, "mAh");
    } else {
        for (unsigned k = 0; k < CMD_COUNT; k++) {
            if (id != CMD_ID[k]) continue;
            head(e, k <= CMD_MCAL ? P_F_SENS : k == CMD_CAP ? P_F_BAT : 0, T_COMMAND, CMD_NAME[k]);
            put8(e, cmd_status[k]);
            put8(e, k <= CMD_MCAL ? 30 : 200);          // polling 0.3 s / 2 s
            putz(e, cmd_info[k]);
        }
    }
}

static void send_entry(uart_t *u, uint8_t dest, unsigned id, unsigned chunk) {
    ent_t e;
    build(id, &e);
    if (e.n == 0) return;
    unsigned chunks = (e.n + CHUNK - 1u) / CHUNK;
    if (chunk >= chunks) return;
    uint8_t f[4 + CHUNK];
    unsigned off = chunk * CHUNK, len = e.n - off;
    if (len > CHUNK) len = CHUNK;
    f[0] = dest;
    f[1] = CRSF_ADDR_SELF;
    f[2] = (uint8_t)id;
    f[3] = (uint8_t)(chunks - chunk - 1u);
    for (unsigned k = 0; k < len; k++) f[4 + k] = e.b[off + k];
    crsf_send(u, CRSF_FRAME_PARAM_ENTRY, f, (uint8_t)(4u + len));
}

void params_read(uart_t *u, const uint8_t *pl, uint8_t n) {
    if (n < 4 || pl[0] != CRSF_ADDR_SELF) return;
    if (pl[2] < 1 || pl[2] > PARAM_COUNT) return;
    send_entry(u, pl[1], pl[2], pl[3]);
}

static uint16_t clamp(int32_t v, int32_t mn, int32_t mx) {
    return (uint16_t)(v < mn ? mn : (v > mx ? mx : v));
}

// function channel: 0 = off; must not equal another function's channel
static void set_func_ch(uint8_t *dst, uint8_t ch, int allow_off) {
    if (!ch && !allow_off) return;
    uint8_t *f[4] = { &cfg.ch_mode, &cfg.ch_rescue, &cfg.ch_gain, &cfg.ch_arm };
    for (int i = 0; i < 4; i++) if (f[i] != dst && ch && *f[i] == ch) return;   // collision -> unchanged
    *dst = ch;
}

void params_write(uart_t *u, const uint8_t *pl, uint8_t n) {
    if (n < 4 || pl[0] != CRSF_ADDR_SELF) return;
    unsigned id = pl[2];
    int32_t v = 0;
    if (n >= 7) v = (int32_t)(((uint32_t)pl[3] << 24) | ((uint32_t)pl[4] << 16) | ((uint32_t)pl[5] << 8) | pl[6]);
    else v = pl[3];

    if (id >= P_OUT && id < P_FS_MS) {
        unsigned i = (id - P_OUT) / P_OUT_N, j = (id - P_OUT) % P_OUT_N;
        out_cfg_t *c = &cfg.out[i];
        switch (j) {
        case 1: OUT_SET_REV(c, v); break;
        case 2: c->min = clamp(v, 800, 1500); break;
        case 3: c->mid = clamp(v, 1300, 1700); break;
        case 4: c->max = clamp(v, 1500, 2200); break;
        case 5: if (i != OUT_THROTTLE) OUT_SET_FS(c, clamp(v, 0, 2)); break;
        default: return;
        }
        settings_changed();
        return;
    }
    if (id >= P_G_STAB && id < P_RESC_PITCH) {
        if (id < P_G_LVL)      cfg.g_stab[id - P_G_STAB] = (uint8_t)clamp(v, 0, 200);
        else if (id < P_PRIO)  cfg.g_lvl[id - P_G_LVL] = (uint8_t)clamp(v, 0, 200);
        else if (id < P_LIM)   cfg.prio[id - P_PRIO] = (uint8_t)clamp(v, 10, 100);
        else if (id < P_OFFS)  cfg.lim[id - P_LIM] = (uint8_t)clamp(v, 0, 80);
        else if (id < P_REV)   cfg.offs[id - P_OFFS] = (int8_t)(v < -10 ? -10 : v > 10 ? 10 : v);
        else { uint8_t b = (uint8_t)(1u << (id - P_REV)); cfg.corr_rev = v ? (cfg.corr_rev | b) : (cfg.corr_rev & ~b); }
        settings_changed();
        return;
    }
    switch (id) {
    case P_CH_MODE:   if (v >= 0 && v <= 9) set_func_ch(&cfg.ch_mode, (uint8_t)(7 + v), 0); break;
    case P_CH_RESCUE: if (v >= 0 && v <= 10) set_func_ch(&cfg.ch_rescue, (uint8_t)(v ? 6 + v : 0), 1); break;
    case P_CH_GAIN:   if (v >= 0 && v <= 10) set_func_ch(&cfg.ch_gain, (uint8_t)(v ? 6 + v : 0), 1); break;
    case P_CH_ARM:    if (v >= 0 && v <= 11) set_func_ch(&cfg.ch_arm, (uint8_t)(v == 0 ? 0 : v == 1 ? 5 : 5 + v), 1); break;
    case P_WING:      cfg.wing = (uint8_t)clamp(v, 0, 2); break;
    case P_RESC_PITCH: cfg.resc_pitch = (int8_t)(v < -10 ? -10 : v > 10 ? 10 : v); break;
    case P_RESC_THR:  cfg.resc_thr = (uint8_t)clamp(v, 0, 100); break;
    case P_MOUNT:     cfg.mount = (uint8_t)clamp(v, 0, 3); break;
    case P_DECL:      cfg.mag_decl = (int8_t)(v < -30 ? -30 : v > 30 ? 30 : v); break;
    case P_SERVO_HZ:  cfg.servo_hz = (uint8_t)clamp(v, 0, 3); break;
    case P_THR_HZ:    cfg.thr_hz = (uint8_t)clamp(v, 0, 3); break;
    case P_FS_MS:     cfg.fs_ms = clamp(v, 100, 2000); break;
    case P_VSCALE:    cfg.vbat_scale = clamp(v, 10, 2000); break;
    case P_CUR_ON:    cfg.cur_on = (uint8_t)clamp(v, 0, 1); break;
    case P_CUR_SCALE: cfg.cur_scale = clamp(v, 1, 2000); break;
    case P_CUR_OFFS:  cfg.cur_offs = (int16_t)(v < -3300 ? -3300 : v > 3300 ? 3300 : v); break;
    default: {
        unsigned k = 0;
        while (k < CMD_COUNT && CMD_ID[k] != id) k++;
        if (k == CMD_COUNT) return;
        if (k <= CMD_MCAL) {
            if (v == CS_START || v == CS_CONFIRM || v == CS_CANCEL) calib_cmd(k, (unsigned)v);
        } else {
            // Restart, Defaults and Bootloader only on the ground (a restart or the
            // bootloader in the air would leave the servos without pulses)
            int risky = (k == CMD_RESTART || k == CMD_DEFAULTS || k == CMD_BL);
            if (risky && v == CS_START && !param_ground) { param_cmd_set(k, CS_CONFIRM_NEEDED, NOT_GROUND); v = -1; }
            if (v == CS_CONFIRM && param_cmd_info_is(k, NOT_GROUND)) { param_cmd_set(k, CS_READY, ""); v = -1; }
            if (risky && v == CS_CONFIRM && !param_ground) { param_cmd_set(k, CS_CONFIRM_NEEDED, NOT_GROUND); v = -1; }
            switch (v) {
            case CS_START:  param_cmd_set(k, CS_CONFIRM_NEEDED,
                                k == CMD_RESTART ? "Restart?" : k == CMD_DEFAULTS ? "Reset all settings?" :
                                k == CMD_CAP ? "Reset capacity?" : "Enter bootloader?");
                            break;
            case CS_CANCEL: param_cmd_set(k, CS_READY, ""); break;
            case CS_CONFIRM:
                if (cmd_status[k] != CS_CONFIRM_NEEDED) break;
                if (k == CMD_DEFAULTS) {
                    settings_defaults();
                    settings_save();
                    param_cmd_set(k, CS_READY, "Done");
                } else if (k == CMD_CAP) {
                    param_cap_reset = 1;
                    param_cmd_set(k, CS_READY, "Reset done");
                } else {
                    param_cmd_set(k, CS_PROGRESS, k == CMD_RESTART ? "Restarting" : "Bootloader");
                    param_action = (k == CMD_RESTART) ? 1 : 2;
                }
                break;
            default: break;                         // CS_POLL: just reply
            }
        }
        send_entry(u, pl[1], id, 0);
        return;
    }
    }
    settings_changed();
}
