// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "settings.h"
#include "regs.h"
#include "systime.h"

#define SETTINGS_FORMAT 0xB5            // structure change = new number (0xB2-0xB4 are converted)
#define SAVE_DELAY_MS   1000u
#define PAGE_SIZE       2048u

_Static_assert(sizeof(settings_t) % 8 == 0, "settings_t must be a multiple of 8 B (double-word writes)");
_Static_assert(sizeof(settings_t) <= PAGE_SIZE, "settings_t does not fit into a page");

settings_t cfg;
const uint16_t RATE_HZ[4] = { 50, 100, 200, 333 };
static uint8_t  dirty;
static uint32_t dirty_ms;

static uint32_t crc32(const uint8_t *d, unsigned n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

static uint32_t cfg_crc(const settings_t *s) {
    const uint8_t *b = &s->format;
    return crc32(b, (unsigned)((const uint8_t *)&s->crc - b));
}

// defaults of the items added in format 0xB3
static void defaults_b3(void) {
    cfg.wing = WING_NORMAL;
    cfg.corr_rev = 0;
    for (int i = 0; i < 3; i++) { cfg.g_stab[i] = 40; cfg.prio[i] = 50; }
    cfg.g_lvl[0] = cfg.g_lvl[1] = 40;
    cfg.lim[0] = 45; cfg.lim[1] = 30;
    cfg.offs[0] = cfg.offs[1] = 0;
    cfg.resc_pitch = -3;
    cfg.resc_thr = 40;
}

// defaults of the items added in format 0xB4 (current)
static void defaults_b4(void) {
    cfg.cur_on = 0;
    cfg.res4 = 0;
    cfg.cur_scale = 400;                        // 40 A/V
    cfg.cur_offs = 0;
}

// defaults of the items added in format 0xB5 (compass)
static void defaults_b5(void) {
    cfg.mag_valid = 0;
    cfg.mag_map = 0;
    cfg.mag_decl = 5;                           // Central Europe ~ +5 deg (east), adjustable
    cfg.res5 = 0;
    for (int i = 0; i < 3; i++) { cfg.mag_off[i] = 0; cfg.mag_scale[i] = 4096; }
}

void settings_defaults(void) {
    uint8_t *p = (uint8_t *)&cfg;
    for (unsigned i = 0; i < sizeof cfg; i++) p[i] = 0;
    cfg.format = SETTINGS_FORMAT;
    cfg.ch_arm = 5;                            // ARM on CH5 (ELRS arm channel)
    defaults_b3();
    defaults_b4();
    defaults_b5();
    for (unsigned i = 0; i < OUT_COUNT; i++) {
        cfg.out[i].opt = (uint8_t)(FS_HOLD << 1);
        cfg.out[i].min = 988;                  // 988-2012 = full ELRS range unchanged
        cfg.out[i].mid = 1500;
        cfg.out[i].max = 2012;
    }
    cfg.fs_ms = FAILSAFE_MS;
    cfg.vbat_scale = VBAT_DIV_X10;
    cfg.ch_mode = 7;
    cfg.ch_rescue = 8;
    cfg.ch_gain = 9;
    for (unsigned i = 0; i < 3; i++) {
        cfg.acc_gain[i] = 4096;
        cfg.stick[i][0] = 988; cfg.stick[i][1] = 1500; cfg.stick[i][2] = 2012;
    }
}

void settings_load(void) {
    const settings_t *f = (const settings_t *)SETTINGS_ADDR;
    if (f->format == SETTINGS_FORMAT && f->crc == cfg_crc(f)) {
        const uint8_t *s = (const uint8_t *)f;
        uint8_t *d = (uint8_t *)&cfg;
        for (unsigned i = 0; i < sizeof cfg; i++) d[i] = s[i];
        return;
    }
    // conversion from older formats: same beginning, CRC (LE) right after it
    const uint8_t *b = (const uint8_t *)f;
    const unsigned n_b2 = (unsigned)((const uint8_t *)&cfg.wing - (const uint8_t *)&cfg);     // 92 B
    const unsigned n_b3 = (unsigned)((const uint8_t *)&cfg.cur_on - (const uint8_t *)&cfg);   // 108 B
    const unsigned n_b4 = (unsigned)((const uint8_t *)&cfg.mag_valid - (const uint8_t *)&cfg); // 114 B
    unsigned n = b[0] == 0xB2 ? n_b2 : b[0] == 0xB3 ? n_b3 : b[0] == 0xB4 ? n_b4 : 0;
    if (n) {
        unsigned pc = (n + 3u) & ~3u;                       // CRC aligned to 4 B, computed over the padding too
        uint32_t crc_old = (uint32_t)b[pc] | ((uint32_t)b[pc + 1] << 8) | ((uint32_t)b[pc + 2] << 16) | ((uint32_t)b[pc + 3] << 24);
        if (crc_old == crc32(b, pc)) {
            uint8_t *d = (uint8_t *)&cfg;
            for (unsigned i = 0; i < n; i++) d[i] = b[i];
            if (b[0] == 0xB2) {
                if (cfg.ch_arm == 0) cfg.ch_arm = 5;        // ARM on CH5 by default
                defaults_b3();
            }
            if (b[0] <= 0xB3) defaults_b4();
            defaults_b5();
            cfg.format = SETTINGS_FORMAT;
            settings_changed();
            return;
        }
    }
    settings_defaults();
}

void settings_changed(void) {
    dirty = 1;
    dirty_ms = millis();
}

void settings_tick(uint32_t now) {
    if (dirty && now - dirty_ms >= SAVE_DELAY_MS) settings_save();
}

// ---------- flash ----------
static int f_wait(void) {
    while (REG(F_SR) & ((1u << 16) | (1u << 18))) {}       // BSY1, CFGBSY
    uint32_t sr = REG(F_SR);
    REG(F_SR) = sr & 0xC3FBu;
    return (sr & 0xC3FAu) ? -1 : 0;
}

// Erase the page and write n32 words (even number). The CPU stalls during
// erase and write (code runs from flash), PWM keeps running in the timers; UART reception
// may lose bytes for ~25 ms.
static void flash_page_write(uint32_t addr, const uint32_t *w, unsigned n32) {
    irq_off();
    if (REG(F_CR) & (1u << 31)) { REG(F_KEYR) = 0x45670123u; REG(F_KEYR) = 0xCDEF89ABu; }
    f_wait();
    REG(F_CR) = (REG(F_CR) & ~((0x3Fu << 3) | 7u)) | (1u << 1) | (((addr - 0x08000000u) / PAGE_SIZE) << 3);
    REG(F_CR) |= (1u << 16);                                // STRT
    f_wait();
    REG(F_CR) &= ~(1u << 1);
    for (unsigned i = 0; i < n32; i += 2) {
        REG(F_CR) |= 1u;                                    // PG
        REG(addr + i * 4) = w[i];
        __asm volatile("isb");
        REG(addr + i * 4 + 4) = w[i + 1];
        f_wait();
        REG(F_CR) &= ~1u;
    }
    REG(F_CR) |= (1u << 31);                                // LOCK
    irq_on();                                               // SysTick must keep running
}

void settings_save(void) {
    settings_t img = cfg;
    img.format = SETTINGS_FORMAT;
    img.crc = cfg_crc(&img);
    flash_page_write(SETTINGS_ADDR, (const uint32_t *)&img, sizeof img / 4);
    dirty = 0;
}

void bootloader_request(uint8_t mode) {
    if (dirty) settings_save();                             // unsaved changes first
    uint32_t req[2] = { 0xFFFFFF00u | mode, 0xFFFFFFFFu };  // byte 0 = bootloader mode
    flash_page_write(BL_REQ_ADDR, req, 2);
}
