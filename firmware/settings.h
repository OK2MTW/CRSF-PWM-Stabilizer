// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Stabilizer settings: structure, defaults, storage in flash
// (own page 0x0800F800; the FCBL page 0x08002800 is used only for the
// bootloader request).
#pragma once
#include <stdint.h>
#include "board.h"

#define FS_HOLD     0       // failsafe: hold the last value
#define FS_CENTER   1       // failsafe: center
#define FS_NOPULSE  2       // failsafe: no pulses

// Output: 8 B. The source is fixed (OUT_SRC in main.c), 'ch' is unused.
// opt: bit 0 = reversed servo, bits 1-2 = FS_* (ignored for throttle).
typedef struct {
    uint8_t  ch;
    uint8_t  opt;
    uint16_t min, mid, max; // us
} out_cfg_t;

#define OUT_REV(c)          ((c)->opt & 1u)
#define OUT_FS(c)           (((c)->opt >> 1) & 3u)
#define OUT_SET_REV(c, v)   ((c)->opt = (uint8_t)(((c)->opt & ~1u) | ((v) ? 1u : 0u)))
#define OUT_SET_FS(c, v)    ((c)->opt = (uint8_t)(((c)->opt & ~6u) | (((v) & 3u) << 1)))

// GY-86 mounting (X axis printed on the MPU board, components up / down)
enum { MOUNT_UP_FWD = 0, MOUNT_UP_AFT, MOUNT_DOWN_FWD, MOUNT_DOWN_AFT };

// Sticks AIL, ELE, RUD
enum { ST_AIL = 0, ST_ELE, ST_RUD };

typedef struct {
    uint8_t   format;       // SETTINGS_FORMAT
    uint8_t   mount;        // MOUNT_*
    uint16_t  fs_ms;        // failsafe after channel loss [ms]
    out_cfg_t out[OUT_COUNT];
    uint16_t  vbat_scale;   // divider ratio x10 (Matek vbat_scale)
    uint8_t   servo_hz;     // index into RATE_HZ: outputs 1, 2, 4, 5, 6 (TIM2 + TIM3)
    uint8_t   thr_hz;       // index into RATE_HZ: throttle (TIM16)
    uint8_t   ch_mode;      // mode channel 7-16
    uint8_t   ch_rescue;    // Rescue channel 7-16, 0 = off
    uint8_t   ch_gain;      // gain channel 7-16, 0 = off
    uint8_t   ch_arm;       // ARM channel 5 or 7-16, 0 = off (the transmitter guards the motor)
    uint8_t   acc_valid;    // accelerometer calibration done
    uint8_t   stick_valid;  // stick Self Check done
    int16_t   acc_off[3];   // offset [LSB] in sensor axes
    int16_t   acc_gain[3];  // scale Q12 (4096 = 1.0)
    uint16_t  stick[3][3];  // AIL/ELE/RUD: min, center, max [us]
    // ---- since format 0xB3 ----
    uint8_t   wing;         // WING_*
    uint8_t   corr_rev;     // bits 0-2: reversed correction AIL, ELE, RUD
    uint8_t   g_stab[3];    // Stabilize gain AIL/ELE/RUD [%] 0-200
    uint8_t   g_lvl[2];     // Level gain AIL/ELE [%] 0-200
    uint8_t   prio[3];      // stick priority AIL/ELE/RUD [%] 10-100 (correction fades out at this deflection)
    uint8_t   lim[2];       // roll / pitch limit [deg], 0-9 = no limit
    int8_t    offs[2];      // Level offset roll / pitch [deg] (pitch + = nose up)
    int8_t    resc_pitch;   // Rescue + link loss: pitch [deg] (- = nose down)
    uint8_t   resc_thr;     // Rescue: max pilot throttle [%] once level, 0 = always off
    // ---- since format 0xB4 (current) ----
    uint8_t   cur_on;       // current sensor on the Curr input (PA5) enabled
    uint8_t   res4;
    uint16_t  cur_scale;    // scale [A/V x10] (e.g. 400 = 40 A/V)
    int16_t   cur_offs;     // sensor voltage at 0 A [mV]
    // ---- since format 0xB5 (compass) ----
    uint8_t   mag_valid;    // compass calibration done
    uint8_t   mag_map;      // chip axes rotation relative to the MPU 0-7 (found by calibration)
    int8_t    mag_decl;     // magnetic declination [deg] (+ = east)
    uint8_t   res5;
    int16_t   mag_off[3];   // offset (hard iron) [LSB] in chip axes
    int16_t   mag_scale[3]; // axis scale Q12
    uint32_t  crc;          // CRC32 from format up to crc
} settings_t;

enum { WING_NORMAL = 0, WING_DELTA, WING_VTAIL };

extern settings_t cfg;
extern const uint16_t RATE_HZ[4];

void settings_defaults(void);
void settings_load(void);
void settings_changed(void);            // save in ~1 s (call after every change)
void settings_tick(uint32_t now);       // from the main loop
void settings_save(void);               // immediately
void bootloader_request(uint8_t mode);  // request for FCBL: 1 = cable, 2 = radio CRSF (FCBL v2); then reset
