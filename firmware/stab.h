// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Flight modes and stabilization, integer math.
// Axis commands in "us from center" (+-512 = full deflection, like a 988-2012 channel):
//   AIL + = roll right, ELE + = nose down (stick forward), RUD + = right.
// The correction direction can be reversed per axis (cfg.corr_rev).
#pragma once
#include <stdint.h>

enum { M_OFF = 0, M_STAB, M_LEVEL, M_RESCUE, M_FAILSAFE };
enum { AX_AIL = 0, AX_ELE, AX_RUD };

typedef struct {
    int16_t  d[3];          // AIL/ELE/RUD command [us from center] incl. correction
    int16_t  corr[3];       // correction alone (diagnostics)
    uint16_t thr_us;        // throttle [us]
    uint8_t  mode;          // M_*
    uint8_t  req_level_nocal;   // Level/Rescue requested without ACC calibration
    uint8_t  rescue_level;  // Rescue: model is level, throttle allowed
    uint16_t gain_k;        // gain knob factor 0-1000
    uint16_t launch;        // launch assistance 0-1000 (0 = off)
    uint8_t  spin;          // Rescue / link loss: stopping a spin
} stab_out_t;

extern stab_out_t st;

// link_ok: channels valid; sens_ok: sensor + gyro calibration; armed: ARM (or ARM disabled)
void stab_run(int link_ok, int sens_ok, int armed, uint32_t now);
