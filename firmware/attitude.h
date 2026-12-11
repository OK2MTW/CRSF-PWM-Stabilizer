// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Attitude estimate (roll, pitch) in integers, no FPU.
// The gravity vector in sensor axes is rotated by the gyro and slowly pulled
// towards the accelerometer (complementary filter, ~2 s). Angles via CORDIC.
// Model axes (after mounting): X forward, Y left, Z up (accelerometer at rest +1 g on Z).
// roll = atan2(ay, az): + = right wing down; pitch = atan2(ax, |ay,az|): + = nose up.
#pragma once
#include <stdint.h>
#include "mpu6050.h"

#define ATT_DEG         100000      // angle unit: 1e-5 degree

typedef struct {
    int32_t roll, pitch;            // 1e-5 deg
    int16_t rate[3];                // gyro without bias, LSB (32.8 LSB/dps)
    uint8_t cal_done;               // gyro calibration done
    uint8_t acc_ok;                 // accelerometer within 0.75-1.25 g (used)
    int32_t g[3];                   // estimated gravity vector (up) in model axes, accelerometer LSB
} att_t;

extern att_t att;

void att_reset(void);                                   // recalibrate the gyro
void att_update(const mpu_raw_t *r, uint32_t dt_us);
int32_t cordic_atan2(int32_t y, int32_t x, int32_t *mag);   // 1e-5 deg, mag optional
