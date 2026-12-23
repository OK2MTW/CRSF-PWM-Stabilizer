// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Attitude estimate (roll, pitch) in integers, no FPU.
// The gravity vector in sensor axes is rotated by the gyro (Mahony-style
// correction towards the accelerometer). The accelerometer is trusted only
// when it measures gravity alone: near 1 g, slow rotation, no turn, no shock
// or throttle burst in the last 2.5 s. In flight the correction is weak and
// capped (roll ~3 s, pitch ~10 s, max 2 deg/s), so forward / backward
// acceleration (launch, climb-out, braking, tail slide) and coordinated turns
// do not tilt the estimate. On the ground at rest it converges fast and trims
// the gyro zero. Angles via CORDIC.
// The filter keeps track of its own uncertainty (2 % of the rotated angle,
// saturated gyro, sensor outage, lasting disagreement with the accelerometer).
// While it is high, the estimate settles fast and the centrifugal acceleration
// is subtracted using a typical flight speed, so bank is visible in a turn too.
// Model axes (after mounting): X forward, Y left, Z up (accelerometer at rest +1 g on Z).
// roll = atan2(ay, az): + = right wing down; pitch = atan2(ax, |ay,az|): + = nose up.
#pragma once
#include <stdint.h>
#include "mpu6050.h"

#define ATT_DEG         100000      // angle unit: 1e-5 degree

typedef struct {
    int32_t roll, pitch;            // 1e-5 deg
    int32_t rate[3];                // gyro without bias, 32.8 units per dps (up to 2000 dps)
    uint8_t cal_done;               // gyro calibration done
    uint8_t acc_ok;                 // accelerometer used right now (aw > 0)
    uint8_t aw;                     // accelerometer weight 0-100 %
    uint8_t flight;                 // flight phase (ARM / motor / throw; back on the ground after 3 s at rest)
    uint8_t hold;                   // gyro only after a shock or a throttle burst
    uint8_t still;                  // at rest (as on the ground)
    int32_t unc[2];                 // estimated own error of roll, pitch [1e-6 deg] (pitch settles slower)
    int32_t conf;                   // 0-1000: trust in the angles (0 = control the rates only)
    int32_t load;                   // load factor along Z [1/1024 g], level = 1024
    int32_t fwd;                    // forward acceleration without gravity [1/1024 g] (launch detection)
    int32_t cos_roll, cos_pitch;    // Q10
    int32_t g[3];                   // estimated gravity vector (up) in model axes, accelerometer LSB
} att_t;

extern att_t att;

void att_reset(void);                                   // recalibrate the gyro
void att_gap(uint32_t ms);                              // no samples for this long (sensor outage), keeps the gyro zero
// flight = ARM switch on or motor running; thr_us = throttle output (988-2012)
void att_set_ctrl(uint8_t flight, uint16_t thr_us);
void att_update(const mpu_raw_t *r, uint32_t dt_us);
int32_t cordic_atan2(int32_t y, int32_t x, int32_t *mag);   // 1e-5 deg, mag optional
