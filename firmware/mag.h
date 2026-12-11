// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// HMC5883L compass (GY-86, I2C 0x1E behind the MPU bypass): heading for
// telemetry only (stabilization does not use it). Calibration by rotating
// the model finds the offset (hard iron), axis scale and the rotation of the
// chip axes relative to the MPU (from the gyro).
#pragma once
#include <stdint.h>

#define MAG_ADDR    0x1E

typedef struct {
    uint8_t  ok;            // sensor initialized
    uint8_t  valid;         // heading valid (calibration done)
    int16_t  raw[3];        // raw data in chip axes (X, Y, Z)
    int16_t  body[3];       // calibrated, in model axes (X forward, Y left, Z up)
    int32_t  heading;       // heading 1e-5 deg, -180..180 (0 = north, + = east), declination included
    uint32_t errors;
} mag_t;

extern mag_t mag;

int  mag_init(void);                    // 0 = OK
int  mag_tick(uint32_t now);            // read every 20 ms (blocking I2C ~0.2 ms); 1 = did read
void mag_cmd(unsigned action);          // Compass calibration command from Lua (CS_*)
void mag_cal_tick(uint32_t now);        // calibration timeout
