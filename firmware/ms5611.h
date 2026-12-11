// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// MS5611 (GY-86, I2C 0x77): pressure, temperature, relative altitude and vario.
// Call baro_tick() only while the I2C bus is free (right after the MPU read
// completes); one step takes ~0.2 ms (blocking I2C).
#pragma once
#include <stdint.h>

#define BARO_ADDR   0x77

typedef struct {
    uint8_t  ok;            // sensor initialized, data valid
    uint8_t  zeroed;        // altitude zero set
    int32_t  p_pa;          // pressure [Pa]
    int32_t  temp;          // temperature [0.01 deg C]
    int32_t  alt_cm;        // altitude above zero [cm] (filtered)
    int32_t  vario_cms;     // climb rate [cm/s] (filtered)
    uint32_t errors;
} baro_t;

extern baro_t baro;

int  baro_init(void);               // 0 = OK (reset + PROM)
int  baro_tick(uint32_t now);       // one measurement step (20 ms conversion); 1 = used the bus
void baro_zero(void);               // new altitude zero (ARM)
