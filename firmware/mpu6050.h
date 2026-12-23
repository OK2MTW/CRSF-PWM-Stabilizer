// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// MPU6050 on the GY-86: gyro +-2000 dps (16.4 LSB/dps), accelerometer +-8 g
// (4096 LSB/g), DLPF 42 Hz, 1 kHz sampling. I2C bypass enabled
// (HMC5883L visible on the bus).
#pragma once
#include <stdint.h>

#define MPU_ADDR        0x68
#define MPU_ACC_1G      4096

typedef struct { int16_t ax, ay, az, gx, gy, gz, temp; } mpu_raw_t;

int  mpu_init(void);                        // 0 = OK
int  mpu_start(void);                       // start a 14-byte read (non-blocking)
int  mpu_parse(mpu_raw_t *r);               // after I2C_DONE; 0 = only zeros (sensor lost power, asleep)
int  mpu_resume(void);                      // set the registers again in flight: no reset, no wait; 0 = OK
