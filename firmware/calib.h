// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Accelerometer calibration in 6 positions and stick Self Check.
// Driven by CRSF commands (ELRS Lua): a confirmation box (OK = next step),
// "in progress" with polling between steps. State is kept in RAM only.
#pragma once
#include <stdint.h>
#include "mpu6050.h"

enum { CMD_ACAL = 0, CMD_SCHK, CMD_MCAL, CMD_RESTART, CMD_DEFAULTS, CMD_BL, CMD_CAP, CMD_COUNT };

void calib_cmd(unsigned k, unsigned action);        // from params: START / CONFIRM / CANCEL
void calib_sample(const mpu_raw_t *r);              // every MPU sample (sensor axes, uncorrected)
void calib_tick(uint32_t now, int link_ok);         // from the main loop
int  calib_wiggle(void);                            // Self Check confirmation: +1 / -1 aileron deflection, 0 none
