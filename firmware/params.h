// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// CRSF parameters (tree for the ELRS Lua "Other Devices" / mstab.lua)
#pragma once
#include <stdint.h>
#include "uart.h"

#define PARAM_COUNT 88

extern uint32_t param_vbat_mv;      // voltage shown in Info (set by main)
extern uint8_t  param_action;       // after the reply is sent: 1 restart, 2 bootloader
extern const char *param_sens;      // sensors found (set by main)
extern int32_t  param_cur_ma;       // current [mA] (set by main)
extern uint32_t param_cap_mah;      // consumed capacity [mAh] (counted by main, reset at start-up)
extern uint8_t  param_cap_reset;    // 1 = reset capacity (command from Lua)
extern uint8_t  param_ground;       // 1 = on the ground: disarmed, throttle low, motor off (set by main)

// pl = payload of the extended frame (dest, orig, ...), n = its length
void params_read(uart_t *u, const uint8_t *pl, uint8_t n);     // 0x2C
void params_write(uart_t *u, const uint8_t *pl, uint8_t n);    // 0x2D

// command state (CMD_* in calib.h); the text is copied
void    param_cmd_set(unsigned k, uint8_t status, const char *info);
uint8_t param_cmd_status(unsigned k);
int     param_cmd_info_is(unsigned k, const char *s);
