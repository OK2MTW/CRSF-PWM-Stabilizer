// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Module ID in the OTP area (see modid.c).
#pragma once
#include <stdint.h>

enum { MODID_OK = 0, MODID_GROUND = 1, MODID_BAD = 2, MODID_FULL = 3, MODID_FLASH = 4 };

uint16_t modid_get(void);           // 0 = no ID written yet
int      modid_set(uint16_t id);    // 1..65534, writes one OTP double word; MODID_*
unsigned modid_free(void);          // free OTP double words (changes left)
void     modid_uid(uint8_t uid[12]);// 96-bit unique device ID of the chip
