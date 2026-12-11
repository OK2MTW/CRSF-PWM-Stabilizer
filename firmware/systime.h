// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#pragma once
#include <stdint.h>
#include "regs.h"
extern volatile uint32_t sys_ms;
static inline uint32_t millis(void) { return sys_ms; }
