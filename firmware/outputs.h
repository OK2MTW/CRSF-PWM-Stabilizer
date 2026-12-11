// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#pragma once
void outputs_init(void);
void output_us(unsigned i, unsigned us);   // 0 = no pulses
void outputs_set_rate(unsigned servo_hz, unsigned thr_hz);
