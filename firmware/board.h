// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// CRSF-PWM Stabilizer - Matek CRSF-PWM-6 board (STM32G031G8): pins and constants
#pragma once

#define FW_NAME         "CRSF-PWM Stab" // no slash (Lua would show it as _)
#define FW_SERIAL       0x4D535442u     // "MSTB"
#define FW_VERSION_MAJ  1
#define FW_VERSION_MIN  0
#define FW_VERSION_PAT  0

#define SYSCLK_HZ       64000000u   // HSI16 + PLL (x8 / 2)

#define UART1_BAUD      420000u     // CRSF from the ELRS receiver
#define UART2_BAUD      115200u     // PC: bootloader, [diag] debug output, CRSF test

#define BL_REQ_ADDR     0x08002800u // FCBL page: byte 0 = 1 -> bootloader (cable), 2 -> radio bootloader
#define BL_INFO_ADDR    0x08000040u // FCBL v2+: "FCBL", version (v1 has code here)
#define APP_ADDR        0x08003000u
#define SETTINGS_ADDR   0x0800F800u // own settings page (end of the application area)

#define CRSF_ADDR_SELF  0xC8        // flight controller - required by ELRS 3.x

// LED (from the pin map of the Matek firmware, verified: active low)
#define LED_PORT        GPIOC
#define LED_PIN         14
#define LED_ACTIVE_LOW  1

// Outputs 1-6 (table in outputs.c)
#define OUT_COUNT       6
#define OUT_THROTTLE    2           // index of output 3 = throttle (no link = motor off)
#define PWM_MOTOR_OFF   988

// Battery measurement: PA4 = ADC IN4, divider 1k:10k
#define VBAT_ADC_CH     4
#define CUR_ADC_CH      5           // PA5 = Curr input of the Matek board (0-3.3 V)
#define VBAT_DIV_X10    110         // divider ratio x10 (Matek vbat_scale 110)

#define FAILSAFE_MS     250

// Sensor loop
#define LOOP_US         2000u       // 500 Hz
