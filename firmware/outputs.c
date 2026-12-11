// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Outputs 1-6: servo PWM. Rate: TIM2 + TIM3 (outputs 1, 2, 4, 5, 6) shared,
// TIM16 (output 3 = throttle) separate.
#include "outputs.h"
#include "regs.h"
#include "board.h"

typedef struct { uint32_t port; uint8_t pin, af; uint32_t tim; uint8_t ch; } out_t;

static const out_t OUT[OUT_COUNT] = {
    { GPIOA, 0, 2, TIM2,  1 },   // 1
    { GPIOA, 1, 2, TIM2,  2 },   // 2
    { GPIOB, 8, 2, TIM16, 1 },   // 3 (throttle)
    { GPIOC, 6, 2, TIM2,  3 },   // 4
    { GPIOB, 1, 1, TIM3,  4 },   // 5
    { GPIOB, 0, 1, TIM3,  3 },   // 6
};

static void tim_init(uint32_t t) {
    REG(t + TIM_CR1) = 0;
    REG(t + TIM_PSC) = SYSCLK_HZ / 1000000u - 1u;   // 1 us
    REG(t + TIM_ARR) = 20000u - 1u;                 // 50 Hz
    REG(t + TIM_EGR) = 1;                           // UG
    REG(t + TIM_CR1) = (1u << 7) | 1u;              // ARPE, CEN
}

void outputs_init(void) {
    REG(RCC_APBENR1) |= (1u << 0) | (1u << 1);      // TIM2, TIM3
    REG(RCC_APBENR2) |= (1u << 17);                 // TIM16
    tim_init(TIM2);
    tim_init(TIM3);
    tim_init(TIM16);
    REG(TIM16 + TIM_BDTR) |= (1u << 15);            // MOE (TIM16 has a break input)

    for (unsigned i = 0; i < OUT_COUNT; i++) {
        const out_t *o = &OUT[i];
        uint32_t ccmr = o->tim + (o->ch <= 2 ? TIM_CCMR1 : TIM_CCMR2);
        unsigned sh = (o->ch == 1 || o->ch == 3) ? 0 : 8;
        // PWM mode 1 (110) + preload
        REG(ccmr) = (REG(ccmr) & ~(0xFFu << sh)) | ((6u << 4) | (1u << 3)) << sh;
        REG(o->tim + TIM_CCR1 + 4u * (o->ch - 1u)) = 0;          // no pulses
        REG(o->tim + TIM_CCER) |= 1u << (4u * (o->ch - 1u));     // CCxE
        gpio_af(o->port, o->pin, o->af);
    }
}

void output_us(unsigned i, unsigned us) {
    if (i >= OUT_COUNT) return;
    if (us) {
        if (us < 800) us = 800;
        if (us > 2200) us = 2200;
    }
    const out_t *o = &OUT[i];
    REG(o->tim + TIM_CCR1 + 4u * (o->ch - 1u)) = us;
}

void outputs_set_rate(unsigned servo_hz, unsigned thr_hz) {
    uint32_t a = 1000000u / servo_hz - 1u, b = 1000000u / thr_hz - 1u;
    if (REG(TIM2 + TIM_ARR) != a) { REG(TIM2 + TIM_ARR) = a; REG(TIM3 + TIM_ARR) = a; }
    if (REG(TIM16 + TIM_ARR) != b) REG(TIM16 + TIM_ARR) = b;
}