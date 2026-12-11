// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "i2c.h"
#include "regs.h"
#include "systime.h"

// 400 kHz with I2CCLK = PCLK 64 MHz: PRESC 1 (31.25 ns), SCLL 48 (1.5 us),
// SCLH 24 (0.75 us), SDADEL 2, SCLDEL 5 -> period ~2.5 us incl. rise time.
#define TIMING_400K     0x1042172Fu
#define TIMEOUT_MS      3u

enum { S_IDLE, S_WREG, S_WTC, S_RD, S_STOP };

uint32_t i2c_errors;

static uint8_t  st, j_addr, j_reg, j_n, j_i;
static uint8_t *j_buf;
static uint32_t j_ms;
static uint8_t  result;

static void delay_us(unsigned us) {
    for (volatile unsigned i = 0; i < us * 8u; i++) {}  // rough estimate at 64 MHz
}

// Release a stuck bus: SCL as GPIO, 9 clocks, STOP.
static void bus_recover(void) {
    REG(GPIOA + GPIO_BSRR) = (1u << 11) | (1u << 12);
    gpio_mode(GPIOA, 11, 1);                // SCL output (open-drain)
    gpio_mode(GPIOA, 12, 1);                // SDA output (open-drain)
    for (int i = 0; i < 9; i++) {
        REG(GPIOA + GPIO_BSRR) = 1u << (11 + 16); delay_us(5);
        REG(GPIOA + GPIO_BSRR) = 1u << 11;        delay_us(5);
    }
    // STOP: SDA from 0 to 1 while SCL = 1
    REG(GPIOA + GPIO_BSRR) = 1u << (12 + 16); delay_us(5);
    REG(GPIOA + GPIO_BSRR) = 1u << 12;        delay_us(5);
    gpio_af(GPIOA, 11, 6);
    gpio_af(GPIOA, 12, 6);
}

static void periph_reset(void) {
    REG(I2C2 + I2C_CR1) = 0;                // PE = 0 resets the state
    for (volatile int i = 0; i < 20; i++) {}
    REG(I2C2 + I2C_TIMINGR) = TIMING_400K;
    REG(I2C2 + I2C_CR1) = 1u;               // PE
}

void i2c_init(void) {
    REG(RCC_APBENR1) |= (1u << 22);         // I2C2
    gpio_opendrain(GPIOA, 11);
    gpio_opendrain(GPIOA, 12);
    gpio_pull(GPIOA, 11, 1);                // weak internal pull-ups in addition (the main ones are on the GY-86)
    gpio_pull(GPIOA, 12, 1);
    bus_recover();
    periph_reset();
    st = S_IDLE;
}

static void fail(void) {
    i2c_errors++;
    periph_reset();
    if (!(REG(GPIOA + GPIO_IDR) & (1u << 12))) { bus_recover(); periph_reset(); }
    st = S_IDLE;
    result = I2C_ERR;
}

int i2c_read_start(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
    if (st != S_IDLE || n == 0) return -1;
    j_addr = addr; j_reg = reg; j_buf = buf; j_n = n; j_i = 0;
    j_ms = millis();
    result = I2C_BUSY;
    REG(I2C2 + I2C_ICR) = 0x3F38u;          // clear flags
    REG(I2C2 + I2C_CR2) = ((uint32_t)addr << 1) | (1u << 16) | I2C_CR2_START;
    st = S_WREG;
    return 0;
}

int i2c_poll(void) {
    if (st == S_IDLE) {
        int r = result;
        if (r == I2C_DONE || r == I2C_ERR) { result = I2C_IDLE; return r; }
        return I2C_IDLE;
    }
    uint32_t isr = REG(I2C2 + I2C_ISR);
    if (isr & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO) || millis() - j_ms > TIMEOUT_MS) {
        fail();
        result = I2C_IDLE;
        return I2C_ERR;
    }
    switch (st) {
    case S_WREG:
        if (isr & I2C_ISR_TXIS) { REG(I2C2 + I2C_TXDR) = j_reg; st = S_WTC; }
        break;
    case S_WTC:
        if (isr & I2C_ISR_TC) {
            REG(I2C2 + I2C_CR2) = ((uint32_t)j_addr << 1) | I2C_CR2_RD | ((uint32_t)j_n << 16) |
                                  I2C_CR2_AUTOEND | I2C_CR2_START;
            st = S_RD;
        }
        break;
    case S_RD:
        while ((REG(I2C2 + I2C_ISR) & I2C_ISR_RXNE) && j_i < j_n) j_buf[j_i++] = (uint8_t)REG(I2C2 + I2C_RXDR);
        if (j_i >= j_n) st = S_STOP;
        break;
    case S_STOP:
        if (isr & I2C_ISR_STOPF) {
            REG(I2C2 + I2C_ICR) = I2C_ISR_STOPF;
            st = S_IDLE;
            result = I2C_IDLE;
            return I2C_DONE;
        }
        break;
    }
    return I2C_BUSY;
}

int i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
    if (i2c_read_start(addr, reg, buf, n)) return -1;
    for (;;) {
        int r = i2c_poll();
        if (r == I2C_DONE) return 0;
        if (r == I2C_ERR) return -1;
    }
}

// Write 'n' bytes (n = 0: address only = scan), AUTOEND. 0 = OK.
static int write_bytes(uint8_t addr, const uint8_t *d, uint8_t n) {
    if (st != S_IDLE) return -1;
    REG(I2C2 + I2C_ICR) = 0x3F38u;
    REG(I2C2 + I2C_CR2) = ((uint32_t)addr << 1) | ((uint32_t)n << 16) | I2C_CR2_AUTOEND | I2C_CR2_START;
    uint8_t i = 0;
    uint32_t t = millis();
    for (;;) {
        uint32_t isr = REG(I2C2 + I2C_ISR);
        if (isr & I2C_ISR_NACKF) {
            // STOP is sent automatically; wait for it and clear
            uint32_t t2 = millis();
            while (!(REG(I2C2 + I2C_ISR) & I2C_ISR_STOPF) && millis() - t2 <= TIMEOUT_MS) {}
            REG(I2C2 + I2C_ICR) = I2C_ISR_NACKF | I2C_ISR_STOPF;
            return 1;
        }
        if (isr & (I2C_ISR_BERR | I2C_ISR_ARLO) || millis() - t > TIMEOUT_MS) { fail(); result = I2C_IDLE; return -1; }
        if ((isr & I2C_ISR_TXIS) && i < n) REG(I2C2 + I2C_TXDR) = d[i++];
        if (isr & I2C_ISR_STOPF) { REG(I2C2 + I2C_ICR) = I2C_ISR_STOPF; return 0; }
    }
}

int i2c_probe(uint8_t addr) { return write_bytes(addr, 0, 0) == 0; }

int i2c_cmd(uint8_t addr, uint8_t cmd) {
    int r = write_bytes(addr, &cmd, 1);
    if (r > 0) i2c_errors++;
    return r ? -1 : 0;
}

int i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t d[2] = { reg, val };
    int r = write_bytes(addr, d, 2);
    if (r > 0) i2c_errors++;
    return r ? -1 : 0;
}
