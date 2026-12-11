// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "ms5611.h"
#include "i2c.h"
#include "systime.h"

// Commands per the MS5611-01BA03 datasheet (TE Connectivity)
#define CMD_RESET       0x1E
#define CMD_D1_4096     0x48        // pressure, OSR 4096 (max. 9.04 ms)
#define CMD_D2_4096     0x58        // temperature, OSR 4096
#define CMD_ADC         0x00
#define CMD_PROM        0xA0        // + 2*k, k = 0..7

#define CONV_MS         20u        // 50 Hz: less sensor self-heating (drift after start-up)
#define TEMP_EVERY      10          // temperature once per 10 pressure readings
#define ZERO_SKIP       100         // discard the first ~2 s after power-up
#define ZERO_N          32          // average for the altitude zero

baro_t baro;

static uint16_t C[7];               // C1..C6 (index 1-6)
static uint32_t D2;                 // last temperature (raw)
static uint8_t  pend;               // 0 none, 1 waiting for pressure, 2 waiting for temperature
static uint8_t  n_p;                // pressure readings since the last temperature
static uint32_t t_cmd, t_last_p;
static int32_t  p0;                 // pressure at zero [Pa]
static int32_t  zero_acc;
static int16_t  zero_cnt;           // < 0: discard, 0..ZERO_N-1: average, ZERO_N: done
static int32_t  alt_q;              // altitude [cm * 16]
static uint8_t  have_alt;

static void wait_ms(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) {} }

int baro_init(void) {
    baro.ok = 0;
    if (i2c_cmd(BARO_ADDR, CMD_RESET)) return -1;
    wait_ms(5);                                     // reload PROM 2.8 ms
    for (int k = 1; k <= 6; k++) {
        uint8_t b[2];
        if (i2c_read_regs(BARO_ADDR, (uint8_t)(CMD_PROM + 2 * k), b, 2)) return -2;
        C[k] = (uint16_t)((b[0] << 8) | b[1]);
        if (C[k] == 0 || C[k] == 0xFFFFu) return -3;
    }
    pend = 0; n_p = 0; D2 = 0;
    zero_cnt = -ZERO_SKIP; zero_acc = 0; have_alt = 0;
    baro.zeroed = 0;
    baro.ok = 1;
    return 0;
}

void baro_zero(void) {
    if (!baro.ok) return;
    zero_cnt = 0; zero_acc = 0;
}

static int start(uint8_t cmd, uint32_t now) {
    if (i2c_cmd(BARO_ADDR, cmd)) { baro.errors++; return -1; }
    t_cmd = now;
    return 0;
}

// Compensation per the datasheet (1st and 2nd order), result is pressure [Pa]
static int32_t compensate(uint32_t D1) {
    int32_t dT = (int32_t)D2 - ((int32_t)C[5] << 8);
    int32_t TEMP = 2000 + (int32_t)(((int64_t)dT * C[6]) >> 23);
    int64_t OFF  = ((int64_t)C[2] << 16) + (((int64_t)C[4] * dT) >> 7);
    int64_t SENS = ((int64_t)C[1] << 15) + (((int64_t)C[3] * dT) >> 8);
    if (TEMP < 2000) {
        int64_t t2 = (int64_t)(TEMP - 2000) * (TEMP - 2000);
        int64_t OFF2 = 5 * t2 / 2, SENS2 = 5 * t2 / 4;
        if (TEMP < -1500) {
            int64_t t3 = (int64_t)(TEMP + 1500) * (TEMP + 1500);
            OFF2 += 7 * t3; SENS2 += 11 * t3 / 2;
        }
        TEMP -= (int32_t)(((int64_t)dT * dT) >> 31);
        OFF -= OFF2; SENS -= SENS2;
    }
    baro.temp = TEMP;
    return (int32_t)(((((int64_t)D1 * SENS) >> 21) - OFF) >> 15);
}

// altitude [cm] from pressure: h = R*T/(M*g) * ln(p0/p), T = 288.15 K (standard atmosphere)
// 8434.6 m * ln(p0/p), ln(p0/p) ~ 2u + 2u^3/3, u = (p0-p)/(p0+p)
static int32_t altitude_cm(int32_t p) {
    int64_t num = (int64_t)(p0 - p), den = (int64_t)(p0 + p);
    if (den <= 0) return 0;
    int64_t h = num * 1686920 / den;                // 2u * 843460 cm
    // 3rd order correction (u^2/3 * h), contributes > 1 cm above ~1 km
    h += h * ((num * num * 1000) / (den * den)) / 3000;
    return (int32_t)h;
}

int baro_tick(uint32_t now) {
    if (!baro.ok) return 0;
    if (pend == 0) {                                // first step: temperature
        if (start(CMD_D2_4096, now) == 0) pend = 2;
        return 1;
    }
    if (now - t_cmd < CONV_MS) return 0;
    uint8_t b[3];
    if (i2c_read_regs(BARO_ADDR, CMD_ADC, b, 3)) { baro.errors++; pend = 0; return 1; }
    uint32_t adc = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    uint8_t was = pend;
    // start the next conversion now so it runs during processing
    if (n_p >= TEMP_EVERY || D2 == 0) { n_p = 0; pend = start(CMD_D2_4096, now) ? 0 : 2; }
    else { n_p++; pend = start(CMD_D1_4096, now) ? 0 : 1; }
    if (adc == 0) return 1;                           // conversion was not finished
    if (was == 2) { D2 = adc; return 1; }

    int32_t p = compensate(adc);
    if (p < 10000 || p > 120000) { baro.errors++; return 1; }
    baro.p_pa = p;

    // altitude zero: average of ZERO_N readings
    if (zero_cnt < ZERO_N) {
        if (zero_cnt++ < 0) return 1;                 // discard after power-up
        zero_acc += p - 100000;
        if (zero_cnt == ZERO_N) {
            p0 = 100000 + zero_acc / ZERO_N;
            alt_q = 0; baro.alt_cm = 0; baro.vario_cms = 0;
            have_alt = 0; baro.zeroed = 1;
        }
        return 1;
    }

    // altitude filter (tau ~ 0.35 s) and vario filter (tau ~ 0.7 s) at ~45 Hz
    int32_t h = altitude_cm(p);
    int32_t prev = alt_q;
    if (!have_alt) { alt_q = h * 16; prev = alt_q; have_alt = 1; t_last_p = now; }
    else alt_q += (h * 16 - alt_q) / 16;
    uint32_t dt = now - t_last_p;
    t_last_p = now;
    if (dt > 0 && dt < 300) {
        int32_t v = (alt_q - prev) * 1000 / 16 / (int32_t)dt;
        baro.vario_cms += (v - baro.vario_cms) / 32;
    }
    baro.alt_cm = alt_q / 16;
    return 1;
}
