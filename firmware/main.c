// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// CRSF-PWM Stabilizer for the Matek CRSF-PWM-6 board (modes Off / Stabilize / Level, Rescue)
//   CRSF channels from ELRS (UART1) -> 6 PWM outputs with fixed functions
//   (AIL1, ELE, throttle, RUD, AIL2, CH6 pass-through), servo / throttle rate,
//   failsafe = motor off, ARM on a selectable channel, LED, battery,
//   CRSF parameters, bootloader; 64 MHz, I2C2 + MPU6050 (GY-86), 6-position
//   accelerometer calibration, mounting, stick Self Check, 500 Hz attitude
//   estimate, baro, compass, GPS telemetry, [diag] debug output on UART2.
#include "regs.h"
#include "board.h"
#include "uart.h"
#include "crsf.h"
#include "modid.h"
#include "outputs.h"
#include "systime.h"
#include "settings.h"
#include "params.h"
#include "i2c.h"
#include "mpu6050.h"
#include "attitude.h"
#include "calib.h"
#include "stab.h"
#include "ms5611.h"
#include "mag.h"
#include "gps.h"

// altitude is re-zeroed at ARM only within this distance of the last zero (further = probably airborne)
#define ARM_ZERO_MAX_CM  1000

// source of outputs 1-6: channel CH1 (AIL1), CH2, CH3 (throttle), CH4, CH1 (AIL2), CH6
static const uint8_t OUT_SRC[OUT_COUNT] = { 0, 1, 2, 3, 0, 5 };

volatile uint32_t sys_ms;
void SysTick_Handler(void) { sys_ms++; }

void *memset(void *d, int c, unsigned n) { uint8_t *p = d; while (n--) *p++ = (uint8_t)c; return d; }
void *memcpy(void *d, const void *s, unsigned n) { uint8_t *p = d; const uint8_t *q = s; while (n--) *p++ = *q++; return d; }

// ---------- 64 MHz clock ----------
static void clock_init(void) {
    // flash: 2 wait states (above 48 MHz), prefetch + instruction cache
    REG(F_ACR) = (REG(F_ACR) & ~7u) | 2u | (1u << 8) | (1u << 9);
    while ((REG(F_ACR) & 7u) != 2u) {}
    // PLL: HSI16 / M1 * N8 = 128 MHz VCO, R / 2 = 64 MHz
    REG(RCC_CR) &= ~(1u << 24);
    while (REG(RCC_CR) & (1u << 25)) {}
    REG(RCC_PLLCFGR) = (1u << 29) | (1u << 28) | (8u << 8) | (0u << 4) | 2u;
    REG(RCC_CR) |= (1u << 24);
    while (!(REG(RCC_CR) & (1u << 25))) {}
    REG(RCC_CFGR) = (REG(RCC_CFGR) & ~7u) | 2u;            // SW = PLLRCLK
    while (((REG(RCC_CFGR) >> 3) & 7u) != 2u) {}
}

// TIM14: free-running 1 MHz counter (16 bit) for measuring dt
static void micros_init(void) {
    REG(RCC_APBENR2) |= (1u << 15);
    REG(TIM14 + TIM_PSC) = SYSCLK_HZ / 1000000u - 1u;
    REG(TIM14 + TIM_ARR) = 0xFFFFu;
    REG(TIM14 + TIM_EGR) = 1;
    REG(TIM14 + TIM_CR1) = 1;
}
static inline uint16_t micros16(void) { return (uint16_t)REG(TIM14 + TIM_CNT); }

// ---------- LED ----------
// waiting for link = short flash once per s, link OK = solid,
// failsafe = slow blink (0.5 s / 0.5 s), sensor error = 2 flashes per s.
static void led_set(int on) {
    if (LED_ACTIVE_LOW) on = !on;
    REG(LED_PORT + GPIO_BSRR) = on ? (1u << LED_PIN) : (1u << (LED_PIN + 16));
}

static void led_update(int state, int sens_err) {
    uint32_t t = millis() % 1000u;
    int on;
    if (sens_err) on = t < 100 || (t >= 250 && t < 350);
    else if (state == 0) on = t < 100;
    else if (state == 1) on = 1;
    else on = t < 500;
    led_set(on);
}

// ---------- ADC (battery voltage) ----------
static void adc_init(void) {
    REG(RCC_APBENR2) |= (1u << 20);                 // ADC
    REG(ADC_CR) = (1u << 28);                       // ADVREGEN
    for (volatile int i = 0; i < 8000; i++) {}      // >20 us
    REG(ADC_CFGR2) = (1u << 30);                    // PCLK/2 = 32 MHz
    REG(ADC_CR) |= (1u << 31);                      // ADCAL
    while (REG(ADC_CR) & (1u << 31)) {}
    REG(ADC_SMPR) = 7;                              // 160.5 cycles
    REG(ADC_ISR) = 1;
    REG(ADC_CR) |= 1;                               // ADEN
    while (!(REG(ADC_ISR) & 1)) {}
    REG(ADC_CHSELR) = 1u << VBAT_ADC_CH;
    while (!(REG(ADC_ISR) & (1u << 13))) {}         // CCRDY
}

// switch the ADC channel (CHSELR only while ADSTART = 0, then wait for CCRDY)
static uint8_t adc_ch = VBAT_ADC_CH;
static uint16_t adc_read(void);
static uint16_t adc_read_ch(uint8_t ch) {
    if (ch != adc_ch) {
        REG(ADC_ISR) = (1u << 13);
        REG(ADC_CHSELR) = 1u << ch;
        while (!(REG(ADC_ISR) & (1u << 13))) {}
        adc_ch = ch;
    }
    return adc_read();
}

static uint16_t adc_read(void) {
    REG(ADC_CR) |= (1u << 2);                       // ADSTART
    while (!(REG(ADC_ISR) & (1u << 2))) {}          // EOC
    return (uint16_t)REG(ADC_DR);
}

static void reboot(void) {
    for (uint32_t t = millis(); millis() - t < 20;) {}   // let the reply go out
    REG(SCB_AIRCR) = 0x05FA0004u;
    for (;;) {}
}

static void request_bootloader(uint8_t mode) {
    bootloader_request(mode);                       // byte 0 of the FCBL page: 1 cable, 2 radio
    reboot();
}

// ---------- outputs per settings ----------
// Channel 988-2012 us (ELRS 100 %) -> output min / center / max, optionally reversed.
static unsigned map_out(const out_cfg_t *c, unsigned us) {
    int d = (int)us - 1500;
    if (OUT_REV(c)) d = -d;
    int v = d >= 0 ? (int)c->mid + d * ((int)c->max - (int)c->mid) / 512
                   : (int)c->mid + d * ((int)c->mid - (int)c->min) / 512;
    if (v < (int)c->min) v = c->min;
    if (v > (int)c->max) v = c->max;
    return (unsigned)v;
}

// ---------- text ----------
typedef struct { char b[320]; unsigned n; } txt_t;
static void tc(txt_t *t, char c) { if (t->n < sizeof t->b - 1) t->b[t->n++] = c; }
static void ts(txt_t *t, const char *s) { while (*s) tc(t, *s++); }
static void tu(txt_t *t, uint32_t v) {
    char d[10]; int k = 0;
    do { d[k++] = (char)('0' + v % 10u); v /= 10u; } while (v);
    while (k) tc(t, d[--k]);
}
static void ti(txt_t *t, int32_t v) { if (v < 0) { tc(t, '-'); v = -v; } tu(t, (uint32_t)v); }
// v / 10^dec with a fixed number of decimals and a sign
static void tfix(txt_t *t, int32_t v, int dec) {
    tc(t, v < 0 ? '-' : '+');
    uint32_t a = (uint32_t)(v < 0 ? -v : v), p = 1;
    for (int i = 0; i < dec; i++) p *= 10u;
    tu(t, a / p);
    if (dec) {
        tc(t, '.');
        uint32_t f = a % p;
        for (uint32_t q = p / 10u; q; q /= 10u) { tc(t, (char)('0' + f / q)); f %= q; }
    }
}

// ---------- sensor correction: accelerometer calibration, mounting ----------
static void sensor_correct(const mpu_raw_t *r, mpu_raw_t *o) {
    int32_t a[3] = { r->ax, r->ay, r->az }, g[3] = { r->gx, r->gy, r->gz };
    if (cfg.acc_valid)
        for (int i = 0; i < 3; i++) {
            int32_t v = ((a[i] - cfg.acc_off[i]) * cfg.acc_gain[i]) >> 12;
            a[i] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
        }
    // model axes X forward, Y left, Z up
    int sx = 1, sy = 1, sz = 1;
    switch (cfg.mount) {
    case MOUNT_UP_AFT:   sx = -1; sy = -1; break;
    case MOUNT_DOWN_FWD: sy = -1; sz = -1; break;
    case MOUNT_DOWN_AFT: sx = -1; sz = -1; break;
    default: break;
    }
    o->ax = (int16_t)(sx * a[0]); o->ay = (int16_t)(sy * a[1]); o->az = (int16_t)(sz * a[2]);
    o->gx = (int16_t)(sx * g[0]); o->gy = (int16_t)(sy * g[1]); o->gz = (int16_t)(sz * g[2]);
    o->temp = r->temp;
}

// ---------- sensors ----------
static uint8_t has_mpu, has_baro, has_mag;
static uint8_t mpu_ok;                              // MPU initialized and being read
static uint32_t mpu_fail;                           // consecutive read errors
static char sens_txt[24];

static void sensors_scan(void) {
    has_mpu = i2c_probe(MPU_ADDR);
    has_baro = i2c_probe(0x77);                     // MS5611
    mpu_ok = has_mpu && mpu_init() == 0;
    has_mag = i2c_probe(0x1E);                      // HMC5883L (only after the MPU bypass)
    if (has_baro && !baro.ok) baro_init();          // altitude zero after power-up
    if (has_mag && !mag.ok) mag_init();             // compass for telemetry only
    txt_t t = { .n = 0 };
    ts(&t, mpu_ok ? "MPU" : (has_mpu ? "MPU error" : "MPU not found"));
    if (has_baro) ts(&t, " BARO");
    if (has_mag) ts(&t, " MAG");
    t.b[t.n] = 0;
    for (unsigned i = 0; i <= t.n && i < sizeof sens_txt; i++) sens_txt[i] = t.b[i];
    sens_txt[sizeof sens_txt - 1] = 0;
    param_sens = sens_txt;
    mpu_fail = 0;
    att_reset();
}

// ---------- main loop ----------
static crsf_port_t port1, port2;

int main(void) {
    REG(SCB_VTOR) = APP_ADDR;
    clock_init();
    REG(RCC_IOPENR) |= 7u;                          // GPIOA, B, C
    REG(RCC_APBENR2) |= (1u << 14);                 // USART1
    REG(RCC_APBENR1) |= (1u << 17);                 // USART2

    gpio_mode(LED_PORT, LED_PIN, 1);
    // USART1 PB6/PB7 AF0, USART2 PA2/PA3 AF1, pull-up on RX
    gpio_af(GPIOB, 6, 0); gpio_af(GPIOB, 7, 0); gpio_pull(GPIOB, 7, 1);
    gpio_af(GPIOA, 2, 1); gpio_af(GPIOA, 3, 1); gpio_pull(GPIOA, 3, 1);

    REG(SYST_RVR) = SYSCLK_HZ / 1000u - 1u;
    REG(SYST_CVR) = 0;
    REG(SYST_CSR) = 7;                              // CPU clock, interrupt, enabled

    settings_load();

    uart_init(&uart1, USART1, UART1_BAUD);
    uart_init(&uart2, USART2, UART2_BAUD);
    port1.uart = &uart1;
    port2.uart = &uart2;
    REG(NVIC_ISER) = (1u << IRQ_USART1) | (1u << IRQ_USART2);
    gps_init(millis());                             // GPS on UART2? (otherwise UART2 = PC)

    outputs_init();
    output_us(OUT_THROTTLE, PWM_MOTOR_OFF);         // throttle from start-up = motor off
    adc_init();
    micros_init();
    i2c_init();
    sensors_scan();

    uint32_t vbat_acc = 0, vbat_n = 0, vbat_mv = 0;
    int32_t  cur_acc = 0;                           // sum of current ADC readings over 32 samples
    uint32_t cur_mas = 0;                           // integration remainder [mA * 10 ms]
    uint32_t t_adc = 0, t_tlm = 0, t_att = 0, t_diag = 0, t_rescan = 0, last_count = 0, rate = 0;
    uint32_t t_action = 0, t_stab = 0, t_alt = 0, t_gps = 0, t_radio = 0;
    uint8_t diag_ph = 0;
    uint16_t t_loop = micros16(), t_sample = t_loop;
    uint32_t samples = 0, samples_last = 0, sample_hz = 0;
    uint16_t loop_max = 0;
    uint32_t t_good = millis();
    mpu_raw_t raw = { 0 }, cor = { 0 };
    uint8_t mount = cfg.mount;
    uint8_t armed = 0, arm_prev = 1;                // arm_prev 1: ARM only after switching from the low position

    for (;;) {
        crsf_poll(&port1);
        uint32_t now = millis();
        if (gps_owns_uart()) gps_poll(now);        // UART2 = GPS (or still searching)
        else crsf_poll(&port2);                     // UART2 = PC
        uint16_t us = micros16();

        // ---- sensor: read every 2 ms, process when done ----
        if (mpu_ok && (uint16_t)(us - t_loop) >= LOOP_US) {
            t_loop += LOOP_US;
            if ((uint16_t)(us - t_loop) >= LOOP_US) t_loop = us;   // catch up after a delay (flash write)
            mpu_start();
        }
        int ir = i2c_poll();
        if (ir == I2C_DONE) {
            if (!mpu_parse(&raw)) {                 // asleep after a power dip: set it up again
                if (++mpu_fail >= 50) mpu_ok = 0;
                continue;
            }
            uint16_t ts_us = micros16();
            uint16_t dt = (uint16_t)(ts_us - t_sample);
            t_sample = ts_us;
            calib_sample(&raw);
            sensor_correct(&raw, &cor);
            if (now - t_good > 20) att_gap(now - t_good);
            t_good = now;
            att_update(&cor, dt);
            samples++;
            mpu_fail = 0;
            if (!baro_tick(millis())) mag_tick(millis());   // the bus is free now; at most 1 extra read
            uint16_t took = (uint16_t)(micros16() - ts_us);
            if (took > loop_max) loop_max = took;
        } else if (ir == I2C_ERR) {
            if (++mpu_fail >= 50) mpu_ok = 0;       // 0.1 s without data -> sensor error
        }
        const int air = att.cal_done && (att.flight || !param_ground);
        if (!mpu_ok && now - t_rescan >= (air ? 250u : 1000u)) {    // retry the sensor
            t_rescan = now;
            i2c_init();
            // in flight only wake the sensor up and keep the gyro zero (a new calibration needs rest)
            if (air) { if (!mpu_resume()) { mpu_ok = 1; mpu_fail = 0; } }
            else sensors_scan();
            t_loop = t_sample = micros16();
        }

        // ---- link state ----
        int state;                                  // 0 waiting, 1 OK, 2 failsafe
        if (crsf_rc_count == 0) state = 0;
        else state = (now - crsf_rc_ms) > cfg.fs_ms ? 2 : 1;

        if (cfg.mount != mount) { mount = cfg.mount; att_reset(); }   // new mounting -> recalibrate the gyro
        calib_tick(now, state == 1);
        mag_cal_tick(now);

        // ---- ARM: switch up with throttle low; link loss = DISARM ----
        if (!cfg.ch_arm) armed = 1;
        else if (state != 1) { armed = 0; arm_prev = 1; }
        else {
            uint16_t sw = crsf_ch_us[cfg.ch_arm - 1u];
            if (sw < 1300) { armed = 0; arm_prev = 0; }
            else if (sw > 1700) {
                if (!arm_prev && crsf_ch_us[2] < 1100) {
                    armed = 1;
                    // new altitude zero: motor stopped and altitude has not drifted far
                    if (st.thr_us <= PWM_MOTOR_OFF && baro.zeroed &&
                        baro.alt_cm > -ARM_ZERO_MAX_CM && baro.alt_cm < ARM_ZERO_MAX_CM) baro_zero();
                }
                arm_prev = 1;
            }
        }

        // ---- stabilization + outputs (once per ms) ----
        if (now != t_stab) {
            t_stab = now;
            stab_run(state == 1, mpu_ok && att.cal_done, armed, now);
            // on the ground: disarmed, throttle low, motor off (Restart / Defaults / bootloader allowed)
            param_ground = !((cfg.ch_arm && armed) || (state == 1 && crsf_ch_us[2] >= 1100) || st.thr_us > PWM_MOTOR_OFF);
            att_set_ctrl(!param_ground, st.thr_us);    // flight phase + throttle burst for the attitude estimate
            outputs_set_rate(RATE_HZ[cfg.servo_hz & 3u], RATE_HZ[cfg.thr_hz & 3u]);
            // mixer by wing type: axis commands [us from center]
            int32_t A = st.d[AX_AIL], E = st.d[AX_ELE], R = st.d[AX_RUD];
            int32_t v[OUT_COUNT] = { A, E, 0, R, A, (int32_t)crsf_ch_us[5] - 1500 };
            if (cfg.wing == WING_DELTA)      { v[0] = (A + E) / 2; v[4] = (A - E) / 2; }
            else if (cfg.wing == WING_VTAIL) { v[1] = (E + R) / 2; v[3] = (E - R) / 2; }
            // the stabilizer drives the servos even without link (Failsafe = level); otherwise the output Failsafe options
            int servo_live = state == 1 || (state == 2 && st.mode == M_FAILSAFE);
            int wig = calib_wiggle();
            for (unsigned i = 0; i < OUT_COUNT; i++) {
                const out_cfg_t *c = &cfg.out[i];
                if (i == OUT_THROTTLE) {
                    output_us(i, st.thr_us <= PWM_MOTOR_OFF ? PWM_MOTOR_OFF : map_out(c, st.thr_us));   // motor off without link
                    continue;
                }
                int live = servo_live && (i != 5 || state == 1);   // output 6 = CH6 pass-through
                if (live) {
                    unsigned us = map_out(c, (unsigned)(1500 + v[i]));
                    if (wig && OUT_SRC[i] == 0) us = (unsigned)((int)c->mid + wig * 150);   // Self Check confirmation
                    output_us(i, us);
                }
                else if (state == 2 && OUT_FS(c) == FS_CENTER) output_us(i, c->mid);
                else if (state == 2 && OUT_FS(c) == FS_NOPULSE) output_us(i, 0);
            }
        }

        led_update(state, !mpu_ok);

        // ---- battery: average of readings every 10 ms ----
        if (now - t_adc >= 10) {
            t_adc = now;
            vbat_acc += adc_read_ch(VBAT_ADC_CH);
            if (cfg.cur_on) {
                // current [mA] = (sensor voltage - offset) [mV] * scale [A/V = mA/mV]
                int32_t mv = (int32_t)adc_read_ch(CUR_ADC_CH) * 3300 / 4095;
                int32_t ma = (mv - cfg.cur_offs) * (int32_t)cfg.cur_scale / 10;
                if (ma < 0) ma = 0;
                cur_acc += ma;
                cur_mas += (uint32_t)ma;                // capacity: 1 mAh = 360 000 mA * 10 ms
                while (cur_mas >= 360000u) { cur_mas -= 360000u; param_cap_mah++; }
            }
            if (param_cap_reset) { param_cap_reset = 0; param_cap_mah = 0; cur_mas = 0; }
            if (++vbat_n == 32) {
                vbat_mv = vbat_acc * 3300u / 4095u * cfg.vbat_scale / 10u / 32u;
                param_cur_ma = cfg.cur_on ? cur_acc / 32 : 0;
                vbat_acc = vbat_n = 0;
                cur_acc = 0;
                param_vbat_mv = vbat_mv;
            }
        }

        // ---- telemetry (only where the channels come from; UART1 without link) ----
        uart_t *tu_ = crsf_active ? crsf_active : &uart1;
        if (now - t_att >= 100) {                   // Attitude 10 Hz
            t_att = now;
            // 1e-5 deg -> 1e-4 rad: * pi/180 * 10 = / 572.96
            // compass heading (EdgeTX sensor Yaw); without calibration -32768 = "invalid" flag for Lua
            int16_t yaw = mag.valid ? (int16_t)(mag.heading / 573) : (int16_t)-32768;
            crsf_send_attitude(tu_, (int16_t)(att.pitch / 573), (int16_t)(att.roll / 573), yaw);
        }
        if (now - t_alt >= 250 && baro.zeroed) {    // altitude + vario 4 Hz (EdgeTX: Alt, VSpd)
            t_alt = now;
            int32_t dm = baro.alt_cm / 10 + 10000;  // 0x09: dm + 10000 (MSB 0)
            if (dm < 0) dm = 0;
            if (dm > 0x7FFF) dm = 0x7FFF;
            uint8_t a[2] = { (uint8_t)(dm >> 8), (uint8_t)dm };
            crsf_send(tu_, 0x09, a, 2);
            int32_t vs = baro.vario_cms;            // 0x07: int16 cm/s
            if (vs > 32767) vs = 32767;
            if (vs < -32768) vs = -32768;
            uint8_t v[2] = { (uint8_t)((uint16_t)vs >> 8), (uint8_t)vs };
            crsf_send(tu_, 0x07, v, 2);
        }
        if (gps.fresh && now - t_gps >= 90) {       // GPS 0x02 up to 10 Hz, only with a fix (EdgeTX takes the 1st position as home)
            gps.fresh = 0;
            if (gps.fix >= 2) {
                t_gps = now;
                crsf_send_gps(tu_, gps.lat, gps.lon, gps.spd, gps.hdg, gps.alt_m, gps.sats);
            }
        }
        if (now - t_tlm >= 500) {                   // battery + status 2 Hz
            t_tlm = now;
            rate = (crsf_rc_count - last_count) * 2u;
            last_count = crsf_rc_count;
            sample_hz = (samples - samples_last) * 2u;
            samples_last = samples;
            static const char *const MODE_TXT[] = { "OFF", "STAB", "LEVEL", "RESCUE", "FAILSAFE" };
            const char *fm = !mpu_ok ? "SENS ERR" : !att.cal_done ? "CAL" : state == 0 ? "WAIT" :
                             state == 2 && st.mode != M_FAILSAFE ? "NO LINK" : MODE_TXT[st.mode];
            txt_t f = { .n = 0 };
            if (cfg.ch_arm) ts(&f, armed ? "ARM " : "DIS ");
            ts(&f, fm);
            // EdgeTX shows only 13 characters of FM (crossfire.cpp: min(16, frame length))
            if (st.req_level_nocal) ts(&f, " ACC?");          // "DIS STAB ACC?" = 13
            f.b[f.n] = 0;
            // current [0.1 A]; sensor off = -0.1 A (0xFFFF) -> Lua shows "---"
            uint16_t da = cfg.cur_on ? (uint16_t)((param_cur_ma + 50) / 100) : 0xFFFFu;
            crsf_send_battery(tu_, (uint16_t)((vbat_mv + 50u) / 100u), da, cfg.cur_on ? param_cap_mah : 0, 0);
            crsf_send_text(tu_, f.b);
        }

        // ---- debug output on UART2 (not while CRSF comes from the PC) ----
        if (now - t_diag >= 100 && crsf_active != &uart2 && !gps_owns_uart()) {
            t_diag = now;
            txt_t t = { .n = 0 };
            ts(&t, "[diag] st=");
            ts(&t, !mpu_ok ? "SENS" : !att.cal_done ? "CAL" : state == 0 ? "WAIT" : state == 2 ? "NOLINK" : "OK");
            ts(&t, " r="); tfix(&t, att.roll / 1000, 2);
            ts(&t, " p="); tfix(&t, att.pitch / 1000, 2);
            // gyro without bias in 0.1 dps: LSB * 10 / 32.8
            ts(&t, " g="); ti(&t, att.rate[0] * 10 / 33); tc(&t, ',');
            ti(&t, att.rate[1] * 10 / 33); tc(&t, ','); ti(&t, att.rate[2] * 10 / 33);
            ts(&t, att.acc_ok ? "" : " acc!");
            // calibrated accelerometer in model axes [mg]
            ts(&t, " ac="); ti(&t, cor.ax * 1000 / 4096); tc(&t, ','); ti(&t, cor.ay * 1000 / 4096);
            tc(&t, ','); ti(&t, cor.az * 1000 / 4096);
            ts(&t, " md="); tu(&t, st.mode);
            ts(&t, " c="); ti(&t, st.corr[0]); tc(&t, ','); ti(&t, st.corr[1]); tc(&t, ','); ti(&t, st.corr[2]);
            ts(&t, " gk="); tu(&t, st.gain_k);
            ts(&t, " thr="); tu(&t, st.thr_us);
            ts(&t, " arm="); tu(&t, armed);
            ts(&t, " aw="); tu(&t, att.aw); ts(&t, " fl="); tu(&t, att.flight); ts(&t, " hold="); tu(&t, att.hold);
            ts(&t, " unc="); ti(&t, (att.unc[0] > att.unc[1] ? att.unc[0] : att.unc[1]) / 1000000);
            ts(&t, "\r\n");
            // second line: sensors and system (both must fit into the 256 B buffer)
            ts(&t, "[diag2] alt="); ti(&t, baro.alt_cm); ts(&t, " vs="); ti(&t, baro.vario_cms);
            ts(&t, " mg="); ti(&t, mag.raw[0]); tc(&t, ','); ti(&t, mag.raw[1]); tc(&t, ','); ti(&t, mag.raw[2]);
            ts(&t, " hd="); if (mag.valid) ti(&t, mag.heading / ATT_DEG); else ts(&t, mag.ok ? "nc" : "-");
            ts(&t, " bt="); ti(&t, baro.temp / 100); ts(&t, baro.ok ? (baro.zeroed ? "" : "z") : "!");
            ts(&t, " hz="); tu(&t, sample_hz);
            ts(&t, " us="); tu(&t, loop_max);
            ts(&t, " i2c="); tu(&t, i2c_errors);
            ts(&t, " rc="); tu(&t, rate);
            ts(&t, " vb="); tu(&t, vbat_mv / 100u);
            if (cfg.cur_on) { ts(&t, " i="); ti(&t, param_cur_ma); ts(&t, " mah="); tu(&t, param_cap_mah); }
            ts(&t, " cal="); tu(&t, cfg.acc_valid); tu(&t, cfg.stick_valid);
            ts(&t, " m="); tu(&t, cfg.mount);
            ts(&t, " id="); tu(&t, modid_get());
            ts(&t, " s="); ts(&t, sens_txt);
            ts(&t, "\r\n");
            // line by line, each only if there is room left for CRSF replies too
            unsigned split = 0;
            while (split < t.n && t.b[split] != '\n') split++;
            split++;
            // alternate lines every 100 ms (each 5x per s) so the buffer can drain
            diag_ph ^= 1u;
            const uint8_t *o = (const uint8_t *)t.b + (diag_ph ? 0 : split);
            unsigned on = diag_ph ? split : t.n - split;
            if (on && uart_free(&uart2) >= on + 64u) uart_write(&uart2, o, on);
            if (!diag_ph) loop_max = 0;
        }

        settings_tick(now);

        // commands from Lua (restart / bootloader): wait briefly so the reply goes out
        if (param_action) {
            if (!t_action) t_action = now | 1u;
            else if (now - t_action >= 200) {
                if (param_action == 2) request_bootloader(1);
                settings_tick(now + 2000u);             // save unsaved changes before the restart
                reboot();
            }
        }

        // own command 0x32 (from the PC: iobl.py --enter)
        if (crsf_command) {
            uint8_t c = crsf_command;
            crsf_command = 0;
            // only on the ground (the outputs stop in the bootloader / during a restart)
            if (c == CMD_FCIO_BOOTLOADER && param_ground) request_bootloader(1);
            if (c == CMD_FCIO_REBOOT && param_ground) { settings_tick(now + 2000u); reboot(); }
            if (c == CMD_FCIO_BL_RADIO) {
                // firmware update from the transmitter: only on the ground - disarmed and throttle low
                uint8_t r = 0;
                if (!param_ground) r = 1;
                else if (crsf_bl_version() < 2) r = 2;                  // FCBL v1 has no radio mode
                crsf_cmd_reply(crsf_command_uart ? crsf_command_uart : &uart1, 0x83, &r, 1);
                if (!r) t_radio = now | 1u;
            }
            if (c == CMD_FCIO_ID_SET) {
                // module ID into the OTP (write once per double word): only on the ground
                uint8_t r = !param_ground ? MODID_GROUND : !crsf_command_arg ? MODID_BAD : (uint8_t)modid_set(crsf_command_arg);
                crsf_id_reply(crsf_command_uart ? crsf_command_uart : &uart1, 0xB1, r);
            }
        }
        if (t_radio && now - t_radio >= 150) {      // reply sent, then the bootloader in radio mode
            settings_tick(now + 2000u);
            request_bootloader(2);
        }
    }
}

// ---------- start ----------
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;

void Reset_Handler(void) {
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    for (;;) {}
}

void Default_Handler(void) { for (;;) {} }
void USART1_IRQHandler(void);
void USART2_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
static const void *const vectors[48] = {
    [0]  = &_estack,
    [1]  = Reset_Handler,
    [2]  = Default_Handler,         // NMI
    [3]  = Default_Handler,         // HardFault
    [11] = Default_Handler,         // SVC
    [14] = Default_Handler,         // PendSV
    [15] = SysTick_Handler,
    [16 + IRQ_USART1] = USART1_IRQHandler,
    [16 + IRQ_USART2] = USART2_IRQHandler,
};
