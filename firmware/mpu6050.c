// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "mpu6050.h"
#include "i2c.h"
#include "systime.h"

#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_INT_PIN_CFG   0x37
#define REG_ACCEL_XOUT_H  0x3B
#define REG_USER_CTRL     0x6A
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

static uint8_t buf[14];

static void wait_ms(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) {} }

int mpu_init(void) {
    uint8_t who = 0;
    if (i2c_read_regs(MPU_ADDR, REG_WHO_AM_I, &who, 1)) return -1;
    if (who != 0x68 && who != 0x72 && who != 0x73) return -2;     // tolerate clones
    i2c_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x80);                 // reset
    wait_ms(100);
    i2c_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x01);
    wait_ms(10);
    return mpu_resume();
}

int mpu_resume(void) {
    int e = i2c_write_reg(MPU_ADDR, REG_PWR_MGMT_1, 0x01);         // wake up, PLL gyro X
    if (e) return -3;                                              // not answering, do not wait for more timeouts
    e |= i2c_write_reg(MPU_ADDR, REG_CONFIG, 0x03);                // DLPF 42 Hz (gyro 1 kHz)
    e |= i2c_write_reg(MPU_ADDR, REG_SMPLRT_DIV, 0x00);
    e |= i2c_write_reg(MPU_ADDR, REG_GYRO_CONFIG, 0x18);           // +-2000 dps (a fast roll or spin must not saturate)
    e |= i2c_write_reg(MPU_ADDR, REG_ACCEL_CONFIG, 0x10);          // +-8 g
    e |= i2c_write_reg(MPU_ADDR, REG_USER_CTRL, 0x00);             // I2C master off
    e |= i2c_write_reg(MPU_ADDR, REG_INT_PIN_CFG, 0x02);           // bypass -> HMC5883L
    return e ? -3 : 0;
}

int mpu_start(void) { return i2c_read_start(MPU_ADDR, REG_ACCEL_XOUT_H, buf, 14); }

static int16_t be16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

int mpu_parse(mpu_raw_t *r) {
    unsigned any = 0;
    for (unsigned i = 0; i < sizeof buf; i++) any |= buf[i];
    r->ax = be16(&buf[0]);  r->ay = be16(&buf[2]);  r->az = be16(&buf[4]);
    r->temp = be16(&buf[6]);
    r->gx = be16(&buf[8]);  r->gy = be16(&buf[10]); r->gz = be16(&buf[12]);
    return any != 0;
}
