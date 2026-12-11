// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// I2C2 (PA11 SCL, PA12 SDA), 400 kHz. Register reads run as a non-blocking
// state machine (i2c_read_start + i2c_poll); writes and the bus scan are
// blocking with a timeout (start-up only).
#pragma once
#include <stdint.h>

enum { I2C_IDLE = 0, I2C_BUSY, I2C_DONE, I2C_ERR };

extern uint32_t i2c_errors;             // error count (NACK, timeout, bus)

void i2c_init(void);                    // includes bus recovery (9 SCL clocks)
int  i2c_probe(uint8_t addr);           // 1 = device answers
int  i2c_cmd(uint8_t addr, uint8_t cmd);                       // write 1 byte (command), 0 = OK
int  i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val);    // 0 = OK
int  i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n);   // blocking, 0 = OK
int  i2c_read_start(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n);  // 0 = started
int  i2c_poll(void);                    // advance the state machine; returns I2C_* (DONE/ERR only once)
