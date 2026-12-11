// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// UART with ring buffers (receive and transmit in interrupts)
#pragma once
#include <stdint.h>

typedef struct {
    uint32_t base;
    volatile uint16_t rh, rt, th, tt;
    uint8_t rx[256];
    uint8_t tx[256];
} uart_t;

extern uart_t uart1, uart2;

void uart_init(uart_t *u, uint32_t base, uint32_t baud);
int  uart_getc(uart_t *u);                          // -1 = nothing
void uart_write(uart_t *u, const uint8_t *d, unsigned n);
unsigned uart_free(const uart_t *u);                // free space in the transmit buffer
void uart_set_baud(uart_t *u, uint32_t baud);       // change baud rate (buffers are flushed)
int  uart_tx_idle(const uart_t *u);                 // everything transmitted
