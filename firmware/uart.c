// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
#include "uart.h"
#include "regs.h"
#include "board.h"

uart_t uart1, uart2;

void uart_init(uart_t *u, uint32_t base, uint32_t baud) {
    u->base = base;
    u->rh = u->rt = u->th = u->tt = 0;
    REG(base + U_CR1) = 0;
    REG(base + U_BRR) = (SYSCLK_HZ + baud / 2) / baud;
    REG(base + U_CR1) = U_CR1_UE | U_CR1_RE | U_CR1_TE | U_CR1_RXNEIE;
}

int uart_getc(uart_t *u) {
    if (u->rh == u->rt) return -1;
    uint8_t d = u->rx[u->rt];
    u->rt = (uint8_t)(u->rt + 1);
    return d;
}

void uart_write(uart_t *u, const uint8_t *d, unsigned n) {
    while (n--) {
        uint8_t next = (uint8_t)(u->th + 1);
        if (next == u->tt) break;           // buffer full -> drop the rest
        u->tx[u->th] = *d++;
        u->th = next;
    }
    irq_off();
    REG(u->base + U_CR1) |= U_CR1_TXEIE;
    irq_on();
}

static void uart_irq(uart_t *u) {
    uint32_t b = u->base;
    uint32_t isr = REG(b + U_ISR);
    if (isr & 0x0Fu) REG(b + U_ICR) = 0x0Fu;          // PE, FE, NE, ORE
    if (isr & U_ISR_RXNE) {
        uint8_t d = (uint8_t)REG(b + U_RDR);
        uint8_t next = (uint8_t)(u->rh + 1);
        if (next != u->rt) { u->rx[u->rh] = d; u->rh = next; }
    }
    if ((REG(b + U_CR1) & U_CR1_TXEIE) && (isr & U_ISR_TXE)) {
        if (u->th != u->tt) {
            REG(b + U_TDR) = u->tx[u->tt];
            u->tt = (uint8_t)(u->tt + 1);
        } else {
            REG(b + U_CR1) &= ~U_CR1_TXEIE;
        }
    }
}

void USART1_IRQHandler(void) { uart_irq(&uart1); }
void USART2_IRQHandler(void) { uart_irq(&uart2); }

unsigned uart_free(const uart_t *u) { return (uint8_t)(u->tt - u->th - 1u); }


int uart_tx_idle(const uart_t *u) {
    return u->th == u->tt && (REG(u->base + U_ISR) & U_ISR_TC);
}

void uart_set_baud(uart_t *u, uint32_t baud) {
    uint32_t b = u->base;
    irq_off();
    REG(b + U_CR1) = 0;
    u->rh = u->rt = u->th = u->tt = 0;
    REG(b + U_BRR) = (SYSCLK_HZ + baud / 2) / baud;
    REG(b + U_CR1) = U_CR1_UE | U_CR1_RE | U_CR1_TE | U_CR1_RXNEIE;
    irq_on();
}