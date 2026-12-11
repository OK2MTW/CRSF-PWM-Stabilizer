// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// STM32G031 registers (only what the firmware uses). Addresses per RM0444.
#pragma once
#include <stdint.h>

#define REG(a)          (*(volatile uint32_t *)(a))

// RCC
#define RCC_BASE        0x40021000u
#define RCC_CR          (RCC_BASE + 0x00)
#define RCC_CFGR        (RCC_BASE + 0x08)
#define RCC_PLLCFGR     (RCC_BASE + 0x0C)
#define RCC_IOPENR      (RCC_BASE + 0x34)
#define RCC_APBENR1     (RCC_BASE + 0x3C)
#define RCC_APBENR2     (RCC_BASE + 0x40)

// GPIO
#define GPIOA           0x50000000u
#define GPIOB           0x50000400u
#define GPIOC           0x50000800u
#define GPIO_MODER      0x00
#define GPIO_OTYPER     0x04
#define GPIO_OSPEEDR    0x08
#define GPIO_PUPDR      0x0C
#define GPIO_IDR        0x10
#define GPIO_ODR        0x14
#define GPIO_BSRR       0x18
#define GPIO_AFRL       0x20
#define GPIO_AFRH       0x24

// USART
#define USART1          0x40013800u
#define USART2          0x40004400u
#define U_CR1           0x00
#define U_BRR           0x0C
#define U_ISR           0x1C
#define U_ICR           0x20
#define U_RDR           0x24
#define U_TDR           0x28
#define U_CR1_UE        (1u << 0)
#define U_CR1_RE        (1u << 2)
#define U_CR1_TE        (1u << 3)
#define U_CR1_RXNEIE    (1u << 5)
#define U_CR1_TXEIE     (1u << 7)
#define U_ISR_RXNE      (1u << 5)
#define U_ISR_TXE       (1u << 7)
#define U_ISR_TC        (1u << 6)

// Timers
#define TIM2            0x40000000u
#define TIM3            0x40000400u
#define TIM16           0x40014400u
#define TIM14           0x40002000u
#define TIM_CR1         0x00
#define TIM_CNT         0x24
#define TIM_EGR         0x14
#define TIM_CCMR1       0x18
#define TIM_CCMR2       0x1C
#define TIM_CCER        0x20
#define TIM_PSC         0x28
#define TIM_ARR         0x2C
#define TIM_CCR1        0x34
#define TIM_BDTR        0x44

// ADC
#define ADC_BASE        0x40012400u
#define ADC_ISR         (ADC_BASE + 0x00)
#define ADC_CR          (ADC_BASE + 0x08)
#define ADC_CFGR1       (ADC_BASE + 0x0C)
#define ADC_CFGR2       (ADC_BASE + 0x10)
#define ADC_SMPR        (ADC_BASE + 0x14)
#define ADC_CHSELR      (ADC_BASE + 0x28)
#define ADC_DR          (ADC_BASE + 0x40)

// I2C2 (PA11 SCL, PA12 SDA, AF6)
#define I2C2            0x40005800u
#define I2C_CR1         0x00
#define I2C_CR2         0x04
#define I2C_TIMINGR     0x10
#define I2C_ISR         0x18
#define I2C_ICR         0x1C
#define I2C_RXDR        0x24
#define I2C_TXDR        0x28
#define I2C_ISR_TXIS    (1u << 1)
#define I2C_ISR_RXNE    (1u << 2)
#define I2C_ISR_NACKF   (1u << 4)
#define I2C_ISR_STOPF   (1u << 5)
#define I2C_ISR_TC      (1u << 6)
#define I2C_ISR_BERR    (1u << 8)
#define I2C_ISR_ARLO    (1u << 9)
#define I2C_CR2_RD      (1u << 10)
#define I2C_CR2_START   (1u << 13)
#define I2C_CR2_AUTOEND (1u << 25)

// FLASH
#define FLASH_R         0x40022000u
#define F_ACR           (FLASH_R + 0x00)
#define F_KEYR          (FLASH_R + 0x08)
#define F_SR            (FLASH_R + 0x10)
#define F_CR            (FLASH_R + 0x14)

// Core
#define SYST_CSR        0xE000E010u
#define SYST_RVR        0xE000E014u
#define SYST_CVR        0xE000E018u
#define SCB_VTOR        0xE000ED08u
#define SCB_AIRCR       0xE000ED0Cu
#define NVIC_ISER       0xE000E100u
#define DBGMCU_IDCODE   0x40015800u

#define IRQ_USART1      27
#define IRQ_USART2      28

static inline void irq_off(void) { __asm volatile("cpsid i" ::: "memory"); }
static inline void irq_on(void)  { __asm volatile("cpsie i" ::: "memory"); }

static inline void gpio_mode(uint32_t port, unsigned pin, unsigned mode) {
    REG(port + GPIO_MODER) = (REG(port + GPIO_MODER) & ~(3u << (pin * 2))) | (mode << (pin * 2));
}
static inline void gpio_pull(uint32_t port, unsigned pin, unsigned pull) {
    REG(port + GPIO_PUPDR) = (REG(port + GPIO_PUPDR) & ~(3u << (pin * 2))) | (pull << (pin * 2));
}
static inline void gpio_opendrain(uint32_t port, unsigned pin) {
    REG(port + GPIO_OTYPER) |= 1u << pin;
}
static inline void gpio_af(uint32_t port, unsigned pin, unsigned af) {
    uint32_t r = port + (pin < 8 ? GPIO_AFRL : GPIO_AFRH);
    unsigned s = (pin & 7u) * 4u;
    REG(r) = (REG(r) & ~(0xFu << s)) | (af << s);
    gpio_mode(port, pin, 2);
}
