// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Module ID: a number given to each board, kept in the OTP area of the STM32G0.
//
// OTP (RM0444 Rev 6, 3.3.1 and 3.5.1): 1 KB = 128 double words at 0x1FFF7000,
// cannot be erased, each double word can be written once, and the mass erase
// of an RDP level 1 -> 0 change does not touch it. The ID therefore survives
// any firmware, the bootloader and a reflash with the ST-Link.
//
// Record = one double word: word 0 "MDID" (0x4449444D), word 1 = id | ~id << 16.
// The last valid record wins, so a wrong number can be replaced (each change
// uses one more double word). Other contents of the OTP are skipped.
// The same file is used by the FC IO module firmware.
#include "modid.h"
#include "regs.h"

#define OTP_BASE    0x1FFF7000u
#define OTP_DW      128u
#define MODID_MAGIC 0x4449444Du
#define UID_BASE    0x1FFF7590u     // 96-bit unique device ID (stm32g031xx.h)

static uint32_t rd(unsigned i, unsigned w) { return REG(OTP_BASE + i * 8u + w * 4u); }

static int valid(unsigned i) {
    uint32_t v = rd(i, 1);
    return rd(i, 0) == MODID_MAGIC && (uint16_t)(v >> 16) == (uint16_t)~v;
}

uint16_t modid_get(void) {
    uint16_t id = 0;
    for (unsigned i = 0; i < OTP_DW; i++)
        if (valid(i)) id = (uint16_t)rd(i, 1);
    return id;
}

unsigned modid_free(void) {
    unsigned last = 0;                       // first double word after the last written one
    for (unsigned i = 0; i < OTP_DW; i++)
        if (rd(i, 0) != 0xFFFFFFFFu || rd(i, 1) != 0xFFFFFFFFu) last = i + 1u;
    return OTP_DW - last;
}

void modid_uid(uint8_t uid[12]) {
    for (unsigned i = 0; i < 12; i++) uid[i] = *(volatile const uint8_t *)(UID_BASE + i);
}

static int f_wait(void) {
    while (REG(F_SR) & ((1u << 16) | (1u << 18))) {}       // BSY1, CFGBSY
    uint32_t sr = REG(F_SR);
    REG(F_SR) = sr & 0xC3FBu;
    return (sr & 0xC3FAu) ? -1 : 0;
}

int modid_set(uint16_t id) {
    if (id == 0 || id == 0xFFFFu) return MODID_BAD;
    if (id == modid_get()) return MODID_OK;                 // nothing to write
    if (!modid_free()) return MODID_FULL;
    unsigned i = OTP_DW - modid_free();
    uint32_t a = OTP_BASE + i * 8u;
    irq_off();
    if (REG(F_CR) & (1u << 31)) { REG(F_KEYR) = 0x45670123u; REG(F_KEYR) = 0xCDEF89ABu; }
    f_wait();
    REG(F_CR) |= 1u;                                        // PG
    REG(a) = MODID_MAGIC;
    __asm volatile("isb");
    REG(a + 4u) = (uint32_t)id | ((uint32_t)(uint16_t)~id << 16);
    int e = f_wait();
    REG(F_CR) &= ~1u;
    REG(F_CR) |= (1u << 31);                                // LOCK
    irq_on();
    return (e || modid_get() != id) ? MODID_FLASH : MODID_OK;
}
