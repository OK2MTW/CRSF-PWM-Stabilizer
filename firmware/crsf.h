// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// CRSF: frame reception, channels, replies, telemetry
#pragma once
#include <stdint.h>
#include "uart.h"

#define CRSF_SYNC               0xC8
#define CRSF_FRAME_BATTERY      0x08
#define CRSF_FRAME_RC_CHANNELS  0x16
#define CRSF_FRAME_ATTITUDE     0x1E    // pitch, roll, yaw: int16 BE, 1e-4 rad (EdgeTX crossfire.cpp)
#define CRSF_FRAME_FLIGHT_MODE  0x21
#define CRSF_FRAME_DEVICE_PING  0x28
#define CRSF_FRAME_DEVICE_INFO  0x29
#define CRSF_FRAME_PARAM_ENTRY  0x2B
#define CRSF_FRAME_PARAM_READ   0x2C
#define CRSF_FRAME_PARAM_WRITE  0x2D
#define CRSF_FRAME_COMMAND      0x32

// own command (0x32, Command_ID), shared with the bootloader tools (iobl.py, msfw.lua)
#define CMD_ID_FCIO             0xA5
#define CMD_FCIO_BOOTLOADER     0x01
#define CMD_FCIO_REBOOT         0x02
#define CMD_FCIO_BL_RADIO       0x03    // Lua msfw: enter the bootloader in radio mode (reply 0x83)
#define CMD_FCIO_PING           0x10    // Lua msfw: who answers (application 0x90 state 0, bootloader state 1)
#define CMD_FCIO_ID_GET         0x30    // module ID -> 0xB0 (status, id, free OTP, UID), see modid.c
#define CMD_FCIO_ID_SET         0x31    // id lo, id hi, 'I', 'D' -> 0xB1 (status, id, free OTP, UID); on the ground
#define DEVICE_BYTE             0x53    // "S" in the PING reply (FC IO: 0x49 "I")

typedef struct {
    uart_t  *uart;
    uint8_t  state, len, idx;
    uint8_t  buf[64];
} crsf_port_t;

extern volatile uint16_t crsf_ch_us[16];    // channels in us
extern volatile uint32_t crsf_rc_ms;        // time of the last channel frame
extern volatile uint32_t crsf_rc_count;     // number of channel frames
extern uart_t *crsf_active;                 // port the channels come from
extern uint8_t crsf_command;                // received command (0 = none)
extern uart_t *crsf_command_uart;           // where it came from
extern uint16_t crsf_command_arg;           // CMD_FCIO_ID_SET: new ID (0 = invalid frame)

void crsf_poll(crsf_port_t *p);
void crsf_send(uart_t *u, uint8_t type, const uint8_t *payload, uint8_t n);
void crsf_send_battery(uart_t *u, uint16_t dv, uint16_t da, uint32_t mah, uint8_t pct);
void crsf_send_text(uart_t *u, const char *s);
void crsf_send_attitude(uart_t *u, int16_t pitch, int16_t roll, int16_t yaw);
uint8_t crc8(uint8_t poly, uint8_t crc, const uint8_t *d, unsigned n);
void crsf_cmd_reply(uart_t *u, uint8_t sub, const uint8_t *d, uint8_t n);   // 0x32 reply to Lua (EA <- C8, A5)
unsigned crsf_bl_version(void);
void crsf_id_reply(uart_t *u, uint8_t sub, uint8_t status);             // FCBL version (0 = v1 / unknown)
void crsf_send_gps(uart_t *u, int32_t lat, int32_t lon, uint16_t spd, uint16_t hdg, int32_t alt_m, uint8_t sats);
