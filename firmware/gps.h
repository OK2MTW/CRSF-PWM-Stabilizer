// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// GPS on UART2 - telemetry only (no GPS-based control).
// After start-up the GPS is searched at 115200 / 9600 / 38400 / 57600 / 230400 Bd.
// Not found -> UART2 stays for the PC (bootloader, CRSF test, [diag]).
// Found -> u-blox is switched to 115200 Bd, UBX NAV-PVT 10 Hz
// (PUBX,41 + CFG-RATE/CFG-MSG for M8, CFG-VALSET for M10, after
// Betaflight src/main/io/gps.c); CASIC (ATGM336H) -> $PCAS 115200 Bd,
// GGA + RMC 10 Hz; any other receiver -> NMEA GGA + RMC at its original
// baud rate. UART2 then belongs to the GPS until power-off.
#pragma once
#include <stdint.h>

enum { GPS_SEARCH = 0, GPS_NONE, GPS_CONFIG, GPS_UBX, GPS_NMEA };

typedef struct {
    uint8_t  mode;          // GPS_*
    uint8_t  fix;           // 0 no fix, 2 = 2D, 3 = 3D
    uint8_t  sats;
    uint8_t  fresh;         // new position to send to telemetry
    int32_t  lat, lon;      // 1e-7 deg
    int32_t  alt_m;         // above mean sea level [m]
    uint16_t spd;           // km/h * 10
    uint16_t hdg;           // course over ground, 0.01 deg
    uint32_t baud;          // baud rate at which the GPS answered during search
    uint32_t last_ms;       // last valid message
    uint32_t msgs;          // number of valid position messages
    uint8_t  hz;            // measured position rate
} gps_t;

extern gps_t gps;

void gps_init(uint32_t now);            // start searching (UART2 already initialized)
void gps_poll(uint32_t now);            // reads UART2 while mode != GPS_NONE
static inline int gps_owns_uart(void) { return gps.mode != GPS_NONE; }
void gps_text(char *b, unsigned sz);    // status for Lua (INFO "GPS")
