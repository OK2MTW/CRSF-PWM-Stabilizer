# Bootloader protocol (FCBL 1.0.0)

For developers. Users only need [Firmware updates](Firmware-Updates).

The bootloader **FCBL** is a separate project by the same author:
**<https://github.com/OK2MTW/FCBL>**. Its
[specification](https://github.com/OK2MTW/FCBL/blob/main/SPEC.md) describes
the flash layout, the start-up, the cable protocol v1 (`iobl.py`), the radio
protocol v2 over CRSF (`msfw.lua`) and the contract for applications. This
repository contains only the released binary `bootloader/fcbl-1.0.0.bin`.

In short: FCBL (≈ 3.3 kB at `0x08000000`) never touches the outputs (no
pulses) and never erases itself; byte 0 of the request page `0x08002800`
= 1 selects cable mode, 2 radio mode; the stabilizer settings at `0x0800F800`
survive every update; an interrupted update never starts a half-written
firmware.

## Commands of the stabilizer firmware

The running firmware understands these CRSF 0x32 frames (Command ID 0xA5,
destination 0xC8) so that the tools can switch it into the bootloader:

| sub | Meaning |
| --- | --- |
| 0x01 | enter the bootloader, cable mode (used by `iobl.py --enter`); only on the ground, otherwise ignored |
| 0x02 | restart; only on the ground, otherwise ignored |
| 0x03 | enter the bootloader, radio mode → reply 0x83: 0 OK, 1 refused (armed or throttle not low), 2 bootloader too old (protocol 1) |
| 0x10 | PING → 0x90: state 0 (application), firmware version, FCBL version; since 1.1.0 also device byte `'S'` (0x53) and the module ID (2 B LE) |
| 0x30 | read the [module ID](Module-ID) → 0xB0 (since 1.1.0) |
| 0x31 | set the [module ID](Module-ID) (OTP, write once) → 0xB1; only on the ground (since 1.1.0) |

"On the ground" = disarmed, throttle low and motor output off.
