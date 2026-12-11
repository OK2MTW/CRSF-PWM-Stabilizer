# Bootloader protocol (FCBL v2)

For developers. Users only need [Firmware updates](Firmware-Updates).

FCBL is a small (≈ 3.3 kB) bootloader at `0x08000000`. It never touches the
outputs (all pins stay inputs = no pulses) and never erases itself.

## Start-up

| Byte 0 of the request page `0x08002800` | Valid application | Behaviour |
| --- | --- | --- |
| other | yes | listens 300 ms on both UARTs, then starts the application |
| other | no | stays in the bootloader (cable mode) |
| 1 | – | cable mode until `GO` or a finished update |
| 2 | – | **radio mode** until a successful `END`; with a valid application back to it after 60 s without any valid frame |

"Valid application" = plausible stack pointer and reset vector in the first
double word at `0x08003000`. The application writes the request byte and
resets (command *Bootloader*, `iobl.py --enter`, `msfw`).

The bootloader LED blinks fast (100 ms) in cable mode and slower (250 ms) in
radio mode.

## v1 – cable (UART, 115200 8N1)

Both UART1 (Tx1/Rx1) and UART2 (Tx2/Rx2).

```text
host → BL:  A5 cmd lenL lenH payload… crcL crcH
BL → host:  5A status lenL lenH payload… crcL crcH
```

CRC16-CCITT (poly 0x1021, init 0xFFFF) over cmd/status, length and payload.
Numbers little endian.

| cmd | Name | Payload | Reply |
| --- | --- | --- | --- |
| 0x01 | HELLO | – | `"FCBL"`, version (2 B), app address, flash end, page size (2 B), chip ID, request byte, app valid |
| 0x02 | ERASE | address (4), page count (2) | – (only pages from `0x08003000`) |
| 0x03 | WRITE | address (4), data (multiple of 8, ≤ 256) | – |
| 0x04 | CRC32 | address (4), length (4) | CRC32 (4) |
| 0x05 | READ | address (4), length (2, ≤ 256) | data |
| 0x06 | GO | – | starts the application (clears the request byte) |

Status: 0 OK, 2 unknown command, 3 bad address, 4 flash error, 5 bad length,
6 no valid application.

`iobl.py flash` erases only the pages of the image, writes it, compares the
CRC32 and (with `--go`) starts it. The settings page `0x0800F800` survives as
long as the firmware is smaller than 50 kB.

## v2 – radio (CRSF)

In radio mode UART1 runs at **420 kbaud CRSF** (the ELRS receiver stays
connected and keeps the link). The firmware arrives in CRSF **0x32 Command**
frames, command ID **0xA5**, from the transmitter (`msfw.lua`, through
EdgeTX `crossfireTelemetryPush` and ELRS). The same frames are accepted on
UART2 at 115200 (PC tests with `msfw_pc.py`); v1 keeps working on UART2.

```text
Lua → BL:  dest C8, orig EA, A5, sub, data…, crc8 (poly 0xBA)
BL → Lua:  dest EA, orig C8, A5, sub|0x80, data…
```

Numbers big endian (as in CRSF).

| sub | Name | Data | Reply |
| --- | --- | --- | --- |
| 0x10 | PING | – | 0x90: state (1 = bootloader), version, max size (4), next offset (4) |
| 0x11 | START | size (4), CRC32 (4) | 0x91: status, next (4); erases the application pages (not the settings page) |
| 0x12 | DATA | offset (4), data (multiple of 8, ≤ 48) | 0x92: status, next (4) |
| 0x13 | END | – | 0x93: status; on success starts the new application |

Status: 0 OK, 1 wrong state, 2 bad size, 3 flash error, 4 CRC mismatch,
5 unexpected offset (the sender rewinds to `next`).

The first double word of the application is held back and written only after
the CRC32 of the whole image matches. An interrupted transfer therefore never
leaves a startable half image.

`msfw.lua` sends 48-byte pieces with a window of 4 outstanding pieces and
rewinds on a loss (go-back-N). Measured about 420 B/s.

### Commands of the application (same 0x32 / 0xA5 frames)

| sub | Meaning |
| --- | --- |
| 0x01 | enter the bootloader, cable mode (used by `iobl.py --enter`); only on the ground, otherwise ignored |
| 0x02 | restart; only on the ground, otherwise ignored |
| 0x03 | enter the bootloader, radio mode → reply 0x83: 0 OK, 1 refused (armed or throttle not low), 2 bootloader too old (FCBL v1) |
| 0x10 | PING → 0x90: state 0 (application), firmware version, FCBL version |
