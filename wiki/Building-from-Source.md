# Building from source

## Requirements

- **Python 3.8+**
- **GNU Arm Embedded toolchain** (`arm-none-eabi-gcc`, `objcopy`, `size`).
  `tools/build.py` looks in `PATH` first, then (Windows) in the xPack toolchain
  installed by the Arduino IDE / arduino-cli under `%LOCALAPPDATA%`.
- For the tools: `pip install pyserial` (and `lupa` for `msfw_pc.py`).
- For the diagrams: Node.js and Microsoft Edge or Google Chrome.

No vendor libraries: the firmware uses its own register definitions
(`firmware/regs.h`), no HAL, no C library (`-nostdlib`, only `libgcc`),
integer math only (the Cortex-M0+ has no FPU).

## Build

```text
python tools/build.py              # firmware/build/mstab.bin
python tools/build.py --release    # + dist/ with all release files
```

The bootloader is **not built here**. `bootloader/fcbl-1.0.0.bin` is the released
binary of the [FCBL](https://github.com/OK2MTW/FCBL) project (source,
specification, releases); `build.py` only puts it in front of the firmware in
the `-stlink` image. A new bootloader version is built and released in FCBL
and copied here by its `tools/deploy.py`.

The version is taken from `firmware/board.h` (`FW_VERSION_MAJ/MIN/PAT`).
`--release` creates:

| File | Content |
| --- | --- |
| `mstab-X.Y.Z-stlink.bin` | bootloader + 0xFF padding up to `0x08003000` + firmware, for `0x08000000` |
| `mstab-X.Y.Z.bin` | firmware only, for `0x08003000` |
| `transmitter-en-X.Y.Z.zip`, `transmitter-cs-X.Y.Z.zip` | `SCRIPTS/` + `FIRMWARE/mstab-X.Y.Z.bin` |
| `SHA256SUMS.txt` | checksums |

## Source layout

| Path | Content |
| --- | --- |
| `bootloader/` | FCBL 1.0.0 bootloader, binary only (`fcbl-1.0.0.bin`, source in [FCBL](https://github.com/OK2MTW/FCBL)), ≤ 10 kB at `0x08000000` |
| `firmware/` | application at `0x08003000` |
| `firmware/main.c` | main loop, link state, ARM, outputs, telemetry, debug output |
| `firmware/attitude.c` | attitude estimate (gravity vector rotated by the gyro, pulled to the accelerometer, CORDIC atan2) |
| `firmware/stab.c` | flight modes, gains, stick priority, Rescue, failsafe |
| `firmware/calib.c`, `mag.c` | accelerometer calibration, Self Check, compass |
| `firmware/crsf.c`, `params.c` | CRSF frames, parameter tree (0x2B/0x2C/0x2D) |
| `firmware/gps.c` | GPS detection and parsing (UBX, CASIC, NMEA) |
| `firmware/settings.c` | settings page at `0x0800F800`, format conversion |
| `firmware/mpu6050.c`, `ms5611.c`, `i2c.c`, `uart.c`, `outputs.c` | drivers |
| `transmitter/en`, `transmitter/cs` | Lua scripts |
| `tools/iobl.py` | cable flashing over the bootloader |
| `tools/msfw_pc.py` | runs `msfw.lua` on a PC (lupa) against the module on a serial port, for testing the radio update |
| `tools/gps_sim.py` | GPS simulator (NMEA, CASIC, u-blox) on a serial port |
| `tools/diagram/` | generator of the wiring drawings (`npm install`, `node wiring.mjs`) |

## Flash layout

| Address | Size | Content |
| --- | --- | --- |
| `0x08000000` | ≤ 10 kB | bootloader FCBL; info block `"FCBL"` + version at `0x08000040` |
| `0x08002800` | 2 kB | request page: byte 0 = 1 cable update, 2 radio update |
| `0x08003000` | 50 kB | application |
| `0x0800F800` | 2 kB | application settings (last page, kept by updates) |

## Settings format

The settings structure has a format number (`SETTINGS_FORMAT` in
`settings.c`, now `0xB5`). Changing the structure needs a new number and a
conversion of the older formats in `settings_load()`, so that users keep their
calibrations after an update.

## Debug output

Without a GPS, UART2 (115200 Bd) prints alternating `[diag]` and `[diag2]`
lines every 100 ms: link state and RC frame rate, sensors, loop time, attitude,
calibrated accelerometer (mg), mode, corrections, gain, throttle, altitude,
vario, baro temperature, magnetometer and heading.
