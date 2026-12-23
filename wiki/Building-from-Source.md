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
| `firmware/attitude.c` | attitude estimate, see [below](#attitude-estimate) |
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
| `tools/stab-sim/` | closed-loop flight scenarios: a simple airplane flown by the real `attitude.c` and `stab.c` (`sh tools/stab-sim/run.sh`) |
| `tools/att-sim/` | flight simulation of the attitude estimate (`gcc -O2 -o sim tools/att-sim/sim.c -lm`) |

## Attitude estimate

Since firmware 1.2.0. The accelerometer cannot tell gravity from
acceleration: speeding up reads as "nose up", braking as "nose down", and in a
coordinated turn it always reads "level". The old filter (up to 1.1.0) pulled
the estimate towards the accelerometer with a ~2 s time constant whenever it
read 0.75–1.25 g. During a climb-out or a long turn the estimate drifted by up
to 20°, and Leveling then pushed the nose down or rolled the wrong way.

How it works now:

- The attitude comes from the **gyro** (the gravity vector is rotated by all
  three rates). Acceleration does not affect the gyro.
- The **accelerometer only slowly corrects the gyro drift**, and only while it
  measures gravity alone: total within 0.02–0.08 g of 1 g, rotation below
  20–60 °/s, no turn (heading rate below 3–10 °/s, for roll).
- **Gyro only for 2.5 s** after a shock or throw (more than 0.35 g off) and
  after a quick throttle increase (+150 µs within 0.5 s).
- **In flight** the correction is weak and capped: roll ~3 s, pitch ~10 s
  (forward/backward acceleration affects pitch), at most 2 °/s.
- **On the ground at rest** (no ARM, motor off, still for 3 s) it settles
  within ~0.5 s and trims the gyro zero (±3 °/s around the power-up
  calibration). The flight phase starts with ARM, a running motor or a throw,
  so it also covers a glider launched without a motor.
- **Uncertainty** (since 1.3.0): the filter tracks its own possible error for
  roll and pitch (2 % of the rotated angle, saturated gyro, sensor outage,
  lasting disagreement with the accelerometer). While it is high, the estimate
  settles faster and the centrifugal acceleration is subtracted using a typical
  speed of 13 m/s. Above 30° the angle control fades, above 60° only the rates
  are damped.
- **Gyro range ±2000 °/s** (since 1.3.0, before ±1000): a spin must not
  saturate it.

Simulation (`tools/att-sim`), largest error, old → new filter:

| Manoeuvre | Old | New |
| --- | --- | --- |
| hand launch, climb-out at 15° | 7.0° | 0.9° |
| 30° turn for 20 s | 20.6° | 1.6° |
| acceleration 0.3 g, braking 0.5 g | 20.7° | 3.6° |
| tail slide | 15.1° | 4.3° |
| loop | 1.1° | 1.7° |
| glider after DISARM, gentle turns | 15.4° | 3.8° |
| glider thrown without ARM, 25° turn | 16.1° | 0.6° |
| 5 min mixed flight | 19.6° | 3.2° |

The simulation is only a model. **Not flight-tested yet.**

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
vario, baro temperature, magnetometer and heading. The attitude estimate adds
`aw=` (how much the accelerometer is trusted right now, 0–100 %), `fl=`
(1 = flight phase) and `hold=` (1 = gyro only after a shock or a throttle
burst) and `unc=` (own uncertainty of the attitude in degrees).
