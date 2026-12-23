# CRSF-PWM Stabilizer

Open firmware that turns a **Matek CRSF-PWM-6** (CRSF to PWM converter, STM32G031)
plus a **GY-86** sensor board into a **gyro stabilizer for RC airplanes**: an
ExpressLRS receiver connects directly to it, and everything is set up from the
transmitter over the radio link.

> [!WARNING]
> **Experimental project. Not yet tested in flight.**
> Provided as is, **without any warranty**. The author accepts **no liability**
> for any damage, injury or loss caused by using it. Flashing it **permanently
> erases the original Matek firmware and bootloader**. See [NOTICE.md](NOTICE.md).

<p align="center">
  <img src="docs/img/wiring.png" alt="Wiring: ELRS receiver, GY-86, optional GPS, servos and ESC on the Matek CRSF-PWM-6" width="900">
</p>

## How it started

This project began as a side question while working on
[**FlightControler**](https://github.com/OK2MTW/FlightControler): a stabilizer
built around an ESP32-C3 that sits between an ELRS/CRSF or SBUS receiver and a
Matek CRSF-PWM-6 (or drives PWM directly), with a web UI on its own WiFi.
Looking at the Matek board, the question was: *could the same idea run
without the ESP32 at all, only on the small STM32 that is already on the Matek
board?*

It can. The result is a do-it-yourself counterpart to stabilized receivers such
as the **FrSky S6R / S8R**, their successors **Archer SR6 / SR8** and the newer
**Archer Plus** series, but for ExpressLRS: a 1.3 g board, a cheap GY-86, and
your own receiver.

## Features

- **Three flight modes on one switch** (CH7): Off, Leveling (self-levels,
  limited bank and pitch), Stabilization (rate damping only, for experienced
  pilots and aerobatics).
- **Attitude estimate that ignores acceleration** (since 1.2.0): a hand
  launch, climb-out, braking, tail slide or a long turn does not tilt the
  horizon, so Leveling does not push the nose down after the launch. See
  [Attitude estimate](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Building-from-Source#attitude-estimate).
- **Rescue** on CH8: levels the model with the motor off; once level, the
  pilot's throttle is allowed again, capped (default 40 %).
- **Gain knob** on CH9 (like the FrSky SR6): −100 % = lowest gain, +100 % =
  highest.
- Wing types **Normal, Delta, V-tail** (mixed in the module, not in the
  transmitter), two aileron servos (outputs 1 and 5).
- Per-axis gains, stick priority, bank/pitch limits, leveling trim offsets,
  correction direction, four mounting orientations.
- **6-position accelerometer calibration** and **stick self-check** started
  from the transmitter.
- **Failsafe:** on link loss the motor is always cut and the servos level the
  model. ARM/DISARM on a channel (default CH5, the ELRS arm channel).
- **Telemetry** to EdgeTX: attitude (pitch, roll), flight mode, barometric
  altitude and vario (MS5611), battery voltage, optional current and capacity,
  compass heading (HMC5883L, telemetry only; needs distance from the power
  wires, see the [wiki](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Telemetry-GPS-and-Compass#compass-optional-telemetry-only))
  and **GPS** (optional).
- **All settings over ELRS** as CRSF parameters, plus own Lua scripts with live
  adjustment of values.
- **Firmware update over the radio link** from the transmitter's SD card,
  or over a USB-UART cable.
- Transmitter scripts in **English and Czech**.

## What you need

| Part | Notes |
| --- | --- |
| Matek CRSF-PWM-6 | [product page](https://www.mateksys.com/?portfolio=crsf-pwm) (Matek Systems). Other CRSF-PWM variants are **untested**. |
| GY-86 board | MPU-6050 + HMC5883L + MS5611, I2C. Powered from the 4V5 pad into VCC_IN. |
| ExpressLRS receiver | CRSF output, connected to UART1 (Tx1/Rx1). |
| ST-Link V2 (or clone) | only once, for the first flashing. |
| EdgeTX transmitter | scripts written for B&W 128×64 screens, tested on RadioMaster Pocket, EdgeTX 2.12.6. |
| optional | GPS on UART2 (u-blox, CASIC/ATGM336H or plain NMEA), current sensor 0–3.3 V, USB-UART adapter (3.3 V) |

<p align="center">
  <img src="docs/img/crsf-pwm-6.webp" alt="Matek CRSF-PWM-6, top and bottom side" width="420"><br>
  <sub>Matek CRSF-PWM-6, top and bottom side. Photo: the author. Product page:
  <a href="https://www.mateksys.com/?portfolio=crsf-pwm">mateksys.com</a>.</sub>
</p>

The board has **no 5 V regulator**: servos and the board are powered through
the servo rail (for example from the ESC's BEC). Details:
[Hardware and wiring](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Hardware-and-Wiring).

### Channels and outputs (defaults)

| Output | Function | Input |
| --- | --- | --- |
| 1 | aileron (left) | CH1 |
| 2 | elevator | CH2 |
| 3 | throttle (ESC) | CH3 |
| 4 | rudder | CH4 |
| 5 | aileron (right), same function as output 1 | CH1 |
| 6 | pass-through | CH6 |

Flight mode CH7, Rescue CH8, gain knob CH9, ARM CH5 – all of them can be
changed or switched off. Do not mix the second aileron in the transmitter:
the module does it.

## Flashing

<p align="center">
  <img src="docs/img/flashing.png" alt="First flashing with ST-Link on the back side pads; updates over UART2 or from the transmitter" width="900">
</p>

### First time: ST-Link (once)

The original Matek firmware is read-protected (RDP level 1). Removing the
protection **erases the whole flash, including the Matek bootloader. There is
no way back** to the original firmware.

1. Connect the ST-Link to the pads on the back side: **C** = SWCLK,
   **D** = SWDIO, **G** = GND, **3** = 3.3 V. Leave Bt and Rst free and
   disconnect everything else.
2. With [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html):

   ```text
   STM32_Programmer_CLI -c port=SWD freq=950 -ob RDP=0xAA
   STM32_Programmer_CLI -c port=SWD freq=950 -w mstab-1.1.0-stlink.bin 0x08000000 -v
   ```

3. **Power-cycle** the board (unplug the ST-Link). After a mass erase the
   chip may otherwise start its ROM loader instead of the firmware.

Step-by-step guide with pictures and troubleshooting:
[First flashing with ST-Link](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/First-Flashing-with-ST-Link).

### Updates: over the radio or a cable

After the first flashing the board has its own bootloader (FCBL 1.0.0), so the
ST-Link is no longer needed:

- **Over the radio link:** copy `mstab-X.Y.Z.bin` to `/FIRMWARE` on the
  transmitter's SD card, run the Tools script **Stab FW update** (`msfw`).
  About 2 minutes. Works only disarmed with throttle low.
- **Over a cable:** USB-UART adapter on Tx2/Rx2 (disconnect the GPS),
  `python tools/iobl.py --port COMx --enter flash mstab-X.Y.Z.bin --go`.

Settings and calibrations survive an update.

Each board can carry its own number, the **module ID** (since 1.1.0, kept in
the chip's write-once OTP memory, survives every reflash):
`python tools/modid.py --port COMx get` / `set N --yes`. Details:
[Module ID](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Module-ID).
Details: [Firmware updates](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Firmware-Updates).

### Release files

Each [release](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/releases) contains:

| File | Use |
| --- | --- |
| `mstab-X.Y.Z-stlink.bin` | **first flashing with ST-Link**: bootloader + firmware, written at `0x08000000` |
| `mstab-X.Y.Z.bin` | **updates** over the radio (msfw) or the cable (iobl.py): firmware only |
| `transmitter-en-X.Y.Z.zip` | SD card content, English scripts (+ firmware in `/FIRMWARE`) |
| `transmitter-cs-X.Y.Z.zip` | the same with Czech scripts |
| `SHA256SUMS.txt` | checksums |

## Transmitter scripts

Unzip the package for your language to the root of the SD card (delete any old
`.luac` files of the same scripts).

| Script | Type | What it does |
| --- | --- | --- |
| `TOOLS/mstab.lua` | Tools | all settings, calibration, self-check; values change live while you turn the wheel |
| `TOOLS/msfw.lua` | Tools | firmware update over ELRS |
| `TELEMETRY/mstel.lua` | Telemetry | flight mode, ARM, artificial horizon, altitude, battery, LQ, timers |
| `TELEMETRY/msgps.lua` | Telemetry | all GPS values, distance and direction to HOME |
| `TELEMETRY/mscmp.lua` | Telemetry | rotating compass rose with an arrow to HOME |
| `MSTAB/home.lua` | library | shared HOME position (set automatically after a GPS fix) |

The scripts are written for B&W 128×64 transmitters (EdgeTX 2.12). Other
screens are **untested**. The standard ELRS Lua script works too (the settings
are normal CRSF parameters). Guide:
[Transmitter scripts](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Transmitter-Scripts).

## Status

1.1.0 (module ID) bench-tested by the author: reading and setting the ID
over the cable, ID shown in the debug output.

Bench-tested by the author with version 0.7.x (the same code as 1.0.0, before
the translation to English):

- attitude, both aileron servos, reverse / center / end points, gain knob,
  Leveling and Stabilization on the bench, Rescue, motor cut on link loss;
- accelerometer calibration, stick self-check, barometer, compass calibration
  and heading;
- GPS with an ATGM336H (CASIC, 10 Hz), firmware update over ELRS.

**Not tested yet:** flight, Delta and V-tail mixing, mounting orientations
other than the default one, a real current sensor, u-blox GPS, servo frame
rates other than the default, other transmitters and screen sizes.

## Building from source

Needs Python 3 and the GNU Arm Embedded toolchain (`arm-none-eabi-gcc`).

```text
python tools/build.py              # firmware → firmware/build (bootloader = released binary)
python tools/build.py --release    # + release files in dist/
```

The bootloader is a separate project, [FCBL](https://github.com/OK2MTW/FCBL)
(source and specification); this repository contains only its released
binary `bootloader/fcbl-1.0.0.bin`.

More: [Building from source](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki/Building-from-Source).

## Documentation

The [wiki](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/wiki) explains
everything in detail: wiring, first flashing, setup and calibration, flight
modes and failsafe, all parameters, telemetry and GPS, the bootloader
protocol and troubleshooting.

## License

- **Code** (firmware, tools, Lua scripts; the bootloader binary from FCBL):
  [PolyForm Noncommercial 1.0.0](LICENSE.md).
- **Documentation, wiki and images:**
  [CC BY-NC-SA 4.0](LICENSE-docs.txt).

Free for personal, hobby, educational and research use. **Commercial use**
(selling the firmware or boards flashed with it, bundling it with a product)
**only with the author's written permission**.

Not affiliated with Matek Systems, FrSky, ExpressLRS or EdgeTX; their names are
used only to describe compatibility. See [NOTICE.md](NOTICE.md).
