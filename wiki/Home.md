# CRSF-PWM Stabilizer – wiki

Own firmware for the **Matek CRSF-PWM-6** board that turns it, together with a
**GY-86** sensor board and an **ExpressLRS receiver**, into a gyro stabilizer for
RC airplanes. All setup is done from an EdgeTX transmitter over the radio link.

> **Experimental, not yet tested in flight.** No warranty, no liability. The
> first flashing permanently erases the original Matek firmware and bootloader.
> See [License and notices](License).

<img src="img/wiring.png" alt="Wiring overview" width="760">

## Where to start

1. [Hardware and wiring](Hardware-and-Wiring) – parts, pads, power, how to
   connect the receiver, GY-86, GPS, servos and ESC.
2. [First flashing with ST-Link](First-Flashing-with-ST-Link) – done once;
   removes the read protection and installs the bootloader and firmware.
3. [Transmitter scripts](Transmitter-Scripts) – copy the scripts to the SD card,
   discover the sensors, set up the telemetry screens.
4. [Setup and calibration](Setup-and-Calibration) – mounting, accelerometer
   calibration, stick self-check, servo directions and end points.
5. [Flight modes and failsafe](Flight-Modes-and-Failsafe) – what each mode
   does, Rescue, ARM, link loss.
6. [Before the first flight](Before-the-First-Flight) – checklist.

## Reference

- [Parameters](Parameters) – every item of the settings tree
- [Telemetry, GPS and compass](Telemetry-GPS-and-Compass)
- [Firmware updates](Firmware-Updates) – over the radio link or a USB-UART cable
- [Building from source](Building-from-Source)
- [Bootloader protocol](Bootloader-Protocol)
- [Troubleshooting](Troubleshooting)

## Background

The project started while working on
[FlightControler](https://github.com/OK2MTW/FlightControler) (ESP32-C3 stabilizer
placed in front of a Matek CRSF-PWM-6). The question was whether the small
STM32G031 on the Matek board could do the job alone. It is meant as a
do-it-yourself counterpart to stabilized receivers such as the FrSky S6R /
S8R, their successors Archer SR6 / SR8 and the Archer Plus series, for
ExpressLRS users.

| | |
| --- | --- |
| MCU | STM32G031G8, 64 MHz, 64 kB flash, 8 kB RAM, no FPU (integer math) |
| Control loop | 500 Hz |
| Sensors | MPU-6050 (gyro + accelerometer), MS5611 (barometer), HMC5883L (compass, telemetry only) |
| Inputs | CRSF 420 kbaud on UART1, optional GPS on UART2, battery voltage, optional current sensor |
| Outputs | 6 × PWM, servo frame rate 50–333 Hz |
| Firmware size | about 28 kB of 50 kB available |
