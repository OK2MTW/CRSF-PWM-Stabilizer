# Parameters

All settings are CRSF parameters of the device **CRSF-PWM Stab**, shown by the
`mstab` Tools script and the ELRS Lua script in this order. Changes are stored
to flash 1 s after the last change and survive firmware updates.

## Information (top level)

| Item | Content |
| --- | --- |
| FW | firmware version and, if set, the [module ID](Module-ID) (`1.1.0 ID2`) |
| Voltage | battery voltage at the Vbat pad |
| Sensors | found sensors: `MPU BARO MAG`, or `MPU not found` / `MPU error` |
| ACC cal. | accelerometer calibration done: `yes` / `NO` |
| Self Check | stick self-check done: `yes` / `NO` |
| Compass cal. | `missing` (no HMC5883L), `NO`, `yes`, `yes, hdg 245` (current heading) |
| GPS | GPS state, e.g. `CAS 9 sat 3D 10Hz`, `searching`, `none (UART2 = PC)` |

## Channels

| Item | Options | Default | Notes |
| --- | --- | --- | --- |
| Mode | CH7–CH16 | CH7 | flight mode switch, 3 positions |
| Rescue | Off, CH7–CH16 | CH8 | Rescue switch, active above 1700 µs |
| Gain | Off, CH7–CH16 | CH9 | gain knob |
| ARM | Off, CH5, CH7–CH16 | CH5 | ARM switch; Off = always armed |

One channel can have only one function; a change that would collide is
refused (the value stays). CH1–CH4 and CH6 are fixed inputs of the outputs.

## Sensor

| Item | Options / range | Default | Notes |
| --- | --- | --- | --- |
| Mounting | Up X fwd, Up X back, Down X fwd, Down X back | Up X fwd | orientation of the GY-86 |
| ACC calibration | command | | 6 positions, see [Setup](Setup-and-Calibration#3-accelerometer-calibration-6-positions) |
| Self Check | command | | stick centers and ends |
| Compass cal. | command | | compass calibration (telemetry only) |
| Declination | −30 … +30 deg | +5 | magnetic declination, east positive |

## Frequency

| Item | Options | Default | Outputs |
| --- | --- | --- | --- |
| Servos | 50, 100, 200, 333 Hz | 50 Hz | 1, 2, 4, 5, 6 |
| Throttle | 50, 100, 200, 333 Hz | 50 Hz | 3 |

Use 50 Hz for analog servos. Digital servos usually accept more; check their
specification.

## Stabilization

| Item | Range | Default | Notes |
| --- | --- | --- | --- |
| Wing type | Normal, Delta, V-tail | Normal | Delta: elevons on outputs 1 and 5; V-tail: outputs 2 and 4; mixing 50/50 in the module |
| Stab AIL / ELE / RUD | 0–200 % | 40 % | rate damping gain; 100 % = full deflection at 250 °/s (RUD 50 °/s) |
| Level AIL / ELE | 0–200 % | 40 % | leveling gain; 100 % = full deflection at 15° error |
| Prio AIL / ELE / RUD | 10–100 % | 50 % | stick deflection at which the correction fades to zero |
| Limit roll | 0–80 deg | 45 | bank limit in Leveling; below 10 = no limit |
| Limit pitch | 0–80 deg | 30 | pitch limit in Leveling; below 10 = no limit |
| Offset roll / pitch | −10 … +10 deg | 0 | trim of the level attitude in Leveling |
| Dir AIL / ELE / RUD | Normal, Reverse | Normal | direction of the correction (not of the stick) |
| Rescue pitch | −10 … +10 deg | −3 | pitch target in Rescue and failsafe (negative = nose down) |
| Rescue thr | 0–100 % | 40 % | throttle cap in Rescue after leveling; 0 = motor always off |

Details: [Flight modes and failsafe](Flight-Modes-and-Failsafe).

## Outputs (Output 1 AIL1 … Output 6 CH6)

One folder per output:

| Item | Range | Default | Notes |
| --- | --- | --- | --- |
| Reverse | No, Yes | No | reverses the servo (stick and correction) |
| Min | 800–1500 µs | 988 | lower end point |
| Center | 1300–1700 µs | 1500 | neutral |
| Max | 1500–2200 µs | 2012 | upper end point |
| Failsafe | Hold, Center, No pulses | Hold | used when the stabilizer cannot level; output 3 (throttle): always *Motor off* |

| Item | Range | Default | Notes |
| --- | --- | --- | --- |
| Failsafe after | 100–2000 ms | 250 | time without channel frames until failsafe |

## Battery

| Item | Range | Default | Notes |
| --- | --- | --- | --- |
| Vbat divider | 1.0–200.0 | 11.0 | ratio of the voltage divider (Matek board: 1k:10k = 11) |
| Current sensor | Off, On | Off | leave Off without a sensor (the input floats) |
| Current scale | 0.1–200.0 A/V | 40.0 | sensor sensitivity |
| Current offset | −3300 … 3300 mV | 0 | sensor output at 0 A |
| Current | info | | measured current |
| Capacity | info | | used capacity since power-up (mAh) |
| Reset capacity | command | | sets the capacity to 0 |

The current is measured every 10 ms and integrated in the module; the
capacity starts at 0 at every power-up.

## Commands (top level)

| Command | What it does |
| --- | --- |
| Restart | restarts the module (asks first) |
| Defaults | **resets all settings including calibrations** (asks first) |
| Bootloader | starts the bootloader for an update **over the cable** (asks first) |

These three commands work **only on the ground**: disarmed, throttle low
(< 1100 µs) and motor off. Otherwise the window shows `Disarm, thr low! OK`.
A restart or the bootloader would leave the servos without pulses.

> **Bootloader:** the board then stays in the bootloader – all outputs without
> pulses, even after a power-cycle – until an update with `iobl.py` finishes or
> `iobl.py --port COMx go` is sent. Use it only on the bench. For updates over
> the radio use the `msfw` script instead (it checks ARM and throttle). See
> [Firmware updates](Firmware-Updates).
