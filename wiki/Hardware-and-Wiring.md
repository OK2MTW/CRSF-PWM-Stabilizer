# Hardware and wiring

## Parts

| Part | Notes |
| --- | --- |
| **Matek CRSF-PWM-6** | 25 × 16 mm, 1.3 g, STM32G031G8. [Product page](https://www.mateksys.com/?portfolio=crsf-pwm) (Matek Systems). Other CRSF-PWM variants are **untested**. |
| **GY-86** | MPU-6050 + HMC5883L + MS5611 on one I2C bus, own 3.3 V regulator (input VCC_IN). |
| **ExpressLRS receiver** | any receiver with a CRSF UART output. |
| ST-Link V2 | only for the [first flashing](First-Flashing-with-ST-Link). Cheap clones work. |
| GPS (optional) | u-blox, CASIC (ATGM336H) or any NMEA module, 3.3 V logic. Tested: ATGM336H. |
| Current sensor (optional) | analog output 0–3.3 V. **Untested** with a real sensor. |
| USB-UART adapter (optional) | 3.3 V logic, for updates over a cable and the debug output. |

<img src="https://www.mateksys.com/wp-content/uploads/2021/09/CRSF-PWM-6_2.jpg" alt="Matek CRSF-PWM-6 pinout (image: Matek Systems)" width="420">

<sub>Pinout of the Matek CRSF-PWM-6. Image © Matek Systems, linked from
[mateksys.com](https://www.mateksys.com/?portfolio=crsf-pwm).</sub>

## Wiring

<img src="img/wiring.png" alt="Wiring diagram" width="760">

### Power

- The board has **no 5 V regulator**. Matek: *"Servos must be powered via 5V pad
  by external 5V source"*. In a typical model the 5 V comes from the BEC of the
  ESC through the throttle connector (output 3); the middle pins of all six
  servo connectors are one 5 V rail.
- The **4V5** pads carry the 5 V rail minus about 0.3 V (a diode). The receiver,
  the GY-86 (into **VCC_IN**, not into 3.3V) and the GPS are powered from them.
  Check the rated input voltage of your modules.
- Matek rates the board for 4–9 V on the 5 V rail. Servos and the receiver
  must tolerate the voltage you use.

### Receiver (UART1)

| Board pad | Receiver pad |
| --- | --- |
| Tx1 | RX |
| Rx1 | TX |
| 4V5 | VCC (5 V) |
| G | GND |

CRSF at 420 kbaud, which is the ExpressLRS default for receivers. The
firmware answers as a flight controller (CRSF address 0xC8), so its settings
appear in the ELRS Lua script under the receiver, and telemetry is sent back
to the transmitter.

### GY-86 (I2C on the back side)

| GY-86 | Board |
| --- | --- |
| VCC_IN | 4V5 (any of the two) |
| GND | G |
| SCL | **CL** (back side) |
| SDA | **DA** (back side) |

The I2C pads **DA** and **CL** are on the back side of the board, next to the
SWD pads. The Matek board has no pull-up resistors on them; the GY-86 has its
own. Keep the wires short (a few cm) and twist SDA/SCL with GND if possible.
3.3V, FSYNC, INTA and DRDY stay unconnected.

**Mounting:** firmly on the airframe, close to the center of gravity, with the
arrow (X axis) pointing forward or backward. Four orientations can be chosen in
[Parameters](Parameters#sensor) (Up/Down, X forward/back). Soft foam tape helps
against motor vibrations; a loose sensor makes the stabilizer worse than none.

**Compass:** if you want a reliable heading, mount the GY-86 away from the
power wires battery → ESC → motor (usually at least 10 cm, 5 cm can be
enough) and not right on top of servo wires. Close to them the compass is only
a rough indicator; stabilization is not affected. See
[Telemetry, GPS and compass](Telemetry-GPS-and-Compass#where-to-mount-the-gy-86-for-a-usable-compass).

### GPS (UART2, optional)

| Board pad | GPS pad |
| --- | --- |
| Tx2 | RX |
| Rx2 | TX |
| 4V5 | VCC |
| G | GND |

After power-up the firmware searches for a GPS for about 11 s at 115200, 9600,
38400, 57600 and 230400 Bd. A u-blox module is switched to UBX at 115200 Bd and
10 Hz; a CASIC module (AT6558 / ATGM336H) is switched to 115200 Bd and 10 Hz with
`$PCAS` commands; anything else is read as plain NMEA (GGA + RMC) at its own
rate. Without a GPS, UART2 is free for a PC (debug output, cable updates).

The GPS and a USB-UART adapter share UART2: **connect only one of them**.
Details: [Telemetry, GPS and compass](Telemetry-GPS-and-Compass).

### Servos, ESC and outputs

| Output | Function | Input channel | Timer |
| --- | --- | --- | --- |
| 1 | aileron 1 (left) | CH1 | TIM2 |
| 2 | elevator | CH2 | TIM2 |
| 3 | throttle (ESC) | CH3 | TIM16 |
| 4 | rudder | CH4 | TIM2 |
| 5 | aileron 2 (right) | CH1 | TIM3 |
| 6 | pass-through | CH6 | TIM3 |

- The functions are fixed. With **Delta** the elevons are on outputs 1 and 5,
  with **V-tail** the ruddervators are on outputs 2 and 4. The module mixes them
  itself (50/50), so the transmitter sends plain aileron / elevator / rudder
  without any mixing. See [Parameters](Parameters#stabilization).
- Do **not** mix the second aileron in the transmitter (CH5 is not used as a
  servo input; it is the ELRS arm channel).
- "Servos" frame rate (outputs 1, 2, 4, 5, 6) and "Throttle" frame rate
  (output 3) are set separately: 50, 100, 200 or 333 Hz. Use 50 Hz for analog
  servos.
- The original Matek connector pinout is kept: signal / + / − (S + −).

### Battery voltage and current (optional)

- **Vbat**: battery voltage through the on-board divider 1k:10k (up to 36 V).
  Connect it to the battery + (main lead). Divider ratio is adjustable
  (*Vbat divider*, default 11.0).
- **Curr**: analog current sensor 0–3.3 V. Switch it on with
  *Battery → Current sensor = On* and set its scale (A/V) and offset. An
  unconnected Curr input floats, so leave the sensor *Off* without a sensor.

### LED

| LED | Meaning |
| --- | --- |
| short flash once per second | waiting for the receiver link |
| solid | link OK |
| slow blink (0.5 s on / 0.5 s off) | link lost (failsafe) |
| two short flashes per second | sensor error (MPU-6050 not found) |

## Pin map (STM32G031)

| Function | Pin |
| --- | --- |
| UART1 (receiver) | PB6 Tx1 / PB7 Rx1 |
| UART2 (GPS / PC) | PA2 Tx2 / PA3 Rx2 |
| I2C2 (GY-86) | PA11 SCL (pad CL) / PA12 SDA (pad DA) |
| Battery voltage | PA4 (ADC IN4) |
| Current sensor | PA5 (ADC IN5) |
| LED | PC14, active low |
| SWD | PA13 SWDIO (pad D), PA14 SWCLK (pad C) |
