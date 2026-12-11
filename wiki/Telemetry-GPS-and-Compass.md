# Telemetry, GPS and compass

The module sends CRSF telemetry frames to the ELRS receiver, which passes them
to the transmitter. EdgeTX turns them into sensors (*Telemetry → Discover new
sensors*).

| CRSF frame | Rate | EdgeTX sensors | Content |
| --- | --- | --- | --- |
| 0x1E Attitude | 10 Hz | Ptch, Roll, Yaw | attitude; Yaw = compass heading (−3.277 rad = not available) |
| 0x21 Flight mode | 2 Hz | FM | mode text, see [FM texts](Flight-Modes-and-Failsafe#fm-texts) |
| 0x08 Battery | 2 Hz | RxBt, Curr, Capa, Bat% | voltage at Vbat, current, capacity (Curr = −0.1 A: no current sensor) |
| 0x09 Baro altitude | 4 Hz | Alt | barometric altitude relative to the zero (m) |
| 0x07 Vario | 4 Hz | VSpd | vertical speed (m/s) |
| 0x02 GPS | up to 10 Hz, only with a fix | GPS, GSpd, Hdg, GAlt, Sats | position, ground speed, course, altitude above sea level, satellites |

Sign convention: pitch + = nose up, roll + = right wing down.

## Telemetry bandwidth

ELRS has limited telemetry bandwidth; it depends on the packet rate and the
*Telem Ratio* (table: [ExpressLRS telemetry bandwidth](https://www.expresslrs.org/info/telem-bandwidth/)).
With GPS the module produces roughly 400 B/s. If the link carries less, the
receiver keeps only the newest frame of each type, so values just update less
often (GPS for example only a few times per second). Nothing breaks.

## Barometric altitude

- MS5611, 50 Hz, filtered (altitude τ ≈ 0.35 s, vario τ ≈ 0.7 s). Bench noise
  about ±20 cm.
- **Zero:** 2 s after power-up, and again **at ARM** – only with the motor
  stopped and if the altitude is within ±10 m of the last zero (so a re-arm in
  the air does not move the zero).
- The sensor warms up after power-up; the altitude may drift about 1 m in the
  first minute. Arming re-zeroes it.
- The GPS altitude (GAlt) is above sea level and is never zeroed.

## GPS (optional, telemetry only)

The GPS is **only telemetry** (position on the transmitter, HOME distance,
finding the model). No flight mode uses it.

**Detection** (about 11 s after power-up; *GPS* info item shows the progress):

1. u-blox: switched to UBX NAV-PVT at 115200 Bd, 10 Hz.
2. CASIC (AT6558 / ATGM336H): `$PCAS01,5` (115200 Bd), `$PCAS03` (only GGA +
   RMC), `$PCAS02,100` (10 Hz). The real rate is measured; if it stays below
   3 Hz, a hot restart (`$PCAS10,0`) is sent once.
3. Anything else: plain NMEA (GGA + RMC) at its own baud rate and rate.

If nothing answers, UART2 is left to the PC (*GPS: none (UART2 = PC)*). The
GPS is searched only after power-up: connect it before powering the model.

Tested: ATGM336H (CASIC, 10 Hz, fix with 6–9 satellites). u-blox modules are
**untested**.

The position is sent only with a fix. EdgeTX may take the first received
position as its own "home" for its GPS sensor; the scripts keep their own HOME.

## HOME (transmitter scripts)

`SCRIPTS/MSTAB/home.lua` is shared by `msgps` and `mscmp`:

- HOME is stored automatically after the first fix with **≥ 6 satellites for
  3 s** (beep).
- **ENTER twice within 2 s** on the `msgps` screen = new HOME here.
- Distance and bearing to HOME, maximum distance.
- HOME lives in the transmitter's memory (a global Lua table) until the scripts
  are reloaded or the transmitter is switched off.

## Compass (optional, telemetry only)

HMC5883L on the GY-86. The compass is **never used for stabilization**; it gives
the heading for the screen and for finding the model.

- Read every 20 ms, tilt-compensated with the attitude from the MPU-6050.
- **Calibration** (*Sensor → Compass cal.*): hard-iron offsets and scale per
  axis, and automatic detection of how the compass chip is rotated against the
  MPU-6050 (from the correlation of magnetic field changes with the gyro).
- **Declination** (*Sensor → Declination*) converts magnetic to true north.
- Without calibration the heading is not sent (Yaw = −3.277, screens show
  `---`); `mscmp` then uses the GPS course above 5 km/h.
- Calibrate with everything installed.

### Where to mount the GY-86 for a usable compass

Every wire carrying current makes a magnetic field that the compass sees on
top of the Earth's field:

- The **power wires from the battery through the ESC to the motor** carry high
  currents and disturb the compass most. Keep the GY-86 **away from them –
  usually at least 10 cm**; 5 cm can already be enough.
- **Servo wires** also make a magnetic field, a smaller one.
- The heading changes with throttle when the sensor is too close: compare the
  heading with the motor off and at half throttle (propeller removed).

If the GY-86 sits right next to the board, the ESC or the battery wires (which
is fine for stabilization), treat the compass only as a **rough indicator**.
Stabilization does not use it, so this never affects flying.
