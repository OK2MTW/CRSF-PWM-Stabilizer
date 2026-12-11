# Transmitter scripts

Lua scripts for EdgeTX, in **English** (`transmitter/en/`) and **Czech**
(`transmitter/cs/`). Both sets do exactly the same; only the texts differ.

Written and tested for **B&W 128×64 radios** (RadioMaster Pocket, EdgeTX
2.12.6). Telemetry scripts exist only on B&W radios (EdgeTX: *"Telemetry scripts
are only available on radios with B&W LCD screens"*). Tools scripts on other
screen sizes are **untested**.

The settings are standard CRSF parameters, so the **ELRS Lua script** shows and
changes all of them too (device *CRSF-PWM Stab* under the receiver). The own
scripts add live adjustment, telemetry screens and firmware updates.

## Installation

1. Download `transmitter-en-X.Y.Z.zip` (or `-cs-`) from the
   [releases](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/releases).
2. Connect the transmitter to the PC as a USB drive (SD card) and unzip the
   package into the **root** of the SD card. It contains:

   ```text
   SCRIPTS/TOOLS/mstab.lua        settings
   SCRIPTS/TOOLS/msfw.lua         firmware update
   SCRIPTS/TELEMETRY/mstel.lua    main telemetry screen
   SCRIPTS/TELEMETRY/msgps.lua    GPS screen
   SCRIPTS/TELEMETRY/mscmp.lua    compass screen
   SCRIPTS/MSTAB/home.lua         shared HOME logic (needed by msgps and mscmp)
   FIRMWARE/mstab-X.Y.Z.bin       firmware for msfw
   ```

3. When replacing older versions, **delete the old `.luac` files** with the same
   names next to the `.lua` files. EdgeTX keeps compiled copies and could
   otherwise run the old code.

## Telemetry sensors

The module sends telemetry only after the link is up. In the model:
*Telemetry → Discover new sensors*, wait until the list stops growing, then
stop. The scripts use these sensors (names from EdgeTX `sensor_names.h`):

| Sensor | Content |
| --- | --- |
| FM | flight mode text, e.g. `ARM LEVEL`, `DIS STAB ACC?` |
| Ptch, Roll | attitude (rad) |
| Yaw | compass heading (rad); −3.277 = compass not calibrated |
| Alt, VSpd | barometric altitude (m, zero at power-up/ARM) and vario |
| RxBt, Curr, Capa | battery voltage, current, used capacity (Curr −0.1 A = no sensor) |
| GPS, GSpd, Hdg, GAlt, Sats | GPS position, speed, course, altitude above sea level, satellites |
| RQly | link quality (from the ELRS receiver) |

Details: [Telemetry, GPS and compass](Telemetry-GPS-and-Compass).

## Telemetry screens

In the model settings, on the page for the telemetry screens, set up to three
screens of type **Script**: `mstel`, `msgps`, `mscmp`. They are shown from the
main screen with the telemetry key (TELE on the Pocket).

### mstel – main screen

- **Top bar:** flight mode across the full width (OFF / LEVELING /
  STABILIZATION / RESCUE / FAILSAFE …); emergency states blink.
- **Left:** ARM / DARM, altitude, link quality.
- **Middle:** artificial horizon (1 pixel per degree, fixed aircraft symbol);
  compass heading at the bottom, for example `245 SW`.
- **Right:** battery voltage with automatic LiPo cell count (detected 2 s after
  connection, shown as `3S 3.70` volts per cell; below 3.5 V per cell the value
  blinks inverted). Below it current and capacity if the module measures
  current, otherwise **model timers 1 and 2** (set them up in the model, for
  example *ARM* and *motor run time*).

### msgps – GPS

All GPS values of the CRSF telemetry: satellites, position, altitude above sea
level (GPS), speed, course, plus **distance and direction to HOME** and the
altitude relative to HOME. HOME is stored **automatically** after the first fix
with at least 6 satellites for 3 s (a beep confirms it). **ENTER twice within
2 s** sets a new HOME at the current position.

### mscmp – compass

Compass rose that turns with the model (heading up), an arrow to HOME and the
text "turn left/right by N°". Heading from the module's compass (sensor Yaw);
if the compass is not calibrated, from the GPS course above 5 km/h. Useful for
finding a model after an off-field landing.

## Tools scripts

Start them with *SYS → Tools*.

### mstab – settings (*CRSF-PWM Stab*)

The whole settings tree of the module (see [Parameters](Parameters)):

- Wheel / +/- moves, **ENTER** opens a folder or edits a value.
- **Live editing:** numbers (end points, center, gains, limits…) and the
  Reverse / Dir choices are sent to the module on every step: the servo moves
  immediately. **ENTER keeps** the value, **EXIT restores** the original value
  (in the module too).
- Other choices (mounting, channels, frame rates) are applied after ENTER.
- Commands (calibrations, Self Check, Restart, Defaults…) open a window with
  the module's messages and prompts.
- The module stores the settings to flash 1 s after the last change.

### msfw – firmware update (*Stab FW update*)

See [Firmware updates](Firmware-Updates#a-over-the-radio-link-msfw).

## Czech version

`transmitter/cs/` has the same scripts with Czech texts. The module always
sends English names; the Czech `mstab.lua` translates them with a table (`TR`
for whole texts, `TRP` for texts with numbers). A text that is not in the table
is shown in English. The Tools name of the Czech `msfw` is *Stab nahrani FW*.
