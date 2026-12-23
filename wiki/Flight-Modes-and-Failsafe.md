# Flight modes and failsafe

> **Not yet tested in flight.** Everything below is verified on the bench only.
> Test carefully, at a safe height, with the mode switch at hand.

## Flight mode switch (CH7)

| CH7 | Mode | FM text | What it does |
| --- | --- | --- | --- |
| down (< 1300 µs) | **Off** | `OFF` | sticks go straight to the servos |
| middle | **Leveling** | `LEVEL` | levels the model when the sticks are released; bank and pitch are limited |
| up (> 1700 µs) | **Stabilization** | `STAB` | damps rotations only (gyro), the model holds whatever attitude it has; for experienced pilots and aerobatics |

The order goes from "no help" to … "beginner" (Leveling) and "experienced
pilot" (Stabilization). The mode channel can be moved to CH7–CH16.

### Stabilization (rate damping)

The correction counteracts the rotation rate on all three axes. A gust that
rolls the model is damped; when the pilot rolls, the correction fades out with
the stick deflection (*stick priority*). The model does **not** return to
level by itself.

At 100 % gain a rotation of 250 °/s (aileron, elevator) or 50 °/s (rudder)
gives full servo deflection.

### Leveling

Adds an angle term for roll and pitch: with the sticks released the model
returns to level (plus the *Offset* trim angles). With the sticks deflected the
leveling fades out (stick priority), so the pilot can still turn and climb.
Beyond the **bank / pitch limits** (*Limit roll* 45°, *Limit pitch* 30°)
the module always pushes back, regardless of the stick. The rudder is only
damped in all modes.

At 100 % gain an angle error of 15° gives full deflection.

Since firmware 1.3.0 the outward stick also fades out over the next 10° beyond
a limit, so full elevator cannot force the model into a stall-high attitude.
**Fly loops and rolls in Stabilization or Off.**

### From the throw to the landing (since 1.3.0)

**Simulated only, not flight-tested.** Both modes are meant to stay on for the
whole flight:

- **Hand launch:** a throw with the motor running (above 20 %) is recognized.
  For about 5 s the nose is held at least 6° up (at most 30 % elevator, the
  stick has priority) and the stabilizer pushes down by 15 % at most. In
  Stabilization the wings are leveled too during that time (needs the
  accelerometer calibration). Throttle is never changed.
- **After aerobatics** the attitude settles within a few seconds.
- **Inverted or on edge** the wings are leveled first, then the nose.
- **Pulling out of a dive** is limited to protect the wing: the up correction
  fades between 3 and 4.5 g. Your own elevator is not limited.
- **Spin** (Rescue, link loss): ailerons neutral, no up elevator, rudder
  against the rotation until it slows down.
- **Sensor outage** above 0.1 s: the sticks go straight to the servos. The
  sensor is set up again in flight without a new calibration.

The module does not measure airspeed, so it **cannot prevent a stall**.

### Stick priority

*Prio AIL / ELE / RUD* (10–100 %): the stick deflection (in % of the travel
measured by the Self Check) at which the stabilizer correction has faded to
zero. 50 % = at half stick the pilot has full control. Smaller = the pilot
takes over sooner.

## Gain knob (CH9)

Multiplies all gains: knob at −100 % (988 µs) = 0, +100 % (2012 µs) = the full
stored gain, linear in between. (Unlike the FrSky SR6, where the center is
zero.) Without a gain channel (*Gain = Off*) the stored gains apply fully. In
Rescue and failsafe the gain is always 100 %.

Tip: fly with the knob, find the best position, then store
`gain × knob` in the settings and set the knob to maximum.

## Rescue (CH8)

For a pilot who lost orientation. CH8 up (> 1700 µs) overrides the mode
switch:

1. **Motor off**, ailerons and elevator level the model (bank 0°, pitch
   *Rescue pitch*, default −3° = slightly nose down, to keep the speed). The
   pilot keeps the rudder.
2. When the model has been within 15° of the target for 1 s, the pilot's
   throttle is allowed again, but **capped at *Rescue thr*** (default 40 %,
   0 = motor stays off).
3. If the model leaves 30° again, the motor is cut again.

The pilot ends Rescue any time with CH8 down. Rescue needs the accelerometer
calibration (otherwise the mode is STAB with `ACC?`).

## ARM (CH5 by default)

- **ARM:** the ARM switch goes up **with throttle low** (< 1100 µs). If the
  switch is already up at power-up or after link loss, it must be switched
  down and up again.
- **DISARM:** switch down, or link loss.
- Disarmed = **motor off**; servos and stabilization keep working.
- At ARM the barometric altitude is zeroed again (only with the motor stopped
  and if the altitude has not drifted more than 10 m).
- *ARM = Off*: always armed (safety is then only up to the transmitter).

The FM text starts with `ARM` / `DIS` when an ARM channel is set.

## Link loss (failsafe)

After *Failsafe after* (default 250 ms) without valid CRSF frames:

- **Motor off. Always.** No automatic mode ever keeps or adds throttle without
  a link: a model must not fly away over people, buildings or an airfield.
- With sensors and accelerometer calibration: the stabilizer **levels** the
  model (bank 0°, pitch *Rescue pitch*) at full gain, rudder only damped. FM
  `FAILSAFE`, LED slow blink.
- Without them: each servo output uses its own *Failsafe* option (Hold,
  Center, No pulses).
- Output 6 (pass-through) follows its *Failsafe* option.
- When the link comes back, the module is DISARMED; arm again (switch down
  and up, throttle low).

The module detects link loss when no CRSF channel frames arrive. On link loss
an ExpressLRS receiver with CRSF output simply stops sending channel frames;
the failsafe behaviour is left to the device behind it, no receiver setting is
needed (ExpressLRS
[issue #1165](https://github.com/ExpressLRS/ExpressLRS/issues/1165)).
*Failsafe after* sets how long the module waits.

## FM texts

| FM | Meaning |
| --- | --- |
| `CAL` | gyro calibration after power-up – keep the model still |
| `WAIT` | no link yet |
| `OFF`, `LEVEL`, `STAB`, `RESCUE` | flight mode |
| `FAILSAFE` | link lost, stabilizer levels |
| `NO LINK` | link lost, no leveling possible |
| `SENS ERR` | MPU-6050 not found or not answering |
| `ACC?` | Leveling/Rescue requested but no accelerometer calibration → STAB |
| `ARM ` / `DIS ` prefix | ARM state |

EdgeTX shows at most 13 characters of FM, so the texts are short.
