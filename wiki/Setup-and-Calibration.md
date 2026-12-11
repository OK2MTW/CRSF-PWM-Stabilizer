# Setup and calibration

Do these steps in this order with the model on the bench, **propeller
removed**. Use the `mstab` Tools script (live adjustment) or the ELRS Lua script.

## 1. Transmitter

- Model with plain channels, **no mixes** for the second aileron, flaperons,
  elevons or V-tail. The module mixes by itself.
- CH1 aileron, CH2 elevator, CH3 throttle, CH4 rudder (AETR, the ELRS
  default).
- CH5: ELRS arm switch (default ARM channel of the module).
- CH6: pass-through to output 6 (anything you like: flaps, lights, a servo).
- CH7: **3-position switch** for the flight mode.
- CH8: **2-position switch** for Rescue.
- CH9: **knob or slider** for the gain (optional).
- Channel ranges ±100 % (988–2012 µs). The module itself measures stick ends
  and centers in the Self Check.

## 2. Mounting orientation

*Sensor → Mounting*: **Up X fwd**, **Up X back**, **Down X fwd**,
**Down X back** (component side up or down, X arrow of the GY-86 toward the
nose or the tail).

Check in the `mstel` horizon: nose up → horizon goes down (pitch +), right
wing down → horizon tilts the other way (roll +). Wrong orientation = wrong
corrections, never fly like that.

## 3. Accelerometer calibration (6 positions)

Needed for **Leveling**, **Rescue** and the leveling **failsafe**. Without it
the FM text shows `ACC?` and Leveling falls back to Stabilization.

*Sensor → ACC calibration*:

1. The window shows `Place, then OK (0/6)`.
2. Put the **sensor (or the whole model)** on one of its six sides: top up, top
   down, nose up, nose down, left wing down, right wing down. The order does not
   matter; the module recognizes the position by itself.
3. Press **OK**. `Hold still...`: the module measures 0.5 s of rest. It accepts
   small trembling (holding it in the hand against the table works).
4. The window shows the progress and the missing sides, e.g. `2/6 need-X+Y-Y+Z`.
5. After all six: `Done, saved. OK`.

| Message | Meaning |
| --- | --- |
| `Tilted! Align, OK` | the side is more than about 25° off; align it better |
| `Moving! Rest it, OK` | no 0.5 s of rest within 10 s |
| `Axis X error, retry` | the two opposite sides of one axis do not fit together; measure again |

Calibration data: offset and scale per axis of the sensor. It stays valid after
changing the mounting orientation.

## 4. Stick Self Check

Teaches the module the center and end points of AIL, ELE and RUD (it then
knows how far the pilot moves the stick, see *stick priority*).

*Sensor → Self Check*:

1. `OK, then move sticks` → OK.
2. `Sticks to all ends`: move aileron, elevator and rudder to both ends
   (progress `Ends AIL+ ELE- RUD-`, `+` = done; at least ±300 µs needed).
3. `Release sticks`: let them center and hold still for 1 s.
4. The ailerons wiggle for 1 s as a confirmation, `Done, saved. OK`.

Time limit 30 s; without link the check stops with `No link, OK`.

## 5. Servo directions, centers and end points

For each output (*Output 1 AIL1* … *Output 6 CH6*):

- **Reverse** so that the control surface follows the stick.
- **Center** (1300–1700 µs) for the neutral position of the surface.
- **Min / Max** (800–2200 µs) for the mechanical end points.
- **Failsafe** for servos: *Hold* (last position), *Center*, *No pulses*.
  Used only when the stabilizer cannot level (sensor or ACC calibration
  missing); otherwise the stabilizer levels the model on link loss. The
  throttle always gets *Motor off*.

With `mstab` the servo moves immediately while you turn the wheel.

## 6. Correction directions (most important check)

Switch to **Leveling** (CH7 middle), gain knob up. Then move the model by hand:

| Move the model | The surface must… |
| --- | --- |
| roll right wing down | ailerons try to roll **left** (right aileron down) |
| pitch nose up | elevator goes **down** |
| yaw nose right (quickly) | rudder goes **left** |

If an axis corrects the wrong way, switch *Stabilization → Dir AIL / ELE /
RUD* to **Reverse**. Do not use the output Reverse for that – it also
reverses the stick.

## 7. Gains

Default gains are moderate (Stab 40 %, Level 40 %). Start with them, tune in
flight with the gain knob, then store the best value in the settings and keep
the knob at maximum. Details in [Flight modes and failsafe](Flight-Modes-and-Failsafe)
and [Parameters](Parameters#stabilization).

## 8. Compass calibration (optional, telemetry only)

The compass is used **only for telemetry** (heading on the screen, finding the
model). Stabilization never uses it. For a reliable heading the GY-86 must be
away from the battery / ESC / motor wires
([where to mount it](Telemetry-GPS-and-Compass#where-to-mount-the-gy-86-for-a-usable-compass)).

*Sensor → Compass cal.*: `OK, rotate the model` → OK, then turn the model
(with everything installed, away from metal) slowly in all directions: around
the vertical axis, on its nose, on its wing. Progress `Rot X80 Y45 Z99 R60`
(span of each axis and rotation samples in %). When all reach 100 % the module
also detects how the compass chip is rotated against the MPU-6050 and saves
everything (`Done, saved. OK`). Time limit 2 minutes.

Then set *Sensor → Declination* for your location (degrees, east positive,
default +5° for Central Europe).
