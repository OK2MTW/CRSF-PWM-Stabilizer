# Before the first flight

> The stabilizer has **not been flight-tested yet**. You are the test pilot.
> Fly where a crash harms nobody, and be ready to switch to **Off** (CH7 down).

## On the bench (propeller removed)

- [ ] *Sensors* shows `MPU BARO` (and `MAG` with a compass); FM is not
      `SENS ERR`.
- [ ] Mounting orientation set; the `mstel` horizon moves the right way.
- [ ] *ACC cal.* = `yes`, *Self Check* = `yes`.
- [ ] Mode **Off**: all surfaces follow the sticks in the right direction
      (output Reverse), centers and end points without binding.
- [ ] Mode **Leveling**: tilting the model by hand makes every surface
      **counteract** the tilt (table in
      [Setup](Setup-and-Calibration#6-correction-directions-most-important-check)).
      Wrong direction → *Dir* of that axis.
- [ ] Mode **Stabilization**: quick rotations are damped in the right
      direction on all three axes.
- [ ] Mode **Leveling**, model level: push it sharply forward and pull it
      back along the fuselage. The elevator must **not** deflect noticeably
      and the `mstel` horizon must stay level (firmware 1.2.0 or newer).
- [ ] Gain knob: at −100 % no correction, at +100 % full correction.
- [ ] **ARM:** motor does not start while disarmed; arming works only with
      throttle low.
- [ ] **Link loss:** switch the transmitter off → motor stops at once (even
      with throttle up), surfaces level the model, LED blinks slowly. Switch
      on again → module stays disarmed until re-armed.
- [ ] **Rescue:** CH8 up → motor off; hold the model level for 1 s → throttle
      allowed up to *Rescue thr*.
- [ ] Battery voltage in the telemetry matches a voltmeter (*Vbat divider*).

## On the field

- [ ] Firmware **1.3.0 or newer** (launch help, ±2000 °/s gyro range). Versions before 1.2.0 let acceleration (launch,
      climb-out) and long turns tilt the attitude estimate; Leveling could
      then push the nose down.
- [ ] Power-up with the model **still** (gyro calibration, FM `CAL`), then
      keep it still about 10 s more before arming (the gyro zero is
      fine-tuned at rest).
- [ ] Range check of the ELRS link.
- [ ] First take-off in **Off**, trim the model.
- [ ] At a safe height switch to **Stabilization** with a low gain (knob
      around the middle). Watch for oscillations: if the model wobbles,
      reduce the gain at once.
- [ ] Then try **Leveling**: release the sticks, the model should level.
- [ ] Try **Rescue** high enough: the motor goes off first.
- [ ] Note the best knob position and store the gains (see
      [Flight modes](Flight-Modes-and-Failsafe#gain-knob-ch9)).

Please report results (good or bad) in the
[issues](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/issues).
