# Troubleshooting

## LED

| LED | Meaning | What to do |
| --- | --- | --- |
| dark | no power or no firmware | check the 5 V rail; after the first flashing power-cycle ([step 4](First-Flashing-with-ST-Link#4-power-cycle)) |
| short flash once per second | firmware runs, no receiver link | check Tx1→RX / Rx1→TX, receiver bound, receiver powered |
| solid | link OK | – |
| slow blink 0.5/0.5 s | link lost (failsafe) | – |
| two short flashes per second | MPU-6050 not found | GY-86 wiring (DA/CL on the back side), VCC_IN on 4V5 |
| fast blink (100 ms) | **bootloader**, cable mode | `iobl.py ... go` or finish an update ([Parameters → Bootloader](Parameters#commands-top-level)) |
| blink 250 ms | bootloader, radio mode | run `msfw` again; returns to the firmware after 60 s if one is valid |

## Transmitter

| Problem | Cause / fix |
| --- | --- |
| Device *CRSF-PWM Stab* missing in the ELRS Lua / mstab | link not up; receiver not on UART1; wrong wiring Tx/Rx; firmware not running (LED) |
| Telemetry screen shows no data | discover sensors (*Telemetry → Discover new sensors*); after deleting sensors the scripts find them again within 2 s |
| `mstel` shows `---` for heading | compass not calibrated or missing |
| Old behaviour after updating scripts | delete the `.luac` files next to the `.lua` files |
| Czech script shows some English texts | the text is missing in the `TR` table of the Czech `mstab.lua`; the module always sends English |
| `msfw`: *No module reply* | link down, or the module is not powered / not running the firmware (LED) |
| `msfw` refuses to start | armed or throttle not low |

## Flight behaviour on the bench

| Problem | Cause / fix |
| --- | --- |
| FM shows `ACC?` | accelerometer not calibrated → Leveling/Rescue fall back to STAB |
| FM stays `CAL` | the model moved during the gyro calibration after power-up; keep it still |
| A surface corrects the wrong way | *Dir* of that axis (not the output Reverse) |
| Servo "kicks" and returns in Stabilization | that is rate damping: it acts only while the model rotates. Holding an angle is Leveling. |
| Surfaces oscillate | gain too high or the sensor mounted loosely / vibrating |
| Motor does not start | not armed (FM `DIS`), ARM switch was up at power-up (switch down and up), throttle not low when arming, Rescue active |
| Battery voltage wrong | *Battery → Vbat divider* |
| Current shows nonsense without a sensor | *Current sensor = Off* |

## Cable and serial

| Problem | Cause / fix |
| --- | --- |
| `iobl.py` gets no answer | GPS still connected; TX/RX swapped; board not powered; firmware hangs → omit `--enter` and power-cycle the board while `iobl.py` waits |
| No `[diag]` output | a GPS was detected (UART2 belongs to it); 115200 Bd; the first ~11 s after power-up the GPS search uses UART2 |
| Opening the COM port resets nothing | correct – the board has no auto-reset; use `--enter` or power-cycle |
