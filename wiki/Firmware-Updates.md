# Firmware updates

After the [first flashing](First-Flashing-with-ST-Link) the board has its own
bootloader (**FCBL 1.0.0**, protocol 2). New firmware can be installed without the ST-Link:

- **A) over the radio link** from the transmitter's SD card (Tools script
  `msfw`), no cable at all,
- **B) over a cable** with a USB-UART adapter on UART2 and `tools/iobl.py`.

Use the file **`mstab-X.Y.Z.bin`** from the
[releases](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/releases) (firmware
only, written at `0x08003000`). The `-stlink` image is only for the ST-Link.

**Settings and calibrations are kept.** They live on their own flash page at
`0x0800F800`, which an update does not erase. If a new version changes the
settings format, it converts the old settings (new items get their defaults);
the release notes say so.

## A) Over the radio link (msfw)

1. Copy `mstab-X.Y.Z.bin` into the folder **`/FIRMWARE`** on the SD card
   (create it if missing). The release package `transmitter-xx-X.Y.Z.zip`
   already contains it. The file name must start with `mstab` and end with
   `.bin`.
2. Model on the ground, link up, **disarmed, throttle low**, motor
   preferably without propeller.
3. *SYS → Tools → Stab FW update* (`msfw`). Choose the file, **ENTER**. The
   script shows the size and CRC; **ENTER** again starts the update.
4. The firmware jumps into the bootloader (the receiver link stays), the
   flash is erased and the file is sent in 48-byte pieces. 28 kB take about
   1–2 minutes (measured about 420 B/s), depending on the ELRS packet rate and
   telemetry ratio.
5. At the end the bootloader checks the CRC32 of the whole image and starts
   the new firmware. The script shows **Done – Running FW X.Y.Z**.

### Safety

- The firmware refuses to enter the bootloader when **armed**, when the
  **throttle is not low** (≥ 1100 µs) or the motor output is not off.
- During the update all outputs are **without pulses** (the bootloader does not
  drive the servos or the ESC). Never update in the air.
- The first word of the firmware (stack pointer + reset vector) is written
  **only after the CRC of the whole image checks out**. An interrupted update
  never starts a half-written firmware: the board stays in the bootloader.
- If the update is interrupted (EXIT, link loss, low battery of the
  transmitter), simply start `msfw` again: it finds the bootloader and starts
  over. Without a valid firmware the board waits in the bootloader forever.
- With a valid firmware the bootloader returns to it after 60 s without any
  valid frame.

The radio update needs the bootloader **FCBL 1.0.0** or newer (protocol 2,
installed by the `-stlink` image of this project). The protocol is described in
[Bootloader protocol](Bootloader-Protocol).

## B) Over a USB-UART cable (iobl.py)

Needs Python 3 and `pyserial` (`pip install pyserial`).

1. **Disconnect the GPS** (it uses the same UART2).
2. Connect a 3.3 V USB-UART adapter: adapter **GND → G**, **TX → Rx2**,
   **RX → Tx2**. Power the board as usual from the servo rail (not from the
   adapter).
3. Run:

   ```text
   python tools/iobl.py --port COM5 --enter flash mstab-1.0.0.bin --go
   ```

   `--enter` asks the running firmware to jump into the bootloader (CRSF
   command over the same UART). `--go` starts the new firmware afterwards.
   On Linux the port is for example `/dev/ttyUSB0`.

If the firmware does not answer (for example after a failed update), omit
`--enter` and **power-cycle the board** while `iobl.py` is waiting (it keeps
trying for 15 s, `--wait` changes it): after reset the bootloader listens for
300 ms.

Other commands: `info` (bootloader version), `go` (start the firmware).

Without a GPS, UART2 also carries a debug line `[diag]` / `[diag2]` at
115200 Bd five times per second (link state, sensors, attitude, loop time,
altitude…), useful with any serial terminal.

## Downgrade

Older versions can be installed the same way. If the older version uses an
older settings format, it starts with **default settings** (calibrations
included), so calibrate again.
