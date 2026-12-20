# Module ID

Every board can carry its own number, the **module ID** (1–65534), so that
several boards can be told apart. The ID is readable over CRSF (transmitter,
ESP32 or PC) and over the UART cable. Since firmware **1.1.0**.

## Where it is stored

The ID is kept in the **OTP area** of the STM32G031 (one-time programmable
memory, 1 KB = 128 double words at `0x1FFF7000`). According to the ST
reference manual [RM0444](https://www.st.com/resource/en/reference_manual/rm0444-stm32g0x1-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
(Rev 6, sections 3.3.1 and 3.5.1) the OTP **cannot be erased**, every double
word can be written only once, and the mass erase of a read-protection change
does not touch it. So the ID survives every firmware update, the bootloader,
a reflash with the ST-Link and even other firmware (for example the FC IO
module firmware, which reads the same record).

One record uses one double word: `"MDID"` (`0x4449444D`) and
`id | ~id << 16`. The last valid record counts, so a wrong number can be
corrected – each change uses one more of the 128 double words.

Besides the ID the chip has a factory **96-bit unique ID** (UID at
`0x1FFF7590`), which is shown together with it.

## Reading it

- Transmitter: the parameter **FW** shows `1.1.0 ID2` (no ID → only the version).
- UART debug output: `[diag2] … id=2`.
- PC tool (USB-UART adapter on Tx2/Rx2/G, firmware running, after the GPS
  search ~11 s after power-up):

  ```text
  python tools/modid.py --port COM12 get
  module ID : 2
  chip UID  : 0012003A-4D355012-20383146
  OTP free  : 127 of 128 double words
  ```

## Setting it

Only on the ground (disarmed, throttle low). The write cannot be undone, so
the tool asks for `--yes`:

```text
python tools/modid.py --port COM12 set 2 --yes
```

Keep a list of the numbers you have given out (number → UID), so that no
number is used twice.

## Protocol

CRSF 0x32 frames, Command ID 0xA5, destination 0xC8 (see
[Bootloader protocol](Bootloader-Protocol#commands-of-the-stabilizer-firmware)):

| sub | Request | Reply |
| --- | --- | --- |
| 0x30 | – | 0xB0: status 0, ID (2 B LE, 0 = none), free OTP double words, UID (12 B) |
| 0x31 | ID (2 B LE), `'I'`, `'D'` | 0xB1: status (0 OK, 1 not on the ground, 2 invalid ID, 3 OTP full, 4 write error), then as 0xB0 |
| 0x10 | – | 0x90: … device byte `'S'` (0x53), ID (2 B LE) |
