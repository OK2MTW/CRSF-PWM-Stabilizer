# First flashing with ST-Link

This is done **once per board**. Later updates go over the radio link or a
USB-UART cable ([Firmware updates](Firmware-Updates)).

> **Point of no return.** The Matek firmware is read-protected (RDP level 1).
> Removing the protection performs a mass erase: the **original Matek
> bootloader and firmware are deleted for good**. They cannot be read out
> before (that is what the protection is for), and they are not available for
> download. The board will no longer work as a plain CRSF-to-PWM converter with
> Matek's firmware, and the manufacturer warranty very likely ends. Matek's
> firmware files can be loaded again later through the new bootloader, but
> they switch the read protection on again at their first start.

## You need

- ST-Link V2 (original or clone) and four thin wires,
- [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)
  (free from STMicroelectronics; contains the command-line tool
  `STM32_Programmer_CLI`),
- the file `mstab-X.Y.Z-stlink.bin` from the
  [releases](https://github.com/OK2MTW/CRSF-PWM-Stabilizer/releases)
  (bootloader + firmware in one image),
- a soldering iron with a fine tip (the pads are small).

## 1. Connect

<img src="img/flashing.png" alt="ST-Link on the back side SWD pads" width="760">

| ST-Link | Pad on the back side |
| --- | --- |
| SWCLK | **C** |
| GND | **G** |
| SWDIO | **D** |
| 3.3V | **3** |

- **Bt** and **Rst** stay unconnected.
- Disconnect everything else from the board (receiver, servos, ESC, battery):
  the ST-Link powers the board with 3.3 V.
- Solder short wires to the pads, or press pogo pins against them. Remove the
  wires afterwards.

## 2. Remove the read protection (erases everything)

```text
STM32_Programmer_CLI -c port=SWD freq=950 -ob RDP=0xAA
```

`RDP=0xAA` is level 0 (no protection). The chip erases the whole flash while
changing the option byte. Lower `freq` (for example 480) helps with long wires
or a poor clone.

## 3. Write the image

```text
STM32_Programmer_CLI -c port=SWD freq=950 -w mstab-1.0.0-stlink.bin 0x08000000 -v
```

The image contains the bootloader ([FCBL](https://github.com/OK2MTW/FCBL) 1.0.0) at `0x08000000`, an empty request
page at `0x08002800` and the firmware at `0x08003000`. `-v` verifies the
written data.

The graphical STM32CubeProgrammer works too: *Connect* (SWD), *OB → Read Out
Protection → AA → Apply*, then *Erasing & Programming*, file
`mstab-X.Y.Z-stlink.bin`, start address `0x08000000`, *Verify programming*.

## 4. Power-cycle

Disconnect the ST-Link (remove the power completely) and power the board
normally from the servo rail. After a mass erase, the STM32G0 keeps a flag
saying "flash is empty" until the next power-on reset; a soft reset alone may
start the built-in ROM loader instead of the firmware.

If you cannot power-cycle (for example the board is built in and powered
otherwise), you can clear the flag through the ST-Link instead:

```text
STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -w32 0x40022000 0x00040602 -rst
```

(this writes the flash access control register FLASH_ACR with the EMPTY bit
cleared).

## 5. Check

- The LED gives a **short flash once per second** (waiting for the receiver
  link), or is **solid** once the receiver is connected and bound.
- In the ELRS Lua script (or the `mstab` Tools script) a device
  **CRSF-PWM Stab** appears, *FW* shows `1.0.0`, *Sensors* lists `MPU BARO MAG`
  (depending on the GY-86).

Continue with [Transmitter scripts](Transmitter-Scripts) and
[Setup and calibration](Setup-and-Calibration).

## Troubleshooting the first flashing

| Problem | What to try |
| --- | --- |
| `No STM32 target found` | check C/D/G/3, swap C and D, lower `freq`, make sure nothing else powers the board. |
| `-ob RDP=0xAA` fails | power-cycle the board (ST-Link off and on), lower `freq`, try again. |
| Writing works, nothing happens after power-up | did you write the **-stlink** image at `0x08000000`? The update image `mstab-X.Y.Z.bin` belongs to `0x08003000` and has no bootloader. |
| LED dark | the LED is driven by the firmware; check the power and step 4. |
