# Bootloader FCBL 1.0.0 (binary only)

This folder holds only the released binary of the **FCBL** bootloader. It is
not built here. Source, specification and releases live in the FCBL project:
https://github.com/OK2MTW/FCBL (local copy `C:\Dev\FCBL`): `src/bl.c`, `SPEC.md`, `release/`.

| File | Version | Size | SHA256 |
| --- | --- | --- | --- |
| `fcbl-1.0.0.bin` | 1.0.0 (protocol 2) | 3324 B | `98d5e7cb2e87bf31573e9cc34db466de2a59119a993802be2e46531834890b5a` |

The binary goes to flash address `0x08000000` (the build script of this
project puts it in front of the firmware in the `-stlink` image).

Release: https://github.com/OK2MTW/FCBL/releases/tag/v1.0.0

To change the bootloader: edit it in the FCBL project, raise `VERSION`,
`python tools/build.py --release` there, then
`python tools/deploy.py <this project>` - never edit or rebuild it here.

License: PolyForm Noncommercial 1.0.0 (see the FCBL project).
