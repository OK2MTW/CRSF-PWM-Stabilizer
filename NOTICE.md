# Notices

## Copyright and licenses

Copyright (c) 2026 OK2MTW.

| Part | License |
| --- | --- |
| Source code: `firmware/`, `tools/`, transmitter Lua scripts in `transmitter/` | [PolyForm Noncommercial License 1.0.0](LICENSE.md) |
| Bootloader binary `bootloader/fcbl-X.Y.Z.bin`, built from the [FCBL](https://github.com/OK2MTW/FCBL) project by the same author | PolyForm Noncommercial License 1.0.0 |
| Documentation, wiki, drawings and images made for this project: `README.md`, `NOTICE.md`, `docs/`, `wiki/` | [Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International](LICENSE-docs.txt) (CC BY-NC-SA 4.0) |
| Released binaries (`mstab-*.bin`, transmitter packages) | same as the source code they are built from (PolyForm Noncommercial 1.0.0) |

Each source file carries an `SPDX-License-Identifier` line.

**Commercial use is not permitted** without prior written permission of the
author. This includes selling the firmware, selling boards with this firmware
pre-installed, and bundling it with a commercial product or service. Personal,
hobby, educational and research use is free under the licenses above. For a
commercial license, open an issue in this repository.

## No warranty, no liability

This is an experimental hobby project. The software, the documentation and the
wiring drawings are provided **"as is", without any warranty**, to the extent
permitted by law. The author accepts **no liability** for any damage, injury,
loss of a model, or violation of rules caused by using it. The stabilizer has
**not been tested in flight**.

You are responsible for flying safely and legally, for the airworthiness of your
model and for the regulations that apply where you fly.

## Third-party hardware and trademarks

This project is an independent work. It is **not affiliated with, endorsed by or
supported by** Mateksys (Matek Systems), FrSky, ExpressLRS, EdgeTX, Waveshare,
STMicroelectronics or any other company or project named here.

- "Matek", "Mateksys" and "CRSF-PWM-6" are names of Matek Systems. "FrSky",
  "S6R"/"S8R", "Archer" and "SR6"/"SR8" are names of FrSky Electronic Co., Ltd. "ExpressLRS",
  "EdgeTX", "STM32", "ST-Link", "u-blox" and all other names are the property of
  their respective owners. They are used only to describe compatibility.
- This project contains **no code, firmware or files from Matek Systems**. It is
  a completely new firmware written for a board that the user owns.
- Installing it **erases the original Matek firmware and bootloader for good**
  and very likely ends any manufacturer warranty or support for the board. You
  do this at your own risk. Do not contact Matek Systems for support with this
  firmware.
- Product photos of third parties are only linked (with the source named), not
  copied into this repository.

## Third-party software

The firmware is written from scratch without vendor libraries (no HAL, no CMSIS
headers, no C library). The build needs only the free GNU Arm Embedded
toolchain, which is not part of this repository. The binaries link only
`libgcc` from that toolchain, which is covered by the GCC Runtime Library
Exception.

The diagram generator in `tools/diagram/` uses
[playwright-core](https://github.com/microsoft/playwright) (Apache-2.0) as a
development tool; it is installed by `npm install` and not distributed here.
