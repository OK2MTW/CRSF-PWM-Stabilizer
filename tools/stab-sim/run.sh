#!/bin/sh
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Builds and runs the flight scenarios (gcc / g++). Arguments: [scenario] [--gain 40] [--scale 1.015]
cd "$(dirname "$0")/../.." || exit 1
T="${TMPDIR:-/tmp}"
gcc -O2 -c -o "$T/lt_att.o" firmware/attitude.c && gcc -O2 -c -o "$T/lt_stab.o" firmware/stab.c &&
g++ -O2 -std=gnu++17 -o "$T/litesim.exe" tools/stab-sim/sim.cpp "$T/lt_att.o" "$T/lt_stab.o" && "$T/litesim.exe" "$@"
