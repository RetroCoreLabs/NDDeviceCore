#!/bin/sh
# Layering guard.
#
# The entire architecture rests on one property: a device core has no
# dependencies. If it ever includes pico-sdk, FreeRTOS, Verilator or stdio,
# it stops compiling into both targets, the ND-120 equivalence gate
# (`make test-tape-core`) stops being possible, and the firmware loses its
# only proof of correctness before it touches a real ND-100.
#
# That failure is silent and expensive, so check it cheaply and often.
# Run from the repo root. Wire into CI and into the nd-120 gate.

set -e

ROOT="$(dirname "$0")/.."
FORBIDDEN='#[[:space:]]*include[[:space:]]*[<"](FreeRTOS|task\.h|pico/|hardware/|verilated|V[A-Z]|stdio\.h|stdlib\.h|string\.h)'

echo "== NDDeviceCore layering guard =="

# test/ is exempt: host tests may use stdio to print a verdict, and are never
# compiled into the sim or the firmware.
if grep -rEn "$FORBIDDEN" "$ROOT/src" "$ROOT/include"; then
    echo ""
    echo "LAYERING VIOLATION: a core (or its headers) pulled in a target-specific"
    echo "dependency. src/ and include/ may use stdint.h, stdbool.h and stddef.h"
    echo "only. Move the offending code into the consumer's HAL:"
    echo "  nd-120 sim -> simDevices/NDCoreShim.cpp"
    echo "  NDModulE   -> src/hal/rp2350/"
    echo "LAYERING: FAIL"
    exit 1
fi

echo "LAYERING: PASS"
exit 0
