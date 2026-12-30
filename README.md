# NDDeviceCore

Portable C99 emulation cores for Norsk Data ND-100/ND-110/ND-120 bus devices.

Dependency-free by design: the same source compiles into the ND-120 Verilator
simulation and into RP2350 firmware, so device logic is proven against the real
CPU RTL before it ever touches hardware.

## Why this exists

Emulating an ND bus device on a physical controller card means debugging new
device logic and a new bus interface *simultaneously*, against a real ND-100,
with no visibility. That is a bad place to find out your status register has the
wrong bit layout.

So the device logic lives here instead, written once, and gets compiled into two
very different things:

```
                 ┌───────────────────────────┐
                 │  NDDeviceCore  (this repo)│
                 │  nd_tape400.c  etc.       │
                 │  no deps, no I/O, no RTOS │
                 └────────────┬──────────────┘
                              │  same .c file
              ┌───────────────┴────────────────┐
              ▼                                ▼
   ┌─────────────────────┐          ┌─────────────────────┐
   │ nd-120 Verilator sim│          │ NDModulE firmware   │
   │ real ND-120 CPU RTL │          │ RP2350 on a real    │
   │ make test-tape-core │          │ ND-100 backplane    │
   └─────────────────────┘          └─────────────────────┘
     proves the logic                  runs the proven logic
```

The simulation runs the actual ND-120 CPU RTL booting actual SINTRAN. If a core
boots INSTRUCTION-B there and produces RAM checks byte-identical to the
equivalent Verilog device core, the logic is right. Only then does it get
flashed.

## The rule

> Nothing under `src/` or `include/` may include pico-sdk, FreeRTOS, Verilator,
> or stdio. A core sees `stdint.h`, `stdbool.h`, `stddef.h`, and these headers.

This is not style. It is the property that makes the same `.c` compile into both
targets, which is the only reason the equivalence gate can exist. Break it and
the firmware loses its proof of correctness.

`tools/check-layering.sh` enforces it. Run it in CI and from the nd-120 gate.

## Layout

```
include/nd_device.h    the device contract (C99 vtable)
include/nd_bus_hal.h   what a core may call OUT to (irq, dma, ticks)
include/nd_storage.h   byte/block media backend
include/nd_tape400.h   TAPE-400 public API
src/nd_device.c        shared interrupt bookkeeping
src/nd_tape400.c       papertape reader, device 400 (octal)
test/                  host unit tests against a fake HAL
tools/check-layering.sh
```

A core never learns which consumer it got. Each consumer supplies its own HAL:

| Consumer | HAL lives in |
|---|---|
| nd-120 Verilator sim | `simDevices/NDCoreShim.cpp` |
| NDModulE firmware | `src/hal/rp2350/` |
| these unit tests | `test/test_tape400.c` |

## Build

```sh
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
sh tools/check-layering.sh
```

Consumers do **not** need this CMake file — the nd-120 harness just adds the
`.c` files to its own sources and `-I`s `include/`. That is the point.

## Devices

| Device | Status | IOX | Ident | Level | DMA |
|---|---|---|---|---|---|
| TAPE-400 papertape reader | implemented | 400-403 (thumbwheel 0)<br>404-407 (thumbwheel 1) | 02 / 22 | 12 | no |
| Floppy DMA (3106/3112) | implemented | 1560-1567 | 021 | 11 | yes |
| SMD disk | implemented | 1540-1547 | 017 | 11 | yes |
| Winchester disk (3041/3038) | implemented | 500-507 (thumbwheel 0)<br>510-517 (thumbwheel 1) | 01 / 05 | 11 | yes |
| SCSI (NCR 5386), with discs and a Tandberg TDC 3600 tape drive | implemented | 144300 (thumbwheel 0), +100 for each next | 140440-140443 | 11 | yes |

With `nd_floppy_dma_set_scsi()` the floppy controller is the floppy half of ND's card
with SCSI and floppy (3201) and starts the ND-100 from a SCSI disc (`21560&`): it puts
ND's start program, taken from that card's ROM, into ND memory. The disc has SCSI ID 0.

The tape drive keeps its cartridge as a `.tap` image, the format of the SIMH
emulator. The discs' blocks are 1024 bytes, as SINTRAN has them.

## Consumers

- **[NDModulE](https://github.com/RetroCoreLabs/LOKI)** — the RP2350
  controller card: firmware, KiCad hardware, design docs. Submodules this repo.
- **[nd-120](https://github.com/RetroCoreLabs/nd-120)** — ND-120 CPU in Verilog.
  Submodules this repo at `Verilog/ND-BUS-DEVICES/portable` and gates it with
  `make test-tape-core`.

## Fidelity notes

The cores are ported from, and gated against, two references that were written
to match each other:

- `simDevices/NDDevices.cpp` — `class PaperTape` (C++ model)
- `ND-BUS-DEVICES/TAPE-400/circuit/ND_TAPE_400.v` (RTL)

Where they disagree, the divergence is documented in the source rather than
silently resolved. Two known cases in TAPE-400:

1. **Device clear rewinds the tape.** The RTL pulses `source_rewind`; the C++
   model has a comment saying it should and never does. Followed the RTL.
2. **End of tape.** Both references mask the fetch (`getc(f) & 0377`), turning
   EOF's `-1` into `0377` and making their own EOF branch dead code — the C++
   model would hand the CPU an endless stream of `0377`. `nd_storage` reports
   EOF honestly and the core drops RFT instead. Neither reference reaches this
   path, and the gate does not exercise it (INSTRUCTION-B.BPUN is fully
   consumed before EOF), which is how the bug survived.

## Licence

MIT — see [LICENSE](LICENSE).
