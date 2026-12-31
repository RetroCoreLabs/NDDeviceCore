# NDDeviceCore

[![build](https://github.com/RetroCoreLabs/NDDeviceCore/actions/workflows/build.yml/badge.svg)](https://github.com/RetroCoreLabs/NDDeviceCore/actions/workflows/build.yml)
[![docs](https://github.com/RetroCoreLabs/NDDeviceCore/actions/workflows/docs.yml/badge.svg)](https://retrocorelabs.github.io/NDDeviceCore/)
[![licence](https://img.shields.io/github/license/RetroCoreLabs/NDDeviceCore)](LICENSE)
![C99](https://img.shields.io/badge/C-99-blue)

**NDDeviceCore is a small C library that emulates the discs, tapes, terminals and other input/output cards of the
Norsk Data ND-100 minicomputers, for use in simulators and in new hardware.**

[Why it exists](#why-it-exists) · [What you can use it for](#what-you-can-use-it-for) · [Devices](#the-devices) · [Status](#status) · [Quick start](#quick-start) · [Building](#building-from-source) · [About the ND-100](#about-the-nd-100) · [Documentation](#documentation)

New here? [Get started](docs/get-started.md) builds the library and runs an example in three commands. The guides and the
reference for every call are on the [documentation site](https://retrocorelabs.github.io/NDDeviceCore/); the source and the
issues are on [GitHub](https://github.com/RetroCoreLabs/NDDeviceCore). There is no release to download yet: you
build the source into your own program.

```c
nd_tape400_init(&reader, 0, &hal, NULL, &tape);   /* a paper tape reader at IOX 400 */

dev->vt->write(dev, 0403, 04);                    /* the ND-100 asks for the next character */
dev->vt->tick(dev);
if (dev->vt->read(dev, 0402) & 010)               /* ready? */
    putchar(dev->vt->read(dev, 0400));            /* the character */
```

## How this code was written

Most of the code in this repository was written by Ronny Hansen and improved with the help of AI.
He directs the work, tests it against real hardware and emulators, and is responsible for
what is in the repository. We say so plainly so you know what you are using.

## Why it exists

A new controller card for a computer from 1979 has two new things in it: the electronics that talk to the bus, and
the logic of the disc controller it pretends to be. If both are tried for the first time inside the real machine, there
is no way to see which of them is wrong.

So the logic of the devices is here, by itself. The same `.c` files are built into a simulation of the
ND-120, where they answer the real processor design and every signal can be seen, and into the card.

```mermaid
flowchart TD
    CORE["NDDeviceCore<br/>the logic of the devices, C99"]:::core
    SIM["nd-120<br/>the ND-120 processor in a simulator"]:::person
    CARD["LOKI<br/>a card for a real ND-100"]:::media
    OWN["Your program"]:::person

    CORE -->|"same .c files"| SIM
    CORE -->|"same .c files"| CARD
    CORE -->|"same .c files"| OWN

    classDef core fill:#006978,stroke:#80DEEA,color:#fff
    classDef person fill:#1565C0,stroke:#90CAF9,color:#fff
    classDef media fill:#7B1FA2,stroke:#CE93D8,color:#fff
```

This works because the library needs nothing: no operating system, no C library, no memory allocation, no threads.

## What you can use it for

- **Give an emulator ND-100 devices** - discs, diskettes, SCSI, terminals, a printer and an HDLC line behind one
  simple interface.
- **Build a card for a real ND-100** - no call waits, so the bus can be answered in time from a microcontroller.
- **Test ND-100 hardware designs** - connect the devices to a processor design in a simulator.
- **Read how the cards work** - the registers are described at the top of each file, with the manual they come from.

## The devices

Addresses and ident codes are octal, for the first setting of the card's switch. The other settings are in
[The devices](docs/devices.md).

| Device | Emulates | IOX | Ident | Level | DMA |
|---|---|---|---|---|---|
| Paper tape reader | TAPE-400 | 400-403 | 2 | 12 | no |
| Terminal | one asynchronous line, 52 to choose from | 300-307 | 1 | 12 in, 10 out | no |
| Line printer | parallel printer interface | 430-433 | 3 | 10 | no |
| Floppy | ND 3112 | 1560-1567 | 21 | 11 | yes |
| SMD disc | ND 3043/3044 and the older ECC card | 1540-1547 | 17 | 11 | yes |
| Winchester disc | ND 3041 and 3038 | 500-507 | 1 | 11 | yes |
| SCSI | ND 3201, 3204 and 3207, with discs and a Tandberg TDC 3600 tape drive | from 144300 | 140440 | 11 | yes |
| HDLC line | ND's HDLC card with DMA | 1640-1657 | 150 | 12 out, 13 in | yes |
| Memory card | memory with error correction | 100115 | - | - | no |

With the right setting the ND-100 can be started from the paper tape, a diskette or a SCSI disc.

## Status

- No version has been tagged. Use the newest commit on `main`.
- 21 tests run on every change, on Linux with GCC and Clang, on Windows, and once more with the checks for memory faults
  and undefined behaviour switched on.
- In the nd-120 simulator the ND-120 processor starts test programs from the paper tape reader and from a diskette
  through this library.
- It has not been used on the bus of a real ND-100 yet.

## Prerequisites

| # | Requirement | Needed for | How to check |
|---|---|---|---|
| 1 | A C99 compiler: GCC or Clang | everything | `gcc --version` |
| 2 | CMake 3.13 or newer | the library as a CMake target, and the tests | `cmake --version` |

## Quick start

```sh
git clone https://github.com/RetroCoreLabs/NDDeviceCore.git
cd NDDeviceCore
cmake -S . -B build
cmake --build build
./build/read_a_tape
```

It prints `HELLO FROM THE TAPE`. What happens there, and how to connect a disc, is in
[Get started](docs/get-started.md).

## Building from source

Quick start builds everything. To run the tests:

```sh
ctest --test-dir build --output-on-failure
sh tools/check-layering.sh
```

`-DNDDEVICECORE_BUILD_TESTS=OFF` leaves out the tests and the example. Your project does not need CMake: compile the
files in `src/` with `include/` in the include path. A warning is an error in this library.

| Folder | What is in it |
|---|---|
| `include/` | the interface: one header for each device and each queue |
| `src/` | the code |
| `examples/` | a small program |
| `test/` | the tests |

## Current limitations

- **Image files hold data only.** Bad sectors, deleted records and special address fields that a program writes when it
  formats a disc are kept in memory and are gone after a power-off.
- **HDLC works with DMA only**, as SINTRAN III uses it. Programs that move one byte at a time do not work.
- **The streamer tape of the floppy card is not there.** The SCSI tape drive is.

The whole list is in [What the devices do not do](docs/limitations.md).

## About the ND-100

The ND-100 is a 16-bit minicomputer from the Norwegian company Norsk Data, introduced in 1979 and followed by the ND-110
and the ND-120. It ran the operating system SINTRAN III. Its discs, diskette drives, terminals and lines were each served by a
card on a common bus, and an ND-100 program talks to a card with the instruction IOX. This library is those cards.
More about the machine is on [NDWiki](https://www.ndwiki.org/wiki/ND-100).

## Documentation

- [Get started](docs/get-started.md) - build it, run the example, put it in your own program
- [How it works](docs/how-it-works.md) - the interface, the queues, and what may be called from which thread
- [The devices](docs/devices.md) - addresses, ident codes and image formats
- [What the devices do not do](docs/limitations.md) - the known differences from the real cards
- [How an ND-100 starts from a diskette](docs/floppy-autoload-microcode-contract.md), and [a recorded start](docs/floppy-1560-boot-trace.md)
- [The HDLC card without the COM5025 chip](docs/hdlc-signals.md)
- [Reference](https://retrocorelabs.github.io/NDDeviceCore/reference/) - every header, type and function

## Origins

Most devices were ported from [nd100x](https://github.com/RetroCoreLabs/nd100x), an ND-100 emulator in C, and compared
with Norsk Data's manuals. The two projects that use the library are
[LOKI](https://github.com/RetroCoreLabs/LOKI), the controller card, and
[nd-120](https://github.com/RetroCoreLabs/nd-120), the ND-120 processor in Verilog.

## Contributing

See [CONTRIBUTING.md](.github/CONTRIBUTING.md). Security problems go through [SECURITY.md](.github/SECURITY.md), never a
public issue.

## Licence

MIT. See [LICENSE](LICENSE).
