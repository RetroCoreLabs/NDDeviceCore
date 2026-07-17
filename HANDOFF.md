# NDDeviceCore / NDModulE — Session Handoff (2026-07-17)

Portable C99 emulation cores for Norsk Data ND-100/110/120 bus devices. The **same `.c`
runs in three harnesses** — host unit tests, the ND-120 Verilator RTL gate, and RP2350
firmware — because every core only talks to a few dependency-free seams. This is the
whole point: prove device logic against the real CPU RTL before it touches hardware.

Repos:
- `E:\Dev\Ronny\NDDeviceCore` — portable cores (this repo). Pushed to `github.com/HackerCorpLabs/NDDeviceCore` (main).
- `E:\Dev\Ronny\NDModulE` — the RP2350 card (firmware + KiCad + docs). Pushed to `HackerCorpLabs/NDModulE`.
- `E:\Dev\Repos\Ronny\nd-120\Verilog` — the ND-120 RTL + Verilator gate (Ronny's active repo — CPU-boot work in progress; DO NOT touch its working tree).

## Oracle & references (never invent register semantics)
- **AUTHORITATIVE oracle = the C# RetroCore** `E:\Dev\Repos\Ronny\RetroCore\Emulated.HW\ND\CPU\NDBUS\*.cs`. Where refs disagree, C# wins; mark `DIVERGENCE:` in code.
- Cross-check = the C emulator `~/repos/nd100x/src/devices/` (WSL). It is a derivative, not authoritative.

## Architecture (settled)
Three async seams, all identical FIFO / one-in-flight / submit→completion shape:
- **`nd_dma_engine`** (nd_dma.h/.c) — the ONE arbitrated bus master (real ND BREQ/INGRANT). Devices submit `nd_dma_request` (buffer↔ND memory) and are messaged on completion. Drives the non-blocking `nd_bus_hal` dma_start/poll.
- **`nd_storage_queue`** (nd_storage.h/.c) — async BLOCK storage for disks (unit + byte-position). Backend = SD/FatFs on core 0.
- **`nd_char_queue`** (nd_char.h/.c) — CHARACTER devices (papertape/terminal/serial/printer): per-channel GET/PUT + rx_ready (live push) + reset (rewind). Backing hidden.
- **`nd_device`** (nd_device.h/.c) — the vtable (reset/tick/read/write/ident) + interrupt helpers incl. `nd_device_set_interrupt_level(d,active,level)` for multi-level devices.

**Deployment split (RP2350):** device drivers + all engines run on **core 1** (bare metal, PIO + bus signals); FAT/SD + USB console + UI on **core 0** (FreeRTOS); synced by messages + one static 2048 B block buffer per driver. In host tests / Verilator there is NO core split — backends complete on the same tick, so the identical driver code runs unchanged.

**Driver pattern (proven 3×):** a device is a PURE PHASE MACHINE — exactly ONE request outstanding, each phase submitted from the prior completion callback, `tick()` just returns interrupt_bits. NO malloc, NO stdio, NO blocking. Dependency-free includes only (`<stdint/stdbool/stddef.h>` + own headers). Rich comments kept.

## DONE — all committed & pushed, host-tested under -Wall -Wextra -Wpedantic -Werror
| Component | File(s) | Test checks | Commit |
|---|---|---|---|
| DMA engine | nd_dma.* | 35 | 71a4fb2 |
| Block storage queue | nd_storage.* | 25 | 8a5b555 |
| Character seam | nd_char.* | 30 | 71d8ab5 |
| Floppy-DMA (3112) | nd_floppy_dma.* | 56 | 55d9a19 |
| SMD disc (15MHz) | nd_smd.* | 73 | 628a97b |
| Terminal (nd_char) | nd_terminal.* | 79 | e370839 |
| (pre-existing) tape400 / demo | | 39 / 34 | |

**8/8 ctest suites green.** Build+test: `wsl.exe -e bash -lc 'cd /mnt/e/Dev/Ronny/NDDeviceCore && cmake -S . -B build-wsl && cmake --build build-wsl && cd build-wsl && ctest'`.
NB: **verilator/cmake work under WSL2 only** here (Git Bash's verilator is broken — Perl Pod::Usage error).

## Interrupt levels (all four ND levels 10-13 in use)
Floppy/SMD=11 · Terminal=10(TX)+12(RX) · HDLC(later)=12(TX)+13(RX). Terminal proved the dual-level path; HDLC reuses it. All via the `interrupt_bits` bitmask + `set_interrupt_level`.

## Key decisions
- **DMA is device-facing blocking in the oracle, but our engine is non-blocking**; drivers use a phase machine over the engine instead (never block core 1 / Verilator eval).
- **No malloc anywhere**; one static 1024-word (2048 B = ND page = DMA cap) block buffer per driver; larger transfers chunk block-by-block.
- **ESP32, NOT Pi Zero**, on the companion SPI0 slot (GPIO4-7 + GPIO0/1) — cheaper/easier, zero ND-bus pin cost. It's ESP32 OR Pi Zero, not both.
- **All four /BINT pins kept** (GPIO2/3/39/40) — every level is used; do NOT trim.
- Board is **RP2350B, 48 GPIO, all allocated, no spares** (36 ND-bus + 6 module + 6 companion). Stepping A2 => E9 erratum present: keep input pins pull-UP, never pull-down; change fail-safe pull-downs 10k→≤4.7k before schematic capture.

## NEXT (prioritized)
1. **Serial / line-printer char devices** — quick `nd_char` siblings of the terminal.
2. **Migrate tape400 onto nd_char** (currently on the legacy streaming nd_storage struct) — needs the RTL gate to re-verify, so gated on #4.
3. **HDLC** (ND-720/723) — the HARDEST device (~3× SMD, multi-week): DCB-chain scatter-gather DMA (2 concurrent TX+RX channels) needs a layer ON TOP of nd_dma_engine; COM5025 minimised to a frame shuttle; NEW frame-oriented transport seam (not nd_char). Levels 12+13. See memory `ndhdlc-port-scope`.
4. **nd-120 RTL gate (`make test-democore` / per-device)** — ON HOLD while Ronny fixes ND-120 CPU boot. The shim drives `top->DMA_*` directly; IOX/IDENT via the existing NDBus.cpp deviceManager path. This is the authoritative equivalence gate — the whole point.
5. **RP2350 firmware** (NDModulE): rig-tang HAL, core-0/core-1 bring-up, ESP32 SPI transport backend, `connect <n>` terminal UX (configurable Ctrl-C/Ctrl-] escape).

## Backlog (scoped, later)
- **NDFS browser** in the Pico `dos` mode (`E:\Dev\Ronny\norskdata-ndfs`): file-IO port is trivial (lib does zero file IO), but it's load-whole-image-into-RAM → large SMD images need a paged-cache retrofit. Memory `ndfs-dos-mode-backlog`.
- **ESP32 WiFi/telnet bridge** over SPI: mux N terminal + HDLC channels; ESP32 = TCP/telnet front-end, Pico = the devices. Memory `terminal-connect-plan`.

## Memory index (cross-session, `.claude/.../memory/`)
- `nddevicecore-oracle.md` — the oracle + full build state + device table
- `terminal-connect-plan.md` — terminal/serial + connect UX + ESP32 + pin budget + /BINT
- `ndhdlc-port-scope.md` — HDLC difficulty/scope
- `ndfs-dos-mode-backlog.md` — NDFS browser feasibility
- `reuse-never-duplicate.md` — reuse over duplicate; read the source, never assume
