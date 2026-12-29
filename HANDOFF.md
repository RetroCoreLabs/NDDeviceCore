# NDDeviceCore / NDModulE — Session Handoff (2026-07-17)

Portable C99 emulation cores for Norsk Data ND-100/110/120 bus devices. The **same `.c`
runs in three harnesses** — host unit tests, the ND-120 Verilator RTL gate, and RP2350
firmware — because every core only talks to a few dependency-free seams. This is the
whole point: prove device logic against the real CPU RTL before it touches hardware.

Repos:
- `E:\Dev\Ronny\NDDeviceCore` — portable cores (this repo). Pushed to `github.com/HackerCorpLabs/NDDeviceCore` (main).
- `E:\Dev\Ronny\NDModulE` — the RP2350 card (firmware + KiCad + docs). Pushed to `HackerCorpLabs/NDModulE`.
- `Verilog` — the ND-120 RTL + Verilator gate (Ronny's active repo — CPU-boot work in progress; DO NOT touch its working tree).

## Oracle & references (never invent register semantics)
- **AUTHORITATIVE oracle = the C# RetroCore** `$ND_REPOS/RetroCore/Emulated.HW/ND/CPU/NDBUS/*.cs`. Where refs disagree, C# wins; mark `DIVERGENCE:` in code.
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

## Open items (known not done - each one stays here until it is fixed)

### Winchester (`src/nd_winchester.c`, ND-11.015.01; nd100x `device_winchester.c`)
- **WD-T1 Drive timing is not modelled.** nd100x keeps an operation active for the drive's real time (Micropolis 1320 figures: seek curve 6/28/62 ms, 3600 rpm, one sector time per sector; nd100x BUGS.md W9). Here an operation ends when its data has moved and at least `ND_WD_END_DELAY_TICKS` (10, nd100x's `IODELAY_HDD`) device ticks have passed since the activate. The time base this waited for is there now (`nd_bus_hal.ticks`, one tick per ND-100 instruction, 527.5 to the ms); `nd_smd.c` uses it (`smd_drive_ticks`), and the same is to be done here.
- **WD-T2 The table of formatted address fields is fixed size.** `ND_WD_MAX_FORMATTED_TRACKS` (16) tracks per unit can hold non-natural fields written by M5; nd100x grows its table without limit. A format that does not fit is not kept: `ND_TRACE_WD_FORMAT_FULL` is emitted and the track reads as natural. The fields also live in memory only, as in nd100x (BUGS.md W2).
- **WD-T3 Activation while an operation is still running.** nd100x runs every GO in full and queues one completion each. Here a GO while a DMA or storage request is in flight resubmits a request the engine still owns (the engine refuses it and the phase machine stops), and a GO during the end delay replaces the pending end. What the card does is not in the manual.
- **WD-T4 A control word without activate sets status bit 3 even while active.** Ported as nd100x does it, so status can read active (b2) and finished (b3) together. ND_WINCHESTER.v in nd-120 sets b3 only when idle, arguing from a silicon trace that no real card reports both. Not settled.
- **WD-T5 Status bit 12 on the 3038 (8 inch) card** comes from a latch whose source is not traced (ND-11.015.01 sec 7.4, PDF page 32; nd100x BUGS.md W10), so it stays 0 there. The 3041 reads the drive's Track 000 line (TR00), as nd100x does.
- **WD-T6 Over/underrun (status bit 11)** can only come from a failed memory cycle, never from the FIFO (nd100x BUGS.md W1): data is not moved at the drive's rate. As in nd100x, only a failed memory READ (M1, M3, test M1/M3, M5) sets it; a failed memory write (M0, test-mode M0) is not reported, the word is lost and the transfer runs on (nd100x never checks dev_dma_write; suspected nd100x bug, sec 3.5 bit 11).

### SMD (`src/nd_smd.c`, ND-11.020.01; nd100x `device_smd.c`, `disk_smd.c`)
- **SMD-T1 Drive timing: what is left.** Seeks, the wait for the sector and the sectors themselves take the drive's time (CDC 976x: 6 / 30 / 55 ms, 3600 rpm; as nd100x), counted in ND-100 instructions, 527.5 to the ms. Open: every drive type gets the CDC 976x figures; the data moves at once and only the END waits, so a program that watches the address or word count sees it jump; test mode transfers keep `ND_SMD_END_DELAY_TICKS` (10), as the manual gives no time for them.
- **SMD-T2 The table of formatted address fields is fixed size.** `ND_SMD_MAX_FORMATTED_TRACKS` (16) tracks, all units together, can hold non-natural fields written by M5; nd100x grows its table without limit. A format that does not fit is not kept: `ND_TRACE_SMD_FORMAT_FULL` is emitted and the track reads as natural. The fields live in memory only, as in nd100x (BUGS.md S4). ECC control bits 3-6 (sector formats, "only the first address checked" / "all address fields checked") are not modelled.
- **SMD-T14 The start of a data transfer (M0-M3) is spread over ticks**, not done in the IOX as in nd100x: layout, check, address fields (one sector a tick, only with a reformatted track), run. An address error or a write to a protected pack therefore ends the transfer some ticks after the IOX. Everything else still ends in the IOX. Reason: the ND-100 waits 8 us for a bus answer.
- **SMD-T3 Activation or device clear while an operation is still running.** A device clear stops the controller (active drops) but a DMA or storage request in flight, a pending end or an M6 search runs on and ends the operation later, as nd100x's queued completions do. A new GO in that window resubmits a request the engine may still own. What the card does is not in the manual.
- **SMD-T4 ECC control is loaded by one write here and in nd100x** (ND-11.020.01 sec 2.8 gives the two-write rule for the word count only); ND_SMD.v in nd-120 still takes two writes (`s_wc_eccw_ff`). An RTL gate run that loads ECC control will disagree until the two are settled.
- **SMD-T5 Status bit 4** is the OR of bits 5-10 and the seek error, as in nd100x. Sec 3.7.1 says "inclusive OR of status bits 5,6,7,8,9,10,11,12, and 13"; bits 11, 12 and 13 are left out, as nd100x leaves them out. Not settled.
- **SMD-T6 A failed memory cycle** does what nd100x does: a failed memory write (M0, test-mode M0) is ignored and the transfer runs on; a failed read in M1 ends with abnormal completion (b12) only; in M3 it is a compare error with b12; in M5 the word is taken as 0. Status bit 11 ("FIFO over/underrun or ND-100 Bus error", sec 2.5) is never set (suspected nd100x bug). One part cannot be matched: nd100x writes the disk only after the whole M1 transfer has come from memory, so a failure there writes nothing; here the blocks before the failing one are already on the disk. Over/underrun from the FIFO can never happen (nd100x BUGS.md S1): data is not moved at the drive's rate.
- **SMD-T7 The block address registers do not move.** Sec 2.7: "these registers will always show the last transferred sector address. If any error occurs during the transfer, the controller will stop, and the Block Address Register will show in which sector the error occurred." Neither nd100x nor this core does that.
- **SMD-T8 ECC.** M8 (Run ECC) ends at once with no computation; the ECC count, ECC pattern and seek-condition bits 13-15 (ECC correctable, ECC parity error, address field) are never set by a data error. M2 does not check any CRC. The long-mode ECC words are a plain division by G(X) of sec 3.4.1, not verified against the circuit of Fig. 5 (nd100x BUGS.md S2); a long write drops the 4 extra words (S3); a write that ends inside a sector writes zero for the rest of it (S5).
- **SMD-T9 M6 after M7.** As in nd100x, a return to zero counts as a seek given but raises no seek-complete pulse, so an M6 after an M7 alone times out. nd100x inferred the "no pulse" half from DISC-TEMA section 7; the manual does not state the RTZ case.
- **SMD-T10 Media fault status.** A failed read or write of the image ends with abnormal completion (b12) only, as nd100x shows it: its handle_error sets b13 in a copy of the status that its status read then overwrites from the unit, so b12 is the only bit left (suspected nd100x bug). Sec 2.5 / 3.7.2 give no abnormal end without one of SB13, SB8, SB7, SB6 or SB5.
- **SMD-T13 Undefined opcodes 10-15** (sec 2.6) do nothing and never end, as nd100x execute_go ("default: break"): the controller stays active with no interrupt until a device clear, so a guest that waits on one hangs (suspected nd100x bug).
- **SMD-T11 Geometry by image size** follows nd100x `smd_disk_type_for_size`, including its old size windows (more than 16 MiB up to 32 MiB is the 150 MB layout; 0x33900000 bytes or more is the 825 MB XMD), which come from nd100x's history, not from a manual. nd100x picks the Eagle and the XMD only by name, through its `formatN` configuration key (the XMD also through the 0x33900000 window, larger than an XMD image); this core has no configuration, so an Eagle-sized image gets DT288 and an XMD-sized one DT450, as in nd100x by size.
- **SMD-T12 Marginal recovery cycle** (control word bit 10, sec 2.6) is latched and drives only the maintenance count of +1 with CWR set; the servo offset and strobe cycling is not modelled.

### Floppy (`src/nd_floppy_dma.c`, ND-11.021.1; the card's Z80 ROM 34300G; nd100x `device_floppy_dma.c`)
- **FLP-T1** An image file has no place for deleted records, bad sectors (tests 16-18) and a track formatted
  by itself in another format. They are kept in memory (`marks`, 16 of them, and `track_format`) and are gone
  after a power-off; `nd_floppy_dma_new_diskette()` forgets them. A 17th mark is dropped with the trace
  FLP-MARK-FULL.
- **FLP-T2** Format floppy in another format than the image's ends with error 11: the format is known by the
  image's size, so the diskette would be another one after a power-off. Needs a storage seam that can make the
  image longer or shorter, and more sizes in `media_format()`.
- **FLP-T3** No time is modelled but test 1's: a command is done as fast as the disc answers. The real drive
  steps and turns.
- **FLP-T4** The streamer (control word bit 5) is not there: a command to it does nothing, and nothing tells.
- **FLP-T5** Control word bit 13 (read again and compare after a write) is not looked at.
- **FLP-T6** A test (control word bit 3) needs bit 8 as well here, as in nd100x; the manual's table 1 has "X" for
  bit 8. Test 15 cannot run a program: there is no Z80.

## Memory index (cross-session, `.claude/.../memory/`)
- `nddevicecore-oracle.md` — the oracle + full build state + device table
- `terminal-connect-plan.md` — terminal/serial + connect UX + ESP32 + pin budget + /BINT
- `ndhdlc-port-scope.md` — HDLC difficulty/scope
- `ndfs-dos-mode-backlog.md` — NDFS browser feasibility
- `reuse-never-duplicate.md` — reuse over duplicate; read the source, never assume
