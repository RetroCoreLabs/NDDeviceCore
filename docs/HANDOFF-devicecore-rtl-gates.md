# HANDOFF - NDDeviceCore vs ND-120 RTL equivalence gates (char + DMA)

**Date:** 2026-07-31
**Scope:** Verifying the portable C99 device cores (`NDDeviceCore`) against the
real ND-120 Verilator RTL, on the C-model bus path.

All paths in this file are relative to the repo root (`nd-120/`). Run the make
targets from `Verilog/`.

---

## TL;DR

The two "next steps" from `Verilog/ND-BUS-DEVICES/portable/docs/rtl-gate-plan.md`
(char-device gate, DMA/block gate) were **already built and committed** - that
plan doc is **STALE** (it opens claiming "NDDeviceCore is not wired into the
harness in any way," which git commits `56512bb` / `e2fae6f` disprove). The only
open question was whether the gates pass today.

**Both pass (verified 2026-07-25):**

| Item | Gate command (run from `Verilog/`) | Verdict |
|---|---|---|
| Char device (line printer) over real bus IOX/IDENT | `make test-democore` | **PASS** |
| DMA/block via `nd_bus_hal` C bus master into real ND-120 RAM | `make test-demodma` | **PASS** |

Neither needed any new code.

---

## What is already built (do NOT rebuild - it exists and is committed)

- `Verilog/simDevices/NDDeviceCoreAdapter.h` (+ `.cpp`) - `class
  NDDeviceCoreAdapter : public NDDevice`, wraps an `nd_device*` 1:1 onto the C++
  `NDDevice` virtuals (Reset/Read/Write/IDENT/Tick). `Tick()` also pumps the
  `nd_char_queue` / `nd_storage` / `nd_dma_engine` seams. Compiled only under
  `-DND120_DEVICECORE`. Registration is pointer-based via the
  `DeviceManager::AddDevice(std::unique_ptr<NDDevice>)` overload at
  `Verilog/simDevices/NDDevices.h:237`.
- `Verilog/simDevices/NDCoreShim.cpp` (+ `.h`) - the `nd_bus_hal` DMA master. A C
  reimplementation of `ND_DMA_MASTER.v` that drives the raw `ND120_TOP` bus ports
  (`BREQ_n`, `BAPR_n_IN`, `BDAP_n_IN`, `BINPUT_n_IN`, `BD_23_0_n_IN`; reads
  `OUTGRANT_n`, `BMEM_n`, `BDRY_n_OUT`, `BD_23_0_n_OUT`) against the real arbiter
  and real RAM - the same way the RP2350 card will over PIO. This is NOT a
  root-RAM backdoor. `ND_DMA_MASTER.v` is not elaborated in a DEVICECORE build
  (its client ports do not exist on `ND120_TOP`), so the C shim replaces it.
- `Verilog/simDevices/NDCoreCharBackend.cpp` - the sim-side `nd_char_dev` capture
  backend (records transmitted bytes / injects received bytes).
- `addDevicesCore()` at `Verilog/simDevices/NDDeviceCoreAdapter.cpp:427` -
  registers `nd_lineprinter` (IOX 0430-0433, ident 003, level 10), then
  `addDemoDmaCore()`, `addFloppyCore()`, `addTapeCore()`. Called once from
  `Verilog/runSim/Run120.cpp:503` (`addDevices();`).

### Makefile gates (flags in `Verilog/runSim/Makefile`)

Default `DEVICECORE ?= 0` links NO C cores. Opt in with flags:
- `DEVICECORE=1` - adds `nd_device.c`, `nd_char.c`, `nd_lineprinter.c`,
  `nd_dma.c`, `nd_storage.c`, trace, plus the adapter and char backend;
  `-DND120_DEVICECORE`.
- `DEVICECORE_DEMODMA=1` - adds `nd_demo_dma.c` (DMA pipe-cleaner at 0500-0507);
  forces `DEVICECORE_BUSMASTER`.
- `DEVICECORE_FLOPPY=1` - adds `nd_floppy_dma.c` + `NDCoreBlockBackend.cpp`;
  forces `DEVICECORE_BUSMASTER`. Hard `$(error)` unless `VERILOG_TAPE=0` (else the
  Verilog floppy ALSO drives 1560-1567 and the two race on every IOX cycle).
- `DEVICECORE_BUSMASTER=1` - pulls in `NDCoreShim.cpp`;
  `-DND120_DEVICECORE_BUSMASTER`.
- `DEVICECORE_TAPE=1` - adds `nd_tape400.c` + `NDCoreTapeBackend.cpp`.

Top-level targets are in `Verilog/Makefile`.

---

## Gate 1 - char device (line printer): PASS

- Target: `test-democore` (`Verilog/Makefile:187`). Build flags:
  `USE_LATCHES=0 VERILOG_TAPE=1 SD_STORAGE=0 DEVICECORE=1
  EXTRA_CFLAGS="-DSCRIPT_INPUT -DSCRIPT_CMD_FBOOT"`.
- Driver: `Verilog/tests/gen_democore_img.py` hand-assembles a floppy image (38
  words) that, once booted, writes control (activate) then per character writes
  IOX +1 and polls +2 bit 3. Text = `NDCORE`.
- Log: `/tmp/nd120_democore.log` (scratch, not in repo). Winning lines:
  ```
  [democore] NDDeviceCore nd_lineprinter registered: IOX 000430-000433 ident 003 level 10
  [democore] ch0 PUT 116 'N' ... 'D' 'C' 'O' 'R' 'E'
  [democore] captured the expected 6 bytes
  [democore] RESULT: PASS
  ```
- Meaning: the real CPU executed real IOX cycles through the real bus RTL into the
  portable `nd_lineprinter` core, and all 6 bytes reached the capture backend.

**Terminal is deliberately NOT registered** - IOX 0300-0307 is the CPU-internal
MOPC console, so registering a terminal there collides with it (see the comment
at `Verilog/simDevices/NDDeviceCoreAdapter.cpp:19-21`). So "terminal + line
printer" from the old plan is line-printer-only by design.

---

## Gate 2 - DMA/block via the C bus master: PASS (pipe-cleaner)

- Target: `test-demodma` (`Verilog/Makefile:284`). Build flags:
  `USE_LATCHES=0 VERILOG_TAPE=0 SD_STORAGE=0 DEVICECORE=1 DEVICECORE_DEMODMA=1`.
- The demo core is the DMA pipe-cleaner: `nd_demo_dma` at IOX 0500-0507 (ident
  077, level 11) - no disk geometry, no BPUN, so the bus master itself is what is
  under test. It writes 4 words to RAM at 010000 with pattern
  `052525 ^ a ^ (a<<7)`, then reads them back and folds a checksum.
- Log: `/tmp/nd120_demodma.log` (scratch, not in repo). Winning lines:
  ```
  [demodma] NDDeviceCore nd_demo_dma registered: IOX 000500-000507 ident 077 level 11
  [binload] RAM check @010000: 042525 042724 042127 042326   (C master wrote real RAM)
  [shim] bus master: 8 cycles, 0 timeouts, 0 IOX collisions, 0 IOX-aborts+retries
  #0502IO/000126                                             (read-back checksum correct)
  DEMO-DMA GATE PASSED
  ```
- Meaning: the C bus master (`NDCoreShim`) wrote and read real ND-120 RAM through
  the real arbiter, driven by real CPU IOX cycles. The correct checksum `000126`
  (not `000000`) also proves the read path samples the data on the right tick, not
  at the BDRY edge.

---

## NOT yet run (parked)

- `make test-floppy-core-boot` (`Verilog/Makefile:419`) and
  `make test-floppy-core-iox` (`Verilog/Makefile:314`) - the real block device
  (`nd_floppy_dma`) on the same C-bus-master path. `test-demodma` proves the
  mechanism; the floppy is the real payload. **Not run yet.**
- SMD has no gate on this path (its C core `nd_smd.c` is not registered in
  `addDevicesCore()`).

### Why parked (as of 2026-07-25)

A concurrent LLM session is CPU-debugging the failing TPE banner bug and owns the
Verilator harness (`Verilog/sim/`, `Verilog/runSim/`, its `nd120_probe.*`, and a
live `word2e` probe process). Do NOT run any Verilator build/sim
(`test-democore`, `test-demodma`, `test-floppy-core-*`, anything touching
`Verilog/runSim/obj_dir`) until that session is done - a concurrent
`make -C runSim clean` + recompile in the same `obj_dir` corrupts their build.

Two standing rules for whoever picks this up:
- Run only ONE Verilator build/sim at a time; serialize, do not fan out parallel
  jobs (concurrent builds corrupt `obj_dir` and exhaust memory - WSL crashed
  mid-build under that pressure).
- Any log/trace file created during Verilog analysis must stay under 1 GB. Bound
  console runs with `ulimit -f 2000000` (= 1 GB, in 512-byte blocks) or
  `head -c`, and window any VCD/FST capture - do not dump a whole run.

---

## Next step when Verilator is free

Run `make test-floppy-core-boot` (and `test-floppy-core-iox`) from `Verilog/` to
confirm the real floppy block device boots through the C bus master, not just the
pipe-cleaner. Each does a full clean Verilator rebuild (about 15 min) then a long
run - background it, keep the log under 1 GB, and grep the log for the verdict.

## Doc debt (do not silently trust)

- `Verilog/ND-BUS-DEVICES/portable/docs/rtl-gate-plan.md` - STALE; its "must be
  built from scratch" premise is false. Everything it plans exists and passes.
  Update or delete.
