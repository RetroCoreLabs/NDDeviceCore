# NDDeviceCore ⇄ ND-120 Verilator RTL Equivalence Gate — Scoping

**Status: SCOPING (read-only survey, 2026-07-18). Nothing in the nd-120 tree was modified.**
Sources surveyed: `E:\Dev\Repos\Ronny\nd-120\Verilog\simDevices\{NDBus.cpp,NDBus.h,NDDevices.h}`,
`runSim\Makefile`, `runSim\Run120.cpp` (referenced), `ND-BUS-DEVICES\` tree.

---

## The single most important finding

**NDDeviceCore is not wired into the nd-120 harness in any way today.** A tree-wide grep for
`NDDeviceCore`, `nd_terminal`, `nd_char`, `democore`, `test-democore` returns **zero** hits in
any C/C++/Makefile. The gate described in the handoff (item #4) is a **plan, not existing code** —
it must be built from scratch. (Confirmed, not assumed.)

What the harness *does* have is its **own, separate** C++ device stack:
- `simDevices/NDDevices.h/.cpp` — a `DeviceManager` + abstract `NDDevice` base class, with
  concrete C++ `PaperTape` and `FloppyPIO` re-implementations (NOT our portable cores).
- A parallel **Verilog-device** path (`ND120_VERILOG_DEVICES`) where tape/floppy/SMD are real RTL
  cores inside `ND120_TOP`, fed by C++ backend shims (`process_verilog_tape/floppy/smd` in
  `NDBus.cpp`) and/or the SD-FAT RTL.

So the gate is a **new bridge**, sitting beside the existing C++ device stack.

---

## How the bus path already works (this is what we bridge onto)

`NDBus.cpp :: proccess_bif_signal(top)` runs every half-clock and drives **all** device I/O
through one `DeviceManager deviceManager` instance:

| Bus event (edge on `ND120_TOP` signal) | Call into deviceManager |
|---|---|
| `BAPR_n` ↓ (address strobe) | `Claims(addr&~1) || Claims(addr\|1)` → `bus_claimed` |
| `BIOXE_n` ↓, WRITE + claimed | `Write(addr, data)`; assert `BDRY_n_IN=0` |
| `BINACK_n` ↓, READ + claimed | `Read(addr)` → drive `BD_23_0_n_IN` |
| `OUTIDENT_n` ↓ | map `bus_address` → level (004→10, 011→11, 022→12, 043→13); `IDENT(level)` |
| every call | `interruptBits = Tick()` → `BINT10..13_n = bit ? 0 : 1` (active-low) |

Two correctness notes already baked into the harness (keep them in mind):
- `NDBUS_ASSERT_C_INTERRUPTS 1` (NDBus.h) — without it BINT10..13 are stuck deasserted and C
  devices are poll-only. It's on. Good.
- The `Claims()` guard exists because answering unclaimed reads with 0 + instant BDRY **races and
  beats** the Verilog devices on the same bus (found by the tape-400 gate). Our bridge must only
  claim addresses it truly owns.

### `NDDevice` (C++ base) ⇄ `nd_device_vt` (our C vtable) — a 1:1 map

| C++ `NDDevice` virtual | our `nd_device_vt` | notes |
|---|---|---|
| `Reset()` | `vt->reset(self)` | |
| `uint16_t Tick()` → interruptBits | `vt->tick(self)` → interrupt_bits | identical return contract |
| `uint16_t Read(addr)` | `vt->read(self, addr)` | absolute IOX address |
| `void Write(addr,val)` | `vt->write(self, addr, val)` | |
| `uint16_t IDENT(level)` | `vt->ident(self, level)` | 0 = not mine, pass daisy-chain |
| `IsInAddress(addr)` | `nd_device_claims(d, addr)` | `start/end_address` |
| `RegisterAddress(addr)` | `nd_device_register(d, addr)` | |

The mapping is close to exact — the whole port was designed against this shape.

---

## The bridge: one C++ adapter (`NDDeviceCoreAdapter : public NDDevice`)

A single thin adapter wraps any `nd_device*` and forwards the five virtuals to the vtable:

```cpp
class NDDeviceCoreAdapter : public NDDevice {
    nd_device*      dev_;     // borrowed; owned by the concrete core instance
    nd_char_queue*  chan_;    // non-null only for character devices
public:
    NDDeviceCoreAdapter(nd_device* d, nd_char_queue* chan /*=nullptr*/)
        : NDDevice(0), dev_(d), chan_(chan) {
        startAddress = d->start_address;   // expose to IsInAddress()
        endAddress   = d->end_address;
    }
    void     Reset()                    override { dev_->vt->reset(dev_); }
    uint16_t Read (uint32_t a)          override { return dev_->vt->read (dev_, a); }
    void     Write(uint32_t a,uint16_t v)override{        dev_->vt->write(dev_, a, v); }
    uint16_t IDENT(uint16_t lvl)        override { return dev_->vt->ident(dev_, lvl); }
    uint16_t Tick()                     override {
        if (chan_) nd_char_queue_tick(chan_);   // pump the char backend each cycle
        return dev_->vt->tick(dev_);
    }
};
```

`DeviceManager::AddDevice` currently takes a `DeviceType` enum + thumbwheel and calls a private
`CreateDevice`. Cleanest non-invasive extension: add an `AddDevice(std::unique_ptr<NDDevice>)`
overload (or a friend registrar) so the harness can push adapter instances without teaching the
enum about NDDeviceCore. That is the **only** change to the existing device stack.

---

## Two independent readiness axes (why char devices gate FIRST)

### Axis A — character devices (terminal, **line printer**): ready with almost no new infra
They need only: the adapter above + a sim-side `nd_char_dev` capture/loopback backend (≈ the
`fake_backend` already written in `test/test_lineprinter.c` / `test_terminal.c`, minus the test
asserts). **No DMA. No memory backdoor.** The IOX/IDENT/BINT path they ride already works today
(PaperTape/FloppyPIO prove it). This is the fast path.

### Axis B — DMA/block devices (floppy, SMD): needs a memory-backdoor HAL
Our block cores drive `nd_dma_engine`, which calls `hal->dma_start/dma_poll` (see `nd_bus_hal.h`).
To gate them we must implement an `nd_bus_hal` that moves words **into ND-120 RAM** — reachable via
`VND120_TOP___024root` (the harness already pokes RAM directly for the SD/tape/floppy backends).
This is the piece coupled to the "DMA-master shim" and to CPU-boot progress. Slower path; do it
after Axis A proves the bridge.

---

## Build wiring (runSim/Makefile)

`CPP_SOURCES = Run120.cpp ../simDevices/NDDevices.cpp ../simDevices/NDBus.cpp`. To add the gate:
1. Add the NDDeviceCore `.c` cores + the new `NDDeviceCoreAdapter.cpp` + a small
   `addDevicesCore()` to `CPP_SOURCES` (or build NDDeviceCore as a static lib and link it).
2. Add `-I<path>/NDDeviceCore/include` to the g++ `-CFLAGS`.
3. Verilator's `--exe` compiles them alongside the harness. C99 cores + C++ harness link fine
   (extern "C" headers already guard this).
4. Gate it behind a new define (e.g. `ND120_DEVICECORE`) so the default build is untouched, mirror
   the existing `.buildflags` stamp discipline, and add a `test-democore` target to the top-level
   `Verilog/Makefile` (where `test-tape`, `test-dma-rtl`, `test-smd-boot` already live).

---

## The driver program (what actually exercises the device)

The gate needs an ND-100 program that drives the printer and checks status/IDENT. Full SINTRAN
boot is exactly what's under repair, so **do NOT depend on it**. Options, cheapest first:
1. **Hand-assembled targeted BPUN** — a few IOX writes to 0431 (data) / 0433 (control), poll 0432
   (status), take the level-10 interrupt, assert IDENT=03. Runs on the bare CPU with no OS. This is
   what lets the char gate run *now*, independent of the boot work.
2. Reuse an existing device-probe BPUN already on the boot card (`CONFIGURATIO-C08.BPUN` probes
   controllers) once boot is healthy — heavier, later.

---

## Honest caveats (unverified)

- I did **not** build or run the nd-120 tree. Ronny's CPU-boot work may have it mid-flight/broken
  right now; whether IOX/IDENT executes correctly in the *current* WIP is unverified. The bus-path
  description above is read from source, not from a live run.
- `AddDevice` internals (`CreateDevice`) were not fully read; the "add an overload" plan assumes the
  private factory is the only registration path — verify before editing.
- The `nd_bus_hal` ↔ Verilator-RAM mapping (Axis B) is described from how the existing
  `process_verilog_*` backends poke `top->...` / root RAM; the exact DMA-master handshake was not
  traced.

## Recommended order
1. `NDDeviceCoreAdapter.cpp` + `AddDevice(unique_ptr)` overload (bridge only, no behavior).
2. Sim `nd_char_dev` capture backend + register line printer & terminal.
3. Hand-assembled printer/terminal BPUN + `test-democore` target → **char gate green**.
4. `nd_bus_hal` memory backdoor → floppy/SMD gate (after CPU-boot unblocks / DMA shim).
