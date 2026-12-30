# The `1560&` floppy autoload contract, read from the ND-120 microcode

**Status: VERIFIED from source, 2026-07-20.** This document supersedes every earlier
guess about what `&` (autoload / MASTER CLEAR + LOAD) asks a floppy controller to do.

**Source of truth** (read, not assumed):

| File | Used for |
|---|---|
| `nd-120/Code/Microcode/nd-120-delilah-K.uc` | the microcode itself (line refs below are `:NNNN` in this file) |
| `nd-120/Code/Microcode/nd-120-delilah-L-from-K.uc` | cross-check |
| `nd-120/Code/Microcode/ND-120-DELILAH-L.LISTING.txt` | cross-check |

Why this matters: **the CPU microcode is the only client of autoload.** Neither of our
usual oracles can answer here — the C# RetroCore oracle and nd100x's
`deviceFloppyDMA.c` **both stub `ExecuteAutoload()`** (unconditionally reporting error
50 oct, NO BOOTSTRAP), and `ND_FLOPPY_DMA.v` is under investigation because it *rejects
Ronny's real bootable diskette*. So the contract is derived from the consumer instead.

---

## 1. `1560&` and `21560&` are two DIFFERENT loaders

`LOAD1` (`:5833`) tests **bit 13** of the load code:

| Load code | bit 13 | Path | What the controller must be |
|---|---|---|---|
| `1560&`  | 0 | `ETLO1` — the character / BPUN **PIO** loader | a dumb sequential **byte server** |
| `21560&` | 1 | `MASS` — the **mass-storage DMA** loader | a DMA master reading a boot block |

The IOX address is masked to 11 bits (`IOXG :1530`, `ARG 3777`), so **both** land on
device `1560`. It is the same card, driven two completely different ways.

> **This kills the old "load-only vs run" theory.** There is no load-only bit anywhere in
> the load code. See §4 for what actually decides autostart.

**Consequence for scheduling: the `1560&` boot gate needs no bus mastering at all.** It is
pure IOX, a path already proven green by `make test-democore`.

---

## 2. The PIO byte-server contract — this is what our C core must serve

Only **three registers** are touched. No DMA, no 12-word command block, no pointer
registers, no seek, no track/sector select.

| Step | Access | Value / condition | Microcode |
|---|---|---|---|
| 1 | **write `+3`** | **`004005` octal** (bits 0, 2, 11) = activate | `DVACT :6291` |
| 2 | **read `+2`** | poll until **bit 3** (mask `010`) is SET | `INCH :6262` |
| 3 | **read `+0`** | the data byte | `INCH` |
| 4 | — | repeat from step 1 for the next byte | |

Two corrections to what we previously believed, both worth re-reading:

- the control word is **`004005`**, *not* "bit 2 only";
- the polled ready bit is **bit 3**, *not* bit 2.

**The microcode masks the data itself** with `STS`: **`0177` (7-bit) during the leader,
`0377` (8-bit) after `!`**. So only the LOW byte of `+0` is ever significant — the high
byte is free, which is exactly why real diskettes store one stream byte per 16-bit word.

> ### ⚠ There is NO TIMEOUT and NO ERROR PATH
> If status bit 3 never sets, the microcode **hangs forever** — no error, no message, no
> `?`. A boot that silently does nothing is the expected symptom of a byte server that
> stops answering. Design the C core so bit 3 always eventually sets, including at end of
> media.

---

## 3. Stream grammar

### Leader (`SEEK`/`SIKI :6136`, `ASS8 :6299`, `OCDIG :7350`)

- octal digits `'0'`–`'7'` accumulate into `R5`;
- **any non-octal character is IGNORED** — `/`, LF, space, `@` all just fall through;
- **CR (`015`)** → `P = R5` (latch a candidate start address), then restart the scan;
- **`!` (`041`)** → switch to the binary phase.

This is exactly the leader on the real diskettes: `"0/2\r\n2!"`.

### Binary phase (`EXFOU :6172`, `BIN :6357`)

`BIN` assembles 2 stream bytes **big-endian — the first byte is the HIGH byte**. Order:

1. 16-bit load address
2. 16-bit word count
3. *count* × 16-bit data words (stored to memory)
4. 16-bit checksum

Checksum is accumulated by **16-bit ADD** and verified by **XOR**. A mismatch goes to
`ILLEG :6962`, which prints **`?`** and aborts. (So a `?` on `1560&` means the stream
reached the checksum and disagreed — it is *not* a "no bootstrap" report.)

---

## 4. The action byte — the 16-bit hypothesis is REFUTED

The action code is read by **`ASS8` = ONE 8-bit byte** (`:6222`), not by `BIN`.

| Byte | Meaning |
|---|---|
| `0x00` | `COMM,START` → **autostart** |
| non-zero | `ESCAP` → load only |

Therefore a stream that ends with a single `0x00` and then `0x4040` filler **does
autostart** — the filler is never read. The earlier theory (that the filler's second byte
became a non-zero 16-bit action word and suppressed the run) is **dead**.

## 5. Entry point

On the BPUN/PIO path, `P` = **the last octal number in the leader before a CR**
(`SEEK`: `A,R5 B,P PASSA`). It is **not** address `20` and **not** the ALD vector —
address 20 appears only in the `RSTRT` restart path. The MASS/DMA path always starts at
`P = 0`.

## 6. No FLOMON anywhere

The microcode has **zero** awareness of any second stream format. It is a pure byte-stream
BPUN reader that never issues a seek, a track/sector select or a command block.
"FLOMON" is only a *detector label* in `ndtool` for BPUN packed one stream-byte per 16-bit
disk word — and `ndfs`'s FLOMON branch mis-parses it (a one-byte alignment error makes it
read the word count out of the zero-padding half and report `word_count = 0`).

**So our C core needs no FLOMON-specific code at all.** Byte-verified on both real
diskettes: sector 0 of `runSim/FLOPPY.IMG` and of
`ND-BUS-DEVICES/testdata/210523I01-XX-01D.img` each hold a plain, checksum-valid BPUN
(all high bytes zero; load address 0; word count `0o100` = 64; checksums `024176` and
`024616` respectively — both exact).

---

## 7. Still UNCERTAIN — verify empirically, do not guess

Flagged honestly rather than papered over:

1. the exact off-by-one of the **first data-word store address**;
2. the **branch polarity of the MASS-path status polls** (only affects `21560&`; on the card
   with SCSI that is implemented in `nd_floppy_dma.c`, "start from a SCSI disc", and SINTRAN
   starts that way in the emulator nd100x).

## 8. Fixtures

Use the **real** diskettes, not generated images:

- `nd-120/Verilog/runSim/FLOPPY.IMG` — sparse (sectors 0, 1, then 242+)
- `nd-120/Verilog/ND-BUS-DEVICES/testdata/210523I01-XX-01D.img` — contiguous, and a
  **different** boot program: an independent second witness, the better cross-check.

Known differences from the old generated fixture (`tests/gen_fboot_img.py`), all of which
would have made a green test meaningless: leader `"2000\r2000!"` vs the real `"0/2\r\n2!"`;
load address `0o2000` vs **0**; word count 3 vs **64**; and a full 2-byte action word vs
the real **single `0x00` byte followed by `0x4040` filler**.
