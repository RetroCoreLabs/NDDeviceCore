# `1560&` floppy boot — full annotated trace (portable C core vs real ND-120)

**Status:** captured 20-JUL-2026, reproducible (two independent runs, byte-identical).
**Purpose:** a reference trace of what a *real* ND-100/ND-120 microcode `1560&` autoload
actually does on the bus, from the first IOX to the point where the booted program takes over.
Useful for debugging either side of the seam — the portable C core **or** the Verilog
`ND_FLOPPY_DMA.v` (which is known to reject this same diskette).

---

## 1. What was run

| | |
|---|---|
| Command | `1560&` (`-DSCRIPT_CMD_FBOOT`) |
| CPU / bus | real ND-120 RTL in Verilator (`VND120_TOP`), `USE_LATCHES=0` |
| Device | **portable C** `nd_floppy_dma.c` (NDDeviceCore) at IOX 001560-001567, ident 021, level 11 |
| Media | `runSim/FLOPPY.IMG` — a **real** 1 261 568-byte ND diskette image, mounted READ-ONLY |
| Verilog IO devices | **none** — `VERILOG_TAPE=0`; asserted by `make verify-devicecore-c-only` |
| C++ legacy models | `FloppyPIO` suppressed under `ND120_DEVICECORE_FLOPPY` |
| RAM at start | **empty** — `[ND120] no BPUN pre-deposit` (nothing pre-loaded behind the CPU's back) |

Build / run:

```sh
make -C runSim compile USE_LATCHES=0 VERILOG_TAPE=0 SD_STORAGE=0 \
     DEVICECORE=1 DEVICECORE_FLOPPY=1 \
     EXTRA_CFLAGS="-DSCRIPT_INPUT -DSCRIPT_CMD_FBOOT"

cd runSim && ( ulimit -f 512000; \
  ND120_FLOPPYCORE_IMG=FLOPPY.IMG ND120_CORE_TRACE=1 ND120_MAX_CNT=400000000 \
  ./obj_dir/VND120_TOP </dev/null > /tmp/nd120_fboot.log 2>&1 )
```

> `ulimit -f 512000` caps the log at 500 MB. Keep it on any long run.

---

## 2. Result in one line

**The autoload byte server works.** The microcode read 143 words off the real diskette,
BPUN-loaded them, **jumped to the loaded code**, and that code then programmed the controller
for a DMA transfer — which is the first thing that does not exist yet.

Boot succeeds; the *next* stage (bus mastering) is the blocker.

---

## 3. The handshake, exactly as observed

Per stream word, three bus transactions, repeated 143 times:

```
[ndcore] IOX WRITE  001563 <- 004005      ; control = DVACT (autoload activate)
[ndcore] FLP control 004005   (DVACT - autoload activate)
[ndcore] FLP autoload activate: buffer 5/512
[ndcore] FLP autoload word[5] = 000062  low=062 '2'
[ndcore] IOX READ   001562 -> 100010      ; status: bit 3 (010) = RFT set
[ndcore] FLP status  100010  RFT=1 active=0
[ndcore] IOX READ   001560 -> 000062      ; read data; reading CLEARS RFT
```

This confirms the contract in `floppy-autoload-microcode-contract.md` on real hardware RTL:

- control `+3` = **`004005`** octal (DVACT), written *before every single word* — not once.
- status `+2` polled for **bit 3 (RFT, mask `010`)**.
- data read from **`+0`**; the read clears RFT; the next DVACT re-arms.
- **No timeout, no error path.** If RFT never set, the CPU would spin here forever with
  no message at all.

Only two status values ever appear in the whole run:

```
100010   RFT=1 active=0     ; word ready to be read
100004   RFT=0 active=1     ; transfer active (after GO)
```

---

## 4. Media layout — one stream byte per 16-bit word

First 64 bytes of `FLOPPY.IMG`:

```
00 30 00 2f 00 32 00 0d 00 0a 00 32 00 21 00 00
   '0'   '/'   '2'   CR    LF    '2'   '!'
```

Big-endian on disk, payload in the **low** byte, high byte zero. The core serves
`word[n]` and the microcode consumes the low 8 bits.

**Note against the "FLOMON not BPUN" concern:** the boot *stream* on this real diskette is
unambiguously **plain BPUN leader grammar** (`"0/2\r\n2!"`). Whatever FLOMON is, it is not
visible at the leader level here. *Not verified:* what the binary payload actually contains —
only that 143 words of it loaded and ran.

---

## 5. The full 143-word stream (octal, in service order)

Words 0-6 are the ASCII leader `0 / 2 CR LF 2 !`; `!` (`041`) switches the microcode into
binary phase, so the binary record begins at index 7.

```
idx    +0     +1     +2     +3     +4     +5     +6     +7
  0  000060 000057 000062 000015 000012 000062 000041 000000
  8  000000 000000 000100 000003 000240 000007 000133 000353
 16  000162 000261 000034 000361 000020 000353 000163 000110
 24  000057 000353 000165 000363 000374 000110 000050 000335
 32  000010 000353 000167 000110 000052 000353 000163 000353
 40  000162 000372 000025 000250 000376 000372 000045 000322
 48  000077 000100 000036 000265 000365 000130 000042 000353
 56  000160 000265 000377 000110 000034 000314 000153 000130
 64  000030 000353 000160 000015 000000 000265 000376 000252
 72  000032 000314 000105 000353 000165 000361 000072 000353
 80  000167 000110 000026 000353 000163 000353 000162 000372
 88  000025 000250 000376 000372 000245 000250 000003 000000
 96  000020 000250 000364 000130 000006 000116 000006 000016
104  000006 000265 000376 000252 000010 000000 000001 000374
112  000240 000010 000000 000003 000260 000300 000001 000020
120  000000 000377 000140 000002 000353 000001 000000 000017
128  000000 000000 000000 000000 000000 000004 000000 000200
136  000000 000004 000000 000050 000176 000000 040100
```

**ASSUMPTION — NOT VERIFIED:** the binary-phase field layout (load address / word count /
data / checksum) is *not* decoded here. The pairs are documented as 2 bytes big-endian
(first = HIGH) in the contract doc, but I have not confirmed which pair is which field for
this image. Do not treat any field-level reading of the table above as fact.

**VERIFIED:** index 142 (`040100`) is the only word with a non-zero high byte, and it is the
last word the core ever presented.

---

## 6. The transition — autoload ends, booted code takes over

This is the most important part of the trace:

```
[ndcore] FLP autoload activate: buffer 142/512
[ndcore] FLP autoload word[142] = 040100  low=100 '@'
[ndcore] IOX READ   001562 -> 100010          ; RFT=1, word 142 offered ...
[ndcore] IOX WRITE  001565 <- 000000          ; ... but NEVER read. Command phase begins.
[ndcore] IOX WRITE  001567 <- 000072          ; DMA memory address = 000072 octal
[ndcore] IOX WRITE  001563 <- 000400          ; control = GO (bit 8) - NOT DVACT
[ndcore] FLP control 000400
[ndcore] FLP autoload EXIT after 143 words (byte pos 1024)
[ndcore] FLP-GO a=58 b=0 c=0                  ; 58 decimal == 000072 octal
[floppycore] *** DMA READ at 000072 BUT THERE IS NO BUS MASTER YET ***
```

Four independent facts established here:

1. **The microcode jumped to the loaded code.** Those writes to `001565/001567/001563` are
   *not* the microcode loader — they are the booted first-stage program running on the CPU
   and programming our controller. The boot completed.
2. **Exit-on-GO is correct.** Control `000400` (ordinary GO) cleanly leaves boot mode, exactly
   as the contract specifies (device clear OR ordinary GO exits; autoload has priority over
   execute).
3. **143 words served, 142 consumed.** Word 142 was fetched and offered with RFT=1, but the
   CPU never issued the `001560` read for it — it had everything it needed and moved on. So
   the *served* count over-reports the *consumed* count by exactly one. Anyone comparing this
   trace against a different implementation should expect that off-by-one and not "fix" it.
   (Related: the flagged first-data-word off-by-one uncertainty in the contract doc.)
4. **Exactly one sector was read.** `byte pos 1024` = one 1024-byte sector (format 3), and the
   backend reports `1 reads, 0 writes, 0 errors`. The 512-word chunk was refilled once, at
   byte position 0, and never needed a second refill.

### End state

The booted program then polls forever:

```
[ndcore] IOX READ   001562 -> 100004
[ndcore] FLP status  100004  RFT=0 active=1
```

It is waiting for a DMA completion that can never arrive, because the C bus master does not
exist yet. This hang is *correct behaviour for an incomplete implementation* — and it is the
same silent-hang failure mode the contract warns about: no timeout, no error, no message.

---

## 7. Reading the trace yourself

`ND120_CORE_TRACE=1` enables the structured trace seam. NDDeviceCore itself never includes
`stdio` — cores emit fixed-size **numeric** records through `nd_bus_hal.trace`, and
`simDevices/NDCoreTrace.cpp` formats them. Everything above is octal, matching ND convention.

Useful greps (all early-exit friendly):

```sh
grep -am1 -n "autoload EXIT"            $LOG   # the transition line number
grep -ac  "FLP autoload word"           $LOG   # how many words were served
grep -a   "FLP status" $LOG | sort -u          # every distinct status value
tail -4                                 $LOG   # atexit summaries
```

**Do not be alarmed by** `[democore] RESULT: FAIL (ND120_DEMOCORE_EXPECT not set)` in the
tail — that is the unrelated line-printer demo gate reporting that its expectation variable
was not provided. It is not this test failing.

---

## 8. What this does and does not prove

**Proven:**
- The portable C autoload byte server drives a real ND-120 microcode boot off real media.
- The `1560&` / ETLO1 contract (DVACT `004005` → poll RFT bit 3 → read `+0`) is correct.
- Boot-mode entry, chunk refill from sector 0, and exit-on-GO all behave per contract.
- The same core answers OPCOM `IO/` (see `make test-floppy-core-iox`).

**Not proven / still open:**
- Anything past the first 1024-byte sector — no second refill ever occurred.
- The DMA data path, interrupts, and IDENT — **completely unexercised**.
- What the booted program is, or what it would do if its DMA succeeded.
- Write support (the image was mounted read-only).

**Next milestone:** the C bus master + `nd_bus_hal` DMA primitives, pipe-cleaned with
`nd_demo_dma` at IOX 0500 before being pointed at the floppy. Mind the three documented
gotchas: inverted BD drive, latch read data across the whole window (not at the BDRY edge),
and the 32-tick inter-cycle recovery gap.

---

## Related documents

- `docs/floppy-autoload-microcode-contract.md` — the contract this trace validates
- `docs/device-bus-todo.md` — device/bus roadmap
- `Verilog/Makefile` → `test-floppy-core-iox`, `test-tape-core`, `verify-devicecore-c-only`
