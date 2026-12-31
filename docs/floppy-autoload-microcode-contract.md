# How an ND-100 starts from a diskette

`1560&` on the ND-100's operator console starts the machine from a diskette. This page says what the CPU then does
with the floppy controller, register by register, and what the diskette must hold. It is read from the ND-120's
microcode, because the CPU's microcode is the only program that uses this part of the controller.

A start as it was recorded on the bus is on the page [A recorded floppy start](floppy-1560-boot-trace.md). All numbers
are octal unless they say otherwise.

**Source:** `Code/Microcode/nd-120-delilah-K.uc` in the [nd-120](https://github.com/RetroCoreLabs/nd-120) repository,
compared with version L of the same microcode. A number such as `:5833` is a line of that file.

## `1560&` and `21560&` are two different loaders

The microcode (`LOAD1`, `:5833`) tests bit 13 of the number in front of the `&`:

| Command | Bit 13 | Loader | What the controller has to be |
|---|---|---|---|
| `1560&` | 0 | character loader (`ETLO1`) | a server that gives one byte at a time |
| `21560&` | 1 | mass storage loader (`MASS`) | a DMA controller that reads a block into memory |

The device address is cut to 11 bits (`IOXG`, `:1530`), so both reach device 1560: the same card, used in two ways.
The character loader needs no DMA at all.

## The three registers of the character loader

| Step | Access | Value | Microcode |
|---|---|---|---|
| 1 | write 1563, control | `004005` (bits 0, 2 and 11): get the next byte | `DVACT`, `:6291` |
| 2 | read 1562, status | again and again until bit 3 (mask `010`) is set | `INCH`, `:6262` |
| 3 | read 1560, data | the byte | `INCH` |
| 4 | | from step 1 for the next byte | |

There is no seek, no track or sector number and no command block.

The microcode masks the data itself: 7 bits (`0177`) in the leader, 8 bits (`0377`) after the `!`. Only the low byte of
the data register counts, and the diskettes hold one byte of the stream in each 16-bit word.

> [!WARNING]
> There is no time limit and no error message. If status bit 3 never comes, the CPU waits for ever and prints nothing.

## What the stream holds

### The leader, in text

- The digits `0` to `7` build up an octal number.
- Carriage return (`015`) makes that number the start address, and a new number begins.
- `!` (`041`) ends the leader. The binary part follows.
- Every other character, such as `/`, line feed and space, is skipped.

The leader of an ND diskette is `0/2`, carriage return, line feed, `2!`.

### The binary part

Two bytes make a word, the high byte first (`BIN`, `:6357`):

1. the load address
2. the number of words
3. the words, which go to memory
4. the checksum: the 16-bit sum of the words

If the checksum is wrong the microcode prints `?` and stops (`ILLEG`, `:6962`). So a `?` after `1560&` means that the
data came and was damaged, not that the diskette has no start program.

### The last byte

One more byte is read (`ASS8`, `:6222`). `000` starts the program; anything else only loads it.

## Where the program starts

After `1560&` the program starts at the last number that stood before a carriage return in the leader. After `21560&`
it starts at address 0.

## Not known

- Whether the first data word goes to the load address itself or to the word beside it. The microcode was not
  followed far enough to say.
- What exactly the mass storage loader waits for when it reads the status register.
