# What the devices do not do

Every place where a device here is known to differ from the real card, or where the manuals do not say what the card
does. The numbers (SMD-T4 and so on) are the ones the comments in the source use. "nd100x" is the
[ND-100 emulator in C](https://github.com/RetroCoreLabs/nd100x) that most of these devices were ported from.

## SMD disc

`src/nd_smd.c`; the card is described in ND-11.020.01.

| No. | What |
|---|---|
| SMD-T1 | Seeks, the wait for the sector and the sectors take the time of a CDC 976x drive (6 / 30 / 55 ms, 3600 rpm), whatever drive the image stands for. The data moves at once and only the END waits, so a program that watches the memory address or the word count sees it jump. Transfers in test mode take the time of the card's own oscillator, 1.07 microseconds a word. |
| SMD-T2 | Address fields written by Write Format that differ from the natural ones are kept in memory for 16 tracks, all units together. One more is not kept: the trace event `ND_TRACE_SMD_FORMAT_FULL` tells, and the track reads as natural. The fields are gone after a power-off. ECC control bits 3-6 (sector formats, which address fields are checked) are not modelled. |
| SMD-T3 | A device clear stops the controller, but a memory or disc request already under way runs to its end. What the card does with a new command in that moment is not in the manual. |
| SMD-T4 | The ECC control register is loaded by one write. The manual gives the rule of two writes for the word count only (sec 2.8); the Verilog controller in nd-120 takes two for both. |
| SMD-T5 | Status bit 4 is set by bits 5-11 and a seek error. The manual (sec 3.7.1) also names bits 12 and 13. |
| SMD-T6 | A failed memory cycle sets status bit 11. In a disc read (M0) the word is lost and the transfer goes on; in a write (M1) the transfer ends with "abnormal completion", and the blocks before the failing one are already on the disc; in a compare (M3) it is a compare error too; in Write Format (M5) the word is taken as 0. |
| SMD-T7 | The block address registers do not move during a transfer. The manual (sec 2.7) says they show the last sector transferred. |
| SMD-T8 | Error correction is not computed: Run ECC (M8) ends at once, and the ECC status bits are never set by a data error. M2 checks no CRC. A long write drops the 4 extra words. The ECC words of a long read are a plain division by the polynomial of sec 3.4.1, not checked against the card's circuit. A write that ends inside a sector fills the rest of it with zeros. |
| SMD-T9 | A return to zero (M7) gives no "seek complete" pulse, so a wait for one (M6) after an M7 alone times out. The manual does not state this case. |
| SMD-T10 | A failed read or write of the image shows as "abnormal completion" (bit 12) only. |
| SMD-T11 | The drive's geometry is chosen by the size of the image file. An image of a Fujitsu Eagle is taken for a 288 MB drive, one of an XMD for a 450 MB drive. |
| SMD-T12 | The marginal recovery cycle (control word bit 10) is latched and has no effect on reading. |
| SMD-T13 | The undefined operations 10-15 (sec 2.6) do nothing and never end, until a device clear. |
| SMD-T15 | Overrun and underrun (status bit 11) happen in test mode only, on the 10 and 15 MHz cards, and only when `nd_bus_hal.ticks` gives a clock. With a disc the data waits for the memory, so none is lost. After an overrun the words in memory follow each other without a gap. When the writing side of the buffer begins to empty it is not in the manual; here it begins when the buffer is full, or holds the whole transfer. |
| SMD-T14 | The start of a transfer is spread over several ticks, so an address error or a write to a protected pack ends some ticks after the command. The reason: the ND-100 waits at most 8 microseconds for an answer on the bus. |

## Winchester disc

`src/nd_winchester.c`; the card is described in ND-11.015.01.

| No. | What |
|---|---|
| WD-T1 | The drive's time is not modelled: an operation ends when its data has moved, and at least 10 ticks after the command. |
| WD-T2 | Address fields that differ from the natural ones are kept in memory for 16 tracks a unit, as for the SMD disc (`ND_TRACE_WD_FORMAT_FULL`). |
| WD-T3 | A new command while an operation still runs: what the card does is not in the manual, and here it can stop the controller until a device clear. |
| WD-T4 | A control word without "activate" sets status bit 3 (finished) also while bit 2 (active) is on. |
| WD-T5 | Status bit 12 on the 8 inch card (3038) is always 0: where the card takes it from is not known (sec 7.4). |
| WD-T6 | Status bit 11 is set by a failed memory cycle, never by an overrun or underrun of the 16-word buffer (sec 4.2): the data always waits for the memory, in test mode too. |

## Floppy

`src/nd_floppy_dma.c`; the card is described in ND-11.021.1.

| No. | What |
|---|---|
| FLP-T1 | An image file has no place for deleted records, bad sectors and a track formatted by itself in another format. They are kept in memory (16 of them) and are gone after a power-off, or when the diskette is changed. One more is dropped, with the trace event `ND_TRACE_FLP_MARK_FULL`. |
| FLP-T2 | Formatting a diskette in another format than its image's size gives ends with error 11. |
| FLP-T3 | No time is modelled but that of test 1: a command is done as fast as the storage answers. |
| FLP-T4 | The streamer tape (control word bit 5) is not there. A command to it does nothing. |
| FLP-T5 | "Read again and compare after a write" (control word bit 13) has no effect. |
| FLP-T6 | A test needs bit 8 of the control word as well as bit 3. Test 15 cannot run a program: there is no Z80. |

## SCSI

- The discs and the tape never disconnect: a drive keeps the SCSI bus until its command is done.
- The tape drive refuses COPY and linked commands. What is assumed about the real drive is listed at the top of
  `include/nd_scsi_tape.h`.
- The Z80 of the card with SCSI and floppy (3201) is not emulated. Its start program for the ND-100 is there:
  `nd_floppy_dma_set_scsi()`.

## HDLC

The card's COM5025 chip is not modelled, only the few of its signals that DMA traffic needs. Programs that send
and receive a byte at a time do not work. See [The HDLC card without the COM5025 chip](hdlc-signals.md).

## Terminal, line printer and paper tape

- Line printer: reading back the data register in test mode gives 0, and status bits 8, 9, 11 and 12 are not modelled.
- Paper tape: the reader only; there is no punch.
