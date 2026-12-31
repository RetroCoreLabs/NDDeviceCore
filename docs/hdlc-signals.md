# The HDLC card without the COM5025 chip

ND's HDLC card carries a COM5025 serial chip. SINTRAN III drives the card with DMA, and with DMA the bytes of a frame
go from the ND-100's memory to your program (`send_frame`) and back (`nd_hdlc_receive_frame`) without passing through
the chip. So this core has no model of the chip. It has the chip's signals that DMA traffic needs, and nothing more: one
`nd_hdlc_signals` for each card, in [`nd_hdlc.h`](../include/nd_hdlc.h) and `src/nd_hdlc_signals.c`.

The HDLC card of [nd100x](https://github.com/RetroCoreLabs/nd100x) works the same way; its page
`src/devices/hdlc/doc/com5025-removal.md` tells more about how SINTRAN uses the card. All values here are octal.

## What is there

Everything on the card that is not the chip: the DMA commands, the lists of receive and transmit blocks, the separate
memory banks for receiving and sending, IDENT on levels 12 and 13, the modem lines, and the card's own copies of
what was written to IOX +1, +3, +5 and +7.

## What is not there

The chip's registers for the data bytes, its shifting of bits, flags and bit stuffing, the checksums, the character lengths, the
chip's timing, and the loopback of maintenance mode. A frame is handed over complete and without its checksum.

## The signal rules

| Signal | Rule |
|---|---|
| any output | reported to the card (`hdlc_on_signal_changed`) only when it changes; RXA on every drive |
| power-on, IOX+11 device clear | everything 0 without a report, then TBMT rises (reported) |
| DMA DEVICE CLEAR (the chip's reset input) | receive status, transmitter control, mode, sync, length, RXE, TXE to 0 with no edge; TBMT 1; RXA, RSA, TXA, TXU kept |
| RXE (receive enable) | IOX+11 bit 2, RECEIVER START; a 1->0 edge clears RSA and end of message, abort, overrun and bit count; RXA is not touched |
| TXE -> TXA | IOX+13 bit 2; transmitter active (IOX+12 bit 2) follows it |
| RXA (receiver active) | RECEIVER START / CONTINUE 1, list empty 0; IOX+10 bit 2; frames are refused while it is 0 |
| receive status, RSA | a frame loads start + end of message; RSA (IOX+10 bit 1, level 13 check) rises when a bit other than start of message goes 0->1 |
| IOX+2, DUMP DATA MODULE word 3 | the byte, then end of message, abort, overrun, bit count and RSA cleared |
| IOX+5 -> TBMT | TBMT (IOX+12 bit 0, level 12 check) drops; nothing raises it again until a reset |
| IOX+7, IOX+6, underrun | stored with bit 7 = 0; start of message clears underrun (IOX+12 bit 1), which is never set |
| mode, sync, length | IOX+1, IOX+3 and INITIALIZE write them; an IOX+4 read clears length and returns 0; DUMP DATA MODULE reads them |
| IOX+0 | always 0 |

## Details that programs can see

`test/test_hdlc.c` holds the core to these:

- Receive enable off at IOX+11 does not clear receiver active (IOX+10 bit 2).
- Bit 4 (DMA module request) of IOX+10 and IOX+12 is cleared before the value is
  taken, so a read never shows it.
- Maintenance mode is latched by IOX+11 bit 5 and cleared only by an IOX+11 write of
  0. SINTRAN K writes 000140 at start-up and never 0, so the whole session runs in
  maintenance mode with request to send forced. Whether real hardware does this:
  NOT VERIFIED.
- The IOX+11 device clear resets the card but copies the stored line levels (signal
  detect, DSR, ready for sending) back in, so on a connected line IOX+10 keeps signal
  detect (000144 at receiver set-up, 001555 after a frame).
- Transmitter active stays set after a DMA send (IOX+12 = 007505).
- DMA DEVICE CLEAR clears mode, sync and transmitter control.
- After each frame the DMA receiver sets data available (IOX+10 bit 0). Whether the real
  card does: NOT VERIFIED.

The tests `test_seq_init` and `test_seq_send_receive` replay a recording of SINTRAN K: its
start, the set-up of the receiver, three sends and three receives, with the recorded
IOX values.

## Programmed I/O does not work

A program that gives the card one byte at a time does not work: nothing takes the byte written to IOX+5, so "transmit buffer
empty" (IOX+12 bit 0) stays 0 after the first one, and IOX+0 always reads 0.

## Not verified

- Whether SINTRAN depends on receive status available rising only once per arming.
- Two rules cannot be seen through the IOX registers, so no test can catch a fault in
  them: RSA rising on every status load instead of on a 0->1 bit (whenever RSA is 0,
  end of message is 0 too), and start of message clearing underrun (underrun is
  never set).
- The items above that say so.
