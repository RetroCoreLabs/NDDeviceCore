# The HDLC card without the COM5025 chip

The ND HDLC card carries a COM5025 serial chip. SINTRAN III drives the card through
DMA, and here the frame bytes go from ND memory to the host (`send_frame`) and back
(`nd_hdlc_receive_frame`) without ever passing through the chip. The HDLC core
(`src/nd_hdlc*.c`) therefore has no COM5025 model. It has a small block of only the
chip signals DMA traffic needs, one block per card: `nd_hdlc_signals` in
`include/nd_hdlc.h`, code in `src/nd_hdlc_signals.c`.

nd100x's HDLC card was cut down the same way, and its page is the full spec:
`src/devices/hdlc/doc/com5025-removal.md` in the nd100x repository (how SINTRAN uses
the card, measured; what the card must answer at each IOX offset; the signal rules;
the behaviour kept on purpose; what stops working). This page lists the points as
they apply to this core. All ND values are octal.

## What is kept

Everything that is not the chip: the DMA commands, the receive and transmit block
lists, the separate receive and transmit bank latches, IDENT on levels 12 and 13, the
modem lines, the host frame callbacks, the shared DMA engine interface, the card's
own copies of the IOX+1/+3/+5/+7 bytes, and the DMA module's `dma_enabled` flag
(set by INITIALIZE, cleared by DMA DEVICE CLEAR; nothing in the core reads it any
more).

## What was removed

`src/nd_hdlc_com5025.c` (685 lines): the register file and its 1000-word receive
queue, the transmit bit shifter and bit stuffing, the bit receiver, flag and abort
search, byte unstuffing, the CCITT and CRC-16 checksum tables, character lengths,
the I/O timers, the chip's pin arrays and the maintenance loopback. From the card:
the 625-tick chip clock in the tick (`cpu_ticks`, `cpu_ticks_per_tx`), the
`chip_tx_bytes` counter, the `ND_HDLC_COM5025_QUEUE` size, and the chip's
sync/flag-received and data-available pins (DMA traffic never raised them).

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

## Behaviour kept as it was

`test/test_hdlc.c` pins these, as the nd100x IOX test does:

- Receive enable off at IOX+11 does not clear receiver active (IOX+10 bit 2).
- Bit 4 (DMA module request) of IOX+10 and IOX+12 is cleared before the value is
  taken, so a read never shows it.
- Maintenance mode is latched by IOX+11 bit 5 and cleared only by an IOX+11 write of
  0. SINTRAN K writes 000140 at start-up and never 0, so the whole session runs in
  maintenance mode with request to send forced. Whether real hardware does this:
  NOT VERIFIED.
- The IOX+11 device clear resets the card but copies the stored line levels (signal
  detect, DSR, ready for sending) back in, so on a connected line IOX+10 keeps signal
  detect (000144 at receiver set-up, 001555 after a frame). Before nd100x BUGS.md H6
  was fixed the clear zeroed them (000104, 001515).
- Transmitter active stays set after a DMA send (IOX+12 = 007505).
- DMA DEVICE CLEAR clears mode, sync and transmitter control.
- After each frame the DMA receiver sets data available (IOX+10 bit 0); the code
  comment above that line says it should not. Which is right: NOT VERIFIED.

The SINTRAN K start-up, receiver set-up, three sends and three receives of the
nd100x recording are replayed in `test_seq_init` and `test_seq_send_receive` with
the recorded IOX values. Unlike nd100x, a DMA command here runs as a job on later
ticks, so the test runs the card for 200 ticks after each IOX+17 write.

## What stops working: programmed I/O

Nothing takes an IOX+5 byte or loops it back, so transmit buffer empty stays 0 after
the first byte and IOX+0 reads 0. The checks that pinned the chip's programmed-I/O
behaviour now pin this:

| Test | Before | After |
|---|---|---|
| `test_iox5_tbmt` | after 625 ticks IOX+12 = 000005 (chip took the byte) | 000004 |
| `test_maintenance_loopback` | IOX+0 = 0101 (looped back) | 0 |
| `test_maintenance_loopback` | IOX+12 = 000105 (byte taken) | 000104 |
| `test_maintenance_loopback` | IOX+0 = 0101 (second byte not yet taken) | 0 |
| `test_maintenance_loopback` | IOX+0 = 0176 (looped back, unstuffed) | 0 |
| `test_maintenance_loopback` | IOX+12 = 000105 (second byte taken) | 000104 |
| `test_maintenance_loopback` | out of maintenance IOX+12 = 000001 | 000000 |
| `test_clears` | the chip's maintenance-select input pin on | check removed: the pin was only the loopback switch; `maintenance_mode` is still checked |

## Not verified

- Whether SINTRAN depends on receive status available rising only once per arming.
- Two rules cannot be seen through the IOX registers, so no test can catch a fault in
  them: RSA rising on every status load instead of on a 0->1 bit (whenever RSA is 0,
  end of message is 0 too), and start of message clearing underrun (underrun is
  never set).
- The marked items above.
