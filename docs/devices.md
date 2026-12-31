# The devices

What each device is, where it sits on the ND-100 bus, and what you connect behind it. All addresses and ident codes are
octal. The thumbwheel is the switch on the real card that chooses its addresses; here it is a parameter of the device's
init function. What a device does not do is in [What the devices do not do](limitations.md).

| Device | Emulates | Header | Interrupt level | DMA |
|---|---|---|---|---|
| Paper tape reader | TAPE-400 | `nd_tape400.h` | 12 | no |
| Terminal | one asynchronous terminal line | `nd_terminal.h` | 12 in, 10 out | no |
| Line printer | parallel line printer interface | `nd_lineprinter.h` | 10 | no |
| Floppy | ND 3112 | `nd_floppy_dma.h` | 11 | yes |
| SMD disc | ND 3043/3044, 15 MHz, and the older ECC card | `nd_smd.h` | 11 | yes |
| Winchester disc | ND 3041 (5 1/4 inch) and 3038 (8 inch) | `nd_winchester.h` | 11 | yes |
| SCSI | the SCSI half of ND 3201, 3204 and 3207, with an NCR 5386 chip | `nd_scsi.h` | 11 | yes |
| SCSI disc | Micropolis 1375 | `nd_scsi_disc.h` | behind the SCSI card | |
| SCSI tape | Tandberg TDC 3600 | `nd_scsi_tape.h` | behind the SCSI card | |
| HDLC line | ND's HDLC card with DMA | `nd_hdlc.h` | 12 out, 13 in | yes |
| Memory card | an ND memory card with error correction | `nd_memcard.h` | none | no |
| Demo device | nothing real: it tries every part of the bus interface | `nd_demo_dma.h` | 11 | yes |

## Addresses and ident codes

| Device | Thumbwheel | IOX addresses | Ident |
|---|---|---|---|
| Paper tape reader | 0 / 1 | 400-403 / 404-407 | 2 / 22 |
| Terminal 1 (console) | 0 or 1 | 300-307 | 1 |
| Terminal 2 / 3 / 4 | 2 / 3 / 4 | 310-317 / 320-327 / 330-337 | 5 / 6 / 7 |
| Terminals 5 to 52 | 5 to 51, one for each | the table `TERM_DEFS` in `src/nd_terminal.c` | |
| Line printer | 0 / 1 | 430-433 / 434-437 | 3 / 23 |
| Floppy | 0 / 1 | 1560-1567 / 1570-1577 | 21 / 22 |
| SMD disc | 0 / 1 / 2 / 3 | 1540-1547 / 1550-1557 / 540-547 / 550-557 | 17 / 20 / 23 / 6 |
| Winchester disc | 0 / 1 | 500-507 / 510-517 | 1 / 5 |
| SCSI | 0 / 1 / 2 / 3 | from 144300 / 144400 / 144500 / 144600 | 140440 to 140443 |
| HDLC line | 1 to 5 | 1640-1657 / 1660-1677 / 1700-1717 / 1720-1737 / 1740-1757 | 150 to 154 |
| Memory card | two switches: first address and size | 100115 (error correction register) | |
| Demo device | none | 500-507 | 77 |

The demo device and the first Winchester controller have the same addresses. Do not use both on one bus.

## Images

The library reads and writes bytes at positions you give it; it never opens a file. These are the layouts it expects.

| Medium | Image |
|---|---|
| Diskette | the sectors after each other. 315,392 bytes for a single density diskette, 1,261,568 bytes for a double density one |
| SMD and Winchester disc | the sectors after each other, in the order cylinder, head, sector, each 16-bit word with its high byte first. The size of the image decides which drive it is |
| SCSI disc | blocks of 1024 bytes after each other, block 0 first |
| SCSI tape | a `.tap` file, the tape format of the SIMH emulator. A file full of FF bytes is a blank tape |
| Paper tape | the bytes of the tape |

## Starting an ND-100 from a device

`400$` starts from the paper tape reader and `1560&` from the floppy. What the ND-100 does with the floppy
controller then is described in [How an ND-100 starts from a diskette](floppy-autoload-microcode-contract.md), with a
[recorded start](floppy-1560-boot-trace.md). With `nd_floppy_dma_set_scsi()` the floppy controller also answers
`21560&`, the start from a SCSI disc, as ND's card with SCSI and floppy does. The disc must have SCSI ID 0.
