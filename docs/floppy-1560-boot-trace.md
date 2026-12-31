# A recorded floppy start

What goes over the bus when an ND-120 starts from a diskette with `1560&`, from the first access to the moment the
loaded program takes over. The rules behind it are on the page
[How an ND-100 starts from a diskette](floppy-autoload-microcode-contract.md). All numbers are octal unless they say
otherwise.

| | |
|---|---|
| CPU and bus | the ND-120 in Verilog, run in the Verilator simulator ([nd-120](https://github.com/RetroCoreLabs/nd-120)) |
| Floppy controller | `src/nd_floppy_dma.c` of this library, addresses 1560-1567, ident code 21, level 11 |
| Diskette | the image of an ND diskette, 1,261,568 bytes (decimal) |

## The exchange for one word

The CPU does this 143 times (decimal). `RFT` ("ready for transfer") is status bit 3.

```text
IOX WRITE  001563 <- 004005      control: get the next word
IOX READ   001562 -> 100010      status: RFT set, the word is there
IOX READ   001560 -> 000062      data: '2'. This read clears RFT
```

Two status values are seen in the whole start:

```text
100010   RFT set: a word is ready to be read
100004   a command is running
```

## The diskette

The first bytes of the image. Each 16-bit word holds one byte of the stream, in its low half:

```text
00 30 00 2f 00 32 00 0d 00 0a 00 32 00 21 00 00
   '0'   '/'   '2'   CR    LF    '2'   '!'
```

## The whole stream

The first seven words are the leader. The binary part begins at index 7. The index is decimal.

```text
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

Read with the rules of the other page (the index is decimal):

| Index | What | Value |
|---|---|---|
| 0-6 | leader | `0/2`, carriage return, line feed, `2!` |
| 7-8 | load address | 0 |
| 9-10 | number of words | 100 |
| 11-138 | the program | |
| 139-140 | checksum | `024176`, the sum of the words |
| 141 | start the program | 0 |

## The loaded program takes over

```text
IOX WRITE  001563 <- 004005      control: get the next word (index 142)
IOX READ   001562 -> 100010      status: ready, but this word is never read
IOX WRITE  001565 <- 000000      command block address, high part
IOX WRITE  001567 <- 000072      command block address, low part
IOX WRITE  001563 <- 000400      control: carry out the command block
```

- The last three accesses come from the program that was just loaded, no longer from the microcode. It gives the
  controller an ordinary command.
- An ordinary command ends the start mode of the controller.
- 143 words were offered and 142 were read. The program started before it took the last one.
- One sector of 1024 bytes (decimal) was enough.
