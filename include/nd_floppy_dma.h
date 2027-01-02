/**************************************************************************
** ND FLOPPY-DMA CONTROLLER, 3112 (octal device 1560 / 1570)             **
**                                                                        **
** The first REAL block device on the portable seam. It is a DMA bus     **
** master that services a command block living in ND-100 memory: fetch    **
** the 12-word command block, move sector data between the floppy image   **
** and ND memory, write a 6-word status block back, and raise a level-11  **
** interrupt. Unlike the demo core it does NOT touch the DMA HAL itself:  **
** it drives the shared nd_dma_engine (the single arbitrated bus master)  **
** and the shared nd_storage_queue (the async block backend), so it is a  **
** pure phase machine that only ever has ONE request outstanding at a     **
** time and NEVER blocks.                                                 **
**                                                                        **
** Ported from the authoritative C# oracle                               **
**   RetroCore/Emulated.HW/ND/CPU/NDBUS/NDBusFloppyDMA.cs                 **
** cross-checked against nd100x src/devices/floppy/deviceFloppyDMA.c.     **
** Where the two references disagree, the C# oracle wins and the          **
** divergence is noted at the point of code (see nd_floppy_dma.c).        **
**                                                                        **
** Card doc: 3112 - the 8" + 5.25" floppy + streamer controller.         **
**   https://www.ndwiki.org/wiki/3112                                     **
**   ND-11.015.01 Floppy Disk Controller 3027                            **
**   ND-11.012.01 FLOPPY DISK SYSTEM                                      **
**   ND-11.021.1  (streamer + dual density)                              **
**                                                                        **
** ---------------------------------------------------------------------- **
** IOX register map (offsets from the thumbwheel base address):           **
**   +0  R  read data       (oracle returns constant 0x1 - documented     **
**                           TODO in BOTH references; replicate it)       **
**   +1     unused                                                        **
**   +2  R  hardware status word (RSR1)                                   **
**   +3  W  load control word                                             **
**   +4  R  hardware status word (SAME word as +2 - duplicated so the     **
**          ND-100 BPUN / Mass-Storage-Load microcode can read status     **
**          from either register; §3.1 Note 1). NOT status register 2.    **
**   +5  W  load pointer HI  (command-block address bits 16-23)           **
**   +6     unused                                                        **
**   +7  W  load pointer LO  (command-block address bits 15-0)            **
**                                                                        **
** Control word bits (write +3):                                          **
**   bit 1  enable interrupt (on ready-for-transfer)                      **
**   bit 2  activate autoload (boot from floppy)  - PRIORITY over execute **
**   bit 3  test mode                                                     **
**   bit 4  device clear (weak: drive=-1, readyForTransfer=true)          **
**   bit 5  enable streamer                                               **
**   bit 8  execute command (GO)                                          **
**                                                                        **
** Hardware status word (RSR1, IOX +2 / +4):                              **
**   bit 1  interrupt enabled                                             **
**   bit 2  device active (controller busy)                              **
**   bit 3  ready for transfer                                            **
**   bit 4  inclusive-OR of error bits (set if any error present)         **
**   bit 5  deleted record / EOF                                          **
**   bit 6  internal retries on controller (no error)                    **
**   bit 7  hard error (no memory contact)                                **
**   bit 15 dual-density controller = ALWAYS 1 on the IOX word (this is   **
**          how SINTRAN detects the 3112 DMA card). NO numeric error code **
**          is carried on the IOX word (bits 9-14 are 0 there).           **
**                                                                        **
** Status word 1 (command block +6 memory write-back): the SAME flags,    **
** but the numeric error code IS present in bits 9-14 and bit 15 is       **
** CLEAR (dual-density belongs only on the IOX hardware word). §3.4.      **
**                                                                        **
** Ident code 021 (thumbwheel 0) / 022 (thumbwheel 1), octal.            **
** Interrupt level 11. Interrupt pending = interruptEnabled AND           **
** readyForTransfer, re-evaluated on every state change.                  **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_FLOPPY_DMA_H
#define ND_FLOPPY_DMA_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "nd_device.h"
#include "nd_dma.h"
#include "nd_storage.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Floppy function codes (command word bits 0-5): the table of the card's own
 * program, Z80 ROM 34300G at 0AF9H, and 036 (octal) at 03D0H. Any other code
 * ends with error 43 octal, "illegal command" (1EC0H) - every command ends with
 * ready for transfer, or the program that waits for it would hang.
 */
typedef enum
{
    FLOPPY_FUNC_READ_DATA       = 0x00, /**< floppy -> ND memory                */
    FLOPPY_FUNC_WRITE_DATA      = 0x01, /**< ND memory -> floppy                */
    FLOPPY_FUNC_FIND_EOF        = 0x02, /**< read, no transfer; deleted? bit 5  */
    FLOPPY_FUNC_WRITE_EOF       = 0x05, /**< write the sectors back as deleted  */
    FLOPPY_FUNC_EXTENDED_STATUS = 0x1E, /**< which card, its program, last status */
    FLOPPY_FUNC_FORMAT_FLOPPY   = 0x21, /**< format the whole floppy            */
    FLOPPY_FUNC_READ_FORMAT     = 0x22, /**< the floppy's format -> status 2    */
    FLOPPY_FUNC_READ_DELETED    = 0x23, /**< read, a deleted record is no error */
    FLOPPY_FUNC_WRITE_DELETED   = 0x24, /**< write as deleted records           */
    FLOPPY_FUNC_COPY_FLOPPY     = 0x2C, /**< whole floppy, to unit in bits 14-15 */
    FLOPPY_FUNC_FORMAT_TRACK    = 0x2D, /**< format one track on one side       */
    FLOPPY_FUNC_CHECK_FLOPPY    = 0x2E, /**< read, stop at the first CRC error  */
    FLOPPY_FUNC_IDENTIFY        = 0x38  /**< in the manual, not in ROM 34300G: 43 */
} nd_floppy_function;

/**
 * Error codes in status word 1 bits 9-14 (ND-11.021.1 sec 3.9, octal there;
 * raised by the ROM at 1E8DH-1EC8H). Only those this core can raise.
 */
typedef enum
{
    FLOPPY_ERR_OK               = 0,
    FLOPPY_ERR_CRC              = 005,  /**< CRC error (also: the image cannot be read) */
    FLOPPY_ERR_SECTOR_NOT_FOUND = 006,
    FLOPPY_ERR_TRACK_NOT_FOUND  = 007,
    FLOPPY_ERR_NO_FORMAT        = 010,  /**< no format found on the diskette    */
    FLOPPY_ERR_CANNOT_FORMAT    = 011,  /**< diskette defect                    */
    FLOPPY_ERR_FORMAT_MISMATCH  = 012,  /**< status 2 has the diskette's format */
    FLOPPY_ERR_ILLEGAL_FORMAT   = 013,
    FLOPPY_ERR_SINGLE_SIDED     = 014,  /**< double sided asked, single there   */
    FLOPPY_ERR_WRITE_PROTECTED  = 016,
    FLOPPY_ERR_DELETED_RECORD   = 017,
    FLOPPY_ERR_DRIVE_NOT_READY  = 020,
    FLOPPY_ERR_OUT_OF_RANGE_MP  = 025,  /**< microprogram out of range          */
    FLOPPY_ERR_TIMEOUT          = 026,
    FLOPPY_ERR_TRACK_RANGE      = 030,  /**< track past the last one            */
    FLOPPY_ERR_BUS_COMMAND      = 040,  /**< ND-100 bus error: command fetch    */
    FLOPPY_ERR_BUS_STATUS       = 041,  /**< ... status transfer (and bit 7)    */
    FLOPPY_ERR_BUS_DATA         = 042,  /**< ... data transfer                  */
    FLOPPY_ERR_ILLEGAL_COMMAND  = 043,
    FLOPPY_ERR_NO_BOOTSTRAP     = 050
} nd_floppy_error;

/**
 * The device's phase machine. Exactly one nd_dma_request OR nd_storage_request
 * is outstanding at a time; each phase submits the next from the previous
 * one's completion callback. tick() begins a command or an autoload read that a
 * register write has asked for; all other progress is driven by the
 * engine/storage completions.
 */
typedef enum
{
    FLOPPY_PHASE_IDLE = 0,       /**< no command running                     */
    FLOPPY_PHASE_FETCH_CB,       /**< DMA-reading the 12-word command block  */
    FLOPPY_PHASE_STORAGE_READ,   /**< reading one block: floppy -> block_buf */
    FLOPPY_PHASE_DMA_TO_MEM,     /**< writing one block: block_buf -> ND mem */
    FLOPPY_PHASE_DMA_FROM_MEM,   /**< reading one block: ND mem -> block_buf */
    FLOPPY_PHASE_STORAGE_WRITE,  /**< writing one block: block_buf -> floppy */
    FLOPPY_PHASE_WRITEBACK,      /**< DMA-writing the 6-word status block    */
    FLOPPY_PHASE_BOOT_READ,      /**< autoload: refilling the byte-server buf */
    FLOPPY_PHASE_EXT_STATUS,     /**< DMA-writing the extended status        */
    FLOPPY_PHASE_TEST_STAGE,     /**< test: the boot block into the card's RAM */
    FLOPPY_PHASE_TEST_FIELD,     /**< test 13/14: fetching the 3-word field  */
    FLOPPY_PHASE_TEST_TO_MEM,    /**< test: card RAM -> ND memory            */
    FLOPPY_PHASE_TEST_FROM_MEM,  /**< test: ND memory -> card RAM            */
    FLOPPY_PHASE_SCSI_PROGRAM,   /**< SCSI start: the program into ND memory */
    FLOPPY_PHASE_SCSI_JUMP       /**< SCSI start: the jump at address 0      */
} nd_floppy_phase;

/**
 * Autoload (`1560&`) chunk size, in ND words.
 *
 * The boot byte-server reads the diskette as a flat stream starting at logical
 * sector 0, in fixed 512-word (1024-byte) chunks - i.e. format 3 (1024 B/sector)
 * is FORCED for the duration of autoload, regardless of any format field a
 * previous ordinary command may have left behind. Same rule as the controller
 * Verilog's boot path. 512 words fits inside block_buf (1024 words).
 */
#define FLOPPY_BOOT_CHUNK_WORDS 512u

/** The card's Z80 RAM, 2000H-5FFFH. Its real size is not known here; test 6
 *  answers the first address above it. The autoload leaves the first 2048 bytes
 *  of the diskette at 2200H, and the floppy monitor on ND's boot diskettes
 *  fetches the rest of itself from there with test 14. */
#define FLOPPY_Z80_RAM_BASE     0x2000u
#define FLOPPY_Z80_RAM_SIZE     0x4000u
#define FLOPPY_Z80_BUFFER       0x2200u
#define FLOPPY_Z80_BOOT_BYTES   2048u

/** Test 1 stops the card's program until its watchdog ends it (ROM 0066H), "10
 *  seconds" (ND-11.021.1 sec 3.10). As nd100x: 80 x 65535 ND-100 instructions. */
#define FLOPPY_WATCHDOG_TICKS   (80u * 65535u)

/** What an image file has no place for: deleted records, and the sectors and
 *  tracks tests 16, 17 and 18 destroy. Kept while the card has power. */
#define FLOPPY_MAX_MARKS        16u

/** Tracks on both sides together. Each may be formatted by itself, with another
 *  sector size or density; that too is only kept while the card has power. */
#define FLOPPY_TRACKS           154u

/** From a control word until the card's program has read the pointer registers:
 *  339 clocks of its 4 MHz Z80 (ROM 45900E, 02ABH to the IN at 02D0H, with the
 *  interrupt), 85 us. In ticks of nd_bus_hal.ticks. */
#define FLOPPY_LOOK_TICKS       45u

typedef struct
{
    uint8_t error;   /**< 005, 006, 007 or 017 (deleted record); 0 = free */
    uint8_t unit;
    uint8_t track;
    uint8_t side;
    uint8_t sector;  /**< from 1; 0 = the whole track */
} nd_floppy_mark;

/**
 * Instance state. Allocate it yourself; this library never allocates.
 *
 * ONE statically-allocated block data buffer (block_buf, 1024 words = one ND
 * page = the DMA block cap). A transfer larger than one block is chunked
 * block-by-block through this single buffer. cb[12] is a tiny scratch buffer
 * for the command block fetch and the status write-back (analogous to the
 * demo core's small buffers - it is NOT block data).
 */
typedef struct nd_floppy_dma
{
    nd_device base;               /**< must be first */

    /* Shared engines the driver submits to (never touched directly). */
    nd_dma_engine    *dma;        /**< the single arbitrated bus master     */
    nd_storage_queue *store;      /**< the shared async block backend       */

    /* --- controller register state (RSR1 flags + numeric error) --------- */
    bool     int_enabled;         /**< RSR1 bit 1 - interrupt enable        */
    bool     device_active;       /**< RSR1 bit 2 - controller busy         */
    bool     ready_for_transfer;  /**< RSR1 bit 3 - ready for transfer      */
    bool     deleted_record;      /**< RSR1 bit 5 - deleted record / EOF    */
    bool     retry_on_controller; /**< RSR1 bit 6 - internal retries        */
    bool     hard_error;          /**< RSR1 bit 7 - hard error              */
    uint8_t  error_code;          /**< status word 1 bits 9-14 (0..0x3F)    */

    int32_t  selected_drive;      /**< -1 = none selected                   */
    uint32_t pointer_hi;          /**< command-block address bits 16-23     */
    uint32_t pointer_lo;          /**< command-block address bits 15-0      */

    /* --- live command state (latched on GO from the command block) ------ */
    nd_floppy_phase phase;        /**< current phase                        */
    uint32_t cb_addr;             /**< ND word address of the command block */
    uint16_t control;             /**< control word of the GO (bit 12: 153 tracks) */
    nd_floppy_function command;   /**< function code being executed         */
    uint8_t  unit;                /**< selected drive for this command      */
    uint8_t  to_unit;             /**< copy: the other drive                */
    uint32_t mem_addr;            /**< running ND word address (read/write) */
    uint32_t words_left;          /**< words still to move                  */
    uint32_t sector;              /**< next logical sector, from 0          */
    uint32_t end_sector;          /**< first one past the last track        */
    uint32_t bps;                 /**< bytes in a sector, of the command    */
    uint32_t spt;                 /**< sectors on a track, of the command   */
    uint8_t  sides;               /**< 1 or 2, of the command               */
    uint8_t  format;              /**< sector size and density, of the command */
    uint8_t  media_sides;         /**< 1 or 2, of the diskette              */
    uint8_t  media_format;        /**< its tracks have this, see track_format */
    uint32_t track_bytes;         /**< a track's place in the image         */
    uint32_t chunk;               /**< words of the block being moved       */
    uint32_t chunk_sectors;       /**< and its sectors                      */
    bool     crc_seen;            /**< a bad sector was read: error 05 at the end */
    bool     deleted_seen;        /**< a deleted record was read            */
    uint32_t last_addr;           /**< CB+8/9: where the ND memory transfer is */
    uint32_t remaining;           /**< CB+10/11: words not transferred      */
    uint32_t status2;             /**< status word 2 (CB+7)                 */
    uint16_t last_status[6];      /**< the status block before this one     */

    /* --- autoload byte-server state (`1560&`, see execute_autoload) ------ *
     * NOT a DMA path and NOT a command: the CPU microcode drives a pure PIO
     * poll loop over +3/+2/+0 and does all BPUN parsing itself. See
     * docs/floppy-autoload-microcode-contract.md. */
    bool     boot_active;         /**< in autoload byte-server mode          */
    uint16_t boot_data;           /**< word latched for the next +0 read     */
    uint32_t boot_ptr;            /**< next word index inside block_buf      */
    uint32_t boot_words;          /**< valid words currently in block_buf    */
    uint64_t boot_pos;            /**< BYTE position of the next chunk       */
    uint32_t boot_served;         /**< total words served (trace/diagnostics)*/

    /* --- test mode (control word bit 3) --------------------------------- */
    uint16_t data_out;            /**< IOX +0: DHI in bits 8-15, DLO 0-7     */
    uint8_t  test_number;         /**< control word bits 9-15               */
    uint32_t test_pointer;        /**< POH, POM, POL as they were at the GO */
    uint16_t z80_sp;              /**< tests 22 and 23                      */
    uint16_t z80_at;              /**< next Z80 address of a test's transfer */
    uint8_t  fdc_track;           /**< track register of the FD1797 (test 24) */
    bool     staged;              /**< the boot block is at 2200H           */
    bool     test_pending;        /**< a test waits for tick()              */
    bool     watchdog;            /**< test 1 has stopped the card          */
    uint64_t watchdog_from;       /**< since then                           */
    uint64_t calls;               /**< tick() calls, the clock if the HAL has none */
    nd_floppy_mark marks[FLOPPY_MAX_MARKS];
    uint8_t  track_format[4][FLOPPY_TRACKS]; /**< 0, or 0x80 + another format than the image's */
    uint8_t  new_diskettes;       /**< units (bits) with another diskette, see
                                       nd_floppy_dma_new_diskette()          */
    uint8_t  z80_ram[FLOPPY_Z80_RAM_SIZE];

    /* --- start from a SCSI disc (nd_floppy_dma_set_scsi) ---------------- */
    bool     scsi;                /**< this is the floppy half of a SCSI card */
    bool     look_pending;        /**< a control word without a command: the card
                                   *   has yet to look at the pointer registers */
    uint64_t look_from;           /**< since then                            */

    /* --- bus side -> disc side ------------------------------------------ *
     * A register write may come in an interrupt, in the middle of the disc
     * side's work (nd_bus_hal.lock): it never touches a queue or a running
     * command, it leaves one of these for tick(). */
    bool     go_pending;          /**< a GO waits, cb_addr is its block      */
    bool     boot_refill;         /**< autoload waits for its next chunk     */
    bool     boot_stale;          /**< the chunk being read is not wanted    */
    volatile bool aborted;        /**< master clear: the command under way ends,
                                   *   moves no more words and shows nowhere  */

    /* --- the command block's own transfer ------------------------------- */
    uint8_t  fetch_tries;         /**< failed so many times (05EAH: two)     */
    bool     fetch_failed;        /**< error 40: the command ends when its
                                   *   first block for ND memory is due      */

    /* --- buffers -------------------------------------------------------- */
    uint16_t cb[12];              /**< command-block fetch + status scratch  */
    uint16_t block_buf[ND_DMA_MAX_WORDS]; /**< the ONE block data buffer    */

    /* --- request structs borrowed by the shared engines ---------------- */
    nd_dma_request     dreq;      /**< at most one DMA request in flight    */
    nd_storage_request sreq;      /**< at most one storage request in flight*/
} nd_floppy_dma;

/** tick() has something to begin now. For a consumer that calls tick() only when
 *  there is something to do. From either side. */
bool nd_floppy_dma_has_work(const nd_floppy_dma *f);

/** No command and no autoload read under way or waiting for tick(). */
static inline bool nd_floppy_dma_idle(const nd_floppy_dma *f)
{
    return f->phase == FLOPPY_PHASE_IDLE && !f->go_pending && !f->boot_refill &&
           !f->test_pending && !f->look_pending;
}

/**
 * Initialise a floppy-DMA core.
 *
 * @param f          instance to initialise (not allocated by this call)
 * @param thumbwheel 0 -> base 01560, ident 021; 1 -> base 01570, ident 022.
 *                   Any other value is rejected (returns false).
 * @param hal        bus services (passed through to nd_device for irq_set).
 *                   May be the same hal the engine uses; irq_set may be NULL.
 * @param ctx        HAL context passed back to every hal call.
 * @param dma        the shared DMA engine (REQUIRED - this is a DMA device).
 * @param store      the shared block storage queue (REQUIRED).
 * @return true on success, false on a NULL required argument or bad thumbwheel.
 */
bool nd_floppy_dma_init(nd_floppy_dma *f,
                        uint8_t thumbwheel,
                        const nd_bus_hal *hal,
                        void *ctx,
                        nd_dma_engine *dma,
                        nd_storage_queue *store);

/**
 * This controller is the floppy half of ND's card with SCSI and floppy (3201),
 * and the SCSI half has thumbwheel 0 (144300). Then it answers the ND-100's start
 * command for SCSI (21560&, or the switch in position 9): it puts ND's start
 * program into ND memory, which reads the SCSI disc. No diskette is needed, and
 * 1560& still starts from one. Off after init; call it before the bus is running.
 */
void nd_floppy_dma_set_scsi(nd_floppy_dma *f, bool scsi);

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_floppy_dma_device(nd_floppy_dma *f)
{
    return &f->base;
}

/**
 * Another diskette was put in this drive, or it was taken out. What the card
 * remembers of the old one (nd_floppy_mark, track_format) is forgotten before the
 * next command. May be called from either side.
 */
void nd_floppy_dma_new_diskette(nd_floppy_dma *f, uint8_t unit);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_FLOPPY_DMA_H */
