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
 * Floppy function codes (command word bits 0-5). Only READ_DATA and
 * WRITE_DATA move real data in this port; every other code still COMPLETES
 * (sets ready, writes status, raises the interrupt) but moves no data - the
 * same "acknowledge even a stubbed command" behaviour as both references.
 * Never silently drop a command: that would leave RFT clear and hang the
 * guest waiting for an interrupt.
 */
typedef enum
{
    FLOPPY_FUNC_READ_DATA      = 0x00, /**< floppy -> ND memory  (implemented) */
    FLOPPY_FUNC_WRITE_DATA     = 0x01, /**< ND memory -> floppy  (implemented) */
    FLOPPY_FUNC_FIND_EOF       = 0x02, /**< read to local buffer only (stub)   */
    FLOPPY_FUNC_WRITE_EOF      = 0x05, /**< write deleted record       (stub)  */
    FLOPPY_FUNC_FORMAT_FLOPPY  = 0x21, /**< format whole floppy        (stub)  */
    FLOPPY_FUNC_READ_FORMAT    = 0x22, /**< read format -> status 2    (stub)  */
    FLOPPY_FUNC_READ_DELETED   = 0x23, /**< read a deleted record      (stub)  */
    FLOPPY_FUNC_WRITE_DELETED  = 0x24, /**< write a deleted record     (stub)  */
    FLOPPY_FUNC_COPY_FLOPPY    = 0x2C, /**< copy drive to drive        (stub)  */
    FLOPPY_FUNC_FORMAT_TRACK   = 0x2D, /**< format one track           (stub)  */
    FLOPPY_FUNC_CHECK_FLOPPY   = 0x2E, /**< CRC check into local buffer (stub) */
    FLOPPY_FUNC_IDENTIFY       = 0x38  /**< identify floppy            (stub)  */
} nd_floppy_function;

/**
 * Error codes reported in status word 1 bits 9-14 (octal in the manual;
 * decimal values here). Only the handful the port actually raises are named;
 * see the C# oracle / nd100x header for the full ND-11.021.1 §3.9 table.
 */
typedef enum
{
    FLOPPY_ERR_OK             = 0,     /**< transfer ok                        */
    FLOPPY_ERR_CRC            = 5,     /**< CRC error (used for a media fault) */
    FLOPPY_ERR_WRITE_PROTECTED = 14,   /**< oct 16 - write-protected diskette  */
    FLOPPY_ERR_DRIVE_NOT_READY = 16,   /**< oct 20 - drive not attached/ready  */
    FLOPPY_ERR_NO_BOOTSTRAP   = 0x28,  /**< oct 50 - no bootstrap on diskette  */
    FLOPPY_ERR_RAM_ERROR      = 57     /**< oct 71 - controller RAM error      */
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
    FLOPPY_PHASE_BOOT_READ       /**< autoload: refilling the byte-server buf */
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
    nd_floppy_function command;   /**< function code being executed         */
    uint8_t  unit;                /**< selected drive for this command      */
    uint32_t mem_addr;            /**< running ND word address (read/write) */
    uint64_t position;            /**< running BYTE position in the media   */
    uint32_t words_left;          /**< words still to move                  */
    uint32_t words_done;          /**< words moved so far (status write-back)*/
    uint32_t status2;             /**< status word 2 (CB+7)                 */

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

    /* --- bus side -> disc side ------------------------------------------ *
     * A register write may come in an interrupt, in the middle of the disc
     * side's work (nd_bus_hal.lock): it never touches a queue or a running
     * command, it leaves one of these for tick(). */
    bool     go_pending;          /**< a GO waits, cb_addr is its block      */
    bool     boot_refill;         /**< autoload waits for its next chunk     */
    bool     boot_stale;          /**< the chunk being read is not wanted    */
    volatile bool aborted;        /**< master clear: the command under way ends,
                                   *   moves no more words and shows nowhere  */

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
    return f->phase == FLOPPY_PHASE_IDLE && !f->go_pending && !f->boot_refill;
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

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_floppy_dma_device(nd_floppy_dma *f)
{
    return &f->base;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_FLOPPY_DMA_H */
