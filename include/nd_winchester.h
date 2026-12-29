/**************************************************************************
** ND WINCHESTER DISC CONTROLLER, 5 1/4 inch ST506 (3041) / 8 inch (3038) **
**                                                                        **
** The third REAL block device on the portable seam, a sibling of the     **
** 15MHz SMD core (nd_smd.c) and the 3112 floppy-DMA core                 **
** (nd_floppy_dma.c). Same shape as both: a DMA bus master driven as a    **
** PURE PHASE MACHINE over the shared nd_dma_engine (the one arbitrated   **
** bus master) and nd_storage_queue (the async block backend). The driver **
** never touches the DMA HAL or the media directly and NEVER blocks; it   **
** keeps exactly ONE request outstanding and submits the next phase from  **
** the previous request's completion callback.                            **
**                                                                        **
** Ported from nd100x src/devices/winchester/device_winchester.c +        **
** disk_winchester.c, which was itself built from the manual and          **
** cross-checked against the C# oracle                                    **
**   RetroCore/Emulated.HW/ND/CPU/NDBUS/NDBusDiscControllerWinchester.cs. **
** Primary source: ND-11.015.01 Winchester Disk Controller, sections      **
** 2.1 and 3.1 - 3.5 plus 4.1. Where the two references disagree the      **
** MANUAL wins, and the divergence is noted at the point of code (search  **
** "DIVERGENCE:").                                                        **
**                                                                        **
** ---------------------------------------------------------------------- **
** WHY THIS CARD EXISTS ALONGSIDE THE SMD ONE                             **
**                                                                        **
** The ND disc controller families differ in how the 24-bit memory        **
** address and the word count are loaded, and that is what tells them     **
** apart:                                                                 **
**                                                                        **
**   NORD-10 large disc   address ONE access,   word count ONE access     **
**   ECC (ND 558/559)     address ONE access,   word count ONE access     **
**   15 MHz SMD (ND 632)  address TWO accesses, word count TWO accesses   **
**   Winchester (this)    address TWO accesses, word count ONE access     **
**                                                                        **
** The ND-120's own MASS STORAGE LOAD microcode (PROM listing, CSA        **
** 002221-002227) writes the core address TWICE and the word count ONCE,  **
** which is the Winchester pattern - not SMD and not ECC. That is why     **
** this card, unlike nd_smd, has no controller-model enum: there is       **
** exactly one loading protocol.                                          **
**                                                                        **
** UNLIKE nd_smd there is also NO register multiplex bit (no CWR): every  **
** IOX offset means one thing. Like nd_smd, there is no command block in  **
** ND memory - the guest loads registers by IOX writes then a GO.         **
**                                                                        **
** IOX register map (offsets from the thumbwheel base):                   **
**                                                                        **
**   Off | Read                        | Write                            **
**   ----+-----------------------------+--------------------------------- **
**   +0  | Read memory address         | -                                **
**       |   LO 16 first, then HI 8    |                                  **
**   +1  | -                           | Load memory address              **
**       |                             |   HI 8 first, then LO 16         **
**   +2  | NOT USED (reads 0)          | -                                **
**   +3  | -                           | Load block address               **
**       |                             |   cylinder b15-5, sector b4-0    **
**   +4  | Read status register        | -                                **
**       |   (READING IT RESETS THE FF)|                                  **
**   +5  | -                           | Load control word (GO / opcode)  **
**   +6  | Read block address          | -                                **
**       |   (unconditional - the sec  |                                  **
**       |    3.1 table has no test-   |                                  **
**       |    mode qualifier)          |                                  **
**   +7  | -                           | Load word count / step count     **
**       |                             |   SINGLE access                  **
**                                                                        **
** NOTE the deliberate asymmetry at +0/+1: the address WRITES go HI then  **
** LO, the address READS come back LO then HI. That is the manual's own   **
** rule (sec 3.2) and the single easiest thing to get wrong.              **
**                                                                        **
** The upper/lower selection flip-flop is reset by ANY of four events     **
** (sec 3.2), all four of which this core implements:                     **
**   master clear, programmed device clear (control bit 4), a status      **
**   register read, and activation (control bit 2).                       **
**                                                                        **
** Control word bits (write +5, sec 3.4):                                 **
**   0     enable interrupt on device NOT active                          **
**   1     enable interrupt on errors                                     **
**   2     ACTIVE (GO)                                                    **
**   3     test mode                                                      **
**   4     device clear (clears drive AND controller)                     **
**   5-8   head number                                                    **
**   9     unit number (ONE bit - hence two units maximum)                **
**   10    not used                                                       **
**   11-13 device operation code (M0..M7)                                 **
**   14    seek direction: ZERO means towards cylinder 0 (sec 3.4.5)      **
**   15    bad track                                                      **
**                                                                        **
** Status register (read +4, sec 3.5):                                    **
**   0  controller-not-active int enabled  8  address mismatch            **
**   1  error interrupt enabled            9  CRC error                   **
**   2  controller active                 10  compare error               **
**   3  finished with a device operation  11  FIFO over/under-run or DMA  **
**   4  inclusive OR of errors (b5-13)    12  0, not used                 **
**   5  3041: r/w attempted during RTZ    13  3041: always 1              **
**      3038: 0, not used                     3038: r/w gate active       **
**   6  timeout                           14  on cylinder                 **
**   7  disk fault or missing clocks      15  0, distinguishes from the   **
**                                             10Mb controller            **
**                                                                        **
** INTERRUPT (sec 4.1), the rule that TPE CONFIGURATION probes with:      **
**   "If the controller is ready for an operation (status bit 3 = 1), and **
**    interrupt is enabled (status bit 0 has been set by control bit      **
**    0 = 1), the interrupt signal BINT11 will be active, giving an       **
**    interrupt to level 11 ... The IDENT code may now be read by an      **
**    IDENT PL11 instruction."                                            **
**   It is a condition on the CURRENT status, not a pulse: activation     **
**   drops bit 3 and therefore drops the interrupt, which returns at      **
**   completion. Getting this wrong makes TPE report                      **
**   "No identcode found on level 11D, expected identcode: 1B".           **
**                                                                        **
** Thumbwheels (both interrupt level 11):                                 **
**   tw0 disk system 1, base 00500 ident 001                              **
**   tw1 disk system 2, base 00510 ident 005                              **
**   endAddress = base + 7. Any other thumbwheel is rejected.             **
**   NB: 500-507 is the SAME block as the CDC cartridge disc - a machine  **
**   has one card or the other, never both.                              **
**                                                                        **
** Media file naming: this card's images are WDn.IMG, NEVER SMDn.IMG.     **
** Unit 0 -> WD0.IMG, unit 1 -> WD1.IMG. The same rule holds in the RTL.  **
**                                                                        **
** Card docs:                                                             **
**   ND-11.015.01 Winchester Disk Controller                              **
**   ND-06.014.2A sec 4.2.5.2 (MASS STORAGE LOAD: 1K words to core 0)     **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_WINCHESTER_H
#define ND_WINCHESTER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "nd_device.h"
#include "nd_dma.h"
#include "nd_storage.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Units per disk system. The control word carries the unit in a SINGLE bit
 *  (bit 9), and sec 3.1 says "Each disk system may consist of 2 disk units",
 *  so two is a hardware maximum rather than a configuration choice. */
#define ND_WD_MAX_UNITS 2u

/** Sector size in bytes, constant for every Winchester drive - sec 2.1: "Each
 *  sector contains 512 words (1 Kbytes) of data." The DMA block buffer
 *  (ND_DMA_MAX_WORDS = 1024 words = 2048 bytes) therefore holds exactly TWO
 *  sectors; a larger transfer is chunked through it block-by-block. */
#define ND_WD_SECTOR_BYTES 1024u

/** Interrupt level, sec 3.1. Shared with the floppy (ident 021) and the SMD
 *  card (ident 017), which is why ident() must test the pending-interrupt bit
 *  and not merely the level number. */
#define ND_WD_INT_LEVEL 11u

/**
 * Device operation codes (control word bits 11-13), sec 3.4.
 *
 * IMPLEMENTED with real data movement + interrupt: M0 (read), M1 (write),
 *   M2 read-parity (sectors read, no memory cycles, counters step - nd100x
 *   BUGS.md W8), M3 compare (sectors read, memory read back and compared).
 * IMPLEMENTED as state changes only (+ completion + interrupt, no data):
 *   M4 seek (RELATIVE step seek), M7 return-to-zero.
 * M5 write-format reads its address fields from memory and keeps the ones
 *   that are not the natural ones (nd100x BUGS.md W2: in memory only).
 * M6 load-control-bits is 3038-only and is NEVER activated (sec 3.4).
 * Test mode (control bit 3) runs M0-M3 against the card's own pattern
 *   generator, with no drive (sec 5.4).
 */
typedef enum
{
    ND_WD_OP_READ           = 0, /**< M0 read transfer          (implemented) */
    ND_WD_OP_WRITE          = 1, /**< M1 write transfer         (implemented) */
    ND_WD_OP_READ_PARITY    = 2, /**< M2 read parity            (implemented) */
    ND_WD_OP_COMPARE        = 3, /**< M3 compare                (implemented) */
    ND_WD_OP_SEEK           = 4, /**< M4 seek, step count in +7 (state only) */
    ND_WD_OP_WRITE_FORMAT   = 5, /**< M5 write format, address fields only   */
    ND_WD_OP_LOAD_CTRL_BITS = 6, /**< M6 3038 only, NOT activated            */
    ND_WD_OP_RETURN_TO_ZERO = 7  /**< M7 return to zero         (state only) */
} nd_wd_op;

/**
 * The sector field of the block address is 5 bits (sec 3.3), so no track has
 * more than 32 sectors. Sizes one track's table of address fields.
 */
#define ND_WD_MAX_SECTORS_PER_TRACK 32u

/**
 * How many tracks per unit can hold address fields other than the natural
 * ones (as written by M5, sec 3.4.6). The image file holds data fields only,
 * so such fields live in this table (nd100x BUGS.md W2; nd100x grows its table
 * with realloc, this library never allocates). A format of natural fields
 * frees its entry. A format that would need an entry when the table is full
 * is NOT kept: the core emits ND_TRACE_WD_FORMAT_FULL and the track keeps
 * reading as natural. Listed as an open item in HANDOFF.md.
 */
#define ND_WD_MAX_FORMATTED_TRACKS 16u

/**
 * Device ticks an operation stays active at the least, counted from its
 * activation. This is nd100x's IODELAY_HDD (devices_types.h, 10), and the whole
 * time of an operation that ends in an error before any sector has passed. It
 * keeps an operation active long enough for the status read a driver makes
 * straight after the activate (SINTRAN WINCHESTER:NPL, WDACT: "CONTROLLER NOT
 * ACTIVE AFTER ACTIVATE").
 */
#define ND_WD_END_DELAY_TICKS 10u

/**
 * The drive's times, in the ticks of nd_bus_hal.ticks (527.5 a ms), the figures of
 * nd100x device_winchester.c: the Micropolis 1320 series' data (3600 rpm;
 * track-to-track 6 ms, average 28 ms "including settling time", full stroke 62
 * ms), given once for every member, the 1325 (DISC-74MB) included. Assumptions, not
 * from a data sheet (nd100x BUGS.md W9): the seek curve is two straight lines
 * through those three points, the average being a third of the stroke, and the
 * other drive types get the same figures. nd100x measured why they matter: with
 * every operation over after 10 ticks, DISC-TEMA's PARITY-CHECK now and then found
 * "Controller not active after activate". Argument: tenths of a ms.
 */
#define ND_WD_MS_X10_TO_TICKS(ms_x10_) (((ms_x10_) * 5275u) / 100u)
#define ND_WD_REVOLUTION_TICKS        ND_WD_MS_X10_TO_TICKS(167u)
#define ND_WD_SEEK_ONE_TRACK_TICKS    ND_WD_MS_X10_TO_TICKS(60u)
#define ND_WD_SEEK_AVERAGE_TICKS      ND_WD_MS_X10_TO_TICKS(280u)
#define ND_WD_SEEK_FULL_STROKE_TICKS  ND_WD_MS_X10_TO_TICKS(620u)

/**
 * Which card. Status bit 13 distinguishes them on a status read: the 3041
 * reads it as a constant 1, the 3038 as "read/write gate active".
 */
typedef enum
{
    ND_WD_CONTR_3041 = 0, /**< 5 1/4 inch ST506; status b13 always 1 (DEFAULT) */
    ND_WD_CONTR_3038      /**< 8 inch;          status b13 = r/w gate active   */
} nd_wd_controller;

/**
 * Seek direction, control word bit 14 (sec 3.4.5): "If bit 14 is zero, the
 * heads will move towards cylinder 0."
 */
typedef enum
{
    ND_WD_SEEK_IN  = 0, /**< bit 14 = 0: towards cylinder 0 */
    ND_WD_SEEK_OUT = 1  /**< bit 14 = 1: away from cylinder 0 */
} nd_wd_seek_dir;

/**
 * The device's phase machine. Exactly one nd_dma_request OR nd_storage_request
 * is outstanding at a time; each phase submits the next from the previous one's
 * completion callback.
 *
 * EVERY activated operation ends LATER, never inside the IOX that activated
 * it: the register write only leaves it for tick(), its last step moves it to
 * END_PENDING, and tick() ends it once the drive's time for it has passed since
 * the activation (nd100x device_winchester.c wd_end_later / wd_transfer_end).
 */
typedef enum
{
    ND_WD_PHASE_IDLE = 0,       /**< no command running                     */
    ND_WD_PHASE_START,          /**< taken, tick() is to begin it           */
    ND_WD_PHASE_STORAGE_READ,   /**< reading sectors: disk -> block_buf     */
    ND_WD_PHASE_DMA_TO_MEM,     /**< M0: block_buf -> ND memory             */
    ND_WD_PHASE_DMA_FROM_MEM,   /**< M1: ND memory -> block_buf             */
    ND_WD_PHASE_WRITE_FILL,     /**< M1: zero to the end of the last sector */
    ND_WD_PHASE_STORAGE_WRITE,  /**< writing sectors: block_buf -> disk     */
    ND_WD_PHASE_DMA_COMPARE,    /**< M3: ND memory words compared as they come */
    ND_WD_PHASE_FORMAT_FETCH,   /**< M5: address fields ND memory -> buffer */
    ND_WD_PHASE_TEST_TO_MEM,    /**< test mode M0: pattern -> ND memory     */
    ND_WD_PHASE_TEST_FROM_MEM,  /**< test mode M1/M3: ND memory -> cmp_buf  */
    ND_WD_PHASE_END_PENDING     /**< done; tick() ends it after the delay   */
} nd_wd_phase;

/**
 * One track whose address fields, as last written by M5, are not the natural
 * ones. Sec 3.4.6: each sector's field is two words,
 *     first word:  bits 15-5 zero, bit 4 bad track flag, bits 3-0 head
 *     second word: bits 15-5 cylinder, bits 4-0 sector
 * and sec 4.4 phase 2 compares it "bit for bit" on every read and write.
 * Mirrors nd100x WDTrackFormat (disk_winchester.h).
 */
typedef struct
{
    uint16_t cylinder;
    uint8_t  head;
    uint16_t field[ND_WD_MAX_SECTORS_PER_TRACK][2];
} nd_wd_track_format;

/** An activated operation: the registers as they were when it was given. */
typedef struct
{
    nd_wd_op       op;
    nd_wd_seek_dir seek_dir;
    uint8_t        unit;
    uint8_t        head;
    bool           test_mode;
    bool           bad_track;
    uint32_t       cylinder;
    uint32_t       sector;
    uint32_t       mem_addr;
    uint32_t       words;         /**< the step count for M4                 */
    uint64_t       at;            /**< when it was given                     */
} nd_wd_command;

/**
 * Instance state. Allocate it yourself; this library never allocates.
 *
 * ONE statically-allocated block data buffer (block_buf, 1024 words = the DMA
 * block cap = two Winchester sectors). A transfer larger than one block is
 * chunked block-by-block through this single buffer.
 */
typedef struct nd_winchester
{
    nd_device base;               /**< must be first */

    /* Shared engines the driver submits to (never touched directly). */
    nd_dma_engine    *dma;        /**< the single arbitrated bus master      */
    nd_storage_queue *store;      /**< the shared async block backend        */

    /* Which card. A hardware property, so NOT cleared by reset. */
    nd_wd_controller controller;

    /* --- status register flags (sec 3.5) ------------------------------- */
    bool     int_enabled;         /**< b0  controller-not-active int enabled */
    bool     err_int_enabled;     /**< b1  error interrupt enabled           */
    bool     active;              /**< b2  controller active                 */
    bool     ready_for_transfer;  /**< b3  finished with a device operation  */
    bool     rtz_violation;       /**< b5  3041: r/w attempted during RTZ    */
    bool     time_out;            /**< b6  timeout                           */
    bool     disk_fault;          /**< b7  disk fault or missing clocks      */
    bool     address_mismatch;    /**< b8  address mismatch                  */
    bool     crc_error;           /**< b9  CRC error                         */
    bool     compare_error;       /**< b10 compare error                     */
    bool     dma_channel_error;   /**< b11 FIFO over/under-run or DMA error  */
    bool     rw_gate_active;      /**< b13 on the 3038 only                  */

    bool     test_mode;           /**< control word b3                       */
    bool     bad_track;           /**< control word b15                      */

    /* --- unit selection + per-unit state -------------------------------- */
    uint8_t  selected_unit;       /**< control word b9 (0 or 1)              */
    uint8_t  head;                /**< control word b5-8                     */
    nd_wd_seek_dir seek_dir;      /**< control word b14                      */
    /* Status b14, per unit. Master clear puts every arm on cylinder 0 and on
     * cylinder (sec 3.4.8, sec 5.5); M4 and M7 drop it while the arm travels
     * (sec 3.4.5). */
    bool     on_cylinder[ND_WD_MAX_UNITS];

    /* M4 is a RELATIVE step seek (step count in the word-count register,
     * direction in control bit 14), so the controller must remember where
     * each arm is. A transfer only finds its sectors on the cylinder the arm
     * is on (sec 2.2, sec 4.4 phase 2, sec 5.5). */
    int32_t  cylinder_pos[ND_WD_MAX_UNITS];
    uint32_t seek_delay[ND_WD_MAX_UNITS]; /**< the heads travel this long, 0: they do not */
    uint64_t seek_from[ND_WD_MAX_UNITS];  /**< they left then; later: arrived then */

    /* --- bus side -> disc side ------------------------------------------ *
     * A register write may come in the middle of the disc side's work
     * (nd_bus_hal.lock). It never touches a running operation or a queue: it
     * leaves one of these. */
    bool          go_pending;     /**< an activation waits: 'go'             */
    volatile bool aborted;        /**< device clear: the operation under way *
                                   *   ends without showing in any register  */
    volatile bool no_dma;         /**< master clear: ... and moves no more words */
    nd_wd_command go;

    /* Tracks formatted with address fields other than the natural ones, per
     * unit (see nd_wd_track_format and ND_WD_MAX_FORMATTED_TRACKS). The pack
     * keeps its address fields, so master clear does NOT clear these. */
    nd_wd_track_format formats[ND_WD_MAX_UNITS][ND_WD_MAX_FORMATTED_TRACKS];
    uint8_t  format_count[ND_WD_MAX_UNITS];

    nd_wd_op device_operation;    /**< control word b11-13                   */

    /* --- register values ------------------------------------------------ */
    uint16_t memory_address;      /**< LO 16 bits                            */
    uint8_t  memory_address_hi;   /**< HI 8 bits -> a 24-bit address         */
    uint16_t word_counter;        /**< also the STEP COUNT for M4            */
    uint16_t block_address;       /**< cylinder b15-5, sector b4-0           */
    uint16_t sector_counter;      /**< not programmer visible (+2 reads 0)   */
    uint16_t cylinder;            /**< decoded from block_address b15-5      */
    uint16_t sector;              /**< decoded from block_address b4-0       */

    /* --- the upper/lower selection flip-flops (sec 3.2) ----------------- *
     * One for the write side, one for the read side. Reset by master clear,
     * device clear, a status read, and activation - all four. */
    bool     ma_write_ff;
    bool     ma_read_ff;

    /* --- the operation under way (the disc side's) ---------------------- */
    nd_wd_command cmd;            /**< as it was given                       */
    int32_t  arm;                 /**< the unit's cylinder when it began     */
    nd_wd_phase phase;            /**< current phase                         */
    uint8_t  unit;                /**< selected drive for this command       */
    nd_wd_op op;                  /**< operation latched at activation: a    */
                                  /*   later control word must not change it */
    uint64_t calls;               /**< of tick(): the time without a clock (nd_hal_now) */
    uint64_t end_from;            /**< the activation: END_PENDING lasts ... */
    uint32_t end_delay;           /**< ... this long from it                 */
    uint32_t sectors_total;       /**< sectors this transfer touches         */
    uint32_t test_index;          /**< test mode: words done (pattern phase) */
    uint32_t chunk_offset;        /**< words of the M0 chunk already handled */
    uint32_t mismatch_at;         /**< M3: first word that differed          */
    uint32_t fill_at;             /**< WRITE_FILL: next word to zero         */
    uint32_t mem_addr;            /**< running ND word address               */
    uint64_t position;            /**< running BYTE position in the media    */
    uint32_t words_left;          /**< words still to move                   */
    uint64_t geo_image_bytes;     /**< the unit size the geometry is for     */
    uint32_t geo_heads;           /**< heads per cylinder                    */
    uint32_t geo_spt;             /**< sectors per track                     */
    uint32_t geo_max_cyl;         /**< maximum cylinder count                */
    uint32_t geo_bps;             /**< bytes per sector (always 1024)        */

    /* --- buffers -------------------------------------------------------- */
    uint16_t block_buf[ND_DMA_MAX_WORDS]; /**< the ONE block data buffer     */
    uint16_t cmp_buf[ND_DMA_MAX_WORDS];   /**< DMA target of M3 / test mode  */

    /* --- request structs borrowed by the shared engines ----------------- */
    nd_dma_request     dreq;      /**< at most one DMA request in flight     */
    nd_storage_request sreq;      /**< at most one storage request in flight */
} nd_winchester;

/**
 * Initialise a Winchester controller core. Defaults to the 3041 (5 1/4 inch
 * ST506) card, whose status bit 13 reads as a constant 1.
 *
 * @param w          instance to initialise (not allocated by this call)
 * @param thumbwheel 0 -> disk system 1, base 00500 ident 001;
 *                   1 -> disk system 2, base 00510 ident 005.
 *                   Any other value is rejected (returns false).
 * @param hal        bus services (passed through to nd_device for irq_set).
 * @param ctx        HAL context passed back to every hal call.
 * @param dma        the shared DMA engine (REQUIRED - this is a DMA device).
 * @param store      the shared block storage queue (REQUIRED).
 * @return true on success, false on a NULL required argument or bad thumbwheel.
 */
bool nd_winchester_init(nd_winchester *w,
                        uint8_t thumbwheel,
                        const nd_bus_hal *hal,
                        void *ctx,
                        nd_dma_engine *dma,
                        nd_storage_queue *store);

/**
 * Select the card model at runtime (default after init is ND_WD_CONTR_3041).
 * A post-init setter for the same reason nd_smd_set_controller is one: the
 * init signature is shared by every consumer of the portable core, including
 * the equivalence-gate build. A NULL w is ignored.
 */
void nd_winchester_set_controller(nd_winchester *w, nd_wd_controller controller);

/** tick() can go on now: it waits for no DMA, no storage and not for the drive
 *  (without a clock a wait for the drive counts as work: it is tick() that lets the
 *  time pass). For a consumer that calls tick() only when there is something to do.
 *  From either side. */
bool nd_winchester_has_work(const nd_winchester *w);

/** No operation under way and none waiting for tick() to begin it. */
static inline bool nd_winchester_idle(const nd_winchester *w)
{
    return w->phase == ND_WD_PHASE_IDLE && !w->go_pending;
}

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_winchester_device(nd_winchester *w)
{
    return &w->base;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_WINCHESTER_H */
