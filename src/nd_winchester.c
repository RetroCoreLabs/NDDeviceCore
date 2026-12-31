/**************************************************************************
** ND WINCHESTER DISC CONTROLLER (3041 / 3038) - see nd_winchester.h for   **
** the register map, status-word layout, doc references and the IOX        **
** programming sequence.                                                   **
**                                                                        **
** SHAPE. A PHASE MACHINE over two shared, serialised resources: the      **
** nd_dma_engine (the one arbitrated ND bus master) and the nd_storage_   **
** queue (the async block backend). The driver NEVER touches the DMA HAL  **
** or the media directly and NEVER blocks: it submits exactly ONE request **
** and, from that request's completion callback, submits the next phase.  **
** Identical structure to nd_smd.c. tick() does one job of its own: it    **
** ends an operation that has reached END_PENDING once the end delay has  **
** run out (see wd_end_later).                                            **
**                                                                        **
** M0 READ flow:  STORAGE_READ (disk -> block_buf) -> DMA_TO_MEM          **
**                (block_buf -> ND memory), looped, then END_PENDING.     **
** M1 WRITE flow: DMA_FROM_MEM (ND memory -> block_buf) -> STORAGE_WRITE  **
**                (block_buf -> disk), looped, then END_PENDING.          **
** M2 PARITY:     STORAGE_READ only, the counters step, no memory cycle.  **
** M3 COMPARE:    STORAGE_READ -> DMA_COMPARE (ND memory -> cmp_buf,      **
**                compared with the sector words), looped.                **
** M5 FORMAT:     FORMAT_FETCH (the address fields, ND memory -> buffer). **
** Test mode M0-M3: TEST_TO_MEM / TEST_FROM_MEM against the card's own    **
**                pattern generator, no drive (sec 5.4).                  **
** Every transfer moves WHOLE sectors: a word count that ends inside a    **
** sector still reads (or writes) that sector.                            **
**                                                                        **
** AUTHORITY. ND-11.015.01 sections 2.1 and 3.1-3.5 plus 4.1 is the       **
** primary source. Ported from nd100x src/devices/winchester/             **
** device_winchester.c and disk_winchester.c, which were validated        **
** against real software: TPE CONFIGURATION detects the card at 500-507   **
** ident 1 level 11 with no errors, SINTRAN III VSX/500 M boots from a 75 **
** MB image and reads its PACK-ONE main directory, and DISC-TEMA J02      **
** PARITY-CHECK runs clean. Where nd100x itself marks a rule as inferred  **
** or guessed, its BUGS.md entry (W1-W10) is named at the point of code.  **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_winchester.h"

/* IOX register offsets from the base address. Reads land on the even offsets,
 * writes on the odd ones. UNLIKE the SMD card there is no CWR multiplex bit -
 * every offset means exactly one thing. */
enum
{
    REG_READ_MA      = 0, /* R  memory address, LO 16 first then HI 8       */
    REG_LOAD_MA      = 1, /* W  memory address, HI 8 first then LO 16       */
    REG_READ_SECTOR  = 2, /* R  not used - reads 0 (sec 3.1 table)          */
    REG_LOAD_BLOCK   = 3, /* W  block address: cylinder b15-5, sector b4-0  */
    REG_READ_STATUS  = 4, /* R  status register (READING RESETS THE FFs)    */
    REG_LOAD_CONTROL = 5, /* W  control word (GO / opcode)                  */
    REG_READ_BLOCK   = 6, /* R  block address (unconditional)               */
    REG_LOAD_WORDCNT = 7  /* W  word count / step count - SINGLE access     */
};

/* Control word bit positions (write +5), sec 3.4. */
enum
{
    CTL_ENABLE_INTERRUPT = 0,  /* interrupt when device becomes NOT active   */
    CTL_ENABLE_INT_ERR   = 1,  /* interrupt on errors                        */
    CTL_ACTIVE           = 2,  /* GO                                         */
    CTL_TEST_MODE        = 3,
    CTL_DEVICE_CLEAR     = 4,  /* clears the drive AND the controller        */
    CTL_HEAD_SHIFT       = 5,  /* bits 5-8: head number                      */
    CTL_UNIT             = 9,  /* ONE bit - hence two units maximum          */
    /* bit 10 not used                                                       */
    CTL_OP_SHIFT         = 11, /* bits 11-13: device operation               */
    CTL_DIRECTION        = 14, /* 0 = towards cylinder 0 (sec 3.4.5)         */
    CTL_BAD_TRACK        = 15
};

/* Status word bit positions, sec 3.5. */
enum
{
    ST_INT_ENABLED      = 0,
    ST_ERR_INT_ENABLED  = 1,
    ST_ACTIVE           = 2,
    ST_FINISHED         = 3,  /* "finished with a device operation" = ready  */
    ST_INCLUSIVE_OR     = 4,  /* inclusive OR of bits 5-13                   */
    ST_RTZ_VIOLATION    = 5,
    ST_TIMEOUT          = 6,
    ST_DISK_FAULT       = 7,
    ST_ADDRESS_MISMATCH = 8,
    ST_CRC_ERROR        = 9,
    ST_COMPARE_ERROR    = 10,
    ST_DMA_CHAN_ERROR   = 11,
    ST_TRACK0           = 12, /* 3041: drive's Track 000 line (TR00); see
                               * wd_status_word. "Not used" in sec 3.5.      */
    ST_CONTROLLER_ID    = 13, /* 3041: always 1;  3038: r/w gate active      */
    ST_ON_CYLINDER      = 14
    /* bit 15 always 0 - distinguishes this from the 10Mb controller         */
};

/* Words in one 1024-byte sector (sec 2.1: "512 words (1 Kbytes)"). */
#define WD_SECTOR_WORDS (ND_WD_SECTOR_BYTES / 2u)

/* First address field word, bit 4: the bad track flag (sec 3.4.6). */
#define WD_FIELD_BAD_TRACK_FLAG 0x0010u

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* --- disk geometry table (from nd100x disk_winchester.c) ---------------- *
 * The layouts of the SINTRAN disk layout table (DT014, DT021, DT023, DT028,
 * DT045, DT074): heads = SECSY/SECTR, cylinders = MAXCY+1. DT045 is the
 * Micropolis 1304 (6 heads, 9 sectors, 830 cylinders) and DT074 the Micropolis
 * 1325, the DISC-74-1 that SINTRAN boots from. EVERY Winchester drive uses
 * 1024-byte sectors - sec 2.1: "Each sector contains 512 words (1 Kbytes) of
 * data."
 *
 * The drive is chosen from the unit's image size with nd100x's rule
 * (wd_disk_type_for_size): the layout whose full size is the LARGEST one not
 * more than 2% above the file size ("a real 74 MB image is 1.2% shorter than
 * its layout"). A file smaller than every layout gets the Micropolis 1325.
 *
 * layout_cyl is the cylinder count the size rule uses; drive_cyl is the count
 * the drive then has. They differ only for the 1325: nd100x sizes it as the
 * 1022 cylinders of DT074 but gives the drive the 1024 cylinders of the
 * RetroCore model (wd_disk_set_type, WD_DISK_MICROPOLIS_1325).
 *
 * The manual's other example drives (sec 2.1: CDC-9415-5 Wren, CMI CM6640,
 * Rodime RO208) are in nd100x's type list but its size rule never picks them,
 * so they are not here. nd100x can also force a layout per unit from its
 * config file (wd_disk_preset_format); that is host configuration, not card
 * behaviour, and is not ported.
 */
typedef struct
{
    uint32_t heads;      /* heads per cylinder (tracks per cylinder) */
    uint32_t spt;        /* sectors per track                        */
    uint32_t layout_cyl; /* cylinders the size rule counts           */
    uint32_t drive_cyl;  /* cylinders the drive has                  */
    uint64_t bytes;      /* full size, by layout_cyl                 */
} wd_geometry;

/* The size is worked out by the compiler, not at every GO: see SMD_LAYOUT in
 * nd_smd.c. */
#define WD_LAYOUT(heads, spt, layout_cyl, drive_cyl) \
    { (heads), (spt), (layout_cyl), (drive_cyl),     \
      (uint64_t)(layout_cyl) * (heads) * (spt) * ND_WD_SECTOR_BYTES }

static const wd_geometry WD_GEOMETRY[] = {
    WD_LAYOUT(3, 12,  384,  384), /* DT014, DISC-14MB                          */
    WD_LAYOUT(3, 12,  605,  605), /* DT021, DISC-21MB                          */
    WD_LAYOUT(3,  9,  830,  830), /* DT023, DISC-23MB                          */
    WD_LAYOUT(3,  9, 1022, 1022), /* DT028, DISC-28MB                          */
    WD_LAYOUT(6,  9,  830,  830), /* DT045, Micropolis 1304                    */
    WD_LAYOUT(8,  9, 1022, 1024)  /* DT074, Micropolis 1325 - the DISC-74-1    */
};
#define WD_GEOMETRY_COUNT (sizeof(WD_GEOMETRY) / sizeof(WD_GEOMETRY[0]))
#define WD_GEOMETRY_1325  (WD_GEOMETRY_COUNT - 1u)

static void wd_select_geometry(nd_winchester *w, uint64_t image_bytes)
{
    size_t i;
    const wd_geometry *chosen = &WD_GEOMETRY[WD_GEOMETRY_1325];
    uint64_t best = 0;

    /* Only when the size is a new one: see smd_select_geometry in nd_smd.c. */
    if (w->geo_heads != 0u && image_bytes == w->geo_image_bytes)
        return;
    w->geo_image_bytes = image_bytes;

    for (i = 0; i < WD_GEOMETRY_COUNT; i++)
    {
        const wd_geometry *g = &WD_GEOMETRY[i];
        uint64_t size = g->bytes;

        /* at most 2% above the file */
        if (size <= image_bytes + image_bytes / 50u && size > best)
        {
            chosen = g;
            best   = size;
        }
    }

    w->geo_heads   = chosen->heads;
    w->geo_spt     = chosen->spt;
    w->geo_max_cyl = chosen->drive_cyl;
    w->geo_bps     = ND_WD_SECTOR_BYTES;
}

/* --- storage info helper ------------------------------------------------ */
static bool wd_unit_info(nd_winchester *w, uint8_t unit,
                         uint64_t *out_size, bool *out_ro, bool *out_attached)
{
    if (out_size)     *out_size = 0;
    if (out_ro)       *out_ro = false;
    if (out_attached) *out_attached = false;

    if (w->store == NULL || w->store->dev == NULL || w->store->dev->info == NULL)
        return false;

    return w->store->dev->info(w->store->dev->ctx, unit,
                               out_size, out_ro, out_attached);
}

/* --- the two sides ------------------------------------------------------ *
 * Register accesses, IDENT and master clear are the bus side and may come at any
 * moment, on another processor too; tick() and the completion callbacks are the
 * disc side. A register write that starts an operation only leaves it in 'go':
 * the disc side takes it from there. Everything a register shows is changed with
 * the lock held (nd_bus_hal.lock), and the running operation (phase, cmd, the
 * counters, the queues) is the disc side's alone. */
#define WD_LOCK(w_)          nd_hal_lock((w_)->base.hal, (w_)->base.ctx)
#define WD_UNLOCK(w_, was_)  nd_hal_unlock((w_)->base.hal, (w_)->base.ctx, (was_))

static uint64_t wd_now(const nd_winchester *w)
{
    return nd_hal_now(w->base.hal, w->base.ctx, &w->calls);
}

/* The bus side's look at the phase. The disc side goes from one to the next
 * without the lock, but to and from IDLE only with it: idle or not is sure. */
ND_UNLOCKED_LOOK static nd_wd_phase wd_look_phase(const nd_winchester *w)
{
    return w->phase;
}

/* M4 and M7 move the arm. */
static bool wd_moves_arm(nd_wd_op op)
{
    return op == ND_WD_OP_SEEK || op == ND_WD_OP_RETURN_TO_ZERO;
}

/* Status bit 14 of a unit: its heads stand still, and no seek waits to begin.
 * (Sec 3.4.5: a seek "is completed when the heads are settled over the correct
 * tracks".) A seek drops the bit in the activating register write already,
 * though the disc side starts it a little later. With the lock held. */
static void wd_show_arm(nd_winchester *w, uint32_t u)
{
    const bool waits  = w->go_pending && w->go.unit == u && wd_moves_arm(w->go.op);
    const bool begins = !w->aborted && wd_look_phase(w) == ND_WD_PHASE_START &&
                        w->cmd.unit == u && wd_moves_arm(w->cmd.op);

    w->on_cylinder[u] = w->seek_delay[u] == 0u && !waits && !begins;
}

/* --- the drive's times (nd_winchester.h; nd100x wd_seek_ticks and the rest) -- */
static uint32_t wd_seek_ticks(const nd_winchester *w, uint32_t from, uint32_t to)
{
    uint32_t       distance = (from > to) ? from - to : to - from;
    const uint32_t full     = (w->geo_max_cyl > 0u) ? w->geo_max_cyl - 1u : 0u;
    const uint32_t third    = full / 3u;

    if (distance == 0u)
        return 0u;
    if (third < 2u)
        return ND_WD_SEEK_ONE_TRACK_TICKS;
    if (distance <= third)
        return ND_WD_SEEK_ONE_TRACK_TICKS +
               ((ND_WD_SEEK_AVERAGE_TICKS - ND_WD_SEEK_ONE_TRACK_TICKS) *
                (distance - 1u)) / (third - 1u);
    if (distance > full)
        distance = full;
    return ND_WD_SEEK_AVERAGE_TICKS +
           ((ND_WD_SEEK_FULL_STROKE_TICKS - ND_WD_SEEK_AVERAGE_TICKS) *
            (distance - third)) / (full - third);
}

/* How long the drive works on `sectors` sectors from `sector` on: the first one
 * comes round, and they pass. The arm does not move; the driver seeks first (sec
 * 2.2). The pack turns all the time, so where it is follows from the clock:
 * sector 0 passes the heads at every multiple of a revolution. (nd100x works a
 * finished transfer's time out after it has moved the sector register on, so it
 * waits for the sector AFTER the transfer; here it is the first.) */
static uint32_t wd_transfer_ticks(const nd_winchester *w, uint32_t sector, uint32_t sectors)
{
    const uint32_t spt         = (w->geo_spt > 0u) ? w->geo_spt : 1u;
    const uint32_t sector_time = ND_WD_REVOLUTION_TICKS / spt;
    const uint32_t rev         = sector_time * spt;
    const uint32_t angle       = (uint32_t)(w->end_from % rev);
    const uint32_t ticks       = (sector * sector_time + rev - angle) % rev +
                                 sectors * sector_time;

    return (ticks < ND_WD_END_DELAY_TICKS) ? ND_WD_END_DELAY_TICKS : ticks;
}

/* M4 and M7: the heads leave for `cylinder`. On-cylinder drops for a moment even
 * when they are there already, as in nd100x. */
static void wd_heads_move(nd_winchester *w, uint32_t cylinder)
{
    uint32_t ticks = wd_seek_ticks(w, (uint32_t)w->arm, cylinder);
    uint32_t was;

    if (ticks < ND_WD_END_DELAY_TICKS)
        ticks = ND_WD_END_DELAY_TICKS;
    w->end_delay = ticks;

    was = WD_LOCK(w);
    if (!w->aborted)
    {
        w->cylinder_pos[w->unit] = (int32_t)cylinder;
        w->seek_from[w->unit]    = w->end_from;
        w->seek_delay[w->unit]   = ticks;
        wd_show_arm(w, w->unit);
    }
    WD_UNLOCK(w, was);
}

/* --- flip-flops (sec 3.2) ----------------------------------------------- *
 * "The upper/lower selection flip-flop is set by master clear, programmed
 * device clear, read status register or activation." All FOUR call this. */
static void wd_clear_flipflops(nd_winchester *w)
{
    w->ma_write_ff = false;
    w->ma_read_ff  = false;
}

static void wd_clear_errors(nd_winchester *w)
{
    w->rtz_violation     = false;
    w->time_out          = false;
    w->disk_fault        = false;
    w->address_mismatch  = false;
    w->crc_error         = false;
    w->compare_error     = false;
    w->dma_channel_error = false;
}

/* --- interrupt line (level 11) ------------------------------------------ */
static void wd_set_interrupt(nd_winchester *w, bool active)
{
    nd_device_set_interrupt(&w->base, active); /* uses base.int_level == 11 */
}

/*
 * The BINT11 rule, sec 4.1: "If the controller is ready for an operation
 * (status bit 3 = 1), and interrupt is enabled (status bit 0 has been set by
 * control bit 0 = 1), the interrupt signal BINT11 will be active."
 *
 * A CONDITION on the current status, not a pulse. Every place that changes
 * ready_for_transfer or int_enabled re-evaluates through here, which is what
 * makes an idle armed controller answer IDENT PL11 - the TPE CONFIGURATION
 * probe. Getting this wrong produces "No identcode found on level 11D".
 */
static void wd_update_interrupt(nd_winchester *w)
{
    wd_set_interrupt(w, w->int_enabled && w->ready_for_transfer);
}

/* --- status word assembly (sec 3.5) ------------------------------------- */

/* Bit 4 is the inclusive OR of the error bits. Bit 13 is excluded even though
 * the manual's wording says "bits 5-13": on a 3041 bit 13 is always 1, so
 * including it would make the error OR permanently set (nd100x
 * wd_read_status makes the same choice). */
static bool wd_inclusive_or(const nd_winchester *w)
{
    return w->rtz_violation || w->time_out || w->disk_fault ||
           w->address_mismatch || w->crc_error || w->compare_error ||
           w->dma_channel_error;
}

static uint16_t wd_status_word(const nd_winchester *w)
{
    uint16_t v = 0;

    if (w->int_enabled)        v |= (uint16_t)(1u << ST_INT_ENABLED);
    if (w->err_int_enabled)    v |= (uint16_t)(1u << ST_ERR_INT_ENABLED);
    if (w->active)             v |= (uint16_t)(1u << ST_ACTIVE);
    if (w->ready_for_transfer) v |= (uint16_t)(1u << ST_FINISHED);
    if (wd_inclusive_or(w))    v |= (uint16_t)(1u << ST_INCLUSIVE_OR);
    if (w->rtz_violation)      v |= (uint16_t)(1u << ST_RTZ_VIOLATION);
    if (w->time_out)           v |= (uint16_t)(1u << ST_TIMEOUT);
    if (w->disk_fault)         v |= (uint16_t)(1u << ST_DISK_FAULT);
    if (w->address_mismatch)   v |= (uint16_t)(1u << ST_ADDRESS_MISMATCH);
    if (w->crc_error)          v |= (uint16_t)(1u << ST_CRC_ERROR);
    if (w->compare_error)      v |= (uint16_t)(1u << ST_COMPARE_ERROR);
    if (w->dma_channel_error)  v |= (uint16_t)(1u << ST_DMA_CHAN_ERROR);

    /* Bit 13 is the card identity: on the 3041 it reads as a constant 1
     * ("Used to distinguish the 3038 from the 3041"); on the 3038 it is the
     * live read/write gate. */
    if (w->controller == ND_WD_CONTR_3041 || w->rw_gate_active)
        v |= (uint16_t)(1u << ST_CONTROLLER_ID);

    /* Bit 14, on cylinder. An unattached unit is a powered-off drive: it can
     * never be on cylinder. */
    {
        bool attached = false;
        if (w->store != NULL && w->store->dev != NULL && w->store->dev->info != NULL)
            (void)w->store->dev->info(w->store->dev->ctx, w->selected_unit,
                                      NULL, NULL, &attached);

        if (attached && w->on_cylinder[w->selected_unit])
            v |= (uint16_t)(1u << ST_ON_CYLINDER);

        /* Bit 12 on the 3041 is the selected drive's Track 000 line, TR00.
         * Sec 3.5 calls the bit "not used", but the logic diagrams wire it:
         * sec 7.11 (PDF page 39), 74LS244 11F pin 13 is TR00 (active high)
         * and drives DB12 (pin 7); the bit-12 latch in 11E is not connected.
         * Sec 7.9 (PDF page 37): TR00 comes from drive cable pin Ra5 through
         * receiver 25A, and a drive answers only while it is selected - US0 =
         * NOT CR9 AND TEST, US1 = CR9 AND TEST, so control bit 3 (test mode)
         * selects no drive and the line reads 0.
         *
         * A real 3041 with a Micropolis 1325 on unit 0 (trace in RetroCore
         * NDBusDiscControllerWinchester.cs): control 000011 -> 060011 (test
         * mode, no drive), 100000 -> 070010, 000000 -> 070010, 177600
         * (unit 1, no drive there) -> 020010. TR00 gives all four.
         *
         * The drive raises TR00 once its heads are settled on cylinder 0, so
         * it follows cylinder_pos (set to the target when a seek starts) and
         * on_cylinder (false while the heads travel). An unattached unit is a
         * drive that is not there: no TR00.
         *
         * The 3038 (8 inch) card takes bit 12 from a latch (sec 7.4, PDF page
         * 32) whose source is not traced (nd100x BUGS.md W10); it stays 0. */
        if (w->controller == ND_WD_CONTR_3041 && !w->test_mode && attached &&
            w->cylinder_pos[w->selected_unit] == 0 && w->on_cylinder[w->selected_unit])
            v |= (uint16_t)(1u << ST_TRACK0);
    }

    /* Bit 15 is always 0 - it is what tells this card apart from the 10Mb
     * controller. Nothing to add. */
    return v;
}

/* --- endianness: media bytes <-> ND words -------------------------------
 * For data transfers block_buf holds MEDIA bytes, big-endian words
 * (nd_media_word in nd_dma.h), same convention as nd_smd and the floppy driver.
 * The words are turned round one at a time as the DMA engine moves them. */

/* The chunk (in words) transferred this block: two sectors max. */
static uint32_t chunk_words(const nd_winchester *w)
{
    return (w->words_left < ND_DMA_MAX_WORDS) ? w->words_left : ND_DMA_MAX_WORDS;
}

/* Whole sectors the current chunk touches. Whole sectors: a word count that
 * ends inside a sector still reads (or writes) the sector it ends in (nd100x
 * wd_execute_go, "Whole sectors"; it used to be a floor division there, so
 * 100 words moved nothing). */
static uint32_t chunk_sectors(const nd_winchester *w)
{
    return (chunk_words(w) + WD_SECTOR_WORDS - 1u) / WD_SECTOR_WORDS;
}

/* --- forward decls of the phase submitters ------------------------------ */
static void wd_dma_complete(void *requester, nd_dma_request *req);
static void wd_storage_complete(void *requester, nd_storage_request *req);

/* CHS -> LBA, the same formula the SMD core uses so an image prepared for one
 * geometry reads the same way here. Sector numbering starts at 0. */
static long wd_chs_to_lba(const nd_winchester *w, int cylinder, int head, int sector)
{
    return ((long)cylinder * (long)w->geo_heads + head) * (long)w->geo_spt + sector;
}

/* --- ending an operation ------------------------------------------------ */

/*
 * End an activated operation the way the card does: LATER, through the
 * completion, never inside the IOX that activated it. The card goes active at
 * activation and only finds out about an error while it works (the address
 * compare of sec 4.4 phase 2 happens as the sectors pass under the head). The
 * SINTRAN driver reads status straight after activating and takes "not
 * active" as an error of its own (WINCHESTER:NPL, WDACT: "IF A NBIT ACTIV GO
 * CNACT % ERROR, NOT BUSY", "CONTROLLER NOT ACTIVE AFTER ACTIVATE"); an error
 * that ended the operation at once sent SINTRAN to ERRFATAL instead of into
 * its retry and recalibrate path. Ported from nd100x wd_end_later.
 *
 * The error bits are set by the caller and stay set; wd_transfer_end only
 * ends the operation. tick() calls it once the drive's time for the operation
 * (end_delay) has passed since the activation.
 */
static void wd_end_later(nd_winchester *w)
{
    w->phase = ND_WD_PHASE_END_PENDING;
}

/* The disc side sets an error bit of the operation it is working on - unless a
 * device clear has ended that operation meanwhile. */
static void wd_flag(nd_winchester *w, bool *bit)
{
    const uint32_t was = WD_LOCK(w);

    if (!w->aborted)
        *bit = true;
    WD_UNLOCK(w, was);
}

/* The operation cannot go on: the error bit, and the end after the short delay
 * (nd100x wd_end_later: IODELAY_HDD, whatever the drive had been doing). */
static void wd_fail(nd_winchester *w, bool *bit)
{
    wd_flag(w, bit);
    w->end_delay = ND_WD_END_DELAY_TICKS;
    wd_end_later(w);
}

/*
 * The completion (nd100x wd_transfer_end): the controller goes not active and
 * finished. Sec 3.5: bit 2 "controller active", bit 3 "controller finished
 * with a device operation" - an operation that ended in error has still
 * finished.
 *
 * Nothing of this shows when a device clear has ended the operation already
 * (aborted), or when the program has given the next one meanwhile.
 *
 * INTERRUPT. Only the sec 4.1 condition (ready AND control bit 0) is
 * evaluated, as nd100x does (wd_transfer_end returns interruptEnabled); control
 * bit 1 is not looked at, so an error end with only bit 1 set gives no
 * interrupt. Suspected nd100x bug, see nd100x BUGS.md: ND-11.015.01 names
 * control bit 1 "Enable interrupt on errors" (sec 3.4) and status bit 1 "Error
 * interrupt enabled" (sec 3.5), which says an error should interrupt with bit 1
 * set. ND_WINCHESTER.v in nd-120 (err_active) does take bit 1.
 */
static void wd_transfer_end(nd_winchester *w)
{
    const uint32_t was = WD_LOCK(w);

    w->phase = ND_WD_PHASE_IDLE;
    if (!w->aborted && !w->go_pending)
    {
        w->active = false;
        w->ready_for_transfer = true;
        wd_clear_flipflops(w);
        wd_update_interrupt(w);
    }
    w->aborted = false;
    w->no_dma  = false;
    wd_show_arm(w, w->unit);    /* a seek that never began leaves the arm on cylinder */
    WD_UNLOCK(w, was);
}

/* Write the running address and the residual count back into the registers,
 * as a real DMA controller leaves them (nd100x: "Write back the advanced
 * address and the residual count"). Only an operation that ran its transfer
 * does this; one that failed before or during the data phase leaves the
 * registers as loaded, as nd100x's early returns do. */
static void wd_write_back(nd_winchester *w)
{
    const uint32_t was = WD_LOCK(w);

    if (!w->aborted)
    {
        w->memory_address    = (uint16_t)(w->mem_addr & 0xFFFFu);
        w->memory_address_hi = (uint8_t)((w->mem_addr >> 16) & 0xFFu);
        w->word_counter      = (uint16_t)(w->words_left & 0xFFFFu);
    }
    WD_UNLOCK(w, was);
}

/*
 * The block address register after an operation. INFERRED from the SINTRAN
 * driver, not stated in ND-11.015.01 (nd100x BUGS.md W7, ported from
 * wd_advance_block_address): after an address mismatch the driver reads the
 * register and takes "register - 1" as the failing sector (WINCHESTER:NPL,
 * IERR: "A-1=:ADMIA % SAVE FAILING BLOCK ADDRESS"); that is only right if the
 * card has moved the register one sector past each sector it dealt with, the
 * failing one included. The sector field (bits 4-0) is advanced modulo 32; the
 * cylinder field is left alone, as the head is in the control word and the
 * driver never runs a transfer past the end of a track.
 */
static void wd_advance_block_address(nd_winchester *w, uint32_t sectors)
{
    const uint32_t was = WD_LOCK(w);

    if (!w->aborted)
    {
        uint16_t sec = (uint16_t)((w->block_address + (uint16_t)sectors) & 0x1Fu);
        w->block_address = (uint16_t)((w->block_address & ~0x1Fu) | sec);
        w->sector = sec;   /* the decoded copy follows the ONE register */
    }
    WD_UNLOCK(w, was);
}

/* A data transfer (M0-M3) ran to its end: registers back, block address on by
 * the sectors it touched, then the completion. */
static void wd_transfer_done(nd_winchester *w)
{
    wd_write_back(w);
    wd_advance_block_address(w, w->sectors_total);
    wd_end_later(w);
}

/* --- address fields (see nd_wd_track_format) ----------------------------- */

static nd_wd_track_format *wd_find_track_format(nd_winchester *w, uint8_t unit,
                                                uint32_t cylinder, uint32_t head)
{
    uint32_t i;
    for (i = 0; i < w->format_count[unit]; i++)
    {
        nd_wd_track_format *t = &w->formats[unit][i];
        if (t->cylinder == cylinder && t->head == head)
            return t;
    }
    return NULL;
}

/* The natural field of 'sector' on the track at cylinder/head. */
static void wd_natural_field(uint32_t cylinder, uint32_t head, uint32_t sector,
                             uint16_t out[2])
{
    out[0] = (uint16_t)(head & 0xFu);
    out[1] = (uint16_t)(((cylinder & 0x7FFu) << 5) | (sector & 0x1Fu));
}

/* Write Format of the track under the arm on 'head': keep the fields when they
 * are not the natural ones, forget the track when they are. Ported from nd100x
 * wd_store_track_format. 'words' holds 2 * sectors words. */
static void wd_store_track_format(nd_winchester *w, uint8_t unit,
                                  uint32_t cylinder, uint32_t head,
                                  const uint16_t *words, uint32_t sectors)
{
    bool natural = true;
    uint32_t s;
    nd_wd_track_format *t;

    for (s = 0; s < sectors; s++)
    {
        uint16_t nat[2];
        wd_natural_field(cylinder, head, s, nat);
        if (words[2u * s] != nat[0] || words[2u * s + 1u] != nat[1])
        {
            natural = false;
            break;
        }
    }

    t = wd_find_track_format(w, unit, cylinder, head);
    if (natural)
    {
        if (t != NULL)
        {
            /* Move the last entry into the freed slot. */
            *t = w->formats[unit][w->format_count[unit] - 1u];
            w->format_count[unit]--;
        }
        return;
    }

    if (t == NULL)
    {
        if (w->format_count[unit] >= ND_WD_MAX_FORMATTED_TRACKS)
        {
            /* No room: the fields are NOT kept (see ND_WD_MAX_FORMATTED_TRACKS
             * and WD-T2 in docs/limitations.md). Say so on the trace. */
            ND_TRACE3(w->base.hal, w->base.ctx, ND_TRACE_WD_FORMAT_FULL,
                      unit, cylinder, head);
            return;
        }
        t = &w->formats[unit][w->format_count[unit]++];
        t->cylinder = (uint16_t)cylinder;
        t->head     = (uint8_t)head;
    }

    for (s = 0; s < ND_WD_MAX_SECTORS_PER_TRACK; s++)
    {
        if (s < sectors)
        {
            t->field[s][0] = words[2u * s];
            t->field[s][1] = words[2u * s + 1u];
        }
        else
        {
            /* A slot M5 did not reach keeps no address the compare can match. */
            t->field[s][0] = 0xFFFFu;
            t->field[s][1] = 0xFFFFu;
        }
    }
}

/*
 * Does the controller find the address of every sector of a transfer?
 * Ported from nd100x wd_address_fields_found.
 *
 * Sec 4.4 phase 2: "read and compare address bit for bit". The heads read the
 * address fields of the track UNDER THE ARM, so a block address with another
 * cylinder finds nothing: sec 2.2, "The software driver must do a seek to the
 * correct cylinder prior to a read or write operation", and sec 5.5, "To read
 * or write on other cylinders, a seek command must be carried out".
 *
 * A field carrying the bad track flag is a mismatch too, unless control word
 * bit 15 is set (sec 2.3: "an error (status bit 8 = address mismatch) is given
 * due to the flag bit in the address field. During the next attempt(s),
 * accepting the flag bit, the first error free sector is read"; sec 3.4: "Bit
 * 15, the bad track bit, must be used to read a reallocated track").
 *
 * A transfer of several sectors goes on to the next sector and, at the end of
 * a track, to the next head (the same layout the image file has, see
 * wd_chs_to_lba). The manual does not say whether the card does that (nd100x
 * BUGS.md W3); it cannot go on to the next cylinder without a seek, so a
 * transfer that runs off the arm's cylinder ends in address mismatch.
 *
 * *found_count is the number of sectors found before the first one that was
 * not.
 */
static bool wd_address_fields_found(nd_winchester *w, uint32_t cylinder,
                                    uint32_t head, uint32_t sector,
                                    uint32_t count, bool accept_bad_track_flag,
                                    uint32_t *found_count)
{
    uint32_t n;
    *found_count = 0;

    for (n = 0; n < count; n++, (*found_count)++)
    {
        nd_wd_track_format *t;

        if ((int32_t)cylinder != w->arm)
            return false;

        t = wd_find_track_format(w, w->unit, cylinder, head);
        if (t != NULL)
        {
            uint16_t want[2];
            bool found = false;
            uint32_t s;

            wd_natural_field(cylinder, head, sector, want);
            for (s = 0; s < w->geo_spt && s < ND_WD_MAX_SECTORS_PER_TRACK; s++)
            {
                uint16_t w0 = t->field[s][0];
                if ((uint16_t)(w0 & ~WD_FIELD_BAD_TRACK_FLAG) == want[0] &&
                    t->field[s][1] == want[1])
                {
                    if ((w0 & WD_FIELD_BAD_TRACK_FLAG) != 0u && !accept_bad_track_flag)
                        return false;
                    found = true;
                    break;
                }
            }
            if (!found)
                return false;
        }

        if (++sector >= w->geo_spt)
        {
            sector = 0;
            if (++head >= w->geo_heads)
            {
                head = 0;
                cylinder++;
            }
        }
    }
    return true;
}

/* --- phase submitters ---------------------------------------------------- */

/* Submit a STORAGE_READ of the next chunk's whole sectors (disk -> block_buf). */
static void wd_start_read_chunk(nd_winchester *w)
{
    w->sreq.op          = ND_STORAGE_READ_BLOCK;
    w->sreq.unit        = w->unit;
    w->sreq.position    = w->position;
    w->sreq.buffer      = (uint8_t *)w->block_buf;
    w->sreq.byte_count  = chunk_sectors(w) * ND_WD_SECTOR_BYTES;
    w->sreq.requester   = w;
    w->sreq.on_complete = wd_storage_complete;

    w->phase = ND_WD_PHASE_STORAGE_READ;
    nd_storage_submit(w->store, &w->sreq);
}

/* --- the words of a compare ----------------------------------------------- *
 * Done one word at a time by the DMA engine as each word arrives (nd_dma.h).
 * mismatch_at keeps the first word that differed. */

/* M3: a memory word against the disk's. */
static void wd_store_compare(void *requester, nd_dma_request *req, uint32_t index,
                             uint16_t value)
{
    nd_winchester *w = (nd_winchester *)requester;
    (void)req;
    if (value != nd_media_word(w->block_buf, index) && index < w->mismatch_at)
        w->mismatch_at = index;
}

static uint16_t wd_test_pattern_word(uint32_t i);

/* Test mode M3: a memory word against the generator's. */
static void wd_store_compare_pattern(void *requester, nd_dma_request *req,
                                     uint32_t index, uint16_t value)
{
    nd_winchester *w = (nd_winchester *)requester;
    (void)req;
    if (value != wd_test_pattern_word(w->test_index + index) && index < w->mismatch_at)
        w->mismatch_at = index;
}

/* Test mode M0: the generator's word to ND memory. chunk_offset: see
 * wd_skip_failed_word. */
static uint16_t wd_fetch_pattern(void *requester, const nd_dma_request *req,
                                 uint32_t index)
{
    nd_winchester *w = (nd_winchester *)requester;
    (void)req;
    return wd_test_pattern_word(w->test_index + w->chunk_offset + index);
}

/* Submit a DMA from ND memory of the next chunk's words into 'buffer'. Used by
 * M1 (block_buf), M3 (cmp_buf), M5 and the test mode reads. 'store' is the work
 * done on each word, NULL for none. */
static void wd_start_dma_from_mem(nd_winchester *w, uint16_t *buffer,
                                  uint32_t words, nd_wd_phase phase,
                                  nd_dma_store_fn store)
{
    w->dreq.dir         = ND_DMA_FROM_MEMORY;
    w->dreq.mem_addr    = w->mem_addr;
    w->dreq.buffer      = buffer;
    w->dreq.word_count  = words;
    w->dreq.requester   = w;
    w->dreq.on_complete = wd_dma_complete;

    w->mismatch_at = words;   /* none */
    w->phase = phase;
    nd_dma_submit_guarded(w->dma, &w->dreq, NULL, store, &w->no_dma);
}

/* Submit a DMA to ND memory of the next chunk's words from block_buf (M0 and
 * test mode M0). */
static void wd_start_dma_to_mem(nd_winchester *w, nd_wd_phase phase,
                                nd_dma_fetch_fn fetch)
{
    w->dreq.dir         = ND_DMA_TO_MEMORY;
    w->dreq.mem_addr    = w->mem_addr;
    w->dreq.buffer      = w->block_buf;
    w->dreq.word_count  = chunk_words(w);
    w->dreq.requester   = w;
    w->dreq.on_complete = wd_dma_complete;

    w->chunk_offset = 0u;
    w->phase = phase;
    nd_dma_submit_guarded(w->dma, &w->dreq, fetch, NULL, &w->no_dma);
}

/* A failed memory WRITE (M0, test-mode M0): nd100x carries on. wd_execute_go
 * never checks dev_dma_write, so the word is lost, the counters step past it
 * and the transfer runs on; nothing is reported. The engine stops a request at
 * the failing word, so the rest of the chunk is submitted again from the word
 * after it. Returns false when the failing word was the last of the chunk.
 * Suspected nd100x bug, see nd100x BUGS.md: ND-11.015.01 sec 3.5 status bit 11
 * is "FIFO over/under-run or dma channel error", and nd100x does not set it
 * for a failed write. */
static bool wd_skip_failed_word(nd_winchester *w, const nd_dma_request *req)
{
    uint32_t n = chunk_words(w);

    w->chunk_offset += req->words_moved + 1u;
    if (w->chunk_offset >= n)
        return false;
    w->dreq.mem_addr   = w->mem_addr + w->chunk_offset;
    w->dreq.buffer     = w->block_buf + w->chunk_offset;
    w->dreq.word_count = n - w->chunk_offset;
    /* The same per-word work goes on from the word after the lost one. */
    nd_dma_submit_guarded(w->dma, &w->dreq, w->dreq._fetch, w->dreq._store, &w->no_dma);
    return true;
}

/* Submit a STORAGE_WRITE of the chunk's whole sectors (block_buf -> disk). */
static void wd_start_write_chunk(nd_winchester *w)
{
    w->sreq.op          = ND_STORAGE_WRITE_BLOCK;
    w->sreq.unit        = w->unit;
    w->sreq.position    = w->position;
    w->sreq.buffer      = (uint8_t *)w->block_buf;
    w->sreq.byte_count  = chunk_sectors(w) * WD_SECTOR_WORDS * 2u;
    w->sreq.requester   = w;
    w->sreq.on_complete = wd_storage_complete;

    w->phase = ND_WD_PHASE_STORAGE_WRITE;
    nd_storage_submit(w->store, &w->sreq);
}

/* Step the counters by n words and one chunk's sectors of media. */
static void wd_step_chunk(nd_winchester *w, uint32_t n, uint32_t sectors)
{
    w->mem_addr   += n;
    w->position   += (uint64_t)sectors * ND_WD_SECTOR_BYTES;
    w->words_left -= n;
}

/* --- test mode (sec 5.4) ------------------------------------------------- */

/*
 * The test mode pattern generator. Sec 5.4, "DMA Transfer In Test Mode": with
 * control word 100254 "the disk drive need not be connected", the data comes
 * "from a test pattern generator on the controller", and memory then holds
 *     1000/052525  125252  052525 ... 1776/052525  1777/125252
 * i.e. 052525 first, then the two words in turn. Ported from nd100x
 * wd_test_pattern_word.
 */
static uint16_t wd_test_pattern_word(uint32_t i)
{
    return (i & 1u) ? 0125252u : 0052525u;
}

/* Run the next test-mode chunk, or end the operation. */
static void wd_test_next(nd_winchester *w)
{
    uint32_t n;

    if (w->words_left == 0u)
    {
        /* Sec 5.4: "The status register (in X) should be: 41030" - finished,
         * error OR, CRC error (bit 9) and on cylinder. The generator's words
         * carry no valid check word, so every test mode transfer ends with CRC
         * error. (41030 has bit 13 clear; on a 3041 bit 13 always reads 1.)
         * The word count ends at 0; the block address does not move. */
        wd_flag(w, &w->crc_error);
        wd_write_back(w);
        wd_end_later(w);
        return;
    }

    n = chunk_words(w);
    switch (w->op)
    {
    case ND_WD_OP_READ:
        wd_start_dma_to_mem(w, ND_WD_PHASE_TEST_TO_MEM, wd_fetch_pattern);
        break;

    case ND_WD_OP_WRITE:
    case ND_WD_OP_COMPARE:
        /* M1 reads the words out of memory into the controller; M3 reads them
         * and compares them with the generator. */
        wd_start_dma_from_mem(w, w->cmp_buf, n, ND_WD_PHASE_TEST_FROM_MEM,
                              (w->op == ND_WD_OP_COMPARE) ? wd_store_compare_pattern
                                                          : NULL);
        break;

    case ND_WD_OP_READ_PARITY:
    default:
        /* M2: no memory cycles, the address still runs through the count
         * (nd100x steps core_address for every word of an M2 too). */
        w->mem_addr   += w->words_left;
        w->words_left  = 0;
        wd_test_next(w);
        break;
    }
}

/* A test-mode DMA chunk completed. */
static void wd_test_dma_complete(nd_winchester *w, nd_dma_request *req)
{
    uint32_t n = chunk_words(w);

    if (req->error && w->phase == ND_WD_PHASE_TEST_TO_MEM)
    {
        /* Test-mode M0, a failed memory write: as nd100x, the word is lost and
         * the pattern runs on (wd_skip_failed_word). */
        if (wd_skip_failed_word(w, req))
            return;
    }
    else if (req->error)
    {
        /* A failed memory READ is a DMA channel error (sec 3.5 bit 11). The
         * address stops at the failing word and the operation ends as a test
         * mode transfer does (nd100x: "break", then the normal write-back with
         * the word count at 0). */
        wd_flag(w, &w->dma_channel_error);
        w->mem_addr  += req->words_moved;
        w->words_left = 0;
        wd_test_next(w);
        return;
    }

    if (w->phase == ND_WD_PHASE_TEST_FROM_MEM && w->op == ND_WD_OP_COMPARE)
    {
        /* Sec 5.4: "change one word in the memory data area. Status should
         * then change to 43030" - compare error, bit 10. nd100x does not stop
         * at the mismatch in test mode; the count runs to its end. */
        if (w->mismatch_at < n)
            wd_flag(w, &w->compare_error);
    }

    w->mem_addr   += n;
    w->words_left -= n;
    w->test_index += n;
    wd_test_next(w);
}

/* --- ExecuteGO ----------------------------------------------------------- */

/* The activated operation becomes the one under way. Only with the phase idle,
 * and with the lock held. */
static void wd_take_go(nd_winchester *w)
{
    w->go_pending = false;
    w->cmd        = w->go;
    w->unit       = w->cmd.unit;
    w->op         = w->cmd.op;
    w->arm        = w->cylinder_pos[w->unit];
    w->mem_addr   = w->cmd.mem_addr;
    w->words_left = w->cmd.words;
    w->test_index = 0;
    w->end_from   = w->cmd.at;
    w->end_delay  = ND_WD_END_DELAY_TICKS;   /* unless the drive has work */
    w->phase      = ND_WD_PHASE_START;
}

/* Test mode, and an operation that uses the pattern generator instead of the drive. */
static bool wd_without_drive(const nd_winchester *w)
{
    return w->cmd.test_mode && w->op <= ND_WD_OP_COMPARE;
}

/* ExecuteGO, from tick(): the guest had loaded memory address / word count /
 * block address and written a control word with bit 2 (active);
 * wd_write_control_word kept them all in 'go', so what the registers are loaded
 * with meanwhile does not touch this operation. Ported from nd100x
 * wd_execute_go, in its order. Every path ends through wd_end_later or the
 * phase machine. */
static void wd_execute_go(nd_winchester *w)
{
    uint64_t image_bytes = 0;
    bool attached = false;
    bool read_only = false;
    long lba;

    /* --- test mode: the pattern generator, no drive (sec 5.4) ------------ *
     * Before the attach check: "the disk drive need not be connected". Only
     * the transfer operations M0-M3 use the generator; M4, M5 and M7 in test
     * mode take the normal path below. No address check is made. */
    if (wd_without_drive(w))
    {
        wd_test_next(w);
        return;
    }

    /* --- attach check ---------------------------------------------------- *
     * A unit with no image is a powered-off drive: no ready, no clocks, no
     * seek complete. The manual has no "not ready" status bit on this card
     * (unlike SMD bit 13), so every operation, the positioning ones too, ends
     * with "Disk fault or missing clocks" (sec 3.5 bit 7) - never a hang. The
     * manual does not name the bit for a seek on an absent drive (nd100x
     * BUGS.md W4). On-cylinder reads 0 because the unit is not attached. */
    if (!wd_unit_info(w, w->unit, &image_bytes, &read_only, &attached) ||
        !attached)
    {
        wd_fail(w, &w->disk_fault);
        return;
    }

    wd_select_geometry(w, image_bytes);

    /* Heads that arrived after the activation (a seek ended by a device clear):
     * the drive's time for this operation begins there. */
    if (w->end_from < w->seek_from[w->unit])
        w->end_from = w->seek_from[w->unit];

    switch (w->op)
    {
    case ND_WD_OP_SEEK:
    {
        /*
         * M4 SEEK is a RELATIVE STEP seek (sec 3.4.5): "The heads will travel
         * the number of cylinders as specified in the word count register,
         * and the direction is specified in control word bit 14", where ZERO
         * means "towards cylinder 0". The memory address and the word count
         * are left as they are.
         */
        int32_t steps = (int32_t)w->cmd.words;
        int32_t pos   = w->arm;

        if (w->cmd.seek_dir == ND_WD_SEEK_IN)
            pos -= steps;   /* bit 14 = 0: towards cylinder 0 */
        else
            pos += steps;

        /* geo_max_cyl is the number of cylinders (sec 2.1 "Cylinders total";
         * the layout table's MAXCY+1), so the last one is geo_max_cyl - 1.
         * What a real drive does when stepped past either end is not in the
         * manual (nd100x BUGS.md W5); the arm stops there and no error is
         * reported. */
        if (pos < 0)
            pos = 0;
        if ((uint32_t)pos > w->geo_max_cyl - 1u)
            pos = (int32_t)(w->geo_max_cyl - 1u);

        /* Status bit 14 "On cylinder" reads 0 while the heads travel. */
        wd_heads_move(w, (uint32_t)pos);
        wd_end_later(w);
        return;
    }

    case ND_WD_OP_RETURN_TO_ZERO:
        /* Sec 3.4.8: the disc seeks to cylinder 0 "and clears the seek error
         * bit in the unit" (the activation cleared status bit 5 with the other
         * error bits); it is not on cylinder until it has settled. */
        wd_heads_move(w, 0u);
        wd_end_later(w);
        return;

    case ND_WD_OP_READ:
    case ND_WD_OP_WRITE:
    case ND_WD_OP_READ_PARITY:
    case ND_WD_OP_COMPARE:
    case ND_WD_OP_WRITE_FORMAT:
        break;

    default:
        /* M6 never gets here: it is not activated (wd_write_control_word). */
        wd_end_later(w);
        return;
    }

    /* --- address bounds -------------------------------------------------- *
     * Head comes from control bits 5-8, cylinder and sector from the block
     * address register. Each field against the drive, as nd100x checks it:
     * geo_max_cyl is a count, so cylinder geo_max_cyl is already past the end.
     * No sector on the pack carries such an address, so the compare finds
     * none: address mismatch. The block address does not move (nd100x returns
     * before wd_advance_block_address). */
    if (w->cmd.cylinder >= w->geo_max_cyl ||
        w->cmd.head >= w->geo_heads ||
        w->cmd.sector >= w->geo_spt)
    {
        wd_fail(w, &w->address_mismatch);
        return;
    }

    /* --- write protect --------------------------------------------------- *
     * A write to a read-only image is a disk fault, and like every other
     * error exit it TERMINATES the operation so the guest never hangs. */
    if (read_only &&
        (w->op == ND_WD_OP_WRITE || w->op == ND_WD_OP_WRITE_FORMAT))
    {
        wd_fail(w, &w->disk_fault);
        return;
    }

    /* --- M5 write format (sec 3.4.6) ------------------------------------- *
     * The address fields of one track on the ARM's cylinder and the control
     * word's head, two words per sector from memory. Phase 5 of a formatted
     * sector is "write dummy data"; what that data is, the manual does not
     * say, so the image's data fields are left as they were (nd100x BUGS.md
     * W2). More fields than the track has sectors is not described either;
     * the first track's worth is used (W2). */
    if (w->op == ND_WD_OP_WRITE_FORMAT)
    {
        uint32_t sectors = w->cmd.words / 2u;
        if (sectors > w->geo_spt)
            sectors = w->geo_spt;
        /* A format writes the whole track from sector 0 round. */
        w->end_delay = wd_transfer_ticks(w, 0u, w->geo_spt);
        w->sectors_total = sectors;
        wd_start_dma_from_mem(w, w->block_buf, 2u * sectors, ND_WD_PHASE_FORMAT_FETCH,
                              NULL);
        return;
    }

    /* --- every sector's address field must be found on the arm's cylinder */
    {
        uint32_t count = (w->cmd.words + WD_SECTOR_WORDS - 1u) / WD_SECTOR_WORDS;
        uint32_t found = 0;

        if (!wd_address_fields_found(w, w->cmd.cylinder, w->cmd.head, w->cmd.sector, count,
                                     w->cmd.bad_track, &found))
        {
            /* The sectors found, plus the one that was not. */
            wd_advance_block_address(w, found + 1u);
            wd_flag(w, &w->address_mismatch);
            w->end_delay = wd_transfer_ticks(w, w->cmd.sector, found + 1u);
            wd_end_later(w);
            return;
        }
        w->sectors_total = count;
    }

    lba        = wd_chs_to_lba(w, (int)w->cmd.cylinder, (int)w->cmd.head, (int)w->cmd.sector);
    w->position = (uint64_t)lba * w->geo_bps;

    if (w->words_left == 0u)
    {
        /* Nothing to move: complete cleanly. The registers are left alone
         * (nd100x: "Nothing to move" ends before the write-back). */
        wd_end_later(w);
        return;
    }
    w->end_delay = wd_transfer_ticks(w, w->cmd.sector, w->sectors_total);

    if (w->op == ND_WD_OP_WRITE)
        wd_start_dma_from_mem(w, w->block_buf, chunk_words(w), ND_WD_PHASE_DMA_FROM_MEM,
                                  nd_dma_media_store);
    else
        wd_start_read_chunk(w);   /* M0, M2 and M3 all read the sectors */
}

/* --- completion callbacks ------------------------------------------------ */

/* A DMA request completed. Advance the phase machine. */
static void wd_dma_complete(void *requester, nd_dma_request *req)
{
    nd_winchester *w = (nd_winchester *)requester;

    if (nd_look_flag(&w->aborted))
    {
        wd_transfer_end(w);         /* a device clear ended the operation */
        return;
    }

    if (w->phase == ND_WD_PHASE_TEST_TO_MEM || w->phase == ND_WD_PHASE_TEST_FROM_MEM)
    {
        wd_test_dma_complete(w, req);
        return;
    }

    if (req->error && w->phase == ND_WD_PHASE_DMA_TO_MEM)
    {
        /* M0, a failed memory write: as nd100x, the word is lost and the
         * transfer runs on (wd_skip_failed_word). When it was the last word of
         * the chunk, the chunk ends normally below. */
        if (wd_skip_failed_word(w, req))
            return;
    }
    else if (req->error)
    {
        /* A bus error on a memory READ is a channel error (status bit 11:
         * "FIFO over/under-run or dma channel error"); nd100x sets
         * dmaChannelError when dev_dma_read fails. */
        if (w->phase == ND_WD_PHASE_DMA_COMPARE)
        {
            wd_flag(w, &w->dma_channel_error);
            /* nd100x M3: "break" out of the compare and carry on to the
             * normal write-back, so the address stops at the failing word and
             * the count holds the rest; the block address moves on by the
             * whole transfer. */
            w->mem_addr   += req->words_moved;
            w->words_left -= req->words_moved;
            wd_transfer_done(w);
            return;
        }

        /* M0, M1 and M5: the operation ends with the registers as loaded
         * (nd100x returns before its write-back). nd100x cannot fail a memory
         * WRITE, so the M0 case has no counterpart there. */
        wd_fail(w, &w->dma_channel_error);
        return;
    }

    switch (w->phase)
    {
    case ND_WD_PHASE_DMA_TO_MEM:
        wd_step_chunk(w, chunk_words(w), chunk_sectors(w));
        if (w->words_left > 0)
            wd_start_read_chunk(w);
        else
            wd_transfer_done(w);
        break;

    case ND_WD_PHASE_DMA_COMPARE:
    {
        /* Sec 3.4.4: "the controller compares the data read from the disc and
         * data from the computer memory bit by bit. Mismatch causes compare
         * error, status bit 10, to be set." nd100x stops at the first
         * difference: the address stays at that word and the count holds the
         * words from it on; the block address still moves on by the whole
         * transfer. */
        uint32_t n = chunk_words(w);
        if (w->mismatch_at < n)
        {
            wd_flag(w, &w->compare_error);
            w->mem_addr   += w->mismatch_at;
            w->words_left -= w->mismatch_at;
            wd_transfer_done(w);
            return;
        }
        wd_step_chunk(w, n, chunk_sectors(w));
        if (w->words_left > 0)
            wd_start_read_chunk(w);
        else
            wd_transfer_done(w);
        break;
    }

    case ND_WD_PHASE_DMA_FROM_MEM:
    {
        /* One M1 chunk came from ND memory. The sector is written WHOLE: what
         * the card writes after the last word of a count that ends inside a
         * sector is not in the manual (nd100x BUGS.md W6); zero is used. */
        w->fill_at = chunk_words(w);
        if (w->fill_at < chunk_sectors(w) * WD_SECTOR_WORDS)
            w->phase = ND_WD_PHASE_WRITE_FILL;   /* tick(): a few at a time */
        else
            wd_start_write_chunk(w);
        break;
    }

    case ND_WD_PHASE_FORMAT_FETCH:
    {
        /* M5: the fields are in block_buf. Keep them against the arm's
         * cylinder and the head of the GO; then the memory address and the
         * word count step past them (nd100x). The block address does not
         * move. */
        uint32_t sectors = w->sectors_total;
        wd_store_track_format(w, w->unit, (uint32_t)w->arm,
                              w->cmd.head, w->block_buf, sectors);
        w->mem_addr   += 2u * sectors;
        w->words_left  = (uint16_t)(w->words_left - 2u * sectors);
        wd_write_back(w);
        wd_end_later(w);
        break;
    }

    default:
        break;
    }
}

/* A storage request completed. Advance the phase machine. */
static void wd_storage_complete(void *requester, nd_storage_request *req)
{
    nd_winchester *w = (nd_winchester *)requester;

    if (nd_look_flag(&w->aborted))
    {
        wd_transfer_end(w);         /* a device clear ended the operation */
        return;
    }

    switch (w->phase)
    {
    case ND_WD_PHASE_STORAGE_READ:
        if (req->error)
        {
            /* The drive could not deliver the sectors: "Disk fault or missing
             * clocks" (sec 3.5 bit 7), as nd100x reports a failed block read
             * (wd_execute_go: blocks_read != block_counter -> diskFault). The
             * registers stay as loaded. */
            wd_fail(w, &w->disk_fault);
            break;
        }

        if (w->op == ND_WD_OP_READ_PARITY)
        {
            /* M2, sec 3.4.3: "No data transfer to the computer memory is
             * performed." No memory cycles, but the address and word counters
             * still run through the sectors as the data passes the FIFO. Not
             * stated in the manual (nd100x BUGS.md W8); DISC-TEMA J02
             * PARITY-CHECK, the card's checkout (sec 5.6), reads the memory
             * address back after every M2 and reports "Memory address Register
             * not as expected" when it has not moved. The CRC check itself is
             * not modelled: the image holds no check words. */
            wd_step_chunk(w, chunk_words(w), chunk_sectors(w));
            if (w->words_left > 0)
                wd_start_read_chunk(w);
            else
                wd_transfer_done(w);
            break;
        }

        if (w->op == ND_WD_OP_COMPARE)
        {
            /* M3: read the same words from ND memory into cmp_buf. */
            wd_start_dma_from_mem(w, w->cmp_buf, chunk_words(w), ND_WD_PHASE_DMA_COMPARE,
                                  wd_store_compare);
            break;
        }

        wd_start_dma_to_mem(w, ND_WD_PHASE_DMA_TO_MEM, nd_dma_media_fetch);
        break;

    case ND_WD_PHASE_STORAGE_WRITE:
        if (req->error)
        {
            wd_fail(w, &w->disk_fault);
            break;
        }
        wd_step_chunk(w, chunk_words(w), chunk_sectors(w));
        if (w->words_left > 0)
            wd_start_dma_from_mem(w, w->block_buf, chunk_words(w), ND_WD_PHASE_DMA_FROM_MEM,
                                  nd_dma_media_store);
        else
            wd_transfer_done(w);
        break;

    default:
        break;
    }
}

/* --- register writes ----------------------------------------------------- */

/*
 * Load memory address (+1): TWO accesses, HI 8 bits first then LO 16, via the
 * write flip-flop (sec 3.2). This is one half of the two-access/one-access
 * split that identifies the card - see the header.
 */
static void wd_write_memory_address(nd_winchester *w, uint16_t value)
{
    if (w->ma_write_ff)
    {
        w->memory_address = value;                        /* second: LO 16  */
        w->ma_write_ff = false;
    }
    else
    {
        w->memory_address_hi = (uint8_t)(value & 0xFFu);  /* first: HI 8    */
        w->ma_write_ff = true;
    }
}

/* Load control word (+5): the GO / opcode register, sec 3.4. */
static void wd_write_control_word(nd_winchester *w, uint16_t value)
{
    bool activate;

    w->int_enabled     = bit_set(value, CTL_ENABLE_INTERRUPT);
    w->err_int_enabled = bit_set(value, CTL_ENABLE_INT_ERR);
    w->test_mode       = bit_set(value, CTL_TEST_MODE);
    w->bad_track       = bit_set(value, CTL_BAD_TRACK);

    w->head          = (uint8_t)((value >> CTL_HEAD_SHIFT) & 0x0Fu);   /* b5-8  */
    w->selected_unit = (uint8_t)((value >> CTL_UNIT) & 0x01u);         /* b9    */
    w->device_operation = (nd_wd_op)((value >> CTL_OP_SHIFT) & 0x07u); /* b11-13 */

    /* Sec 3.4.5: "If bit 14 is zero, the heads will move towards cylinder 0." */
    w->seek_dir = bit_set(value, CTL_DIRECTION) ? ND_WD_SEEK_OUT : ND_WD_SEEK_IN;

    /*
     * Device clear (bit 4). Sec 3.4: "To clear the disk drive, it may be
     * necessary to execute two consecutive device clear before reading a
     * correct status."
     *
     * Processed INLINE - it must NOT return early, because a single control
     * word may carry device clear AND the interrupt enable together, which is
     * how a probe usually opens. Returning early there swallows the interrupt
     * update below and the card never answers IDENT. Same structure as the
     * paper-tape reader (nd_char.c / devicePapertape.c: "processed inline,
     * does NOT break").
     */
    if (bit_set(value, CTL_DEVICE_CLEAR))
    {
        w->active = false;
        wd_clear_errors(w);
        wd_clear_flipflops(w);

        w->memory_address    = 0;
        w->memory_address_hi = 0;
        w->word_counter      = 0;
        w->sector_counter    = 0;
        /* The block address is NOT cleared. The SINTRAN driver's error routine
         * gives a device clear and then reads the block address register to
         * find the failing sector (WINCHESTER:NPL, IERR: "IOXIN LCON % DEVICE
         * CLEAR" ... "IOXIN RDAD % READ LAST DISK ADDRESS"); a register
         * cleared by the device clear would always give it sector 0 of
         * cylinder 0. Master clear (wd_reset) does clear it. Ported from
         * nd100x wd_device_clear. */

        wd_set_interrupt(w, false);

        /* An operation not begun is gone. One under way is given up: the disc
         * side finds out at its next step, and nothing of it shows any more - it
         * must not end the operation given after this clear. A sector or DMA
         * block already started still runs to its end first. Heads on their way
         * arrive all the same; status bit 14 is 0 until then. (In nd100x the
         * cleared operation's end still comes: "finished", and an interrupt if
         * enabled, in the middle of whatever was given since.) */
        w->go_pending = false;
        if (wd_look_phase(w) != ND_WD_PHASE_IDLE)
            w->aborted = true;
        wd_show_arm(w, w->go.unit);
        wd_show_arm(w, w->selected_unit);
    }

    /* Activation (bit 2). Sec 3.4: every device operation code is activated by
     * loading the code together with the activate bit, EXCEPT M6, which must
     * not be activated. */
    activate = bit_set(value, CTL_ACTIVE);

    if (activate && w->device_operation != ND_WD_OP_LOAD_CTRL_BITS)
    {
        /* Activation is one of the four flip-flop reset conditions (sec 3.2). */
        wd_clear_flipflops(w);

        w->active = true;
        w->ready_for_transfer = false;
        wd_clear_errors(w);

        /* Sec 4.1 states BINT11 as a condition on the CURRENT status - ready
         * (bit 3) AND enabled (bit 0). Activation drops bit 3, so the line
         * drops with it and returns at completion. Without this, an interrupt
         * armed before the operation stays asserted for the whole transfer. */
        wd_set_interrupt(w, false);

        /* The registers as they are now; tick() begins the operation. Nothing
         * a register shows depends on what it finds out there, but for "on
         * cylinder", which a seek drops at once: a driver may look for it right
         * after the activate. */
        w->go.op        = w->device_operation;
        w->go.unit      = w->selected_unit;
        w->go.test_mode = w->test_mode;
        w->go.bad_track = w->bad_track;
        w->go.seek_dir  = w->seek_dir;
        w->go.head      = w->head;
        w->go.cylinder  = w->cylinder;
        w->go.sector    = w->sector;
        w->go.mem_addr  = ((uint32_t)w->memory_address_hi << 16) | w->memory_address;
        w->go.words     = w->word_counter;
        w->go.at        = wd_now(w);
        w->go_pending   = true;
        wd_show_arm(w, w->go.unit);
        return;
    }

    /*
     * A control word that does NOT activate: status bit 3 goes to 1 and the
     * sec 4.1 condition is re-evaluated. This is what makes TPE CONFIGURATION
     * find the card. NOTE: done even while an operation is still running,
     * exactly as nd100x does (wd_write, the non-activating path); see the
     * WD-T4 in docs/limitations.md, "active and finished at once".
     */
    w->ready_for_transfer = true;
    wd_update_interrupt(w);
}

/* --- device vtable ------------------------------------------------------- */

/* No operation: the working fields as at power-up. */
static void wd_forget_command(nd_winchester *w)
{
    w->phase         = ND_WD_PHASE_IDLE;
    w->aborted       = false;
    w->no_dma        = false;
    w->unit          = 0;
    w->op            = ND_WD_OP_READ;
    w->arm           = 0;
    w->end_from      = 0;
    w->end_delay     = ND_WD_END_DELAY_TICKS;
    w->sectors_total = 0;
    w->test_index    = 0;
    w->mem_addr      = 0;
    w->position      = 0;
    w->words_left    = 0;
    w->geo_image_bytes = 0;
    w->geo_heads     = 0;      /* 0: none chosen yet */
    w->geo_spt       = 0;
    w->geo_max_cyl   = 0;
    w->geo_bps       = ND_WD_SECTOR_BYTES;
}

static void wd_reset(nd_device *dev)
{
    nd_winchester *w = (nd_winchester *)dev;
    uint32_t u;

    w->int_enabled        = false;
    w->err_int_enabled    = false;
    w->active             = false;
    w->ready_for_transfer = false;
    w->test_mode          = false;
    w->bad_track          = false;
    w->rw_gate_active     = false;

    wd_clear_errors(w);
    wd_clear_flipflops(w);   /* master clear is reset condition #1 (sec 3.2) */

    w->selected_unit = 0;
    w->head          = 0;
    w->seek_dir      = ND_WD_SEEK_IN;

    /* Master clear returns every drive's heads to cylinder 0: sec 3.4.8,
     * "Return to zero by pushing the master clear button", and sec 5.5,
     * "Pushing Master Clear will position the heads to cylinder 0". So both
     * arms are at 0 and ON CYLINDER, which is why the status after master
     * clear reads 060000 on a 3041 with a pack mounted; a mass-storage load
     * of block 0 then finds its sector without a seek. Ported from nd100x
     * wd_reset. The track format tables are the pack's and are NOT cleared. */
    for (u = 0; u < ND_WD_MAX_UNITS; u++)
    {
        w->on_cylinder[u]  = true;
        w->cylinder_pos[u] = 0;
        w->seek_delay[u]   = 0;
    }

    w->device_operation = ND_WD_OP_READ;

    w->memory_address    = 0;
    w->memory_address_hi = 0;
    w->word_counter      = 0;
    w->block_address     = 0;
    w->sector_counter    = 0;
    w->cylinder          = 0;
    w->sector            = 0;

    w->go_pending = false;

    /* The fields of the running operation belong to the disc side, and a master
     * clear may come in the middle of its work. An operation under way is given
     * up, as at a device clear, and here it moves no more words either: after a
     * master clear nothing of it may reach ND memory. */
    if (wd_look_phase(w) != ND_WD_PHASE_IDLE)
    {
        w->aborted = true;
        w->no_dma  = true;
    }
    else
    {
        wd_forget_command(w);
    }

    nd_device_clear_interrupt(dev, dev->int_level);
}

/* Words zeroed per tick in WRITE_FILL: well under 1 us, so the bus loop is
 * never held (see nd_dma.h). */
#define WD_FILL_WORDS_PER_TICK 16u

static uint16_t wd_tick(nd_device *dev)
{
    nd_winchester *w = (nd_winchester *)dev;
    uint32_t u, was;
    uint64_t now;
    bool     arm_travels;

    w->calls++;

    /* The drives: heads arrive when their seek time has run out. And the next
     * operation, when none is under way. */
    was = WD_LOCK(w);
    now = wd_now(w);            /* with the lock: no delay began after this */
    for (u = 0; u < ND_WD_MAX_UNITS; u++)
    {
        if (w->seek_delay[u] > 0u && now - w->seek_from[u] >= w->seek_delay[u])
        {
            w->seek_delay[u] = 0u;
            w->seek_from[u]  = now;     /* from now on: when they arrived */
            wd_show_arm(w, u);
        }
    }
    if (w->go_pending && w->phase == ND_WD_PHASE_IDLE)
        wd_take_go(w);
    arm_travels = w->seek_delay[w->unit] > 0u;
    WD_UNLOCK(w, was);

    /* A device clear, and nothing in the queues to wait for: out at once. (With
     * something in them the completion callbacks do it.) */
    if (nd_look_flag(&w->aborted) && !w->dreq._queued && !w->sreq._queued)
    {
        wd_transfer_end(w);
        return nd_look_16(&dev->interrupt_bits);
    }

    if (w->phase == ND_WD_PHASE_START)
    {
        /* A device clear has ended a seek whose heads are still on their way: the
         * drive can do nothing before they have settled. */
        if (!arm_travels || wd_without_drive(w))
            wd_execute_go(w);
    }

    /* Data movement happens in the DMA/storage completion callbacks. The tick
     * ends an operation that has waited its end delay
     * (nd100x dev_tick_io_delay -> wd_transfer_end). */

    /* M1: zero for the rest of a sector the word count did not fill. */
    if (w->phase == ND_WD_PHASE_WRITE_FILL)
    {
        uint32_t end = chunk_sectors(w) * WD_SECTOR_WORDS;
        uint32_t i;
        for (i = 0; i < WD_FILL_WORDS_PER_TICK && w->fill_at < end; i++)
            w->block_buf[w->fill_at++] = 0u;
        if (w->fill_at >= end)
            wd_start_write_chunk(w);
    }

    if (w->phase == ND_WD_PHASE_END_PENDING &&
        now - w->end_from >= w->end_delay)
        wd_transfer_end(w);

    return nd_look_16(&dev->interrupt_bits);
}

/* The drive is through with it - or there is no clock, and tick() must be called
 * for time to pass. */
ND_UNLOCKED_LOOK static bool wd_time_is_up(const nd_winchester *w, uint64_t from, uint32_t delay)
{
    return w->base.hal == NULL || w->base.hal->ticks == NULL ||
           w->base.hal->ticks(w->base.ctx) - from >= delay;
}

ND_UNLOCKED_LOOK bool nd_winchester_has_work(const nd_winchester *w)
{
    uint32_t u;

    if (w == NULL)
        return false;
    for (u = 0; u < ND_WD_MAX_UNITS; u++)
        if (w->seek_delay[u] > 0u && wd_time_is_up(w, w->seek_from[u], w->seek_delay[u]))
            return true;
    if (w->aborted && !w->dreq._queued && !w->sreq._queued)
        return true;
    switch (w->phase)
    {
    case ND_WD_PHASE_IDLE:
        return w->go_pending;
    case ND_WD_PHASE_START:
        /* it may wait for the heads: the loop above says when they are there */
        return w->seek_delay[w->unit] == 0u || wd_without_drive(w);
    case ND_WD_PHASE_WRITE_FILL:
        return true;
    case ND_WD_PHASE_END_PENDING:
        return wd_time_is_up(w, w->end_from, w->end_delay);
    default:
        return false;
    }
}

static uint16_t wd_read(nd_device *dev, uint32_t address)
{
    nd_winchester *w = (nd_winchester *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_READ_MA:
        /*
         * Reads come back in the OPPOSITE order to the writes: LO 16 first,
         * then HI 8 (sec 3.2). The asymmetry against wd_write_memory_address
         * is deliberate and is in the manual.
         */
        if (!w->ma_read_ff)
        {
            w->ma_read_ff = true;
            return w->memory_address;
        }
        w->ma_read_ff = false;
        return (uint16_t)w->memory_address_hi;

    case REG_READ_SECTOR:
        /* Sec 3.1 IOX table: "IOX 502  Not used". There is no programmer-
         * visible sector counter on this card - the "sector counters" named
         * in the hardware description are internal to the drive interface.
         * Reads return 0, the same as the write-only registers. Both this
         * core and nd100x modelled a readable counter here until the
         * cross-check trace forced a look at the manual. */
        return 0;

    case REG_READ_STATUS:
    {
        /* Reading the status register is flip-flop reset condition #3
         * (sec 3.2). NOTE there is deliberately NO "no unit selected"
         * gate here: the status register must stay readable at all times,
         * or a probe cannot tell an absent card from an idle one. */
        uint16_t v = wd_status_word(w);
        wd_clear_flipflops(w);
        return v;
    }

    case REG_READ_BLOCK:
        /* Sec 3.1 IOX table: "IOX 506  Read Block (disk) address register",
         * with NO test-mode qualifier - so it reads back unconditionally.
         * nd100x gated this on test mode; the cross-check trace caught the
         * divergence and the manual settled it in favour of no gate. */
        return w->block_address;

    default:
        /* +1, +3, +5, +7 are write-only - reads return 0. */
        return 0;
    }
}

static void wd_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_winchester *w = (nd_winchester *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_LOAD_MA:
        wd_write_memory_address(w, value);
        break;

    case REG_LOAD_BLOCK:
        /* Sec 3.3: cylinder in bits 15-5, sector in bits 4-0. */
        w->block_address = value;
        w->cylinder = (uint16_t)((value >> 5) & 0x07FFu);
        w->sector   = (uint16_t)(value & 0x001Fu);
        break;

    case REG_LOAD_CONTROL:
        wd_write_control_word(w, value);
        break;

    case REG_LOAD_WORDCNT:
        /*
         * SINGLE access - this is the register that differs from the 15 MHz
         * SMD card, and the reason the ND-120 mass-load microcode works here:
         * it writes the word count once, with 002000 (1024 words). For M4 the
         * same register carries the STEP COUNT (sec 3.4.5).
         */
        w->word_counter = value;
        break;

    default:
        /* +0, +2, +4, +6 are read-only - ignore writes. */
        break;
    }
}

static uint16_t wd_ident(nd_device *dev, uint16_t level)
{
    nd_winchester *w = (nd_winchester *)dev;

    /*
     * Answer ONLY with a pending interrupt on the queried level; otherwise 0
     * so the daisy chain passes on. Level 11 is shared with the floppy
     * (ident 021) and the SMD card (ident 017), so testing the pending bit
     * rather than the level number is what keeps this card from stealing
     * their IDENT.
     */
    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
        return 0;

    w->int_enabled = false;
    nd_device_clear_interrupt(dev, level);
    return dev->ident_code;
}

static const nd_device_vt WD_VT = {
    wd_reset,
    wd_tick,
    wd_read,
    wd_write,
    wd_ident
};

void nd_winchester_set_controller(nd_winchester *w, nd_wd_controller controller)
{
    if (w == NULL)
        return;
    w->controller = controller;
}

bool nd_winchester_init(nd_winchester *w,
                        uint8_t thumbwheel,
                        const nd_bus_hal *hal,
                        void *ctx,
                        nd_dma_engine *dma,
                        nd_storage_queue *store)
{
    uint32_t u;

    if (w == NULL || dma == NULL || store == NULL)
        return false;

    w->base.vt  = &WD_VT;
    w->base.hal = hal;
    w->base.ctx = ctx;
    w->base.interrupt_bits = 0;
    w->base.int_level = (uint16_t)ND_WD_INT_LEVEL;

    /* Thumbwheel decode, sec 3.1 (octal). "Disk system 2: add 10 octal to the
     * addresses, ident code 5." Only two disk systems exist. */
    switch (thumbwheel)
    {
    case 0:
        w->base.ident_code    = 001;  /* octal */
        w->base.start_address = 0500; /* o500..o507 - SAME BLOCK AS THE CDC  */
        w->base.end_address   = 0507; /* cartridge disc: one card or the other */
        break;

    case 1:
        w->base.ident_code    = 005;
        w->base.start_address = 0510; /* o510..o517 */
        w->base.end_address   = 0517;
        break;

    default:
        return false;
    }

    w->dma   = dma;
    w->store = store;

    /* The engines refuse a request that is already marked queued. The caller's
     * memory may hold anything, so say it here: no request is queued yet. */
    w->dreq._queued = false;
    w->sreq._queued = false;
    w->calls        = 0;
    w->go.unit      = 0;
    wd_forget_command(w);

    /* Default card: the 3041 (5 1/4 inch ST506), whose status bit 13 reads as
     * a constant 1. Set here, not in wd_reset: which card this is, is a
     * hardware property and must survive MASTER CLEAR. */
    w->controller = ND_WD_CONTR_3041;

    /* No track carries formatted address fields yet. Cleared here, not in
     * wd_reset: they belong to the pack, which a master clear does not
     * touch. */
    for (u = 0; u < ND_WD_MAX_UNITS; u++)
    {
        w->format_count[u] = 0;
        w->seek_from[u]    = 0;
    }

    wd_reset(&w->base);
    return true;
}
