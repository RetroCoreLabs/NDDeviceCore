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
** tick() does no work of its own. Identical structure to nd_smd.c.       **
**                                                                        **
** M0 READ flow:  STORAGE_READ (disk -> block_buf) -> DMA_TO_MEM          **
**                (block_buf -> ND memory), looped, then FinishOperation. **
** M1 WRITE flow: DMA_FROM_MEM (ND memory -> block_buf) -> STORAGE_WRITE  **
**                (block_buf -> disk), looped, then FinishOperation.      **
**                                                                        **
** AUTHORITY. ND-11.015.01 sections 2.1 and 3.1-3.5 plus 4.1 is the       **
** primary source. Ported from nd100x src/devices/winchester/, which was  **
** validated against real software: TPE CONFIGURATION detects the card at **
** 500-507 ident 1 level 11 with no errors, and SINTRAN III VSX/500 M     **
** boots from a 75 MB image and reads its PACK-ONE main directory.        **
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
    REG_READ_SECTOR  = 2, /* R  sector counter                              */
    REG_LOAD_BLOCK   = 3, /* W  block address: cylinder b15-5, sector b4-0  */
    REG_READ_STATUS  = 4, /* R  status register (READING RESETS THE FFs)    */
    REG_LOAD_CONTROL = 5, /* W  control word (GO / opcode)                  */
    REG_READ_BLOCK   = 6, /* R  block address (test mode only)              */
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
    /* bit 12 always 0                                                       */
    ST_CONTROLLER_ID    = 13, /* 3041: always 1;  3038: r/w gate active      */
    ST_ON_CYLINDER      = 14
    /* bit 15 always 0 - distinguishes this from the 10Mb controller         */
};

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* --- disk geometry table (from nd100x diskWinchester.c) ------------------ *
 * The five example drives tabulated in ND-11.015.01 sec 2.1 plus the
 * Micropolis 1325 (the DISC-74-1, which SINTRAN boots from today). EVERY
 * Winchester drive uses 1024-byte sectors - sec 2.1: "Each sector contains 512
 * words (1 Kbytes) of data." As in nd_smd, the drive is auto-detected from the
 * unit's image size: pick the SMALLEST geometry whose capacity holds the image.
 */
typedef struct
{
    uint32_t heads;     /* heads per cylinder (tracks per cylinder) */
    uint32_t spt;       /* sectors per track                        */
    uint32_t cylinders; /* maximum cylinder count                   */
} wd_geometry;

/* Ordered smallest -> largest CAPACITY so the first fit is the tightest one.
 * Capacities: 32.1 MB, 35.4 MB, 45.9 MB, 47.2 MB, 75.5 MB. */
static const wd_geometry WD_GEOMETRY[] = {
    {  5,  9,  697 }, /* CDC-9415-5 Wren                              */
    {  6,  9,  640 }, /* CMI CM6640                                   */
    {  6,  9,  830 }, /* Micropolis 1304                              */
    {  8,  9,  640 }, /* Rodime RO208                                 */
    {  8,  9, 1024 }  /* Micropolis 1325 - the DISC-74-1, 75.5 MB     */
};
#define WD_GEOMETRY_COUNT (sizeof(WD_GEOMETRY) / sizeof(WD_GEOMETRY[0]))

static uint64_t wd_geometry_bytes(const wd_geometry *g)
{
    return (uint64_t)g->heads * g->spt * g->cylinders * ND_WD_SECTOR_BYTES;
}

static void wd_select_geometry(nd_winchester *w, uint64_t image_bytes)
{
    size_t i;
    const wd_geometry *chosen = &WD_GEOMETRY[WD_GEOMETRY_COUNT - 1u];

    for (i = 0; i < WD_GEOMETRY_COUNT; i++)
    {
        if (image_bytes <= wd_geometry_bytes(&WD_GEOMETRY[i]))
        {
            chosen = &WD_GEOMETRY[i];
            break;
        }
    }

    w->geo_heads   = chosen->heads;
    w->geo_spt     = chosen->spt;
    w->geo_max_cyl = chosen->cylinders;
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

/* Bit 4 is the inclusive OR of the error bits 5-13. */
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
    }

    /* Bit 12 and bit 15 are always 0 - bit 15 is what tells this card apart
     * from the 10Mb controller. Nothing to add. */
    return v;
}

/* --- endianness: media bytes <-> ND words -------------------------------
 * Same big-endian convention as nd_smd and the floppy driver: ND word i ==
 * (byte[2i] << 8) | byte[2i+1]. Converted IN PLACE inside block_buf. */
static void pack_bytes_to_words(nd_winchester *w, uint32_t words)
{
    uint8_t *b = (uint8_t *)w->block_buf;
    uint32_t i;
    for (i = 0; i < words; i++)
        w->block_buf[i] = (uint16_t)(((uint16_t)b[2u * i] << 8) | b[2u * i + 1u]);
}

static void unpack_words_to_bytes(nd_winchester *w, uint32_t words)
{
    uint8_t *b = (uint8_t *)w->block_buf;
    uint32_t i;
    for (i = 0; i < words; i++)
    {
        uint16_t x = w->block_buf[i];
        b[2u * i]      = (uint8_t)(x >> 8);
        b[2u * i + 1u] = (uint8_t)(x & 0xFFu);
    }
}

/* The chunk (in words) transferred this block: two sectors max. */
static uint32_t chunk_words(const nd_winchester *w)
{
    return (w->words_left < ND_DMA_MAX_WORDS) ? w->words_left : ND_DMA_MAX_WORDS;
}

/* --- forward decls of the phase submitters ------------------------------ */
static void wd_dma_complete(void *requester, nd_dma_request *req);
static void wd_storage_complete(void *requester, nd_storage_request *req);
static void wd_finish_operation(nd_winchester *w);
static void wd_handle_error(nd_winchester *w);

/* CHS -> LBA, the same formula the SMD core uses so an image prepared for one
 * geometry reads the same way here. Sector numbering starts at 0. */
static long wd_chs_to_lba(const nd_winchester *w, int cylinder, int head, int sector)
{
    return ((long)cylinder * (long)w->geo_heads + head) * (long)w->geo_spt + sector;
}

/* Submit a STORAGE_READ of the next block (M0: disk -> block_buf). */
static void wd_start_read_chunk(nd_winchester *w)
{
    uint32_t n = chunk_words(w);

    w->sreq.op          = ND_STORAGE_READ_BLOCK;
    w->sreq.unit        = w->unit;
    w->sreq.position    = w->position;
    w->sreq.buffer      = (uint8_t *)w->block_buf;
    w->sreq.byte_count  = n * 2u;
    w->sreq.requester   = w;
    w->sreq.on_complete = wd_storage_complete;

    w->phase = ND_WD_PHASE_STORAGE_READ;
    nd_storage_submit(w->store, &w->sreq);
}

/* Submit a DMA_FROM_MEM of the next block (M1: ND memory -> block_buf). */
static void wd_start_write_chunk(nd_winchester *w)
{
    uint32_t n = chunk_words(w);

    w->dreq.dir         = ND_DMA_FROM_MEMORY;
    w->dreq.mem_addr    = w->mem_addr;
    w->dreq.buffer      = w->block_buf;
    w->dreq.word_count  = n;
    w->dreq.requester   = w;
    w->dreq.on_complete = wd_dma_complete;

    w->phase = ND_WD_PHASE_DMA_FROM_MEM;
    nd_dma_submit(w->dma, &w->dreq);
}

/* Leave the address / count registers in their end-of-transfer state: address
 * advanced by the words moved, count down to zero. */
static void wd_sync_registers(nd_winchester *w)
{
    w->memory_address    = (uint16_t)(w->mem_addr & 0xFFFFu);
    w->memory_address_hi = (uint8_t)((w->mem_addr >> 16) & 0xFFu);
    w->word_counter      = 0;
}

/*
 * M4 SEEK is a RELATIVE STEP seek (sec 3.4.5): the step count is in the
 * word-count register and the direction is control-word bit 14, where ZERO
 * means "towards cylinder 0". The controller therefore has to remember where
 * each arm is, which is what cylinder_pos[] is for.
 *
 * SEEK TIMING MODEL: as in nd_smd we do NOT model physical drive timing - a
 * fast emulated seek is fine. What matters for conformance is the on-cylinder
 * (status b14) STATE TRANSITION, not the duration.
 */
static void wd_do_step_seek(nd_winchester *w)
{
    int32_t steps = (int32_t)w->word_counter;
    int32_t pos   = w->cylinder_pos[w->selected_unit];

    if (w->seek_dir == ND_WD_SEEK_IN)
        pos -= steps;   /* bit 14 = 0: towards cylinder 0 */
    else
        pos += steps;

    /* Clamp to the platter. Running the arm past either stop is not an error
     * the manual reports through the status word; the drive simply stops. */
    if (pos < 0)
        pos = 0;
    if ((uint32_t)pos > w->geo_max_cyl)
        pos = (int32_t)w->geo_max_cyl;

    w->cylinder_pos[w->selected_unit] = pos;
    w->on_cylinder[w->selected_unit]  = true;
}

/* ExecuteGO: the guest has loaded memory address / word count / block address
 * and just wrote a control word with bit 2 (active). */
static void wd_execute_go(nd_winchester *w)
{
    uint64_t image_bytes = 0;
    bool attached = false;
    bool read_only = false;
    long lba, max_lba;
    uint64_t position, max_position;

    /* --- attach check ---------------------------------------------------- *
     * A unit with no image is a powered-off drive. The manual has no "not
     * ready" status bit on this card (unlike SMD bit 13), so the honest
     * report is a disk fault (bit 7) with the operation still TERMINATED -
     * never a hang. */
    if (!wd_unit_info(w, w->selected_unit, &image_bytes, &read_only, &attached) ||
        !attached)
    {
        w->disk_fault = true;
        w->on_cylinder[w->selected_unit] = false;
        wd_handle_error(w);
        return;
    }

    wd_select_geometry(w, image_bytes);

    w->unit = w->selected_unit;

    /* --- the state-only operations, which need no geometry check --------- */
    if (w->device_operation == ND_WD_OP_SEEK)
    {
        wd_do_step_seek(w);
        wd_finish_operation(w);
        return;
    }

    if (w->device_operation == ND_WD_OP_RETURN_TO_ZERO)
    {
        w->cylinder_pos[w->selected_unit] = 0;
        w->on_cylinder[w->selected_unit]  = true;
        w->rtz_violation = false;
        wd_finish_operation(w);
        return;
    }

    /* --- address bounds -------------------------------------------------- *
     * Head comes from control bits 5-8, cylinder and sector from the block
     * address register. Test mode bypasses the check, as on the SMD card. */
    lba      = wd_chs_to_lba(w, (int)w->cylinder, (int)w->head, (int)w->sector);
    position = (uint64_t)lba * w->geo_bps;

    max_lba      = wd_chs_to_lba(w, (int)w->geo_max_cyl, (int)w->geo_heads,
                                 (int)w->geo_spt);
    max_position = (uint64_t)max_lba * w->geo_bps;

    if (!w->test_mode &&
        (position > max_position ||
         (uint32_t)w->head >= w->geo_heads ||
         (uint32_t)w->sector >= w->geo_spt))
    {
        w->address_mismatch = true;
        wd_handle_error(w);
        return;
    }

    /* --- write protect --------------------------------------------------- *
     * A write to a read-only image is a disk fault, and like every other
     * error exit it TERMINATES the operation so the guest never hangs. */
    if (read_only &&
        (w->device_operation == ND_WD_OP_WRITE ||
         w->device_operation == ND_WD_OP_WRITE_FORMAT))
    {
        w->disk_fault = true;
        wd_handle_error(w);
        return;
    }

    w->mem_addr   = ((uint32_t)w->memory_address_hi << 16) | w->memory_address;
    w->position   = position;
    w->words_left = w->word_counter;

    switch (w->device_operation)
    {
    case ND_WD_OP_READ:
        if (w->words_left > 0)
            wd_start_read_chunk(w);
        else
            wd_finish_operation(w);   /* zero-length transfer still completes */
        break;

    case ND_WD_OP_WRITE:
        if (w->words_left > 0)
            wd_start_write_chunk(w);
        else
            wd_finish_operation(w);
        break;

    case ND_WD_OP_READ_PARITY:
    case ND_WD_OP_COMPARE:
    case ND_WD_OP_WRITE_FORMAT:
    default:
        /* M2 read-parity / M3 compare / M5 write-format: acknowledged as
         * no-data completions so the guest proceeds. Documented stubs - a
         * compare never reports a mismatch and a format writes nothing.
         * M6 never reaches here: it is rejected before activation. */
        wd_finish_operation(w);
        break;
    }
}

/*
 * FinishOperation: a transfer (or a state-only op) ended. Sec 3.5: bit 2
 * "controller active", bit 3 "controller finished with a device operation" -
 * an operation that ended in error has still finished.
 *
 * EVERY exit path has to come through here or the controller stays active
 * forever and the guest waits on an interrupt that never arrives.
 */
static void wd_finish_operation(nd_winchester *w)
{
    w->active = false;
    w->ready_for_transfer = true;
    wd_clear_flipflops(w);
    wd_sync_registers(w);

    w->phase = ND_WD_PHASE_IDLE;

    wd_update_interrupt(w);
}

/*
 * HandleError: end an operation in error. The specific status bit (disk fault
 * / address mismatch / ...) is set by the caller before this runs.
 *
 * The operation still FINISHES - bit 3 goes to 1 - because the manual's bit 3
 * is "finished with a device operation", not "finished successfully". The
 * error interrupt is raised when error interrupts are enabled; the ordinary
 * not-active interrupt still follows the sec 4.1 condition.
 */
static void wd_handle_error(nd_winchester *w)
{
    w->active = false;
    w->ready_for_transfer = true;
    wd_clear_flipflops(w);

    w->phase = ND_WD_PHASE_IDLE;

    if (w->err_int_enabled)
        wd_set_interrupt(w, true);
    else
        wd_update_interrupt(w);
}

/* A DMA request completed. Advance the phase machine. */
static void wd_dma_complete(void *requester, nd_dma_request *req)
{
    nd_winchester *w = (nd_winchester *)requester;

    /* A bus error on any DMA phase is a channel error (status bit 11: "FIFO
     * over/under-run or dma channel error"). */
    if (req->error)
    {
        w->dma_channel_error = true;
        wd_handle_error(w);
        return;
    }

    switch (w->phase)
    {
    case ND_WD_PHASE_DMA_TO_MEM:
    {
        uint32_t n = chunk_words(w);
        w->mem_addr   += n;
        w->position   += (uint64_t)n * 2u;
        w->words_left -= n;

        if (w->words_left > 0)
            wd_start_read_chunk(w);
        else
            wd_finish_operation(w);
        break;
    }

    case ND_WD_PHASE_DMA_FROM_MEM:
        unpack_words_to_bytes(w, chunk_words(w));
        {
            uint32_t n = chunk_words(w);
            w->sreq.op          = ND_STORAGE_WRITE_BLOCK;
            w->sreq.unit        = w->unit;
            w->sreq.position    = w->position;
            w->sreq.buffer      = (uint8_t *)w->block_buf;
            w->sreq.byte_count  = n * 2u;
            w->sreq.requester   = w;
            w->sreq.on_complete = wd_storage_complete;

            w->phase = ND_WD_PHASE_STORAGE_WRITE;
            nd_storage_submit(w->store, &w->sreq);
        }
        break;

    default:
        break;
    }
}

/* A storage request completed. Advance the phase machine. */
static void wd_storage_complete(void *requester, nd_storage_request *req)
{
    nd_winchester *w = (nd_winchester *)requester;

    switch (w->phase)
    {
    case ND_WD_PHASE_STORAGE_READ:
        if (req->error)
        {
            /* A media read fault is a CRC error on this card - the drive
             * could not return good data. */
            w->crc_error = true;
            wd_handle_error(w);
            break;
        }
        pack_bytes_to_words(w, chunk_words(w));
        {
            uint32_t n = chunk_words(w);
            w->dreq.dir         = ND_DMA_TO_MEMORY;
            w->dreq.mem_addr    = w->mem_addr;
            w->dreq.buffer      = w->block_buf;
            w->dreq.word_count  = n;
            w->dreq.requester   = w;
            w->dreq.on_complete = wd_dma_complete;

            w->phase = ND_WD_PHASE_DMA_TO_MEM;
            nd_dma_submit(w->dma, &w->dreq);
        }
        break;

    case ND_WD_PHASE_STORAGE_WRITE:
        if (req->error)
        {
            w->disk_fault = true;
            wd_handle_error(w);
            break;
        }
        {
            uint32_t n = chunk_words(w);
            w->mem_addr   += n;
            w->position   += (uint64_t)n * 2u;
            w->words_left -= n;

            if (w->words_left > 0)
                wd_start_write_chunk(w);
            else
                wd_finish_operation(w);
        }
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
        w->block_address     = 0;
        w->sector_counter    = 0;
        w->cylinder          = 0;
        w->sector            = 0;

        wd_set_interrupt(w, false);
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

        wd_execute_go(w);
        return;
    }

    /*
     * A control word that does NOT activate: the controller stays idle and is
     * by definition ready for an operation, so status bit 3 goes to 1 and the
     * sec 4.1 condition is re-evaluated. This is what makes TPE CONFIGURATION
     * find the card.
     */
    w->ready_for_transfer = true;
    wd_update_interrupt(w);
}

/* --- device vtable ------------------------------------------------------- */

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
    for (u = 0; u < ND_WD_MAX_UNITS; u++)
    {
        w->on_cylinder[u]  = false;
        w->cylinder_pos[u] = 0;
    }

    w->device_operation = ND_WD_OP_READ;

    w->memory_address    = 0;
    w->memory_address_hi = 0;
    w->word_counter      = 0;
    w->block_address     = 0;
    w->sector_counter    = 0;
    w->cylinder          = 0;
    w->sector            = 0;

    w->phase       = ND_WD_PHASE_IDLE;
    w->unit        = 0;
    w->mem_addr    = 0;
    w->position    = 0;
    w->words_left  = 0;
    w->geo_heads   = 0;
    w->geo_spt     = 0;
    w->geo_max_cyl = 0;
    w->geo_bps     = ND_WD_SECTOR_BYTES;

    nd_device_clear_interrupt(dev, dev->int_level);
}

static uint16_t wd_tick(nd_device *dev)
{
    /* All phase progress happens in the DMA/storage completion callbacks. */
    return dev->interrupt_bits;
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

    /* Default card: the 3041 (5 1/4 inch ST506), whose status bit 13 reads as
     * a constant 1. Set here, not in wd_reset: which card this is, is a
     * hardware property and must survive MASTER CLEAR. */
    w->controller = ND_WD_CONTR_3041;

    wd_reset(&w->base);
    return true;
}
