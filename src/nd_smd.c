/**************************************************************************
** ND SMD DISC CONTROLLER, 15MHz - see nd_smd.h for the register map,     **
** status-word layout, doc references and the IOX programming sequence.   **
**                                                                        **
** SHAPE. A PHASE MACHINE over two shared, serialised resources: the      **
** nd_dma_engine (the one arbitrated ND bus master) and the nd_storage_   **
** queue (the async block backend). The driver NEVER touches the DMA HAL  **
** or the media directly and NEVER blocks: it submits exactly ONE request **
** and, from that request's completion callback, submits the next phase.  **
** tick() does no work of its own - all forward progress happens inside   **
** the engine/storage completion callbacks (a sibling of nd_floppy_dma.c).**
**                                                                        **
** UNLIKE the floppy card there is NO command block in ND memory: the     **
** guest loads registers by IOX writes then a GO. ExecuteGO reads the     **
** latched Core Address / Word Count / Block Address, converts C/H/S->LBA, **
** and (for M0/M1) chunks the transfer block-by-block through block_buf.   **
** M0 READ flow:  STORAGE_READ (disk -> block_buf) -> DMA_TO_MEM           **
**                (block_buf -> ND memory), looped, then ReadEnd.          **
** M1 WRITE flow: DMA_FROM_MEM (ND memory -> block_buf) -> STORAGE_WRITE   **
**                (block_buf -> disk), looped, then ReadEnd.               **
**                                                                        **
** AUTHORITY. Ported from the C# oracle NDBusDiscControllerSMD.cs; where   **
** it and the nd100x C reference (deviceSMD.c / diskSMD.c) diverge the C#  **
** wins. Divergences are marked "DIVERGENCE:" at the point of code.        **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_smd.h"

/* IOX register offsets from the base address. Reads land on the even offsets,
 * writes on the odd ones; the CWR (control-word bit 15) multiplexes the meaning
 * of most of them. Mirrors the oracle's Register enum. */
enum
{
    REG_MEM_ADDR      = 0, /* R  core address (CWR=0) / word counter (CWR=1)  */
    REG_LOAD_MEM_ADDR = 1, /* W  load core address / test-mode count          */
    REG_SEEK_COND     = 2, /* R  seek condition (CWR=0) / ECC count (CWR=1)   */
    REG_LOAD_BLOCK    = 3, /* W  block address I (CWR=0) / II (CWR=1)         */
    REG_STATUS        = 4, /* R  status register (CWR=0) / ECC pattern (CWR=1)*/
    REG_LOAD_CONTROL  = 5, /* W  control word (GO / opcode)                   */
    REG_READ_BLOCK    = 6, /* R  block address I (CWR=0) / II (CWR=1)         */
    REG_LOAD_WORDCNT  = 7  /* W  word counter (CWR=0) / ECC control (CWR=1)   */
};

/* Control word bit positions (write +5). Mirrors the oracle's control word. */
enum
{
    CTL_ENABLE_INTERRUPT = 0,  /* interrupt when device becomes NOT active    */
    CTL_ENABLE_INT_ERR   = 1,  /* interrupt on errors                         */
    CTL_ACTIVE           = 2,  /* GO                                          */
    CTL_TEST_MODE        = 3,
    CTL_DEVICE_CLEAR     = 4,
    /* bits 5,6 = core-address bits 16,17 on NON-flip-flop cards (ECC/BIG);    */
    /*            flip-flop 10/15MHz cards load bits 16-23 via ma_wc_ff and   */
    /*            ignore bits 5-6. See smd_write_control_word.                 */
    /* bits 7-9 = unit select                                                 */
    CTL_MARGINAL_RECOV   = 10,
    /* bits 11-14 = device operation                                          */
    CTL_REGISTER_MUX     = 15  /* CWR                                         */
};

/* Status word bit positions. Mirrors the oracle's StatusBits. */
enum
{
    ST_INT_ENABLED       = 0,
    ST_ERR_INT_ENABLED   = 1,
    ST_ACTIVE            = 2,
    ST_READY_FOR_XFER    = 3,
    ST_INCLUSIVE_OR      = 4,  /* hardware error = OR of the error bits below  */
    ST_ILLEGAL_LOAD      = 5,
    ST_TIMEOUT           = 6,
    ST_HW_ERROR2         = 7,
    ST_ADDRESS_MISMATCH  = 8,
    ST_COMPARER_ERROR    = 10,
    ST_ABNORMAL          = 12,  /* ND-11.020.01 sec 3.7.2: any error end      */
    ST_DISK_NOT_READY    = 13,
    ST_ON_CYLINDER       = 14,
    ST_REGISTER_MUX      = 15
};

/* Seek-condition word bit positions (read +2, CWR=0). */
enum
{
    SC_UNIT_SELECTED     = 8,  /* bits 8-10 */
    SC_SEEK_ERROR        = 11,
    SC_IS_SMD_15MHZ      = 12  /* 1 on 10/15MHz SMD, 0 on ECC/BIG (has_flipflops) */
};

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* --- disk geometry table (from diskSMD.c) ------------------------------ *
 * Every SMD disk uses 1024-byte sectors; the type is auto-detected from the
 * unit's image size (info->size). We pick the LARGEST geometry whose total
 * capacity fits inside the image size (the oracle keys off size ranges the same way;
 * here we table-drive it as the task requires). */
typedef struct
{
    uint32_t heads;    /* heads per cylinder (HPC)  */
    uint32_t spt;      /* sectors per track (SPT)   */
    uint32_t cylinders;/* maximum cylinder count    */
} smd_geometry;

/* Ordered smallest -> largest; smd_select_geometry keeps the last one that fits. */
static const smd_geometry SMD_GEOMETRY[] = {
    {  5, 18,  411 }, /*  38 MB */
    {  5, 18,  823 }, /*  75 MB */
    { 10, 18,  823 }, /* 150 MB */
    { 19, 18,  823 }, /* 288 MB */
    { 20, 24,  842 }, /* 474 MB */
    { 24, 26,  711 }, /* 515 MB */
    { 16, 44, 1024 }  /* 825 MB */
};
#define SMD_GEOMETRY_COUNT (sizeof(SMD_GEOMETRY) / sizeof(SMD_GEOMETRY[0]))

/* Total data capacity in bytes for a geometry entry (heads*spt*cyl*1024). */
static uint64_t smd_geometry_bytes(const smd_geometry *g)
{
    return (uint64_t)g->heads * g->spt * g->cylinders * ND_SMD_SECTOR_BYTES;
}

/* Choose the geometry for a unit of the given image size and cache it on s.
 *
 * RULE: the LARGEST table entry whose capacity fits INSIDE the image; if the
 * image is smaller than every entry, the smallest entry. An exact-size image
 * therefore gets its own drive, and an image padded past a drive's size
 * (the SINTRAN 75 MB image is 78,643,200 bytes, the 75 MB drive holds
 * 75,847,680) keeps that drive instead of moving up to the next one.
 *
 * This replaces "the tightest entry that holds the image", which gave the
 * padded 75 MB image the 150 MB layout (10 heads) and so different LBAs from
 * ND_SMD.v (5 heads) for the same C/H/S. Authority: SINTRAN System Supervisor
 * (ND-30.003.007) lists 36,945 pages for a 75 MB drive (5 surfaces, 823 tracks,
 * 18 sectors, 1024 bytes) and the SMD controller manual (ND-11.020.01) gives
 * 5 surfaces for 38/75 MB and 10 for 150 MB. nd100x (smd_disk_type_for_size)
 * also picks the largest layout that fits inside the file, but agreeing with
 * it is not the evidence; the manual figures are. */
static void smd_select_geometry(nd_smd *s, uint64_t image_bytes)
{
    size_t i;
    const smd_geometry *chosen = &SMD_GEOMETRY[0];

    for (i = 0; i < SMD_GEOMETRY_COUNT; i++)
    {
        if (smd_geometry_bytes(&SMD_GEOMETRY[i]) <= image_bytes)
        {
            chosen = &SMD_GEOMETRY[i];
        }
    }

    s->geo_heads   = chosen->heads;
    s->geo_spt     = chosen->spt;
    s->geo_max_cyl = chosen->cylinders;
    s->geo_bps     = ND_SMD_SECTOR_BYTES;
}

/* --- storage info helpers (oracle IsDeviceAttached / IsDeviceReadOnly) -- */
static bool smd_unit_info(nd_smd *s, uint8_t unit,
                          uint64_t *out_size, bool *out_ro, bool *out_attached)
{
    if (out_size)     *out_size = 0;
    if (out_ro)       *out_ro = false;
    if (out_attached) *out_attached = false;

    if (s->store == NULL || s->store->dev == NULL || s->store->dev->info == NULL)
        return false;

    return s->store->dev->info(s->store->dev->ctx, unit,
                               out_size, out_ro, out_attached);
}

/* --- flip-flop / error clearing (oracle ClearFlipFlops / ClearErrors) --- */
static void smd_clear_flipflops(nd_smd *s)
{
    s->ma_wc_ff   = false;
    s->wc_eccw_ff = false;
}

static void smd_clear_errors(nd_smd *s)
{
    s->hw_error2        = false;
    s->illegal_load     = false;
    s->time_out         = false;
    s->comparer_error   = false;
    s->address_mismatch = false;
    s->seek_error       = false;
    s->abnormal_completion = false;
}

/* --- interrupt line (level 11) ----------------------------------------- */
static void smd_set_interrupt(nd_smd *s, bool active)
{
    nd_device_set_interrupt(&s->base, active); /* uses base.int_level == 11 */
}

/* --- status word assembly ---------------------------------------------- */

/* Inclusive-OR "hardware error" (bit 4).
 * DIVERGENCE: the verified register map and the C reference define bit 4 as
 * OR(illegalLoad, timeout, hwError2, addressMismatch, seekError); the C# oracle
 * computes it from ErrorMask = OR(illegalLoad, timeout, hwError2, addressMismatch,
 * comparerError) - i.e. it includes comparerError but NOT seekError. We take the
 * UNION of both (any error indication) so neither reference's "error present"
 * expectation is lost. */
static bool smd_inclusive_or(const nd_smd *s)
{
    return s->illegal_load || s->time_out || s->hw_error2 ||
           s->address_mismatch || s->comparer_error || s->seek_error;
}

/* Build the status register value (read +4, CWR=0). Mirrors the oracle's
 * ReadStatusRegister(): controller-owned bits, plus the selected disk's
 * onCylinder / diskUnitNotReady, plus bit 15 = CWR. */
static uint16_t smd_status_word(const nd_smd *s)
{
    uint16_t v = 0;

    if (s->int_enabled)         v |= (uint16_t)(1u << ST_INT_ENABLED);
    if (s->err_int_enabled)     v |= (uint16_t)(1u << ST_ERR_INT_ENABLED);
    if (s->active)              v |= (uint16_t)(1u << ST_ACTIVE);
    if (s->ready_for_transfer)  v |= (uint16_t)(1u << ST_READY_FOR_XFER);
    if (smd_inclusive_or(s))    v |= (uint16_t)(1u << ST_INCLUSIVE_OR);
    if (s->illegal_load)        v |= (uint16_t)(1u << ST_ILLEGAL_LOAD);
    if (s->time_out)            v |= (uint16_t)(1u << ST_TIMEOUT);
    if (s->hw_error2)           v |= (uint16_t)(1u << ST_HW_ERROR2);
    if (s->address_mismatch)    v |= (uint16_t)(1u << ST_ADDRESS_MISMATCH);
    if (s->comparer_error)      v |= (uint16_t)(1u << ST_COMPARER_ERROR);
    if (s->abnormal_completion) v |= (uint16_t)(1u << ST_ABNORMAL);

    /* Disk unit state (bits 13-14). diskUnitNotReady is FORCED 1 when no unit
     * is selected OR the selected unit is not attached (verified map). This
     * makes the oracle's otherwise-dead "no disk => not ready" branch
     * observable through the register. */
    if (s->disk_selected)
    {
        bool attached = false;
        if (s->store != NULL && s->store->dev != NULL && s->store->dev->info != NULL)
            (void)s->store->dev->info(s->store->dev->ctx, s->selected_unit,
                                      NULL, NULL, &attached);

        if (s->on_cylinder[s->selected_unit])
            v |= (uint16_t)(1u << ST_ON_CYLINDER);
        if (s->disk_unit_not_ready[s->selected_unit] || !attached)
            v |= (uint16_t)(1u << ST_DISK_NOT_READY);
    }
    else
    {
        v |= (uint16_t)(1u << ST_DISK_NOT_READY); /* no unit selected */
    }

    if (s->cwr_bit) v |= (uint16_t)(1u << ST_REGISTER_MUX);

    return v;
}

/* Build the seek-condition word (read +2, CWR=0).
 * DIVERGENCE: the C# oracle has an operator-precedence bug here
 * (`selectedUnit & 0x03 << 8`, which parses as `selectedUnit & (0x03 << 8)`),
 * so its "unit selected" field is wrong. We follow the C reference / verified
 * map: seekComplete in b0-7, unitSelected in b8-10, seekError b11, isSMD15Mhz
 * (always 1) b12. */
static uint16_t smd_seek_condition(const nd_smd *s)
{
    uint16_t v = (uint16_t)(s->seek_complete_bits & 0xFFu);         /* b0-7  */
    v |= (uint16_t)((uint16_t)(s->selected_unit & 0x07u) << SC_UNIT_SELECTED); /* b8-10 */
    if (s->seek_error) v |= (uint16_t)(1u << SC_SEEK_ERROR);        /* b11   */
    /* b12 is THE card-generation discriminator SINTRAN and the disk test
     * programs read to tell the controllers apart: "Always 1" on the 15MHz SMD,
     * "always 0 on the NORD-10 controller" (ND-11.020.01 sec.2.3), and "Not
     * defined" (=0) on the ECC Disk Controller (ND-11.013.01A EN, Read Seek
     * Condition bit 12). So it tracks has_flipflops exactly - 1 for the 10/15MHz
     * SMD, 0 for ECC/BIG-DISC. Mirrors nd100x deviceSMD.c:221-229. (nd_smd used
     * to hard-code this to 1, which is wrong once the ECC model is selectable.) */
    if (s->has_flipflops)
        v |= (uint16_t)(1u << SC_IS_SMD_15MHZ);                     /* b12   */
    return v;
}

/* ECC pattern register (read +4, CWR=1): bits 11-13 always 1, bit 14 = 0 on
 * the 15MHz card, bit 15 = read-back of CWR. */
static uint16_t smd_ecc_pattern(const nd_smd *s)
{
    uint16_t v = (uint16_t)(0x7u << 11); /* bits 11-13 always 1 */
    /* bit 14 is a second card-generation discriminator: 0 on the NEW 15/10MHz
     * SMD, 1 on the OLD ECC / BIG-DISC controllers ("to distinguish from the old
     * HD-100 SMD controller", nd100x deviceSMD.c:283-284). Tracks !has_flipflops,
     * the same predicate as seek-condition bit 12 (nd_smd used to hard-code 0). */
    if (!s->has_flipflops) v |= (uint16_t)(1u << 14);
    if (s->cwr_bit) v |= (uint16_t)(1u << 15);   /* bit 15 = CWR read-back */
    return v;
}

/* --- endianness: media bytes <-> ND words ------------------------------ *
 * Same big-endian convention as the floppy driver and the oracle's
 * `(block[o] << 8) | block[o+1]` read / `hi=data>>8, lo=data` write: ND word i
 * == (byte[2i] << 8) | byte[2i+1]. We convert IN PLACE inside block_buf. */
static void pack_bytes_to_words(nd_smd *s, uint32_t words)
{
    uint8_t *b = (uint8_t *)s->block_buf;
    uint32_t i;
    for (i = 0; i < words; i++)
        s->block_buf[i] = (uint16_t)(((uint16_t)b[2u * i] << 8) | b[2u * i + 1u]);
}

static void unpack_words_to_bytes(nd_smd *s, uint32_t words)
{
    uint8_t *b = (uint8_t *)s->block_buf;
    uint32_t i;
    for (i = 0; i < words; i++)
    {
        uint16_t w = s->block_buf[i];
        b[2u * i]      = (uint8_t)(w >> 8);    /* big-endian high byte */
        b[2u * i + 1u] = (uint8_t)(w & 0xFFu); /* big-endian low byte  */
    }
}

/* The chunk (in words) transferred this block: one ND page (two sectors) max. */
static uint32_t chunk_words(const nd_smd *s)
{
    return (s->words_left < ND_DMA_MAX_WORDS) ? s->words_left : ND_DMA_MAX_WORDS;
}

/* --- forward decls of the phase submitters ----------------------------- */
static void smd_dma_complete(void *requester, nd_dma_request *req);
static void smd_storage_complete(void *requester, nd_storage_request *req);
static void smd_read_end(nd_smd *s);
static void smd_handle_error(nd_smd *s);

/* CHS -> LBA. DIVERGENCE: uses S as-is (NOT S-1), deliberate per the oracle's
 * own comment - on this "big disk" driver sector 0 is the start sector. The
 * all-zero C/H/S is special-cased to LBA 0 (used by return-to-zero seek). */
static long smd_chs_to_lba(const nd_smd *s, int cylinder, int head, int sector)
{
    if (cylinder == 0 && head == 0 && sector == 0)
        return 0;
    return ((long)cylinder * (long)s->geo_heads + head) * (long)s->geo_spt + sector;
}

/* Submit a STORAGE_READ of the next block (M0: disk -> block_buf). */
static void smd_start_read_chunk(nd_smd *s)
{
    uint32_t n = chunk_words(s);

    s->sreq.op          = ND_STORAGE_READ_BLOCK;
    s->sreq.unit        = s->unit;
    s->sreq.position    = s->position;
    s->sreq.buffer      = (uint8_t *)s->block_buf;
    s->sreq.byte_count  = n * 2u;
    s->sreq.requester   = s;
    s->sreq.on_complete = smd_storage_complete;

    s->phase = ND_SMD_PHASE_STORAGE_READ;
    nd_storage_submit(s->store, &s->sreq);
}

/* Submit a DMA_FROM_MEM of the next block (M1: ND memory -> block_buf). */
static void smd_start_write_chunk(nd_smd *s)
{
    uint32_t n = chunk_words(s);

    s->dreq.dir         = ND_DMA_FROM_MEMORY;
    s->dreq.mem_addr    = s->mem_addr;
    s->dreq.buffer      = s->block_buf;
    s->dreq.word_count  = n;
    s->dreq.requester   = s;
    s->dreq.on_complete = smd_dma_complete;

    s->phase = ND_SMD_PHASE_DMA_FROM_MEM;
    nd_dma_submit(s->dma, &s->dreq);
}

/* Sync the 24-bit core-address / word-count registers to the end-of-transfer
 * state the oracle leaves them in: core address advanced by the words moved,
 * word count decremented to 0. Called from ReadEnd. */
static void smd_sync_registers(nd_smd *s)
{
    s->core_address    = (uint16_t)(s->mem_addr & 0xFFFFu);
    s->core_address_hi = (uint16_t)((s->mem_addr >> 16) & 0xFFu);
    s->word_counter    = 0;
    s->word_counter_hi = 0;
}

/* A transfer failed part way. The address counter and the word counter are one
 * chain that steps with every word moved, so a driver that reads them after the
 * failed command sees how far it got. They used to keep the values loaded
 * before the GO, which are only replaced at normal completion. */
static void smd_sync_progress(nd_smd *s)
{
    s->core_address    = (uint16_t)(s->mem_addr & 0xFFFFu);
    s->core_address_hi = (uint16_t)((s->mem_addr >> 16) & 0xFFu);
    s->word_counter    = (uint16_t)(s->words_left & 0xFFFFu);
    s->word_counter_hi = (uint16_t)((s->words_left >> 16) & 0xFFu);
}

/* ExecuteGO: the guest has loaded Core Address / Word Count / Block Address and
 * just wrote a control word with bit 2 (active). Mirrors the oracle's
 * ExecuteGO(): attach check, write-protect check, CHS->LBA, address-mismatch
 * check, then dispatch the operation. */
static void smd_execute_go(nd_smd *s)
{
    uint64_t image_bytes = 0;
    bool attached = false;
    bool read_only = false;
    int sector, head, cylinder;
    long lba, max_lba;
    uint64_t position, max_position;
    uint32_t word_count;

    /* Guaranteed non-NULL selection by the caller, but keep the guard. */
    if (!s->disk_selected)
        return;

    /* b12 reports on THIS operation. */
    s->abnormal_completion = false;

    /* So does illegal load (b5): a stray one must not keep b4 set for every
     * later command. Source: nd100x (ExecuteGO clears it, citing DISC-TEMA;
     * docs/design/DISC-TEMA-CONFORMANCE.md item 5 in the LOKI repository); NOT
     * from ND-11.020.01, which only says what sets b5. */
    s->illegal_load = false;

    /* --- attach check (oracle: HandleError(NO_DISK_ATTACHED)) ----------- */
    if (!smd_unit_info(s, s->selected_unit, &image_bytes, &read_only, &attached) ||
        !attached)
    {
        s->disk_unit_not_ready[s->selected_unit] = true;
        smd_handle_error(s); /* NO_DISK_ATTACHED -> diskUnitNotReady */
        return;
    }

    /* Detect geometry from the unit's image size (per the task's size table). */
    smd_select_geometry(s, image_bytes);

    s->unit = s->selected_unit;

    /* CHS latched into the "active" disk fields when GO was written. */
    sector   = s->block_address_i & 0xFF;
    head     = (s->block_address_i >> 8) & 0xFF;
    cylinder = s->block_address_ii;

    lba      = smd_chs_to_lba(s, cylinder, head, sector);
    position = (uint64_t)lba * s->geo_bps;

    /* Clear this unit's seek-complete bit for the duration of the transfer. */
    s->seek_complete_bits &= ~(1 << s->selected_unit);

    /* --- address-mismatch check (oracle ExecuteGO bounds) --------------- *
     * Compare against the geometry's maximum position, and reject a cylinder,
     * head or sector out of range - EXCEPT in test mode. Each part is checked
     * on its own. The oracle compared the HEAD with the cylinder limit (a
     * slip nd100x also fixed): heads past the last one passed and read another
     * track, and the cylinder limit itself passed the "greater than" LBA test. */
    max_lba      = smd_chs_to_lba(s, (int)s->geo_max_cyl, (int)s->geo_heads,
                                  (int)s->geo_spt);
    max_position = (uint64_t)max_lba * s->geo_bps;

    if (!s->test_mode &&
        (position > max_position ||
         (uint32_t)cylinder >= s->geo_max_cyl ||
         (uint32_t)head >= s->geo_heads ||
         (uint32_t)sector >= s->geo_spt))
    {
        s->address_mismatch = true;
        /* DISC-TEMA (Read-Seek-Condition test): an illegal block address must
         * also raise seek-error (seek-condition b11) - "address greater than the
         * maximum number of tracks" is a seek-error condition (ND-11.020.01
         * sec.2.3). The manual says only M7 return-to-zero clears it; this
         * model (and nd100x) also clears it on M4 and M6 - see the M7 case. See
         * docs/design/DISC-TEMA-CONFORMANCE.md item 6 in the LOKI repository. */
        s->seek_error = true;
        smd_handle_error(s);
        return;
    }

    /* --- write-protect check for the write-type operations -------------- *
     * DIVERGENCE: the C# oracle, on a write-protected disk, only sets
     * diskUnitNotReady and RETURNS - leaving active set and queuing NO
     * completion, which would HANG the guest. We follow the nd100x C reference
     * instead: HandleError(WRITE_PROTECT) sets diskUnitNotReady AND clears
     * active/ready, so the guest never hangs (and gets an error interrupt if
     * error interrupts are enabled). */
    if (read_only &&
        (s->device_operation == ND_SMD_OP_WRITE ||
         s->device_operation == ND_SMD_OP_WRITE_FORMAT))
    {
        s->disk_unit_not_ready[s->selected_unit] = true;
        smd_handle_error(s);
        return;
    }

    word_count = (uint32_t)(((uint32_t)s->word_counter_hi << 16) | s->word_counter);
    s->mem_addr    = ((uint32_t)s->core_address_hi << 16) | s->core_address;
    s->position    = position;
    s->words_left  = word_count;

    switch (s->device_operation)
    {
    case ND_SMD_OP_READ:
        /* M0: read disk blocks into ND memory. */
        if (s->words_left > 0)
            smd_start_read_chunk(s);
        else
            smd_read_end(s);       /* zero-length transfer still completes */
        break;

    case ND_SMD_OP_WRITE:
        /* M1: write ND memory to disk blocks. */
        if (s->words_left > 0)
            smd_start_write_chunk(s);
        else
            smd_read_end(s);
        break;

    /* SEEK TIMING MODEL (M4/M6/M7): we do NOT model the physical drive timing
     * (CDC 976x / Fujitsu Eagle: 3600 RPM = 16.67 ms/rev, ~30 ms avg seek, 500 ms
     * seek-timeout) - a fast emulated seek is fine. What matters for conformance
     * is the on-cylinder (status b14) STATE TRANSITION, not the duration:
     * DISC-TEMA requires b14 to be 0 WHILE seeking and return to 1 when the heads
     * are positioned (its failures are "b14 remained 1" / "became 1 immediately").
     * TODO(DISC-TEMA item 2): today the seek "completes" instantly, so b14 never
     * drops - non-conformant. (b14 is no longer forced on at unit select; it
     * is drive state, true from reset.) The fix is to drop
     * on_cylinder at M4/M7 start and restore it on the completion event; WHICH
     * event DISC-TEMA polls for (M6 seek-complete-search vs a fixed poll count vs
     * the seek-complete interrupt) is being pinned from a captured DISC-TEMA
     * trace before implementing. See docs/design/DISC-TEMA-CONFORMANCE.md in
     * the LOKI repository. */
    case ND_SMD_OP_INITIATE_SEEK:
        /* M4: state change only. Seek accepted immediately. */
        s->seek_error = false;
        smd_read_end(s);
        break;

    case ND_SMD_OP_SEEK_COMPLETE:
        /* M6: report a seek complete on the selected unit. */
        s->on_cylinder[s->selected_unit] = true;
        s->seek_error = false;
        s->seek_complete_bits |= 1 << s->selected_unit;
        smd_read_end(s);
        break;

    case ND_SMD_OP_RETURN_TO_ZERO:
        /* M7: seek to cylinder 0 and clear the seek error. NB: M4 and M6 clear
         * it too - the oracle (nd100x deviceSMD.c) sets seekError=0 in all of
         * INITIATE_SEEK / SEEK_COMPLETE / RETURN_TO_ZERO. (An earlier comment
         * here wrongly said "only M7 does"; the code was always right.) */
        s->seek_error = false;
        s->on_cylinder[s->selected_unit] = true;
        s->seek_complete_bits |= 1 << s->selected_unit;
        smd_read_end(s);
        break;

    case ND_SMD_OP_SELECT_RELEASE:
        /* M9: release the drive selection.
         * DIVERGENCE: the oracle NULLs the selection and RETURNS with no
         * completion (active stays set - it would HANG). We null the selection
         * AND complete so the guest never hangs. */
        s->disk_selected = false;
        smd_read_end(s);
        break;

    case ND_SMD_OP_RUN_ECC:
        /* M8: run ECC.
         * DIVERGENCE: the oracle/C reference is buggy - it does `break;` with
         * NO completion queued, so a real guest waiting for the interrupt would
         * HANG. We MUST still complete (status + interrupt). No ECC math is
         * modelled. */
        smd_read_end(s);
        break;

    case ND_SMD_OP_READ_PARITY:
        /* M2: the blocks are read from the disk and the words COUNTED, but
         * "No data transfer to the computer memory is performed" (ND-11.020.01,
         * "M2: Read parity transfer"). The card ends an M2 on word count zero
         * (sec 3.7.2: "M1,M2,M3 : SEC x WCZ x FIFOEMPTY"). The address and word
         * counters are one Am2942 chain stepped together by ENABLE COUNTERS
         * (card 3044 sheet 3), so mem_addr advances with the count exactly as
         * in an M0 - only the memory cycle is missing. The CRC compare itself
         * is not modelled; a media read fault still ends the command through
         * the same error path as an M0. */
        if (s->words_left > 0)
            smd_start_read_chunk(s);
        else
            smd_read_end(s);       /* zero-length transfer still completes */
        break;

    case ND_SMD_OP_COMPARE:
        /* M3: the disk block is read, then the same words are read from ND
         * memory and compared bit by bit; a mismatch sets compare error (b10).
         * Nothing is written to memory. The counters step as in M0. */
        if (s->words_left > 0)
            smd_start_read_chunk(s);
        else
            smd_read_end(s);
        break;

    case ND_SMD_OP_WRITE_FORMAT:
    default:
        /* M5 write-format: acknowledged as a no-data completion so the guest
         * proceeds. Left as a documented stub - a format writes nothing. */
        smd_read_end(s);
        break;
    }
}

/* ReadEnd: a transfer (or a state-only op) finished. Mirrors the oracle's
 * SMDReadEnd: clear active, set ready-for-transfer, clear the flip-flops, set
 * this unit's seek-complete bit, and raise the level-11 interrupt IFF the
 * (not-active) interrupt is enabled. */
static void smd_read_end(nd_smd *s)
{
    s->active = false;
    s->ready_for_transfer = true;
    smd_clear_flipflops(s);
    smd_sync_registers(s);

    /* Only a SEEK raises the unit's seek-complete bit (M4, M6, M7). The
     * manual says the bit is "only set if an initiate seek command for that
     * unit has first been issued" and "will last until a transfer command is
     * given"; a transfer used to set it, and the assignment dropped the other
     * units' bits. ExecuteGO already cleared this unit's bit for the command. */
    if (s->device_operation == ND_SMD_OP_INITIATE_SEEK ||
        s->device_operation == ND_SMD_OP_SEEK_COMPLETE ||
        s->device_operation == ND_SMD_OP_RETURN_TO_ZERO)
        s->seek_complete_bits |= 1 << s->unit;

    s->phase = ND_SMD_PHASE_IDLE;

    smd_set_interrupt(s, s->int_enabled);
}

/* HandleError: end an operation in error. Ported from RetroCore's
 * NDBusDiscControllerSMD.cs HandleError (lines 1668-1686), which nd_smd was
 * first ported from: set abnormal completion (b12), clear ready + active,
 * ClearFlipFlops, mark the selected disk not-ready (bit 13), and raise the
 * level-11 interrupt IFF error interrupts are enabled. The specific error
 * status bit (addressMismatch / comparerError / ...) is set by the caller
 * before this runs.
 *
 * Unlike the RetroCore version it does NOT force the disk off-cylinder (bit
 * 14): an error does not move the heads. nd100x (device_smd.c handle_error)
 * leaves on-cylinder alone too.
 *
 * nd100x splits the same work in two: its handle_error sets the status bits
 * (b12 and the one error bit) and leaves active alone, and its read / write /
 * compare error sites then call finish_operation, which ends the command.
 *
 * An ILLEGAL LOAD (a register loaded while active) does NOT come here: it sets
 * b5 and b12, drops the write and leaves the controller ACTIVE (DISC-TEMA
 * Status Register bits test; nd100x and ND_SMD.v in nd-120 do the same). See
 * smd_write_core_address. */
static void smd_handle_error(nd_smd *s)
{
    s->abnormal_completion = true;   /* sec 3.7.2: every error end */
    s->ready_for_transfer = false;
    s->active = false;
    smd_clear_flipflops(s);

    /* An error does not move the heads: on-cylinder is left alone (see the
     * control-word comment). */
    if (s->disk_selected)
        s->disk_unit_not_ready[s->selected_unit] = true;

    s->phase = ND_SMD_PHASE_IDLE;

    if (s->err_int_enabled)
        smd_set_interrupt(s, true);
}

/* A DMA request completed. Advance the phase machine. */
static void smd_dma_complete(void *requester, nd_dma_request *req)
{
    nd_smd *s = (nd_smd *)requester;

    /* A bus error on any DMA phase is a read fault (no memory contact). */
    if (req->error)
    {
        s->disk_unit_not_ready[s->selected_unit] = true; /* oracle READ_ERROR */
        smd_sync_progress(s);
        smd_handle_error(s);
        return;
    }

    switch (s->phase)
    {
    case ND_SMD_PHASE_DMA_COMPARE:
    {
        /* M3: one block of memory words arrived in cmp_buf; compare it with the
         * disk words in block_buf. A mismatch sets compare error and the
         * command still runs to the word count, as in the RTL. */
        uint32_t n = chunk_words(s);
        uint32_t i;
        for (i = 0; i < n; i++)
        {
            if (s->cmp_buf[i] != s->block_buf[i])
            {
                s->comparer_error = true;
                break;
            }
        }
        s->mem_addr   += n;
        s->position   += (uint64_t)n * 2u;
        s->words_left -= n;

        if (s->words_left > 0)
            smd_start_read_chunk(s);
        else
            smd_read_end(s);
        break;
    }

    case ND_SMD_PHASE_DMA_TO_MEM:
    {
        /* One M0 block reached ND memory. Advance and loop or finish. */
        uint32_t n = chunk_words(s);
        s->mem_addr   += n;
        s->position   += (uint64_t)n * 2u;
        s->words_left -= n;

        if (s->words_left > 0)
            smd_start_read_chunk(s);   /* next block: disk -> block_buf */
        else
            smd_read_end(s);
        break;
    }

    case ND_SMD_PHASE_DMA_FROM_MEM:
        /* One M1 block came from ND memory into block_buf. Convert to big-endian
         * media bytes and hand it to storage. */
        unpack_words_to_bytes(s, chunk_words(s));
        {
            uint32_t n = chunk_words(s);
            s->sreq.op          = ND_STORAGE_WRITE_BLOCK;
            s->sreq.unit        = s->unit;
            s->sreq.position    = s->position;
            s->sreq.buffer      = (uint8_t *)s->block_buf;
            s->sreq.byte_count  = n * 2u;
            s->sreq.requester   = s;
            s->sreq.on_complete = smd_storage_complete;

            s->phase = ND_SMD_PHASE_STORAGE_WRITE;
            nd_storage_submit(s->store, &s->sreq);
        }
        break;

    default:
        break;
    }
}

/* A storage request completed. Advance the phase machine. */
static void smd_storage_complete(void *requester, nd_storage_request *req)
{
    nd_smd *s = (nd_smd *)requester;

    switch (s->phase)
    {
    case ND_SMD_PHASE_STORAGE_READ:
        if (req->error)
        {
            s->disk_unit_not_ready[s->selected_unit] = true; /* READ_ERROR */
            smd_sync_progress(s);
            smd_handle_error(s);
            break;
        }
        if (s->device_operation == ND_SMD_OP_READ_PARITY)
        {
            /* M2: the block is read and the words counted, but nothing goes
             * to ND memory. Step the address and word counters as a pair, as
             * an M0 does after its DMA, and read the next block or finish. */
            uint32_t n = chunk_words(s);
            s->mem_addr   += n;
            s->position   += (uint64_t)n * 2u;
            s->words_left -= n;

            if (s->words_left > 0)
                smd_start_read_chunk(s);
            else
                smd_read_end(s);
            break;
        }
        /* Raw media bytes are in block_buf; convert to host words, then DMA
         * them into ND memory. */
        pack_bytes_to_words(s, chunk_words(s));

        if (s->device_operation == ND_SMD_OP_COMPARE)
        {
            /* M3: read the same words from ND memory into cmp_buf. */
            uint32_t n = chunk_words(s);
            s->dreq.dir         = ND_DMA_FROM_MEMORY;
            s->dreq.mem_addr    = s->mem_addr;
            s->dreq.buffer      = s->cmp_buf;
            s->dreq.word_count  = n;
            s->dreq.requester   = s;
            s->dreq.on_complete = smd_dma_complete;

            s->phase = ND_SMD_PHASE_DMA_COMPARE;
            nd_dma_submit(s->dma, &s->dreq);
            break;
        }

        {
            uint32_t n = chunk_words(s);
            s->dreq.dir         = ND_DMA_TO_MEMORY;
            s->dreq.mem_addr    = s->mem_addr;
            s->dreq.buffer      = s->block_buf;
            s->dreq.word_count  = n;
            s->dreq.requester   = s;
            s->dreq.on_complete = smd_dma_complete;

            s->phase = ND_SMD_PHASE_DMA_TO_MEM;
            nd_dma_submit(s->dma, &s->dreq);
        }
        break;

    case ND_SMD_PHASE_STORAGE_WRITE:
        if (req->error)
        {
            /* Media write fault -> comparer error (oracle WriteBlock false). */
            s->comparer_error = true;
            smd_sync_progress(s);
            smd_handle_error(s);
            break;
        }
        {
            /* One M1 block written. Advance and loop or finish. */
            uint32_t n = chunk_words(s);
            s->mem_addr   += n;
            s->position   += (uint64_t)n * 2u;
            s->words_left -= n;

            if (s->words_left > 0)
                smd_start_write_chunk(s);  /* next block: ND memory -> block_buf */
            else
                smd_read_end(s);
        }
        break;

    default:
        break;
    }
}

/* --- register writes --------------------------------------------------- */

/* Load Core Address (+1, CWR=0), through the memory address / word count
 * flip-flop ma_wc_ff (see nd_smd.h). The first access of a pair loads all 24
 * bits - bits 16-23 from A bits 0-7 (through the 11B byte swapper on card
 * 3044), bits 0-15 from A; the second loads bits 0-15 only. Loading while
 * active is an illegal load. */
static void smd_write_core_address(nd_smd *s, uint16_t value)
{
    if (s->active)
    {
        /* DISC-TEMA (Status Register bits test): an illegal load (loading a
         * transfer register while active) sets illegal-load (b5) + OR (b4) and
         * DISCARDS the write, but the controller stays ACTIVE (b2) - the in-flight
         * transfer must not be aborted. So NOT smd_handle_error here (which would
         * clear active). b5 is per-operation - cleared at the next GO
         * (smd_execute_go). See docs/design/DISC-TEMA-CONFORMANCE.md item 5
         * in the LOKI repository.
         * NOTE: the RetroCore oracle currently calls HandleError here too and must
         * take the same fix to stay aligned.
         * Abnormal completion (b12) is set with b5, as nd100x (handle_error for
         * DISK_ERR_ILLEGAL_WHILE_ACTIVE) and ND_SMD.v in nd-120 both do. */
        s->illegal_load = true;
        s->abnormal_completion = true;
        return;
    }

    /* Non-flip-flop controllers (ECC/BIG-DISC) load the full 16-bit value in ONE
     * write; bits 16-17 come from control-word bits 5-6 (smd_write_control_word).
     * Mirrors nd100x device_smd.c (Load Memory Address, !hasFlipFlops). */
    if (!s->has_flipflops)
    {
        s->core_address = value;
        return;
    }

    if (!s->ma_wc_ff)
        s->core_address_hi = (uint16_t)(value & 0xFFu);
    s->core_address = value;
    s->ma_wc_ff = !s->ma_wc_ff;
}

/* Load Word Counter (+7, CWR=0): the same flip-flop and the same load as the
 * core address. The ND-120 mass-storage microcode's single +7 write of 002000
 * therefore leaves 00 002000 = 1024 words. */
static void smd_write_word_counter(nd_smd *s, uint16_t value)
{
    /* Non-flip-flop controllers (ECC/BIG-DISC) load the full 16-bit count in a
     * SINGLE write (ND-11.013.01A EN sec.8.1 shows the ECC card's own
     * "LDA WC / IOX WC" single-write load, count range 1-2000B). Mirrors nd100x
     * device_smd.c (Load Word Counter, !hasFlipFlops). The mass-storage boot's
     * one +7 write of 002000 gives 1024 words on this card AND on the 15 MHz
     * card below, because there the first write of a pair loads all 24 bits. */
    if (!s->has_flipflops)
    {
        s->word_counter = value;
        return;
    }

    if (!s->ma_wc_ff)
        s->word_counter_hi = (uint16_t)(value & 0xFFu);
    s->word_counter = value;
    s->ma_wc_ff = !s->ma_wc_ff;
}

/* Load ECC Control (+7, CWR=1): two writes, HI byte then the control word. */
static void smd_write_ecc_control(nd_smd *s, uint16_t value)
{
    /* Non-flip-flop cards load in one write; the flip-flop card keeps its own
     * ECC-control flip-flop (wc_eccw_ff, not the shared ma_wc_ff). This matches
     * ND_SMD.v in nd-120 (s_wc_eccw_ff). OPEN: nd100x device_smd.c now loads
     * the ECC control register in ONE write on every card (ND-11.020.01 sec
     * 2.8: only the word count is "loaded by two successive instructions"),
     * so the two references disagree here. Not settled; nd_smd matches the
     * RTL. */
    if (s->wc_eccw_ff || !s->has_flipflops)
    {
        s->ecc_control = value;
        if (bit_set(value, 0)) s->ecc_count = 0;     /* bit 0: reset ECC     */
        if (bit_set(value, 1)) s->hw_error2 = true;  /* bit 1: force parity  */
        /* bit 2 (Long) and bits 3-6 (format) not modelled. */
        s->wc_eccw_ff = false;
    }
    else
    {
        s->ecc_control_hi = (uint16_t)(value & 0xFFu);
        s->wc_eccw_ff = true;
    }
}

/* Load Control Word (+5): the GO / opcode register. Ported from the oracle's
 * LoadControlWord in program order. */
static void smd_write_control_word(nd_smd *s, uint16_t value)
{
    /* A control word is ignored while the controller is active (mid-transfer),
     * matching the oracle's early return. */
    if (s->active)
        return;

    s->ready_for_transfer = true;

    /* Bit 0: interrupt-enable (on not-active). Clearing it drops the line. */
    s->int_enabled = bit_set(value, CTL_ENABLE_INTERRUPT);
    if (!s->int_enabled)
        smd_set_interrupt(s, false);

    s->err_int_enabled = bit_set(value, CTL_ENABLE_INT_ERR);
    s->active          = bit_set(value, CTL_ACTIVE);
    s->test_mode       = bit_set(value, CTL_TEST_MODE);

    /* Non-flip-flop controllers (ECC/BIG-DISC) have no core-address HI flip-flop;
     * they carry core-address bits 16-17 in control-word bits 5-6 instead
     * (flip-flop 10/15MHz cards load bits 16-23 via the ma_wc_ff flip-flop and
     * ignore bits 5-6). Mirrors nd100x deviceSMD.c:465-468. NB: when this was
     * written it was not yet confirmed in the ECC manual's control-word bit map
     * (bits 7-10 are unit/marginal there); ND_SMD.v in nd-120 now does the same
     * and cites ND-11.013.01 Appendix N, N.3.1 ("5 Address bit 16", "6 Address
     * bit 17"). It only affects core addresses above 64K words (never the boot,
     * which targets address 0). */
    if (!s->has_flipflops)
        s->core_address_hi = (uint16_t)((value >> 5) & 0x03u);

    /* Unit select (bits 7-9). A unit >= ND_SMD_MAX_UNITS selects "no disk"
     * (the oracle's disks[] is only 4 long => selectedDisk stays null). */
    s->selected_unit = (uint8_t)((value >> 7) & 0x07u);
    s->disk_selected = (s->selected_unit < ND_SMD_MAX_UNITS);

    /* When active, the block-address registers are latched into the selected
     * disk's active C/H/S (oracle SetBlockAddress). We latch straight from the
     * block_address_i/ii fields in ExecuteGO, so nothing extra is needed here. */

    s->marginal_recovery = bit_set(value, CTL_MARGINAL_RECOV);
    s->device_operation  = (nd_smd_op)((value >> 11) & 0x0Fu);

    /* Device clear (bit 4): reset the transfer state for the selected unit. */
    if (bit_set(value, CTL_DEVICE_CLEAR))
    {
        if (s->disk_selected)
            s->disk_unit_not_ready[s->selected_unit] = false;

        /* A device clear does NOT raise seek-complete: the manual says that bit
         * is only set once an initiate seek has been issued. */

        s->active = false;
        s->core_address = 0;
        s->core_address_hi = 0;
        s->block_address_i = 0;
        s->block_address_ii = 0;
        s->word_counter = 0;
        s->word_counter_hi = 0;

        s->ready_for_transfer = false;

        smd_clear_flipflops(s);
        smd_clear_errors(s);
    }

    /* No forcing of on-cylinder here (the oracle sets it on every control word,
     * which made status b14 permanently 1): on-cylinder is drive state, and a powered-up drive sits on cylinder. Source:
     * nd100x (device_smd.c), whose DISC-TEMA fixes removed the forcing; NOT from
     * ND-11.020.01, which only says it drops on an initiate seek and returns on
     * arrival (this model positions the heads instantly). */

    /* Latch CWR last (the oracle sets it right before dispatch). */
    s->cwr_bit = bit_set(value, CTL_REGISTER_MUX);

    if (s->active)
    {
        /* Cannot run a command with no unit selected. */
        if (!s->disk_selected)
        {
            s->hw_error2 = true;          /* status bit 7 */
            smd_handle_error(s);          /* DRIVE_NOT_SELECTED */
            return;
        }
        s->disk_unit_not_ready[s->selected_unit] = false;

        smd_execute_go(s);
    }
    else
    {
        /* Not a GO: (re)evaluate the interrupt line. In test mode the interrupt
         * follows enable alone; otherwise enable AND ready-for-transfer. */
        bool ie = s->int_enabled;
        if (s->test_mode)
            smd_set_interrupt(s, ie);
        else
            smd_set_interrupt(s, ie && s->ready_for_transfer);
    }
}

/* --- device vtable ----------------------------------------------------- */

static void smd_reset(nd_device *dev)
{
    nd_smd *s = (nd_smd *)dev;
    uint32_t u;

    s->int_enabled        = false;
    s->err_int_enabled    = false;
    s->active             = false;
    s->ready_for_transfer = false;
    s->cwr_bit            = false;
    s->test_mode          = false;
    s->marginal_recovery  = false;

    smd_clear_errors(s);
    smd_clear_flipflops(s);

    s->selected_unit  = 0;
    s->disk_selected  = false;
    for (u = 0; u < ND_SMD_MAX_UNITS; u++)
    {
        s->disk_unit_not_ready[u] = false;
        s->on_cylinder[u] = true;   /* powered-up drives sit on cylinder */
    }

    s->seek_complete_bits = 0;

    s->device_operation = ND_SMD_OP_READ;

    s->core_address = 0;
    s->core_address_hi = 0;
    s->word_counter = 0;
    s->word_counter_hi = 0;
    s->ecc_control = 0;
    s->ecc_control_hi = 0;
    s->ecc_pattern = 0;
    s->ecc_count = 0;
    s->block_address_i = 0;
    s->block_address_ii = 0;

    s->phase = ND_SMD_PHASE_IDLE;
    s->unit = 0;
    s->mem_addr = 0;
    s->position = 0;
    s->words_left = 0;
    s->geo_heads = 0;
    s->geo_spt = 0;
    s->geo_max_cyl = 0;
    s->geo_bps = ND_SMD_SECTOR_BYTES;

    nd_device_clear_interrupt(dev, dev->int_level);
}

static uint16_t smd_tick(nd_device *dev)
{
    /* All phase progress is driven by the DMA/storage completion callbacks
     * (fired from their own ticks). tick() is pure bookkeeping, like the
     * oracle's SMD_Tick (TickIODelay + return interruptBits). */
    return dev->interrupt_bits;
}

static uint16_t smd_read(nd_device *dev, uint32_t address)
{
    nd_smd *s = (nd_smd *)dev;

    /* Oracle Read(): returns 0 when no unit is selected (selectedDisk == null).
     * The status/seek registers below therefore only report once a control word
     * has selected a unit 0..3. */
    if (!s->disk_selected)
        return 0;

    switch (nd_device_register(dev, address))
    {
    case REG_MEM_ADDR:
    {
        /* Read Word Counter (CWR=1) or Core Address (CWR=0): bits 0-15 on the
         * first access of a pair, bits 16-23 on the second. One flip-flop
         * (ma_wc_ff) for both registers, shared with the writes.
         * Non-flip-flop cards (ECC/BIG-DISC) return bits 0-15 on every read and
         * have no flip-flop to step. Mirrors nd100x device_smd.c
         * (SMD_READ_MEMORY_ADDRESS, !hasFlipFlops). */
        bool second;
        if (!s->has_flipflops)
            return s->cwr_bit ? s->word_counter : s->core_address;

        second = s->ma_wc_ff;
        s->ma_wc_ff = !s->ma_wc_ff;
        if (s->cwr_bit)
            return second ? s->word_counter_hi : s->word_counter;
        return second ? s->core_address_hi : s->core_address;
    }

    case REG_SEEK_COND:
        if (s->cwr_bit)
            return s->ecc_count;         /* ECC count (CWR=1) */
        return smd_seek_condition(s);    /* seek condition (CWR=0) */

    case REG_STATUS:
        if (s->cwr_bit)
            return smd_ecc_pattern(s);   /* ECC pattern (CWR=1) */
        {
            /* Reading the status register RESETS the flip-flops (documented). */
            uint16_t v = smd_status_word(s);
            smd_clear_flipflops(s);
            return v;
        }

    case REG_READ_BLOCK:
        if (s->cwr_bit)
            return (uint16_t)s->block_address_ii; /* Block Address II (CWR=1) */
        return (uint16_t)s->block_address_i;      /* Block Address I  (CWR=0) */

    default:
        /* +1, +3, +5, +7 are write-only registers - reads return 0. */
        return 0;
    }
}

static void smd_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_smd *s = (nd_smd *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_LOAD_MEM_ADDR:
        if (s->cwr_bit)
        {
            /* Count Memory Address & Word Count: maintenance test mode only -
             * increment core address, decrement word count. */
            if (s->test_mode && s->marginal_recovery)
            {
                s->core_address++;
                s->word_counter--;
            }
        }
        else
        {
            smd_write_core_address(s, value);
        }
        break;

    case REG_LOAD_BLOCK:
        /* Illegal load (see smd_write_core_address): set b5, discard the write,
         * keep the controller ACTIVE - do NOT smd_handle_error. Per DISC-TEMA
         * item 5. b12 is set with b5, as at the core address. */
        if (s->active)
        {
            s->illegal_load = true;
            s->abnormal_completion = true;
            return;
        }
        if (s->cwr_bit)
            s->block_address_ii = value;  /* cylinder */
        else
            s->block_address_i = value;   /* head b8-15, sector b0-7 */
        break;

    case REG_LOAD_CONTROL:
        smd_write_control_word(s, value);
        break;

    case REG_LOAD_WORDCNT:
        if (s->cwr_bit)
            smd_write_ecc_control(s, value);
        else
            smd_write_word_counter(s, value);
        break;

    default:
        /* +0, +2, +4, +6 are read-only registers - ignore writes. */
        break;
    }
}

static uint16_t smd_ident(nd_device *dev, uint16_t level)
{
    nd_smd *s = (nd_smd *)dev;

    /* Answer only with a pending interrupt on the queried level; otherwise 0
     * so the daisy chain passes on. Mirrors the oracle's IDENT override, which
     * clears interruptEnabled before answering. */
    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
        return 0;

    s->int_enabled = false;
    nd_device_clear_interrupt(dev, level);
    return dev->ident_code;
}

static const nd_device_vt SMD_VT = {
    smd_reset,
    smd_tick,
    smd_read,
    smd_write,
    smd_ident
};

/* True iff a controller model has the HI/LO register-load flip-flops. The 15MHz
 * (ND632) and 10MHz SMD do; the older ECC and BIG-DISC controllers do not.
 * Mirrors nd100x deviceSMD.c: hasFlipFlops = (type == 10MHZ || type == 15MHZ). */
static bool smd_type_has_flipflops(nd_smd_controller controller)
{
    return (controller == ND_SMD_CTRL_SMD_15MHZ) ||
           (controller == ND_SMD_CTRL_SMD_10MHZ);
}

void nd_smd_set_controller(nd_smd *s, nd_smd_controller controller)
{
    if (s == NULL)
        return;
    s->controller    = controller;
    s->has_flipflops = smd_type_has_flipflops(controller);
}

bool nd_smd_init(nd_smd *s,
                 uint8_t thumbwheel,
                 const nd_bus_hal *hal,
                 void *ctx,
                 nd_dma_engine *dma,
                 nd_storage_queue *store)
{
    if (s == NULL || dma == NULL || store == NULL)
        return false;

    s->base.vt  = &SMD_VT;
    s->base.hal = hal;
    s->base.ctx = ctx;
    s->base.interrupt_bits = 0;
    s->base.int_level = 11; /* Disk */

    /* Thumbwheel decode, verbatim from the oracle constructor (octal). The C#
     * version throws on an invalid value; we return false (this runs on a
     * bare-metal core-1 bus loop where throwing is not an option). */
    switch (thumbwheel)
    {
    case 0:
        s->base.ident_code    = 017;   /* octal */
        s->base.start_address = 01540; /* o1540..o1547 */
        s->base.end_address   = 01547;
        break;

    case 1:
        s->base.ident_code    = 020;
        s->base.start_address = 01550; /* o1550..o1557 */
        s->base.end_address   = 01557;
        break;

    case 2:
        s->base.ident_code    = 023;
        s->base.start_address = 0540;  /* o540..o547 */
        s->base.end_address   = 0547;
        break;

    case 3:
        s->base.ident_code    = 06;
        s->base.start_address = 0550;  /* o550..o557 */
        s->base.end_address   = 0557;
        break;

    default:
        return false;
    }

    s->dma   = dma;
    s->store = store;

    /* Default controller model: the 15 MHz SMD card (ND632, cards 3043/3044),
     * with the memory address / word count flip-flop. nd100x defaults to the
     * same card (CONTR_SMD_15MHZ, hasFlipFlops) and so does the RTL (ND_SMD.v
     * HAS_WC_FLIPFLOP = 1, ND120_CORE.v SMD_HAS_FLIPFLOP), so C and Verilog
     * agree by default. This card also answers the mass-storage boot: the
     * microcode writes the word counter ONCE with 002000, and the first write
     * of a pair loads all 24 bits, so the count is 1024 (see ma_wc_ff in
     * nd_smd.h). Override with nd_smd_set_controller(..., ND_SMD_CTRL_ECC_DISC)
     * for the single-write ECC card. Set here, not in smd_reset: the controller
     * model is a hardware property (which card), so it must survive MASTER
     * CLEAR / device clear. */
    s->controller    = ND_SMD_CTRL_SMD_15MHZ;
    s->has_flipflops = true;

    smd_reset(&s->base);
    return true;
}
