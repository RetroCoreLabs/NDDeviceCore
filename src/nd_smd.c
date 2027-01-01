/**************************************************************************
** ND SMD DISC CONTROLLER, 15MHz - see nd_smd.h for the register map,     **
** status-word layout, doc references and the IOX programming sequence.   **
**                                                                        **
** SHAPE. A PHASE MACHINE over two shared, serialised resources: the      **
** nd_dma_engine (the one arbitrated ND bus master) and the nd_storage_   **
** queue (the async block backend). The driver NEVER touches the DMA HAL  **
** or the media directly and NEVER blocks: it submits exactly ONE request **
** and, from that request's completion callback, submits the next phase.  **
** tick() runs the drives' seeks, the M6 search, and ends an operation    **
** that has reached END_PENDING once its end delay has run out.           **
**                                                                        **
** UNLIKE the floppy card there is NO command block in ND memory: the     **
** guest loads registers by IOX writes then a GO. ExecuteGO reads the     **
** latched Core Address / Word Count / Block Address, converts C/H/S->LBA, **
** and (for M0-M3) chunks the transfer block-by-block through block_buf.   **
** M0 READ flow:  STORAGE_READ (disk -> block_buf) -> DMA_TO_MEM           **
**                (block_buf -> ND memory), looped, then END_PENDING.      **
** M1 WRITE flow: DMA_FROM_MEM (ND memory -> block_buf) -> STORAGE_WRITE   **
**                (block_buf -> disk), looped, then END_PENDING.           **
**                                                                        **
** AUTHORITY. Ported from the C# oracle NDBusDiscControllerSMD.cs, then    **
** brought in line with the nd100x C emulator (device_smd.c / disk_smd.c), **
** which this core matches. Where nd100x looks wrong against the manual   **
** (ND-11.020.01) the code says "suspected nd100x bug, see nd100x         **
** BUGS.md"; "DIVERGENCE:" marks the remaining differences from the C#    **
** oracle. What is not ported is listed in docs/limitations.md, SMD.       **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_smd.h"
#include "nd_trace.h"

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
    ST_DATA_ERROR        = 9,  /* ND-11.020.01 sec 2.5 "Data error" (CRC)     */
    ST_COMPARER_ERROR    = 10,
    ST_CHANNEL_ERROR     = 11,  /* sec 2.5 "FIFO over/underrun or ND-100 Bus error" */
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

/* ECC control register bits (+7, CWR=1; ND-11.020.01 sec 2.8). */
enum
{
    ECC_RESET            = 0,
    ECC_FORCE_PARITY     = 1,
    ECC_LONG             = 2
};

#define SMD_SECTOR_WORDS (ND_SMD_SECTOR_BYTES / 2u)   /* 512 */

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* --- disk geometry (nd100x disk_smd.c) --------------------------------- *
 * Every SMD disk uses 1024-byte sectors; the type is auto-detected from the
 * unit's image size (info->size). */
typedef struct
{
    uint32_t heads;    /* heads per cylinder (HPC)  */
    uint32_t spt;      /* sectors per track (SPT)   */
    uint32_t cylinders;/* maximum cylinder count    */
    bool     is_default; /* the layout a file of this size class gets */
    uint32_t bytes;      /* total data capacity, all under 4 GB       */
} smd_geometry;

/* The capacity is worked out here, by the compiler: the search through the
 * table runs inside the register write that starts a command, and on the bus
 * the ND-100 waits 8 us for that write to be answered. */
#define SMD_LAYOUT(heads, spt, cylinders, is_default) \
    { (heads), (spt), (cylinders), (is_default),      \
      (uint32_t)(heads) * (spt) * (cylinders) * ND_SMD_SECTOR_BYTES }

/* The SINTRAN layouts, nd100x smd_layouts (disk_smd.c), in its order.
 * is_default marks the one layout used for a file of that size class when the
 * file length does not match any layout exactly: several formats of one drive
 * size overlap (288 MB: R, S, F, E, N; 450 MB: S, F, N; 140 MB: S, F) and the
 * file length cannot tell them apart. The default of a class is the first
 * listed format of the SINTRAN layout table (288MB-R = DT288, 450MB-S = DT450,
 * 140MB-F = DT140).
 *
 * nd100x (smd_disk_type_for_size) never picks the Fujitsu Eagle (474 MB, 842
 * cylinders) or the 515 MB layout by size, and picks the CDC 825 MB XMD only
 * through the 0x33900000 window below - a file larger than an 825 MB image
 * (16 * 44 * 1024 * 1024 = 738,197,504 bytes); it reaches them through its
 * formatN configuration key, which this core does not have. So an Eagle image
 * gets the 288 MB layout here, as in nd100x. Suspected nd100x bug, see nd100x
 * BUGS.md: ND-11.020.01 sec 2.4 lists the Eagle (842 cylinders) and the XMD
 * (1024 cylinders) as drives this controller takes, and an image of exactly
 * their size cannot get their geometry. */
static const smd_geometry SMD_LAYOUTS[] = {
    SMD_LAYOUT( 5, 18,  411, true),    /* DT037   38 MB                  */
    SMD_LAYOUT( 5, 18,  823, true),    /* DT075   75 MB                  */
    SMD_LAYOUT(10, 17,  823, false),   /* DT135   140MB-S                */
    SMD_LAYOUT(10, 18,  823, true),    /* DT140   150 MB (140MB-F)       */
    SMD_LAYOUT(19, 18,  823, true),    /* DT288   288MB-R                */
    SMD_LAYOUT(24, 17,  711, false),   /* DT285   288MB-S                */
    SMD_LAYOUT(24, 18,  711, false),   /* DT300   288MB-F                */
    SMD_LAYOUT(24, 26,  711, true),    /* DT450   450MB-S (515 MB FSD)   */
    SMD_LAYOUT(24, 27,  711, false),   /* DT460   450MB-F                */
    SMD_LAYOUT(10, 26, 1217, false),   /* DT310   288MB-E                */
    SMD_LAYOUT(19, 31,  760, false),   /* DT470   450MB-N                */
    SMD_LAYOUT(10, 35,  823, false)    /* DT290   288MB-N                */
};
#define SMD_LAYOUT_COUNT (sizeof(SMD_LAYOUTS) / sizeof(SMD_LAYOUTS[0]))

/* The fixed layouts the old size windows give (nd100x DISK_75_MB, DISK_150_MB,
 * DISK_288_MB, DISK_825_MB). */
static const smd_geometry SMD_GEO_75MB  = SMD_LAYOUT( 5, 18,  823, true);
static const smd_geometry SMD_GEO_150MB = SMD_LAYOUT(10, 18,  823, true);
static const smd_geometry SMD_GEO_288MB = SMD_LAYOUT(19, 18,  823, true);
static const smd_geometry SMD_GEO_825MB = SMD_LAYOUT(16, 44, 1024, false);

/* The layout for an image of 'image_bytes'. Ported from nd100x
 * smd_disk_type_for_size, in its order:
 *
 *  1. the old size windows first, "so images that worked before keep their
 *     geometry" (nd100x's words; these come from nd100x's history, not from a
 *     manual): more than 16 MiB up to 32 MiB -> 150 MB; 0x9600000..+4096 ->
 *     150 MB; 0x12000000..+4096 -> 288 MB; 0x33900000 or more -> 825 MB;
 *  2. a file exactly as long as one layout (up to 4096 bytes more) is that
 *     layout;
 *  3. otherwise the default layout of the largest size class that fits INSIDE
 *     the file;
 *  4. nothing fits: the 75 MB drive.
 *
 * Rule 3 keeps an image padded past a drive's size on that drive (the SINTRAN
 * 75 MB image is 78,643,200 bytes, the 75 MB drive holds 75,847,680) instead of
 * moving it up to the next one. Authority for that: SINTRAN System Supervisor
 * (ND-30.003.007) lists 36,945 pages for a 75 MB drive (5 surfaces, 823 tracks,
 * 18 sectors, 1024 bytes) and the SMD controller manual (ND-11.020.01) gives
 * 5 surfaces for 38/75 MB and 10 for 150 MB. ND_SMD.v in nd-120 uses 5 heads
 * for the same image. */
static const smd_geometry *smd_layout_for_size(uint64_t image_bytes)
{
    size_t i;
    const smd_geometry *best = &SMD_GEO_75MB;
    uint32_t best_size = 0;
    uint32_t size32;

    if (image_bytes > 0x1000000u && image_bytes <= 0x2000000u)
        return &SMD_GEO_150MB;
    if (image_bytes >= 0x9600000u && image_bytes <= 0x9601000u)
        return &SMD_GEO_150MB;
    if (image_bytes >= 0x12000000u && image_bytes <= 0x12001000u)
        return &SMD_GEO_288MB;
    if (image_bytes >= 0x33900000u)
        return &SMD_GEO_825MB;

    /* Rules 2 and 3 in one walk, in 32 bits (every larger file has left above):
     * a seek does this inside the register write. */
    size32 = (uint32_t)image_bytes;
    for (i = 0; i < SMD_LAYOUT_COUNT; i++)
    {
        const uint32_t size = SMD_LAYOUTS[i].bytes;

        if (size > size32)
            continue;
        if (size32 - size <= 4096u)
            return &SMD_LAYOUTS[i];
        if (SMD_LAYOUTS[i].is_default && size > best_size)
        {
            best = &SMD_LAYOUTS[i];
            best_size = size;
        }
    }
    return best;
}

/* Choose the geometry for a unit of the given image size and cache it on s.
 * It depends on the size alone, so the table is searched only when the size is
 * not the one of the last command (another unit, another pack): the search is
 * over 2 us on the RP2350. */
static void smd_select_geometry(nd_smd *s, uint64_t image_bytes)
{
    const smd_geometry *chosen;

    if (s->geo_heads != 0u && image_bytes == s->geo_image_bytes)
        return;

    /* The normal way: tick() has found it (smd_look_at_pack). */
    if (s->unit < ND_SMD_MAX_UNITS && s->pack[s->unit].heads != 0u &&
        s->pack[s->unit].image_bytes == image_bytes)
    {
        s->geo_image_bytes = image_bytes;
        s->geo_heads   = s->pack[s->unit].heads;
        s->geo_spt     = s->pack[s->unit].spt;
        s->geo_max_cyl = s->pack[s->unit].cylinders;
        s->geo_bps     = ND_SMD_SECTOR_BYTES;
        return;
    }

    chosen = smd_layout_for_size(image_bytes);
    s->geo_image_bytes = image_bytes;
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

/* Is a pack mounted on this unit? Asked every time, as nd100x unit_attached
 * does: a pack mounted (or taken away) later must be seen. */
static bool smd_unit_attached(nd_smd *s, uint8_t unit)
{
    bool attached = false;
    if (!smd_unit_info(s, unit, NULL, NULL, &attached))
        return false;
    return attached;
}

/* The disc side keeps the bus side out for a few stores (nd_bus_hal.lock). */
#define SMD_LOCK(s_)          nd_hal_lock((s_)->base.hal, (s_)->base.ctx)
#define SMD_UNLOCK(s_, was_)  nd_hal_unlock((s_)->base.hal, (s_)->base.ctx, (was_))

static uint64_t smd_now(const nd_smd *s)
{
    return nd_hal_now(s->base.hal, s->base.ctx, &s->calls);
}

/* The bus side's look at the phase. The disc side goes from one to the next
 * without the lock, but to and from IDLE only with it: idle or not is sure. */
ND_UNLOCKED_LOOK static nd_smd_phase smd_look_phase(const nd_smd *s)
{
    return s->phase;
}

/* --- the drive's times (nd_smd.h; nd100x smd_seek_ticks and the rest) -------- *
 * 32 bits are enough (a 1024-cylinder stroke: 13.5 million), and the seek is
 * worked out in a register write. */
static uint32_t smd_seek_ticks(const nd_smd *s, uint32_t from, uint32_t to)
{
    uint32_t       distance = (from > to) ? from - to : to - from;
    const uint32_t full     = (s->geo_max_cyl > 0u) ? s->geo_max_cyl - 1u : 0u;
    const uint32_t third    = full / 3u;

    if (distance == 0u)
        return 0u;
    if (third < 2u)
        return ND_SMD_SEEK_ONE_TRACK_TICKS;
    if (distance <= third)
        return ND_SMD_SEEK_ONE_TRACK_TICKS +
               ((ND_SMD_SEEK_AVERAGE_TICKS - ND_SMD_SEEK_ONE_TRACK_TICKS) *
                (distance - 1u)) / (third - 1u);
    if (distance > full)
        distance = full;
    return ND_SMD_SEEK_AVERAGE_TICKS +
           ((ND_SMD_SEEK_FULL_STROKE_TICKS - ND_SMD_SEEK_AVERAGE_TICKS) *
            (distance - third)) / (full - third);
}

/* How long the drive works on `sectors` sectors from `sector` of `cylinder` on:
 * the heads move there, the first sector comes round, and the sectors pass. The
 * pack turns all the time, so where it is follows from the clock: sector 0 passes
 * the heads at every multiple of a revolution. The heads stay there. */
static uint32_t smd_drive_ticks(nd_smd *s, uint32_t cylinder, uint32_t sector,
                                uint32_t sectors)
{
    const uint32_t spt         = (s->geo_spt > 0u) ? s->geo_spt : 1u;
    const uint32_t sector_time = ND_SMD_REVOLUTION_TICKS / spt;
    const uint32_t rev         = sector_time * spt;
    const uint32_t seek        = smd_seek_ticks(s, s->arm[s->unit], cylinder);
    const uint32_t angle       = (uint32_t)((s->end_from + seek) % rev);
    const uint32_t ticks       = seek + (sector * sector_time + rev - angle) % rev +
                                 sectors * sector_time;

    s->arm[s->unit] = cylinder;
    return (ticks < ND_SMD_END_DELAY_TICKS) ? ND_SMD_END_DELAY_TICKS : ticks;
}

/* M4 and M7: the heads leave for `cylinder`. NOT known: what the drive does for a
 * seek to the cylinder it is on. As nd100x, on-cylinder still drops for a moment,
 * and the seek-complete pulse still comes. */
static void smd_heads_move(nd_smd *s, uint32_t cylinder, bool rtz)
{
    const uint32_t seek = smd_seek_ticks(s, s->arm[s->unit], cylinder);

    s->arm[s->unit]         = cylinder;
    s->on_cylinder[s->unit] = false;
    s->seek_rtz[s->unit]    = rtz;
    s->seek_delay[s->unit]  = (seek > 0u) ? seek : ND_SMD_END_DELAY_TICKS;
    s->seek_from[s->unit]   = smd_now(s);
}

/* Now and then tick() looks whether a unit has another pack than last time, and
 * finds its layout: the search takes a few us on the RP2350, too long for the
 * register write of a seek. A seek right after a mount, before this has come
 * round, still finds it by itself. */
static void smd_look_at_pack(nd_smd *s, uint64_t now)
{
    const smd_geometry *g;
    uint64_t bytes = 0;
    bool     attached = false;
    uint32_t was;
    uint8_t  u;

    if (now - s->pack_from < ND_SMD_PACK_TICKS)
        return;
    s->pack_from = now;
    s->pack_unit  = (uint8_t)((s->pack_unit + 1u) % ND_SMD_MAX_UNITS);
    u = s->pack_unit;

    if (!smd_unit_info(s, u, &bytes, NULL, &attached) || !attached ||
        (s->pack[u].heads != 0u && s->pack[u].image_bytes == bytes))
        return;

    g   = smd_layout_for_size(bytes);
    was = SMD_LOCK(s);
    s->pack[u].image_bytes = bytes;
    s->pack[u].heads       = (uint16_t)g->heads;
    s->pack[u].spt         = (uint16_t)g->spt;
    s->pack[u].cylinders   = (uint16_t)g->cylinders;
    SMD_UNLOCK(s, was);
}

/* --- flip-flop / error clearing (oracle ClearFlipFlops / ClearErrors) --- */
static void smd_clear_flipflops(nd_smd *s)
{
    s->ma_wc_ff   = false;
}

static void smd_clear_errors(nd_smd *s)
{
    s->hw_error2        = false;
    s->illegal_load     = false;
    s->time_out         = false;
    s->comparer_error   = false;
    s->channel_error    = false;
    s->crc_error        = false;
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
 * expectation is lost. Data error (b9) is in it as in nd100x (crcError).
 * Bit 11 is in it (sec 3.7.1). Bits 12 and 13 are NOT, as in nd100x; sec 3.7.1
 * has them too - see SMD-T5 in docs/limitations.md. */
static bool smd_inclusive_or(const nd_smd *s)
{
    return s->illegal_load || s->time_out || s->hw_error2 ||
           s->address_mismatch || s->crc_error || s->comparer_error ||
           s->channel_error || s->seek_error;
}

/* Build the status register value (read +4, CWR=0). Mirrors the oracle's
 * ReadStatusRegister(): controller-owned bits, plus the selected disk's
 * onCylinder / diskUnitNotReady, plus bit 15 = CWR. */
static uint16_t smd_status_word(nd_smd *s)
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
    if (s->crc_error)           v |= (uint16_t)(1u << ST_DATA_ERROR);
    if (s->comparer_error)      v |= (uint16_t)(1u << ST_COMPARER_ERROR);
    if (s->channel_error)       v |= (uint16_t)(1u << ST_CHANNEL_ERROR);
    if (s->abnormal_completion) v |= (uint16_t)(1u << ST_ABNORMAL);

    /* Disk unit state (bits 13-14). diskUnitNotReady is FORCED 1 when no unit
     * is selected OR the selected unit is not attached (verified map). This
     * makes the oracle's otherwise-dead "no disk => not ready" branch
     * observable through the register. A unit with no pack mounted is also
     * not on cylinder, whatever its per-unit flag says (nd100x smd_read: "A
     * unit with no pack mounted is not on cylinder and not ready"). */
    if (s->disk_selected)
    {
        bool attached = smd_unit_attached(s, s->selected_unit);

        if (attached && s->on_cylinder[s->selected_unit])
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
     * SMD, 0 for ECC/BIG-DISC. Mirrors nd100x device_smd.c (smd_read, seek
     * condition). (nd_smd used to hard-code this to 1, which is wrong once the
     * ECC model is selectable.) */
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
     * HD-100 SMD controller", nd100x device_smd.c, ECC pattern read). Tracks
     * !has_flipflops, the same predicate as seek-condition bit 12 (nd_smd used
     * to hard-code 0). */
    if (!s->has_flipflops) v |= (uint16_t)(1u << 14);
    if (s->cwr_bit) v |= (uint16_t)(1u << 15);   /* bit 15 = CWR read-back */
    return v;
}

/* --- endianness: media bytes <-> ND words ------------------------------ *
 * block_buf always holds MEDIA bytes, big-endian words (nd_media_word in
 * nd_dma.h), the same convention as the floppy driver and the oracle's
 * `(block[o] << 8) | block[o+1]` read / `hi=data>>8, lo=data` write. The words
 * are turned round one at a time as the DMA engine moves them: see "the words
 * of a transfer" below. */

/* --- test mode and long mode ------------------------------------------- */

/* TEST MODE (control word bit 3, ND-11.020.01 sec 4.4): the data does not come
 * from the disk. "Read Data from disk or test mode generator" - the controller
 * feeds itself from an internal oscillator. Sec 4.4 gives the result of a test
 * mode read: the memory buffer holds 125252, 052525, 125252 ... (octal), and
 * the status word is 041030 (on cylinder, data error b9, inclusive-OR b4,
 * finished b3) against 040010 for a good disk read - the generator's stream
 * carries no valid CRC, so every test-mode transfer ends with b9.
 *
 * ORDER, from nd100x smd_test_pattern_word (measured there with DISC-TEMA J02
 * FUNCTION, test 4): word 0 = 052525, word 1 = 125252. The manual's page-56
 * listing says "first location 125252"; the two disagree, and the program is
 * what has to pass. NOT verified: whether the stream is fixed or follows the
 * block address registers. */
static uint16_t smd_test_pattern_word(uint32_t index)
{
    return (index & 1u) ? 0125252u : 0052525u;
}

/* LONG MODE (ECC control bit 2, ND-11.020.01 sec 2.8): "When a sector is read
 * or written, the data field of the sector is extended by 64 bits (The length
 * of the ECC pattern plus "End of Record" byte). The data and the extra bits
 * are read into or written from the memory of the CPU." A long sector is 516
 * words in memory: 512 data words, then the 56-bit ECC and the 8-bit end of
 * record.
 *
 * The sector's ECC pattern: the data field divided by the ECC polynomial of
 * ND-11.020.01 sec 3.4.1,
 *   G(X) = X56+X55+X49+X45+X41+X39+X38+X37+X36+X31+X22+X19+X17+X16+X15+X14
 *          +X12+X11+X9+X5+X+1,
 * in a plain 56-bit shift register that starts at zero (sec 2.8 bit 0, "reset
 * to the zero initial state"). Ported from nd100x smd_long_extra_words. NOT
 * VERIFIED (nd100x BUGS.md S2): the order the bits enter (taken as each word's
 * bit 15 first), and whether the real network of Fig. 5, with its three feed
 * points X1/X2/X3, leaves the same 56 bits. The register takes the sector one
 * word at a time, in order, as the words pass: smd_ecc_feed shifts in a data
 * word, smd_ecc_word gives ECC bits 55..0 then the end-of-record byte 377. */
static uint64_t smd_ecc_feed(uint64_t reg, uint16_t v)
{
    const uint64_t mask = (UINT64_C(1) << 56) - 1u;
    const uint64_t poly = (UINT64_C(1) << 55) | (UINT64_C(1) << 49) | (UINT64_C(1) << 45) |
                          (UINT64_C(1) << 41) | (UINT64_C(1) << 39) | (UINT64_C(1) << 38) |
                          (UINT64_C(1) << 37) | (UINT64_C(1) << 36) | (UINT64_C(1) << 31) |
                          (UINT64_C(1) << 22) | (UINT64_C(1) << 19) | (UINT64_C(1) << 17) |
                          (UINT64_C(1) << 16) | (UINT64_C(1) << 15) | (UINT64_C(1) << 14) |
                          (UINT64_C(1) << 12) | (UINT64_C(1) << 11) | (UINT64_C(1) << 9) |
                          (UINT64_C(1) << 5) | (UINT64_C(1) << 1) | UINT64_C(1);
    int b;

    for (b = 15; b >= 0; b--)
    {
        uint64_t fb = ((uint64_t)((v >> b) & 1u)) ^ ((reg >> 55) & 1u);
        reg = (reg << 1) & mask;
        if (fb)
            reg ^= poly;
    }
    return reg;
}

/* Extra word 0..3 of a long sector whose 512 data words are in 'reg'. */
static uint16_t smd_ecc_word(uint64_t reg, uint32_t n)
{
    /* 56 ECC bits + 8 end-of-record bits = 64 bits = 4 words, first bit first. */
    uint64_t all = (reg << 8) | 0xFFu;
    return (uint16_t)(all >> (48u - 16u * n));
}

/* --- address fields (Write Format, M5) ---------------------------------- */

static nd_smd_track_format *smd_find_track_format(nd_smd *s, uint8_t unit,
                                                   uint32_t cylinder, uint32_t head)
{
    uint32_t i;
    for (i = 0; i < s->format_count; i++)
    {
        nd_smd_track_format *t = &s->formats[i];
        if (t->unit == unit && t->cylinder == (uint16_t)cylinder &&
            t->head == (uint8_t)head)
            return t;
    }
    return NULL;
}

/* Write Format of one track: keep its address fields if they are not the
 * natural ones (word 0 = cylinder, word 1 = head << 8 | sector), forget the
 * track if they are. Ported from nd100x smd_store_track_format. 'words' holds
 * 2 * sectors words. */
static void smd_store_track_format(nd_smd *s, uint8_t unit, uint32_t cylinder,
                                   uint32_t head, const uint16_t *words,
                                   uint32_t sectors)
{
    bool natural = true;
    uint32_t n;
    nd_smd_track_format *t;

    for (n = 0; n < sectors; n++)
    {
        if (words[2u * n] != (uint16_t)cylinder ||
            words[2u * n + 1u] != (uint16_t)((head << 8) | n))
        {
            natural = false;
            break;
        }
    }

    t = smd_find_track_format(s, unit, cylinder, head);
    if (natural)
    {
        if (t != NULL)
        {
            /* Move the last entry into the freed slot. */
            *t = s->formats[s->format_count - 1u];
            s->format_count--;
        }
        return;
    }

    if (t == NULL)
    {
        uint32_t f;
        if (s->format_count >= ND_SMD_MAX_FORMATTED_TRACKS)
        {
            /* No room: the fields are NOT kept (see
             * ND_SMD_MAX_FORMATTED_TRACKS and SMD-T2 in docs/limitations.md).
             * Say so on the trace. */
            ND_TRACE3(s->base.hal, s->base.ctx, ND_TRACE_SMD_FORMAT_FULL,
                      unit, cylinder, head);
            return;
        }
        t = &s->formats[s->format_count++];
        t->unit     = unit;
        t->cylinder = (uint16_t)cylinder;
        t->head     = (uint8_t)head;
        for (f = 0; f < ND_SMD_MAX_SECTORS_PER_TRACK; f++)
        {
            t->field[f][0] = 0;   /* nd100x memsets a new entry */
            t->field[f][1] = 0;
        }
    }

    for (n = 0; n < sectors && n < ND_SMD_MAX_SECTORS_PER_TRACK; n++)
    {
        t->field[n][0] = words[2u * n];
        t->field[n][1] = words[2u * n + 1u];
    }
}

/* Does this sector find its address on the track? On a track with the natural fields every address
 * is there. On a reformatted one the controller looks for a sector whose field
 * holds the wanted address and, finding none, ends with address mismatch
 * (status b8). ND-11.020.01 sec 3.3.1 phase 2; ported from nd100x
 * smd_address_fields_found, which looks at all sectors of a transfer in one go:
 * here smd_start_fields goes through them. */
static bool smd_address_field_found(nd_smd *s, uint8_t unit, uint32_t cylinder,
                                    uint32_t head, uint32_t sector)
{
    const nd_smd_track_format *t = smd_find_track_format(s, unit, cylinder, head);
    uint32_t f;

    if (t == NULL)
        return true;
    for (f = 0; f < s->geo_spt && f < ND_SMD_MAX_SECTORS_PER_TRACK; f++)
        if (t->field[f][0] == (uint16_t)cylinder &&
            t->field[f][1] == (uint16_t)((head << 8) | sector))
            return true;
    return false;
}

/* --- forward decls of the phase submitters ----------------------------- */
static void smd_dma_complete(void *requester, nd_dma_request *req);
static void smd_storage_complete(void *requester, nd_storage_request *req);
static void smd_start_chunk(nd_smd *s);
static void smd_start_step(nd_smd *s);
static void smd_take_go(nd_smd *s);

/* A GO has been taken and its operation has not begun yet. */
static bool smd_is_starting(const nd_smd *s)
{
    return s->phase == ND_SMD_PHASE_START_DISC   ||
           s->phase == ND_SMD_PHASE_START_CHECK  ||
           s->phase == ND_SMD_PHASE_START_FIELDS ||
           s->phase == ND_SMD_PHASE_START_RUN;
}

/* CHS -> LBA. DIVERGENCE: uses S as-is (NOT S-1), deliberate per the oracle's
 * own comment - on this "big disk" driver sector 0 is the start sector. The
 * all-zero C/H/S is special-cased to LBA 0 (used by return-to-zero seek). */
static long smd_chs_to_lba(const nd_smd *s, int cylinder, int head, int sector)
{
    if (cylinder == 0 && head == 0 && sector == 0)
        return 0;
    return ((long)cylinder * (long)s->geo_heads + head) * (long)s->geo_spt + sector;
}

/* --- ending an operation ------------------------------------------------ */

/* The interrupt at the end of an operation: raised when control bit 0
 * ("enable interrupt on device not active") is set, whether the operation
 * ended well or in error; control bit 1 is not looked at. This is what nd100x
 * does (smd_read_end, smd_timeout_end and finish_operation all test
 * interruptEnabled only). Suspected nd100x bug, see nd100x BUGS.md:
 * ND-11.020.01 sec 3.7, Fig. 14 gives INT 11 = (end of operation AND control
 * bit 0) OR (status bit 4 AND control bit 1), "Error interrupt is enabled by
 * control word bit 1", so an error end with only bit 1 set should interrupt.
 * The line is only raised here; it is dropped by IDENT and by a control word
 * that clears bit 0. */
static void smd_end_interrupt(nd_smd *s)
{
    if (s->int_enabled)
        smd_set_interrupt(s, true);
}

/* End the operation now (nd100x finish_operation / smd_read_end): not active,
 * finished (b3), flip-flops reset ("After a transfer, the upper/lower ...
 * flip-flop is reset", sec 2.8), the interrupt of Fig. 14. ND-11.020.01 sec
 * 2.5: bit 2 = "Controller active", bit 3 = "Controller finished with a device
 * operation"; an operation that ended in error has still finished, so b3 is set
 * for it too. The error bits set by the caller stay. */
static void smd_show_end(nd_smd *s)
{
    s->active = false;
    s->ready_for_transfer = true;
    smd_clear_flipflops(s);
    smd_end_interrupt(s);
}

static void smd_end_now(nd_smd *s)
{
    const uint32_t was = SMD_LOCK(s);

    s->phase = ND_SMD_PHASE_IDLE;
    if (!s->aborted)
        smd_show_end(s);
    s->aborted = false;
    s->no_dma  = false;
    SMD_UNLOCK(s, was);
}

/* The disc side sets an error bit of the command it is working on - unless a
 * device clear has ended that command meanwhile. */
static void smd_flag(nd_smd *s, bool *bit)
{
    const uint32_t was = SMD_LOCK(s);

    if (!s->aborted)
        *bit = true;
    SMD_UNLOCK(s, was);
}

/* End the operation LATER, through tick(), once the drive's time for it has
 * passed since the activation (end_delay). nd100x ends every transfer through
 * dev_queue_io_delay (at least IODELAY_HDD_SMD ticks after the GO), so the
 * controller is seen active straight after the GO; nd100x found (DISC-TEMA
 * PARITY-CHECK) that a program reading status right after the GO takes "not
 * active" as an error ("Controller not active after activate"). */
static void smd_end_later(nd_smd *s)
{
    s->phase = ND_SMD_PHASE_END_PENDING;
}

/* Write the running address and the residual count back into the registers.
 * The address counter and the word counter are one chain that steps with every
 * word moved (nd100x increment_core_address / decrement_word_counter, once per
 * word), so a driver that reads them after the command - a failed one too -
 * sees how far it got. */
static void smd_sync_progress(nd_smd *s)
{
    const uint32_t was = SMD_LOCK(s);

    if (!s->aborted)
    {
        s->core_address    = (uint16_t)(s->mem_addr & 0xFFFFu);
        s->core_address_hi = (uint16_t)((s->mem_addr >> 16) & 0xFFu);
        s->word_counter    = (uint16_t)(s->words_left & 0xFFFFu);
        s->word_counter_hi = (uint16_t)((s->words_left >> 16) & 0xFFu);
    }
    SMD_UNLOCK(s, was);
}

/* A data transfer (M0-M3) moved its last word. A test-mode M0/M3 ends with
 * data error b9 (sec 4.4, see smd_test_pattern_word; M2 too, not in the manual by
 * name: it reads the same stream), and so does a long-mode
 * read, parity or compare: ND-11.020.01 sec 5.4 (BIGFUNC) item 11, "Status bit
 * 9 is checked by reading with word count 1004B and bit 2 in ECC control
 * loaded (long bit)" - the extra 64 bits are read as part of the data field,
 * so the field no longer divides by the polynomial (nd100x, same rule). */
static void smd_transfer_done(nd_smd *s)
{
    smd_sync_progress(s);
    if (s->op != ND_SMD_OP_WRITE && (s->long_mode || s->cmd_test_mode))
        smd_flag(s, &s->crc_error);
    smd_end_later(s);
}

/* The block in flight is done: step the counters and the disk position, then
 * the next block or the end. */
static void smd_chunk_done(nd_smd *s)
{
    s->mem_addr   += s->chunk_words;
    s->words_left -= s->chunk_words;
    s->position   += (uint64_t)s->chunk_sectors * ND_SMD_SECTOR_BYTES;
    smd_sync_progress(s);

    if (s->words_left > 0)
        smd_start_chunk(s);
    else
        smd_transfer_done(s);
}

/* The media could not be read or written: the operation ends at once with
 * abnormal completion (b12), as nd100x ends it (handle_error READ_ERROR /
 * WRITE_ERROR, then finish_operation). handle_error also sets not-ready (b13),
 * but only in the status copy, and nd100x's status read (smd_read,
 * SMD_READ_STATUS_REGISTER) overwrites b13 from the unit's own diskUnitNotReady, which a media fault
 * does not touch - so the guest sees b12 only. This core shows the same.
 * Suspected nd100x bug, see nd100x BUGS.md: ND-11.020.01 sec 2.5 / sec 3.7.2
 * give the abnormal ends as SB13, SB8, SB7, SB6, SB5, so an abnormal end with
 * none of them set cannot be told apart by the guest. */
static void smd_media_fault(nd_smd *s)
{
    smd_flag(s, &s->abnormal_completion);
    smd_sync_progress(s);
    smd_end_now(s);
}

/* Stop a transfer at word 'at' of the block in flight, with the error bits the
 * caller set and abnormal completion (b12): the address and word counters stop
 * on that word, not stepped for it (nd100x: the loop leaves before
 * increment_core_address / decrement_word_counter), and the operation ends at
 * once (finish_operation). */
static void smd_stop_at(nd_smd *s, uint32_t at)
{
    s->mem_addr   += at;
    s->words_left -= at;
    smd_sync_progress(s);
    smd_flag(s, &s->abnormal_completion);
    smd_end_now(s);
}

/* A failed memory WRITE (M0, test-mode M0) or a failed field fetch of M5:
 * the word is lost, status bit 11 is set (sec 2.5: "FIFO over/underrun or
 * ND-100 Bus error"), the counters step past it and the transfer runs on: bit 11
 * is not among the abnormal ends of sec 3.7.2. M5 takes the field word as 0
 * (nd100x: "v < 0 ? 0 : v"). The engine stops a request at the failing word, so
 * the rest of the block is submitted again from the word after it. Returns false
 * when the failing word was the last of the block. */
static bool smd_skip_failed_word(nd_smd *s, const nd_dma_request *req,
                                 uint16_t *base)
{
    smd_flag(s, &s->channel_error);
    s->chunk_offset += req->words_moved + 1u;
    if (s->chunk_offset >= s->chunk_words)
        return false;
    s->dreq.mem_addr   = s->mem_addr + s->chunk_offset;
    s->dreq.buffer     = base + s->chunk_offset;
    s->dreq.word_count = s->chunk_words - s->chunk_offset;
    /* The same per-word work goes on from the word after the lost one. */
    nd_dma_submit_guarded(s->dma, &s->dreq, s->dreq._fetch, s->dreq._store, &s->no_dma);
    return true;
}

/* --- the blocks of a transfer ------------------------------------------- */

/* Size the next block. Normal mode: up to one ND page (1024 words, two
 * sectors), always WHOLE sectors on the disk - a word count that is not a
 * whole number of sectors still reads (or writes) the last sector it starts
 * (nd100x execute_go, block_counter rounds up). Long mode: one sector at a
 * time, 516 words in memory. Test mode M0/M3 never touches the disk. */
static void smd_size_chunk(nd_smd *s)
{
    if (s->long_mode)
    {
        s->chunk_words = (s->words_left < ND_SMD_LONG_SECTOR_WORDS)
                             ? s->words_left : ND_SMD_LONG_SECTOR_WORDS;
        s->chunk_sectors = 1u;
    }
    else
    {
        s->chunk_words = (s->words_left < ND_DMA_MAX_WORDS) ? s->words_left
                                                            : ND_DMA_MAX_WORDS;
        s->chunk_sectors = (s->chunk_words + SMD_SECTOR_WORDS - 1u) / SMD_SECTOR_WORDS;
    }
}

/* --- the words of a transfer --------------------------------------------- *
 * Done one word at a time by the DMA engine as each word moves (nd_dma.h). */

/* Word 'at' of the disk side of the block: the media, and in long mode after
 * the 512 data words the sector's ECC and end of record. The words are asked
 * for in order; one that is asked for again goes into the ECC once. */
static uint16_t smd_disk_word(nd_smd *s, uint32_t at)
{
    uint16_t v;

    if (s->long_mode && at >= SMD_SECTOR_WORDS)
        return smd_ecc_word(s->ecc_reg, at - SMD_SECTOR_WORDS);

    v = nd_media_word(s->block_buf, at);
    if (s->long_mode && at == s->ecc_words)
    {
        s->ecc_reg = smd_ecc_feed(s->ecc_reg, v);
        s->ecc_words++;
    }
    return v;
}

/* M0: the disk's word to ND memory. chunk_offset: see smd_skip_failed_word. */
static uint16_t smd_fetch_disk(void *requester, const nd_dma_request *req, uint32_t index)
{
    nd_smd *s = (nd_smd *)requester;
    (void)req;
    return smd_disk_word(s, s->chunk_offset + index);
}

/* --- the word buffer in test mode ---------------------------------------- *
 * Between the disc and the memory the card has a buffer of 4096 words (card 3044:
 * four 4K x 4 RAMs, ND-11.020.01 scan p.109). A real disc turns on whatever the
 * bus does, so a bus that is held for too long makes it run over (read) or empty
 * (write): status bit 11.
 *
 * Here the "disc" is a file, which waits, so with a disc nothing can be lost. In
 * test mode no disc takes part: the words come from the card's own oscillator
 * (sec 4.4, 3.3.2), a 74S00 and a 30 ns delay line on card 3043, 66-70 ns a bit.
 * That goes on whatever the bus does here too, and DISC-TEMA FUNCTION test 5 holds
 * the bus with IOX 0 until the buffer has run over.
 *
 * Without a clock (nd_bus_hal.ticks NULL) there is no time to compare with, and
 * the buffer is not looked at. */
#define SMD_BUFFER_WORDS     4096u
/* 16 bits of 66.7 ns = 1.067 us a word; a tick is 1.896 us: 16/9 words a tick. */
#define SMD_TEST_WORDS_NUM   16u
#define SMD_TEST_TICKS_DEN   9u

static void smd_buffer_start(nd_smd *s)
{
    s->buf_mem   = 0u;
    s->buf_disc  = 0u;
    s->buf_rest  = 0u;
    s->buf_from  = smd_now(s);
    /* M0: words come at once. M1, M3: the card fills the buffer first. */
    s->buf_runs  = (s->op == ND_SMD_OP_READ);
    s->buf_total = (s->base.hal != NULL && s->base.hal->ticks != NULL &&
                    s->has_flipflops && s->op != ND_SMD_OP_READ_PARITY)
                       ? s->words_left : 0u;    /* M2 moves no memory word */
}

/* What the oscillator has done until now, against what the memory side has. */
static void smd_buffer_run(nd_smd *s)
{
    uint32_t was, mem, left, words;
    uint64_t now, d;

    if (s->buf_total == 0u)
        return;

    was = SMD_LOCK(s);              /* both at one moment */
    mem = s->buf_mem;
    now = smd_now(s);
    SMD_UNLOCK(s, was);

    if (!s->buf_runs)
    {
        if (mem < SMD_BUFFER_WORDS && mem < s->buf_total)
        {
            s->buf_from = now;
            return;
        }
        s->buf_runs = true;
    }

    d = now - s->buf_from;
    s->buf_from = now;
    left = s->buf_total - s->buf_disc;
    if (d > s->buf_total)           /* long enough for all of them; no overflow below */
        d = s->buf_total;
    words       = (uint32_t)d * SMD_TEST_WORDS_NUM + s->buf_rest;
    s->buf_rest = words % SMD_TEST_TICKS_DEN;
    words      /= SMD_TEST_TICKS_DEN;
    s->buf_disc += (words < left) ? words : left;

    if (s->op == ND_SMD_OP_READ)
    {
        if (s->buf_disc < mem)
            s->buf_disc = mem;      /* the memory waits for an empty buffer */
        else if (s->buf_disc - mem > SMD_BUFFER_WORDS)
        {
            smd_flag(s, &s->channel_error);         /* overrun */
            s->buf_total = 0u;                      /* told once */
        }
    }
    else
    {
        if (mem - s->buf_disc <= SMD_BUFFER_WORDS)
            return;
        if (s->buf_disc > mem)
        {
            smd_flag(s, &s->channel_error);         /* underrun */
            s->buf_total = 0u;
        }
        else
            s->buf_disc = mem - SMD_BUFFER_WORDS;   /* the memory waits for a full one */
    }
}

/* Test mode M0: the pattern generator's word to ND memory. */
static uint16_t smd_fetch_pattern(void *requester, const nd_dma_request *req, uint32_t index)
{
    nd_smd *s = (nd_smd *)requester;
    (void)req;
    s->buf_mem = s->test_index + s->chunk_offset + index + 1u;
    return smd_test_pattern_word(s->test_index + s->chunk_offset + index);
}

/* M3: a memory word against the disk's. mismatch_at keeps the first one. */
static void smd_store_compare(void *requester, nd_dma_request *req, uint32_t index,
                              uint16_t value)
{
    nd_smd *s = (nd_smd *)requester;
    (void)req;
    if (value != smd_disk_word(s, index) && index < s->mismatch_at)
        s->mismatch_at = index;
}

/* Test mode M3: a memory word against the pattern's. */
static void smd_store_compare_pattern(void *requester, nd_dma_request *req,
                                      uint32_t index, uint16_t value)
{
    nd_smd *s = (nd_smd *)requester;
    (void)req;
    s->buf_mem = s->test_index + index + 1u;
    if (value != smd_test_pattern_word(s->test_index + index) && index < s->mismatch_at)
        s->mismatch_at = index;
}

/* Test mode M1: the words are counted and go nowhere. */
static void smd_store_test(void *requester, nd_dma_request *req, uint32_t index,
                           uint16_t value)
{
    nd_smd *s = (nd_smd *)requester;
    (void)req;
    (void)value;
    s->buf_mem = s->test_index + index + 1u;
}

static void smd_submit_dma(nd_smd *s, nd_dma_dir dir, uint16_t *buffer,
                           nd_smd_phase phase, nd_dma_fetch_fn fetch,
                           nd_dma_store_fn store)
{
    s->dreq.dir         = dir;
    s->dreq.mem_addr    = s->mem_addr;
    s->dreq.buffer      = buffer;
    s->dreq.word_count  = s->chunk_words;
    s->dreq.requester   = s;
    s->dreq.on_complete = smd_dma_complete;

    s->chunk_offset = 0;
    s->mismatch_at  = s->chunk_words;   /* none */
    s->ecc_reg      = 0;
    s->ecc_words    = 0;
    s->phase = phase;
    nd_dma_submit_guarded(s->dma, &s->dreq, fetch, store, &s->no_dma);
}

static void smd_submit_storage(nd_smd *s, nd_storage_op op, nd_smd_phase phase)
{
    s->sreq.op          = op;
    s->sreq.unit        = s->unit;
    s->sreq.position    = s->position;
    s->sreq.buffer      = (uint8_t *)s->block_buf;
    s->sreq.byte_count  = s->chunk_sectors * ND_SMD_SECTOR_BYTES;
    s->sreq.requester   = s;
    s->sreq.on_complete = smd_storage_complete;

    s->phase = phase;
    nd_storage_submit(s->store, &s->sreq);
}

/* Start the next block of the transfer in s->op. */
static void smd_start_chunk(nd_smd *s)
{
    smd_size_chunk(s);

    if (s->cmd_test_mode && s->op == ND_SMD_OP_READ)
    {
        /* Test mode M0: the pattern generator, not the disk, feeds memory. */
        s->chunk_sectors = 0;
        smd_submit_dma(s, ND_DMA_TO_MEMORY, s->block_buf, ND_SMD_PHASE_TEST_TO_MEM,
                       smd_fetch_pattern, NULL);
        return;
    }
    if (s->cmd_test_mode && s->op == ND_SMD_OP_COMPARE)
    {
        /* Test mode M3: memory is compared with the same stream. */
        s->chunk_sectors = 0;
        smd_submit_dma(s, ND_DMA_FROM_MEMORY, s->cmp_buf, ND_SMD_PHASE_TEST_COMPARE,
                       NULL, smd_store_compare_pattern);
        return;
    }
    if (s->cmd_test_mode && s->op == ND_SMD_OP_READ_PARITY)
    {
        /* Test mode M2: the pattern, and no memory cycles: nothing but counting. */
        s->mem_addr  += s->words_left;
        s->words_left = 0;
        smd_transfer_done(s);
        return;
    }
    if (s->op == ND_SMD_OP_WRITE)
    {
        /* M1: ND memory -> block_buf, then to the disk. */
        smd_submit_dma(s, ND_DMA_FROM_MEMORY, s->block_buf, ND_SMD_PHASE_DMA_FROM_MEM,
                       NULL, s->cmd_test_mode ? smd_store_test : nd_dma_media_store);
        return;
    }
    /* M0, M2, M3: read the block's sectors from the disk first. */
    smd_submit_storage(s, ND_STORAGE_READ_BLOCK, ND_SMD_PHASE_STORAGE_READ);
}

/* Write Format: fetch the next track's address fields (2 words per sector)
 * from ND memory into cmp_buf. */
static void smd_start_format_fetch(nd_smd *s)
{
    s->chunk_words = 2u * s->geo_spt;
    s->chunk_sectors = 0;
    smd_submit_dma(s, ND_DMA_FROM_MEMORY, s->cmp_buf, ND_SMD_PHASE_FORMAT_FETCH,
                   NULL, NULL);
}

/* ExecuteGO: the guest has loaded Core Address / Word Count / Block Address and
 * just wrote a control word with bit 2 (active), on a selected unit with a pack
 * mounted (smd_write_control_word checked that). The IOX write only takes the
 * registers over; the controller is active, so they cannot be loaded before the
 * operation ends. The rest is a chain of steps (see nd_smd_phase): geometry,
 * CHS->LBA, address check, write protect, address fields, then the operation -
 * nd100x execute_go, in its order.
 *
 * For a data transfer (M0-M3) tick() takes one step at a time: it uses the disc
 * and DMA queues, which belong to the disc side, and together the steps are
 * several us on the RP2350, and a program sees the controller active for longer
 * than that anyway. Every other operation takes its steps right here, as nd100x
 * does: DISC-TEMA reads the status straight after a seek and expects
 * on-cylinder to have dropped. */
static void smd_execute_go(nd_smd *s, uint64_t image_bytes, bool read_only)
{
    /* b12 reports on THIS operation. */
    s->abnormal_completion = false;

    /* So does illegal load (b5): a stray one must not keep b4 set for every
     * later command. Source: nd100x (ExecuteGO clears it, citing DISC-TEMA;
     * docs/design/DISC-TEMA-CONFORMANCE.md item 5 in the LOKI repository); NOT
     * from ND-11.020.01, which only says what sets b5. */
    s->illegal_load = false;

    /* Timeout (b6) likewise: it reports on the operation that timed out, not
     * on everything after it (nd100x execute_go). */
    s->time_out = false;

    s->go.unit = s->selected_unit;
    s->go.op   = s->device_operation;

    /* CHS latched into the "active" disk fields when GO was written. */
    s->go.image_bytes = image_bytes;
    s->go.read_only   = read_only;
    s->go.test_mode   = s->test_mode;
    s->go.long_mode   = bit_set(s->ecc_control, ECC_LONG);
    s->go.sector      = (uint32_t)s->block_address_i & 0xFFu;
    s->go.head        = ((uint32_t)s->block_address_i >> 8) & 0xFFu;
    s->go.cylinder    = (uint32_t)s->block_address_ii;
    s->go.mem_addr    = ((uint32_t)s->core_address_hi << 16) | s->core_address;
    s->go.words       = ((uint32_t)s->word_counter_hi << 16) | s->word_counter;
    s->go.at          = smd_now(s);
    s->go_pending     = true;

    /* Not idle: a device clear has ended a command that the disc side is not
     * out of yet. tick() takes this one when it is. */
    if (s->go.op > ND_SMD_OP_COMPARE && s->phase == ND_SMD_PHASE_IDLE)
    {
        smd_take_go(s);
        while (smd_is_starting(s))
            smd_start_step(s);
    }
}

/* The waiting command becomes the one under way. Only with the phase idle, and
 * with the bus side kept out. */
static void smd_take_go(nd_smd *s)
{
    /* The oscillator of a test mode command stops with its command. One that a
     * device clear ended half way would count on through this one. */
    s->buf_total = 0u;

    s->go_pending        = false;
    s->unit              = s->go.unit;
    s->op                = s->go.op;
    s->start_image_bytes = s->go.image_bytes;
    s->start_read_only   = s->go.read_only;
    s->cmd_test_mode     = s->go.test_mode;
    s->cmd_long_mode     = s->go.long_mode;
    s->start_sector      = s->go.sector;
    s->start_head        = s->go.head;
    s->start_cylinder    = s->go.cylinder;
    s->mem_addr          = s->go.mem_addr;
    s->words_left        = s->go.words;
    s->test_index        = 0;
    s->end_from          = s->go.at;
    s->end_delay         = ND_SMD_END_DELAY_TICKS;   /* unless the drive has work */
    s->phase             = ND_SMD_PHASE_START_DISC;
}

/* START_CHECK: is the command possible on this disc? */
static void smd_start_check(nd_smd *s)
{
    long lba, max_lba;
    uint64_t position, max_position;
    const uint8_t unit_bit = (uint8_t)(1u << s->unit);
    const bool transfer = (s->op <= ND_SMD_OP_COMPARE);
    uint32_t was;

    lba      = smd_chs_to_lba(s, (int)s->start_cylinder, (int)s->start_head,
                              (int)s->start_sector);
    position = (uint64_t)lba * s->geo_bps;

    /* Only a transfer (M0-M3) consumes the unit's seek-complete condition: "the
     * condition will last until a transfer command is given" (ND-11.020.01,
     * seek-condition register). nd100x found that clearing it on every GO made
     * an M6 on a unit whose seek had already completed wipe the very bit it was
     * about to search for. */
    if (transfer)
    {
        was = SMD_LOCK(s);
        s->seek_complete_bits &= ~(int32_t)unit_bit;
        SMD_UNLOCK(s, was);
    }

    /* --- address-mismatch check (oracle ExecuteGO bounds) --------------- *
     * Compare against the geometry's maximum position, and reject a cylinder,
     * head or sector out of range - EXCEPT in test mode. Each part is checked
     * on its own. The oracle compared the HEAD with the cylinder limit (a
     * slip nd100x also fixed): heads past the last one passed and read another
     * track, and the cylinder limit itself passed the "greater than" LBA test. */
    max_lba      = smd_chs_to_lba(s, (int)s->geo_max_cyl, (int)s->geo_heads,
                                  (int)s->geo_spt);
    max_position = (uint64_t)max_lba * s->geo_bps;

    if (!s->cmd_test_mode &&
        (position > max_position ||
         s->start_cylinder >= s->geo_max_cyl ||
         s->start_head >= s->geo_heads ||
         s->start_sector >= s->geo_spt))
    {
        smd_flag(s, &s->address_mismatch);
        /* DISC-TEMA (Read-Seek-Condition test): an illegal block address must
         * also raise seek-error (seek-condition b11) - "address greater than the
         * maximum number of tracks" is a seek-error condition (ND-11.020.01
         * sec.2.3). The manual says only M7 return-to-zero clears it; this
         * model (and nd100x) also clears it on M4 and M6 - see the M7 case. See
         * docs/design/DISC-TEMA-CONFORMANCE.md item 6 in the LOKI repository. */
        smd_flag(s, &s->seek_error);
        smd_flag(s, &s->abnormal_completion);
        smd_end_now(s);
        return;
    }

    /* --- write-protect check for the write-type operations -------------- *
     * DIVERGENCE: the C# oracle, on a write-protected disk, only sets
     * diskUnitNotReady and RETURNS - leaving active set and queuing NO
     * completion, which would HANG the guest. We follow the nd100x C reference
     * instead: diskUnitNotReady, abnormal completion, and the operation ends
     * (finish_operation), so the guest never hangs. */
    if (s->start_read_only &&
        (s->op == ND_SMD_OP_WRITE || s->op == ND_SMD_OP_WRITE_FORMAT))
    {
        smd_flag(s, &s->disk_unit_not_ready[s->unit]);
        smd_flag(s, &s->abnormal_completion);
        smd_end_now(s);
        return;
    }

    s->position = position;

    /* Long mode applies to M0-M3 and not in test mode (sec 2.8 bit 2). */
    s->long_mode = s->cmd_long_mode && transfer && !s->cmd_test_mode;

    /* A transfer operation CONSUMES any outstanding seek: a later M6 with no
     * NEW seek must time out (nd100x, DISC-TEMA section 6). */
    if (transfer)
    {
        /* Whole sectors of 512 words, in long mode too, as nd100x counts. */
        if (!s->cmd_test_mode)
            s->end_delay = smd_drive_ticks(s, s->start_cylinder, s->start_sector,
                                           (s->words_left + SMD_SECTOR_WORDS - 1u) /
                                               SMD_SECTOR_WORDS);
        else if (s->words_left * SMD_TEST_TICKS_DEN / SMD_TEST_WORDS_NUM > s->end_delay)
            /* The oscillator's time for the words (smd_buffer_run). */
            s->end_delay = s->words_left * SMD_TEST_TICKS_DEN / SMD_TEST_WORDS_NUM;
        was = SMD_LOCK(s);
        s->seek_issued_mask &= (uint8_t)~unit_bit;
        SMD_UNLOCK(s, was);
    }

    /* Every transfer checks the address field of each sector it touches
     * (ND-11.020.01 sec 3.3.1 phase 2). nd100x: DISC-TEMA FUNCTION test 5
     * formats a track with its sectors numbered 040-061 and requires the read
     * of sector 0 to end in address mismatch. The operation still ends later,
     * like any transfer (sec 3.7.2 abnormal end 2: "Address mismatch (SB8)
     * occurs when not formatting"). The sector count is nd100x's: the word
     * count in 512-word sectors, rounded up, in long mode too. With no track
     * reformatted every address is there and nothing has to be looked for. */
    if (transfer && !s->cmd_test_mode && s->format_count != 0u)
    {
        s->field_cylinder = s->start_cylinder;
        s->field_head     = s->start_head;
        s->field_sector   = s->start_sector;
        s->field_count    = (s->words_left + SMD_SECTOR_WORDS - 1u) / SMD_SECTOR_WORDS;
        s->phase = ND_SMD_PHASE_START_FIELDS;
    }
    else
    {
        s->phase = ND_SMD_PHASE_START_RUN;
    }
}

/* START_FIELDS: does the next sector of the transfer find its address? One a
 * tick: a transfer can run over hundreds of sectors. It goes on to the next head
 * at the end of a track. */
static void smd_start_fields(nd_smd *s)
{
    if (s->field_count == 0u)
    {
        s->phase = ND_SMD_PHASE_START_RUN;
        return;
    }
    if (!smd_address_field_found(s, s->unit, s->field_cylinder, s->field_head,
                                 s->field_sector))
    {
        smd_flag(s, &s->address_mismatch);
        smd_flag(s, &s->abnormal_completion);
        smd_end_later(s);
        return;
    }
    s->field_count--;
    if (++s->field_sector >= s->geo_spt)
    {
        s->field_sector = 0;
        if (++s->field_head >= s->geo_heads)
        {
            s->field_head = 0;
            s->field_cylinder++;
        }
    }
}

/* START_RUN: the operation begins. An operation that is not waiting for anything
 * ends here. */
static void smd_start_run(nd_smd *s)
{
    const uint8_t  unit_bit   = (uint8_t)(1u << s->unit);
    const uint32_t word_count = s->words_left;

    /* Undefined operations leave the controller active with nothing running. */
    s->phase = ND_SMD_PHASE_IDLE;

    switch (s->op)
    {
    case ND_SMD_OP_READ:
    case ND_SMD_OP_WRITE:
    case ND_SMD_OP_READ_PARITY:
    case ND_SMD_OP_COMPARE:
        /* M0: read disk blocks into ND memory. M1: write ND memory to disk
         * blocks.
         *
         * M2: the blocks are read from the disk and the words COUNTED, but
         * "No data transfer to the computer memory is performed" (ND-11.020.01,
         * "M2: Read parity transfer"). The card ends an M2 on word count zero
         * (sec 3.7.2: "M1,M2,M3 : SEC x WCZ x FIFOEMPTY"). The address and word
         * counters are one Am2942 chain stepped together by ENABLE COUNTERS
         * (card 3044 sheet 3), so mem_addr advances with the count exactly as
         * in an M0 - only the memory cycle is missing. The CRC compare itself
         * is not modelled; a media read fault still ends the command through
         * the same error path as an M0.
         *
         * M3: the disk block is read, then the same words are read from ND
         * memory and compared bit by bit; a mismatch sets compare error (b10).
         * Nothing is written to memory. The counters step as in M0.
         *
         * Test mode: M0, M2 and M3 run against the pattern generator, M1 only
         * fetches its words; none of them touches the disc. A zero word count still ends later. */
        if (s->cmd_test_mode)
            smd_buffer_start(s);
        if (s->words_left > 0)
            smd_start_chunk(s);
        else
            smd_transfer_done(s);
        break;

    /* SEEKS (M4/M7). Two things happen, on two timescales (nd100x execute_go):
     *  - the CONTROLLER is finished as soon as the drive accepted the command:
     *    ND-11.020.01 on M4, "as soon as this function is accepted by the disk,
     *    the operation will be completed", and sec 3.7.2 normal ends 2 and 4
     *    (M4 * not ON cyl, RTZ * not ON cyl) - so the operation ends NOW;
     *  - the DRIVE drops on-cylinder and moves its heads on its own; when they
     *    arrive it raises on-cylinder again and, for M4, the unit's
     *    seek-complete pulse (tick(), seek_delay), which is what a Seek
     *    Complete Search (M6) waits for.
     * nd100x found that keeping the controller active for the whole head
     * movement made the M6 that SINTRAN's WSEEK gives right after its status
     * poll an illegal load. */
    case ND_SMD_OP_INITIATE_SEEK:
        /* The seek address is validated even in TEST MODE (the address check
         * above is test-mode-exempt): control word bit 2 hands the cylinder to
         * the drive's servo, and a cylinder outside the recording field is a
         * SEEK ERROR whatever mode the controller is in ("an address greater
         * than the maximum number of tracks has been selected", seek-condition
         * b11). nd100x, DISC-TEMA section 7. */
        if (s->start_cylinder >= s->geo_max_cyl)
        {
            s->seek_error = true;
            s->address_mismatch = true;
            s->abnormal_completion = true;
            smd_end_now(s);
            break;
        }
        s->seek_error = false;
        smd_heads_move(s, s->start_cylinder, false);
        s->seek_issued_mask    |= unit_bit;
        smd_end_now(s);
        break;

    case ND_SMD_OP_RETURN_TO_ZERO:
        /* M7: seek to cylinder 0 and clear the seek error. NB: M4 and M6 clear
         * it too - the oracle (nd100x device_smd.c) sets seekError=0 in all of
         * INITIATE_SEEK / SEEK_COMPLETE / RETURN_TO_ZERO. (An earlier comment
         * here wrongly said "only M7 does"; the code was always right.)
         * On-cylinder drops now and comes back when the arm is on cylinder 0;
         * no seek-complete pulse comes (nd100x smd_rtz_end: the manual ties that
         * condition to "the initiate seek commands", and DISC-TEMA section 7
         * reads the seek condition after an RTZ "With no previous
         * Initiate-Seek" expecting bits 0-7 zero - inferred there, the manuals
         * do not state the RTZ case). The unit is still marked as having a
         * seek issued, as nd100x does. */
        s->seek_error = false;
        smd_heads_move(s, 0u, true);
        s->seek_issued_mask    |= unit_bit;
        smd_end_now(s);
        break;

    case ND_SMD_OP_SEEK_COMPLETE:
        /* M6: "This function will enable the controller to go into a waiting
         * state, until any unit has completed a seek. This function is
         * independent of the unit select code in the control word."
         * (ND-11.020.01, M6.) The search ends, with an end-of-operation
         * interrupt, when a unit with a seek outstanding shows its pulse (sec
         * 3.7.2 normal end 5, M6 * SEEKC); with no pulse inside the window the
         * controller times out (status b6). With no seek outstanding at all
         * there is no pulse to find: the controller still stays ACTIVE for the
         * whole window and only then times out (nd100x; DISC-TEMA section 6,
         * "Seek Complete Search (with no previous seek), Status Bit 6b
         * (timeout) is 0 !" and "Status Bit 2b (active) becomes 0
         * immediately !!"). The seek error is cleared only when a seek is
         * outstanding, as in nd100x. */
        if (s->seek_issued_mask != 0u)
            s->seek_error = false;
        s->search_from = smd_now(s);
        s->phase = ND_SMD_PHASE_SEARCH;
        break;

    case ND_SMD_OP_WRITE_FORMAT:
    {
        /* M5. ND-11.020.01 sec 2.8: "When executing M5 (Write Format), ... the
         * Word Count is set to twice the number of sectors to be formatted" -
         * the controller DMA-reads two words of address field per sector. A
         * count that is not a whole number of track specifications leaves the
         * controller waiting for format data that never lines up with the
         * sector pulses -> the controller timeout, status b6 (nd100x; DISC-TEMA
         * section 5 provokes this with WC 30000B and demands "Bit 6b
         * (timeout)"). nd100x ends that case at once. */
        uint32_t fmt_words = 2u * s->geo_spt;
        if (fmt_words == 0u || word_count == 0u || (word_count % fmt_words) != 0u)
        {
            smd_flag(s, &s->time_out);
            smd_flag(s, &s->abnormal_completion);
            smd_end_now(s);
            break;
        }
        /* Each track gets the address fields the program supplied, track after
         * track with head advance. The memory address and word count registers
         * are not stepped (nd100x reads the fields through a copy of the
         * address). Formatting starts at the index and writes whole
         * revolutions (sec 3.7.2 normal end 3, "completion of formatting one
         * track"): tick() works out how long. */
        s->fmt_tracks_left = word_count / fmt_words;
        s->fmt_cylinder    = s->start_cylinder;
        s->fmt_head        = s->start_head;
        if (s->geo_spt > ND_SMD_MAX_SECTORS_PER_TRACK)
        {
            /* nd100x stores nothing for a track longer than its table. */
            smd_end_later(s);
            break;
        }
        /* The DMA queue belongs to the disc side: tick() fetches. */
        s->phase = ND_SMD_PHASE_START_FORMAT;
        break;
    }

    case ND_SMD_OP_RUN_ECC:
        /* M8: run ECC.
         * DIVERGENCE: the oracle/C reference used to be buggy - it did `break;`
         * with NO completion queued, so a real guest waiting for the interrupt
         * would HANG. nd100x now ends it at once (finish_operation), as this
         * does. No ECC math is modelled (SMD-T8 in docs/limitations.md). */
        smd_end_now(s);
        break;

    case ND_SMD_OP_SELECT_RELEASE:
        /* M9: release the drive selection.
         * DIVERGENCE: the oracle NULLs the selection and RETURNS with no
         * completion (active stays set - it would HANG). We null the selection
         * AND complete so the guest never hangs; nd100x now does the same. */
        s->disk_selected = false;
        smd_end_now(s);
        break;

    default:
        /* Codes 10-15 are not defined (sec 2.6). As nd100x (execute_go,
         * "default: break"): nothing is done and nothing ends the operation, so
         * the controller stays active (status b2) until a device clear
         * (control bit 4). No completion and no interrupt.
         * Suspected nd100x bug, see nd100x BUGS.md: ND-11.020.01 sec 2.6 lists
         * no codes 10-15, and an active controller that never finishes hangs
         * any guest that waits on it (every other GO ends, sec 3.7). */
        break;
    }
}

/* One step of the start of a command. Every step moves the phase on, or in
 * START_FIELDS counts field_count down, so the chain always ends. */
static void smd_start_step(nd_smd *s)
{
    switch (s->phase)
    {
    case ND_SMD_PHASE_START_DISC:
        /* The layout from the unit's image size (nd100x rule, see above). */
        smd_select_geometry(s, s->start_image_bytes);
        s->phase = ND_SMD_PHASE_START_CHECK;
        break;
    case ND_SMD_PHASE_START_CHECK:
        smd_start_check(s);
        break;
    case ND_SMD_PHASE_START_FIELDS:
        smd_start_fields(s);
        break;
    case ND_SMD_PHASE_START_RUN:
        smd_start_run(s);
        break;
    default:
        break;
    }
}

/* A DMA request completed. Advance the phase machine. */
static void smd_dma_complete(void *requester, nd_dma_request *req)
{
    nd_smd *s = (nd_smd *)requester;
    uint32_t i;
    /* Words of the block that arrived (a failed request stops at its failing
     * word; the compare phases are never submitted again part way). */
    uint32_t valid = req->error ? req->words_moved : s->chunk_words;

    if (nd_look_flag(&s->aborted))
    {
        smd_end_now(s);             /* a device clear ended the command */
        return;
    }
    smd_buffer_run(s);

    switch (s->phase)
    {
    case ND_SMD_PHASE_DMA_COMPARE:
        /* M3: one block of memory words arrived, each compared with the disk's
         * as it came (smd_store_compare). As nd100x (execute_go,
         * DEVICE_OP_COMPARE_TRANSFER): the first difference, or a failed memory
         * read, is a compare error (b10) - handle_error(COMPARER_ERROR), which
         * also sets abnormal completion (b12) - and the operation ends at once
         * with the counters on that word. Suspected nd100x bug, see nd100x
         * BUGS.md: ND-11.020.01 M3 says only "A mismatch causes compare error to
         * be set", and sec 3.7.2 / Fig. 14 do not list compare error among the
         * abnormal ends (SB13, SB8, SB7, SB6, SB5), so the card should neither
         * set b12 nor stop. */
        i = (s->mismatch_at < valid) ? s->mismatch_at : valid;
        if (i < valid || req->error)
        {
            smd_flag(s, &s->comparer_error);
            if (req->error && i == valid)
                smd_flag(s, &s->channel_error);     /* sec 2.5: a bus error */
            smd_stop_at(s, i);
            break;
        }
        smd_chunk_done(s);
        break;

    case ND_SMD_PHASE_TEST_COMPARE:
        /* Test mode M3: memory against the pattern stream. As nd100x
         * (execute_go, test-mode compare): the first difference, or a failed
         * memory read, is compare error (b10) with data error (b9) and abnormal
         * completion (b12), and the operation ends at once. Suspected nd100x
         * bug, see nd100x BUGS.md: the same sec 3.7.2 / Fig. 14 reason as the
         * disk compare above. */
        i = (s->mismatch_at < valid) ? s->mismatch_at : valid;
        if (i < valid || req->error)
        {
            smd_flag(s, &s->comparer_error);
            smd_flag(s, &s->crc_error);
            if (req->error && i == valid)
                smd_flag(s, &s->channel_error);
            smd_stop_at(s, i);
            break;
        }
        s->test_index += s->chunk_words;
        smd_chunk_done(s);
        break;

    case ND_SMD_PHASE_TEST_TO_MEM:
        /* Test mode M0: one block of the pattern reached ND memory. */
        if (req->error && smd_skip_failed_word(s, req, s->block_buf))
            break;
        s->test_index += s->chunk_words;
        smd_chunk_done(s);
        break;

    case ND_SMD_PHASE_DMA_TO_MEM:
        /* One M0 block reached ND memory. Advance and loop or finish. */
        if (req->error && smd_skip_failed_word(s, req, s->block_buf))
            break;
        smd_chunk_done(s);
        break;

    case ND_SMD_PHASE_DMA_FROM_MEM:
    {
        if (req->error)
        {
            /* M1, a failed memory read. As nd100x (execute_go,
             * DEVICE_OP_WRITE_TRANSFER: dev_dma_read < 0 ->
             * handle_error(READ_ERROR), finish_operation): abnormal completion
             * (b12) and the operation ends at once with the counters on the
             * failing word. handle_error also sets b13, but in a copy of the
             * status that nd100x's status read overwrites from the unit, so b13
             * is not seen and is not set here. One thing cannot be matched:
             * nd100x writes the disk only after the whole transfer has come
             * from memory, so a failure writes nothing, while here the blocks
             * before the failing one are already on the disk (SMD-T6 in
             * docs/limitations.md). Status bit 11 tells the cause (sec 2.5: "FIFO
             * over/underrun or ND-100 Bus error"). */
            smd_flag(s, &s->channel_error);
            smd_stop_at(s, valid);
            break;
        }
        /* One M1 block came from ND memory into block_buf. Only the data words
         * go to the disk: in long mode the 4 words after each 512 are the ECC
         * and end of record the program supplies, and the image file has
         * nowhere to keep them (nd100x BUGS.md S3). A count that ends inside a
         * sector writes zero for the rest of it (nd100x BUGS.md S5: sec 2.8
         * says the count is a whole number of sectors for M0-M3, so what the
         * drive writes after the last word is not described). */
        if (s->cmd_test_mode)
        {
            /* Test mode has no disc in it: ND-11.020.01 chapter 4 runs it (step 3)
             * before a drive is connected (step 4), and its block address is "a
             * special pattern used only in test mode" (4.4.1). The words are
             * counted and go nowhere. DISC-TEMA FUNCTION test 5 does this with
             * cylinder 52525B; it went to the disc image until 2026-12-29. */
            s->test_index += s->chunk_words;
            smd_chunk_done(s);
            break;
        }
        s->fill_at = s->chunk_words;
        if (s->long_mode && s->fill_at > SMD_SECTOR_WORDS)
            s->fill_at = SMD_SECTOR_WORDS;
        if (s->fill_at < s->chunk_sectors * SMD_SECTOR_WORDS)
            s->phase = ND_SMD_PHASE_WRITE_FILL;   /* tick(): a few at a time */
        else
            smd_submit_storage(s, ND_STORAGE_WRITE_BLOCK, ND_SMD_PHASE_STORAGE_WRITE);
        break;
    }

    case ND_SMD_PHASE_FORMAT_FETCH:
        /* A failed memory read gives the field word 0 (nd100x: "v < 0 ? 0 : v")
         * and the fetch carries on with the next word. */
        if (req->error)
        {
            s->cmp_buf[s->chunk_offset + req->words_moved] = 0;
            if (smd_skip_failed_word(s, req, s->cmp_buf))
                break;
        }
        /* One track's address fields are in cmp_buf: keep them if they are not
         * the natural ones, then the next track (head advance, then cylinder). */
        smd_store_track_format(s, s->unit, s->fmt_cylinder, s->fmt_head,
                               s->cmp_buf, s->geo_spt);
        s->mem_addr += s->chunk_words;   /* the working copy only */
        if (++s->fmt_head >= s->geo_heads)
        {
            s->fmt_head = 0;
            s->fmt_cylinder++;
        }
        if (--s->fmt_tracks_left > 0u)
            smd_start_format_fetch(s);
        else
            smd_end_later(s);
        break;

    default:
        break;
    }
}

/* A storage request completed. Advance the phase machine. */
static void smd_storage_complete(void *requester, nd_storage_request *req)
{
    nd_smd *s = (nd_smd *)requester;

    if (nd_look_flag(&s->aborted))
    {
        smd_end_now(s);             /* a device clear ended the command */
        return;
    }

    switch (s->phase)
    {
    case ND_SMD_PHASE_STORAGE_READ:
        if (req->error)
        {
            smd_media_fault(s);    /* READ_ERROR */
            break;
        }
        /* Raw media bytes are in block_buf. smd_disk_word gives the words. */

        if (s->op == ND_SMD_OP_READ_PARITY)
        {
            /* M2: the block is read and the words counted, but nothing goes
             * to ND memory. Step the address and word counters as a pair, as
             * an M0 does after its DMA, and read the next block or finish. */
            smd_chunk_done(s);
            break;
        }

        if (s->op == ND_SMD_OP_COMPARE)
        {
            /* M3: read the same words from ND memory into cmp_buf. */
            smd_submit_dma(s, ND_DMA_FROM_MEMORY, s->cmp_buf, ND_SMD_PHASE_DMA_COMPARE,
                           NULL, smd_store_compare);
            break;
        }

        /* M0: the words go to ND memory. */
        smd_submit_dma(s, ND_DMA_TO_MEMORY, s->block_buf, ND_SMD_PHASE_DMA_TO_MEM,
                       smd_fetch_disk, NULL);
        break;

    case ND_SMD_PHASE_STORAGE_WRITE:
        if (req->error)
        {
            /* Media write fault -> the unit reports not ready (nd100x
             * handle_error WRITE_ERROR). It used to be compare error, from the
             * oracle's WriteBlock; b10 is the M3 result (sec 2.5, M3). */
            smd_media_fault(s);
            break;
        }
        /* One M1 block written. Advance and loop or finish. */
        smd_chunk_done(s);
        break;

    default:
        break;
    }
}

/* --- register writes --------------------------------------------------- */

/* Illegal load (status b5): the write is dropped, b5 and abnormal completion
 * (b12) are set, and the controller is NOT stopped - an in-flight transfer
 * runs on (DISC-TEMA Status Register bits test; nd100x handle_error for
 * DISK_ERR_ILLEGAL_WHILE_ACTIVE and ND_SMD.v in nd-120 do the same). b5 is
 * per-operation - cleared at the next GO (smd_execute_go). See
 * docs/design/DISC-TEMA-CONFORMANCE.md item 5 in the LOKI repository.
 * NOTE: the RetroCore oracle currently calls HandleError here and must take the
 * same fix to stay aligned.
 *
 * No interrupt is raised, as in nd100x (smd_write: handle_error then return,
 * no dev_set_interrupt_status). Suspected nd100x bug, see nd100x BUGS.md:
 * status bit 4 follows b5, and ND-11.020.01 sec 3.7, Fig. 14 takes the error
 * interrupt straight from status bit 4 AND control bit 1. */
static void smd_illegal_load(nd_smd *s)
{
    s->illegal_load = true;
    s->abnormal_completion = true;
}

/* Is loading a data register (memory address, block address, word counter,
 * ECC control) illegal right now? nd100x load_is_illegal, two conditions:
 *  - ND-11.020.01 sec 2.5 bit 5: "Load of any register while STATUS BIT 2 is
 *    true" - the controller is ACTIVE;
 *  - ND-830005.3 (DISC-TEMA) status-bit table, bit 5: "Illegal load, i.e. load
 *    while the unit is NOT ON CYLINDER" - DISC-TEMA section 5 loads a register
 *    right after a seek, while the heads move. Only with a real, mounted unit
 *    selected: with no drive there is no on-cylinder signal at all.
 * The CONTROL WORD is NOT gated by on-cylinder (only by active, with device
 * clear excepted): it has to be loadable off cylinder, or the seek commands
 * that MOVE the heads could never be given. */
static bool smd_load_is_illegal(nd_smd *s)
{
    if (s->active)
        return true;
    if (s->disk_selected && smd_unit_attached(s, s->selected_unit) &&
        !s->on_cylinder[s->selected_unit])
        return true;
    return false;
}

/* Load Core Address (+1, CWR=0), through the memory address / word count
 * flip-flop ma_wc_ff (see nd_smd.h). The first access of a pair loads all 24
 * bits - bits 16-23 from A bits 0-7 (through the 11B byte swapper on card
 * 3044), bits 0-15 from A; the second loads bits 0-15 only. Loading while
 * active or off cylinder is an illegal load. */
static void smd_write_core_address(nd_smd *s, uint16_t value)
{
    if (smd_load_is_illegal(s))
    {
        smd_illegal_load(s);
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

/* Load ECC Control (+7, CWR=1): ONE write loads the whole register (bits 0-6,
 * ND-11.020.01 sec 2.8). Only the word count is "loaded by two successive
 * instructions"; the ECC control register has no such rule, and the card's
 * flip-flop does not toggle on it (card 3044 sheet 3, see ma_wc_ff in
 * nd_smd.h). nd100x does the same: it found that a flip-flop of its own made
 * the first write - the only one DISC-TEMA and SINTRAN make - go to an unused
 * upper half, so the long bit was never seen. This register used to take two
 * writes here (wc_eccw_ff), as ND_SMD.v in nd-120 still does (s_wc_eccw_ff);
 * that disagreement is SMD-T4 in docs/limitations.md. */
static void smd_write_ecc_control(nd_smd *s, uint16_t value)
{
    s->ecc_control = value;
    if (bit_set(value, ECC_RESET))
        s->ecc_count = 0;                  /* bit 0: reset ECC               */
    if (bit_set(value, ECC_FORCE_PARITY))
        s->hw_error2 = true;               /* bit 1: force ECC parity error;
                                            * status b7 is "... ECC parity
                                            * error" (sec 2.5)               */
    /* bit 2 (Long) is used by the next transfer (smd_execute_go); bits 3-6
     * (sector formats) are not modelled. */
}

/* Load Control Word (+5): the GO / opcode register. Ported from the oracle's
 * LoadControlWord in program order, with nd100x's changes. */
static void smd_write_control_word(nd_smd *s, uint16_t value)
{
    /* The Control Word is a register like any other, so loading it while
     * status bit 2 is true is an illegal load and raises b5 (ND-11.020.01 sec
     * 2.5; nd100x, from DISC-TEMA "Error after Illegal Load (Control Word), Bit
     * 5b was 0 !"). It used to be ignored without a trace. Device clear
     * (bit 4) is the one exception: it is the programmed master clear
     * (ND-11.013.01A: "Programmed master clear, i.e., control word bit 4
     * (device clear)") and must always reach the controller, or an active
     * controller could never be recovered. */
    if (s->active && !bit_set(value, CTL_DEVICE_CLEAR))
    {
        smd_illegal_load(s);
        return;
    }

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
     * ignore bits 5-6). Mirrors nd100x device_smd.c (Load Control Word,
     * !hasFlipFlops). NB: when this was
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
         * is only set once an initiate seek has been issued. It forgets the
         * seeks given (nd100x: DISC-TEMA section 7 reads the seek condition
         * after a clear "With no previous Initiate-Seek"). */
        s->seek_issued_mask = 0;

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

        /* A command not begun is gone. One under way is given up: the disc side
         * finds out at its next step, and nothing of it shows any more - it must
         * not end the command given after this clear. A sector or DMA transfer
         * already started still runs to its end first. */
        s->go_pending = false;
        if (smd_look_phase(s) != ND_SMD_PHASE_IDLE)
            s->aborted = true;
    }

    /* No forcing of on-cylinder here (the oracle sets it on every control word,
     * which made status b14 permanently 1): on-cylinder is drive state, and a powered-up drive sits on cylinder. Source:
     * nd100x (device_smd.c), whose DISC-TEMA fixes removed the forcing; NOT from
     * ND-11.020.01, which only says it drops on an initiate seek and returns on
     * arrival. */

    /* Latch CWR last (the oracle sets it right before dispatch). */
    s->cwr_bit = bit_set(value, CTL_REGISTER_MUX);

    if (s->active)
    {
        uint64_t image_bytes = 0;
        bool read_only = false;
        bool attached  = false;

        /* A GO on a unit that is not there (4-7) or has no pack mounted is the
         * "read from a NOT specified unit" case: hardware error (b7) with
         * not-ready (b13, forced by the status read), abnormal completion, and
         * the operation must still end (nd100x; DISC-TEMA "Read (from NOT
         * specified unit), Status Bit 7b is 0 !"). */
        if (!s->disk_selected ||
            !smd_unit_info(s, s->selected_unit, &image_bytes, &read_only, &attached) ||
            !attached)
        {
            s->hw_error2 = true;          /* status bit 7 */
            s->abnormal_completion = true;
            smd_show_end(s);              /* the phase is the disc side's */
            return;
        }
        s->disk_unit_not_ready[s->selected_unit] = false;

        /* Status bit 3 is "controller finished with a device operation"
         * (ND-11.020.01 sec 2.5): it drops at GO and comes back when the
         * operation ends. nd100x: SINTRAN's WSEEK (IP-P2-DISK-START.NPL) polls
         * this bit after Initiate Seek before it gives the Seek Complete
         * Search. */
        s->ready_for_transfer = false;

        smd_execute_go(s, image_bytes, read_only);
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

/* No command: the working fields as at power-up. */
static void smd_forget_command(nd_smd *s)
{
    s->phase = ND_SMD_PHASE_IDLE;
    s->op = ND_SMD_OP_READ;
    s->aborted = false;
    s->no_dma = false;
    s->unit = 0;
    s->mem_addr = 0;
    s->position = 0;
    s->words_left = 0;
    s->chunk_words = 0;
    s->chunk_sectors = 0;
    s->long_mode = false;
    s->test_index = 0;
    s->end_from = 0;
    s->start_image_bytes = 0;
    s->start_read_only = false;
    s->cmd_test_mode = false;
    s->cmd_long_mode = false;
    s->start_cylinder = 0;
    s->start_head = 0;
    s->start_sector = 0;
    s->field_cylinder = 0;
    s->field_head = 0;
    s->field_sector = 0;
    s->field_count = 0;
    s->search_from = 0;
    s->fmt_tracks_left = 0;
    s->fmt_cylinder = 0;
    s->fmt_head = 0;
    s->geo_image_bytes = 0;
    s->geo_heads = 0;      /* 0: none chosen yet */
    s->geo_spt = 0;
    s->geo_max_cyl = 0;
    s->geo_bps = ND_SMD_SECTOR_BYTES;
    s->buf_mem = 0;
    s->buf_disc = 0;
    s->buf_total = 0;      /* 0: no oscillator running (smd_buffer_run) */
    s->buf_rest = 0;
    s->buf_from = 0;
    s->buf_runs = false;
}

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
        s->seek_delay[u]  = 0;
        s->seek_rtz[u]    = false;
    }

    s->seek_complete_bits = 0;
    s->seek_issued_mask   = 0;

    s->device_operation = ND_SMD_OP_READ;

    s->core_address = 0;
    s->core_address_hi = 0;
    s->word_counter = 0;
    s->word_counter_hi = 0;
    s->ecc_control = 0;
    s->ecc_pattern = 0;
    s->ecc_count = 0;
    s->block_address_i = 0;
    s->block_address_ii = 0;

    s->go_pending = false;

    /* The fields below belong to the disc side, and a master clear may come in
     * the middle of its work. A command under way is given up, as at a device
     * clear, and here it moves no more words either: after a master clear nothing
     * of the old command may reach ND memory. */
    if (s->phase != ND_SMD_PHASE_IDLE)
    {
        s->aborted = true;
        s->no_dma  = true;
    }
    else
    {
        smd_forget_command(s);
    }

    /* The Write Format table is NOT cleared: it stands for the address fields
     * on the packs, which a master clear does not touch (cleared in
     * nd_smd_init only; nd100x smd_reset leaves it too). */

    nd_device_clear_interrupt(dev, dev->int_level);
}

/* Words zeroed per tick in WRITE_FILL: well under 1 us, so the bus loop is
 * never held (see nd_dma.h). */
#define SMD_FILL_WORDS_PER_TICK 16u

static uint16_t smd_tick(nd_device *dev)
{
    nd_smd *s = (nd_smd *)dev;
    uint32_t u, was;
    uint64_t now;

    s->calls++;
    smd_look_at_pack(s, smd_now(s));

    /* The drives: heads arrive when their seek time has run out (nd100x
     * smd_seek_end / smd_rtz_end, queued at the GO). On cylinder again, and
     * for an initiate seek the unit's seek-complete pulse. No interrupt by
     * itself: a Seek Complete Search (M6) is what turns the pulse into one. */
    was = SMD_LOCK(s);
    now = smd_now(s);           /* with the lock: no delay began after this */
    for (u = 0; u < ND_SMD_MAX_UNITS; u++)
    {
        if (s->seek_delay[u] > 0u && now - s->seek_from[u] >= s->seek_delay[u])
        {
            s->seek_delay[u] = 0u;
            s->on_cylinder[u] = true;
            if (!s->seek_rtz[u])
                s->seek_complete_bits |= (int32_t)(1u << u);
        }
    }
    if (s->go_pending && s->phase == ND_SMD_PHASE_IDLE)
        smd_take_go(s);
    SMD_UNLOCK(s, was);

    /* A device clear, and nothing in the queues to wait for: out at once. (With
     * something in them the completion callbacks do it.) */
    if (nd_look_flag(&s->aborted) && !s->dreq._queued && !s->sreq._queued)
    {
        smd_end_now(s);
        return nd_look_16(&dev->interrupt_bits);
    }

    if (s->cmd_test_mode &&
        (s->phase == ND_SMD_PHASE_TEST_TO_MEM || s->phase == ND_SMD_PHASE_DMA_FROM_MEM ||
         s->phase == ND_SMD_PHASE_TEST_COMPARE))
        smd_buffer_run(s);

    /* The controller. DMA and storage phases progress in their engines'
     * completion callbacks (fired from their own ticks); this ends a finished
     * operation once its end delay has run out (nd100x dev_tick_io_delay ->
     * smd_read_end) and runs the M6 search (nd100x smd_search_tick). */

    /* M1: zero for the rest of a sector the word count did not fill. */
    if (s->phase == ND_SMD_PHASE_WRITE_FILL)
    {
        uint32_t end = s->chunk_sectors * SMD_SECTOR_WORDS;
        for (u = 0; u < SMD_FILL_WORDS_PER_TICK && s->fill_at < end; u++)
            s->block_buf[s->fill_at++] = 0;
        if (s->fill_at >= end)
            smd_submit_storage(s, ND_STORAGE_WRITE_BLOCK, ND_SMD_PHASE_STORAGE_WRITE);
    }

    /* M5: the checks were made in the write; the DMA starts here. */
    if (s->phase == ND_SMD_PHASE_START_FORMAT)
    {
        s->end_delay = smd_drive_ticks(s, s->start_cylinder, 0u,
                                       s->fmt_tracks_left * s->geo_spt);
        smd_start_format_fetch(s);
    }

    /* A transfer being started: one step a tick (see nd_smd_phase). */
    if (smd_is_starting(s))
    {
        if (s->op > ND_SMD_OP_COMPARE)
        {
            /* A seek or the like that had to wait: these steps change what the
             * registers show, as they do when the register write itself takes
             * them (smd_execute_go). */
            was = SMD_LOCK(s);
            if (!s->aborted)
                smd_start_step(s);
            SMD_UNLOCK(s, was);
        }
        else
        {
            smd_start_step(s);
        }
        return nd_look_16(&dev->interrupt_bits);
    }

    if (s->phase == ND_SMD_PHASE_END_PENDING && now - s->end_from >= s->end_delay)
    {
        smd_end_now(s);
    }
    else if (s->phase == ND_SMD_PHASE_SEARCH)
    {
        if ((s->seek_complete_bits & (int32_t)s->seek_issued_mask) != 0)
        {
            smd_end_now(s);
        }
        else if (now - s->search_from >= ND_SMD_TIMEOUT_TICKS)
        {
            /* The window has gone by with no pulse: controller timeout (b6),
             * an abnormal end (sec 3.7.2, SB6). nd100x smd_timeout_end. */
            smd_flag(s, &s->time_out);
            smd_flag(s, &s->abnormal_completion);
            smd_end_now(s);
        }
    }

    return nd_look_16(&dev->interrupt_bits);
}

/* The drive is through with it - or there is no clock, and tick() must be called
 * for time to pass. */
ND_UNLOCKED_LOOK static bool smd_time_is_up(const nd_smd *s, uint64_t from, uint32_t delay)
{
    return s->base.hal == NULL || s->base.hal->ticks == NULL ||
           s->base.hal->ticks(s->base.ctx) - from >= delay;
}

ND_UNLOCKED_LOOK bool nd_smd_has_work(const nd_smd *s)
{
    uint32_t u;

    if (s == NULL)
        return false;
    for (u = 0; u < ND_SMD_MAX_UNITS; u++)
        if (s->seek_delay[u] > 0u && smd_time_is_up(s, s->seek_from[u], s->seek_delay[u]))
            return true;
    switch (s->phase)
    {
    case ND_SMD_PHASE_IDLE:
        return s->go_pending;
    case ND_SMD_PHASE_END_PENDING:
        if (smd_time_is_up(s, s->end_from, s->end_delay))
            return true;
        break;
    case ND_SMD_PHASE_START_DISC:
    case ND_SMD_PHASE_START_CHECK:
    case ND_SMD_PHASE_START_FIELDS:
    case ND_SMD_PHASE_START_RUN:
    case ND_SMD_PHASE_START_FORMAT:
    case ND_SMD_PHASE_WRITE_FILL:
        return true;
    default:
        break;
    }
    return s->aborted && !s->dreq._queued && !s->sreq._queued;
}

static uint16_t smd_read(nd_device *dev, uint32_t address)
{
    nd_smd *s = (nd_smd *)dev;

    /* Every register reads whether or not a unit is selected: the status
     * register, ECC pattern, seek condition, memory address and word counter
     * are CONTROLLER registers (cards 3043/3044). Only the drive bits
     * (on-cylinder b14, not-ready b13) depend on a unit, and smd_status_word
     * handles that. The oracle returned 0 with no unit selected, so the error
     * a GO on a not-specified unit raises could not be seen (nd100x smd_read;
     * DISC-TEMA "Read (from NOT specified unit), Status Bit 7b is 0 !"). */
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
        /* Illegal load (see smd_illegal_load): set b5, discard the write, keep
         * the controller ACTIVE. Per DISC-TEMA item 5. */
        if (smd_load_is_illegal(s))
        {
            smd_illegal_load(s);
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
        /* Both registers on +7 are gated (nd100x tests before the multiplex). */
        if (smd_load_is_illegal(s))
        {
            smd_illegal_load(s);
            return;
        }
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
 * Mirrors nd100x device_smd.c: hasFlipFlops = (type == 10MHZ || type == 15MHZ). */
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
    uint32_t u;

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

    /* The engines refuse a request that is already marked queued. The caller's
     * memory may hold anything, so say it here: no request is queued yet. */
    s->dreq._queued = false;
    s->sreq._queued = false;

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

    /* No pack has been formatted yet: the table starts empty. */
    s->format_count = 0;

    /* Nor looked at. A master clear does not change what is mounted. */
    for (u = 0; u < ND_SMD_MAX_UNITS; u++)
    {
        s->pack[u].heads = 0;
        s->arm[u] = 0;                  /* nor does it move any heads */
    }
    s->pack_from = 0;
    s->pack_unit = 0;
    s->calls     = 0;

    s->phase = ND_SMD_PHASE_IDLE;       /* nothing under way for the reset to give up */
    smd_reset(&s->base);
    return true;
}
