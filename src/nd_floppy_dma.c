/**************************************************************************
** ND FLOPPY-DMA CONTROLLER, 3112 - see nd_floppy_dma.h for the register  **
** map, status-word layout and doc references.                           **
**                                                                        **
** SHAPE. This is a PHASE MACHINE over two shared, serialised resources:  **
** the nd_dma_engine (the one arbitrated ND bus master) and the           **
** nd_storage_queue (the async block backend). The driver NEVER touches   **
** the DMA HAL or the media directly and NEVER blocks: it submits exactly **
** ONE request, and from that request's completion callback it submits    **
** the next phase's request. tick() does no work of its own - all forward **
** progress happens inside the engine/storage completion callbacks, which **
** run on the same core during nd_dma_engine_tick / nd_storage_queue_tick **
** (see how test_dma / test_storage drive it).                            **
**                                                                        **
** READ_DATA flow:                                                        **
**   FETCH_CB (DMA read 12-word command block)                            **
**     -> for each block: STORAGE_READ (floppy -> block_buf)              **
**                        DMA_TO_MEM   (block_buf -> ND memory)           **
**     -> WRITEBACK (DMA write the 6-word status block)                   **
**     -> ready-for-transfer + interrupt, phase IDLE                      **
** WRITE_DATA mirrors it: DMA_FROM_MEM then STORAGE_WRITE per block.       **
**                                                                        **
** AUTHORITY. The card's own program, Z80 ROM 34300G: addresses such as    **
** 0AF9H in the comments are places in it. Then ND-11.021.1, then nd100x   **
** and the C# RetroCore, from which this was first ported.                **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_floppy_dma.h"
#include "nd_trace.h"
#include "nd_scsi_start_program.h"

/* The shared code has no string.h (tools/check-layering.sh). */
static void copy_bytes(void *to, const void *from, uint32_t n)
{
    uint8_t       *t = (uint8_t *)to;
    const uint8_t *s = (const uint8_t *)from;

    while (n-- > 0u)
        *t++ = *s++;
}

static void fill_bytes(void *to, uint8_t value, uint32_t n)
{
    uint8_t *t = (uint8_t *)to;

    while (n-- > 0u)
        *t++ = value;
}

/* IOX register offsets from the base address (mirrors FloppyDMARegisters). */
enum
{
    REG_READ_DATA     = 0, /* R  data out (DHI, DLO)                       */
    REG_NOT_USED1     = 1,
    REG_READ_STATUS1  = 2, /* R  hardware status word                       */
    REG_LOAD_CONTROL  = 3, /* W  control word                               */
    REG_READ_STATUS2  = 4, /* R  hardware status word (SAME as +2)          */
    REG_LOAD_PTR_HI   = 5, /* W  command-block address bits 16-23           */
    REG_NOT_USED6     = 6,
    REG_LOAD_PTR_LO   = 7  /* W  command-block address bits 15-0            */
};

/* Control word bit positions (write +3). Mirrors ControlWord.bits. */
enum
{
    CTL_ENABLE_INTERRUPT = 1,
    CTL_ACTIVATE_AUTOLOAD = 2, /* PRIORITY over execute                     */
    CTL_TEST_MODE        = 3,
    CTL_DEVICE_CLEAR     = 4,
    CTL_ENABLE_STREAMER  = 5,
    CTL_EXECUTE_COMMAND  = 8    /* GO                                        */
};

/* Status word 1 bit positions (RSR1). Mirrors StatusRegister1.bits. */
enum
{
    ST_INTERRUPT_ENABLED  = 1,
    ST_DEVICE_ACTIVE      = 2,
    ST_READY_FOR_TRANSFER = 3,
    ST_INCLUSIVE_OR       = 4,
    ST_DELETED_RECORD     = 5,
    ST_RETRY_ON_CTRL      = 6,
    ST_HARD_ERROR         = 7,
    /* bits 9-14 error code (status word 1); on the IOX hardware status word
     * bit 14 is instead the streamer interface, see ST_STREAMER_IF           */
    ST_STREAMER_IF        = 14, /* IOX hardware status word only, always 1   */
    ST_DUAL_DENSITY       = 15  /* IOX hardware status word only, always 1   */
};

/* Trace shorthand: every core carries its hal+ctx on nd_device, so a device
 * function can emit a record without threading anything extra through. With
 * no sink installed (hal->trace == NULL) this costs one NULL test. */
#define FTRACE(f_, evt_, a_, b_, c_)     ND_TRACE3((f_)->base.hal, (f_)->base.ctx, (evt_), (a_), (b_), (c_))

/* The disc side keeps the bus side out for a few stores (nd_bus_hal.lock). */
#define FLP_LOCK(f_)          nd_hal_lock((f_)->base.hal, (f_)->base.ctx)
#define FLP_UNLOCK(f_, was_)  nd_hal_unlock((f_)->base.hal, (f_)->base.ctx, (was_))

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* Bytes/sector by command-word format field (bits 8-9). ND_floppy_disks:
 *   0 -> 512 (8" IBM SYS-32-II), 1 -> 256, 2 -> 128, 3 -> 1024 (5.25" DS/DD).
 *
 * DIVERGENCE: both references say format 2 -> 123 bytes/sector. That is a
 * TYPO (123 is not a power of two and no ND floppy format uses it); the
 * verified value is 128, confirmed against the controller Verilog. We use 128.
 */
static uint32_t bytes_per_sector(uint32_t format)
{
    switch (format & 0x3u)
    {
    case 0: return 512u;
    case 1: return 256u;
    case 2: return 128u;   /* NOT 123 - see divergence note above */
    default: return 1024u; /* case 3 */
    }
}

/* READ_FORMAT (func 0x22) status-word-2 format bits, derived from the diskette
 * IMAGE SIZE exactly like the C# oracle (NDBusFloppyDMA.cs - the authority) and
 * nd100x deviceFloppyDMA.c:
 *   315392 bytes -> 8" IBM SYS-32-II: 512 B/sector, SS/SD      -> bits = 0
 *   >= 1261568 B -> 5.25" 1.2 MB    : 1024 B/sector, DS/DD     -> 0x3|DS|DD = 0x0F
 * Status word 2 low bits: 0-1 = bytes/sector (00=512, 01=256, 10=128, 11=1024),
 * bit 2 = double sided, bit 3 = double density. Both oracles pick 512 vs 1024
 * purely from the file size, so we do too. Unknown size falls back to 512
 * (bits = 0): the C# oracle asserts here, but a bare-metal core cannot crash, so
 * the safe default is the plain 8" geometry.
 *
 * WHY THIS MATTERS: without a real READ_FORMAT the driver used to write
 * status2 = 0 for every format query, so a guest (e.g. TPE's file system)
 * reading a 1024 B/sector diskette believed it was 512 B/sector, misaligned the
 * directory, and rejected every file op with "OUTSIDE DEVICE LIMITS". */
static uint16_t read_format_bits(uint64_t disk_size)
{
    if (disk_size >= 1261568u)
        return (uint16_t)(0x3u | (1u << 2) | (1u << 3)); /* 1024 B/s, DS, DD */
    return 0x0u;                                          /* 512 B/s (8" / unknown) */
}

/* --- status word assembly ---------------------------------------------- */

/* "OR of errors", bit 4: there is an error code, or the status block could not be
 * written (06B7H-06C3H, 0706H). A retry that went well, or a deleted record that
 * was asked for, is no error. */
static bool inclusive_or_bits(const nd_floppy_dma *f)
{
    return f->hard_error || f->error_code != 0u;
}

/* The low RSR1 flag bits shared by both status words (bits 1-7). */
static uint16_t status_flags(const nd_floppy_dma *f)
{
    uint16_t s = 0;
    if (f->int_enabled)         s |= (uint16_t)(1u << ST_INTERRUPT_ENABLED);
    if (f->device_active)       s |= (uint16_t)(1u << ST_DEVICE_ACTIVE);
    if (f->ready_for_transfer)  s |= (uint16_t)(1u << ST_READY_FOR_TRANSFER);
    if (inclusive_or_bits(f))   s |= (uint16_t)(1u << ST_INCLUSIVE_OR);
    if (f->deleted_record)      s |= (uint16_t)(1u << ST_DELETED_RECORD);
    if (f->retry_on_controller) s |= (uint16_t)(1u << ST_RETRY_ON_CTRL);
    if (f->hard_error)          s |= (uint16_t)(1u << ST_HARD_ERROR);
    return s;
}

/* Hardware status word (IOX +2 / +4 read): flags + bit 15 dual-density +
 * bit 14 streamer interface, NO numeric error code (bits 9-13 are 0).
 * §3.7 / §3.1 Note 1. Bit 14 is hardware, present on a 3106/3112 card; the
 * TPE FLOPPY-STREA-C03 program tells a 3112 from a 3027 by it. */
static uint16_t hardware_status_word(const nd_floppy_dma *f)
{
    uint16_t s = status_flags(f);

    /* Of the errors it has only "error" and "hard error" (port 57H, 0723H-073CH).
     * Bit 5 is not used, and bit 6 says that the streamer runs (ND-11.021.1 sec
     * 3.7): with "retry" there, ND's FLOPPY-STREAMER takes a CRC error for an
     * illegal completion. */
    s &= (uint16_t)~((1u << ST_DELETED_RECORD) | (1u << ST_RETRY_ON_CTRL));
    s |= (uint16_t)(1u << ST_STREAMER_IF);  /* always 1 on a 3106/3112 */
    s |= (uint16_t)(1u << ST_DUAL_DENSITY); /* always 1 on the DMA card */
    return s;
}

/* Status word 1 (command block +6 write-back): flags + error code in bits
 * 9-14, bit 15 CLEAR (dual-density belongs only on the IOX word). §3.4. */
static uint16_t status_word1(const nd_floppy_dma *f)
{
    uint16_t s = status_flags(f);
    s |= (uint16_t)((uint16_t)(f->error_code & 0x3Fu) << 9);

    /* The word says how the command ENDED: not busy, ready for transfer. The
     * register says that later (begin_writeback), so it is not taken from it. */
    s &= (uint16_t)~(1u << ST_DEVICE_ACTIVE);
    s |= (uint16_t)(1u << ST_READY_FOR_TRANSFER);
    return s;
}

/* May the disc side show its command in the registers? Not when autoload has
 * taken the card over meanwhile - they speak of the boot then - nor after a
 * master clear. Asked with the bus side kept out. */
static bool may_show(const nd_floppy_dma *f)
{
    return !f->boot_active && !f->aborted;
}

/* The disc side reports an error of its command, if it may. */
static void command_error(nd_floppy_dma *f, uint8_t code)
{
    const uint32_t was = FLP_LOCK(f);

    if (may_show(f))
    {
        f->error_code = code;
    }
    FLP_UNLOCK(f, was);
}

/* Re-evaluate the interrupt line: pending = interruptEnabled AND
 * readyForTransfer, re-evaluated on every state change (same rule the other
 * cores follow so it matches the RTL and survives the gate). */
static void update_interrupt(nd_floppy_dma *f)
{
    nd_device_set_interrupt(&f->base, f->int_enabled && f->ready_for_transfer);
}

/* --- endianness: media bytes <-> ND words ------------------------------ *
 * block_buf always holds MEDIA bytes (big-endian words, see nd_media_word in
 * nd_dma.h). Each word is turned round as it is used: in the DMA engine on its
 * way to or from ND memory (nd_dma_media_fetch / nd_dma_media_store), and in
 * boot_present_word for the autoload. Never a whole block at once: that held
 * the bus loop for longer than the 8 us an ND-100 waits (see nd_dma.h).      */

/* Every DMA of a command goes this way: a master clear stops its words. */
static void submit_dma(nd_floppy_dma *f, nd_dma_fetch_fn fetch, nd_dma_store_fn store)
{
    nd_dma_submit_guarded(f->dma, &f->dreq, fetch, store, &f->aborted);
}

/* A master clear ended the command under way: the card is free again. The
 * registers were cleared by the reset and may already hold a new command. */
static bool ended_by_clear(nd_floppy_dma *f)
{
    const uint32_t was = FLP_LOCK(f);
    const bool     end = f->aborted;

    if (end)
    {
        f->aborted = false;
        f->phase   = FLOPPY_PHASE_IDLE;
    }
    FLP_UNLOCK(f, was);
    return end;
}

/* --- forward decls of the phase submitters ----------------------------- */
static void floppy_dma_complete(void *requester, nd_dma_request *req);
static void floppy_storage_complete(void *requester, nd_storage_request *req);
static void begin_writeback(nd_floppy_dma *f);
static void submit_fetch(nd_floppy_dma *f);
static void run_test(nd_floppy_dma *f);
static void test_field(nd_floppy_dma *f);
static void test_moved(nd_floppy_dma *f, bool error);
static void scsi_start_moved(nd_floppy_dma *f, bool error);
static void boot_fail(nd_floppy_dma *f, uint32_t reason);
static void boot_present_word(nd_floppy_dma *f);

/* --- where a sector is --------------------------------------------------- */

/* Sectors on a track: the table at 0B1BH (26, 15, 8), looked up at 0A8DH-0AABH. */
static uint32_t sectors_per_track(uint32_t bps, bool double_density)
{
    if (double_density)
        bps /= 2u;
    return (bps <= 128u) ? 26u : (bps == 256u) ? 15u : 8u;
}

/* Logical sector -> track, side and sector (from 1), as 0B4BH. */
static void place_of(const nd_floppy_dma *f, uint32_t logical, nd_floppy_mark *at)
{
    const uint32_t q = logical / f->spt;

    at->sector = (uint8_t)(logical % f->spt + 1u);
    at->side   = (uint8_t)((f->sides == 2u) ? (q & 1u) : 0u);
    at->track  = (uint8_t)((f->sides == 2u) ? (q >> 1) : q);
}

/* The track's number in the image, which has both sides of a track after each other. */
static uint32_t track_number(const nd_floppy_dma *f, const nd_floppy_mark *at)
{
    return (uint32_t)at->track * f->media_sides + at->side;
}

/* Where the block that begins at f->sector is in the image. A command for one side
 * of a two-sided diskette skips the other, and a track formatted by itself has its
 * sectors from the start of its place. */
static uint64_t position_of(const nd_floppy_dma *f)
{
    nd_floppy_mark at;

    place_of(f, f->sector, &at);
    return (uint64_t)track_number(f, &at) * f->track_bytes + (at.sector - 1u) * f->bps;
}

/* Does one track end where the next one of the command begins? */
static bool tracks_follow(const nd_floppy_dma *f)
{
    return f->media_sides == f->sides && f->track_bytes == f->spt * f->bps;
}

/* Sector size (bits 0-1) and density (bit 3) of the track with this sector. */
static uint8_t format_of_track(const nd_floppy_dma *f, uint8_t unit, uint32_t logical)
{
    nd_floppy_mark at;
    uint32_t       n;

    place_of(f, logical, &at);
    n = track_number(f, &at);
    return (n < FLOPPY_TRACKS && f->track_format[unit & 3u][n] != 0u)
               ? (uint8_t)(f->track_format[unit & 3u][n] & 013u) : f->media_format;
}

/* The format the diskette in this drive has, known by the size of its image.
 * @return false when the size is that of neither format ND used. */
static bool media_format(uint64_t size, uint16_t *format)
{
    *format = read_format_bits(size);
    return size == 315392u || size >= 1261568u;
}

/* --- marks: bad and deleted sectors -------------------------------------- */

static bool mark_is(const nd_floppy_dma *f, uint8_t unit, uint32_t logical, uint8_t error)
{
    nd_floppy_mark at;
    uint32_t       i;

    place_of(f, logical, &at);
    for (i = 0; i < FLOPPY_MAX_MARKS; i++)
    {
        const nd_floppy_mark *m = &f->marks[i];

        if (m->error == error && m->unit == unit && m->track == at.track &&
            m->side == at.side && (m->sector == 0u || m->sector == at.sector))
            return true;
    }
    return false;
}

static void mark_set(nd_floppy_dma *f, uint8_t error, uint8_t unit, uint8_t track,
                     uint8_t side, uint8_t sector)
{
    uint32_t i, free_one = FLOPPY_MAX_MARKS;

    for (i = 0; i < FLOPPY_MAX_MARKS; i++)
    {
        const nd_floppy_mark *m = &f->marks[i];

        if (m->error == error && m->unit == unit && m->track == track &&
            m->side == side && m->sector == sector)
            return;
        if (m->error == 0u && free_one == FLOPPY_MAX_MARKS)
            free_one = i;
    }
    if (free_one == FLOPPY_MAX_MARKS)
    {
        FTRACE(f, ND_TRACE_FLP_MARK_FULL, error, unit, ((uint32_t)track << 8) | sector);
        return;
    }
    f->marks[free_one].error  = error;
    f->marks[free_one].unit   = unit;
    f->marks[free_one].track  = track;
    f->marks[free_one].side   = side;
    f->marks[free_one].sector = sector;
}

/* These sectors were written: a new CRC, and deleted or not. A sector whose
 * address field is gone cannot be written, so those marks stay (a format takes
 * them, see start_format). */
static void marks_written(nd_floppy_dma *f, uint8_t unit, bool deleted)
{
    uint32_t n, i;

    for (n = 0; n < f->chunk_sectors; n++)
    {
        nd_floppy_mark at;

        place_of(f, f->sector + n, &at);
        for (i = 0; i < FLOPPY_MAX_MARKS; i++)
        {
            nd_floppy_mark *m = &f->marks[i];

            if ((m->error == FLOPPY_ERR_CRC || m->error == FLOPPY_ERR_DELETED_RECORD) &&
                m->unit == unit && m->track == at.track && m->side == at.side &&
                m->sector == at.sector)
                m->error = 0;
        }
        if (deleted)
            mark_set(f, FLOPPY_ERR_DELETED_RECORD, unit, at.track, at.side, at.sector);
    }
}

/* --- a command, block by block ------------------------------------------- */

/* Commands that read the diskette (copy and "write EOF" write it again). */
static bool reads_floppy(const nd_floppy_dma *f)
{
    return f->command == FLOPPY_FUNC_READ_DATA || f->command == FLOPPY_FUNC_READ_DELETED ||
           f->command == FLOPPY_FUNC_FIND_EOF  || f->command == FLOPPY_FUNC_WRITE_EOF ||
           f->command == FLOPPY_FUNC_CHECK_FLOPPY || f->command == FLOPPY_FUNC_COPY_FLOPPY;
}

/* The sectors have all been read or written. A bad sector does not stop a read:
 * it is tried again five times (status bit 6), its data goes to memory, and the
 * error comes at the end (0ED9H-0EFEH, 0BBEH-0BC8H). A deleted record sets bit 5,
 * and is an error for a command that did not ask for one (0EC1H-0ED2H). */
static void end_of_sectors(nd_floppy_dma *f)
{
    if (f->crc_seen)
        command_error(f, FLOPPY_ERR_CRC);
    else if (f->deleted_seen && f->command == FLOPPY_FUNC_READ_DATA)
        command_error(f, FLOPPY_ERR_DELETED_RECORD);
    begin_writeback(f);
}

/* A bad or a deleted sector was read: the bits of the status word. */
static void sector_flags(nd_floppy_dma *f, bool retried, bool deleted)
{
    const uint32_t was = FLP_LOCK(f);

    if (may_show(f))
    {
        f->retry_on_controller = f->retry_on_controller || retried;
        f->deleted_record      = f->deleted_record || deleted;
    }
    FLP_UNLOCK(f, was);
}

/* Decide the next block: whole sectors, as many as go into block_buf, not past
 * the last track nor past a sector that cannot be found.
 * @return false when there is none: the error has been reported. */
static bool next_chunk(nd_floppy_dma *f)
{
    const uint32_t wps  = f->bps / 2u;
    uint32_t       n    = (f->words_left < ND_DMA_MAX_WORDS) ? f->words_left : ND_DMA_MAX_WORDS;
    uint32_t       want = (n + wps - 1u) / wps;
    uint32_t       i;

    if (f->sector >= f->end_sector)
    {
        command_error(f, FLOPPY_ERR_TRACK_RANGE);       /* 0E50H-0E5BH */
        return false;
    }
    if (want > f->end_sector - f->sector)
        want = f->end_sector - f->sector;
    if (!tracks_follow(f) && want > f->spt - f->sector % f->spt)
        want = f->spt - f->sector % f->spt;

    for (i = 0; i < want; i++)
    {
        const uint32_t at   = f->sector + i;
        const uint8_t  has  = format_of_track(f, f->unit, at);
        uint8_t        stop = FLOPPY_ERR_OK;

        /* Another sector size or density than the track's: no sector is found, the
         * card looks what is there and says so in status word 2 (0E9CH-0EA2H, 1E97H). */
        if (has != f->format ||
            (f->command == FLOPPY_FUNC_COPY_FLOPPY &&
             format_of_track(f, f->to_unit, at) != f->format))
            stop = FLOPPY_ERR_FORMAT_MISMATCH;
        else if (mark_is(f, f->unit, at, FLOPPY_ERR_TRACK_NOT_FOUND))
            stop = FLOPPY_ERR_TRACK_NOT_FOUND;
        else if (mark_is(f, f->unit, at, FLOPPY_ERR_SECTOR_NOT_FOUND))
            stop = FLOPPY_ERR_SECTOR_NOT_FOUND;
        else if (f->command == FLOPPY_FUNC_CHECK_FLOPPY && mark_is(f, f->unit, at, FLOPPY_ERR_CRC))
            stop = FLOPPY_ERR_CRC;
        if (stop != FLOPPY_ERR_OK && i > 0u)
            break;                                      /* first the good ones */
        if (stop != FLOPPY_ERR_OK)
        {
            if (stop == FLOPPY_ERR_CRC)
            {
                /* 1455H: the address of the sector AFTER the bad one. */
                nd_floppy_mark bad;

                place_of(f, at, &bad);
                f->last_addr = (f->last_addr & 0xFF0000u) | ((uint32_t)bad.side << 15) |
                               ((uint32_t)bad.track << 8) | (bad.sector + 1u);
                sector_flags(f, true, false);
            }
            if (stop == FLOPPY_ERR_FORMAT_MISMATCH)
                f->status2 |= (uint32_t)((has != f->format) ? has
                                                            : format_of_track(f, f->to_unit, at)) |
                              ((f->media_sides == 2u) ? 4u : 0u);
            command_error(f, stop);
            return false;
        }
        if (reads_floppy(f) && mark_is(f, f->unit, at, FLOPPY_ERR_CRC))
        {
            f->crc_seen = true;
            sector_flags(f, true, false);
        }
        if (reads_floppy(f) && mark_is(f, f->unit, at, FLOPPY_ERR_DELETED_RECORD) &&
            f->command != FLOPPY_FUNC_COPY_FLOPPY)
        {
            f->deleted_seen = true;
            sector_flags(f, false, true);
        }
    }
    f->chunk_sectors = i;
    f->chunk         = (n < i * wps) ? n : i * wps;
    return true;
}

/* block_buf <-> the diskette, the block next_chunk() decided. */
static void submit_sectors(nd_floppy_dma *f, nd_storage_op op, uint8_t unit)
{
    f->sreq.op          = op;
    f->sreq.unit        = unit;
    f->sreq.position    = position_of(f);
    f->sreq.buffer      = (uint8_t *)f->block_buf;
    f->sreq.byte_count  = f->chunk * 2u;
    f->sreq.requester   = f;
    f->sreq.on_complete = floppy_storage_complete;

    /* The actual media/FAT read: position + bytes. This is the line that tells
     * you the core really reached storage (and how far) - a boot that never
     * emits STORAGE-submit is stuck BEFORE the read. */
    FTRACE(f, ND_TRACE_STORAGE_SUBMIT, (uint32_t)f->sreq.position, f->sreq.byte_count,
           (uint32_t)op);

    f->phase = (op == ND_STORAGE_READ_BLOCK) ? FLOPPY_PHASE_STORAGE_READ
                                             : FLOPPY_PHASE_STORAGE_WRITE;
    nd_storage_submit(f->store, &f->sreq);
}

/* block_buf <-> ND memory, the same block. */
static void submit_words(nd_floppy_dma *f, nd_dma_dir dir)
{
    f->dreq.dir         = dir;
    f->dreq.mem_addr    = f->mem_addr;
    f->dreq.buffer      = f->block_buf;
    f->dreq.word_count  = f->chunk;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;

    if (dir == ND_DMA_TO_MEMORY)
    {
        f->phase = FLOPPY_PHASE_DMA_TO_MEM;
        submit_dma(f, nd_dma_media_fetch, NULL);
    }
    else
    {
        f->phase = FLOPPY_PHASE_DMA_FROM_MEM;
        submit_dma(f, NULL, nd_dma_media_store);
    }
}

/* Does the command move words to or from ND memory? (04E9H, 04DDH) */
static bool moves_nd_words(const nd_floppy_dma *f)
{
    return f->command == FLOPPY_FUNC_READ_DATA    || f->command == FLOPPY_FUNC_WRITE_DATA ||
           f->command == FLOPPY_FUNC_READ_DELETED || f->command == FLOPPY_FUNC_WRITE_DELETED;
}

/* The next block of the command, or its end. */
static void next_block(nd_floppy_dma *f)
{
    if (f->fetch_failed && moves_nd_words(f))
        begin_writeback(f);             /* 079FH-07AAH: the error from before ends it here */
    else if (f->words_left == 0u)
        end_of_sectors(f);
    else if (!next_chunk(f))
        begin_writeback(f);
    else if (reads_floppy(f))
        submit_sectors(f, ND_STORAGE_READ_BLOCK, f->unit);
    else if (f->command == FLOPPY_FUNC_FORMAT_FLOPPY || f->command == FLOPPY_FUNC_FORMAT_TRACK)
        submit_sectors(f, ND_STORAGE_WRITE_BLOCK, f->unit);
    else
        submit_words(f, ND_DMA_FROM_MEMORY);
}

/* The block is done. */
static void block_done(nd_floppy_dma *f)
{
    f->words_left -= f->chunk;
    f->sector     += f->chunk_sectors;
    next_block(f);
}

/* ND memory has been read or written: what the status block will say. */
static void words_moved(nd_floppy_dma *f)
{
    f->mem_addr  += f->chunk;
    f->last_addr  = f->mem_addr;
    f->remaining  = f->words_left - f->chunk;
}

/* The block is on the diskette. */
static void block_written(nd_floppy_dma *f)
{
    if (f->command == FLOPPY_FUNC_COPY_FLOPPY)
    {
        uint32_t i;

        marks_written(f, f->to_unit, false);
        for (i = 0; i < f->chunk_sectors; i++)          /* 0F01H: deleted ones too */
            if (mark_is(f, f->unit, f->sector + i, FLOPPY_ERR_DELETED_RECORD))
            {
                nd_floppy_mark at;

                place_of(f, f->sector + i, &at);
                mark_set(f, FLOPPY_ERR_DELETED_RECORD, f->to_unit, at.track, at.side, at.sector);
            }
    }
    else
    {
        marks_written(f, f->unit, f->command == FLOPPY_FUNC_WRITE_DELETED ||
                                  f->command == FLOPPY_FUNC_WRITE_EOF);
    }
    block_done(f);
}

/* Is there a diskette in this drive, may it be written, how large is it? */
static bool drive_ready(nd_floppy_dma *f, uint8_t unit, uint64_t *size, bool *read_only)
{
    bool attached = false;

    *size      = 0;
    *read_only = false;
    if (f->store->dev == NULL || f->store->dev->info == NULL)
        return true;                    /* no info() available - assume media present */
    return f->store->dev->info(f->store->dev->ctx, unit, size, read_only, &attached) && attached;
}

/* The command's format field (bits 8-11) gives sector size, sides and density. */
static void use_format(nd_floppy_dma *f, uint16_t format)
{
    f->bps    = bytes_per_sector(format);
    f->sides  = (uint8_t)(bit_set(format, 2) ? 2u : 1u);
    f->format = (uint8_t)(format & 013u);
    f->spt    = sectors_per_track(f->bps, bit_set(format, 3));
}

/* The diskette's own. One that is not known (media_format) is taken to be as the
 * command says. */
static void use_media(nd_floppy_dma *f, uint16_t format)
{
    const uint32_t bps = bytes_per_sector(format);

    f->media_sides  = (uint8_t)(bit_set(format, 2) ? 2u : 1u);
    f->media_format = (uint8_t)(format & 013u);
    f->track_bytes  = sectors_per_track(bps, bit_set(format, 3)) * bps;
}

/* Diskettes changed since the last command. */
static void forget_old_diskettes(nd_floppy_dma *f)
{
    const uint32_t was   = FLP_LOCK(f);
    const uint8_t  units = f->new_diskettes;
    uint32_t       i;

    f->new_diskettes = 0;
    FLP_UNLOCK(f, was);
    if (units == 0u)
        return;
    for (i = 0; i < FLOPPY_MAX_MARKS; i++)
        if ((units & (1u << (f->marks[i].unit & 3u))) != 0u)
            f->marks[i].error = 0;
    for (i = 0; i < 4u; i++)
        if ((units & (1u << i)) != 0u)
            fill_bytes(f->track_format[i], 0, FLOPPY_TRACKS);
}

/* Format floppy, format track: every sector gets the ROM's filling, E5H in single
 * density and 40H in double (12B4H, 12E9H), and bad and deleted sectors are gone.
 * One track may get another layout, if it fits in the track's place in the image
 * (track_format). A whole diskette may not: an image is known by its size, so it
 * would be another diskette after a power-off. That ends as a diskette that cannot
 * be formatted. */
static void start_format(nd_floppy_dma *f, uint16_t format, bool known, uint16_t media)
{
    const bool     whole = f->command == FLOPPY_FUNC_FORMAT_FLOPPY;
    nd_floppy_mark at;
    uint32_t       i;

    if (known && (whole ? format != media : f->spt * f->bps > f->track_bytes))
    {
        command_error(f, FLOPPY_ERR_CANNOT_FORMAT);
        begin_writeback(f);
        return;
    }
    place_of(f, f->sector, &at);
    for (i = 0; i < FLOPPY_MAX_MARKS; i++)
        if (f->marks[i].unit == f->unit &&
            (whole || (f->marks[i].track == at.track && f->marks[i].side == at.side)))
            f->marks[i].error = 0;

    if (whole)
        fill_bytes(f->track_format[f->unit], 0, FLOPPY_TRACKS);
    else if (known && track_number(f, &at) < FLOPPY_TRACKS)
        f->track_format[f->unit][track_number(f, &at)] =
            (f->format == f->media_format) ? 0u : (uint8_t)(0x80u | f->format);

    if (whole)
    {
        /* Tracks 0 to 76, also with bit 12 in the control word: that one counts for
         * the start track and for reads and writes (10D9H-1111H, 0B75H, 0E46H). */
        f->sector     = 0;
        f->end_sector = 77u * f->sides * f->spt;
        f->words_left = f->end_sector * (f->bps / 2u);
    }
    else
    {
        f->sector    -= f->sector % f->spt;
        f->words_left = f->spt * (f->bps / 2u);
    }
    fill_bytes(f->block_buf, bit_set(format, 3) ? 0x40 : 0xE5, sizeof(f->block_buf));
    next_block(f);
}

/* Copy floppy (1468H): all of it, in the format the first diskette has (0A41H). */
static void start_copy(nd_floppy_dma *f, uint16_t command_word)
{
    uint64_t size;
    uint16_t from = 0, to = 0;
    bool     read_only;
    uint8_t  error = FLOPPY_ERR_OK;

    f->to_unit = (uint8_t)(command_word >> 14);
    if (!drive_ready(f, f->unit, &size, &read_only))
        error = FLOPPY_ERR_DRIVE_NOT_READY;
    else if (!media_format(size, &from))
        error = FLOPPY_ERR_NO_FORMAT;
    else if (!drive_ready(f, f->to_unit, &size, &read_only))
        error = FLOPPY_ERR_DRIVE_NOT_READY;
    else if (read_only)
        error = FLOPPY_ERR_WRITE_PROTECTED;
    else if (!media_format(size, &to) || to != from)
    {
        error = FLOPPY_ERR_FORMAT_MISMATCH;
        f->status2 |= to;
    }
    if (error != FLOPPY_ERR_OK)
    {
        command_error(f, error);
        begin_writeback(f);
        return;
    }
    use_format(f, from);
    use_media(f, from);
    f->sector     = 0;
    f->end_sector = 77u * f->sides * f->spt;
    f->words_left = f->end_sector * (f->bps / 2u);
    f->status2    = (uint32_t)f->to_unit << 8;
    next_block(f);
}

/* Read extended status (03F8H-0471H): 23 words, or fewer if fewer were asked for.
 * The Z80's registers and the streamer's status bytes are 0: there is no Z80 and
 * no streamer here. */
static void start_extended_status(nd_floppy_dma *f)
{
    fill_bytes(f->block_buf, 0, 23u * sizeof(f->block_buf[0]));
    f->block_buf[0] = 0x0C28u;                          /* 3112: port 77H bit 7 set */
    f->block_buf[1] = 0x0006u;                          /* program version 6 = "G"  */
    f->block_buf[2] = FLOPPY_Z80_BUFFER;
    f->block_buf[3] = FLOPPY_Z80_RAM_SIZE;
    copy_bytes(&f->block_buf[12], f->last_status, sizeof(f->last_status));

    f->dreq.dir         = ND_DMA_TO_MEMORY;
    f->dreq.mem_addr    = f->mem_addr;
    f->dreq.buffer      = f->block_buf;
    f->dreq.word_count  = (f->words_left == 0u || f->words_left > 23u) ? 23u : f->words_left;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;
    f->phase = FLOPPY_PHASE_EXT_STATUS;
    submit_dma(f, NULL, NULL);
}

/* Parse the fetched 12-word command block and launch the command. */
static void parse_command_block(nd_floppy_dma *f)
{
    /* w0 command word: func bits 0-5, drive bits 6-7, format bits 8-11 (sector
     * size 8-9, double sided 10, double density 11), copy's drive 14-15. */
    const uint16_t command_word = f->cb[0];
    const uint16_t format       = (uint16_t)((command_word >> 8) & 0xFu);
    const uint32_t mem_hi       = (uint32_t)(f->cb[2] & 0xFFu); /* w2 bits 23-16 */
    const uint32_t count        = f->cb[5] | ((uint32_t)(f->cb[4] & 0xFFu) << 16);
    uint8_t        error        = FLOPPY_ERR_OK;
    uint64_t       size;
    uint16_t       media;
    bool           read_only, known;
    uint32_t       was;

    forget_old_diskettes(f);
    f->command       = (nd_floppy_function)(command_word & 0x3Fu);
    f->unit          = (uint8_t)((command_word >> 6) & 0x3u);
    was = FLP_LOCK(f);
    if (may_show(f))
        f->selected_drive = (int32_t)f->unit;
    FLP_UNLOCK(f, was);

    use_format(f, format);
    f->mem_addr     = f->cb[3] | (mem_hi << 16);
    f->sector       = f->cb[1];
    f->end_sector   = (bit_set(f->control, 12) ? 153u : 77u) * f->sides * f->spt; /* 0B75H */
    f->crc_seen     = false;
    f->deleted_seen = false;

    /* Word count (options bit 15) or sector count. */
    f->words_left = bit_set(f->cb[4], 15) ? count : count * (f->bps >> 1);
    f->last_addr  = f->mem_addr;
    f->remaining  = f->words_left;

    /* Trace the DECODED command so a gate/log can see EXACTLY what the CPU
     * asked for. Until now only FLP-GO (the command-block address) was logged,
     * so the whole command/data path - which function, which sector, how many
     * words, whether it ever reached storage - was invisible.
     *   FLP-COMMAND: a=raw command word (func 0-5, drive 6-7, format 8-9),
     *                b=disk address (LBA / sector), c=words to move.
     *   FLP-PHASE  : a=target ND memory word address, b=media byte position
     *                (LBA*bps), c=bytes/sector. */
    FTRACE(f, ND_TRACE_FLP_COMMAND, command_word, f->sector, f->words_left);
    FTRACE(f, ND_TRACE_FLP_PHASE, f->mem_addr, f->sector * f->bps, f->bps);

    f->status2 = (uint32_t)((uint32_t)f->unit << 8); /* selected unit bits 8-9 */

    /* The previous command's errors were cleared by the GO (command_begins). */

    if (f->command == FLOPPY_FUNC_EXTENDED_STATUS)
    {
        start_extended_status(f);
        return;
    }
    if (f->command == FLOPPY_FUNC_COPY_FLOPPY)
    {
        start_copy(f, command_word);
        return;
    }

    /* In the order of the ROM: the format field (0A8DH), the start track (0AD9H),
     * the command table (0ADCH), and then the drive. */
    if ((format & 013u) == 3u || (format & 013u) == 012u)
        error = FLOPPY_ERR_ILLEGAL_FORMAT;
    else if (f->sector >= f->end_sector)
        error = FLOPPY_ERR_TRACK_RANGE;
    else
        switch (f->command)
        {
        case FLOPPY_FUNC_READ_DATA:
        case FLOPPY_FUNC_WRITE_DATA:
        case FLOPPY_FUNC_FIND_EOF:
        case FLOPPY_FUNC_WRITE_EOF:
        case FLOPPY_FUNC_FORMAT_FLOPPY:
        case FLOPPY_FUNC_READ_FORMAT:
        case FLOPPY_FUNC_READ_DELETED:
        case FLOPPY_FUNC_WRITE_DELETED:
        case FLOPPY_FUNC_FORMAT_TRACK:
        case FLOPPY_FUNC_CHECK_FLOPPY:
            break;
        case FLOPPY_FUNC_IDENTIFY:
        case FLOPPY_FUNC_EXTENDED_STATUS:
        case FLOPPY_FUNC_COPY_FLOPPY:
        default:
            error = FLOPPY_ERR_ILLEGAL_COMMAND;
            break;
        }
    if (error == FLOPPY_ERR_OK && !drive_ready(f, f->unit, &size, &read_only))
        error = FLOPPY_ERR_DRIVE_NOT_READY;
    if (error != FLOPPY_ERR_OK)
    {
        command_error(f, error);
        begin_writeback(f);
        return;
    }
    known = media_format(size, &media);
    use_media(f, known ? media : format);

    if (f->command == FLOPPY_FUNC_READ_FORMAT)
    {
        /* READ_FORMAT: report the diskette geometry in STATUS WORD 2 (bits 0-3)
         * so the guest can learn the device limits. begin_writeback already
         * DMAs f->status2 out as cb[7]. See read_format_bits() for the encoding
         * and the "OUTSIDE DEVICE LIMITS" failure this fixes. It looks at the
         * track of the command (0F4FH). */
        if (known)
            media = (uint16_t)((media & 4u) | format_of_track(f, f->unit, f->sector));
        f->status2 |= media;
        begin_writeback(f);
        return;
    }

    if (read_only && (!reads_floppy(f) || f->command == FLOPPY_FUNC_WRITE_EOF))
    {
        command_error(f, FLOPPY_ERR_WRITE_PROTECTED);
        begin_writeback(f);
        return;
    }
    if (f->command == FLOPPY_FUNC_FORMAT_FLOPPY || f->command == FLOPPY_FUNC_FORMAT_TRACK)
    {
        start_format(f, format, known, media);
        return;
    }

    /* One side of a two-sided diskette may be asked for, not the other way. */
    if (f->sides > f->media_sides)
    {
        command_error(f, FLOPPY_ERR_SINGLE_SIDED);
        begin_writeback(f);
        return;
    }
    next_block(f);
}

/* Build and DMA-write the 6-word status block (CB+6 .. CB+11). */
static void begin_writeback(nd_floppy_dma *f)
{
    uint32_t was;

    /* Command finished: the status word we are about to write says not busy,
     * ready for transfer (matches the oracle's ReadEnd, which sets ready THEN
     * writes status word 1). */
    f->cb[6]  = status_word1(f);                                 /* FSTA1     */

    /* The status REGISTER says so only when the block is in ND memory
     * (FLOPPY_PHASE_WRITEBACK below): the 3112's firmware "DMAs the status
     * block back, sets RFT" (NDInsight FloppyDMA/07-firmware-internals.md
     * 7.4). In nd100x both happen in one step, here the six words take a bus
     * cycle each, and a program polling bit 3 would read the old block. */
    was = FLP_LOCK(f);
    if (may_show(f))
    {
        f->device_active      = true;
        f->ready_for_transfer = false;
    }
    FLP_UNLOCK(f, was);

    f->cb[7]  = (uint16_t)f->status2;                            /* FSTA2     */
    /* 085EH puts the command's own address and count here, 0665H what they have
     * become when ND memory has been read or written. The upper byte of +10 stays
     * the command's options. */
    f->cb[8]  = (uint16_t)((f->last_addr >> 16) & 0xFFu);        /* LASMH     */
    f->cb[9]  = (uint16_t)(f->last_addr & 0xFFFFu);              /* LASML     */
    f->cb[10] = (uint16_t)((f->cb[4] & 0xFF00u) | ((f->remaining >> 16) & 0xFFu)); /* MREMW */
    f->cb[11] = (uint16_t)(f->remaining & 0xFFFFu);              /* LREMW     */
    copy_bytes(f->last_status, &f->cb[6], sizeof(f->last_status));

    f->dreq.dir         = ND_DMA_TO_MEMORY;
    f->dreq.mem_addr    = f->cb_addr + 6u;
    f->dreq.buffer      = &f->cb[6];
    f->dreq.word_count  = 6u;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;

    f->phase = FLOPPY_PHASE_WRITEBACK;
    submit_dma(f, NULL, NULL);
}

/* A DMA request completed. Advance the phase machine. */
static void floppy_dma_complete(void *requester, nd_dma_request *req)
{
    nd_floppy_dma *f = (nd_floppy_dma *)requester;
    uint32_t was;

    if (ended_by_clear(f))
        return;

    /* A bus error in the command block: the whole block is tried once more (05EAH,
     * 05F8H). When that fails too the card takes down error 40 (03C5H) and GOES ON
     * with the words as they came (03C8H): the report of this error returns to the
     * program (code 20H at 1EBAH, without the "hard error" bit 80H; 1F87H). What
     * is in the block is looked at as ever, and an error found there is the one
     * that is told. Else the command ends with 40 before its first block for ND
     * memory (next_block), or when it is carried out if it has none. */
    if (req->error &&
        (f->phase == FLOPPY_PHASE_FETCH_CB || f->phase == FLOPPY_PHASE_TEST_FIELD))
    {
        if (++f->fetch_tries < 2u)
        {
            submit_fetch(f);
            return;
        }
        if (f->phase == FLOPPY_PHASE_FETCH_CB)
        {
            f->fetch_failed = true;
            command_error(f, FLOPPY_ERR_BUS_COMMAND);
        }
    }
    /* An error on the bus ends the command; the status block then tells the guest
     * (rather than hanging). A test ends as if nothing had been (1D52H, 1D94H). */
    if (req->error && (f->phase == FLOPPY_PHASE_DMA_TO_MEM || f->phase == FLOPPY_PHASE_DMA_FROM_MEM ||
                       f->phase == FLOPPY_PHASE_EXT_STATUS))
    {
        command_error(f, FLOPPY_ERR_BUS_DATA);
        begin_writeback(f);
        return;
    }

    switch (f->phase)
    {
    case FLOPPY_PHASE_FETCH_CB:
        /* The 12-word command block is in cb[]; decode and launch. */
        parse_command_block(f);
        break;

    case FLOPPY_PHASE_DMA_TO_MEM:
        words_moved(f);
        block_done(f);
        break;

    case FLOPPY_PHASE_DMA_FROM_MEM:
        /* The block came from ND memory into block_buf, as media bytes
         * (nd_dma_media_store). */
        words_moved(f);
        submit_sectors(f, ND_STORAGE_WRITE_BLOCK, f->unit);
        break;

    case FLOPPY_PHASE_EXT_STATUS:
        begin_writeback(f);
        break;

    case FLOPPY_PHASE_TEST_FIELD:
        test_field(f);          /* also after an error: the words as they came */
        break;

    case FLOPPY_PHASE_TEST_TO_MEM:
    case FLOPPY_PHASE_TEST_FROM_MEM:
        test_moved(f, req->error);
        break;

    case FLOPPY_PHASE_SCSI_PROGRAM:
    case FLOPPY_PHASE_SCSI_JUMP:
        scsi_start_moved(f, req->error);
        break;

    case FLOPPY_PHASE_WRITEBACK:
        /* Status block written: ready for transfer, its interrupt, and idle. */
        was = FLP_LOCK(f);
        f->phase = FLOPPY_PHASE_IDLE;
        if (may_show(f))                /* else ready would mean a boot word */
        {
            if (req->error)             /* 0703H-070AH: no way to tell but here */
            {
                f->hard_error = true;
                f->error_code = FLOPPY_ERR_BUS_STATUS;
            }
            f->data_out           = status_word1(f);        /* 0719H-0721H */
            f->device_active      = false;
            f->ready_for_transfer = true;
            update_interrupt(f);
        }
        FLP_UNLOCK(f, was);
        break;

    default:
        break;
    }
}

/* A storage request completed. Advance the phase machine. */
static void floppy_storage_complete(void *requester, nd_storage_request *req)
{
    nd_floppy_dma *f = (nd_floppy_dma *)requester;
    uint32_t was_locked;

    /* Result of the media/FAT access: how many bytes actually came back, and
     * whether it errored. Pairs with the STORAGE-submit above. */
    FTRACE(f, ND_TRACE_STORAGE_DONE, (uint32_t)req->position,
           (uint32_t)req->result, (uint32_t)req->error);

    if (ended_by_clear(f))
        return;

    switch (f->phase)
    {
    case FLOPPY_PHASE_STORAGE_READ:
        if (req->error)
        {
            /* Media read fault -> CRC error (oracle: block==null => CRC). */
            command_error(f, FLOPPY_ERR_CRC);
            begin_writeback(f);
            break;
        }
        /* Raw media bytes are in block_buf. To ND memory, each word turned to host
         * order on its way (nd_dma_media_fetch); back to a diskette; or nowhere. */
        if (f->command == FLOPPY_FUNC_READ_DATA || f->command == FLOPPY_FUNC_READ_DELETED)
            submit_words(f, ND_DMA_TO_MEMORY);
        else if (f->command == FLOPPY_FUNC_COPY_FLOPPY)
            submit_sectors(f, ND_STORAGE_WRITE_BLOCK, f->to_unit);
        else if (f->command == FLOPPY_FUNC_WRITE_EOF)
            submit_sectors(f, ND_STORAGE_WRITE_BLOCK, f->unit);
        else
            block_done(f);
        break;

    case FLOPPY_PHASE_BOOT_READ:
        /* Autoload refill landed. A short read is not fatal in itself - the
         * boot stream is normally far shorter than the media - so we serve
         * whatever words did arrive and only fail once nothing at all comes. */
        {
            uint32_t got = 0;
            const uint32_t was = FLP_LOCK(f);

            /* Boot mode was left (and perhaps entered again) meanwhile: this
             * chunk is nobody's. */
            if (f->boot_stale)
            {
                f->boot_stale = false;
                f->phase      = FLOPPY_PHASE_IDLE;
                FLP_UNLOCK(f, was);
                break;
            }

            if (!req->error && req->result > 0)
                got = (uint32_t)req->result / 2u;

            if (got == 0u)
            {
                boot_fail(f, req->error ? ND_TRACE_REASON_IO_ERROR
                                        : ND_TRACE_REASON_END_MEDIA);
                f->phase = FLOPPY_PHASE_IDLE;
                FLP_UNLOCK(f, was);
                break;
            }

            f->boot_words = got;
            f->boot_ptr   = 0;
            f->boot_pos  += (uint64_t)got * 2u;
            f->phase      = FLOPPY_PHASE_IDLE;

            boot_present_word(f);
            FLP_UNLOCK(f, was);
        }
        break;

    case FLOPPY_PHASE_STORAGE_WRITE:
        if (req->error)
        {
            const bool format = f->command == FLOPPY_FUNC_FORMAT_FLOPPY ||
                                f->command == FLOPPY_FUNC_FORMAT_TRACK;

            command_error(f, format ? FLOPPY_ERR_CANNOT_FORMAT : FLOPPY_ERR_CRC);
            begin_writeback(f);
            break;
        }
        block_written(f);
        break;

    case FLOPPY_PHASE_TEST_STAGE:
        if (!req->error && req->result == (int32_t)FLOPPY_Z80_BOOT_BYTES)
        {
            copy_bytes(&f->z80_ram[FLOPPY_Z80_BUFFER - FLOPPY_Z80_RAM_BASE], f->block_buf,
                   FLOPPY_Z80_BOOT_BYTES);
            was_locked = FLP_LOCK(f);
            f->staged = !f->aborted;
            FLP_UNLOCK(f, was_locked);
        }
        run_test(f);
        break;

    default:
        break;
    }
}

/* --- autoload: the `1560&` PIO byte server ------------------------------ *
 *
 * AUTHORITY: the ND-120 CPU MICROCODE, which is autoload's only client.
 * Full contract + line references: docs/floppy-autoload-microcode-contract.md.
 * Neither of our usual oracles can be used here - the C# RetroCore oracle AND
 * nd100x's deviceFloppyDMA.c BOTH stub ExecuteAutoload() (unconditional error
 * 50 oct), and ND_FLOPPY_DMA.v is under investigation because it rejects a
 * real bootable diskette. So this is written against the consumer instead.
 *
 * What the microcode does per stream word (ETLO1 path, load code bit 13 = 0):
 *   1. write +3 = 004005 octal   (DVACT) - activate
 *   2. read  +2, poll until bit 3 (RFT, mask 010) is SET   (INCH)
 *   3. read  +0 - the data; the microcode masks it itself with STS
 *      (0177 = 7-bit during the leader, 0377 = 8-bit after '!'), so only the
 *      LOW byte is ever significant. That is exactly why a real diskette
 *      stores one stream byte per 16-bit word.
 *   4. repeat.
 * NO DMA, no command block, no pointer registers, no seek, no track/sector
 * select: the controller is a dumb sequential word server and never parses the
 * BPUN - the microcode does, and jumps to the leader's address itself.
 *
 * >> THERE IS NO TIMEOUT AND NO ERROR PATH IN THE MICROCODE. <<
 * If RFT never sets, the CPU hangs forever with no message. So every activate
 * must eventually set RFT, including at end of media (see boot_fail).
 *
 * `21560&` (load code bit 13 = 1) is the SEPARATE mass-storage loader. On the
 * card with SCSI it starts from a SCSI disc, see "start from a SCSI disc" below.
 * What the plain 3112 does with it (ROM 34300G, 1C05H) is NOT implemented.    */

/* End autoload with the classic failure end state: error 50 oct (no
 * bootstrap), hard error, RFT set so the polling microcode is released rather
 * than hanging. This is also the pre-existing stub behaviour, now reached only
 * when the media genuinely cannot serve the stream.
 *
 * UNVERIFIED: no reference documents what the real controller does when the
 * stream runs off the end of the media. Releasing the poll with an error is
 * OUR choice, made because the alternative (never setting RFT) wedges the CPU
 * silently. In a healthy boot this is unreachable - the microcode has already
 * seen the checksum and jumped long before the media ends. */
static void boot_fail(nd_floppy_dma *f, uint32_t reason)
{
    FTRACE(f, ND_TRACE_FLP_BOOT_FAIL, reason, f->boot_pos, 0);

    f->boot_active        = false;
    f->boot_ptr           = 0;
    f->boot_words         = 0;
    f->boot_refill        = false;
    f->error_code         = FLOPPY_ERR_NO_BOOTSTRAP; /* oct 50 */
    f->hard_error         = true;
    f->selected_drive     = -1;
    f->device_active      = false;
    f->ready_for_transfer = true;
    update_interrupt(f);
}

/* Present block_buf[boot_ptr] as the next word and release the CPU's poll. */
static void boot_present_word(nd_floppy_dma *f)
{
    f->boot_data          = nd_media_word(f->block_buf, f->boot_ptr++); /* media bytes */
    FTRACE(f, ND_TRACE_FLP_BOOT_WORD, f->boot_served++, f->boot_data, 0);
    f->device_active      = false;
    f->ready_for_transfer = true;   /* status bit 3 - what INCH polls for */
    update_interrupt(f);
}

/* Ask tick() for the next chunk of the boot stream. */
static void boot_want_read(nd_floppy_dma *f)
{
    /* Busy and NOT ready: the microcode simply keeps polling +2 until the
     * chunk lands. Reaching the media is allowed to take as long as it takes. */
    f->device_active      = true;
    f->ready_for_transfer = false;
    update_interrupt(f);
    f->boot_refill        = true;
}

/* Refill block_buf with the next chunk of the boot stream (disc side; autoload
 * always reads unit 0, see execute_autoload). */
static void boot_start_read(nd_floppy_dma *f)
{
    f->sreq.op          = ND_STORAGE_READ_BLOCK;
    f->sreq.unit        = 0;
    f->sreq.position    = f->boot_pos;
    f->sreq.buffer      = (uint8_t *)f->block_buf;
    f->sreq.byte_count  = FLOPPY_BOOT_CHUNK_WORDS * 2u;
    f->sreq.requester   = f;
    f->sreq.on_complete = floppy_storage_complete;

    FTRACE(f, ND_TRACE_FLP_BOOT_REFILL, f->boot_pos, FLOPPY_BOOT_CHUNK_WORDS, 0);
    nd_storage_submit(f->store, &f->sreq);
}

/* Control-word bit 2 (activate autoload). Called once per stream word. */
static void execute_autoload(nd_floppy_dma *f)
{
    /* A refill is already in flight - the CPU is just polling. Do nothing;
     * the storage completion will set RFT. */
    FTRACE(f, ND_TRACE_FLP_BOOT_ACTIVATE, f->boot_ptr, f->boot_words, f->boot_active);

    if (f->boot_refill || (f->phase == FLOPPY_PHASE_BOOT_READ && !f->boot_stale))
        return;
    f->look_pending = false;            /* the later control word counts */

    if (!f->boot_active)
    {
        /* First activate: enter boot mode at logical sector 0 of drive 0.
         * Autoload always boots unit 0 - there is no unit field anywhere in
         * the sequence for the CPU to have selected one with. */
        bool attached = false;

        f->boot_active    = true;
        f->boot_ptr       = 0;
        f->boot_words     = 0;
        f->boot_pos       = 0;
        f->selected_drive = 0;
        f->boot_served    = 0;

        FTRACE(f, ND_TRACE_FLP_BOOT_ENTER, 0, 0, 0);

        /* Fresh start: clear any error left by an earlier command, so a boot
         * that works does not report a stale code in the status word. */
        f->error_code          = FLOPPY_ERR_OK;
        f->hard_error          = false;
        f->deleted_record      = false;
        f->retry_on_controller = false;

        /* No diskette in the drive is the one failure we CAN detect up front. */
        if (f->store != NULL && f->store->dev != NULL &&
            f->store->dev->info != NULL)
        {
            if (!f->store->dev->info(f->store->dev->ctx, 0,
                                     NULL, NULL, &attached))
                attached = false;
        }
        else
        {
            attached = true;   /* no info() available - assume media present */
        }

        if (!attached)
        {
            boot_fail(f, ND_TRACE_REASON_NO_MEDIA);
            return;
        }
    }

    if (f->boot_ptr < f->boot_words)
        boot_present_word(f);      /* still inside the buffered chunk */
    else
        boot_want_read(f);         /* need the next chunk from the media */
}

/* Leave boot mode (device clear, or an ordinary command taking over). */
static void boot_exit(nd_floppy_dma *f)
{
    if (!f->boot_active)
        return;

    FTRACE(f, ND_TRACE_FLP_BOOT_EXIT, f->boot_served, f->boot_pos, 0);

    f->boot_active = false;
    f->boot_ptr    = 0;
    f->boot_words  = 0;
    f->boot_refill = false;

    /* A read already given to the disc cannot be called back. It keeps the
     * phase, so that nothing else uses its request and its buffer, and what it
     * brings is thrown away. (Setting the phase to idle here let the next
     * command use the request again: refused, and the boot chunk that then
     * came in was taken for the sectors the command had asked for.) */
    if (f->phase == FLOPPY_PHASE_BOOT_READ)
        f->boot_stale = true;
}

/* A command or a test begins, if the card is free: no results of the one before,
 * busy, not ready. (The real card's program is interrupted by a control word at
 * any time; what comes of a command inside a command is not modelled.) */
static bool command_begins(nd_floppy_dma *f)
{
    if (f->go_pending || f->test_pending ||
        (f->phase != FLOPPY_PHASE_IDLE && !f->boot_stale && !f->aborted))
        return false;

    f->error_code          = FLOPPY_ERR_OK;
    f->hard_error          = false;
    f->deleted_record      = false;
    f->retry_on_controller = false;
    f->device_active       = true;
    f->ready_for_transfer  = false;
    f->watchdog            = false;     /* it takes the card out of test 1 */
    f->look_pending        = false;     /* the later control word counts */
    update_interrupt(f);
    return true;
}

/* GO: latch the command-block pointer. tick() starts the FETCH_CB DMA read: the
 * DMA queue belongs to the disc side. */
static void execute_floppy_go(nd_floppy_dma *f, uint16_t control)
{
    if (!command_begins(f))
        return;

    f->control = control;
    f->cb_addr = f->pointer_lo | (f->pointer_hi << 16);
    FTRACE(f, ND_TRACE_FLP_GO, f->cb_addr, 0, 0);

    f->go_pending = true;
}

/* The command block of the GO that waited. */
static void start_fetch(nd_floppy_dma *f)
{
    f->fetch_tries     = 0;
    f->fetch_failed    = false;
    f->dreq.mem_addr   = f->cb_addr;
    f->dreq.word_count = 12u;
    submit_fetch(f);
}

/* The words of a command (03BAH) or of test 13 and 14 (1D9DH), both by 0474H. All
 * of them, also behind one that does not answer. That one is what the data lines
 * carried: 0 when nobody drives them, they are low for a 1. */
static void submit_fetch(nd_floppy_dma *f)
{
    f->dreq.dir         = ND_DMA_FROM_MEMORY;
    f->dreq.buffer      = f->cb;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;

    nd_dma_submit_all_words(f->dma, &f->dreq, NULL, NULL, &f->aborted);
}

/* --- start from a SCSI disc ---------------------------------------------- *
 *
 * The ND-100 knows nothing of SCSI. Its microcode (MASS, the same for every disc)
 * writes 0 to +1 twice, 0 to +3, 2000 octal to +7, 4 to +5, waits until bit 2 of
 * +4 is gone, does it all again if there was an error, and starts at address 0.
 *
 * On the card (3207, floppy interface, sheets 6-9) every write to +3 takes "ready"
 * away, and that interrupts the Z80. Its program (ROM 45900E, 02ABH) finds no
 * command in the control word, then 0 in port 51H and 4 in port 52H: the two halves
 * of the 2000 written to +7. That is the sign. It puts the start program into ND
 * memory at 6000 and a jump to it at 0 (15B6H), and is ready. The 4 in +5 is read
 * and not used. Any other value in +7: ready again, and nothing else (031DH). */

#define SCSI_START_POINTER 02000u

/* Control word without a command. The registers are read later, by tick(): the
 * ND-100 has not written +7 yet. */
static void execute_look(nd_floppy_dma *f)
{
    boot_exit(f);
    if (!command_begins(f))
        return;
    f->look_from    = nd_hal_now(f->base.hal, f->base.ctx, &f->calls);
    f->look_pending = true;
}

ND_UNLOCKED_LOOK static bool look_due(const nd_floppy_dma *f)
{
    return nd_hal_now(f->base.hal, f->base.ctx, &f->calls) - f->look_from >= FLOPPY_LOOK_TICKS;
}

static void submit_start(nd_floppy_dma *f, uint32_t address, uint16_t *words, uint32_t count)
{
    f->dreq.dir         = ND_DMA_TO_MEMORY;
    f->dreq.mem_addr    = address;
    f->dreq.buffer      = words;
    f->dreq.word_count  = count;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;
    submit_dma(f, NULL, NULL);
}

static void start_scsi_program(nd_floppy_dma *f)
{
    copy_bytes(f->block_buf, SCSI_START_PROGRAM, sizeof(SCSI_START_PROGRAM));
    submit_start(f, SCSI_START_ADDRESS, f->block_buf, SCSI_START_WORDS);
}

/* One of the two transfers is done. An error is kept for the end, and does not
 * keep the second from being tried (056AH-0576H). */
static void scsi_start_moved(nd_floppy_dma *f, bool error)
{
    uint32_t was;

    if (error)
        command_error(f, FLOPPY_ERR_BUS_DATA);
    if (f->phase == FLOPPY_PHASE_SCSI_PROGRAM)
    {
        f->phase = FLOPPY_PHASE_SCSI_JUMP;
        copy_bytes(f->cb, SCSI_START_JUMP, sizeof(SCSI_START_JUMP));
        submit_start(f, 0u, f->cb, 2u);
        return;
    }
    was = FLP_LOCK(f);
    f->phase = FLOPPY_PHASE_IDLE;
    if (f->aborted)
    {
        f->aborted = false;             /* cleared meanwhile: it shows nowhere */
    }
    else if (may_show(f))
    {
        f->data_out           = status_word1(f);        /* 0673H-067BH */
        f->device_active      = false;
        f->ready_for_transfer = true;
        update_interrupt(f);
    }
    FLP_UNLOCK(f, was);
}

/* --- test mode ----------------------------------------------------------- *
 *
 * Control word bit 3 with a GO: bits 9-15 are the number of one of 26 tests in
 * the ROM (1CDCH, table 1CFBH), and the pointer registers hold its parameters:
 * POL and POM (bits 0-7 and 8-15), POH (bits 16-23). DLO and DHI, which IOX +0
 * reads, are cleared first and hold the answer afterwards. A test tells of no
 * error but the two that stop the card's program (test_error_end). ND's boot
 * diskettes use test 14, and the TPE program FLOPPY-STREAMER nearly all.
 * As nd100x's execute_test, except where it says so. */

/* The first 128 bytes of ROM 34300G, for the tests that read it: FLOPPY-STREAMER
 * tells the program's version by 0060H and 0061H. The rest is not held here and
 * reads 0. */
static const uint8_t Z80_ROM_HEAD[0x80] = {
    0xDB, 0x61, 0x3E, 0x01, 0xD3, 0x74, 0x18, 0x33, 0xD7, 0x21, 0x00, 0x00, 0x39, 0xC3, 0xF8, 0x1E,
    0xE3, 0xD5, 0xC5, 0xF5, 0xDD, 0xE5, 0xE5, 0xC9, 0xE1, 0xDD, 0xE1, 0xF1, 0xC1, 0xD1, 0xE3, 0xC9,
    0xF3, 0xD5, 0x1E, 0x01, 0x16, 0x03, 0x18, 0x38, 0xF3, 0xD5, 0x1E, 0xC5, 0x16, 0x01, 0x18, 0x30,
    0xE5, 0x21, 0x10, 0x00, 0xE3, 0xED, 0x4D, 0x9B, 0xC3, 0xAE, 0x1E, 0x3E, 0x02, 0xD3, 0x70, 0x3E,
    0x08, 0xD3, 0x54, 0xAF, 0x67, 0xD3, 0x55, 0xD3, 0x56, 0x18, 0x3B, 0xF5, 0x78, 0x06, 0x00, 0xCD,
    0x57, 0x00, 0x3D, 0x20, 0xFA, 0xF1, 0xC9, 0xED, 0x4F, 0xED, 0x4F, 0x00, 0x00, 0x10, 0xF8, 0xC9,
    0xED, 0x59, 0xED, 0x51, 0xD1, 0xC9, 0xF5, 0xE5, 0x21, 0xAA, 0x20, 0x35, 0xE1, 0x28, 0x03, 0xF1,
    0xED, 0x45, 0xF1, 0xC3, 0xB0, 0x1E, 0x0C, 0x03, 0xBD, 0x18, 0x0F, 0x0D, 0x88, 0x05, 0x4A, 0x0C,
};

static uint8_t z80_byte(const nd_floppy_dma *f, uint16_t address)
{
    if (address < sizeof(Z80_ROM_HEAD))
        return Z80_ROM_HEAD[address];
    if (address < FLOPPY_Z80_RAM_BASE)
        return 0;
    if (address < FLOPPY_Z80_RAM_BASE + FLOPPY_Z80_RAM_SIZE)
        return f->z80_ram[address - FLOPPY_Z80_RAM_BASE];
    return 0xFFu;       /* no memory: ND-11.021.1 sec 3.10, error 25 (nd100x: 0) */
}

static void z80_put(nd_floppy_dma *f, uint16_t address, uint8_t value)
{
    if (address >= FLOPPY_Z80_RAM_BASE && address < FLOPPY_Z80_RAM_BASE + FLOPPY_Z80_RAM_SIZE)
        f->z80_ram[address - FLOPPY_Z80_RAM_BASE] = value;
}

/* Test 1 has kept the card stopped for as long as its watchdog lets it. */
ND_UNLOCKED_LOOK static bool watchdog_ends(const nd_floppy_dma *f)
{
    return nd_hal_now(f->base.hal, f->base.ctx, &f->calls) - f->watchdog_from >=
           FLOPPY_WATCHDOG_TICKS;
}

/* The two errors that start the card's program again (1FA7H): 25, it ran into
 * memory that is not there, and 26, the watchdog. With the bus side kept out. */
static void test_error_end(nd_floppy_dma *f, uint8_t code)
{
    f->error_code         = code;
    f->device_active      = false;
    f->ready_for_transfer = true;
    f->data_out           = status_word1(f);
    update_interrupt(f);
}

/* The test is done, this is its answer. */
static void test_end(nd_floppy_dma *f, uint16_t answer)
{
    const uint32_t was = FLP_LOCK(f);

    f->phase = FLOPPY_PHASE_IDLE;
    if (f->aborted)
    {
        f->aborted = false;             /* cleared meanwhile: it shows nowhere */
    }
    else if (may_show(f))
    {
        f->data_out           = answer;
        f->device_active      = false;
        f->ready_for_transfer = true;
        update_interrupt(f);
    }
    FLP_UNLOCK(f, was);
}

/* Tests 9, 10, 13 and 14: the next words between the card's RAM and ND memory. */
static void test_move(nd_floppy_dma *f, bool to_memory)
{
    uint8_t *bytes = (uint8_t *)f->block_buf;
    uint32_t i;

    if (f->words_left == 0u)
    {
        test_end(f, 0);
        return;
    }
    f->chunk = (f->words_left < ND_DMA_MAX_WORDS) ? f->words_left : ND_DMA_MAX_WORDS;
    if (to_memory)
        for (i = 0; i < f->chunk * 2u; i++)
            bytes[i] = z80_byte(f, (uint16_t)(f->z80_at + i));

    f->dreq.dir         = to_memory ? ND_DMA_TO_MEMORY : ND_DMA_FROM_MEMORY;
    f->dreq.mem_addr    = f->mem_addr;
    f->dreq.buffer      = f->block_buf;
    f->dreq.word_count  = f->chunk;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;
    f->phase = to_memory ? FLOPPY_PHASE_TEST_TO_MEM : FLOPPY_PHASE_TEST_FROM_MEM;
    submit_dma(f, to_memory ? nd_dma_media_fetch : NULL, to_memory ? NULL : nd_dma_media_store);
}

static void test_moved(nd_floppy_dma *f, bool error)
{
    const bool     to_memory = f->phase == FLOPPY_PHASE_TEST_TO_MEM;
    const uint8_t *bytes     = (const uint8_t *)f->block_buf;
    uint32_t       i;

    if (!to_memory && !error)
        for (i = 0; i < f->chunk * 2u; i++)
            z80_put(f, (uint16_t)(f->z80_at + i), bytes[i]);
    f->z80_at      = (uint16_t)(f->z80_at + f->chunk * 2u);
    f->mem_addr   += f->chunk;
    f->words_left  = error ? 0u : f->words_left - f->chunk;
    test_move(f, to_memory);
}

/* Tests 13 and 14 have three words in ND memory (1E1AH): ND-100 address (in the
 * first 64 K), Z80 address, and the number of bytes; 0 is 64 K. Half words are
 * not moved (05B5H). */
static void test_field(nd_floppy_dma *f)
{
    f->mem_addr   = f->cb[0];
    f->z80_at     = f->cb[1];
    f->words_left = (f->cb[2] == 0u) ? 0x8000u : f->cb[2] / 2u;
    test_move(f, f->test_number == 14u);
}

/* Test 24: a command to the floppy controller chip. There is none here; the ones
 * that move the heads (type I) move the track register, and the status byte is
 * the chip's for them (WD1797 data sheet: 2 track 0, 6 write protect, 7 not
 * ready). Others answer status 0. */
static uint16_t test_fdc(nd_floppy_dma *f, uint8_t command, uint8_t data)
{
    uint8_t  status = 0;
    uint64_t size;
    bool     read_only;

    if ((command & 0x80u) == 0u)
    {
        const bool update = (command & 0x10u) != 0u;

        switch (command >> 5)
        {
        case 0:                                         /* restore, seek */
            f->fdc_track = update ? data : 0u;
            break;
        case 2:                                         /* step in */
            if (update && f->fdc_track < 0xFFu)
                f->fdc_track++;
            break;
        case 3:                                         /* step out */
            if (update && f->fdc_track > 0u)
                f->fdc_track--;
            break;
        default:                                        /* step: which way is not kept */
            break;
        }
        if (f->fdc_track == 0u)
            status |= 0x04u;
        if (!drive_ready(f, f->unit, &size, &read_only))
            status |= 0x80u;
        else if (read_only)
            status |= 0x40u;
    }
    return (uint16_t)(((uint32_t)f->fdc_track << 8) | status);
}

/* Drive number of a drive select byte, one bit for each (0B2CH). */
static uint8_t selected_unit(uint8_t fdvsel)
{
    uint8_t u;

    for (u = 0; u < 4u; u++)
        if ((fdvsel & (1u << u)) != 0u)
            return u;
    return 0;
}

static void run_test(nd_floppy_dma *f)
{
    const uint16_t word = (uint16_t)f->test_pointer;                /* POM, POL */
    const uint8_t  pol  = (uint8_t)word;
    const uint8_t  pom  = (uint8_t)(word >> 8);
    const uint8_t  poh  = (uint8_t)(f->test_pointer >> 16);
    uint16_t       answer = 0;
    uint32_t       i, was;

    switch (f->test_number)
    {
    case 1:                             /* 1D15H: stop, until the watchdog */
        was = FLP_LOCK(f);
        f->phase = FLOPPY_PHASE_IDLE;
        if (f->aborted)
            f->aborted = false;
        else if (may_show(f) && !f->go_pending && !f->test_pending)
        {
            f->watchdog      = true;
            f->watchdog_from = nd_hal_now(f->base.hal, f->base.ctx, &f->calls);
        }
        FLP_UNLOCK(f, was);
        return;

    case 2:                             /* 1D2AH: POM and POL */
        answer = word;
        break;
    case 3:                             /* 1D2EH: POH */
        answer = poh;
        break;
    case 4:                             /* 1D32H: POH into the RAM */
        z80_put(f, word, poh);
        break;
    case 5:                             /* 1D35H: a byte of the memory */
        answer = z80_byte(f, word);
        break;
    case 6:                             /* 1D38H: the first address above the RAM */
        answer = (uint16_t)(FLOPPY_Z80_RAM_BASE + FLOPPY_Z80_RAM_SIZE);
        break;

    case 9:                             /* 1D4CH: 128 bytes to ND memory */
    case 10:                            /* 1D54H: and from it */
        /* The address is made at 1E78H. For even blocks it is 100H more than
         * the manual's formula gives. */
        f->z80_at     = (uint16_t)(FLOPPY_Z80_RAM_BASE + ((uint32_t)(poh >> 1) << 8) +
                                   ((poh & 1u) ? 0u : 0x80u));
        f->mem_addr   = word;
        f->words_left = 64u;
        test_move(f, f->test_number == 9u);
        return;

    case 11:                            /* 1D5CH: compare two blocks of 128 bytes */
        /* What is left of the count when the compare stops it: 127 for a
         * difference in the first byte (nd100x, inferred from LDIR). */
        for (i = 0; i < 128u; i++)
            if (z80_byte(f, (uint16_t)(word + i)) != z80_byte(f, (uint16_t)(word + 128u + i)))
            {
                answer = (uint16_t)(127u - i);
                break;
            }
        break;

    case 13:                            /* 1D9AH: load the RAM from ND memory */
    case 14:                            /* 1DA2H: and back */
        f->fetch_tries     = 0;
        f->dreq.mem_addr   = f->test_pointer;
        f->dreq.word_count = 3u;
        f->phase           = FLOPPY_PHASE_TEST_FIELD;
        submit_fetch(f);
        return;

    case 15:                            /* 1DAFH: start a program in the RAM */
        /* There is no Z80 here. One thing is known without: an FFH, which memory
         * that is not there reads as, is RST 38H = error 25 (0038H). */
        if (z80_byte(f, word) == 0xFFu)
        {
            was = FLP_LOCK(f);
            f->phase = FLOPPY_PHASE_IDLE;
            if (f->aborted)
                f->aborted = false;
            else if (may_show(f))
                test_error_end(f, FLOPPY_ERR_OUT_OF_RANGE_MP);
            FLP_UNLOCK(f, was);
            return;
        }
        break;

    case 16:                            /* 1DB1H: a sector write cut short */
        mark_set(f, FLOPPY_ERR_CRC, selected_unit(poh), pom, 0, pol);
        break;
    case 17:                            /* 1DC0H: a track with nothing on it */
        mark_set(f, FLOPPY_ERR_TRACK_NOT_FOUND, selected_unit(poh), pom, 0, 0);
        break;
    case 18:                            /* 1DCDH: a track write cut short; which */
        /* sector it hits depends on where the index hole is (nd100x: the first) */
        mark_set(f, FLOPPY_ERR_SECTOR_NOT_FOUND, selected_unit(poh), pom, 0, 1);
        break;

    case 22:                            /* 1E07H: set the stack pointer */
        was = FLP_LOCK(f);
        if (!f->aborted)
            f->z80_sp = word;
        FLP_UNLOCK(f, was);
        break;
    case 23:                            /* 1D24H: read it */
        answer = f->z80_sp;
        break;
    case 24:
        answer = test_fdc(f, pol, poh);
        break;

    default:
        /* 0 does nothing (1D94H). 7 and 8 write and read the ports of the Z80, 12
         * and 20 its display, 19 taps the drive select, 21 and 25 are for its own
         * RAM test: nothing of that is here. Above 25 the ROM jumps into the
         * middle of code (1CF0H). */
        break;
    }
    test_end(f, answer);
}

/* A test begins (disc side). One that touches the RAM wants the boot block in it. */
static void start_test(nd_floppy_dma *f)
{
    const uint8_t  t      = f->test_number;
    const bool     memory = t == 4u || t == 5u || (t >= 9u && t <= 11u) || (t >= 13u && t <= 15u);
    const uint32_t was    = FLP_LOCK(f);
    const bool     staged = f->staged;

    FLP_UNLOCK(f, was);
    forget_old_diskettes(f);
    if (!memory || staged)
    {
        run_test(f);
        return;
    }
    f->sreq.op          = ND_STORAGE_READ_BLOCK;
    f->sreq.unit        = 0;
    f->sreq.position    = 0;
    f->sreq.buffer      = (uint8_t *)f->block_buf;
    f->sreq.byte_count  = FLOPPY_Z80_BOOT_BYTES;
    f->sreq.requester   = f;
    f->sreq.on_complete = floppy_storage_complete;
    nd_storage_submit(f->store, &f->sreq);
}

/* Control word bits 3 and 8. */
static void execute_test_go(nd_floppy_dma *f, uint8_t number)
{
    if (!command_begins(f))
        return;
    f->test_number  = (uint8_t)(number & 0x7Fu);
    f->test_pointer = ((f->pointer_hi & 0xFFu) << 16) | (f->pointer_lo & 0xFFFFu);
    f->data_out     = 0;                /* 1CE3H-1CE6H */
    f->test_pending = true;
}

/* --- device vtable ----------------------------------------------------- */

static void floppy_reset(nd_device *dev)
{
    nd_floppy_dma *f = (nd_floppy_dma *)dev;

    /* Master clear leaves the controller NOT ready for transfer (RSR1 = 0):
     * the driver gets RFT set by a Device Clear or by completing a command,
     * never by the reset itself. If reset left RFT set, then enabling the
     * interrupt straight after a master clear would spuriously raise level 11.
     * Matches the C# oracle Reset() and nd100x FloppyDMA_Reset (where the
     * `readyForTransfer = true` line is present but commented out). */
    f->int_enabled          = false;
    f->device_active        = false;
    f->ready_for_transfer   = false;
    f->deleted_record       = false;
    f->retry_on_controller  = false;
    f->hard_error           = false;
    f->error_code           = FLOPPY_ERR_OK;

    f->selected_drive = -1;
    f->pointer_hi     = 0;
    f->pointer_lo     = 0;

    /* The working fields belong to the disc side, and a master clear may come in
     * the middle of its work. A read for the boot stream keeps the phase and is
     * thrown away when it comes (as in boot_exit); a command is given up and
     * moves no more words. */
    if (f->phase == FLOPPY_PHASE_BOOT_READ)
    {
        f->boot_stale = true;
    }
    else if (f->phase != FLOPPY_PHASE_IDLE)
    {
        f->aborted = true;
    }
    else
    {
        f->boot_stale = false;
        f->aborted    = false;
        f->cb_addr    = 0;
        f->control    = 0;
        f->mem_addr   = 0;
        f->words_left = 0;
        f->status2    = 0;
    }

    /* Autoload byte server (see execute_autoload) is fully off after a master
     * clear - the CPU re-enters it with a control-word bit 2. */
    f->boot_active = false;
    f->boot_data   = 0;
    f->boot_ptr    = 0;
    f->boot_words  = 0;
    f->boot_pos    = 0;
    f->boot_served = 0;

    f->go_pending   = false;
    f->boot_refill  = false;
    f->test_pending = false;
    f->look_pending = false;
    f->watchdog     = false;
    f->staged       = false;
    f->z80_sp       = 0;
    f->fdc_track    = 0;
    f->data_out     = 0x0008u;          /* 003FH-0045H; the RAM is not cleared */

    nd_device_clear_interrupt(dev, dev->int_level);
}

static uint16_t floppy_tick(nd_device *dev)
{
    /* What a register write has asked for begins here. All other progress is
     * driven by the DMA/storage completion callbacks (fired from their own
     * ticks). */
    nd_floppy_dma  *f     = (nd_floppy_dma *)dev;
    nd_floppy_phase begin = FLOPPY_PHASE_IDLE;
    const uint32_t  was   = FLP_LOCK(f);

    f->calls++;
    if (f->watchdog && watchdog_ends(f))
    {
        f->watchdog = false;
        test_error_end(f, FLOPPY_ERR_TIMEOUT);
    }

    /* Given up by a master clear, and no request left whose completion would say
     * so (a consumer may empty the queues itself): the card is free now. */
    if ((f->aborted || f->boot_stale) && !f->dreq._queued && !f->sreq._queued)
    {
        f->aborted    = false;
        f->boot_stale = false;
        f->phase      = FLOPPY_PHASE_IDLE;
    }

    if (f->phase == FLOPPY_PHASE_IDLE)
    {
        if (f->go_pending)
        {
            f->go_pending = false;
            begin = FLOPPY_PHASE_FETCH_CB;
        }
        else if (f->boot_refill)
        {
            f->boot_refill = false;
            begin = FLOPPY_PHASE_BOOT_READ;
        }
        else if (f->test_pending)
        {
            f->test_pending = false;
            begin = FLOPPY_PHASE_TEST_STAGE;
        }
        else if (f->look_pending && look_due(f))
        {
            f->look_pending = false;
            if (f->pointer_lo == SCSI_START_POINTER)
            {
                begin = FLOPPY_PHASE_SCSI_PROGRAM;
            }
            else
            {
                f->device_active      = false;
                f->ready_for_transfer = true;
                update_interrupt(f);
            }
        }
        f->phase = begin;
    }
    FLP_UNLOCK(f, was);

    if (begin == FLOPPY_PHASE_FETCH_CB)
        start_fetch(f);
    else if (begin == FLOPPY_PHASE_BOOT_READ)
        boot_start_read(f);
    else if (begin == FLOPPY_PHASE_TEST_STAGE)
        start_test(f);
    else if (begin == FLOPPY_PHASE_SCSI_PROGRAM)
        start_scsi_program(f);
    return nd_look_16(&dev->interrupt_bits);
}

ND_UNLOCKED_LOOK bool nd_floppy_dma_has_work(const nd_floppy_dma *f)
{
    if (f == NULL)
        return false;
    if (f->phase == FLOPPY_PHASE_IDLE)
        return f->go_pending || f->boot_refill || f->test_pending ||
               (f->watchdog && watchdog_ends(f)) || (f->look_pending && look_due(f));
    return (f->aborted || f->boot_stale) && !f->dreq._queued && !f->sreq._queued;
}

/* The register read itself; floppy_read() wraps it so EVERY IOX read is
 * traced from one place (an OPCOM `IO/` session is then fully readable). */
static uint16_t floppy_read_reg(nd_floppy_dma *f, nd_device *dev, uint32_t address)
{
    switch (nd_device_register(dev, address))
    {
    case REG_READ_DATA:
        if (f->boot_active)
        {
            /* Autoload byte server: hand over the latched word and drop RFT.
             * The microcode re-arms with the next DVACT (control 004005), so
             * clearing here is what makes "one activate = one word" hold.
             * Only the LOW byte matters to the microcode (it masks with STS),
             * but we return the whole word: that is what the media holds and
             * masking is the CPU's job, not ours. */
            uint16_t w = f->boot_data;
            f->ready_for_transfer = false;
            update_interrupt(f);
            return w;
        }

        /* Status word 1 after a command, a test's answer after a test. ND's
         * FLOPPY-STREAMER test program reads it. */
        return f->data_out;

    case REG_READ_STATUS1:
    case REG_READ_STATUS2:
        /* §3.1 Note 1: +4 returns the SAME hardware status word as +2
         * (duplicated for the ND-100 Binary/Mass-Storage-Load microcode). */
        return hardware_status_word(f);

    default:
        return 0;
    }
}

static uint16_t floppy_read(nd_device *dev, uint32_t address)
{
    nd_floppy_dma *f = (nd_floppy_dma *)dev;
    uint16_t v = floppy_read_reg(f, dev, address);

    ND_TRACE2(dev->hal, dev->ctx, ND_TRACE_IOX_READ, address, v);

    /* A status read is the microcode's poll loop - call it out separately so
     * a trace shows WHY the CPU is spinning (RFT set or not). */
    if (nd_device_register(dev, address) == REG_READ_STATUS1 ||
        nd_device_register(dev, address) == REG_READ_STATUS2)
        FTRACE(f, ND_TRACE_FLP_STATUS, v, f->ready_for_transfer, f->device_active);

    return v;
}

static void floppy_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_floppy_dma *f = (nd_floppy_dma *)dev;

    ND_TRACE2(dev->hal, dev->ctx, ND_TRACE_IOX_WRITE, address, value);

    switch (nd_device_register(dev, address))
    {
    case REG_LOAD_CONTROL:
        FTRACE(f, ND_TRACE_FLP_CONTROL, value, 0, 0);
        f->int_enabled = bit_set(value, CTL_ENABLE_INTERRUPT);

        if (bit_set(value, CTL_DEVICE_CLEAR))
        {
            /* Starts the card's program again (003BH): what it was doing is given
             * up, as by a master clear, but the registers say ready. Its RAM
             * keeps what is in it. Autoload is a mode, and ends here too. */
            boot_exit(f);
            if (f->phase != FLOPPY_PHASE_IDLE && f->phase != FLOPPY_PHASE_BOOT_READ)
                f->aborted = true;
            f->go_pending          = false;
            f->test_pending        = false;
            f->look_pending        = false;
            f->watchdog            = false;
            f->error_code          = FLOPPY_ERR_OK;
            f->hard_error          = false;
            f->deleted_record      = false;
            f->retry_on_controller = false;
            f->z80_sp              = 0;
            f->data_out            = 0x0008u;
            f->selected_drive      = -1;
            f->device_active       = false;
            f->ready_for_transfer  = true;
        }

        /* First interrupt evaluation, from the enable + device-clear state. */
        update_interrupt(f);

        /* Autoload has PRIORITY over execute (checked first in both refs). */
        if (bit_set(value, CTL_ACTIVATE_AUTOLOAD))
        {
            execute_autoload(f);
        }
        else if (bit_set(value, CTL_EXECUTE_COMMAND))
        {
            if (bit_set(value, CTL_TEST_MODE))
            {
                /* A command in memory it is not: the pointer registers hold the
                 * test's parameters. */
                boot_exit(f);
                execute_test_go(f, (uint8_t)(value >> 9));
            }
            else if (bit_set(value, CTL_ENABLE_STREAMER))
            {
                /* TODO: streamer (ND-11.021.1) not modelled. */
            }
            else
            {
                /* An ordinary command takes the card out of boot mode too. */
                boot_exit(f);
                execute_floppy_go(f, value);
            }
        }
        else if (f->scsi && !bit_set(value, CTL_DEVICE_CLEAR) &&
                 !bit_set(value, CTL_TEST_MODE) && !f->int_enabled)
        {
            /* What port 50H tests at 02C7H: no command, no test, and the
             * interrupt off (1D pin 15). With the interrupt on the real card is
             * not ready for the same 85 us; that is not modelled. */
            execute_look(f);
        }
        break;

    case REG_LOAD_PTR_HI:
        f->pointer_hi = value;     /* command-block address bits 16-23 */
        break;

    case REG_LOAD_PTR_LO:
        f->pointer_lo = value;     /* command-block address bits 15-0  */
        break;

    default:
        /* +0, +1, +2, +4, +6 are read-only / unused; ignore writes. */
        break;
    }
}

static uint16_t floppy_ident(nd_device *dev, uint16_t level)
{
    nd_floppy_dma *f = (nd_floppy_dma *)dev;

    /* Answer only with a pending interrupt on the queried level; otherwise
     * return 0 so the daisy chain passes to the next card. */
    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
    {
        ND_TRACE2(dev->hal, dev->ctx, ND_TRACE_IDENT, level, 0);
        return 0;
    }

    ND_TRACE2(dev->hal, dev->ctx, ND_TRACE_IDENT, level, dev->ident_code);

    /* Clear the interrupt-enable bit (drops the pending line), same as the
     * oracle's IDENT override which clears interruptEnabled before the base. */
    f->int_enabled = false;
    nd_device_clear_interrupt(dev, level);
    return dev->ident_code;
}

static const nd_device_vt FLOPPY_VT = {
    floppy_reset,
    floppy_tick,
    floppy_read,
    floppy_write,
    floppy_ident
};

void nd_floppy_dma_new_diskette(nd_floppy_dma *f, uint8_t unit)
{
    uint32_t was;

    if (f == NULL || unit > 3u)
        return;
    was = FLP_LOCK(f);
    f->new_diskettes |= (uint8_t)(1u << unit);
    FLP_UNLOCK(f, was);
}

void nd_floppy_dma_set_scsi(nd_floppy_dma *f, bool scsi)
{
    if (f != NULL)
        f->scsi = scsi;
}

bool nd_floppy_dma_init(nd_floppy_dma *f,
                        uint8_t thumbwheel,
                        const nd_bus_hal *hal,
                        void *ctx,
                        nd_dma_engine *dma,
                        nd_storage_queue *store)
{
    if (f == NULL || dma == NULL || store == NULL)
        return false;

    f->base.vt  = &FLOPPY_VT;
    f->base.hal = hal;
    f->base.ctx = ctx;
    f->base.interrupt_bits = 0;
    f->base.int_level = 11;

    /* Thumbwheel decode, verbatim from the oracle constructor. The C# version
     * throws on an invalid value; we return false (this runs on a bare-metal
     * core-1 bus loop where throwing is not an option). */
    switch (thumbwheel)
    {
    case 0:
        f->base.ident_code    = 021;   /* octal */
        f->base.start_address = 01560; /* octal - o1560..o1567 */
        f->base.end_address   = 01567;
        break;

    case 1:
        f->base.ident_code    = 022;   /* octal */
        f->base.start_address = 01570; /* octal - o1570..o1577 */
        f->base.end_address   = 01577;
        break;

    default:
        return false;
    }

    f->dma   = dma;
    f->store = store;

    /* The engines refuse a request that is already marked queued. The caller's
     * memory may hold anything, so say it here: no request is queued yet. */
    f->dreq._queued = false;
    f->sreq._queued = false;

    fill_bytes(f->marks, 0, sizeof(f->marks));
    fill_bytes(f->track_format, 0, sizeof(f->track_format));
    f->new_diskettes = 0;
    fill_bytes(f->z80_ram, 0, sizeof(f->z80_ram));
    fill_bytes(f->last_status, 0, sizeof(f->last_status));
    f->calls = 0;
    f->unit  = 0;
    f->scsi  = false;

    f->phase = FLOPPY_PHASE_IDLE;       /* nothing under way for the reset to give up */
    floppy_reset(&f->base);
    return true;
}
