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
** AUTHORITY. Ported from the C# oracle NDBusFloppyDMA.cs; where it and    **
** the nd100x C reference diverge the C# wins. Divergences are marked      **
** "DIVERGENCE:" at the point of code.                                    **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_floppy_dma.h"
#include "nd_trace.h"

/* IOX register offsets from the base address (mirrors FloppyDMARegisters). */
enum
{
    REG_READ_DATA     = 0, /* R  read data (constant 0x1 - documented TODO) */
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

/* Inclusive-OR of error bits (RSR1 bit 4): set whenever ANY error indication
 * is present - the firmware @06bc sets bit 4 if the numeric code is non-zero,
 * OR if hard/deleted/retry is set. */
static bool inclusive_or_bits(const nd_floppy_dma *f)
{
    return f->hard_error || f->deleted_record || f->retry_on_controller ||
           (f->error_code != 0u);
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
static void command_error(nd_floppy_dma *f, uint8_t code, bool hard)
{
    const uint32_t was = FLP_LOCK(f);

    if (may_show(f))
    {
        f->error_code = code;
        if (hard)
            f->hard_error = true;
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

/* The chunk (in words) transferred this block: one ND page at a time. */
static uint32_t chunk_words(const nd_floppy_dma *f)
{
    return (f->words_left < ND_DMA_MAX_WORDS) ? f->words_left : ND_DMA_MAX_WORDS;
}

/* --- forward decls of the phase submitters ----------------------------- */
static void floppy_dma_complete(void *requester, nd_dma_request *req);
static void floppy_storage_complete(void *requester, nd_storage_request *req);
static void begin_writeback(nd_floppy_dma *f);
static void boot_fail(nd_floppy_dma *f, uint32_t reason);
static void boot_present_word(nd_floppy_dma *f);

/* Submit a STORAGE_READ of the next block (READ_DATA: floppy -> block_buf). */
static void start_read_chunk(nd_floppy_dma *f)
{
    uint32_t n = chunk_words(f);

    f->sreq.op          = ND_STORAGE_READ_BLOCK;
    f->sreq.unit        = f->unit;
    f->sreq.position    = f->position;
    f->sreq.buffer      = (uint8_t *)f->block_buf;
    f->sreq.byte_count  = n * 2u;
    f->sreq.requester   = f;
    f->sreq.on_complete = floppy_storage_complete;

    /* The actual media/FAT read: position + bytes. This is the line that tells
     * you the core really reached storage (and how far) - a boot that never
     * emits STORAGE-submit is stuck BEFORE the read. */
    FTRACE(f, ND_TRACE_STORAGE_SUBMIT, (uint32_t)f->position, n * 2u,
           (uint32_t)ND_STORAGE_READ_BLOCK);

    f->phase = FLOPPY_PHASE_STORAGE_READ;
    nd_storage_submit(f->store, &f->sreq);
}

/* Submit a DMA_FROM_MEM of the next block (WRITE_DATA: ND memory -> block_buf). */
static void start_write_chunk(nd_floppy_dma *f)
{
    uint32_t n = chunk_words(f);

    f->dreq.dir         = ND_DMA_FROM_MEMORY;
    f->dreq.mem_addr    = f->mem_addr;
    f->dreq.buffer      = f->block_buf;
    f->dreq.word_count  = n;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;

    f->phase = FLOPPY_PHASE_DMA_FROM_MEM;
    submit_dma(f, NULL, nd_dma_media_store);
}

/* Parse the fetched 12-word command block and launch the command. */
static void parse_command_block(nd_floppy_dma *f)
{
    /* w0 command word: func bits 0-5, drive bits 6-7, format bits 8-9,
     * doubleSided bit 10, doubleDensity bit 11 (last two unused by us). */
    uint16_t command_word = f->cb[0];
    uint16_t disk_address = f->cb[1];                 /* w1 LBA (sector)     */
    uint32_t mem_hi       = (uint32_t)(f->cb[2] & 0xFFu); /* w2 bits 23-16   */
    uint32_t mem_lo       = f->cb[3];                 /* w3 bits 15-0        */
    uint16_t options_hi   = f->cb[4];                 /* w4 WC/SC + wc hi    */
    uint16_t count_lo     = f->cb[5];                 /* w5 word/sector cnt  */

    bool is_word_count = bit_set(options_hi, 15);
    uint32_t count_hi  = (uint32_t)(options_hi & 0xFFu);
    uint32_t word_count = (uint32_t)count_lo | (count_hi << 16);

    uint32_t format = (uint32_t)((command_word >> 8) & 0x3u);
    uint32_t bps    = bytes_per_sector(format);
    uint32_t was;

    f->command       = (nd_floppy_function)(command_word & 0x3Fu);
    f->unit          = (uint8_t)((command_word >> 6) & 0x3u);
    was = FLP_LOCK(f);
    if (may_show(f))
        f->selected_drive = (int32_t)f->unit;
    FLP_UNLOCK(f, was);

    f->mem_addr   = mem_lo | (mem_hi << 16);
    f->position   = (uint64_t)disk_address * bps;

    /* Word count vs sector count: in sector mode multiply by words/sector. */
    f->words_left = word_count;
    if (!is_word_count)
        f->words_left = word_count * (bps >> 1);
    f->words_done = 0;

    /* Trace the DECODED command so a gate/log can see EXACTLY what the CPU
     * asked for. Until now only FLP-GO (the command-block address) was logged,
     * so the whole command/data path - which function, which sector, how many
     * words, whether it ever reached storage - was invisible.
     *   FLP-COMMAND: a=raw command word (func 0-5, drive 6-7, format 8-9),
     *                b=disk address (LBA / sector), c=words to move.
     *   FLP-PHASE  : a=target ND memory word address, b=media byte position
     *                (LBA*bps), c=bytes/sector. */
    FTRACE(f, ND_TRACE_FLP_COMMAND, command_word, disk_address, f->words_left);
    FTRACE(f, ND_TRACE_FLP_PHASE, f->mem_addr, (uint32_t)f->position, bps);

    f->status2 = (uint32_t)((uint32_t)f->unit << 8); /* selected unit bits 8-9 */

    /* The previous command's errors were cleared by the GO (execute_floppy_go). */

    /* --- drive attached check (oracle IsDeviceAttached) ---------------- */
    bool attached  = true;
    bool read_only = false;
    uint64_t disk_size = 0;   /* image size in bytes - READ_FORMAT geometry source */
    if (f->store != NULL && f->store->dev != NULL && f->store->dev->info != NULL)
    {
        bool a = false, ro = false;
        if (!f->store->dev->info(f->store->dev->ctx, f->unit, &disk_size, &ro, &a))
            attached = false;   /* unknown unit == not attached */
        else
        {
            attached  = a;
            read_only = ro;
        }
    }

    if (!attached)
    {
        /* Not attached -> error 20 oct, ready + interrupt, no data movement. */
        command_error(f, FLOPPY_ERR_DRIVE_NOT_READY, false);
        begin_writeback(f);
        return;
    }

    /* --- write-protect check for any write-type command ----------------- */
    bool is_write_command =
        f->command == FLOPPY_FUNC_WRITE_DATA    ||
        f->command == FLOPPY_FUNC_WRITE_EOF     ||
        f->command == FLOPPY_FUNC_WRITE_DELETED ||
        f->command == FLOPPY_FUNC_FORMAT_FLOPPY ||
        f->command == FLOPPY_FUNC_FORMAT_TRACK;
    if (is_write_command && read_only)
    {
        /* Write to a write-protected diskette -> error 16 oct, no data. */
        command_error(f, FLOPPY_ERR_WRITE_PROTECTED, false);
        begin_writeback(f);
        return;
    }

    /* --- dispatch: only READ_DATA / WRITE_DATA move real data ----------- */
    if (f->command == FLOPPY_FUNC_READ_DATA && f->words_left > 0)
    {
        start_read_chunk(f);
    }
    else if (f->command == FLOPPY_FUNC_WRITE_DATA && f->words_left > 0)
    {
        start_write_chunk(f);
    }
    else if (f->command == FLOPPY_FUNC_READ_FORMAT)
    {
        /* READ_FORMAT: report the diskette geometry in STATUS WORD 2 (bits 0-3)
         * so the guest can learn the device limits. begin_writeback already
         * DMAs f->status2 out as cb[7]. Derived from the image size, matching
         * the C# oracle NDBusFloppyDMA.cs (authority) + nd100x. See
         * read_format_bits() for the encoding and the "OUTSIDE DEVICE LIMITS"
         * failure this fixes. status2 already holds the unit in bits 8-9. */
        f->status2 |= read_format_bits(disk_size);
        begin_writeback(f);
    }
    else
    {
        /* Every other function code (FindEOF, Format, Identify, ...) and any
         * zero-length transfer: acknowledge with NO data movement, exactly like
         * both references' stubbed commands. Never silently drop one - that
         * would hang the guest awaiting an interrupt.
         *
         * TODO: autoload/streamer/test are not modelled here. Left as stubs. */
        begin_writeback(f);
    }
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
    f->cb[8]  = (uint16_t)((f->mem_addr >> 16) & 0xFFu);         /* LASMH     */
    f->cb[9]  = (uint16_t)(f->mem_addr & 0xFFFFu);               /* LASML     */
    f->cb[10] = (uint16_t)((f->words_done >> 16) & 0xFFu);       /* MREMW     */
    f->cb[11] = (uint16_t)(f->words_done & 0xFFFFu);             /* LREMW     */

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

    /* A bus error on any DMA phase is a hard error: abort into the status
     * write-back so the guest sees the failure (rather than hanging). */
    if (req->error && f->phase != FLOPPY_PHASE_WRITEBACK)
    {
        command_error(f, FLOPPY_ERR_CRC, true);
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
    {
        /* One READ_DATA block reached ND memory. Advance and loop or finish. */
        uint32_t n = chunk_words(f);
        f->mem_addr  += n;
        f->position  += (uint64_t)n * 2u;
        f->words_left -= n;
        f->words_done += n;

        if (f->words_left > 0)
            start_read_chunk(f);      /* next block: floppy -> block_buf */
        else
            begin_writeback(f);
        break;
    }

    case FLOPPY_PHASE_DMA_FROM_MEM:
        /* One WRITE_DATA block came from ND memory into block_buf, as media
         * bytes (nd_dma_media_store). Hand it to storage. */
        {
            uint32_t n = chunk_words(f);
            f->sreq.op          = ND_STORAGE_WRITE_BLOCK;
            f->sreq.unit        = f->unit;
            f->sreq.position    = f->position;
            f->sreq.buffer      = (uint8_t *)f->block_buf;
            f->sreq.byte_count  = n * 2u;
            f->sreq.requester   = f;
            f->sreq.on_complete = floppy_storage_complete;

            f->phase = FLOPPY_PHASE_STORAGE_WRITE;
            nd_storage_submit(f->store, &f->sreq);
        }
        break;

    case FLOPPY_PHASE_WRITEBACK:
        /* Status block written: ready for transfer, its interrupt, and idle. */
        was = FLP_LOCK(f);
        f->phase = FLOPPY_PHASE_IDLE;
        if (may_show(f))                /* else ready would mean a boot word */
        {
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
            command_error(f, FLOPPY_ERR_CRC, false);
            begin_writeback(f);
            break;
        }
        /* Raw media bytes are in block_buf; DMA them into ND memory, each word
         * turned to host order on its way (nd_dma_media_fetch). */
        {
            uint32_t n = chunk_words(f);
            f->dreq.dir         = ND_DMA_TO_MEMORY;
            f->dreq.mem_addr    = f->mem_addr;
            f->dreq.buffer      = f->block_buf;
            f->dreq.word_count  = n;
            f->dreq.requester   = f;
            f->dreq.on_complete = floppy_dma_complete;

            f->phase = FLOPPY_PHASE_DMA_TO_MEM;
            submit_dma(f, nd_dma_media_fetch, NULL);
        }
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
            /* DIVERGENCE: nd100x C reports DRIVE_NOT_READY on a write fault;
             * the C# oracle reports CRC_ERROR. Follow the C# oracle. */
            command_error(f, FLOPPY_ERR_CRC, false);
            begin_writeback(f);
            break;
        }
        {
            /* One block written. Advance and loop or finish. */
            uint32_t n = chunk_words(f);
            f->mem_addr  += n;
            f->position  += (uint64_t)n * 2u;
            f->words_left -= n;
            f->words_done += n;

            if (f->words_left > 0)
                start_write_chunk(f);  /* next block: ND memory -> block_buf */
            else
                begin_writeback(f);
        }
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
 * `21560&` (load code bit 13 = 1) is the SEPARATE mass-storage DMA loader and
 * is NOT implemented here.                                                   */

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

/* GO: latch the command-block pointer. tick() starts the FETCH_CB DMA read: the
 * DMA queue belongs to the disc side. */
static void execute_floppy_go(nd_floppy_dma *f)
{
    /* Single-command controller: ignore a new GO while one is in flight. */
    if (f->go_pending || (f->phase != FLOPPY_PHASE_IDLE && !f->boot_stale && !f->aborted))
        return;

    f->cb_addr = f->pointer_lo | (f->pointer_hi << 16);
    FTRACE(f, ND_TRACE_FLP_GO, f->cb_addr, 0, 0);

    /* Fresh command: clear prior result flags and go busy / not-ready. */
    f->error_code          = FLOPPY_ERR_OK;
    f->hard_error          = false;
    f->deleted_record      = false;
    f->retry_on_controller = false;
    f->device_active       = true;
    f->ready_for_transfer  = false;
    update_interrupt(f);
    f->go_pending          = true;
}

/* The command block of the GO that waited. */
static void start_fetch(nd_floppy_dma *f)
{
    f->dreq.dir         = ND_DMA_FROM_MEMORY;
    f->dreq.mem_addr    = f->cb_addr;
    f->dreq.buffer      = f->cb;
    f->dreq.word_count  = 12u;
    f->dreq.requester   = f;
    f->dreq.on_complete = floppy_dma_complete;

    submit_dma(f, NULL, NULL);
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
        f->mem_addr   = 0;
        f->position   = 0;
        f->words_left = 0;
        f->words_done = 0;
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

    f->go_pending  = false;
    f->boot_refill = false;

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
        f->phase = begin;
    }
    FLP_UNLOCK(f, was);

    if (begin == FLOPPY_PHASE_FETCH_CB)
        start_fetch(f);
    else if (begin == FLOPPY_PHASE_BOOT_READ)
        boot_start_read(f);
    return nd_look_16(&dev->interrupt_bits);
}

ND_UNLOCKED_LOOK bool nd_floppy_dma_has_work(const nd_floppy_dma *f)
{
    if (f == NULL)
        return false;
    if (f->phase == FLOPPY_PHASE_IDLE)
        return f->go_pending || f->boot_refill;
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

        /* TODO: real read-data semantics unknown. Both references return a
         * constant 0x1 (at least lets SINTRAN "enter-directory" work). */
        return 0x1u;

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
            /* Weak device clear: deselect the drive and preset ready. It also
             * ABORTS autoload - the boot byte server is a mode, and device
             * clear is how the CPU (or a driver taking the card over after a
             * boot) gets out of it. Same rule as the controller Verilog. */
            boot_exit(f);
            f->selected_drive     = -1;
            f->ready_for_transfer = true;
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
                /* TODO: test mode not modelled (see 3027 manual p.16). */
            }
            else if (bit_set(value, CTL_ENABLE_STREAMER))
            {
                /* TODO: streamer (ND-11.021.1) not modelled. */
            }
            else
            {
                /* An ordinary command takes the card out of boot mode too. */
                boot_exit(f);
                execute_floppy_go(f);
            }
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

    f->phase = FLOPPY_PHASE_IDLE;       /* nothing under way for the reset to give up */
    floppy_reset(&f->base);
    return true;
}
