/**************************************************************************
** ND FLOPPY-DMA (3112) core unit tests                                  **
**                                                                       **
** Drives nd_floppy_dma.c end-to-end against:                            **
**   - a fake ND bus (RAM + a NON-BLOCKING per-word DMA master, copied   **
**     from test_dma.c) wrapped in a REAL nd_dma_engine, and             **
**   - a fake block backend (an in-RAM "floppy image", copied from       **
**     test_storage.c) wrapped in a REAL nd_storage_queue.               **
**                                                                       **
** Each test places a 12-word command block in fake ND RAM, programs the **
** command-block pointer + a control GO, then ticks {device, engine,     **
** storage} together until the phase machine returns to IDLE. It proves: **
**   - addressing / ident / level for thumbwheel 0 and 1, bad reject     **
**   - READ_DATA lands the correct big-endian sector words in ND RAM     **
**     (including a transfer that spans >1 DMA block, so chunking runs)   **
**   - WRITE_DATA reaches the fake floppy image byte-for-byte            **
**   - the status write-back (CB+6 ready/error, CB+8/9 last addr,        **
**     CB+10/11 words transferred)                                       **
**   - interrupt only when enabled; IDENT returns 021 and clears it;     **
**     a wrong level returns 0                                           **
**   - write-protect + device-clear behaviour                            **
**                                                                       **
** Byte order (verified against Device_IO_BufferReadWord in the nd100x   **
** reference and the C# oracle): the floppy image is BIG-ENDIAN, so ND    **
** word i == (media[2i] << 8) | media[2i+1].                             **
**                                                                       **
** Prints TB_RESULT: PASS/FAIL.                                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_floppy_dma.h"
#include "nd_trace.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        g_checks++;                                                         \
        if (!(cond)) {                                                      \
            printf("  FAIL: %s  (%s:%d)\n", (msg), __FILE__, __LINE__);     \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

#define CHECK_EQ(actual, expected, msg)                                     \
    do {                                                                    \
        g_checks++;                                                         \
        if ((unsigned long)(actual) != (unsigned long)(expected)) {         \
            printf("  FAIL: %s - expected %lu, got %lu  (%s:%d)\n",         \
                   (msg), (unsigned long)(expected),                        \
                   (unsigned long)(actual), __FILE__, __LINE__);            \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

/* --- Fake ND bus: RAM + non-blocking per-word DMA master ---------------- */
/* (Same model as test_dma.c: a word takes DMA_LATENCY polls, so the engine's
 * start/poll handshake is really exercised.) */

#define RAM_WORDS   8192
#define DMA_LATENCY 2

typedef struct
{
    uint16_t ram[RAM_WORDS];

    bool     pending;
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;
    uint32_t bad_from, bad_to;  /* no memory answers here (0, 0 = everywhere it does) */
    unsigned bad_times;         /* so many cycles fail there, 0 = every one */
    unsigned bad_seen;          /* ... and so many have */
    uint16_t bad_data;          /* what the data lines carry when memory does not answer */

    /* interrupt push instrumentation */
    int      irq_calls;
    bool     irq_last_active;
} fake_bus;

static bool fk_dma_start(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    fake_bus *b = (fake_bus *)ctx;
    if (b->pending)
        return false;
    b->pending  = true;
    b->addr     = address;
    b->is_write = is_write;
    b->wdata    = wdata;
    b->latency  = DMA_LATENCY;
    return true;
}

static bool fk_dma_poll(void *ctx, uint16_t *out_rdata, bool *out_err)
{
    fake_bus *b = (fake_bus *)ctx;
    if (!b->pending)
        return false;
    if (--b->latency > 0)
        return false;

    b->pending = false;
    if (out_err)
        *out_err = false;
    if (b->bad_from != 0u && b->addr >= b->bad_from && b->addr <= b->bad_to &&
        (b->bad_times == 0u || b->bad_seen < b->bad_times))
    {
        b->bad_seen++;
        if (out_err)
            *out_err = true;
        if (!b->is_write && out_rdata)
            *out_rdata = b->bad_data;
        return true;
    }

    if (b->is_write)
    {
        if (b->addr < RAM_WORDS)
            b->ram[b->addr] = b->wdata;
    }
    else if (out_rdata)
    {
        *out_rdata = (b->addr < RAM_WORDS) ? b->ram[b->addr] : 0u;
    }
    return true;
}

static bool fk_dma_busy(void *ctx)
{
    return ((fake_bus *)ctx)->pending;
}

static void fk_irq_set(void *ctx, uint16_t level, bool active)
{
    fake_bus *b = (fake_bus *)ctx;
    (void)level;
    b->irq_calls++;
    b->irq_last_active = active;
}

/* The bus side comes in where the disc side lets it (nd_bus_hal.lock). */
static int  g_lock_depth;
static void (*g_bus_hook)(void) = NULL;

static uint32_t fk_lock(void *ctx)
{
    (void)ctx;
    return (uint32_t)g_lock_depth++;
}

static void fk_unlock(void *ctx, uint32_t was)
{
    (void)ctx;
    g_lock_depth = (int)was;
    if (was == 0u && g_bus_hook != NULL)
    {
        g_lock_depth = 1;
        g_bus_hook();
        g_lock_depth = 0;
    }
}

static const nd_bus_hal FAKE_HAL = {
    .irq_set   = fk_irq_set,
    .dma_start = fk_dma_start,
    .dma_poll  = fk_dma_poll,
    .dma_busy  = fk_dma_busy,
    .ticks     = NULL,
    .lock      = fk_lock,
    .unlock    = fk_unlock
};

/* --- Fake floppy image (block backend), from test_storage.c ------------- */

#define MEDIA_BYTES 16384
#define UNITS       2
#define ST_LATENCY  2
static int g_st_latency = ST_LATENCY;   /* a test may have a slow disc */

typedef struct
{
    uint8_t  media[UNITS][MEDIA_BYTES];
    uint8_t *big[UNITS];            /* or a whole diskette */
    uint64_t size[UNITS];
    bool     read_only[UNITS];
    bool     attached[UNITS];

    bool     pending;
    int      latency;
    nd_storage_request at_start;    /* as LOKI's: the request is copied at start() */
} fake_store;

static bool fs_start(void *ctx, nd_storage_request *req)
{
    fake_store *s = (fake_store *)ctx;
    if (s->pending)
        return false;
    s->pending = true;
    s->at_start = *req;
    s->latency = g_st_latency;
    return true;
}

static bool fs_poll(void *ctx, nd_storage_request *out)
{
    fake_store *s = (fake_store *)ctx;
    nd_storage_request *req = &s->at_start;
    if (!s->pending)
        return false;
    if (--s->latency > 0)
        return false;

    s->pending = false;

    if (req->unit >= UNITS || !s->attached[req->unit])
    {
        out->error  = true;
        out->result = -1;
        return true;
    }

    uint8_t *m = (s->big[req->unit] != NULL) ? s->big[req->unit] : s->media[req->unit];
    uint64_t sz = s->size[req->unit];

    switch (req->op)
    {
    case ND_STORAGE_READ_BLOCK:
        if (req->position + req->byte_count > sz)
        {
            req->error = true;
            req->result = 0;
            break;
        }
        memcpy(req->buffer, m + req->position, req->byte_count);
        req->result = (int32_t)req->byte_count;
        break;

    case ND_STORAGE_WRITE_BLOCK:
        if (s->read_only[req->unit])
        {
            req->error = true;
            req->result = 0;
            break;
        }
        if (req->position + req->byte_count > sz)
        {
            req->error = true;
            req->result = 0;
            break;
        }
        memcpy(m + req->position, req->buffer, req->byte_count);
        req->result = (int32_t)req->byte_count;
        break;
    }
    out->error  = req->error;
    out->result = req->result;
    return true;
}

static bool fs_busy(void *ctx)
{
    return ((fake_store *)ctx)->pending;
}

static bool fs_info(void *ctx, uint8_t unit, uint64_t *sz, bool *ro, bool *att)
{
    fake_store *s = (fake_store *)ctx;
    if (unit >= UNITS)
        return false;
    if (sz)  *sz  = s->size[unit];
    if (ro)  *ro  = s->read_only[unit];
    if (att) *att = s->attached[unit];
    return true;
}

static void fake_store_reset(fake_store *s)
{
    memset(s, 0, sizeof(*s));
    for (int u = 0; u < UNITS; u++)
    {
        s->size[u]     = MEDIA_BYTES;
        s->attached[u] = true;
    }
}

/* --- Test harness scaffolding ------------------------------------------ */

/* Everything a running test needs, wired together. */
typedef struct
{
    fake_bus          bus;
    fake_store        store;
    nd_storage_dev    sdev;
    nd_dma_engine     eng;
    nd_storage_queue  queue;
    nd_floppy_dma     flp;
    nd_device        *dev;
} rig;

static const uint32_t FBASE = 01560; /* thumbwheel 0 base (octal) */

/* Register offsets. */
enum { R_READDATA = 0, R_STATUS1 = 2, R_CONTROL = 3, R_STATUS2 = 4,
       R_PTR_HI = 5, R_PTR_LO = 7 };

/* Control-word bits (as octal masks). */
#define CW_INT_ENABLE 0002 /* bit 1 */
#define CW_AUTOLOAD   0004 /* bit 2 */
#define CW_TEST       0010 /* bit 3 */
#define CW_DEV_CLEAR  0020 /* bit 4 */
#define CW_STREAMER   0040 /* bit 5 */
#define CW_EXECUTE    0400 /* bit 8 */

static void rig_init(rig *r, uint8_t thumbwheel)
{
    /* The caller's memory may hold anything before init: no field may count on
     * being zero (the request structs' queue marks once did). */
    memset(&r->flp, 0xA5, sizeof(r->flp));
    memset(&r->bus, 0, sizeof(r->bus));
    fake_store_reset(&r->store);

    r->sdev.start = fs_start;
    r->sdev.poll  = fs_poll;
    r->sdev.busy  = fs_busy;
    r->sdev.info  = fs_info;
    r->sdev.ctx   = &r->store;

    nd_dma_engine_init(&r->eng, &FAKE_HAL, &r->bus);
    nd_storage_queue_init(&r->queue, &r->sdev);

    nd_floppy_dma_init(&r->flp, thumbwheel, &FAKE_HAL, &r->bus, &r->eng, &r->queue);
    r->dev = nd_floppy_dma_device(&r->flp);
}

/* Tick {device, engine, storage} until the phase machine is idle. */
static void rig_run(rig *r)
{
    int guard = 0;
    while ((!nd_floppy_dma_idle(&r->flp) ||
            !nd_dma_engine_idle(&r->eng) ||
            !nd_storage_queue_idle(&r->queue)) &&
           guard < 2000000)
    {
        r->dev->vt->tick(r->dev);
        nd_dma_engine_tick(&r->eng);
        nd_storage_queue_tick(&r->queue);
        guard++;
    }
}

/* Write a 16-bit word to an absolute IOX register. */
static void wreg(rig *r, uint32_t off, uint16_t val)
{
    r->dev->vt->write(r->dev, FBASE + off, val);
}

static uint16_t rreg(rig *r, uint32_t off)
{
    return r->dev->vt->read(r->dev, FBASE + off);
}

/* Build a command block in ND RAM at cb_addr. Word-count mode. */
static void put_command_block(rig *r, uint32_t cb_addr, uint16_t func,
                              uint8_t unit, uint16_t format, uint16_t disk_addr,
                              uint32_t mem_addr, uint32_t word_count)
{
    uint16_t command_word = (uint16_t)((func & 0x3Fu) |
                                       ((unit & 0x3u) << 6) |
                                       ((format & 0x3u) << 8));
    r->bus.ram[cb_addr + 0] = command_word;
    r->bus.ram[cb_addr + 1] = disk_addr;
    r->bus.ram[cb_addr + 2] = (uint16_t)((mem_addr >> 16) & 0xFFu);
    r->bus.ram[cb_addr + 3] = (uint16_t)(mem_addr & 0xFFFFu);
    /* bit 15 = 1 => word-count mode; low byte = word-count bits 16-23 (0). */
    r->bus.ram[cb_addr + 4] = (uint16_t)(0x8000u | ((word_count >> 16) & 0xFFu));
    r->bus.ram[cb_addr + 5] = (uint16_t)(word_count & 0xFFFFu);
    r->bus.ram[cb_addr + 6] = 0;  /* status area - controller overwrites */
    r->bus.ram[cb_addr + 7] = 0;
}

/* Program the pointer + GO for a command block at cb_addr. */
static void program_go(rig *r, uint32_t cb_addr, uint16_t control)
{
    wreg(r, R_PTR_HI, (uint16_t)((cb_addr >> 16) & 0xFFFFu));
    wreg(r, R_PTR_LO, (uint16_t)(cb_addr & 0xFFFFu));
    wreg(r, R_CONTROL, (uint16_t)(control | CW_EXECUTE));
}

/* Predictable data word for sector position index i. */
static uint16_t wpat(uint32_t i) { return (uint16_t)(0x1234u + i * 7u); }

/* --- Tests ------------------------------------------------------------- */

static void test_addressing(void)
{
    nd_floppy_dma f0, f1, fx;
    fake_bus bus; fake_store store; nd_storage_dev sdev;
    nd_dma_engine eng; nd_storage_queue q;

    printf("test_addressing\n");
    memset(&bus, 0, sizeof(bus));
    fake_store_reset(&store);
    sdev.start = fs_start; sdev.poll = fs_poll; sdev.busy = fs_busy; sdev.info = fs_info; sdev.ctx = &store;
    nd_dma_engine_init(&eng, &FAKE_HAL, &bus);
    nd_storage_queue_init(&q, &sdev);

    CHECK(nd_floppy_dma_init(&f0, 0, &FAKE_HAL, &bus, &eng, &q), "init thumbwheel 0");
    nd_device *d0 = nd_floppy_dma_device(&f0);
    CHECK_EQ(d0->start_address, 01560, "tw0 start 01560");
    CHECK_EQ(d0->end_address,   01567, "tw0 end 01567");
    CHECK_EQ(d0->ident_code,    021,   "tw0 ident 021");
    CHECK_EQ(d0->int_level,     11,    "tw0 level 11");
    CHECK(nd_device_claims(d0, 01565), "tw0 claims 01565");

    CHECK(nd_floppy_dma_init(&f1, 1, &FAKE_HAL, &bus, &eng, &q), "init thumbwheel 1");
    nd_device *d1 = nd_floppy_dma_device(&f1);
    CHECK_EQ(d1->start_address, 01570, "tw1 start 01570");
    CHECK_EQ(d1->end_address,   01577, "tw1 end 01577");
    CHECK_EQ(d1->ident_code,    022,   "tw1 ident 022");

    /* Invalid thumbwheel rejected. */
    CHECK(!nd_floppy_dma_init(&fx, 2, &FAKE_HAL, &bus, &eng, &q), "reject thumbwheel 2");
    /* NULL engine / store rejected. */
    CHECK(!nd_floppy_dma_init(&fx, 0, &FAKE_HAL, &bus, NULL, &q), "reject NULL dma");
    CHECK(!nd_floppy_dma_init(&fx, 0, &FAKE_HAL, &bus, &eng, NULL), "reject NULL store");

    /* What the card's program leaves in it when it starts (ROM 003FH-0045H). */
    CHECK_EQ(d0->vt->read(d0, 01560 + R_READDATA), 0x0008u, "read-data after the start");
}

static void test_read_data(void)
{
    static rig r;
    const uint32_t CB   = 100;
    const uint32_t MEM  = 2000;
    const uint32_t WC   = 1500;         /* spans >1 DMA block (1024) -> chunking */
    const uint8_t  UNIT = 1;
    const uint16_t DISK = 0;            /* position 0 in media                    */
    const uint32_t POS  = 0;

    printf("test_read_data\n");
    rig_init(&r, 0);

    /* Lay a known big-endian pattern into the floppy image. */
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(i);
        r.store.media[UNIT][POS + 2u * i]      = (uint8_t)(w >> 8);
        r.store.media[UNIT][POS + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    put_command_block(&r, CB, FLOPPY_FUNC_READ_DATA, UNIT, 0, DISK, MEM, WC);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);

    /* Every word landed in ND RAM, big-endian, word for word. */
    int mism = 0;
    for (uint32_t i = 0; i < WC; i++)
        if (r.bus.ram[MEM + i] != wpat(i)) mism++;
    CHECK_EQ(mism, 0, "READ_DATA words in ND RAM match the floppy image");

    /* Status write-back. */
    uint16_t st1 = r.bus.ram[CB + 6];
    CHECK(st1 & (1u << 3), "status1 ready-for-transfer set");
    CHECK(!(st1 & (1u << 4)), "status1 inclusive-or clear (no error)");
    CHECK_EQ((st1 >> 9) & 0x3Fu, 0, "status1 error code 0");
    CHECK_EQ(r.bus.ram[CB + 7] >> 8, UNIT, "status2 reports selected unit");
    /* Last mem address = start + words. */
    CHECK_EQ(r.bus.ram[CB + 9], (MEM + WC) & 0xFFFF, "CB+9 last mem addr lo");
    CHECK_EQ(r.bus.ram[CB + 8], ((MEM + WC) >> 16) & 0xFF, "CB+8 last mem addr hi");
    /* Words NOT transferred; above them the options of the command stay. */
    CHECK_EQ(r.bus.ram[CB + 11], 0, "CB+11 remaining words lo");
    CHECK_EQ(r.bus.ram[CB + 10], 0x8000, "CB+10 remaining words hi");

    /* Interrupt raised (enabled), IDENT returns 021 and drops it. */
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "interrupt pending on level 11");
    CHECK(r.bus.irq_last_active, "HAL told to assert the line");
    CHECK_EQ(r.dev->vt->ident(r.dev, 11), 021, "IDENT returns 021 (octal)");
    CHECK_EQ(r.dev->interrupt_bits, 0, "interrupt cleared after IDENT");

    /* Hardware status word: dual-density bit 15 always set, streamer
     * interface bit 14 always set (3106/3112), ready set. */
    uint16_t hw = rreg(&r, R_STATUS1);
    CHECK(hw & (1u << 15), "hardware status bit15 dual-density set");
    CHECK(hw & (1u << 14), "hardware status bit14 streamer interface set");
    CHECK(hw & (1u << 3),  "hardware status ready set");
    CHECK_EQ(rreg(&r, R_STATUS2), hw, "+4 returns same hardware status as +2");
}

/* The order at the end of a command. The 3112's own firmware "DMAs the status
 * block back, sets RFT" (NDInsight FloppyDMA/07-firmware-internals.md 7.4): a
 * program that polls bit 3 and then reads the status block in memory must find
 * it there, whichever moment its poll comes. */
static void test_ready_after_status_block(void)
{
    static rig r;
    const uint32_t CB = 100;
    uint16_t st = 0, st1, last;
    int n;

    printf("test_ready_after_status_block\n");
    rig_init(&r, 0);
    put_command_block(&r, CB, FLOPPY_FUNC_READ_DATA, 1, 0, 0, 2000, 16);
    r.bus.ram[CB + 11] = 0xFFFFu;                 /* the last word of the block */
    program_go(&r, CB, CW_INT_ENABLE);
    for (n = 0; n < 100000; n++)
    {
        st = rreg(&r, 2);
        if (st & (1u << 3))
            break;
        CHECK(st & (1u << 2), "not ready yet: device active");
        r.dev->vt->tick(r.dev);
        nd_dma_engine_tick(&r.eng);
        nd_storage_queue_tick(&r.queue);
    }
    st1  = r.bus.ram[CB + 6];                     /* what a program finds at that moment */
    last = r.bus.ram[CB + 11];
    CHECK(st & (1u << 3), "the command ends");
    CHECK(!(st & (1u << 2)), "ready: no longer active");
    CHECK(st1 & (1u << 3), "ready seen: status word 1 is in memory");
    CHECK_EQ(last, 0, "ready seen: the last word of the status block is in memory");
}

static void test_write_data(void)
{
    static rig r;
    const uint32_t CB   = 50;
    const uint32_t MEM  = 3000;
    const uint32_t WC   = 500;
    const uint8_t  UNIT = 0;
    const uint16_t DISK = 2;            /* format 0 => position 2*512 = 1024      */
    const uint32_t POS  = 2u * 512u;

    printf("test_write_data\n");
    rig_init(&r, 0);

    /* Fill ND RAM with the words the controller must push to the image. */
    for (uint32_t i = 0; i < WC; i++)
        r.bus.ram[MEM + i] = wpat(1000u + i);

    put_command_block(&r, CB, FLOPPY_FUNC_WRITE_DATA, UNIT, 0, DISK, MEM, WC);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);

    /* Media holds each word big-endian at POS. */
    int mism = 0;
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(1000u + i);
        if (r.store.media[UNIT][POS + 2u * i]      != (uint8_t)(w >> 8))  mism++;
        if (r.store.media[UNIT][POS + 2u * i + 1u] != (uint8_t)(w & 0xFF)) mism++;
    }
    CHECK_EQ(mism, 0, "WRITE_DATA reached the floppy image big-endian");

    uint16_t st1 = r.bus.ram[CB + 6];
    CHECK(st1 & (1u << 3), "status1 ready after write");
    CHECK_EQ((st1 >> 9) & 0x3Fu, 0, "status1 no error after write");
    CHECK_EQ(r.bus.ram[CB + 11], 0, "CB+11 no words remain");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "interrupt raised after write");
}

static void test_write_protected(void)
{
    static rig r;
    const uint32_t CB = 60, MEM = 4000, WC = 100;
    const uint8_t UNIT = 0;

    printf("test_write_protected\n");
    rig_init(&r, 0);
    r.store.read_only[UNIT] = true;

    for (uint32_t i = 0; i < WC; i++)
        r.bus.ram[MEM + i] = 0xAAAA;
    /* Poison media so we can prove nothing was written. */
    memset(r.store.media[UNIT], 0x5A, 512);

    put_command_block(&r, CB, FLOPPY_FUNC_WRITE_DATA, UNIT, 0, 0, MEM, WC);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);

    uint16_t st1 = r.bus.ram[CB + 6];
    CHECK_EQ((st1 >> 9) & 0x3Fu, 14, "error code 14 (oct 16 write-protected)");
    CHECK(st1 & (1u << 4), "inclusive-or error bit set");
    CHECK(st1 & (1u << 3), "ready set even on error");
    /* Media untouched (still poison). */
    int changed = 0;
    for (int i = 0; i < 512; i++)
        if (r.store.media[UNIT][i] != 0x5A) changed++;
    CHECK_EQ(changed, 0, "no bytes written to a protected disk");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "interrupt raised on error completion");
}

static void test_drive_not_attached(void)
{
    static rig r;
    const uint32_t CB = 70, MEM = 5000, WC = 64;
    const uint8_t UNIT = 1;

    printf("test_drive_not_attached\n");
    rig_init(&r, 0);
    r.store.attached[UNIT] = false;    /* pull the diskette / drive */

    put_command_block(&r, CB, FLOPPY_FUNC_READ_DATA, UNIT, 0, 0, MEM, WC);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);

    uint16_t st1 = r.bus.ram[CB + 6];
    CHECK_EQ((st1 >> 9) & 0x3Fu, 16, "error code 16 (oct 20 drive not ready)");
    CHECK(st1 & (1u << 4), "inclusive-or error bit set");
    CHECK(st1 & (1u << 3), "ready set");
}

static void test_illegal_command_completes(void)
{
    static rig r;
    const uint32_t CB = 80, MEM = 6000, WC = 32;

    printf("test_illegal_command_completes\n");
    rig_init(&r, 0);

    /* Identify is in the manual but not in the card's ROM. It must still
     * complete: ready + interrupt, no data movement, error 43 (octal). */
    put_command_block(&r, CB, FLOPPY_FUNC_IDENTIFY, 0, 0, 0, MEM, WC);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);

    uint16_t st1 = r.bus.ram[CB + 6];
    CHECK(st1 & (1u << 3), "illegal command sets ready-for-transfer");
    CHECK_EQ((st1 >> 9) & 0x3Fu, 043, "illegal command");
    CHECK_EQ(r.bus.ram[CB + 11], WC, "illegal command: all words remain");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "illegal command raises interrupt");
}

static void test_read_format(void)
{
    static rig r;
    const uint32_t CB = 120, MEM = 7000;
    const uint8_t  UNIT = 0;

    printf("test_read_format\n");

    /* --- 1024 B/sector diskette (>= 1261568 bytes, e.g. FLOPPY1.IMG): status2
     * must report bits 0-1 = 11 (1024), bit 2 double-sided, bit 3 double-
     * density. This is the case that fixes TPE's "OUTSIDE DEVICE LIMITS": the
     * guest reads status2 to learn the geometry. READ_FORMAT reads NO media, so
     * we only bump the reported SIZE (the media array stays tiny). --- */
    rig_init(&r, 0);
    r.store.size[UNIT] = 1261568;

    put_command_block(&r, CB, FLOPPY_FUNC_READ_FORMAT, UNIT, 0, 0, MEM, 0);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);

    uint16_t st2 = r.bus.ram[CB + 7];
    CHECK_EQ(st2 & 0x3u, 0x3u,  "READ_FORMAT 1024: bytes/sector bits = 11");
    CHECK(st2 & (1u << 2),      "READ_FORMAT 1024: double-sided bit set");
    CHECK(st2 & (1u << 3),      "READ_FORMAT 1024: double-density bit set");
    CHECK_EQ(st2 >> 8, UNIT,    "READ_FORMAT: unit reported in bits 8-9");

    uint16_t st1 = r.bus.ram[CB + 6];
    CHECK(st1 & (1u << 3),          "READ_FORMAT sets ready-for-transfer");
    CHECK_EQ((st1 >> 9) & 0x3Fu, 0, "READ_FORMAT completes with no error");
    CHECK_EQ(r.bus.ram[CB + 11], 0, "READ_FORMAT moves 0 words");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "READ_FORMAT raises interrupt");

    /* --- 8" 512 B/sector diskette (315392 bytes): status2 format bits clear. --- */
    rig_init(&r, 0);
    r.store.size[UNIT] = 315392;
    put_command_block(&r, CB, FLOPPY_FUNC_READ_FORMAT, UNIT, 0, 0, MEM, 0);
    program_go(&r, CB, CW_INT_ENABLE);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[CB + 7] & 0xFu, 0x0u, "READ_FORMAT 512: format bits 0-3 clear");
}

static void test_no_interrupt_when_disabled(void)
{
    static rig r;
    const uint32_t CB = 90, MEM = 6500, WC = 100;
    const uint8_t UNIT = 0;

    printf("test_no_interrupt_when_disabled\n");
    rig_init(&r, 0);
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(i);
        r.store.media[UNIT][2u * i]      = (uint8_t)(w >> 8);
        r.store.media[UNIT][2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    put_command_block(&r, CB, FLOPPY_FUNC_READ_DATA, UNIT, 0, 0, MEM, WC);
    program_go(&r, CB, 0 /* no interrupt enable */);
    rig_run(&r);

    /* Data still transferred, but no interrupt asserted. */
    CHECK_EQ(r.bus.ram[MEM], wpat(0), "data transferred without interrupt enable");
    CHECK_EQ(r.dev->interrupt_bits, 0, "no interrupt when disabled");
    CHECK_EQ(r.dev->vt->ident(r.dev, 11), 0, "IDENT does not answer with no pending int");
    /* Wrong level answers 0 too (after we force a pending interrupt below). */
    program_go(&r, CB, CW_INT_ENABLE);   /* re-run with interrupt enabled */
    rig_run(&r);
    CHECK_EQ(r.dev->vt->ident(r.dev, 12), 0, "IDENT on wrong level returns 0");
    CHECK_EQ(r.dev->vt->ident(r.dev, 11), 021, "IDENT on level 11 returns 021");
}

static void test_device_clear(void)
{
    static rig r;
    printf("test_device_clear\n");
    rig_init(&r, 0);

    /* Device clear presets ready-for-transfer and deselects the drive. With
     * interrupt disabled it must NOT raise an interrupt. */
    wreg(&r, R_CONTROL, CW_DEV_CLEAR);
    CHECK_EQ(r.dev->interrupt_bits, 0, "device clear alone raises no interrupt");
    uint16_t hw = rreg(&r, R_STATUS1);
    CHECK(hw & (1u << 3), "device clear sets ready-for-transfer");
    CHECK_EQ(r.flp.selected_drive, -1, "device clear deselects the drive");

    /* With interrupt enable + device clear, ready is preset => interrupt. */
    wreg(&r, R_CONTROL, CW_INT_ENABLE | CW_DEV_CLEAR);
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "int-enable + device clear raises interrupt");
}

/* ======================================================================= **
** AUTOLOAD (`1560&`) - the PIO byte server                                **
**                                                                        **
** These tests drive the EXACT sequence the ND-120 microcode executes, as  **
** read from nd-120/Code/Microcode/nd-120-delilah-K.uc. See                **
** docs/floppy-autoload-microcode-contract.md.                             **
**                                                                        **
**   per stream word:  write +3 = 004005 (DVACT)                          **
**                     poll  +2 until bit 3 (RFT, mask 010) is SET (INCH)  **
**                     read  +0, mask with STS                            **
**                                                                        **
** No DMA, no command block, no pointer registers are involved at all.     **
** ======================================================================= */

/* The activate word the microcode really writes (DVACT :6291). NOT "bit 2
 * alone" - bits 0, 2 and 11 are all set. Our decode must tolerate that. */
#define CW_DVACT      0004005

/* Status bit the microcode polls (INCH :6262) - bit 3, NOT bit 2. */
#define ST_RFT_MASK   0010

/* One microcode iteration: activate, poll to ready, read the word.
 * @param sts  the mask the microcode applies (0177 in the leader, 0377 after
 *             '!') - passing it through proves only the LOW byte matters.
 * @return the masked stream byte, or -1 if RFT never set (= the CPU would
 *         have HUNG here: there is no timeout in the microcode). */
static int boot_get_byte(rig *r, uint16_t sts)
{
    int guard = 0;

    wreg(r, R_CONTROL, CW_DVACT);

    while ((rreg(r, R_STATUS1) & ST_RFT_MASK) == 0 && guard < 100000)
    {
        /* The CPU is spinning on +2; meanwhile the card's media access runs. */
        r->dev->vt->tick(r->dev);
        nd_dma_engine_tick(&r->eng);
        nd_storage_queue_tick(&r->queue);
        guard++;
    }

    if ((rreg(r, R_STATUS1) & ST_RFT_MASK) == 0)
        return -1;                       /* would hang the real machine */

    return (int)(rreg(r, R_READDATA) & sts);
}

/* Lay a BPUN stream into the media the way a real diskette holds it: ONE
 * stream byte per 16-bit BIG-ENDIAN word, high byte 0. (Byte-verified on both
 * of Ronny's real diskettes.) */
static void put_boot_stream(rig *r, uint8_t unit, const uint8_t *stream, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
    {
        r->store.media[unit][2u * i]      = 0x00u;              /* high byte */
        r->store.media[unit][2u * i + 1u] = stream[i];           /* low byte  */
    }
}

static void test_autoload_byte_server(void)
{
    static rig r;
    /* The real leader from Ronny's diskettes, then a tiny binary body:
     * load address 0, word count 2, two data words, checksum, action byte 0. */
    static const uint8_t STREAM[] = {
        '0', '/', '2', '\r', '\n', '2', '!',   /* leader: "0/2\r\n2!"        */
        0x00, 0x00,                            /* load address 0 (BE)        */
        0x00, 0x02,                            /* word count 2               */
        0x12, 0x34, 0x56, 0x78,                /* two data words             */
        0x68, 0xAC,                            /* checksum (16-bit ADD)      */
        0x00                                   /* action byte 0 => autostart */
    };
    const uint32_t N = (uint32_t)sizeof(STREAM);

    printf("test_autoload_byte_server\n");
    rig_init(&r, 0);
    put_boot_stream(&r, 0, STREAM, N);

    /* Every byte comes back, in order, through the real microcode handshake. */
    for (uint32_t i = 0; i < N; i++)
    {
        /* 7-bit mask in the leader, 8-bit after '!' - exactly like STS. */
        uint16_t sts = (i < 7u) ? 0177u : 0377u;
        int b = boot_get_byte(&r, sts);
        CHECK(b >= 0, "autoload: RFT set (CPU would hang otherwise)");
        CHECK_EQ((unsigned)b, STREAM[i], "autoload: stream byte in order");
    }

    /* The card served the stream without ever being given a command block or
     * a pointer register - the whole point of the PIO path. */
    CHECK_EQ(r.flp.cb_addr, 0, "autoload uses no command block");
    CHECK(r.flp.boot_active, "still in boot mode after the stream");
}

static void test_autoload_no_ready_before_activate(void)
{
    static rig r;
    static const uint8_t STREAM[] = { 'A', 'B' };

    printf("test_autoload_no_ready_before_activate\n");
    rig_init(&r, 0);
    put_boot_stream(&r, 0, STREAM, 2);

    /* Master clear leaves RFT clear: an un-activated card must not claim to
     * have data, or the microcode would read garbage as the first byte. */
    CHECK_EQ(rreg(&r, R_STATUS1) & ST_RFT_MASK, 0, "not ready before activate");

    CHECK_EQ(boot_get_byte(&r, 0377), 'A', "first byte after first activate");

    /* Reading +0 must DROP ready: one activate serves exactly one word. If it
     * stayed set the microcode would re-read the same byte forever. */
    CHECK_EQ(rreg(&r, R_STATUS1) & ST_RFT_MASK, 0, "read clears ready");

    CHECK_EQ(boot_get_byte(&r, 0377), 'B', "second byte after second activate");
}

static void test_autoload_spans_chunks(void)
{
    static rig r;
    static uint8_t stream[FLOPPY_BOOT_CHUNK_WORDS + 8u];
    uint32_t i;

    printf("test_autoload_spans_chunks\n");
    rig_init(&r, 0);

    /* A stream longer than one 512-word chunk, so the refill path runs and the
     * boundary is crossed with no lost or duplicated byte. */
    for (i = 0; i < sizeof(stream); i++)
        stream[i] = (uint8_t)(i * 3u + 1u);
    put_boot_stream(&r, 0, stream, (uint32_t)sizeof(stream));

    for (i = 0; i < sizeof(stream); i++)
    {
        int b = boot_get_byte(&r, 0377);
        if (b != (int)stream[i])
        {
            CHECK_EQ((unsigned)b, stream[i], "autoload: byte across chunk refill");
            break;      /* one failure message is enough */
        }
    }
    CHECK_EQ(i, sizeof(stream), "autoload: whole multi-chunk stream served");
}

static void test_autoload_no_media(void)
{
    static rig r;
    printf("test_autoload_no_media\n");
    rig_init(&r, 0);
    r.store.attached[0] = false;

    /* No diskette: the ONE failure the card can detect up front. It must still
     * release the poll (set RFT) - a card that stays not-ready hangs the CPU
     * with no message at all. */
    wreg(&r, R_CONTROL, CW_DVACT);
    CHECK(rreg(&r, R_STATUS1) & ST_RFT_MASK, "no-media autoload still sets ready");
    CHECK(!r.flp.boot_active, "no-media autoload leaves boot mode");
    CHECK_EQ(r.flp.error_code, FLOPPY_ERR_NO_BOOTSTRAP, "no-media => error 50 oct");
    CHECK(rreg(&r, R_STATUS1) & (1u << 7), "no-media sets hard error");
}

static void test_autoload_device_clear_exits(void)
{
    static rig r;
    static const uint8_t STREAM[] = { 'X', 'Y' };

    printf("test_autoload_device_clear_exits\n");
    rig_init(&r, 0);
    put_boot_stream(&r, 0, STREAM, 2);

    CHECK_EQ(boot_get_byte(&r, 0377), 'X', "byte served before device clear");
    CHECK(r.flp.boot_active, "in boot mode");

    /* Device clear ends the boot mode (how a driver takes the card over after
     * the bootstrap has run). +0 goes back to its ordinary reading. */
    wreg(&r, R_CONTROL, CW_DEV_CLEAR);
    CHECK(!r.flp.boot_active, "device clear exits boot mode");
    CHECK_EQ(rreg(&r, R_READDATA), 0x0008u, "read data as after the start of the card");
}

/* --- the trace seam ----------------------------------------------------- *
 * Proves a consumer really can observe a run. This is not decoration: the
 * Verilator gate and the Pico both watch a run ONLY through these records, so
 * a missing/mis-ordered record is a real defect. Recording them in a test also
 * makes them machine-checkable facts rather than log prose. */

#define TRACE_CAP 4096

typedef struct { uint16_t evt; uint32_t a, b, c; } trace_rec;

static trace_rec g_trace[TRACE_CAP];
static uint32_t  g_trace_n;

static void capture_trace(void *ctx, uint16_t evt, uint32_t a, uint32_t b, uint32_t c)
{
    (void)ctx;
    if (g_trace_n < TRACE_CAP)
    {
        g_trace[g_trace_n].evt = evt;
        g_trace[g_trace_n].a   = a;
        g_trace[g_trace_n].b   = b;
        g_trace[g_trace_n].c   = c;
        g_trace_n++;
    }
}

/* How many records of this event id were emitted. */
static uint32_t trace_count(uint16_t evt)
{
    uint32_t n = 0;
    for (uint32_t i = 0; i < g_trace_n; i++)
        if (g_trace[i].evt == evt)
            n++;
    return n;
}

/* The first record of this event id, or NULL. */
static const trace_rec *trace_first(uint16_t evt)
{
    for (uint32_t i = 0; i < g_trace_n; i++)
        if (g_trace[i].evt == evt)
            return &g_trace[i];
    return NULL;
}

static void test_trace_seam(void)
{
    static rig r;
    static const uint8_t STREAM[] = { '0', '/', '2', '\r', '\n', '2', '!' };
    static nd_bus_hal TRACING_HAL;   /* FAKE_HAL + a trace sink */
    const trace_rec *rec;

    printf("test_trace_seam\n");

    TRACING_HAL       = FAKE_HAL;
    TRACING_HAL.trace = capture_trace;

    g_trace_n = 0;
    rig_init(&r, 0);
    /* Re-init with the tracing HAL (rig_init installs the plain FAKE_HAL). */
    nd_floppy_dma_init(&r.flp, 0, &TRACING_HAL, &r.bus, &r.eng, &r.queue);
    r.dev = nd_floppy_dma_device(&r.flp);
    put_boot_stream(&r, 0, STREAM, (uint32_t)sizeof(STREAM));

    for (uint32_t i = 0; i < sizeof(STREAM); i++)
        (void)boot_get_byte(&r, 0377);

    CHECK(g_trace_n > 0, "trace: records were emitted");

    /* Entering boot mode happens EXACTLY once, however many activates arrive. */
    CHECK_EQ(trace_count(ND_TRACE_FLP_BOOT_ENTER), 1, "trace: one BOOT-ENTER");

    /* One activate per stream byte. */
    CHECK_EQ(trace_count(ND_TRACE_FLP_BOOT_ACTIVATE), sizeof(STREAM),
             "trace: one BOOT-ACTIVATE per byte");

    /* The whole 7-byte leader came out of a SINGLE media refill - proof the
     * card is not re-reading the diskette per byte. */
    CHECK_EQ(trace_count(ND_TRACE_FLP_BOOT_REFILL), 1, "trace: one media refill");

    /* One word served per byte, and the first one is the leader's '0'. */
    CHECK_EQ(trace_count(ND_TRACE_FLP_BOOT_WORD), sizeof(STREAM),
             "trace: one BOOT-WORD per byte");
    rec = trace_first(ND_TRACE_FLP_BOOT_WORD);
    CHECK(rec != NULL, "trace: a BOOT-WORD record exists");
    if (rec != NULL)
    {
        CHECK_EQ(rec->a, 0, "trace: first word is stream index 0");
        CHECK_EQ(rec->b, '0', "trace: first word is the leader's '0'");
    }

    /* The IOX surface is traced too: the activate write is visible with the
     * real microcode control word, so a captured log can be read directly
     * against docs/floppy-autoload-microcode-contract.md. */
    rec = trace_first(ND_TRACE_FLP_CONTROL);
    CHECK(rec != NULL, "trace: a control-word record exists");
    if (rec != NULL)
        CHECK_EQ(rec->a, CW_DVACT, "trace: control word is 004005 (DVACT)");

    CHECK(trace_count(ND_TRACE_IOX_WRITE) > 0, "trace: IOX writes recorded");
    CHECK(trace_count(ND_TRACE_IOX_READ) > 0, "trace: IOX reads recorded");

    /* No failure anywhere in a healthy run. */
    CHECK_EQ(trace_count(ND_TRACE_FLP_BOOT_FAIL), 0, "trace: no BOOT-FAIL");

    /* Names exist for everything we emitted (the consumer formats with these). */
    for (uint32_t i = 0; i < g_trace_n; i++)
        if (nd_trace_event_name(g_trace[i].evt)[0] == '?')
        {
            CHECK(0, "trace: every emitted event has a name");
            break;
        }
    g_checks++;   /* the loop above is one assertion */
}

/* A status read at every place where the bus side can come in, from the GO to the
 * end: ready must not show before the status block is in ND memory. */
static rig     *g_brk;
static unsigned g_brk_reads, g_brk_bad, g_brk_at, g_brk_seen;

static void read_status_hook(void)
{
    const uint16_t st = rreg(g_brk, R_STATUS1);

    g_brk_reads++;
    if ((st & 010u) != 0u && g_brk->bus.ram[100 + 6] == 0u)
        g_brk_bad++;
    if (((st >> 2) & 1u) == ((st >> 3) & 1u))       /* active or ready, never both or none */
        g_brk_bad++;
}

/* Autoload: at one place the CPU clears the card and starts autoload again. */
static void boot_again_hook(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    wreg(g_brk, R_CONTROL, CW_DEV_CLEAR);
    wreg(g_brk, R_CONTROL, CW_AUTOLOAD);
}

/* ... or clears it and gives an ordinary command. */
static void boot_then_go_hook(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    wreg(g_brk, R_CONTROL, CW_DEV_CLEAR);
    program_go(g_brk, 100, CW_INT_ENABLE);
}

static void test_bus_side_in_between(void)
{
    static rig r;
    unsigned i, places = 0;

    printf("test_bus_side_in_between\n");
    rig_init(&r, 0);
    put_command_block(&r, 100, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 2000, 1500);
    program_go(&r, 100, CW_INT_ENABLE);
    g_brk = &r; g_brk_reads = 0; g_brk_bad = 0;
    g_bus_hook = read_status_hook;
    rig_run(&r);
    g_bus_hook = NULL;
    CHECK(g_brk_reads > 1000u, "status was read all the way");
    CHECK_EQ(g_brk_bad, 0, "busy until the status block is in memory, then ready");

    for (g_brk_at = 0; ; g_brk_at++)
    {
        unsigned wrong = 0;

        rig_init(&r, 0);
        for (i = 0; i < 2048u; i++)
            r.store.media[0][i] = (uint8_t)(i * 5u + 1u);
        wreg(&r, R_CONTROL, CW_AUTOLOAD);
        g_brk_seen = 0;
        g_bus_hook = boot_again_hook;
        rig_run(&r);
        g_bus_hook = NULL;
        if (g_brk_seen <= g_brk_at)
            break;
        places++;
        for (i = 0; i < 600u; i++)                  /* over the end of a chunk */
        {
            if (!(rreg(&r, R_STATUS1) & 010u) ||
                rreg(&r, R_READDATA) != (uint16_t)(((uint8_t)(2u * i * 5u + 1u) << 8) |
                                                   (uint8_t)((2u * i + 1u) * 5u + 1u)))
                wrong++;
            wreg(&r, R_CONTROL, CW_AUTOLOAD);
            rig_run(&r);
        }
        CHECK_EQ(wrong, 0, "autoload started again gives the stream from its start");
    }
    g_st_latency = 500;     /* the old read is still under way when the command wants its own */
    for (g_brk_at = 0; ; g_brk_at++)
    {
        unsigned wrong = 0;

        rig_init(&r, 0);
        for (i = 0; i < 2048u; i++)
            r.store.media[0][i] = (uint8_t)(i * 5u + (i >> 9) + 1u);
        put_command_block(&r, 100, FLOPPY_FUNC_READ_DATA, 0, 0, 1, 2000, 512);  /* from byte 512 */
        wreg(&r, R_CONTROL, CW_AUTOLOAD);
        g_brk_seen = 0;
        g_bus_hook = boot_then_go_hook;
        rig_run(&r);
        g_bus_hook = NULL;
        if (g_brk_seen <= g_brk_at)
            break;
        places++;
        for (i = 0; i < 512u; i++)
            if (r.bus.ram[2000u + i] != (uint16_t)(((uint8_t)((512u + 2u * i) * 5u + ((512u + 2u * i) >> 9) + 1u) << 8) |
                                                   (uint8_t)((512u + 2u * i + 1u) * 5u + ((512u + 2u * i + 1u) >> 9) + 1u)))
                wrong++;
        CHECK(wrong == 0u && (rreg(&r, R_STATUS1) & 034u) == 010u &&
              r.dev->interrupt_bits == (1u << 11), "a command in the middle of autoload runs");
    }
    g_st_latency = ST_LATENCY;
    printf("  %u places\n", places);
    CHECK(places >= 4u, "there were places to break in");
}

/* MASTER CLEAR at every place where the bus side may come in, in a read, a write
 * and the autoload: cleared there, the registers stay those of a card just
 * switched on, and no more words of the old command are started. Alone, and with
 * a new command or a new autoload at once. */
static unsigned g_clr_then;             /* 0 nothing, 1 a command, 2 autoload */
static uint16_t g_clr_ram[RAM_WORDS];
static uint16_t g_clr_reg[3];
static uint32_t g_clr_flight;

static void registers(rig *r, uint16_t *v)
{
    v[0] = rreg(r, R_STATUS1); v[1] = rreg(r, R_STATUS2); v[2] = r->dev->interrupt_bits;
}

static void clear_in(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    g_brk->dev->vt->reset(g_brk->dev);
    memcpy(g_clr_ram, g_brk->bus.ram, sizeof g_clr_ram);
    g_clr_flight = g_brk->bus.pending ? g_brk->bus.addr : 0xFFFFFFFFu;
    registers(g_brk, g_clr_reg);
    if (g_clr_then == 1u)
        program_go(g_brk, 200, CW_INT_ENABLE);
    else if (g_clr_then == 2u)
        wreg(g_brk, R_CONTROL, CW_AUTOLOAD);
}

static uint16_t clr_word(unsigned byte)     /* the media word at this byte */
{
    return (uint16_t)(((uint8_t)(byte * 5u + (byte >> 9) + 1u) << 8) |
                      (uint8_t)((byte + 1u) * 5u + ((byte + 1u) >> 9) + 1u));
}

static void test_master_clear_everywhere(void)
{
    static rig r;
    uint16_t   fresh[3];
    unsigned   i, places = 0;

    printf("test_master_clear_everywhere\n");
    rig_init(&r, 0);
    registers(&r, fresh);
    for (i = 0; i < 9u; i++)
    {
        const unsigned first = i / 3u;          /* read, write, autoload */

        g_clr_then = i % 3u;
        for (g_brk_at = 0; ; g_brk_at++)
        {
            uint16_t after[3];
            unsigned w, late = 0, wrong = 0;
            char     msg[96];

            rig_init(&r, 0);
            for (w = 0; w < 4096u; w++)
                r.store.media[0][w] = (uint8_t)(w * 5u + (w >> 9) + 1u);
            put_command_block(&r, 100, first == 1u ? FLOPPY_FUNC_WRITE_DATA : FLOPPY_FUNC_READ_DATA,
                              0, 0, 4, 2000, 1500);
            put_command_block(&r, 200, FLOPPY_FUNC_READ_DATA, 0, 0, 1, 4000, 512);
            if (first == 2u)
                wreg(&r, R_CONTROL, CW_AUTOLOAD);
            else
                program_go(&r, 100, CW_INT_ENABLE);
            g_brk = &r; g_brk_seen = 0;
            g_bus_hook = clear_in;
            rig_run(&r);
            g_bus_hook = NULL;
            if (g_brk_seen <= g_brk_at)
                break;
            places++;

            for (w = 0; w < RAM_WORDS; w++)
            {
                const bool data   = g_clr_then == 1u && w >= 4000u && w < 4512u;
                const bool status = g_clr_then == 1u && w >= 206u && w < 212u;

                if (!data && !status && w != g_clr_flight && r.bus.ram[w] != g_clr_ram[w])
                    late++;
                if (data && r.bus.ram[w] != clr_word(512u + 2u * (w - 4000u)))
                    wrong++;
            }
            snprintf(msg, sizeof msg, "case %u cleared at place %u", i, g_brk_at);
            CHECK(memcmp(g_clr_reg, fresh, sizeof fresh) == 0, msg);
            CHECK(late == 0u && wrong == 0u && nd_floppy_dma_idle(&r.flp), msg);
            registers(&r, after);
            if (g_clr_then == 0u)
                CHECK(memcmp(after, fresh, sizeof fresh) == 0, msg);
            else if (g_clr_then == 1u)
                CHECK((after[0] & 034u) == 010u && after[2] == (1u << 11), msg);
            else
                CHECK((after[0] & 030u) == 010u && rreg(&r, R_READDATA) == clr_word(0), msg);
        }
    }
    /* Right after the start, before the disc side has seen it. */
    for (i = 0; i < 2u; i++)
    {
        rig_init(&r, 0);
        put_command_block(&r, 100, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 2000, 512);
        if (i == 0u)
            program_go(&r, 100, CW_INT_ENABLE);
        else
            wreg(&r, R_CONTROL, CW_AUTOLOAD);
        r.dev->vt->reset(r.dev);
        r.dev->vt->tick(r.dev);
        CHECK(nd_floppy_dma_idle(&r.flp) && !r.flp.dreq._queued && !r.flp.sreq._queued,
              "a command not yet begun is gone");
        registers(&r, g_clr_reg);
        CHECK(memcmp(g_clr_reg, fresh, sizeof fresh) == 0, "... and shows nowhere");
    }

    printf("  %u places\n", places);
    CHECK(places > 100u, "there were places to clear at");
}

/* --- the card's other commands and its test mode ------------------------- */

#define BIG_BYTES 1261568u              /* 77 tracks, 2 sides, 8 sectors of 1024 */
#define BIG_FMT   017u
static uint8_t g_big[UNITS][BIG_BYTES];

/* Two diskettes as ND used them, each sector different. */
static void rig_big(rig *r)
{
    unsigned u, i;

    rig_init(r, 0);
    for (u = 0; u < UNITS; u++)
    {
        for (i = 0; i < BIG_BYTES; i++)
            g_big[u][i] = (uint8_t)(i * 7u + (i >> 10) * 3u + u * 101u + 1u);
        r->store.big[u]  = g_big[u];
        r->store.size[u] = BIG_BYTES;
    }
}

/* One command to its end, block at 100, ND memory from 2000.
 * @return its error code (status word 1 bits 9-14, octal in the manual) */
static unsigned command(rig *r, unsigned func, unsigned unit, unsigned fmt, unsigned sector,
                        unsigned words)
{
    put_command_block(r, 100, (uint16_t)func, (uint8_t)unit, 0, (uint16_t)sector, 2000, words);
    r->bus.ram[100] = (uint16_t)(func | (unit << 6) | (fmt << 8));  /* func with copy's unit, bits 14-15 */
    program_go(r, 100, CW_INT_ENABLE);
    rig_run(r);
    CHECK((rreg(r, R_STATUS1) & 014u) == 010u, "the command ends with ready");
    return (r->bus.ram[106] >> 9) & 077u;
}

/* One test to its end; its answer. */
static uint16_t run_a_test(rig *r, unsigned number, uint32_t pointer)
{
    wreg(r, R_PTR_HI, (uint16_t)(pointer >> 16));
    wreg(r, R_PTR_LO, (uint16_t)pointer);
    wreg(r, R_CONTROL, (uint16_t)((number << 9) | CW_EXECUTE | CW_TEST));
    CHECK((rreg(r, R_STATUS1) & 014u) == 004u, "a test begins busy");
    rig_run(r);
    return rreg(r, R_READDATA);
}

static uint16_t big_word(unsigned u, unsigned byte)
{
    return (uint16_t)((g_big[u][byte] << 8) | g_big[u][byte + 1u]);
}

static void test_errors_of_commands(void)
{
    static rig r;

    printf("test_errors_of_commands\n");
    rig_init(&r, 0);
    CHECK_EQ(command(&r, 070, 0, 0, 0, 32), 043, "identify is not in the ROM: illegal command");
    CHECK_EQ(r.bus.ram[111], 32, "nothing moved: all words remain");
    CHECK_EQ(rreg(&r, R_READDATA), r.bus.ram[106], "+0 holds status word 1");
    CHECK_EQ(command(&r, 017, 0, 0, 0, 32), 043, "a code that is nothing");
    CHECK_EQ(command(&r, 0, 0, 3, 0, 32), 013, "1024 bytes in single density");
    CHECK_EQ(command(&r, 0, 0, 012, 0, 32), 013, "128 bytes in double density");
    CHECK_EQ(command(&r, 0, 0, 0, 77 * 8, 32), 030, "track 77");
    CHECK_EQ(command(&r, 0, 0, 1, 77 * 15, 32), 030, "track 77 with 15 sectors on a track");
    program_go(&r, 100, (uint16_t)(CW_INT_ENABLE | (1u << 12)));
    rig_run(&r);
    CHECK((r.bus.ram[106] >> 9) != 030u, "control word bit 12: 153 tracks");

    /* The bus does not answer: at the block, in the data, at the status. */
    rig_init(&r, 0);
    r.bus.bad_from = 100; r.bus.bad_to = 111;
    program_go(&r, 100, CW_INT_ENABLE);
    rig_run(&r);
    CHECK_EQ(rreg(&r, R_READDATA) >> 9, 041, "no command block: the status goes nowhere either");
    CHECK_EQ(rreg(&r, R_STATUS1) & 0234u, 0230, "ready, error, hard error");
    CHECK_EQ(r.dev->interrupt_bits, 1u << 11, "and interrupt");
    rig_init(&r, 0);
    r.bus.bad_from = 100; r.bus.bad_to = 100;
    program_go(&r, 100, CW_INT_ENABLE);
    rig_run(&r);
    CHECK_EQ((r.bus.ram[106] >> 9) & 077u, 040, "bus error in the command fetch");
    rig_init(&r, 0);
    r.bus.bad_from = 2000; r.bus.bad_to = 2000;
    CHECK_EQ(command(&r, 0, 0, 0, 0, 32), 042, "bus error in the data");
    CHECK_EQ(r.bus.ram[106] & 0200u, 0, "no hard error: the status block was written");
}

/* A word of the command block does not answer. The card's program (ROM 34300G)
 * tries the transfer twice (05EAH), takes down error 40 (03C5H) and goes on with
 * the words as they came (03C8H). The command ends when its first block for ND
 * memory is due (07A0H); one that moves none is carried out. */
static void test_bus_error_in_fetch(void)
{
    static rig r;
    uint32_t   i, moved;

    printf("test_bus_error_in_fetch\n");

    /* One failure: the second try gets the block, and nobody hears of it. */
    rig_init(&r, 0);
    r.store.media[0][0] = 0x12; r.store.media[0][1] = 0x34;
    r.bus.bad_from = 103; r.bus.bad_to = 103; r.bus.bad_times = 1; r.bus.bad_data = 0x0666;
    CHECK_EQ(command(&r, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 32), 0, "one failure: no error");
    CHECK_EQ(r.bus.ram[2000], 0x1234, "one failure: the data is there");
    CHECK_EQ(r.bus.bad_seen, 1, "one failure: seen");

    /* Two: error 40. The block of a command before must not show. */
    rig_init(&r, 0);
    CHECK_EQ(command(&r, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 64), 0, "a good command before");
    r.bus.bad_from = 101; r.bus.bad_to = 101; r.bus.bad_data = 3;
    for (i = 0; i < 64u; i++)
        r.bus.ram[2000 + i] = 0xEEEE;
    CHECK_EQ(command(&r, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 32), 040, "read: error 40");
    CHECK_EQ(r.bus.bad_seen, 2, "read: tried twice, not more");
    CHECK_EQ(r.bus.ram[106] & 0230u, 030, "read: ready and error, no hard error");
    CHECK_EQ(r.bus.ram[109], 2000, "read: the command's own address");
    CHECK_EQ(r.bus.ram[110] >> 8, r.bus.ram[104] >> 8, "read: the command's options");
    CHECK_EQ(r.bus.ram[111], 32, "read: the command's own count");
    CHECK_EQ(rreg(&r, R_STATUS1) & 0234u, 030, "read: status register the same");
    for (i = moved = 0; i < 64u; i++)
        moved += (r.bus.ram[2000 + i] != 0xEEEE);
    CHECK_EQ(moved, 0, "read: nothing went to ND memory");

    /* The word is what the data lines carried, and those after it do come. */
    rig_init(&r, 0);
    r.bus.bad_from = 103; r.bus.bad_to = 103; r.bus.bad_data = 0x0777;
    CHECK_EQ(command(&r, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 32), 040, "address word: error 40");
    CHECK_EQ(r.bus.ram[109], 0x0777, "address word: as it came");
    CHECK_EQ(r.bus.ram[111], 32, "address word: the count behind it is there");

    /* A write must not reach the diskette. */
    rig_init(&r, 0);
    memset(r.store.media[0], 0x5A, 512);
    r.bus.bad_from = 103; r.bus.bad_to = 103; r.bus.bad_data = 2000;
    CHECK_EQ(command(&r, FLOPPY_FUNC_WRITE_DATA, 0, 0, 0, 32), 040, "write: error 40");
    for (i = moved = 0; i < 512u; i++)
        moved += (r.store.media[0][i] != 0x5A);
    CHECK_EQ(moved, 0, "write: the diskette is as it was");

    /* No ND memory in it: it is carried out, and ends with 40 all the same. */
    rig_init(&r, 0);
    memset(r.store.media[0], 0x5A, 512);
    r.bus.bad_from = 103; r.bus.bad_to = 103;
    CHECK_EQ(command(&r, FLOPPY_FUNC_FORMAT_TRACK, 0, 0, 0, 32), 040, "format track: error 40");
    for (i = moved = 0; i < 512u; i++)
        moved += (r.store.media[0][i] != 0x5A);
    CHECK_EQ(moved, 512, "format track: done");

    /* An error found later is the one that is told. */
    rig_init(&r, 0);
    r.bus.bad_from = 100; r.bus.bad_to = 100; r.bus.bad_data = 017;
    CHECK_EQ(command(&r, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 32), 043, "illegal command as it came");

    /* Tests 13 and 14 get their three words the same way (1D9DH): two tries, and
     * then the words as they came. */
    rig_init(&r, 0);
    r.bus.ram[3000] = 3100; r.bus.ram[3001] = 0x2280; r.bus.ram[3002] = 4;
    r.bus.ram[3100] = 0x4142;
    r.bus.bad_from = 3000; r.bus.bad_to = 3000; r.bus.bad_times = 1;
    (void)run_a_test(&r, 13, 3000);
    CHECK_EQ(run_a_test(&r, 5, 0x2280), 0x41, "test 13, one failure: loaded");
    r.bus.ram[3100] = 0x5152;
    r.bus.bad_from = 3002; r.bus.bad_to = 3002; r.bus.bad_times = 0; r.bus.bad_data = 4;
    r.bus.bad_seen = 0;
    (void)run_a_test(&r, 13, 3000);
    CHECK_EQ(r.bus.bad_seen, 2, "test 13: tried twice");
    CHECK_EQ(run_a_test(&r, 5, 0x2280), 0x51, "test 13: the words as they came");

    /* And the next command knows nothing of it. */
    r.bus.bad_from = r.bus.bad_to = 0;
    CHECK_EQ(command(&r, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 32), 0, "the next command");
}

static void test_extended_status(void)
{
    static rig r;

    printf("test_extended_status\n");
    rig_init(&r, 0);
    CHECK_EQ(command(&r, 017, 1, 0, 0, 5), 043, "a command that fails");
    memset(&r.bus.ram[2000], 0xEE, 40u * 2u);
    CHECK_EQ(command(&r, 036, 0, 0, 0, 0), 0, "read extended status");
    CHECK_EQ(r.bus.ram[2000], 0x0C28, "3112");
    CHECK_EQ(r.bus.ram[2001], 6, "program version G");
    CHECK_EQ(r.bus.ram[2012] >> 9, 043, "the status of the command before");
    CHECK_EQ(r.bus.ram[2022], 0, "23 words");
    CHECK_EQ(r.bus.ram[2023], 0xEEEE, "and no more");
    memset(&r.bus.ram[2000], 0xEE, 40u * 2u);
    CHECK_EQ(command(&r, 036, 0, 0, 0, 2), 0, "two words of it");
    CHECK(r.bus.ram[2001] == 6u && r.bus.ram[2002] == 0xEEEEu, "two words of it");
}

static void test_formats(void)
{
    static rig r;
    unsigned   i, bad;

    printf("test_formats\n");
    rig_big(&r);
    CHECK_EQ(command(&r, 0, 0, 0, 0, 32), 012, "asked for 512 bytes, 1024 there");
    CHECK_EQ(r.bus.ram[107] & 017u, 017, "status 2 says what is there");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 9, 1024), 0, "read sector 9");
    for (i = 0, bad = 0; i < 1024u; i++)
        bad += r.bus.ram[2000u + i] != big_word(1, 9u * 1024u + 2u * i);
    CHECK_EQ(bad, 0, "the right sectors");
    /* One side only: sector 6 for 4 sectors goes from track 0 to track 1, side 0. */
    CHECK_EQ(command(&r, 0, 1, 013, 6, 2048), 0, "read one side");
    for (i = 0, bad = 0; i < 2048u; i++)
        bad += r.bus.ram[2000u + i] !=
               big_word(1, (i < 1024u ? 6u : 14u) * 1024u + 2u * i);
    CHECK_EQ(bad, 0, "the other side is skipped");
    /* Over the end: the last sector comes, then track out of range. */
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 1231, 1024), 030, "past the last track");
    CHECK_EQ(r.bus.ram[2511], big_word(1, 1231u * 1024u + 1022u), "the last sector came");
    CHECK_EQ(r.bus.ram[111], 512, "512 words remain");
    CHECK_EQ(r.bus.ram[109], 2512, "last address");

    /* One track in another format: 15 sectors of 512, track 5 side 1. */
    CHECK_EQ(command(&r, 055, 1, 014, 11 * 15 + 3, 0), 0, "format one track");
    CHECK(g_big[1][11 * 8192] == 0x40u && g_big[1][11 * 8192 + 7679] == 0x40u &&
          g_big[1][11 * 8192 + 7680] != 0x40u, "in its place in the image");
    for (i = 0; i < 256u; i++)
        r.bus.ram[2000u + i] = wpat(i);
    CHECK_EQ(command(&r, 1, 1, 014, 11 * 15 + 14, 256), 0, "write its last sector");
    CHECK_EQ(g_big[1][11 * 8192 + 14 * 512], wpat(0) >> 8, "there");
    CHECK_EQ(command(&r, 0, 1, 014, 11 * 15 + 14, 512), 012, "the next track is as before");
    CHECK_EQ(r.bus.ram[107] & 017u, 017, "and status 2 says so");
    CHECK_EQ(r.bus.ram[111], 256, "after one sector");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 87, 1024), 012, "a read in the old format stops at it");
    CHECK_EQ(r.bus.ram[107] & 017u, 014, "and status 2 says why");
    CHECK_EQ(command(&r, 042, 1, 014, 11 * 15, 0), 0, "read format of that track");
    CHECK_EQ(r.bus.ram[107] & 017u, 014, "read format of that track");
    CHECK_EQ(command(&r, 054 | (1u << 14), 0, 0, 0, 0), 012, "copy to it stops there");
    nd_floppy_dma_new_diskette(&r.flp, 1);
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 87, 1024), 0, "another diskette has none of it");

    r.store.size[0] = 315392;
    CHECK_EQ(command(&r, 055, 0, 010, 0, 0), 011, "7680 bytes do not fit on a track of 4096");
    CHECK_EQ(command(&r, 0, 0, 4, 0, 32), 014, "two sides asked of a single-sided diskette");
}

static void test_deleted_and_bad(void)
{
    static rig r;
    unsigned   i, bad;

    printf("test_deleted_and_bad\n");
    rig_big(&r);
    for (i = 0; i < 1024u; i++)
        r.bus.ram[2000u + i] = wpat(i);
    CHECK_EQ(command(&r, 044, 0, BIG_FMT, 20, 1024), 0, "write deleted, sectors 20 and 21");
    CHECK_EQ(g_big[0][20 * 1024 + 2], wpat(1) >> 8, "the data is written");
    memset(&r.bus.ram[2000], 0, 4096);
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 19, 1024), 017, "a plain read ends with 017");
    CHECK_EQ(r.bus.ram[106] & 040u, 040, "and bit 5");
    CHECK_EQ(rreg(&r, R_STATUS1), 0140032, "which the register does not have");
    CHECK_EQ(r.bus.ram[2512], wpat(0), "the data came");
    CHECK_EQ(command(&r, 043, 0, BIG_FMT, 20, 512), 0, "read deleted: no error");
    CHECK_EQ(r.bus.ram[106] & 060u, 040, "but bit 5, and not the error bit");
    CHECK_EQ(command(&r, 043, 0, BIG_FMT, 22, 512), 0, "read deleted of a normal one");
    CHECK_EQ(r.bus.ram[106] & 040u, 0, "no bit 5");
    memset(&r.bus.ram[2000], 0xEE, 4096);
    CHECK_EQ(command(&r, 2, 0, BIG_FMT, 20, 512), 0, "find EOF");
    CHECK_EQ(r.bus.ram[106] & 040u, 040, "found");
    CHECK_EQ(r.bus.ram[2000], 0xEEEE, "nothing to ND memory");
    CHECK_EQ(command(&r, 5, 0, BIG_FMT, 30, 512), 0, "write EOF");
    CHECK_EQ(g_big[0][30 * 1024 + 5], (uint8_t)((30 * 1024 + 5) * 7 + 30 * 3 + 1),
             "leaves the data");
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 30, 512), 017, "and marks the sector");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 30, 512), 0, "on this unit only");
    CHECK_EQ(command(&r, 1, 0, BIG_FMT, 30, 512), 0, "a plain write");
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 30, 512), 0, "takes the mark away");

    /* Tests 16, 17, 18 destroy: track 3 (sectors 48-55 are its side 0). */
    CHECK_EQ(run_a_test(&r, 16, (1ul << 16) | (3u << 8) | 2u), 0, "test 16, sector 2");
    memset(&r.bus.ram[2000], 0, 4096);
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 48, 1536), 5, "CRC error");
    CHECK_EQ(r.bus.ram[106] & 0100u, 0100, "after retries");
    CHECK_EQ(rreg(&r, R_STATUS1), 0140032, "bit 6 of the register is the streamer's, not the retries'");
    for (i = 0, bad = 0; i < 1536u; i++)
        bad += r.bus.ram[2000u + i] != big_word(0, 48u * 1024u + 2u * i);
    CHECK_EQ(bad, 0, "all of the data came");
    CHECK_EQ(command(&r, 056, 0, BIG_FMT, 48, 1536), 5, "check floppy finds it");
    CHECK_EQ(r.bus.ram[109], (3u << 8) | 3u, "and gives the sector after it");
    CHECK_EQ(command(&r, 1, 0, BIG_FMT, 49, 512), 0, "written again");
    CHECK_EQ(command(&r, 056, 0, BIG_FMT, 48, 1536), 0, "it is good");
    (void)run_a_test(&r, 18, (1ul << 16) | (3u << 8));
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 48, 512), 6, "sector not found");
    CHECK_EQ(command(&r, 1, 0, BIG_FMT, 48, 512), 6, "nor written");
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 47, 1024), 6, "the one before comes first");
    CHECK_EQ(r.bus.ram[111], 512, "one sector remains");
    (void)run_a_test(&r, 17, (2ul << 16) | (3u << 8));
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 50, 512), 7, "track not found");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 56, 512), 0, "side 1 is there");
    CHECK_EQ(command(&r, 055, 1, BIG_FMT, 48, 0), 0, "format track");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 50, 512), 0, "found again");
}

static void test_format_and_copy(void)
{
    static rig r;
    unsigned   i, bad;

    printf("test_format_and_copy\n");
    rig_big(&r);
    CHECK_EQ(command(&r, 055, 0, BIG_FMT, 18, 0), 0, "format track 1 side 0");
    for (i = 0, bad = 0; i < BIG_BYTES; i++)
    {
        const bool in = i >= 16u * 1024u && i < 24u * 1024u;

        bad += g_big[0][i] != (in ? 0x40u : (uint8_t)(i * 7u + (i >> 10) * 3u + 1u));
    }
    CHECK_EQ(bad, 0, "that track, and no other, is 40H");
    CHECK_EQ(command(&r, 041, 0, 0, 0, 0), 011, "an image keeps its layout");
    CHECK_EQ(g_big[0][0], 1, "nothing written");
    r.store.read_only[0] = true;
    CHECK_EQ(command(&r, 041, 0, BIG_FMT, 0, 0), 016, "write protected");
    CHECK_EQ(command(&r, 5, 0, BIG_FMT, 0, 512), 016, "write EOF too");
    r.store.read_only[0] = false;

    CHECK_EQ(command(&r, 044, 0, BIG_FMT, 100, 512), 0, "a deleted record");
    CHECK_EQ(command(&r, 054 | (1u << 14), 0, 0, 0, 0), 0, "copy unit 0 to unit 1");
    CHECK(memcmp(g_big[0], g_big[1], BIG_BYTES) == 0, "every byte");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 100, 512), 017, "the deleted record too");
    CHECK_EQ(command(&r, 0, 1, BIG_FMT, 101, 512), 0, "but not the next");

    CHECK_EQ(command(&r, 041, 0, BIG_FMT, 0, 0), 0, "format floppy");
    for (i = 0, bad = 0; i < BIG_BYTES; i++)
        bad += g_big[0][i] != 0x40u;
    CHECK_EQ(bad, 0, "all of it");
    CHECK_EQ(command(&r, 0, 0, BIG_FMT, 100, 512), 0, "no deleted record left");
    r.store.size[1] = 315392;
    CHECK_EQ(command(&r, 054 | (1u << 14), 0, 0, 0, 0), 012, "copy to another format");
    r.store.attached[1] = false;
    CHECK_EQ(command(&r, 054 | (1u << 14), 0, 0, 0, 0), 020, "copy to an empty drive");
    r.store.size[0] = 315392;
    CHECK_EQ(command(&r, 041, 0, 0, 0, 0), 0, "format in single density");

    /* SINTRAN has bit 12 (96 TPI, 153 tracks) in every control word. A format does
     * the 77 tracks all the same (ROM 10D9H-1111H). */
    memset(g_big[0], 0xA5, 315392);
    program_go(&r, 100, (uint16_t)(CW_INT_ENABLE | (1u << 12)));
    rig_run(&r);
    CHECK_EQ(r.bus.ram[106] >> 9, 0, "format with bit 12 in the control word");
    CHECK_EQ(g_big[0][315391], 0xE5, "to the last byte");
    CHECK(g_big[0][315391] == 0xE5u && g_big[0][315392] == 0x40u, "E5H, to its end");
}

static void test_test_mode(void)
{
    static rig r;
    uint32_t   i;
    unsigned   bad;

    printf("test_test_mode\n");
    rig_big(&r);
    CHECK_EQ(rreg(&r, R_READDATA), 0x0008, "after the start: 0008H");
    CHECK_EQ(run_a_test(&r, 2, 0x55A1B2), 0xA1B2, "2: POM and POL");
    CHECK_EQ(r.dev->interrupt_bits, 0, "no interrupt without the enable");
    CHECK_EQ(run_a_test(&r, 3, 0x55A1B2), 0x55, "3: POH");
    (void)run_a_test(&r, 4, 0x773000);
    CHECK_EQ(run_a_test(&r, 5, 0x3000), 0x77, "4 and 5: a byte of the RAM");
    CHECK_EQ(run_a_test(&r, 5, 0x60), 0xED, "5: the ROM");
    CHECK_EQ(run_a_test(&r, 5, 0x2201), g_big[0][1], "5: the boot block is at 2200H");
    CHECK_EQ(run_a_test(&r, 5, 0x6000), 0xFF, "5: no memory there");
    CHECK_EQ(run_a_test(&r, 6, 0), 0x6000, "6: the first address above the RAM");
    (void)run_a_test(&r, 22, 0x4321);
    CHECK_EQ(run_a_test(&r, 23, 0), 0x4321, "22 and 23: the stack pointer");
    CHECK_EQ(run_a_test(&r, 24, 0x2A0013), 0x2A00, "24: seek to 42");
    CHECK_EQ(run_a_test(&r, 24, 0x000003), 0x0004, "24: restore, track 0");

    for (i = 0; i < 64u; i++)
        r.bus.ram[3000u + i] = wpat(i);
    (void)run_a_test(&r, 10, (3ul << 16) | 3000u);
    CHECK_EQ(run_a_test(&r, 5, 0x2101), wpat(0) & 0xFF, "10: POH 3 is 2100H");
    (void)run_a_test(&r, 10, (4ul << 16) | 3000u);
    CHECK_EQ(run_a_test(&r, 5, 0x2280), wpat(0) >> 8, "10: POH 4 is 2280H");
    (void)run_a_test(&r, 9, (3ul << 16) | 3100u);
    CHECK(memcmp(&r.bus.ram[3000], &r.bus.ram[3100], 128) == 0 && r.bus.ram[3164] == 0,
          "9: and back, 64 words");
    (void)run_a_test(&r, 10, (5ul << 16) | 3000u);      /* 2200H */
    CHECK_EQ(run_a_test(&r, 11, 0x2200), 0, "11: two equal blocks");
    (void)run_a_test(&r, 4, 0x002285ul | ((uint32_t)(uint8_t)~(wpat(2) & 0xFFu) << 16));
    CHECK_EQ(run_a_test(&r, 11, 0x2200), 122, "11: differ in byte 5");

    /* 13 and 14: more than one block of DMA. */
    for (i = 0; i < 1500u; i++)
        r.bus.ram[3000u + i] = wpat(i + 9u);
    r.bus.ram[50] = 3000; r.bus.ram[51] = 0x3000; r.bus.ram[52] = 3000;
    (void)run_a_test(&r, 13, 50);
    r.bus.ram[50] = 5000; r.bus.ram[52] = 3001;
    CHECK_EQ(run_a_test(&r, 14, 50), 0, "14: answers 0");
    for (i = 0, bad = 0; i < 1500u; i++)
        bad += r.bus.ram[5000u + i] != wpat(i + 9u);
    CHECK_EQ(bad, 0, "13 and 14: 1500 words there and back");
    CHECK_EQ(r.bus.ram[6500], 0, "half a word is not moved");

    /* 1: stopped, until the watchdog, or until the next command. */
    wreg(&r, R_CONTROL, (1u << 9) | CW_EXECUTE | CW_TEST | CW_INT_ENABLE);
    for (i = 0; i < FLOPPY_WATCHDOG_TICKS - 5u; i++)
        r.dev->vt->tick(r.dev);
    CHECK((rreg(&r, R_STATUS1) & 034u) == 004u && !nd_floppy_dma_has_work(&r.flp),
          "1: busy, and nothing to do");
    for (i = 0; i < 10u; i++)
        r.dev->vt->tick(r.dev);
    CHECK_EQ(rreg(&r, R_READDATA) >> 9, 026, "1: timeout");
    CHECK((rreg(&r, R_STATUS1) & 034u) == 030u && r.dev->interrupt_bits == (1u << 11),
          "1: ready, error, interrupt");
    (void)run_a_test(&r, 1, 0);
    CHECK_EQ(run_a_test(&r, 2, 0x1234), 0x1234, "a test takes the card out of test 1");
    CHECK_EQ(run_a_test(&r, 15, 0x6000) >> 9, 025, "15: program in memory that is not there");
    CHECK_EQ(run_a_test(&r, 2, 0x4321), 0x4321, "and the next one is well");
    wreg(&r, R_CONTROL, CW_DEV_CLEAR);
    CHECK_EQ(rreg(&r, R_READDATA), 0x0008, "device clear: 0008H");
    CHECK_EQ(run_a_test(&r, 23, 0), 0, "device clear: the program starts again");
    CHECK_EQ(run_a_test(&r, 5, 0x3000), wpat(9) >> 8, "device clear leaves the RAM");
}

/* Master clear and device clear at every place in a test and in a copy. */
static void clear_dev_in(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    wreg(g_brk, R_CONTROL, CW_DEV_CLEAR);
    memcpy(g_clr_ram, g_brk->bus.ram, sizeof g_clr_ram);
    g_clr_flight = g_brk->bus.pending ? g_brk->bus.addr : 0xFFFFFFFFu;
}

static void test_clear_in_tests(void)
{
    static rig r;
    unsigned   i, w, late, places = 0;
    char       msg[64];

    printf("test_clear_in_tests\n");
    for (i = 0; i < 4u; i++)
        for (g_brk_at = 0; ; g_brk_at++)
        {
            rig_init(&r, 0);
            r.bus.ram[50] = 3000; r.bus.ram[51] = 0x2200; r.bus.ram[52] = 100;
            wreg(&r, R_PTR_HI, 0);
            wreg(&r, R_PTR_LO, 50);
            g_brk = &r; g_brk_seen = 0; g_clr_then = 0;
            wreg(&r, R_CONTROL, (uint16_t)(((13u + (i & 1u)) << 9) | CW_EXECUTE | CW_TEST));
            g_bus_hook = (i < 2u) ? clear_in : clear_dev_in;
            rig_run(&r);
            g_bus_hook = NULL;
            if (g_brk_seen <= g_brk_at)
                break;
            places++;
            for (w = 0, late = 0; w < RAM_WORDS; w++)
                late += w != g_clr_flight && r.bus.ram[w] != g_clr_ram[w];
            snprintf(msg, sizeof msg, "test %u cleared at place %u", 13u + (i & 1u), g_brk_at);
            CHECK(late == 0u && nd_floppy_dma_idle(&r.flp) && !r.flp.aborted, msg);
            CHECK_EQ(rreg(&r, R_READDATA), 0x0008, msg);
            CHECK_EQ(rreg(&r, R_STATUS1) & 034u, (i < 2u) ? (g_clr_reg[0] & 034u) : 010u, msg);
            CHECK_EQ(run_a_test(&r, 2, 0x1234), 0x1234, msg);
        }
    printf("  %u places\n", places);
    CHECK(places > 40u, "there were places to clear at");
}

/* START FROM A SCSI DISC (21560&, switch position 9): the ND-100's microcode does
 * these steps for any disc (nd-120-delilah-K.uc, MASS), and what it finds in memory
 * afterwards must be ND's start program, as ROM 45900E of the card 3201 has it. */

static void mass_load_steps(rig *r, unsigned gap)
{
    static const uint8_t  REG[5]   = {1, 1, 3, 7, 5};
    static const uint16_t VALUE[5] = {0, 0, 0, 02000, 4};
    unsigned i, t;

    for (i = 0; i < 5u; i++)
    {
        wreg(r, REG[i], VALUE[i]);
        for (t = 0; t < gap; t++)       /* the disc side runs in between */
            r->dev->vt->tick(r->dev);
    }
}

/* The microcode's wait: until bit 2 of +4 is gone. */
static uint16_t mass_load_wait(rig *r)
{
    unsigned guard;

    for (guard = 0; (rreg(r, R_STATUS2) & 004u) != 0u && guard < 100000u; guard++)
    {
        r->dev->vt->tick(r->dev);
        nd_dma_engine_tick(&r->eng);
        nd_storage_queue_tick(&r->queue);
    }
    return rreg(r, R_STATUS2);
}

/* Sum and place of all words: any wrong, missing or swapped word shows. */
static uint32_t words_sum(const uint16_t *w, unsigned n)
{
    uint32_t a = 1, b = 0;
    unsigned i;

    for (i = 0; i < n; i++)
    {
        a = (a + w[i]) % 65521u;
        b = (b + a) % 65521u;
    }
    return (b << 16) | a;
}

/* Of the 596 words at 15DFH in the ROM file itself, worked out apart from the table. */
#define START_SUM 0x6531C3D5u

static void test_scsi_start(void)
{
    static rig r;
    unsigned   i, gap, other, places = 0;
    uint16_t   st;
    char       msg[64];

    printf("test_scsi_start\n");
    for (gap = 0; gap < 9u; gap += 4u)
    {
        rig_init(&r, 0);
        nd_floppy_dma_set_scsi(&r.flp, true);
        r.store.attached[0] = false;            /* it asks for no diskette */
        for (i = 0; i < RAM_WORDS; i++)
            r.bus.ram[i] = 0xDEAD;
        mass_load_steps(&r, gap);
        CHECK_EQ(rreg(&r, R_STATUS2) & 014u, 004u, "busy, not ready");
        CHECK_EQ(r.bus.ram[0], 0xDEAD, "nothing yet");
        st = mass_load_wait(&r);
        CHECK_EQ(st & 0234u, 010u, "ready, and no error");
        CHECK_EQ(r.dev->interrupt_bits, 0, "no interrupt");
        CHECK_EQ(r.bus.ram[0], 0125001, "a jump through the next word");
        CHECK_EQ(r.bus.ram[1], 0006035, "... to the program's start");
        CHECK_EQ(r.bus.ram[06014], 0144300, "the SCSI controller's address");
        CHECK_EQ(words_sum(&r.bus.ram[06000], 596), START_SUM, "the whole program, as in the ROM");
        for (i = 2, other = 0; i < RAM_WORDS; i++)
            other += (i < 06000u || i >= 06000u + 596u) && r.bus.ram[i] != 0xDEAD;
        CHECK_EQ(other, 0, "and nothing else");
    }

    /* The card looks at +7 only after a while; too late is no start command. */
    rig_init(&r, 0);
    nd_floppy_dma_set_scsi(&r.flp, true);
    mass_load_steps(&r, FLOPPY_LOOK_TICKS + 1u);
    rig_run(&r);
    CHECK(r.bus.ram[0] == 0u && (rreg(&r, R_STATUS1) & 034u) == 010u, "+7 written too late");

    /* Another value in +7: ready again, nothing moved. The next one works. */
    wreg(&r, R_PTR_LO, 02001);
    wreg(&r, R_CONTROL, 0);
    CHECK_EQ(rreg(&r, R_STATUS1) & 034u, 004u, "every control word takes ready away");
    rig_run(&r);
    CHECK(r.bus.ram[0] == 0u && (rreg(&r, R_STATUS1) & 034u) == 010u, "not the start command");
    mass_load_steps(&r, 0);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[0], 0125001, "the start command after it");

    /* A device clear before the card has looked: it forgets the start. */
    r.bus.ram[0] = 0;
    mass_load_steps(&r, 0);
    wreg(&r, R_CONTROL, CW_DEV_CLEAR);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[0], 0, "cleared before it looked: no start program");

    /* Interrupt on, or a card without SCSI: never a start program. */
    wreg(&r, R_PTR_LO, 02000);
    r.bus.ram[0] = 0;
    wreg(&r, R_CONTROL, CW_INT_ENABLE);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[0], 0, "interrupt on: no start");
    rig_init(&r, 0);
    wreg(&r, R_CONTROL, CW_DEV_CLEAR);
    mass_load_steps(&r, 0);
    CHECK_EQ(rreg(&r, R_STATUS1) & 034u, 010u, "without SCSI: as before");
    rig_run(&r);
    CHECK_EQ(r.bus.ram[0], 0, "without SCSI: no start program");

    /* No memory at 6000 or at 0: error 42, and the other part is there. */
    for (i = 0; i < 2u; i++)
    {
        rig_init(&r, 0);
        nd_floppy_dma_set_scsi(&r.flp, true);
        r.bus.bad_from = (i == 0u) ? 06000u : 1u;
        r.bus.bad_to   = (i == 0u) ? 07777u : 1u;
        mass_load_steps(&r, 0);
        st = mass_load_wait(&r);
        CHECK_EQ(st & 034u, 030u, "ready, with an error");
        CHECK_EQ(rreg(&r, R_READDATA) >> 9, 042, "error 42");
        CHECK_EQ(r.bus.ram[(i == 0u) ? 0u : 06014u], (i == 0u) ? 0125001 : 0144300, "the other part");
    }

    /* A command right behind it wins, and 1560& still starts from a diskette. */
    rig_init(&r, 0);
    nd_floppy_dma_set_scsi(&r.flp, true);
    r.store.media[0][0] = 0x12; r.store.media[0][1] = 0x34;
    put_command_block(&r, 100, FLOPPY_FUNC_READ_DATA, 0, 0, 0, 2000, 512);
    wreg(&r, R_CONTROL, 0);
    program_go(&r, 100, CW_INT_ENABLE);
    rig_run(&r);
    CHECK(r.bus.ram[2000] == 0x1234 && r.bus.ram[0] == 0u, "a command after an empty control word");
    r.dev->vt->reset(r.dev);
    CHECK_EQ(boot_get_byte(&r, 0377), 0x34, "1560& reads the diskette");
    mass_load_steps(&r, 0);
    CHECK_EQ(mass_load_wait(&r) & 034u, 010u, "from 1560& to 21560&");
    CHECK_EQ(r.bus.ram[0], 0125001, "... has the start program");
    CHECK_EQ(boot_get_byte(&r, 0377), 0x34, "and back again");

    /* Master clear at every place. */
    for (g_brk_at = 0; ; g_brk_at++)
    {
        unsigned late = 0;

        rig_init(&r, 0);
        nd_floppy_dma_set_scsi(&r.flp, true);
        g_brk = &r; g_brk_seen = 0; g_clr_then = 0;
        g_bus_hook = clear_in;
        mass_load_steps(&r, 0);
        rig_run(&r);
        g_bus_hook = NULL;
        if (g_brk_seen <= g_brk_at)
            break;
        places++;
        for (i = 0; i < RAM_WORDS; i++)
            late += i != g_clr_flight && r.bus.ram[i] != g_clr_ram[i];
        snprintf(msg, sizeof msg, "start cleared at place %u", g_brk_at);
        CHECK(late == 0u && nd_floppy_dma_idle(&r.flp) && !r.flp.aborted, msg);
        CHECK_EQ(rreg(&r, R_STATUS1), g_clr_reg[0], msg);
        mass_load_steps(&r, 0);
        rig_run(&r);
        CHECK_EQ(words_sum(&r.bus.ram[06000], 596), START_SUM, msg);
    }
    printf("  %u places\n", places);
    CHECK(places > 40u, "there were places to clear at");
}

/* Every test, or with an argument one part of them: "clear" the master clear at
 * every place (seconds), "rest" all others. CTest runs the parts side by side. */
int main(int argc, char **argv)
{
    const char *part = argc > 1 ? argv[1] : "";

    printf("=== NDDeviceCore: FLOPPY DMA (3112) ===\n");

    if (*part == 0 || strcmp(part, "clear") == 0)
        test_master_clear_everywhere();
    if (*part == 0 || strcmp(part, "rest") == 0)
    {
        test_addressing();
        test_read_data();
        test_ready_after_status_block();
        test_write_data();
        test_write_protected();
        test_drive_not_attached();
        test_illegal_command_completes();
        test_errors_of_commands();
        test_bus_error_in_fetch();
    test_extended_status();
        test_formats();
        test_deleted_and_bad();
        test_format_and_copy();
        test_test_mode();
        test_clear_in_tests();
        test_read_format();
        test_no_interrupt_when_disabled();
        test_device_clear();

        /* Autoload (`1560&`) - the PIO byte server, against the microcode. */
        test_autoload_byte_server();
        test_autoload_no_ready_before_activate();
        test_autoload_spans_chunks();
        test_autoload_no_media();
        test_autoload_device_clear_exits();
        test_trace_seam();
        test_bus_side_in_between();
        test_scsi_start();
    }

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
