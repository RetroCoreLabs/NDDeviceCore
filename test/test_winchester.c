/**************************************************************************
** HOST TEST: ND WINCHESTER DISC CONTROLLER (3041 / 3038)                 **
**                                                                        **
** Runs nd_winchester.c against a fake ND bus (RAM + a non-blocking       **
** per-word DMA master) and a fake block backend, the same rig test_smd.c **
** uses. No pico-sdk, no FreeRTOS, no hardware.                           **
**                                                                        **
** Coverage is the union of two cultures:                                 **
**   - every check in the nd100x testbench                                **
**     (nd100x/tests/test_winchester.c, 59 checks), which is the port      **
**     this core came from; and                                           **
**   - the phase-machine and fault-injection checks the NDDeviceCore      **
**     tests do, which the nd100x synchronous model cannot express.       **
**                                                                        **
** The interrupt / IDENT section is not optional decoration: the card     **
** shipped once WITHOUT it and TPE CONFIGURATION reported                 **
**   "No identcode found on level 11D, expected identcode : 1B".          **
** 42 passing checks missed it because none of them armed the interrupt   **
** on an idle controller.                                                 **
**                                                                        **
** Prints TB_RESULT: PASS/FAIL.                                           **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_winchester.h"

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

    /* Fault injection: the DMA word at force_err_addr completes with a BUS
     * ERROR. Off by default (memset-zeroed). */
    bool     force_err;
    uint32_t force_err_addr;

    int      irq_calls;
    bool     irq_last_active;

    /* Trace sink: counts ND_TRACE_WD_FORMAT_FULL records. */
    int      format_full_traces;
} fake_bus;

static void fk_trace(void *ctx, uint16_t evt, uint32_t a, uint32_t b, uint32_t c)
{
    fake_bus *bus = (fake_bus *)ctx;
    (void)a; (void)b; (void)c;
    if (evt == ND_TRACE_WD_FORMAT_FULL)
        bus->format_full_traces++;
}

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
    bool err;

    if (!b->pending)
        return false;
    if (--b->latency > 0)
        return false;

    b->pending = false;

    err = (b->force_err && b->addr == b->force_err_addr);
    if (out_err)
        *out_err = err;
    if (err)
        return true;                  /* bus error: no memory contact */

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

/* The bus side comes in where the disc side lets it: a test puts register reads
 * and writes there. Not from inside a register access, nothing interrupts that. */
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
        g_lock_depth = 1;               /* the bus side itself is never let in twice */
        g_bus_hook();
        g_lock_depth = 0;
    }
}

/* A clock for the tests that want one (g_clock_step: what a look at it adds). */
static uint64_t g_clock;
static uint32_t g_clock_step;
static uint64_t fk_ticks(void *ctx) { (void)ctx; g_clock += g_clock_step; return g_clock; }

static const nd_bus_hal FAKE_HAL = {
    .irq_set   = fk_irq_set,
    .dma_start = fk_dma_start,
    .dma_poll  = fk_dma_poll,
    .dma_busy  = fk_dma_busy,
    .ticks     = NULL,
    .trace     = fk_trace,
    .lock      = fk_lock,
    .unlock    = fk_unlock
};

/* --- Fake Winchester image (block backend) ------------------------------ *
 * The unit REPORTS the size of a CDC-9415-5 Wren (5 heads * 9 spt * 697 cyl *
 * 1024 bytes). With nd100x's size rule (the largest SINTRAN layout not more
 * than 2% above the file) that gives DT028, DISC-28MB: 3 heads, 9 sectors,
 * 1022 cylinders - 27 sectors per cylinder. The backing RAM slice is tiny (64
 * sectors); every test keeps its LBAs inside it unless it wants a media
 * fault. */

#define MEDIA_BYTES     65536
#define UNITS           2          /* the card has exactly two units */
#define ST_LATENCY      2
#define WD_32MB_BYTES   32117760u  /* 5 * 9 * 697 * 1024 */

typedef struct
{
    uint8_t  media[UNITS][MEDIA_BYTES];
    uint64_t size[UNITS];
    bool     read_only[UNITS];
    bool     attached[UNITS];

    bool     pending;
    int      latency;
} fake_store;

static bool fs_start(void *ctx, nd_storage_request *req)
{
    fake_store *s = (fake_store *)ctx;
    (void)req;
    if (s->pending)
        return false;
    s->pending = true;
    s->latency = ST_LATENCY;
    return true;
}

static bool fs_poll(void *ctx, nd_storage_request *req)
{
    fake_store *s = (fake_store *)ctx;
    uint8_t *m;

    if (!s->pending)
        return false;
    if (--s->latency > 0)
        return false;

    s->pending = false;

    if (req->unit >= UNITS || !s->attached[req->unit])
    {
        req->error  = true;
        req->result = -1;
        return true;
    }

    m = s->media[req->unit];

    switch (req->op)
    {
    case ND_STORAGE_READ_BLOCK:
        if (req->position + req->byte_count > MEDIA_BYTES)
        {
            req->error = true;
            req->result = 0;
            break;
        }
        memcpy(req->buffer, m + req->position, req->byte_count);
        req->result = (int32_t)req->byte_count;
        break;

    case ND_STORAGE_WRITE_BLOCK:
        if (s->read_only[req->unit] || req->position + req->byte_count > MEDIA_BYTES)
        {
            req->error = true;
            req->result = 0;
            break;
        }
        memcpy(m + req->position, req->buffer, req->byte_count);
        req->result = (int32_t)req->byte_count;
        break;
    }
    return true;
}

static bool fs_busy(void *ctx)
{
    return ((fake_store *)ctx)->pending;
}

/* The disc side asks for the image without the lock: the bus side can come in there. */
static void (*g_info_hook)(void) = NULL;

static bool fs_info(void *ctx, uint8_t unit, uint64_t *sz, bool *ro, bool *att)
{
    fake_store *s = (fake_store *)ctx;
    void (*hook)(void) = g_info_hook;

    g_info_hook = NULL;                 /* once */
    if (hook != NULL)
        hook();
    if (unit >= UNITS)
        return false;
    if (sz)  *sz  = s->size[unit];
    if (ro)  *ro  = s->read_only[unit];
    if (att) *att = s->attached[unit];
    return true;
}

static void fake_store_reset(fake_store *s)
{
    int u;
    memset(s, 0, sizeof(*s));
    for (u = 0; u < UNITS; u++)
    {
        s->size[u]     = WD_32MB_BYTES;
        s->attached[u] = true;
    }
}

/* --- Test rig ------------------------------------------------------------ */

typedef struct
{
    fake_bus          bus;
    fake_store        store;
    nd_storage_dev    sdev;
    nd_dma_engine     eng;
    nd_storage_queue  queue;
    nd_winchester     wd;
    nd_device        *dev;
} rig;

static const uint32_t WBASE = 0500;  /* thumbwheel 0 base (octal) */

/* Register offsets (nd_winchester.h). */
enum { R_READ_MA = 0, R_LOAD_MA = 1, R_READ_SECT = 2, R_LOAD_BLOCK = 3,
       R_STATUS = 4, R_CONTROL = 5, R_READ_BLOCK = 6, R_LOAD_WC = 7 };

/* Control-word bit masks (sec 3.4). */
#define CW_INT_EN     (1u << 0)
#define CW_ERR_INT    (1u << 1)
#define CW_ACTIVE     (1u << 2)
#define CW_TEST       (1u << 3)
#define CW_DEVCLEAR   (1u << 4)
#define CW_HEAD_SHIFT 5
#define CW_UNIT       (1u << 9)
#define CW_OP_SHIFT   11
#define CW_DIRECTION  (1u << 14)
#define CW_BAD_TRACK  (1u << 15)

/* Status-word bit masks (sec 3.5). */
#define ST_INT_EN     (1u << 0)
#define ST_ACTIVE     (1u << 2)
#define ST_FINISHED   (1u << 3)
#define ST_INCL_OR    (1u << 4)
#define ST_RTZ_VIOL   (1u << 5)
#define ST_TIMEOUT    (1u << 6)
#define ST_DISK_FAULT (1u << 7)
#define ST_ADDR_MISM  (1u << 8)
#define ST_CRC_ERR    (1u << 9)
#define ST_CMP_ERR    (1u << 10)
#define ST_DMA_ERR    (1u << 11)
#define ST_TRACK0     (1u << 12)
#define ST_CONTR_ID   (1u << 13)
#define ST_ON_CYL     (1u << 14)
#define ST_BIT15      (1u << 15)

#define L11 ((uint16_t)(1u << 11))

static uint16_t cw(unsigned unit, unsigned opcode, unsigned head, unsigned flags)
{
    return (uint16_t)(flags |
                      ((head & 0x0Fu) << CW_HEAD_SHIFT) |
                      (unit ? CW_UNIT : 0u) |
                      ((opcode & 0x07u) << CW_OP_SHIFT));
}

static void rig_init(rig *r, uint8_t thumbwheel)
{
    /* The caller's memory may hold anything before init: no field may count on
     * being zero (the request structs' queue marks once did). */
    memset(&r->wd, 0xA5, sizeof(r->wd));
    memset(&r->bus, 0, sizeof(r->bus));
    fake_store_reset(&r->store);

    r->sdev.start = fs_start;
    r->sdev.poll  = fs_poll;
    r->sdev.busy  = fs_busy;
    r->sdev.info  = fs_info;
    r->sdev.ctx   = &r->store;

    nd_dma_engine_init(&r->eng, &FAKE_HAL, &r->bus);
    nd_storage_queue_init(&r->queue, &r->sdev);

    nd_winchester_init(&r->wd, thumbwheel, &FAKE_HAL, &r->bus, &r->eng, &r->queue);
    r->dev = nd_winchester_device(&r->wd);
}

/* Tick {device, engine, storage} until the phase machine is idle. */
static void rig_run(rig *r)
{
    int guard = 0;
    while ((!nd_winchester_idle(&r->wd) ||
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

static void wreg(rig *r, uint32_t off, uint16_t val)
{
    r->dev->vt->write(r->dev, WBASE + off, val);
}

static uint16_t rreg(rig *r, uint32_t off)
{
    return r->dev->vt->read(r->dev, WBASE + off);
}

static uint16_t status(rig *r)
{
    return rreg(r, R_STATUS);
}

/* Load a full transfer setup: memory address (HI then LO), block address,
 * word count. Leaves the controller idle, ready for a GO. */
static void setup_transfer(rig *r, uint32_t mem_addr,
                           unsigned cylinder, unsigned sector, uint16_t words)
{
    wreg(r, R_LOAD_MA, (uint16_t)((mem_addr >> 16) & 0xFFu));  /* HI first  */
    wreg(r, R_LOAD_MA, (uint16_t)(mem_addr & 0xFFFFu));        /* LO second */
    wreg(r, R_LOAD_BLOCK, (uint16_t)((cylinder << 5) | (sector & 0x1Fu)));
    wreg(r, R_LOAD_WC, words);
}

/* Fill every sector of the fake media of 'unit' so that each word of sector
 * (LBA) b reads (unit << 12) | b - a word from the wrong unit or the wrong
 * block shows it. */
static void fill_media(rig *r, unsigned unit)
{
    uint32_t b, i;
    uint8_t *m = r->store.media[unit];
    for (b = 0; b < MEDIA_BYTES / 1024u; b++)
    {
        uint16_t v = (uint16_t)((unit << 12) | b);
        for (i = 0; i < 1024u; i += 2u)
        {
            m[b * 1024u + i]      = (uint8_t)(v >> 8);
            m[b * 1024u + i + 1u] = (uint8_t)(v & 0xFFu);
        }
    }
}

/* One media word, big-endian. */
static uint16_t media_word(rig *r, unsigned unit, uint32_t lba, uint32_t word)
{
    const uint8_t *m = r->store.media[unit] + lba * 1024u + 2u * word;
    return (uint16_t)(((uint16_t)m[0] << 8) | m[1]);
}

/* LBA of C/H/S on the DT028 geometry the fake unit reports (3 heads, 9 spt). */
static uint32_t lba28(unsigned c, unsigned h, unsigned s)
{
    return (c * 3u + h) * 9u + s;
}

/* M4: step 'count' cylinders, out (away from 0) or in, and run to the end. */
static void step(rig *r, unsigned unit, uint16_t count, bool out)
{
    wreg(r, R_LOAD_WC, count);
    wreg(r, R_CONTROL, cw(unit, ND_WD_OP_SEEK, 0, CW_ACTIVE | (out ? CW_DIRECTION : 0u)));
    rig_run(r);
}

/* A full transfer the way a driver gives it: status read (sets the
 * flip-flop), memory address, block address, word count, GO; run to the end;
 * return the status. */
static uint16_t transfer(rig *r, unsigned unit, unsigned op, unsigned c, unsigned h,
                         unsigned s, uint32_t mem, uint16_t words, unsigned more)
{
    (void)status(r);
    setup_transfer(r, mem, c, s, words);
    wreg(r, R_CONTROL, cw(unit, op, h, CW_ACTIVE | more));
    rig_run(r);
    return status(r);
}

/* The error bits 4-11 of the status word. */
#define ST_ERRORS 0x0FF0u

/* --- the bus side in the middle of the disc side's work ----------------- */

static nd_bus_hal g_clock_hal;

/* The rig with a clock. The controller only: the engine keeps the time-less one. */
static void rig_clock(rig *r, uint32_t step)
{
    g_clock_hal        = FAKE_HAL;
    g_clock_hal.ticks  = fk_ticks;
    g_clock_step       = step;
    r->wd.base.hal     = &g_clock_hal;
}

static void rig_tick(rig *r)
{
    r->dev->vt->tick(r->dev);
    nd_dma_engine_tick(&r->eng);
    nd_storage_queue_tick(&r->queue);
}

static rig      *g_brk;
static unsigned  g_brk_at, g_brk_seen;
static bool      g_brk_master, g_brk_go;
static bool      g_brk_quiet;           /* no word may move after the clear */
static uint16_t  g_brk_ram[RAM_WORDS];
static uint32_t  g_brk_flight;          /* the word on the bus at the master clear */
static uint16_t  g_brk_reg[6];

static void registers(rig *r, uint16_t *v)
{
    v[0] = r->wd.memory_address;  v[1] = r->wd.memory_address_hi;
    v[2] = r->wd.word_counter;    v[3] = rreg(r, R_STATUS);
    v[4] = rreg(r, R_READ_BLOCK); v[5] = r->dev->interrupt_bits;
}

static void break_in(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    if (g_brk_master)
    {
        g_brk->dev->vt->reset(g_brk->dev);
        memcpy(g_brk_ram, g_brk->bus.ram, sizeof g_brk_ram);
        g_brk_flight = g_brk->bus.pending ? g_brk->bus.addr : 0xFFFFFFFFu;
        registers(g_brk, g_brk_reg);
    }
    else
    {
        wreg(g_brk, R_CONTROL, CW_DEVCLEAR);
        /* A block of DMA that has begun runs to its end, but none begins. */
        memcpy(g_brk_ram, g_brk->bus.ram, sizeof g_brk_ram);
        g_brk_flight = 0xFFFFFFFFu;
        g_brk_quiet  = !g_brk->wd.dreq._queued;
    }
    if (g_brk_go)
    {
        setup_transfer(g_brk, 5000, 0, 2, 512);
        wreg(g_brk, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE | CW_INT_EN));
    }
}

/* Device clear or master clear at EVERY place where the disc side lets the bus side
 * in, from the start of an operation to its end, alone or with another operation at
 * once. That one must run as if the first had never been: its data, its counters,
 * one interrupt, no error of the other. After a master clear the registers are at
 * once those of a card just switched on, and not one more word is moved. */
static void test_break_in_everywhere(void)
{
    static const nd_wd_op first[] = { ND_WD_OP_READ, ND_WD_OP_WRITE, ND_WD_OP_READ_PARITY,
                                      ND_WD_OP_COMPARE, ND_WD_OP_SEEK, ND_WD_OP_WRITE_FORMAT,
                                      ND_WD_OP_RETURN_TO_ZERO,
                                      ND_WD_OP_COMPARE, ND_WD_OP_READ };
    /* The last two: test mode with a word that differs (two errors, one after the
     * other), and a cylinder where the arm is not. */
    enum { TEST_COMPARE = 7, NOT_FOUND = 8 };
    static rig r;
    uint16_t   fresh[6];
    unsigned   i, how, w, places = 0;

    rig_init(&r, 0);
    registers(&r, fresh);

    for (i = 0; i < sizeof(first) / sizeof(first[0]); i++)
    for (how = 0; how < 4u; how++)
    {
        const nd_wd_op op = first[i];

        g_brk_master = (how & 1u) != 0u;
        g_brk_go     = (how & 2u) != 0u;
        for (g_brk_at = 0; ; g_brk_at++)
        {
            unsigned early = 0, spoilt = 0, late = 0, wrong = 0;
            uint32_t n;
            uint16_t st, now[6];
            char     msg[96];

            rig_init(&r, 0);
            fill_media(&r, 0);
            /* A Write Format of the natural fields of cylinder 0, head 0: with
             * others the next read would rightly end in an address mismatch. */
            for (w = 0; w < 9u; w++)
            {
                r.bus.ram[100u + 2u * w]      = 0;
                r.bus.ram[100u + 2u * w + 1u] = (uint16_t)w;
            }
            rig_clock(&r, 40u);
            /* 1100 words: two blocks, and a sector to be filled up. The compare is
             * of equal words, so that it goes on. */
            for (w = 0; op == ND_WD_OP_COMPARE && w < 1100u; w++)
                r.bus.ram[100u + w] = (uint16_t)(4u + w / 512u);
            setup_transfer(&r, 100, (i == NOT_FOUND) ? 3u : 0u, 4, (op == ND_WD_OP_WRITE_FORMAT) ? 18
                                        : (op == ND_WD_OP_SEEK)         ? 5 : 1100);
            wreg(&r, R_CONTROL, cw(0, op, 0, CW_ACTIVE | CW_INT_EN | CW_DIRECTION |
                                          (i == TEST_COMPARE ? CW_TEST : 0u)));

            g_brk      = &r;
            g_brk_seen = 0;
            g_bus_hook = break_in;
            for (n = 0; n < 200000u && (!nd_winchester_idle(&r.wd) || r.wd.seek_delay[0] != 0u ||
                                        !nd_dma_engine_idle(&r.eng) ||
                                        !nd_storage_queue_idle(&r.queue)); n++)
            {
                rig_tick(&r);
                if (r.dev->interrupt_bits != 0u && !nd_winchester_idle(&r.wd))
                    early++;            /* the end of the first shown as the second's */
                if (r.wd.go_pending && g_brk_seen > g_brk_at &&
                    (r.wd.memory_address != 5000u || r.wd.word_counter != 512u))
                    spoilt++;           /* the first's counters over the new ones */
            }
            g_bus_hook = NULL;
            if (g_brk_seen <= g_brk_at)
                break;                  /* past the end of the first operation */
            places++;

            snprintf(msg, sizeof msg, "M%u, %s clear at place %u%s", (unsigned)op,
                     g_brk_master ? "master" : "device", g_brk_at, g_brk_go ? ", new read" : "");
            /* A seek to cylinder 5 that had begun when the DEVICE clear came goes on;
             * the read of cylinder 0 then finds no address. */
            if (g_brk_go && r.wd.cylinder_pos[0] != 0)
            {
                st = status(&r);
                CHECK(op == ND_WD_OP_SEEK && !g_brk_master && (st & ST_ADDR_MISM) != 0u &&
                      (st & ST_ON_CYL) != 0u, msg);
                continue;
            }
            for (w = 0; g_brk_go && w < 512u; w++)
                if (r.bus.ram[5000u + w] != 2u)
                    wrong++;
            for (w = 0; (g_brk_master || g_brk_quiet) && w < RAM_WORDS; w++)
                if (!(g_brk_go && w >= 5000u && w < 5512u) && w != g_brk_flight &&
                    r.bus.ram[w] != g_brk_ram[w])
                    late++;
            CHECK(early == 0u && spoilt == 0u && late == 0u && wrong == 0u && n < 200000u, msg);
            if (g_brk_master)
                CHECK(memcmp(g_brk_reg, fresh, sizeof fresh) == 0, msg);
            if (g_brk_go)
            {
                st = status(&r);
                CHECK((st & (ST_ACTIVE | ST_FINISHED | ST_ON_CYL | ST_ERRORS)) ==
                      (ST_FINISHED | ST_ON_CYL) &&
                      r.wd.memory_address == 5512u && r.wd.word_counter == 0u &&
                      rreg(&r, R_READ_BLOCK) == 3u && r.dev->interrupt_bits == L11, msg);
            }
            else if (g_brk_master)
            {
                registers(&r, now);
                CHECK(memcmp(now, fresh, sizeof fresh) == 0, msg);
            }
            else
            {
                st = status(&r);
                CHECK((st & (ST_ACTIVE | ST_ON_CYL | ST_ERRORS)) == ST_ON_CYL &&
                      r.wd.memory_address == 0u && r.wd.word_counter == 0u &&
                      r.dev->interrupt_bits == 0u, msg);
            }
        }
    }
    printf("  %u places to break in\n", places);
    CHECK(places > 300u, "there were places to break in");
}

/* With a clock the delays are times, however seldom tick() is called, and
 * nd_winchester_has_work says when a call is worth it. */
static void test_drive_times(void)
{
    static rig r;
    uint32_t   rev = ND_WD_REVOLUTION_TICKS / 9u * 9u, sect = ND_WD_REVOLUTION_TICKS / 9u;
    uint32_t   seek3 = 3165u + 11605u * 2u / 339u;

    rig_init(&r, 0);
    rig_clock(&r, 0u);
    g_clock = 5000000u;
    rig_tick(&r);
    CHECK(!nd_winchester_has_work(&r.wd), "nothing to do");

    wreg(&r, R_LOAD_WC, 3);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
    CHECK(nd_winchester_has_work(&r.wd) && (status(&r) & (ST_ON_CYL | ST_ACTIVE)) == ST_ACTIVE,
          "a seek just given: work, and not on cylinder");
    rig_tick(&r);
    rig_tick(&r);
    CHECK(!nd_winchester_has_work(&r.wd), "heads on their way: nothing to do");
    g_clock += seek3 - 1u;
    rig_tick(&r);
    CHECK((status(&r) & ST_ACTIVE) != 0u && !nd_winchester_has_work(&r.wd), "one tick too early");
    g_clock += 1u;
    CHECK(nd_winchester_has_work(&r.wd), "the heads arrive: work");
    rig_tick(&r);
    CHECK((status(&r) & (ST_ON_CYL | ST_ACTIVE | ST_FINISHED)) == (ST_ON_CYL | ST_FINISHED) &&
          !nd_winchester_has_work(&r.wd), "on cylinder, finished, nothing to do");

    /* The seek curve's other points: 340 of 1021 = 28 ms, the full stroke = 62 ms. */
    wreg(&r, R_LOAD_WC, 340);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
    rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, 14770u, "a third of the stroke: the average seek");
    g_clock += 14770u;
    rig_tick(&r);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_RETURN_TO_ZERO, 0, CW_ACTIVE));
    rig_tick(&r);
    CHECK(r.wd.end_delay > 14770u, "343 back to 0 takes a little longer");
    g_clock += r.wd.end_delay;
    rig_tick(&r);
    wreg(&r, R_LOAD_WC, 2000);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
    rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, 32705u, "the full stroke");
    CHECK_EQ(r.wd.cylinder_pos[0], 1021, "stops at the last cylinder");

    /* A device clear does not stop the heads: on cylinder when they are there, no
     * "finished" of the cleared seek, and the next operation waits for them. */
    wreg(&r, R_CONTROL, CW_DEVCLEAR | CW_INT_EN);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_RETURN_TO_ZERO, 0, CW_ACTIVE | CW_INT_EN));
    rig_tick(&r);
    rig_tick(&r);
    CHECK(!nd_winchester_has_work(&r.wd) && (status(&r) & ST_ON_CYL) == 0u,
          "the next one waits for the heads of the cleared seek");
    g_clock += 32705u;
    CHECK(nd_winchester_has_work(&r.wd), "they arrive");
    rig_tick(&r);
    CHECK((status(&r) & (ST_ON_CYL | ST_ACTIVE)) == ST_ACTIVE && r.wd.end_delay == 32705u,
          "and leave at once for cylinder 0");
    g_clock += 32705u;
    rig_tick(&r);
    CHECK((status(&r) & (ST_ON_CYL | ST_TRACK0 | ST_ACTIVE)) == (ST_ON_CYL | ST_TRACK0) &&
          r.dev->interrupt_bits == L11, "on cylinder 0");

    /* A transfer: the first sector comes round, then a sector time each. Sector 0
     * passes the heads at every multiple of a revolution. */
    g_clock = (uint64_t)rev * 1000u + 2u * sect + 1u;       /* just past the start of sector 2 */
    (void)status(&r);
    setup_transfer(&r, 100, 0, 2, 1024);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, rev - 1u + 2u * sect, "just missed: a whole turn, then two sectors");
    while (r.wd.phase != ND_WD_PHASE_END_PENDING)
        rig_tick(&r);
    CHECK(!nd_winchester_has_work(&r.wd), "the data is there, the drive is not through");
    g_clock += r.wd.end_delay - 1u;
    rig_tick(&r);
    CHECK((status(&r) & ST_ACTIVE) != 0u, "one tick too early");
    g_clock += 1u;
    rig_tick(&r);
    CHECK((status(&r) & (ST_ACTIVE | ST_FINISHED)) == ST_FINISHED, "through");

    /* An address that is not found: that sector has to pass too. Errors found
     * before any sector passes: the short delay. */
    (void)status(&r);
    setup_transfer(&r, 100, 1, 0, 512);
    g_clock = (uint64_t)rev * 2000u;
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, sect, "address mismatch: after the first sector");
    g_clock += sect;
    rig_tick(&r);
    (void)status(&r);
    setup_transfer(&r, 100, 0, 31, 512);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, ND_WD_END_DELAY_TICKS, "no such sector on the track: the short delay");
    g_clock += ND_WD_END_DELAY_TICKS;
    rig_tick(&r);
    CHECK((status(&r) & (ST_ADDR_MISM | ST_ACTIVE)) == ST_ADDR_MISM, "and the error");

    /* A format is a whole track, from sector 0 on. */
    setup_transfer(&r, 100, 0, 0, 18);
    g_clock = (uint64_t)rev * 3000u;
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_WRITE_FORMAT, 0, CW_ACTIVE));
    rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, rev, "M5: one turn");

    /* Without a clock a wait counts as work: tick() is the time. */
    rig_init(&r, 0);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_RETURN_TO_ZERO, 0, CW_ACTIVE));
    rig_tick(&r);
    CHECK(nd_winchester_has_work(&r.wd), "no clock: call me");
    CHECK(!nd_winchester_has_work(NULL), "no controller: no work");
}

/* Clears and commands at moments of their own. */
static rig *g_hook_rig;
static void clear_from_info(void) { g_hook_rig->dev->vt->reset(g_hook_rig->dev); }

static void test_clears_and_commands(void)
{
    static rig r;
    unsigned   master, n;

    /* Before the disc side has seen the GO. */
    for (master = 0; master < 2u; master++)
    {
        rig_init(&r, 0);
        fill_media(&r, 0);
        setup_transfer(&r, 100, 0, 4, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE | CW_INT_EN));
        if (master)
            r.dev->vt->reset(r.dev);
        else
            wreg(&r, R_CONTROL, CW_DEVCLEAR);
        CHECK(nd_winchester_idle(&r.wd), "a GO not yet begun is gone");
        rig_run(&r);
        CHECK(r.bus.ram[100] == 0u && r.dev->interrupt_bits == 0u, "and does nothing");
    }

    /* A seek not yet begun: the arm stays, on cylinder. */
    wreg(&r, R_LOAD_WC, 5);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
    wreg(&r, R_CONTROL, CW_DEVCLEAR);
    CHECK((status(&r) & (ST_ON_CYL | ST_TRACK0)) == (ST_ON_CYL | ST_TRACK0), "the seek never began");

    /* Master clear while the disc side works out a seek: the arm is at 0. */
    rig_init(&r, 0);
    g_hook_rig = &r;
    wreg(&r, R_LOAD_WC, 5);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
    g_info_hook = clear_from_info;
    r.dev->vt->tick(r.dev);
    CHECK(g_info_hook == NULL && r.wd.cylinder_pos[0] == 0 && r.wd.on_cylinder[0],
          "master clear in the middle: the seek does not move the arm any more");
    rig_run(&r);
    CHECK(r.wd.cylinder_pos[0] == 0 && r.wd.on_cylinder[0] && !r.wd.ready_for_transfer,
          "nor later");

    /* A second GO while the first runs: active until the second is through. NOT
     * known: what the card does with it; here it waits its turn. */
    rig_init(&r, 0);
    fill_media(&r, 0);
    (void)status(&r);
    setup_transfer(&r, 100, 0, 4, 512);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    rig_tick(&r);
    setup_transfer(&r, 3000, 0, 5, 512);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    for (n = 0; n < 200000u && !nd_winchester_idle(&r.wd); n++)
    {
        rig_tick(&r);
        if (!nd_winchester_idle(&r.wd) && !r.wd.active)
            break;
    }
    CHECK(nd_winchester_idle(&r.wd), "never shown as finished before the second is");
    CHECK(r.bus.ram[100] == 4u && r.bus.ram[3000] == 5u, "both are carried out");

    /* A device clear while the drive is not through yet: work, at once. */
    rig_init(&r, 0);
    rig_clock(&r, 0u);
    setup_transfer(&r, 100, 0, 4, 512);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    for (n = 0; n < 200000u && r.wd.phase != ND_WD_PHASE_END_PENDING; n++)
        rig_tick(&r);
    CHECK(!nd_winchester_has_work(&r.wd), "waiting for the drive");
    wreg(&r, R_CONTROL, CW_DEVCLEAR);
    CHECK(nd_winchester_has_work(&r.wd), "the clear is work");
    rig_tick(&r);
    CHECK(nd_winchester_idle(&r.wd) && !nd_winchester_has_work(&r.wd), "and done in one tick");

    /* The disc cannot be read: the end after the short delay (nd100x). */
    wreg(&r, R_LOAD_WC, 5);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
    rig_tick(&r);
    g_clock += r.wd.end_delay;
    rig_tick(&r);
    setup_transfer(&r, 100, 5, 0, 512);     /* past the end of the test's little image */
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    for (n = 0; n < 200000u && r.wd.phase != ND_WD_PHASE_END_PENDING; n++)
        rig_tick(&r);
    CHECK_EQ(r.wd.end_delay, ND_WD_END_DELAY_TICKS, "disc fault: the short delay");
    CHECK(r.wd.disk_fault, "disc fault");
}

/* The registers are the program's again as soon as the operation is activated. */
static void test_registers_after_the_go(void)
{
    static rig r;

    rig_init(&r, 0);
    fill_media(&r, 0);
    (void)status(&r);
    setup_transfer(&r, 100, 0, 4, 512);
    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
    setup_transfer(&r, 3000, 9, 1, 7);
    rig_run(&r);
    CHECK(r.bus.ram[100] == 4u && r.bus.ram[611] == 4u && r.bus.ram[3000] == 0u,
          "loading registers right after the GO does not change the operation");
}

int main(void)
{
    rig r;
    uint16_t st;

    printf("=== ND Winchester disc controller tests ===\n");

    rig_init(&r, 0);

    /* --- 1. identity and address block (sec 3.1 / 4.1) ------------------- */
    CHECK_EQ(r.dev->start_address, 0500, "address block starts at 500");
    CHECK_EQ(r.dev->end_address,   0507, "address block ends at 507");
    CHECK_EQ(r.dev->ident_code,    001,  "ident code 1 (disk system 1)");
    CHECK_EQ(r.dev->int_level,     11,   "interrupt level 11");
    CHECK_EQ(ND_WD_MAX_UNITS,      2,    "two units - unit select is ONE control bit");
    CHECK_EQ(ND_WD_SECTOR_BYTES,   1024, "1024-byte sectors (512 words), sec 2.1");

    /* Disk system 2 answers 510-517 with ident 5 (sec 3.1: "add 10 octal"). */
    {
        rig r2;
        rig_init(&r2, 1);
        CHECK_EQ(r2.dev->start_address, 0510, "disk system 2 starts at 510");
        CHECK_EQ(r2.dev->end_address,   0517, "disk system 2 ends at 517");
        CHECK_EQ(r2.dev->ident_code,    005,  "disk system 2 ident 5");
    }

    /* Only two disk systems exist - a third thumbwheel is rejected. */
    {
        nd_winchester bad;
        CHECK(!nd_winchester_init(&bad, 2, &FAKE_HAL, &r.bus, &r.eng, &r.queue),
              "thumbwheel 2 is rejected - only two disk systems exist");
        CHECK(!nd_winchester_init(&bad, 0, &FAKE_HAL, &r.bus, NULL, &r.queue),
              "a NULL DMA engine is rejected");
        CHECK(!nd_winchester_init(&bad, 0, &FAKE_HAL, &r.bus, &r.eng, NULL),
              "a NULL storage queue is rejected");
    }

    /* --- 2. memory address: write HI-then-LO, read LO-then-HI (sec 3.2) -- */
    wreg(&r, R_LOAD_MA, 0x0012);   /* first write  -> upper 8 bits  */
    wreg(&r, R_LOAD_MA, 0x3456);   /* second write -> lower 16 bits */
    CHECK_EQ(r.wd.memory_address_hi, 0x12, "first MA write loaded the HIGH byte");
    CHECK_EQ(r.wd.memory_address, 0x3456,  "second MA write loaded the LOW 16 bits");

    /* The reads come back in the OPPOSITE order. This asymmetry is explicit in
     * the manual and is the single easiest thing to get wrong. */
    CHECK_EQ(rreg(&r, R_READ_MA), 0x3456, "first MA read returns the LOW 16 bits");
    CHECK_EQ(rreg(&r, R_READ_MA), 0x0012, "second MA read returns the HIGH 8 bits");

    /* --- 3. all FOUR flip-flop reset conditions (sec 3.2) ---------------- */

    /* (a) a status register read */
    wreg(&r, R_LOAD_MA, 0x0077);   /* leaves the write FF mid-sequence */
    (void)status(&r);
    wreg(&r, R_LOAD_MA, 0x0011);   /* must be taken as the HIGH byte again */
    wreg(&r, R_LOAD_MA, 0x2222);
    CHECK(r.wd.memory_address_hi == 0x11 && r.wd.memory_address == 0x2222,
          "a status read re-synchronised the MA write flip-flop");

    /* (b) a programmed device clear */
    wreg(&r, R_LOAD_MA, 0x0077);
    wreg(&r, R_CONTROL, CW_DEVCLEAR);
    wreg(&r, R_LOAD_MA, 0x0033);
    wreg(&r, R_LOAD_MA, 0x4444);
    CHECK(r.wd.memory_address_hi == 0x33 && r.wd.memory_address == 0x4444,
          "a device clear re-synchronised the MA write flip-flop");

    /* (c) master clear */
    wreg(&r, R_LOAD_MA, 0x0077);
    r.dev->vt->reset(r.dev);
    wreg(&r, R_LOAD_MA, 0x0055);
    wreg(&r, R_LOAD_MA, 0x6666);
    CHECK(r.wd.memory_address_hi == 0x55 && r.wd.memory_address == 0x6666,
          "a master clear re-synchronised the MA write flip-flop");

    /* (d) activation - covered in the transfer section below. */

    /* --- 4. word count loads in a SINGLE access (sec 3.1) ---------------- *
     * THE distinguishing property of this card against the 15 MHz SMD, and
     * why the ND-120 mass-load microcode (one +7 write of 002000) works. */
    wreg(&r, R_LOAD_WC, 02000);
    CHECK_EQ(r.wd.word_counter, 02000,
             "word count takes ONE write - not the SMD two-access protocol");
    wreg(&r, R_LOAD_WC, 0777);
    CHECK_EQ(r.wd.word_counter, 0777,
             "a second word-count write REPLACES, it does not become a HI byte");

    /* --- 5. control word decode (sec 3.4) -------------------------------- */
    wreg(&r, R_CONTROL, cw(1, ND_WD_OP_COMPARE, 3, CW_TEST | CW_DIRECTION));
    CHECK_EQ(r.wd.head, 3, "head from control-word bits 5-8");
    CHECK_EQ(r.wd.selected_unit, 1, "unit from control-word bit 9");
    CHECK(r.wd.test_mode, "test mode from control-word bit 3");
    CHECK_EQ(r.wd.device_operation, ND_WD_OP_COMPARE, "operation from bits 11-13");
    CHECK_EQ(r.wd.seek_dir, ND_WD_SEEK_OUT, "bit 14 set = seek away from cylinder 0");

    wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 15, 0));
    CHECK_EQ(r.wd.head, 15, "head field is 4 bits wide (b5-8)");
    CHECK_EQ(r.wd.selected_unit, 0, "unit 0 selected");
    CHECK_EQ(r.wd.seek_dir, ND_WD_SEEK_IN,
             "bit 14 clear = heads move TOWARDS cylinder 0 (sec 3.4.5)");

    /* --- 6. block address split (sec 3.3): cylinder b15-5, sector b4-0 --- */
    wreg(&r, R_LOAD_BLOCK, (uint16_t)((17u << 5) | 6u));
    CHECK_EQ(r.wd.cylinder, 17, "cylinder from block address bits 15-5");
    CHECK_EQ(r.wd.sector, 6,    "sector from block address bits 4-0");
    CHECK_EQ(rreg(&r, R_READ_BLOCK), (17u << 5) | 6u, "block address reads back");

    /* Sector is 5 bits, cylinder 11 - check the widest values. */
    wreg(&r, R_LOAD_BLOCK, 0xFFFF);
    CHECK_EQ(r.wd.cylinder, 0x7FF, "cylinder is 11 bits wide");
    CHECK_EQ(r.wd.sector,   0x1F,  "sector is 5 bits wide");

    /* --- 7. status register constants (sec 3.5) -------------------------- */
    r.dev->vt->reset(r.dev);
    st = status(&r);
    CHECK((st & ST_BIT15) == 0,
          "status bit 15 is always 0 - distinguishes from the 10Mb controller");
    CHECK((st & ST_TRACK0) != 0,
          "3041: status bit 12 is TR00, set with unit 0 on cylinder 0");
    CHECK((st & ST_CONTR_ID) != 0, "3041: status bit 13 always 1");

    nd_winchester_set_controller(&r.wd, ND_WD_CONTR_3038);
    st = status(&r);
    CHECK((st & ST_CONTR_ID) == 0,
          "3038: status bit 13 follows the r/w gate, idle = 0");
    CHECK((st & ST_TRACK0) == 0,
          "3038: status bit 12 stays 0 (its latch source is not traced)");
    nd_winchester_set_controller(&r.wd, ND_WD_CONTR_3041);

    /* The status register must stay readable with nothing selected, or a probe
     * cannot tell an absent card from an idle one. (nd100x and RetroCore both
     * shipped a "return 0 when no disk selected" gate here; it was a bug.) */
    r.dev->vt->reset(r.dev);
    CHECK(status(&r) != 0, "status is readable straight after master clear");

    /* --- 8. M0 read transfer: disk -> ND memory -------------------------- */
    {
        uint32_t i;
        uint8_t *m = r.store.media[0];

        rig_init(&r, 0);

        /* Fill sector 0 (1024 bytes) with a recognisable big-endian pattern:
         * ND word i == 0x1000 + i. */
        for (i = 0; i < 512; i++)
        {
            m = r.store.media[0];
            m[2u * i]      = (uint8_t)((0x1000u + i) >> 8);
            m[2u * i + 1u] = (uint8_t)((0x1000u + i) & 0xFFu);
        }

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));

        CHECK(!nd_winchester_idle(&r.wd), "M0: the operation is under way");
        rig_run(&r);

        CHECK_EQ(r.bus.ram[0x0100], 0x1000, "M0: first word landed in ND memory");
        CHECK_EQ(r.bus.ram[0x0100 + 511], 0x1000 + 511, "M0: last word landed");
        CHECK_EQ(r.bus.ram[0x0100 + 512], 0, "M0: did not overrun the word count");

        st = status(&r);
        CHECK((st & ST_ACTIVE) == 0,   "M0: controller not active after completion");
        CHECK((st & ST_FINISHED) != 0, "M0: finished bit set");
        CHECK((st & ST_INCL_OR) == 0,  "M0: no error reported");
        CHECK_EQ(r.wd.word_counter, 0, "M0: word count ran down to zero");
    }

    /* --- 9. M1 write transfer: ND memory -> disk ------------------------- */
    {
        uint32_t i;
        rig_init(&r, 0);

        for (i = 0; i < 512; i++)
            r.bus.ram[0x0200 + i] = (uint16_t)(0x2000u + i);

        setup_transfer(&r, 0x0200, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_WRITE, 0, CW_ACTIVE));
        rig_run(&r);

        {
            uint8_t *m = r.store.media[0];
            CHECK_EQ(((uint16_t)m[0] << 8) | m[1], 0x2000,
                     "M1: first word reached the media big-endian");
            CHECK_EQ(((uint16_t)m[1022] << 8) | m[1023], 0x2000 + 511,
                     "M1: last word reached the media");
        }

        st = status(&r);
        CHECK((st & ST_ACTIVE) == 0,  "M1: controller not active after completion");
        CHECK((st & ST_INCL_OR) == 0, "M1: no error reported");
    }

    /* --- 10. a transfer larger than one block is chunked ----------------- *
     * ND_DMA_MAX_WORDS is 1024 words = two Winchester sectors, so 1536 words
     * must take two passes through the single block buffer. */
    {
        uint32_t i;
        rig_init(&r, 0);

        for (i = 0; i < 1536; i++)
        {
            uint8_t *m = r.store.media[0];
            m[2u * i]      = (uint8_t)((0x3000u + i) >> 8);
            m[2u * i + 1u] = (uint8_t)((0x3000u + i) & 0xFFu);
        }

        setup_transfer(&r, 0x0400, 0, 0, 1536);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);

        CHECK_EQ(r.bus.ram[0x0400], 0x3000, "chunked read: first word");
        CHECK_EQ(r.bus.ram[0x0400 + 1023], 0x3000 + 1023,
                 "chunked read: last word of block 1");
        CHECK_EQ(r.bus.ram[0x0400 + 1024], 0x3000 + 1024,
                 "chunked read: first word of block 2");
        CHECK_EQ(r.bus.ram[0x0400 + 1535], 0x3000 + 1535,
                 "chunked read: last word overall");
        CHECK_EQ(r.bus.ram[0x0400 + 1536], 0, "chunked read: no overrun");
    }

    /* --- 11. a zero-length transfer still completes ---------------------- */
    {
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 0, 0);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_ACTIVE) == 0,   "zero-length transfer does not hang");
        CHECK((st & ST_FINISHED) != 0, "zero-length transfer reports finished");
    }

    /* --- 12. M4 is a RELATIVE STEP seek (sec 3.4.5) ---------------------- *
     * Step count in the word-count register, direction in control bit 14
     * where ZERO means towards cylinder 0. This is the operation that forces
     * the controller to remember each arm's position. */
    {
        rig_init(&r, 0);

        /* Step OUT 100 from cylinder 0. */
        wreg(&r, R_LOAD_WC, 100);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        rig_run(&r);
        CHECK_EQ(r.wd.cylinder_pos[0], 100, "M4 out: arm stepped away from cylinder 0");

        /* Step IN 30 - bit 14 clear. */
        wreg(&r, R_LOAD_WC, 30);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE));
        rig_run(&r);
        CHECK_EQ(r.wd.cylinder_pos[0], 70, "M4 in: arm stepped towards cylinder 0");

        /* Stepping in past cylinder 0 stops at the stop, it does not wrap. */
        wreg(&r, R_LOAD_WC, 5000);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE));
        rig_run(&r);
        CHECK_EQ(r.wd.cylinder_pos[0], 0, "M4: arm clamps at cylinder 0, no wrap");

        /* Stepping out past the last cylinder clamps too. */
        wreg(&r, R_LOAD_WC, 60000);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        rig_run(&r);
        /* The drive has 1022 cylinders (DT028), numbered 0..1021: the arm
         * stops on 1021, not on a cylinder the drive does not have (nd100x
         * BUGS.md W5). */
        CHECK_EQ(r.wd.cylinder_pos[0], 1021,
                 "M4: arm clamps at the LAST cylinder (count - 1) of the geometry");

        /* Each unit has its OWN arm. */
        wreg(&r, R_LOAD_WC, 42);
        wreg(&r, R_CONTROL, cw(1, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        rig_run(&r);
        CHECK_EQ(r.wd.cylinder_pos[1], 42, "unit 1 has its own arm position");
        CHECK_EQ(r.wd.cylinder_pos[0], 1021, "unit 0's arm did not move");
    }

    /* --- 13. M7 return to zero ------------------------------------------- */
    {
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_RETURN_TO_ZERO, 0, CW_ACTIVE));
        rig_run(&r);
        CHECK_EQ(r.wd.cylinder_pos[0], 0, "M7 returned the arm to cylinder 0");
        st = status(&r);
        CHECK((st & ST_ON_CYL) != 0, "M7 leaves the drive on cylinder");
        CHECK((st & ST_ACTIVE) == 0, "M7 completes");
    }

    /* --- 14. M6 must NOT be activated (sec 3.4) -------------------------- */
    {
        rig_init(&r, 0);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_LOAD_CTRL_BITS, 0, CW_ACTIVE));
        st = status(&r);
        CHECK((st & ST_ACTIVE) == 0,
              "M6 load-control-bits is never activated - it must not go active");
    }

    /* --- 15. an unattached unit faults, and still TERMINATES ------------- */
    {
        rig_init(&r, 0);
        r.store.attached[0] = false;

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);

        st = status(&r);
        CHECK((st & ST_DISK_FAULT) != 0, "unattached unit raises a disk fault");
        CHECK((st & ST_INCL_OR) != 0,    "disk fault feeds the inclusive OR (b4)");
        CHECK((st & ST_ACTIVE) == 0,     "unattached unit still terminates - no hang");
        CHECK((st & ST_FINISHED) != 0,   "an operation that failed has still finished");
        CHECK((st & ST_ON_CYL) == 0,     "a powered-off drive is not on cylinder");
    }

    /* --- 16. a write-protected image faults on write, not on read -------- */
    {
        rig_init(&r, 0);
        r.store.read_only[0] = true;

        setup_transfer(&r, 0x0200, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_WRITE, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_DISK_FAULT) != 0, "write to a read-only image faults");
        CHECK((st & ST_ACTIVE) == 0,     "write protect still terminates");

        setup_transfer(&r, 0x0300, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_DISK_FAULT) == 0, "read from a read-only image is fine");
    }

    /* --- 17. an out-of-range block address is an address mismatch -------- */
    {
        rig_init(&r, 0);

        /* Sector 20 does not exist on a 9-sector-per-track drive. */
        setup_transfer(&r, 0x0100, 0, 20, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_ADDR_MISM) != 0, "sector past the end of a track mismatches");
        CHECK((st & ST_ACTIVE) == 0,    "address mismatch terminates the operation");

        /* Head 9 does not exist on a 3-head drive. */
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 9, CW_ACTIVE));
        rig_run(&r);
        CHECK((status(&r) & ST_ADDR_MISM) != 0, "head past the head count mismatches");

        /* Cylinder 1022 does not exist: the count is 1022, the last is 1021. */
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 1022, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_ADDR_MISM) != 0, "cylinder = cylinder count mismatches");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), (1022u << 5),
                 "an out-of-range address does not move the block address (nd100x)");

        /* Test mode uses the card's pattern generator, not the drive, so the
         * block address is never checked (sec 5.4, nd100x wd_execute_go). */
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 20, 0);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE | CW_TEST));
        rig_run(&r);
        CHECK((status(&r) & ST_ADDR_MISM) == 0,
              "test mode makes no address check");
    }

    /* --- 18. DMA bus errors ----------------------------------------------- *
     * A failed memory WRITE (M0) is not reported, as nd100x (wd_execute_go
     * never checks dev_dma_write): the word is lost and the transfer runs to
     * its end. A failed memory READ (M1, M3) is a channel error (b11), as
     * nd100x sets dmaChannelError when dev_dma_read fails. */
    {
        uint32_t i;
        uint8_t *m;

        rig_init(&r, 0);
        m = r.store.media[0];
        for (i = 0; i < 512; i++)
        {
            m[2u * i]      = (uint8_t)((0x1000u + i) >> 8);
            m[2u * i + 1u] = (uint8_t)((0x1000u + i) & 0xFFu);
        }
        r.bus.force_err = true;
        r.bus.force_err_addr = 0x0105;

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);

        st = status(&r);
        CHECK((st & ST_DMA_ERR) == 0, "M0 failed write: no b11 (nd100x)");
        CHECK((st & ST_INCL_OR) == 0, "M0 failed write: no error reported");
        CHECK((st & ST_ACTIVE) == 0, "M0 failed write: the transfer ends");
        CHECK_EQ(r.wd.phase, ND_WD_PHASE_IDLE, "M0 failed write: phase IDLE");
        CHECK_EQ(r.bus.ram[0x0104], 0x1004, "M0 failed write: word before landed");
        CHECK_EQ(r.bus.ram[0x0105], 0, "M0 failed write: the failed word is lost");
        CHECK_EQ(r.bus.ram[0x0106], 0x1006, "M0 failed write: the transfer runs on");
        CHECK_EQ(r.bus.ram[0x0100 + 511], 0x1000 + 511, "M0 failed write: last word landed");
        CHECK_EQ(r.wd.word_counter, 0, "M0 failed write: word count ran down to zero");

        /* The failed word is the last of the transfer. */
        rig_init(&r, 0);
        r.bus.force_err = true;
        r.bus.force_err_addr = 0x0100 + 511;
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & (ST_ACTIVE | ST_INCL_OR)) == 0,
              "M0 failed last word: ends with no error");
        CHECK_EQ(r.wd.word_counter, 0, "M0 failed last word: word count at zero");

        /* Test mode M0: the same, the pattern runs on past the failed word. */
        rig_init(&r, 0);
        r.bus.force_err = true;
        r.bus.force_err_addr = 0x0102;
        setup_transfer(&r, 0x0100, 0, 0, 8);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE | CW_TEST));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_DMA_ERR) == 0, "test M0 failed write: no b11 (nd100x)");
        CHECK((st & ST_ACTIVE) == 0, "test M0 failed write: the transfer ends");
        CHECK_EQ(r.bus.ram[0x0102], 0, "test M0 failed write: the failed word is lost");
        CHECK_EQ(r.bus.ram[0x0103], 0125252u, "test M0 failed write: the pattern runs on");
        CHECK_EQ(r.bus.ram[0x0107], 0125252u, "test M0 failed write: last word landed");

        /* M1, a failed memory read: b11, and the operation ends. */
        rig_init(&r, 0);
        r.bus.force_err = true;
        r.bus.force_err_addr = 0x0100;
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_WRITE, 0, CW_ACTIVE));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_DMA_ERR) != 0, "M1 failed read: status b11 (nd100x)");
        CHECK((st & ST_ACTIVE) == 0, "M1 failed read: terminates - no hang");
        CHECK_EQ(r.wd.phase, ND_WD_PHASE_IDLE, "M1 failed read: phase IDLE");
    }

    /* --- 19. a media read fault is a disk fault (status b7) -------------- *
     * nd100x reports a block read that fails as "Disk fault or missing
     * clocks" (wd_execute_go: blocks_read != block_counter -> diskFault). */
    {
        rig_init(&r, 0);
        /* Cylinder 3 starts at sector 81, past the 64-sector fake media slice,
         * so fs_poll reports an error. The arm must be there first. */
        wreg(&r, R_LOAD_WC, 3);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        rig_run(&r);

        setup_transfer(&r, 0x0100, 3, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);

        st = status(&r);
        CHECK((st & ST_DISK_FAULT) != 0, "a media read fault sets the disk fault bit");
        CHECK((st & ST_CRC_ERR) == 0,    "a media read fault is not a CRC error");
        CHECK((st & ST_ACTIVE) == 0,     "a media read fault terminates - no hang");
        CHECK_EQ(r.wd.memory_address, 0x0100,
                 "a failed read leaves the memory address as loaded");
    }

    /* --- 20. device clear zeroes the transfer registers ------------------ *
     * ... but NOT the block address: the SINTRAN driver's error routine gives
     * a device clear and then reads the block address to find the failing
     * sector (nd100x wd_device_clear, BUGS.md W7). */
    {
        rig_init(&r, 0);
        setup_transfer(&r, 0x1234, 9, 3, 0777);
        wreg(&r, R_CONTROL, CW_DEVCLEAR);

        CHECK_EQ(r.wd.memory_address, 0,    "device clear zeroed the memory address");
        CHECK_EQ(r.wd.memory_address_hi, 0, "device clear zeroed the address HI byte");
        CHECK_EQ(r.wd.word_counter, 0,      "device clear zeroed the word count");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), (9u << 5) | 3u,
                 "device clear does NOT clear the block address");
        CHECK((status(&r) & ST_ACTIVE) == 0, "device clear leaves the card inactive");

        /* Master clear does clear it. */
        r.dev->vt->reset(r.dev);
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 0, "master clear clears the block address");
    }

    /* --- 21. interrupt + IDENT PL11: the TPE CONFIGURATION probe --------- *
     *
     * Sec 4.1: "If the controller is ready for an operation (status bit 3 = 1),
     * and interrupt is enabled (status bit 0 has been set by control bit 0 =
     * 1), the interrupt signal BINT11 will be active ... The IDENT code may
     * now be read by an IDENT PL11 instruction."
     *
     * This card shipped once WITHOUT this and TPE reported "No identcode found
     * on level 11D, expected identcode : 1B" - the interrupt was only ever
     * raised at the END of a device operation, never on an idle card. */
    {
        rig_init(&r, 0);

        wreg(&r, R_CONTROL, CW_DEVCLEAR);
        CHECK((r.dev->interrupt_bits & L11) == 0, "device clear leaves level 11 quiet");

        /* Enable the interrupt on an IDLE controller - no activate bit. */
        wreg(&r, R_CONTROL, CW_INT_EN);
        st = status(&r);
        CHECK((st & ST_FINISHED) != 0, "idle controller reports ready (status b3)");
        CHECK((st & ST_INT_EN) != 0,   "interrupt-enable reaches status b0");
        CHECK((r.dev->interrupt_bits & L11) != 0,
              "ready + enabled asserts BINT11 on an idle controller");

        /* IDENT PL11 answers with code 1 and clears the interrupt. */
        CHECK_EQ(r.dev->vt->ident(r.dev, 11), 001, "IDENT PL11 returns ident code 1");
        CHECK((r.dev->interrupt_bits & L11) == 0, "IDENT cleared the interrupt");
        CHECK_EQ(r.dev->vt->ident(r.dev, 11), 0,
                 "a second IDENT with nothing pending stays silent");

        /* An IDENT for another level must never be answered - level 11 is
         * shared with the floppy (ident 021) and the SMD card (ident 017). */
        wreg(&r, R_CONTROL, CW_INT_EN);
        CHECK((r.dev->interrupt_bits & L11) != 0, "interrupt re-armed");
        CHECK_EQ(r.dev->vt->ident(r.dev, 10), 0, "IDENT on level 10 is not answered");
        CHECK_EQ(r.dev->vt->ident(r.dev, 13), 0, "IDENT on level 13 is not answered");
        CHECK((r.dev->interrupt_bits & L11) != 0,
              "a wrong-level IDENT left level 11 pending");

        /* Device clear AND interrupt enable in ONE control word: the clear
         * must not swallow the interrupt update. This is the usual probe
         * opening, and an early return on device clear breaks it. */
        (void)r.dev->vt->ident(r.dev, 11);
        wreg(&r, R_CONTROL, CW_DEVCLEAR | CW_INT_EN);
        CHECK((r.dev->interrupt_bits & L11) != 0,
              "device clear + interrupt enable in one word still interrupts");

        /* Dropping the enable takes the interrupt away again. */
        wreg(&r, R_CONTROL, 0);
        CHECK((r.dev->interrupt_bits & L11) == 0, "clearing the enable drops BINT11");
    }

    /* --- 22. the interrupt belongs at COMPLETION, not at activation ------ */
    {
        rig_init(&r, 0);

        wreg(&r, R_CONTROL, CW_INT_EN);
        CHECK((r.dev->interrupt_bits & L11) != 0, "armed while idle");

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_INT_EN | CW_ACTIVE));

        /* Activation drops status b3, so the sec 4.1 condition fails and the
         * line drops with it - it must not stay asserted through the transfer. */
        CHECK((r.dev->interrupt_bits & L11) == 0,
              "activation drops BINT11 - it does not stay up during the transfer");
        CHECK((status(&r) & ST_ACTIVE) != 0, "controller is active mid-transfer");

        rig_run(&r);

        CHECK((r.dev->interrupt_bits & L11) != 0, "completion raised the interrupt");
        CHECK_EQ(r.dev->vt->ident(r.dev, 11), 001, "IDENT after a transfer returns 1");

        /* With the interrupt DISABLED, completion raises nothing. */
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);
        CHECK((r.dev->interrupt_bits & L11) == 0,
              "completion with the interrupt disabled raises nothing");
    }

    /* --- 23. an ERROR completion interrupts on control bit 0 only -------- *
     * As nd100x (wd_transfer_end): bit 1, "Enable interrupt on errors"
     * (sec 3.4), is not looked at. Suspected nd100x bug, see nd100x BUGS.md. */
    {
        rig_init(&r, 0);
        r.store.attached[0] = false;

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ERR_INT | CW_ACTIVE));
        rig_run(&r);

        CHECK((r.dev->interrupt_bits & L11) == 0,
              "an error completion with only bit 1 set raises nothing (nd100x)");

        rig_init(&r, 0);
        r.store.attached[0] = false;
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_INT_EN | CW_ACTIVE));
        rig_run(&r);
        CHECK((r.dev->interrupt_bits & L11) != 0,
              "an error completion interrupts with bit 0 set");
        CHECK_EQ(r.dev->vt->ident(r.dev, 11), 001, "IDENT after an error returns 1");
    }

    /* --- 24. activation resets the flip-flops (sec 3.2 condition #4) ----- */
    {
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 0, 0);
        wreg(&r, R_LOAD_MA, 0x0099);   /* leave the write FF mid-sequence */
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);

        wreg(&r, R_LOAD_MA, 0x0044);   /* must be taken as the HIGH byte again */
        wreg(&r, R_LOAD_MA, 0x5555);
        CHECK(r.wd.memory_address_hi == 0x44 && r.wd.memory_address == 0x5555,
              "activation re-synchronised the MA write flip-flop");
    }

    /* --- 25. write-only registers read 0, read-only ignore writes -------- */
    {
        rig_init(&r, 0);
        CHECK_EQ(rreg(&r, R_LOAD_MA), 0,      "+1 is write-only, reads 0");
        CHECK_EQ(rreg(&r, R_LOAD_BLOCK), 0,   "+3 is write-only, reads 0");
        CHECK_EQ(rreg(&r, R_CONTROL), 0,      "+5 is write-only, reads 0");
        CHECK_EQ(rreg(&r, R_LOAD_WC), 0,      "+7 is write-only, reads 0");

        wreg(&r, R_LOAD_WC, 0123);
        wreg(&r, R_READ_SECT, 0xFFFF);        /* +2 is read-only */
        CHECK_EQ(r.wd.word_counter, 0123, "a write to a read-only register is ignored");
    }

    /* --- 26. power-on: arms at cylinder 0 and ON CYLINDER (sec 3.4.8, 5.5) */
    {
        rig_init(&r, 0);
        CHECK_EQ(status(&r), 070000,
                 "status after master clear is 070000: bit 13 (3041) + on cylinder"
                 " + TR00 (unit 0 on cylinder 0)");
        CHECK(r.wd.cylinder_pos[0] == 0 && r.wd.cylinder_pos[1] == 0,
              "master clear: both arms on cylinder 0");

        /* The real 3041 trace (RetroCore NDBusDiscControllerWinchester.cs,
         * "tested on a real 3041 controller with an Micropolis 1325"; nd100x
         * test_winchester_units.c, DISC-TEMA start up for DISC-74MB-1). Bit
         * 12 is TR00, the selected drive's Track 000 line (sec 7.9/7.11). */
        wreg(&r, R_CONTROL, 000011);
        CHECK_EQ(status(&r), 060011,
                 "real 3041: control 000011 gives 060011 (test mode selects no drive: no TR00)");
        wreg(&r, R_CONTROL, 0100000);
        CHECK_EQ(status(&r), 070010,
                 "real 3041: control 100000 gives 070010 (unit 0 on cylinder 0: TR00)");
        wreg(&r, R_CONTROL, 000000);
        CHECK_EQ(status(&r), 070010, "real 3041: control 000000 gives 070010");
        r.store.attached[1] = false;
        wreg(&r, R_CONTROL, 0177600);
        CHECK_EQ(status(&r), 020010,
                 "real 3041: control 177600 gives 020010 (unit 1, no drive: no TR00, not on cylinder)");

        /* TR00 follows the heads: off cylinder 0, or travelling, it is 0. */
        rig_init(&r, 0);
        step(&r, 0, 5, true);
        CHECK((status(&r) & ST_TRACK0) == 0, "TR00 is 0 with the heads on cylinder 5");

        /* A unit with no pack is never on cylinder. */
        rig_init(&r, 0);
        r.store.attached[0] = false;
        CHECK_EQ(status(&r), 020000, "no pack on unit 0: status 020000 after master clear");

        /* Arms away from 0, then master clear: back on 0. */
        rig_init(&r, 0);
        step(&r, 0, 5, true);
        step(&r, 1, 7, true);
        r.dev->vt->reset(r.dev);
        CHECK(r.wd.cylinder_pos[0] == 0 && r.wd.cylinder_pos[1] == 0,
              "master clear returns both arms to cylinder 0");
    }

    /* --- 27. M4 / M7: active and NOT on cylinder until they complete ----- */
    {
        unsigned t;
        rig_init(&r, 0);
        setup_transfer(&r, 0x0345, 0, 0, 0);
        wreg(&r, R_LOAD_WC, 3);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        st = status(&r);
        CHECK((st & ST_ACTIVE) != 0 && (st & ST_ON_CYL) == 0,
              "M4: active and not on cylinder straight after the activate (sec 3.4.5)");

        /* It ends after exactly the time of a 3-cylinder seek: 6 ms for the
         * first, and two of the 339 steps to 28 ms (1022 cylinders). */
        for (t = 1; t < 3165u + 11605u * 2u / 339u; t++)
            r.dev->vt->tick(r.dev);
        st = status(&r);
        CHECK((st & ST_ACTIVE) != 0 && (st & ST_ON_CYL) == 0,
              "M4: still active, heads on their way, one tick before the end");
        r.dev->vt->tick(r.dev);
        st = status(&r);
        CHECK((st & ST_ACTIVE) == 0 && (st & ST_ON_CYL) != 0 && (st & ST_FINISHED) != 0,
              "M4: ends when the heads arrive, on cylinder again");
        CHECK_EQ(r.wd.word_counter, 3, "M4 leaves the step count in the word count");
        CHECK_EQ(r.wd.memory_address, 0x0345, "M4 leaves the memory address alone");

        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_RETURN_TO_ZERO, 0, CW_ACTIVE));
        st = status(&r);
        CHECK((st & ST_ACTIVE) != 0 && (st & ST_ON_CYL) == 0,
              "M7: active and not on cylinder while the arm travels home");
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_ON_CYL) != 0 && r.wd.cylinder_pos[0] == 0,
              "M7 ends on cylinder 0, on cylinder");

        /* A seek on an empty unit: disk fault, not on cylinder (W4). */
        r.store.attached[1] = false;
        wreg(&r, R_LOAD_WC, 3);
        wreg(&r, R_CONTROL, cw(1, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_DISK_FAULT) != 0 && (st & ST_ON_CYL) == 0 && (st & ST_ACTIVE) == 0,
              "empty unit 1: a seek ends with disk fault, not on cylinder");
    }

    /* --- 28. errors end LATER, not inside the activating IOX ------------- *
     * The SINTRAN driver reads status straight after the activate and takes
     * "not active" as "CONTROLLER NOT ACTIVE AFTER ACTIVATE" (nd100x
     * wd_end_later). */
    {
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 20, 512);           /* sector out of range */
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        st = status(&r);
        CHECK((st & ST_ACTIVE) != 0, "address mismatch: still active right after the activate");
        rig_run(&r);
        st = status(&r);
        CHECK((st & ST_ACTIVE) == 0 && (st & ST_ADDR_MISM) != 0 && (st & ST_FINISHED) != 0,
              "address mismatch: ends later through the completion");

        rig_init(&r, 0);
        r.store.attached[0] = false;
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        CHECK((status(&r) & ST_ACTIVE) != 0, "empty unit: still active right after the activate");

        rig_init(&r, 0);
        r.store.read_only[0] = true;
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_WRITE, 0, CW_ACTIVE));
        CHECK((status(&r) & ST_ACTIVE) != 0,
              "write protect: still active right after the activate");
        rig_run(&r);
        CHECK((status(&r) & ST_DISK_FAULT) != 0, "write protect: disk fault at the end");
    }

    /* --- 29. the arm must be on the transfer's cylinder (sec 2.2, 5.5) --- */
    {
        rig_init(&r, 0);
        fill_media(&r, 0);
        fill_media(&r, 1);

        step(&r, 0, 2, true);   /* unit 0's arm to cylinder 2 */
        CHECK(r.wd.cylinder_pos[0] == 2 && r.wd.cylinder_pos[1] == 0,
              "a seek on unit 0 moves unit 0's arm only");

        st = transfer(&r, 0, ND_WD_OP_READ, 0, 0, 0, 0x0100, 512, 0);
        CHECK((st & ST_ADDR_MISM) != 0,
              "unit 0 at cylinder 2: a read of cylinder 0 is address mismatch");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 1u,
                 "nothing found: the block address moves on by the failing sector (W7)");
        CHECK_EQ(r.wd.memory_address, 0x0100, "a mismatch leaves the memory address as loaded");
        CHECK_EQ(r.wd.word_counter, 512, "a mismatch leaves the word count as loaded");

        st = transfer(&r, 0, ND_WD_OP_READ, 2, 0, 5, 0x0100, 512, 0);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0100] == lba28(2, 0, 5),
              "unit 0 at cylinder 2: a read of cylinder 2 returns that block");

        st = transfer(&r, 1, ND_WD_OP_READ, 0, 2, 8, 0x0100, 512, 0);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0100] == ((1u << 12) | lba28(0, 2, 8)),
              "unit 1 is still on cylinder 0 and reads its own media there");
    }

    /* --- 30. several sectors go on to the next head (W3); whole sectors -- */
    {
        uint32_t i;
        rig_init(&r, 0);
        fill_media(&r, 0);

        st = transfer(&r, 0, ND_WD_OP_READ, 0, 0, 8, 0x0100, 1024, 0);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0100] == lba28(0, 0, 8) &&
              r.bus.ram[0x0100 + 512] == lba28(0, 1, 0),
              "two sectors from the last sector of a track: the second is head 1 sector 0");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), (8u + 2u) & 0x1Fu,
                 "after 2 good sectors the block address sector field moved on by 2");
        CHECK_EQ(r.wd.memory_address, 0x0100 + 1024, "memory address = start + word count");
        CHECK_EQ(r.wd.word_counter, 0, "word count ran down to zero");

        st = transfer(&r, 0, ND_WD_OP_READ, 0, 2, 8, 0x0100, 1024, 0);
        CHECK((st & ST_ADDR_MISM) != 0,
              "a transfer that runs off the arm's cylinder ends in address mismatch");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 8u + 1u + 1u,
                 "one sector found, the next not: the block address moved on by 2");
        wreg(&r, R_CONTROL, CW_DEVCLEAR);
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 10u,
                 "device clear then RDAD: register - 1 is the failing sector (SINTRAN IERR)");

        /* A word count that ends inside a sector still reads that sector. */
        for (i = 0; i < 1100u; i++)
            r.bus.ram[0x0800 + i] = 0x5555;
        st = transfer(&r, 0, ND_WD_OP_READ, 0, 1, 1, 0x0800, 600, 0);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0800 + 512] == lba28(0, 1, 2) &&
              r.bus.ram[0x0800 + 599] == lba28(0, 1, 2) && r.bus.ram[0x0800 + 600] == 0x5555,
              "600 words: 512 from the first sector, 88 from the second, nothing after");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 3u, "600 words touch 2 sectors: block address 1 -> 3");

        st = transfer(&r, 0, ND_WD_OP_READ, 0, 1, 1, 0x0800, 100, 0);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0800] == lba28(0, 1, 1) &&
              r.bus.ram[0x0800 + 99] == lba28(0, 1, 1),
              "100 words are read (a short count is not dropped)");

        /* A short write writes the whole sector, zero after the count (W6). */
        for (i = 0; i < 100u; i++)
            r.bus.ram[0x0800 + i] = (uint16_t)(0xA000u + i);
        st = transfer(&r, 0, ND_WD_OP_WRITE, 0, 1, 4, 0x0800, 100, 0);
        CHECK((st & ST_ERRORS) == 0 && media_word(&r, 0, lba28(0, 1, 4), 0) == 0xA000 &&
              media_word(&r, 0, lba28(0, 1, 4), 99) == 0xA000 + 99 &&
              media_word(&r, 0, lba28(0, 1, 4), 100) == 0 &&
              media_word(&r, 0, lba28(0, 1, 4), 511) == 0,
              "a 100-word write fills the rest of the sector with zero");
        CHECK_EQ(media_word(&r, 0, lba28(0, 1, 5), 0), lba28(0, 1, 5),
                 "the next sector is untouched");
    }

    /* --- 31. M2 read parity: no memory cycles, the counters step (W8) ---- */
    {
        rig_init(&r, 0);
        fill_media(&r, 0);
        r.bus.ram[0x0400] = 0xBEEF;
        r.bus.ram[0x0400 + 1023] = 0xCAFE;
        st = transfer(&r, 0, ND_WD_OP_READ_PARITY, 0, 2, 0, 0x0400, 1024, 0);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0400] == 0xBEEF &&
              r.bus.ram[0x0400 + 1023] == 0xCAFE,
              "M2 moves no data to memory (sec 3.4.3)");
        CHECK(r.wd.memory_address == 0x0400 + 1024 && r.wd.word_counter == 0,
              "M2 leaves the memory address at start + word count and the count at 0");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 2u, "M2 moves the block address on by its sectors");
    }

    /* --- 32. M3 compare (sec 3.4.4) --------------------------------------- */
    {
        uint32_t i;
        rig_init(&r, 0);
        fill_media(&r, 0);
        for (i = 0; i < 1024u; i++)
            r.bus.ram[0x0400 + i] = (uint16_t)lba28(0, 0, 3 + i / 512u);

        st = transfer(&r, 0, ND_WD_OP_COMPARE, 0, 0, 3, 0x0400, 1024, 0);
        CHECK((st & ST_ERRORS) == 0, "compare of equal data finds no difference");
        CHECK(r.wd.memory_address == 0x0400 + 1024 && r.wd.word_counter == 0,
              "a clean compare steps the counters through the count");

        r.bus.ram[0x0400 + 700] ^= 1u;
        st = transfer(&r, 0, ND_WD_OP_COMPARE, 0, 0, 3, 0x0400, 1024, 0);
        CHECK((st & ST_CMP_ERR) != 0 && (st & ST_ACTIVE) == 0,
              "one memory bit changed: compare error (status b10)");
        CHECK_EQ(r.wd.memory_address, 0x0400 + 700,
                 "compare error: the memory address stops at the failing word");
        CHECK_EQ(r.wd.word_counter, 1024 - 700,
                 "compare error: the word count holds the words from it on");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 5u,
                 "compare error: the block address still moves on by the whole transfer");
        CHECK_EQ(r.bus.ram[0x0400], lba28(0, 0, 3), "compare writes nothing to memory");

        /* A DMA error in a compare: b11, the address stops at that word. */
        r.bus.ram[0x0400 + 700] ^= 1u;
        r.bus.force_err = true;
        r.bus.force_err_addr = 0x0400 + 10;
        st = transfer(&r, 0, ND_WD_OP_COMPARE, 0, 0, 3, 0x0400, 1024, 0);
        CHECK((st & ST_DMA_ERR) != 0, "a bus error in a compare sets b11");
        CHECK_EQ(r.wd.memory_address, 0x0400 + 10,
                 "a bus error in a compare leaves the address at the failing word");
        r.bus.force_err = false;
    }

    /* --- 33. M5 write format: address fields and the bad track flag ------ */
    {
        uint32_t s;
        rig_init(&r, 0);
        fill_media(&r, 0);
        step(&r, 0, 1, true);   /* arm on cylinder 1 */

        for (s = 0; s < 9u; s++)
        {
            r.bus.ram[0x1000 + 2u * s]      = (uint16_t)(2u | (s == 3u ? 0x10u : 0u));
            r.bus.ram[0x1000 + 2u * s + 1u] = (uint16_t)((1u << 5) | s);
        }
        st = transfer(&r, 0, ND_WD_OP_WRITE_FORMAT, 1, 2, 0, 0x1000, 18, 0);
        CHECK((st & ST_ERRORS) == 0, "Write Format of cylinder 1 head 2 ends without error");
        CHECK(r.wd.memory_address == 0x1000 + 18 && r.wd.word_counter == 0,
              "M5 steps the memory address and word count past the fields");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), (1u << 5), "M5 does not move the block address");
        CHECK_EQ(r.wd.format_count[0], 1, "the non-natural track is kept");

        st = transfer(&r, 0, ND_WD_OP_READ, 1, 2, 3, 0x0100, 512, 0);
        CHECK((st & ST_ADDR_MISM) != 0,
              "the sector with the bad track flag: address mismatch (sec 2.3)");
        st = transfer(&r, 0, ND_WD_OP_READ, 1, 2, 3, 0x0100, 512, CW_BAD_TRACK);
        CHECK((st & ST_ERRORS) == 0 && r.bus.ram[0x0100] == lba28(1, 2, 3),
              "with control word bit 15 the flagged sector is read (sec 3.4)");
        st = transfer(&r, 0, ND_WD_OP_READ, 1, 2, 4, 0x0100, 512, 0);
        CHECK((st & ST_ERRORS) == 0, "an unflagged sector on the same track reads");
        st = transfer(&r, 0, ND_WD_OP_READ, 1, 1, 3, 0x0100, 512, 0);
        CHECK((st & ST_ERRORS) == 0, "the same sector on another head was not formatted");

        /* Sectors numbered 16 and up: no sector 0 on the track any more. */
        for (s = 0; s < 9u; s++)
        {
            r.bus.ram[0x1000 + 2u * s]      = 2u;
            r.bus.ram[0x1000 + 2u * s + 1u] = (uint16_t)((1u << 5) | ((s + 16u) & 0x1Fu));
        }
        (void)transfer(&r, 0, ND_WD_OP_WRITE_FORMAT, 1, 2, 0, 0x1000, 18, 0);
        st = transfer(&r, 0, ND_WD_OP_READ, 1, 2, 0, 0x0100, 512, CW_BAD_TRACK);
        CHECK((st & ST_ADDR_MISM) != 0,
              "a track without the wanted sector address: address mismatch");

        /* Natural fields again: the track reads and is forgotten. */
        for (s = 0; s < 9u; s++)
        {
            r.bus.ram[0x1000 + 2u * s]      = 2u;
            r.bus.ram[0x1000 + 2u * s + 1u] = (uint16_t)((1u << 5) | s);
        }
        (void)transfer(&r, 0, ND_WD_OP_WRITE_FORMAT, 1, 2, 0, 0x1000, 18, 0);
        st = transfer(&r, 0, ND_WD_OP_READ, 1, 2, 3, 0x0100, 512, 0);
        CHECK((st & ST_ERRORS) == 0 && r.wd.format_count[0] == 0,
              "reformatted with natural fields: the track reads and is forgotten");

        /* Write protect stops a format. */
        r.store.read_only[0] = true;
        st = transfer(&r, 0, ND_WD_OP_WRITE_FORMAT, 1, 2, 0, 0x1000, 18, 0);
        CHECK((st & ST_DISK_FAULT) != 0, "Write Format on a read-only pack: disk fault");
        r.store.read_only[0] = false;
    }

    /* --- 34. the format table limit is reported, not silent -------------- */
    {
        unsigned c, h, n = 0;
        uint32_t s;
        rig_init(&r, 0);
        for (c = 0; c < 6u; c++)
        {
            for (h = 0; h < 3u; h++)
            {
                for (s = 0; s < 9u; s++)
                {
                    r.bus.ram[0x1000 + 2u * s]      = (uint16_t)(h | 0x10u);  /* all flagged */
                    r.bus.ram[0x1000 + 2u * s + 1u] = (uint16_t)((c << 5) | s);
                }
                (void)transfer(&r, 0, ND_WD_OP_WRITE_FORMAT, c, h, 0, 0x1000, 18, 0);
                n++;
            }
            step(&r, 0, 1, true);
        }
        CHECK_EQ(n, 18, "18 tracks formatted");
        CHECK_EQ(r.wd.format_count[0], ND_WD_MAX_FORMATTED_TRACKS,
                 "the table holds ND_WD_MAX_FORMATTED_TRACKS tracks");
        CHECK_EQ(r.bus.format_full_traces, 18 - (int)ND_WD_MAX_FORMATTED_TRACKS,
                 "every format that did not fit emitted ND_TRACE_WD_FORMAT_FULL");
    }

    /* --- 35. test mode, the loop of sec 5.4 ------------------------------ */
    {
        uint32_t i;
        rig_init(&r, 0);
        for (i = 01000; i < 02000; i++)
            r.bus.ram[i] = 0;

        /* 13/BLOCK 125252, 14/MEMUP 0, 15/MEMLO 1000, 16/WORDC 1000,
         * 17/CONTR 100254. A 3041 also has bit 13, so 41030 reads 61030. */
        wreg(&r, R_CONTROL, 020);
        wreg(&r, R_LOAD_BLOCK, 0125252);
        wreg(&r, R_LOAD_MA, 0);
        wreg(&r, R_LOAD_MA, 01000);
        wreg(&r, R_LOAD_WC, 01000);
        wreg(&r, R_CONTROL, 0100254);
        rig_run(&r);
        st = status(&r);
        CHECK(r.bus.ram[01000] == 0052525 && r.bus.ram[01001] == 0125252 &&
              r.bus.ram[01776] == 0052525 && r.bus.ram[01777] == 0125252,
              "test mode M0: memory 1000-1777 holds 052525, 125252, ... (sec 5.4)");
        CHECK_EQ(st, 061030, "test mode M0: status 41030, plus bit 13 on a 3041");
        CHECK(r.wd.memory_address == 02000 && r.wd.word_counter == 0,
              "test mode: the counters run through the count");
        CHECK_EQ(rreg(&r, R_READ_BLOCK), 0125252, "test mode does not move the block address");

        wreg(&r, R_CONTROL, 020);
        wreg(&r, R_LOAD_BLOCK, 0125252);
        wreg(&r, R_LOAD_MA, 0);
        wreg(&r, R_LOAD_MA, 01000);
        wreg(&r, R_LOAD_WC, 01000);
        wreg(&r, R_CONTROL, 0114254);
        rig_run(&r);
        CHECK_EQ(status(&r), 061030, "test mode M3 (114254): status still 41030 (+ bit 13)");

        r.bus.ram[01234] ^= 0100;
        wreg(&r, R_CONTROL, 020);
        wreg(&r, R_LOAD_BLOCK, 0125252);
        wreg(&r, R_LOAD_MA, 0);
        wreg(&r, R_LOAD_MA, 01000);
        wreg(&r, R_LOAD_WC, 01000);
        wreg(&r, R_CONTROL, 0114254);
        rig_run(&r);
        CHECK_EQ(status(&r), 063030,
                 "one memory word changed: status 43030 (+ bit 13), compare error");

        /* "the disk drive need not be connected" */
        rig_init(&r, 0);
        r.store.attached[0] = false;
        wreg(&r, R_CONTROL, 020);
        wreg(&r, R_LOAD_MA, 0);
        wreg(&r, R_LOAD_MA, 01000);
        wreg(&r, R_LOAD_WC, 2);
        wreg(&r, R_CONTROL, 0100254);
        rig_run(&r);
        st = status(&r);
        CHECK(r.bus.ram[01000] == 0052525 && r.bus.ram[01001] == 0125252 &&
              (st & ST_DISK_FAULT) == 0,
              "test mode runs with no pack on the unit");
    }

    /* --- 36. drive geometry from the image size (nd100x rule) ------------ */
    {
        rig_init(&r, 0);
        r.store.size[0] = 75497472u;   /* 8 * 9 * 1024 * 1024: the DISC-74-1 */
        (void)transfer(&r, 0, ND_WD_OP_READ, 0, 0, 0, 0x0100, 0, 0);
        CHECK(r.wd.geo_heads == 8 && r.wd.geo_spt == 9 && r.wd.geo_max_cyl == 1024,
              "a 75,497,472-byte image is the Micropolis 1325 (8 heads, 1024 cylinders)");

        r.store.size[0] = 74445000u;   /* ~1.2% short of DT074, as real images are */
        (void)transfer(&r, 0, ND_WD_OP_READ, 0, 0, 0, 0x0100, 0, 0);
        CHECK_EQ(r.wd.geo_heads, 8, "an image up to 2% short of DT074 is still the 1325");

        r.store.size[0] = 14155776u;   /* 3 * 12 * 384 * 1024: DT014 */
        (void)transfer(&r, 0, ND_WD_OP_READ, 0, 0, 0, 0x0100, 0, 0);
        CHECK(r.wd.geo_heads == 3 && r.wd.geo_spt == 12 && r.wd.geo_max_cyl == 384,
              "a DT014-size image is DISC-14MB (3 heads, 12 sectors, 384 cylinders)");

        r.store.size[0] = 1048576u;    /* smaller than every layout */
        (void)transfer(&r, 0, ND_WD_OP_READ, 0, 0, 0, 0x0100, 0, 0);
        CHECK_EQ(r.wd.geo_heads, 8, "an image smaller than every layout gets the 1325");
    }

    /* --- 37. a later control word does not change the running operation -- */
    {
        uint32_t i;
        rig_init(&r, 0);
        fill_media(&r, 0);
        for (i = 0; i < 512u; i++)
            r.bus.ram[0x0400 + i] = (uint16_t)lba28(0, 0, 3);
        (void)status(&r);
        setup_transfer(&r, 0x0400, 0, 3, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_COMPARE, 0, CW_ACTIVE));
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, 0));   /* +5 written mid-operation */
        rig_run(&r);
        CHECK((status(&r) & ST_ERRORS) == 0 && r.wd.memory_address == 0x0400 + 512,
              "the compare latched at activation runs to its end");
    }

    test_drive_times();
    test_registers_after_the_go();
    test_clears_and_commands();
    test_break_in_everywhere();

    printf("=== %d of %d checks passed ===\n", g_checks - g_failures, g_checks);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");
    return g_failures ? 1 : 0;
}
