/**************************************************************************
** ND SMD DISC CONTROLLER (15MHz) core unit tests                        **
**                                                                       **
** Drives nd_smd.c end-to-end against:                                   **
**   - a fake ND bus (RAM + a NON-BLOCKING per-word DMA master, copied   **
**     from test_dma.c) wrapped in a REAL nd_dma_engine, and             **
**   - a fake block backend (an in-RAM SMD "image", copied from          **
**     test_storage.c) wrapped in a REAL nd_storage_queue.               **
**                                                                       **
** Unlike the floppy card there is NO command block: each test loads the **
** controller registers by IOX writes (core address, word count, block  **
** address) and then a GO (control word bit 2). The fake image reports a **
** 38 MB size (5 heads / 18 sectors / 411 cylinders, 1024-byte sectors), **
** so nd_smd picks that geometry; the backing RAM slice is small and all **
** accesses stay at low LBAs inside it.                                  **
**                                                                       **
** It proves:                                                            **
**   - addressing / ident / level for all four thumbwheels, bad reject   **
**   - register multiplexing (CWR bit selects the register meaning)      **
**   - 24-bit core address + word count: one shared flip-flop, the first **
**     write of a pair loads all 24 bits, the second bits 0-15; the       **
**     mass-storage load (one +7 write of 002000) moves 1024 words        **
**   - CHS -> LBA (S as-is): a read at C/H/S=0/1/2 lands the sector at    **
**     LBA 20 (= (0*5+1)*18+2) for the 38MB geometry                     **
**   - M0 read: correct big-endian sectors reach ND RAM (spanning >1 DMA **
**     block so chunking runs); M1 write: ND RAM reaches the image       **
**   - M2 read-parity: the blocks are read and the words counted, NO     **
**     memory transfer; the address ends at start + words; a media      **
**     fault still ends the command not-ready                           **
**   - status: ready after completion; diskUnitNotReady forced with no   **
**     attached disk; illegalLoad when loading a register while active   **
**     or off cylinder, the control word included while active          **
**   - seek: M4/M7 end at once, the drive drops on-cylinder and raises   **
**     it after its seek, M4 gives the seek-complete pulse; M6 waits for **
**     a pulse or times out (b6); M7 clears seekError                    **
**   - transfers end later, through tick(); whole sectors; test mode    **
**     (pattern generator, status 041030); long mode (516 words, ECC);  **
**     Write Format keeps non-natural address fields -> address mismatch **
**   - interrupt only when enabled (Fig. 14: end AND bit 0, or error    **
**     AND bit 1); IDENT returns 017 and clears it                       **
**   - device clear resets state                                         **
**   - M8 run-ECC COMPLETES (does not hang) - the anti-hang divergence   **
**   - MASS autoload (boot): the microcode block-0 -> memory-0 M0 read is  **
**     served end-to-end (no SMD hardware autoload exists)                 **
**   - controller model: ECC (single-write) vs 15MHz SMD (two-write flip-  **
**     flop) word counter; the real single +7 boot write loads 1024 on ECC **
**                                                                       **
** Byte order (verified against the oracle): the image is BIG-ENDIAN, so **
** ND word i == (media[2i] << 8) | media[2i+1].                          **
**                                                                       **
** Prints TB_RESULT: PASS/FAIL.                                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_smd.h"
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

    /* Fault injection: when force_err is set, the DMA word at force_err_addr
     * completes with a BUS ERROR (defaults off - memset-zeroed - so existing
     * tests are unaffected). */
    bool     force_err;
    uint32_t force_err_addr;

    int      irq_calls;
    bool     irq_last_active;
    int      dma_starts;    /* memory cycles the controller asked for */

    /* Trace sink: counts ND_TRACE_SMD_FORMAT_FULL records. */
    int      format_full_traces;
} fake_bus;

static void fk_trace(void *ctx, uint16_t evt, uint32_t a, uint32_t b, uint32_t c)
{
    fake_bus *bus = (fake_bus *)ctx;
    (void)a; (void)b; (void)c;
    if (evt == ND_TRACE_SMD_FORMAT_FULL)
        bus->format_full_traces++;
}

static bool fk_dma_start(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    fake_bus *b = (fake_bus *)ctx;
    if (b->pending)
        return false;
    b->pending  = true;
    b->dma_starts++;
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

    bool err = (b->force_err && b->addr == b->force_err_addr);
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

/* --- Fake SMD image (block backend), from test_storage.c ---------------- *
 * The unit REPORTS a 38 MB size so nd_smd selects the 5/18/411 geometry, but
 * the backing RAM slice is tiny; every test keeps its LBAs inside it. */

#define MEDIA_BYTES   65536
#define UNITS         4
#define ST_LATENCY    2
#define SMD_38MB_BYTES 37877760u  /* 5 heads * 18 spt * 411 cyl * 1024 bytes */

typedef struct
{
    uint8_t  media[UNITS][MEDIA_BYTES];
    uint64_t size[UNITS];
    bool     read_only[UNITS];
    bool     attached[UNITS];

    bool     pending;
    int      latency;
    int      reads;         /* READ_BLOCK requests served */
    int      writes;        /* WRITE_BLOCK requests served */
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

    uint8_t *m = s->media[req->unit];

    /* NOTE: the reported size is 38 MB but the RAM slice is MEDIA_BYTES; guard
     * against a position outside the actual RAM (tests keep LBAs low). */
    switch (req->op)
    {
    case ND_STORAGE_READ_BLOCK:
        s->reads++;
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
        s->writes++;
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
    int u;
    memset(s, 0, sizeof(*s));
    for (u = 0; u < UNITS; u++)
    {
        s->size[u]     = SMD_38MB_BYTES;
        s->attached[u] = true;
    }
}

/* --- Test harness scaffolding ------------------------------------------ */

typedef struct
{
    fake_bus          bus;
    fake_store        store;
    nd_storage_dev    sdev;
    nd_dma_engine     eng;
    nd_storage_queue  queue;
    nd_smd            smd;
    nd_device        *dev;
} rig;

static const uint32_t SBASE = 01540; /* thumbwheel 0 base (octal) */

/* Register offsets. */
enum { R_MEMADDR = 0, R_LOAD_MEM = 1, R_SEEK = 2, R_LOAD_BLOCK = 3,
       R_STATUS = 4, R_CONTROL = 5, R_READ_BLOCK = 6, R_LOAD_WC = 7 };

/* Control-word bit masks. */
#define CW_INT_EN   (1u << 0)
#define CW_ERR_INT  (1u << 1)
#define CW_ACTIVE   (1u << 2)
#define CW_TEST     (1u << 3)
#define CW_DEVCLEAR (1u << 4)
#define CW_CWR      (1u << 15)

/* Status-word bit masks. */
#define ST_ACTIVE   (1u << 2)
#define ST_READY    (1u << 3)
#define ST_INCL_OR  (1u << 4)
#define ST_ILLEGAL  (1u << 5)
#define ST_NOTREADY (1u << 13)
#define ST_ONCYL    (1u << 14)
#define ST_ADDR_MISMATCH (1u << 8)
#define ST_COMPARE  (1u << 10)
#define ST_CHANNEL  (1u << 11)
#define ST_ABNORMAL (1u << 12)

static uint16_t cw(unsigned unit, unsigned opcode, unsigned flags)
{
    return (uint16_t)(flags | ((unit & 7u) << 7) | ((opcode & 0xFu) << 11));
}

static void rig_init(rig *r, uint8_t thumbwheel)
{
    /* The caller's memory may hold anything before init: no field may count on
     * being zero (the request structs' queue marks once did). */
    memset(&r->smd, 0xA5, sizeof(r->smd));
    memset(&r->bus, 0, sizeof(r->bus));
    fake_store_reset(&r->store);

    r->sdev.start = fs_start;
    r->sdev.poll  = fs_poll;
    r->sdev.busy  = fs_busy;
    r->sdev.info  = fs_info;
    r->sdev.ctx   = &r->store;

    nd_dma_engine_init(&r->eng, &FAKE_HAL, &r->bus);
    nd_storage_queue_init(&r->queue, &r->sdev);

    nd_smd_init(&r->smd, thumbwheel, &FAKE_HAL, &r->bus, &r->eng, &r->queue);
    r->dev = nd_smd_device(&r->smd);
}

/* True while any drive is still moving its heads (a seek given by M4/M7). */
static bool rig_drive_seeking(const rig *r)
{
    unsigned u;
    for (u = 0; u < ND_SMD_MAX_UNITS; u++)
        if (r->smd.seek_delay[u] != 0u)
            return true;
    return false;
}

/* One tick of {device, engine, storage}. */
static void rig_tick(rig *r)
{
    r->dev->vt->tick(r->dev);
    nd_dma_engine_tick(&r->eng);
    nd_storage_queue_tick(&r->queue);
}

/* Tick until the phase machine is idle and every drive has stopped seeking. */
static void rig_run(rig *r)
{
    int guard = 0;
    while ((!nd_smd_idle(&r->smd) ||
            !nd_dma_engine_idle(&r->eng) ||
            !nd_storage_queue_idle(&r->queue) ||
            rig_drive_seeking(r)) &&
           guard < 2000000)
    {
        rig_tick(r);
        guard++;
    }
}

static void wreg(rig *r, uint32_t off, uint16_t val)
{
    r->dev->vt->write(r->dev, SBASE + off, val);
}

static uint16_t rreg(rig *r, uint32_t off)
{
    return r->dev->vt->read(r->dev, SBASE + off);
}

/* Load core address / word count / block address (CHS) and leave CWR=0, unit
 * selected, controller idle - ready for a GO. Mirrors the real IOX sequence. */
static void smd_program(rig *r, unsigned unit, uint32_t mem,
                        uint16_t cyl, uint8_t head, uint8_t sector, uint32_t wc)
{
    /* Select the unit, CWR=0 (also presets ready-for-transfer). */
    wreg(r, R_CONTROL, cw(unit, 0, 0));

    /* Core address: two writes (ma_wc_ff): the first loads all 24 bits,
     * the second bits 0-15. */
    wreg(r, R_LOAD_MEM, (uint16_t)((mem >> 16) & 0xFFu));
    wreg(r, R_LOAD_MEM, (uint16_t)(mem & 0xFFFFu));

    /* Word count: two writes, same flip-flop and load as above. */
    wreg(r, R_LOAD_WC, (uint16_t)((wc >> 16) & 0xFFu));
    wreg(r, R_LOAD_WC, (uint16_t)(wc & 0xFFFFu));

    /* Block Address I (head bits 8-15, sector bits 0-7), CWR=0. */
    wreg(r, R_LOAD_BLOCK, (uint16_t)(((uint16_t)head << 8) | sector));

    /* Switch CWR=1, load Block Address II (cylinder), then switch CWR back. */
    wreg(r, R_CONTROL, cw(unit, 0, CW_CWR));
    wreg(r, R_LOAD_BLOCK, cyl);
    wreg(r, R_CONTROL, cw(unit, 0, 0));
}

/* Issue the GO (control word with active + opcode + flags). */
static void smd_go(rig *r, unsigned unit, unsigned opcode, unsigned flags)
{
    wreg(r, R_CONTROL, cw(unit, opcode, CW_ACTIVE | flags));
}

/* Predictable data word for media/mem index i. */
static uint16_t wpat(uint32_t i) { return (uint16_t)(0x1234u + i * 7u); }

/* --- Tests ------------------------------------------------------------- */

static void test_addressing(void)
{
    nd_smd s0, s1, s2, s3, sx;
    fake_bus bus; fake_store store; nd_storage_dev sdev;
    nd_dma_engine eng; nd_storage_queue q;

    printf("test_addressing\n");
    memset(&bus, 0, sizeof(bus));
    fake_store_reset(&store);
    sdev.start = fs_start; sdev.poll = fs_poll; sdev.busy = fs_busy;
    sdev.info = fs_info; sdev.ctx = &store;
    nd_dma_engine_init(&eng, &FAKE_HAL, &bus);
    nd_storage_queue_init(&q, &sdev);

    CHECK(nd_smd_init(&s0, 0, &FAKE_HAL, &bus, &eng, &q), "init tw0");
    nd_device *d0 = nd_smd_device(&s0);
    CHECK_EQ(d0->start_address, 01540, "tw0 start 01540");
    CHECK_EQ(d0->end_address,   01547, "tw0 end 01547");
    CHECK_EQ(d0->ident_code,    017,   "tw0 ident 017");
    CHECK_EQ(d0->int_level,     11,    "tw0 level 11");
    CHECK(nd_device_claims(d0, 01545), "tw0 claims 01545");

    CHECK(nd_smd_init(&s1, 1, &FAKE_HAL, &bus, &eng, &q), "init tw1");
    nd_device *d1 = nd_smd_device(&s1);
    CHECK_EQ(d1->start_address, 01550, "tw1 start 01550");
    CHECK_EQ(d1->end_address,   01557, "tw1 end 01557");
    CHECK_EQ(d1->ident_code,    020,   "tw1 ident 020");

    CHECK(nd_smd_init(&s2, 2, &FAKE_HAL, &bus, &eng, &q), "init tw2");
    nd_device *d2 = nd_smd_device(&s2);
    CHECK_EQ(d2->start_address, 0540, "tw2 start 0540");
    CHECK_EQ(d2->end_address,   0547, "tw2 end 0547");
    CHECK_EQ(d2->ident_code,    023,  "tw2 ident 023");

    CHECK(nd_smd_init(&s3, 3, &FAKE_HAL, &bus, &eng, &q), "init tw3");
    nd_device *d3 = nd_smd_device(&s3);
    CHECK_EQ(d3->start_address, 0550, "tw3 start 0550");
    CHECK_EQ(d3->end_address,   0557, "tw3 end 0557");
    CHECK_EQ(d3->ident_code,    06,   "tw3 ident 06");

    /* Invalid thumbwheel + NULL engine/store rejected. */
    CHECK(!nd_smd_init(&sx, 4, &FAKE_HAL, &bus, &eng, &q), "reject thumbwheel 4");
    CHECK(!nd_smd_init(&sx, 0, &FAKE_HAL, &bus, NULL, &q), "reject NULL dma");
    CHECK(!nd_smd_init(&sx, 0, &FAKE_HAL, &bus, &eng, NULL), "reject NULL store");
}

static void test_register_multiplex(void)
{
    static rig r;
    printf("test_register_multiplex\n");
    rig_init(&r, 0);
    /* Exercises the 15MHz seek-condition discriminator (bit 12), so select the
     * 15MHz card explicitly (it is also the default; the explicit select keeps
     * the test independent of that). */
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);

    /* The status register reads with no unit selected: only not-ready (b13),
     * 020000. It used to read 0 (the oracle's "no disk => return 0"); nd100x
     * reads every controller register whatever the selection. */
    CHECK_EQ(rreg(&r, R_STATUS), 020000, "status with no unit selected: b13 only");

    /* Select unit 0, CWR=0. */
    wreg(&r, R_CONTROL, cw(0, 0, 0));

    /* +2 CWR=0 = seek condition (bit12 isSMD15Mhz set). */
    uint16_t seek = rreg(&r, R_SEEK);
    CHECK(seek & (1u << 12), "seek condition bit12 (15MHz) set, CWR=0");

    /* +4 CWR=0 = status register (has some real bits, not the ECC pattern). */
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_READY, "status ready set after control word, CWR=0");

    /* Switch CWR=1: +2 now reads ECC count (0), +4 reads ECC pattern
     * (bits 11-13 = 1, bit15 = CWR read-back). */
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    CHECK_EQ(rreg(&r, R_SEEK), 0, "ECC count 0 when CWR=1");
    uint16_t ecc = rreg(&r, R_STATUS);
    CHECK_EQ(ecc & (0x7u << 11), (0x7u << 11), "ECC pattern bits 11-13 set, CWR=1");
    CHECK(ecc & (1u << 15), "ECC pattern bit15 = CWR read-back");

    /* Block address multiplex: I with CWR=0, II with CWR=1, read both back. */
    wreg(&r, R_CONTROL, cw(0, 0, 0));           /* CWR=0 */
    wreg(&r, R_LOAD_BLOCK, 0x0A05);             /* Block Address I */
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));      /* CWR=1 */
    wreg(&r, R_LOAD_BLOCK, 123);                /* Block Address II (cylinder) */
    CHECK_EQ(rreg(&r, R_READ_BLOCK), 123, "read Block Address II, CWR=1");
    wreg(&r, R_CONTROL, cw(0, 0, 0));           /* CWR=0 */
    CHECK_EQ(rreg(&r, R_READ_BLOCK), 0x0A05, "read Block Address I, CWR=0");
}

static void test_flipflop_loading(void)
{
    static rig r;
    printf("test_flipflop_loading\n");
    rig_init(&r, 0);
    /* This test is about the 15MHz card's register flip-flop, so select the
     * 15MHz card explicitly (it is also the default). */
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);

    wreg(&r, R_CONTROL, cw(0, 0, 0));  /* select unit 0, CWR=0 */

    /* Core address 0x123456: HI 8 (0x12) then LO 16 (0x3456). */
    wreg(&r, R_LOAD_MEM, 0x0012);
    wreg(&r, R_LOAD_MEM, 0x3456);
    /* Read back: LO 16 first, then HI 8. */
    CHECK_EQ(rreg(&r, R_MEMADDR), 0x3456, "core address LO read first");
    CHECK_EQ(rreg(&r, R_MEMADDR), 0x0012, "core address HI read second");

    /* Word count 0x012000: HI 8 (0x01) then LO 16 (0x2000). */
    wreg(&r, R_LOAD_WC, 0x0001);
    wreg(&r, R_LOAD_WC, 0x2000);
    /* Read word counter via +0 with CWR=1: LO first, then HI. */
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    CHECK_EQ(rreg(&r, R_MEMADDR), 0x2000, "word count LO read first, CWR=1");
    CHECK_EQ(rreg(&r, R_MEMADDR), 0x0001, "word count HI read second, CWR=1");
}

/* The memory address / word count flip-flop of the 15 MHz card (ma_wc_ff,
 * nd_smd.h): one flip-flop for both registers, the first write of a pair loads
 * all 24 bits, the second bits 0-15. From the card 3044 logic diagram
 * (ND-11.020.01, scan page 118), simulated gate by gate in the nd-120
 * repository, Logisim/ND-BUS-DEVICES/SMD-3044. Values are octal. */
static void test_ma_wc_flipflop(void)
{
    static rig r;
    uint32_t i;
    int mism;
    uint16_t rd;
    printf("test_ma_wc_flipflop\n");

    /* ---- the ND-120 mass storage load ('21540&', microcode CSA
     *      002217-002235) from reset: +1 <- 0 twice, +3 <- 0, +7 <- 002000
     *      ONCE, +5 <- 4 (GO, M0, unit 0). One +7 write is the first access
     *      and loads all 24 bits: 00 002000 = 1024 words. */
    rig_init(&r, 0);
    for (i = 0; i < 1025u; i++)
    {
        uint16_t w = wpat(i);
        r.store.media[0][2u * i]      = (uint8_t)(w >> 8);
        r.store.media[0][2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }
    for (i = 0; i < 1025u; i++)
        r.bus.ram[i] = 0xDEADu;
    wreg(&r, R_LOAD_MEM, 0);
    wreg(&r, R_LOAD_MEM, 0);
    wreg(&r, R_LOAD_BLOCK, 0);
    wreg(&r, R_LOAD_WC, 002000);
    CHECK_EQ(r.smd.word_counter, 002000, "MASS: word count bits 0-15 = 002000");
    CHECK_EQ(r.smd.word_counter_hi, 0, "MASS: word count bits 16-23 = 0 (1024 words)");
    CHECK(r.smd.ma_wc_ff, "MASS: the single +7 write leaves the flip-flop at second");
    wreg(&r, R_CONTROL, 000004);
    rig_run(&r);
    mism = 0;
    for (i = 0; i < 1024u; i++)
        if (r.bus.ram[i] != wpat(i)) mism++;
    CHECK_EQ(mism, 0, "MASS: block 0 lands at ND memory 0-1777");
    CHECK_EQ(r.bus.ram[1024], 0xDEADu, "MASS: exactly 1024 words moved");
    CHECK(!r.smd.ma_wc_ff, "MASS: end of transfer resets the flip-flop");

    /* ---- the first write loads all 24 bits ------------------------- */
    rig_init(&r, 0);
    wreg(&r, R_CONTROL, cw(0, 0, 0));
    (void)rreg(&r, R_STATUS);               /* status read -> first access */
    wreg(&r, R_LOAD_WC, 000401);
    CHECK_EQ(r.smd.word_counter_hi, 001, "first +7 write: bits 16-23 = A bits 0-7");
    CHECK_EQ(r.smd.word_counter, 000401, "first +7 write: bits 0-15 = A");
    wreg(&r, R_LOAD_WC, 000123);
    CHECK_EQ(r.smd.word_counter, 000123, "second +7 write: bits 0-15 = A");
    CHECK_EQ(r.smd.word_counter_hi, 001, "second +7 write: bits 16-23 unchanged");
    (void)rreg(&r, R_STATUS);
    wreg(&r, R_LOAD_MEM, 000401);
    CHECK_EQ(r.smd.core_address_hi, 001, "first +1 write: bits 16-23 = A bits 0-7");
    CHECK_EQ(r.smd.core_address, 000401, "first +1 write: bits 0-15 = A");

    /* ---- one flip-flop for both registers, writes and reads ---------- */
    (void)rreg(&r, R_STATUS);
    r.smd.word_counter_hi = 0055;
    wreg(&r, R_LOAD_MEM, 000012);           /* first access */
    wreg(&r, R_LOAD_WC, 000034);            /* second: bits 0-15 only */
    CHECK_EQ(r.smd.core_address_hi, 012, "shared: +1 was the first access");
    CHECK_EQ(r.smd.word_counter, 000034, "shared: +7 after +1 loads bits 0-15");
    CHECK_EQ(r.smd.word_counter_hi, 0055, "shared: +7 after +1 leaves bits 16-23");
    /* Reads have a side effect, so each is taken once into a variable
     * (CHECK_EQ evaluates its argument again when it prints a failure). */
    (void)rreg(&r, R_STATUS);
    rd = rreg(&r, R_MEMADDR);
    CHECK_EQ(rd, 000012, "shared: memory address read = bits 0-15");
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    rd = rreg(&r, R_MEMADDR);
    CHECK_EQ(rd, 0055, "shared: word count read after it = bits 16-23");

    /* ---- the ECC control register does not move the flip-flop ------- */
    wreg(&r, R_CONTROL, cw(0, 0, 0));
    (void)rreg(&r, R_STATUS);
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    wreg(&r, R_LOAD_WC, 0);                 /* ECC control, CWR=1 */
    wreg(&r, R_CONTROL, cw(0, 0, 0));
    wreg(&r, R_LOAD_WC, 001000);
    CHECK_EQ(r.smd.word_counter_hi, 0, "ECC control write leaves the next +7 a first access");
    CHECK_EQ(r.smd.word_counter, 001000, "word count after ECC control write");

    /* ---- the block address and control word do not toggle; a status read
     *      and a device clear reset it ------------------------------------ */
    (void)rreg(&r, R_STATUS);
    r.smd.word_counter_hi = 0066;
    wreg(&r, R_LOAD_MEM, 0);                /* next access is a second */
    wreg(&r, R_LOAD_BLOCK, 0);
    wreg(&r, R_CONTROL, cw(0, 0, 0));
    wreg(&r, R_LOAD_WC, 000777);
    CHECK_EQ(r.smd.word_counter_hi, 0066, "+3 and +5 do not toggle the flip-flop");
    (void)rreg(&r, R_STATUS);               /* status read: reset */
    wreg(&r, R_LOAD_WC, 000402);
    CHECK_EQ(r.smd.word_counter_hi, 002, "after a status read the next +7 is a first access");
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    wreg(&r, R_LOAD_WC, 000403);
    CHECK_EQ(r.smd.word_counter_hi, 003, "after a device clear the next +7 is a first access");
}

static void test_read_transfer(void)
{
    static rig r;
    const uint32_t MEM  = 2000;
    const uint32_t WC   = 1536;      /* 3 sectors, spans >1 DMA block (chunking) */
    const unsigned UNIT = 1;
    /* CHS(0,1,2) -> LBA = (0*5 + 1)*18 + 2 = 20 (S as-is), pos = 20480 bytes. */
    const uint16_t CYL = 0;
    const uint8_t  HEAD = 1, SECTOR = 2;
    const uint32_t EXPECT_LBA = 20;
    const uint32_t POS  = EXPECT_LBA * 1024u;

    printf("test_read_transfer\n");
    rig_init(&r, 0);

    /* Lay a known big-endian pattern at the sector's byte position. */
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(i);
        r.store.media[UNIT][POS + 2u * i]      = (uint8_t)(w >> 8);
        r.store.media[UNIT][POS + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    smd_program(&r, UNIT, MEM, CYL, HEAD, SECTOR, WC);
    smd_go(&r, UNIT, ND_SMD_OP_READ, CW_INT_EN);
    rig_run(&r);

    /* Every word landed in ND RAM, big-endian, word for word -> proves the
     * LBA-20 addressing and the big-endian packing and the chunking. */
    int mism = 0;
    for (uint32_t i = 0; i < WC; i++)
        if (r.bus.ram[MEM + i] != wpat(i)) mism++;
    CHECK_EQ(mism, 0, "M0 read: words in ND RAM match the image at LBA 20");

    /* Status: ready-for-transfer set, active clear, no error. */
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_READY, "status ready after M0 read");
    CHECK(!(st & ST_ACTIVE), "status active clear after M0 read");
    CHECK(!(st & ST_INCL_OR), "status no error after M0 read");

    /* Interrupt raised (enabled), IDENT returns 017 and drops it. */
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "interrupt pending on level 11");
    CHECK(r.bus.irq_last_active, "HAL told to assert the line");
    CHECK_EQ(r.dev->vt->ident(r.dev, 11), 017, "IDENT returns 017 (octal)");
    CHECK_EQ(r.dev->interrupt_bits, 0, "interrupt cleared after IDENT");
}

static void test_write_transfer(void)
{
    static rig r;
    const uint32_t MEM  = 3000;
    const uint32_t WC   = 512;       /* one sector */
    const unsigned UNIT = 0;
    /* CHS(0,0,1) -> LBA = 1, pos = 1024. */
    const uint32_t POS  = 1024;

    printf("test_write_transfer\n");
    rig_init(&r, 0);

    for (uint32_t i = 0; i < WC; i++)
        r.bus.ram[MEM + i] = wpat(1000u + i);

    smd_program(&r, UNIT, MEM, 0 /*cyl*/, 0 /*head*/, 1 /*sector*/, WC);
    smd_go(&r, UNIT, ND_SMD_OP_WRITE, CW_INT_EN);
    rig_run(&r);

    int mism = 0;
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(1000u + i);
        if (r.store.media[UNIT][POS + 2u * i]      != (uint8_t)(w >> 8))   mism++;
        if (r.store.media[UNIT][POS + 2u * i + 1u] != (uint8_t)(w & 0xFF)) mism++;
    }
    CHECK_EQ(mism, 0, "M1 write reached the image big-endian at LBA 1");

    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_READY, "status ready after M1 write");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "interrupt raised after M1 write");
}

/* M2 read parity (ND-11.020.01 "M2: Read parity transfer"): "No data transfer
 * to the computer memory is performed". The card ends an M2 on word count zero
 * (sec 3.7.2), so the words are counted; the address and word counters are one
 * Am2942 chain stepped by the same ENABLE COUNTERS clock (card 3044 sheet 3),
 * so the address ends at start + words, as after an M0. */
static void test_read_parity(void)
{
    static rig r;
    const uint32_t MEM  = 3000;
    const uint32_t WC   = 1536;      /* 3 sectors, spans >1 block (chunking) */
    const unsigned UNIT = 1;
    const uint32_t POS  = 20u * 1024u;   /* CHS(0,1,2) -> LBA 20 */

    printf("test_read_parity\n");
    rig_init(&r, 0);

    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(i);
        r.store.media[UNIT][POS + 2u * i]      = (uint8_t)(w >> 8);
        r.store.media[UNIT][POS + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }
    for (uint32_t i = 0; i < RAM_WORDS; i++)
        r.bus.ram[i] = 0xBEEFu;

    smd_program(&r, UNIT, MEM, 0, 1, 2, WC);
    smd_go(&r, UNIT, ND_SMD_OP_READ_PARITY, CW_INT_EN);
    rig_run(&r);

    int touched = 0;
    for (uint32_t i = 0; i < RAM_WORDS; i++)
        if (r.bus.ram[i] != 0xBEEFu) touched++;
    CHECK_EQ(touched, 0, "M2: ND RAM untouched");
    CHECK_EQ(r.bus.dma_starts, 0, "M2: no memory cycle was asked for");
    CHECK(r.store.reads >= 2, "M2: the blocks were read from the disk");

    uint16_t st = rreg(&r, R_STATUS);       /* also resets the flip-flop */
    CHECK(st & ST_READY, "M2: ready after completion");
    CHECK(!(st & ST_ACTIVE), "M2: active clear after completion");
    CHECK(!(st & ST_INCL_OR), "M2: no error on good data");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M2: interrupt raised");

    /* Address advanced with the count: MEM + WC; word count ran down to 0. */
    CHECK_EQ(rreg(&r, R_MEMADDR), (uint16_t)(MEM + WC), "M2: address = start + words");
    CHECK_EQ(rreg(&r, R_MEMADDR) & 0xFFu, 0, "M2: address bits 16-23 = 0");
    (void)rreg(&r, R_STATUS);
    wreg(&r, R_CONTROL, cw(UNIT, 0, CW_CWR));
    CHECK_EQ(rreg(&r, R_MEMADDR), 0, "M2: word count bits 0-15 = 0");
    CHECK_EQ(rreg(&r, R_MEMADDR) & 0xFFu, 0, "M2: word count bits 16-23 = 0");
}

/* M2 with a media fault: the block cannot be read (LBA 72 is past the fake
 * media), so the command ends through the same error path as an M0 - abnormal
 * completion (b12), the command stops, and no memory cycle is made. b13 stays
 * clear: nd100x's status read shows the unit's own not-ready, which a media
 * fault does not set (suspected nd100x bug, see nd100x BUGS.md). */
static void test_read_parity_fault(void)
{
    static rig r;
    printf("test_read_parity_fault\n");
    rig_init(&r, 0);

    for (uint32_t i = 0; i < RAM_WORDS; i++)
        r.bus.ram[i] = 0xBEEFu;

    smd_program(&r, 0, 3000, 0, 4, 0, 512);
    smd_go(&r, 0, ND_SMD_OP_READ_PARITY, CW_INT_EN | CW_ERR_INT);
    rig_run(&r);

    uint16_t st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_NOTREADY), "M2 fault: b13 not shown (nd100x status read)");
    CHECK(st & ST_ABNORMAL, "M2 fault: abnormal completion (b12)");
    CHECK(!(st & ST_ACTIVE), "M2 fault: command stopped");
    CHECK_EQ(r.smd.phase, ND_SMD_PHASE_IDLE, "M2 fault: phase idle");
    CHECK_EQ(r.bus.dma_starts, 0, "M2 fault: no memory cycle");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M2 fault: error interrupt raised");
}

static void test_disk_not_ready(void)
{
    static rig r;
    printf("test_disk_not_ready\n");
    rig_init(&r, 0);

    /* Pull the disk from unit 2, then select it - status must force bit 13. */
    r.store.attached[2] = false;
    wreg(&r, R_CONTROL, cw(2, 0, 0));
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_NOTREADY, "diskUnitNotReady forced with no attached disk");
}

static void test_illegal_load(void)
{
    static rig r;
    printf("test_illegal_load\n");
    rig_init(&r, 0);

    /* Start an M0 read but do NOT tick the engines: the controller is left
     * active mid-transfer. Loading a register now is an illegal load. */
    smd_program(&r, 0, 2000, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    CHECK(r.smd.active, "controller active mid-transfer");

    wreg(&r, R_LOAD_BLOCK, 0x0102);   /* load block address while active */
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_ILLEGAL, "illegalLoad set when loading a register while active");
    CHECK(st & ST_INCL_OR, "inclusive-or error bit set on illegal load");
    /* DISC-TEMA item 5: the illegal load must NOT abort the transfer - active
     * (b2) stays set and the in-flight read continues. */
    CHECK(st & ST_ACTIVE, "illegal load keeps the controller ACTIVE (DISC-TEMA)");
    CHECK(r.smd.active, "illegal load does not abort the in-flight transfer");

    rig_run(&r); /* the (still-running) transfer completes normally */

    /* illegal-load is per-operation: a fresh GO clears b5. */
    CHECK(r.smd.illegal_load, "illegal_load still latched before the next GO");
    smd_program(&r, 0, 2000, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    CHECK(!r.smd.illegal_load, "illegal_load cleared at the start of the next GO");
    rig_run(&r);
}

/* DISC-TEMA item 6: an illegal (out-of-range) block address must raise BOTH
 * address-mismatch (status b8) and seek-error (seek-condition b11). */
static void test_seek_error_on_illegal_address(void)
{
    static rig r;
    printf("test_seek_error_on_illegal_address\n");
    rig_init(&r, 0);

    /* Cylinder 9999 is well beyond the 38MB geometry (max 411). */
    smd_program(&r, 0, 2000, 9999 /*cyl*/, 0, 0, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);

    uint16_t seek = rreg(&r, R_SEEK);
    CHECK(seek & (1u << 11), "seek-error (seek-cond b11) set on illegal block address");
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & (1u << 8), "address-mismatch (status b8) set on illegal block address");
}

static void test_seek_ops(void)
{
    static rig r;
    printf("test_seek_ops\n");

    /* M4 initiate-seek: completes, sets this unit's seek-complete bit, and
     * CLEARS a pending seek error (the oracle clears it on M4/M6/M7 alike). */
    rig_init(&r, 0);
    r.smd.seek_error = true;                  /* pre-load a seek error */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, CW_INT_EN);
    rig_run(&r);
    CHECK(r.smd.seek_complete_bits & (1 << 0), "M4 sets seek-complete for the unit");
    CHECK(!r.smd.seek_error, "M4 clears the seek error (oracle: M4/M6/M7 all do)");
    CHECK(!r.smd.active, "M4 completes (not active)");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M4 raises interrupt when enabled");

    /* M6 seek-complete-search after an M4 on the unit: it finds the pulse and
     * ALSO clears a pending seek error (oracle SEEK_COMPLETE sets
     * seekError=0; nd100x only when a seek is outstanding). */
    rig_init(&r, 0);
    smd_program(&r, 1, 0, 0, 0, 0, 0);
    smd_go(&r, 1, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    r.smd.seek_error = true;
    smd_go(&r, 1, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_run(&r);
    CHECK(r.smd.on_cylinder[1], "M6 after M4: on-cylinder");
    CHECK(r.smd.seek_complete_bits & (1 << 1), "M6 leaves the unit's seek-complete bit");
    CHECK(!r.smd.seek_error, "M6 clears the seek error (oracle: M4/M6/M7 all do)");
    CHECK(!(rreg(&r, R_STATUS) & (1u << 6)), "M6 with a seek outstanding: no timeout");

    /* M7 return-to-zero: clears the seek error (as do M4/M6, per the oracle). */
    rig_init(&r, 0);
    r.smd.seek_error = true;                 /* pre-load a seek error */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_RETURN_TO_ZERO, 0);
    rig_run(&r);
    CHECK(!r.smd.seek_error, "M7 clears the seek error");
    CHECK(r.smd.on_cylinder[0], "M7 sets on-cylinder");
    uint16_t seek = rreg(&r, R_SEEK);
    CHECK(!(seek & (1u << 11)), "seek condition bit11 (seek error) clear after M7");
}

static void test_no_interrupt_when_disabled(void)
{
    static rig r;
    const uint32_t MEM = 100, WC = 512;
    printf("test_no_interrupt_when_disabled\n");
    rig_init(&r, 0);

    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(i);
        r.store.media[0][1024u + 2u * i]      = (uint8_t)(w >> 8);
        r.store.media[0][1024u + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    /* Read with interrupt DISABLED: data moves, but no interrupt is raised. */
    smd_program(&r, 0, MEM, 0, 0, 1, WC);
    smd_go(&r, 0, ND_SMD_OP_READ, 0 /* no CW_INT_EN */);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[MEM], wpat(0), "data transferred without interrupt enable");
    CHECK_EQ(r.dev->interrupt_bits, 0, "no interrupt when disabled");
    CHECK_EQ(r.dev->vt->ident(r.dev, 11), 0, "IDENT does not answer with no pending int");

    /* Re-run with interrupt enabled; wrong level answers 0, level 11 -> 017. */
    smd_program(&r, 0, MEM, 0, 0, 1, WC);
    smd_go(&r, 0, ND_SMD_OP_READ, CW_INT_EN);
    rig_run(&r);
    CHECK_EQ(r.dev->vt->ident(r.dev, 12), 0, "IDENT on wrong level returns 0");
    CHECK_EQ(r.dev->vt->ident(r.dev, 11), 017, "IDENT on level 11 returns 017");
}

static void test_device_clear(void)
{
    static rig r;
    printf("test_device_clear\n");
    rig_init(&r, 0);

    /* Load some register state, then device-clear it away. */
    smd_program(&r, 0, 0x1234, 5, 1, 2, 300);
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));

    CHECK_EQ(r.smd.core_address, 0, "device clear zeroes core address");
    CHECK_EQ(r.smd.core_address_hi, 0, "device clear zeroes core address HI");
    CHECK_EQ(r.smd.word_counter, 0, "device clear zeroes word counter");
    CHECK_EQ(r.smd.block_address_i, 0, "device clear zeroes block address I");
    CHECK_EQ(r.smd.block_address_ii, 0, "device clear zeroes block address II");
    CHECK_EQ(r.smd.seek_complete_bits & 0xFF, 0, "device clear raises no seek-complete");
    CHECK(!r.smd.active, "device clear clears active");

    uint16_t st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_READY), "device clear clears ready-for-transfer");
}

static void test_m8_completes(void)
{
    static rig r;
    printf("test_m8_completes\n");
    rig_init(&r, 0);

    /* M8 run-ECC: the oracle queues NO completion (a real guest would hang).
     * Our port MUST complete: ready set, active clear, interrupt raised. */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_RUN_ECC, CW_INT_EN);
    rig_run(&r);

    CHECK_EQ(r.smd.phase, ND_SMD_PHASE_IDLE, "M8 returns to IDLE (does not hang)");
    CHECK(!r.smd.active, "M8 clears active (does not hang)");
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_READY, "M8 sets ready-for-transfer");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M8 raises interrupt when enabled");
}

/* Fill the media at byte position POS with wpat(0..words-1), big-endian. */
static void put_pattern(rig *r, unsigned unit, uint32_t pos, uint32_t words)
{
    for (uint32_t i = 0; i < words; i++)
    {
        uint16_t w = wpat(i);
        r->store.media[unit][pos + 2u * i]      = (uint8_t)(w >> 8);
        r->store.media[unit][pos + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }
}

/* M3 (ND-11.020.01): the disk block is compared with ND memory, one memory
 * read per word, nothing written to memory; a mismatch sets compare error
 * (b10) and the command still runs to the word count. The address and word
 * counters step as in M0. SINTRAN sends an M3 after its first read and treats
 * a compare that does not step the counters as failed (start-up TRANSFER
 * ERROR). */
static void test_m3_compare(void)
{
    static rig r;
    const uint32_t MEM = 100, WC = 1536;   /* 3 sectors: 1024 + 512 words */
    printf("test_m3_compare\n");
    rig_init(&r, 0);

    put_pattern(&r, 0, 2u * 1024u, WC);    /* CHS (0,0,2) -> LBA 2 */
    for (uint32_t i = 0; i < WC; i++) r.bus.ram[MEM + i] = wpat(i);

    smd_program(&r, 0, MEM, 0, 0, 2, WC);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, 0);
    rig_run(&r);

    uint16_t st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_ACTIVE), "M3: not active at the end");
    CHECK(st & ST_READY, "M3: ready at the end");
    CHECK(!(st & ST_COMPARE), "M3: no compare error on equal data");
    CHECK(!(st & ST_INCL_OR), "M3: no error on equal data");
    int changed = 0;
    for (uint32_t i = 0; i < WC; i++)
        if (r.bus.ram[MEM + i] != wpat(i)) changed++;
    CHECK_EQ(changed, 0, "M3 writes nothing to ND memory");
    CHECK_EQ(r.smd.core_address, MEM + WC, "M3 steps the core address by the words compared");
    CHECK_EQ(r.smd.word_counter, 0, "M3 word counter ends at 0");

    /* one wrong bit in the second block */
    r.bus.ram[MEM + 1200] ^= 0x0100;
    smd_program(&r, 0, MEM, 0, 0, 2, WC);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, 0);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_COMPARE, "M3 mismatch: compare error b10 set");
    CHECK(st & ST_INCL_OR, "M3 mismatch: error OR b4 set");
    CHECK(!(st & ST_ACTIVE), "M3 mismatch: command still ends");
    /* nd100x stops at the first difference, the counters on that word. */
    CHECK_EQ(r.smd.core_address, MEM + 1200, "M3 mismatch: stops at the differing word");
    CHECK_EQ(r.smd.word_counter, WC - 1200, "M3 mismatch: words left from that word");
}

/* M2: the words are read and counted, no memory cycle is made, the address
 * counter steps with the word counter. */
static void test_m2_counts(void)
{
    static rig r;
    const uint32_t MEM = 100, WC = 1536;
    printf("test_m2_counts\n");
    rig_init(&r, 0);

    put_pattern(&r, 0, 2u * 1024u, WC);
    for (uint32_t i = 0; i < WC; i++) r.bus.ram[MEM + i] = 0xBEEF;

    smd_program(&r, 0, MEM, 0, 0, 2, WC);
    smd_go(&r, 0, ND_SMD_OP_READ_PARITY, 0);
    rig_run(&r);

    int changed = 0;
    for (uint32_t i = 0; i < WC; i++)
        if (r.bus.ram[MEM + i] != 0xBEEF) changed++;
    CHECK_EQ(changed, 0, "M2 writes nothing to ND memory");
    CHECK_EQ(r.smd.core_address, MEM + WC, "M2 steps the core address with the word counter");
    CHECK_EQ(r.smd.word_counter, 0, "M2 word counter ends at 0");
    CHECK(!(rreg(&r, R_STATUS) & ST_ACTIVE), "M2 not active at the end");
}

/* C/H/S range: every part on its own. The head used to be compared with the
 * cylinder limit and the cylinder limit itself passed. 38 MB geometry (what
 * the fake store reports): 5 heads, 18 sectors, 411 cylinders. */
static void test_range_check(void)
{
    static rig r;
    printf("test_range_check\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 0, 0, 5, 0, 0);          /* head 5 of 0-4 */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_ADDR_MISMATCH, "head 5: address mismatch b8");
    CHECK(st & ST_ABNORMAL, "head 5: abnormal completion b12");
    CHECK(!(st & ST_ACTIVE), "head 5: not active");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    st = rreg(&r, R_STATUS);
    CHECK(!(st & (ST_ADDR_MISMATCH | ST_ABNORMAL)), "device clear drops b8 and b12");

    smd_program(&r, 0, 0, 411, 0, 0, 0);        /* cylinder 411 of 0-410 */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "cylinder 411: address mismatch b8");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 0, 0, 0, 18, 0);         /* sector 18 of 0-17 */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "sector 18: address mismatch b8");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 0, 410, 4, 17, 0);       /* the last legal address */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_ADDR_MISMATCH), "last legal C/H/S: no address mismatch");
    CHECK(!(st & ST_ABNORMAL), "last legal C/H/S: no abnormal completion");
}

/* Only a seek raises seek-complete (ND-11.020.01, seek condition bits 0-3:
 * "only set if an initiate seek command for that unit has first been issued",
 * "will last until a transfer command is given"). */
static void test_seek_complete_rules(void)
{
    static rig r;
    printf("test_seek_complete_rules\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    CHECK(r.smd.seek_complete_bits & 1, "M4 raises seek-complete");

    smd_program(&r, 0, 0, 0, 0, 1, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK_EQ(r.smd.seek_complete_bits & 0xFF, 0, "a transfer ends seek-complete");

    smd_program(&r, 1, 0, 0, 0, 0, 0);
    smd_go(&r, 1, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    CHECK_EQ(r.smd.seek_complete_bits & 0xFF, 3, "seeks on units 0 and 1 keep both bits");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    CHECK_EQ(r.smd.seek_complete_bits & 0xFF, 3, "device clear leaves the bits alone");
    r.smd.seek_complete_bits = 0;
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    CHECK_EQ(r.smd.seek_complete_bits & 0xFF, 0, "device clear raises no seek-complete");
}

/* A transfer that fails part way: the first block already reached memory, so
 * the address counter is at start + 1024 and the word counter at 512 (of
 * 1536), not the values loaded before the GO. Abnormal completion (b12) is
 * set; not-ready (b13) is not shown, as nd100x's status read. The fake media is 64 KB: LBA 62 + 3072 bytes runs
 * off the end in the second block. */
static void test_failed_transfer_progress(void)
{
    static rig r;
    const uint32_t MEM = 100, WC = 1536;
    printf("test_failed_transfer_progress\n");
    rig_init(&r, 0);

    smd_program(&r, 0, MEM, 0, 3, 8, WC);       /* CHS (0,3,8) -> LBA 62 */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);

    uint16_t st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_NOTREADY), "failed transfer: b13 not shown (nd100x)");
    CHECK(st & ST_ABNORMAL, "failed transfer: abnormal completion b12");
    CHECK(!(st & ST_ACTIVE), "failed transfer: not active");
    CHECK_EQ(r.smd.core_address, MEM + 1024, "failed transfer: core address = start + words moved");
    CHECK_EQ(r.smd.word_counter, WC - 1024, "failed transfer: word counter = words not moved");
}


/* Items taken from nd100x, not from the SMD manual: on-cylinder (b14) is not
 * forced on by a control word, and illegal load (b5) is per operation. */
static void test_oncyl_and_illegal_per_op(void)
{
    static rig r;
    printf("test_oncyl_and_illegal_per_op\n");
    rig_init(&r, 0);

    CHECK(r.smd.on_cylinder[0], "powered-up drive is on cylinder");

    /* an address error does not move the heads */
    smd_program(&r, 0, 0, 0, 5, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.address_mismatch, "head 5 rejected");
    CHECK(rreg(&r, R_STATUS) & ST_ONCYL, "an address error leaves on-cylinder b14 set");

    /* only a seek puts it back: pull it off, a control word must not force it */
    r.smd.on_cylinder[0] = false;
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    CHECK(!(rreg(&r, R_STATUS) & ST_ONCYL), "a control word does not force on-cylinder");
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_RETURN_TO_ZERO, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ONCYL, "M7 puts the drive back on cylinder");

    /* illegal load while active, then the next GO starts clean */
    smd_program(&r, 0, 2000, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    wreg(&r, R_LOAD_BLOCK, 0x0102);              /* illegal: active */
    rig_run(&r);
    smd_program(&r, 0, 2000, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(!(rreg(&r, R_STATUS) & ST_ILLEGAL), "illegal load (b5) is cleared by the next GO");
}

/* Geometry follows the image size: the largest table entry that fits INSIDE the
 * image. The SINTRAN 75 MB image is 78,643,200 bytes, more than the 75 MB
 * drive (75,847,680) but less than the 150 MB drive; it must stay 5 heads, as
 * ND_SMD.v and the manual's 36,945-page figure have it. */
static void test_geometry_by_size(void)
{
    static rig r;
    printf("test_geometry_by_size\n");

    rig_init(&r, 0);
    r.store.size[0] = 78643200u;                /* padded 75 MB image */
    smd_program(&r, 0, 0, 0, 5, 0, 0);          /* head 5: legal only with 10 heads */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "78,643,200 bytes: 5 heads (head 5 rejected)");
    CHECK(r.smd.geo_max_cyl == 823u, "78,643,200 bytes: 823 cylinders");

    rig_init(&r, 0);
    r.store.size[0] = 75847680u;                /* exactly 75 MB */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 5u, "75,847,680 bytes: 5 heads");

    rig_init(&r, 0);
    r.store.size[0] = 151695360u;               /* exactly 150 MB */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 10u, "151,695,360 bytes: 10 heads");

    rig_init(&r, 0);
    r.store.size[0] = 151695360u + 2818048u;    /* 150 MB padded */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 10u, "150 MB padded: still 10 heads");

    /* Another pack in the same drive: the controller keeps the geometry of the
     * last command only as long as the size is the same. */
    r.store.size[0] = 75847680u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 5u, "150 MB pack changed for a 75 MB one: 5 heads");

    /* nd100x's old size window: more than 16 MiB up to 32 MiB is the 150 MB
     * layout (smd_disk_type_for_size). It used to be the smallest entry. */
    rig_init(&r, 0);
    r.store.size[0] = 20u * 1024u * 1024u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 10u && r.smd.geo_max_cyl == 823u, "20 MiB: nd100x window, 150 MB");

    /* Smaller than every layout and outside the windows: the 75 MB drive. */
    rig_init(&r, 0);
    r.store.size[0] = 10u * 1024u * 1024u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 5u && r.smd.geo_max_cyl == 823u, "10 MiB: nothing fits, 75 MB");

    /* A file exactly one non-default layout long is that layout: DT135,
     * 10 heads 17 sectors 823 cylinders. */
    rig_init(&r, 0);
    r.store.size[0] = 10u * 17u * 823u * 1024u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 10u && r.smd.geo_spt == 17u, "exact DT135 size: DT135");

    /* Between layouts: the default of the largest class that fits. A DT135
     * file plus 8 KB is no longer an exact match, so the 75 MB default. */
    rig_init(&r, 0);
    r.store.size[0] = 10u * 17u * 823u * 1024u + 8192u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 5u && r.smd.geo_spt == 18u, "DT135 + 8 KB: largest default (75 MB)");

    /* 0x33900000 bytes or more: nd100x's window for the 825 MB XMD. */
    rig_init(&r, 0);
    r.store.size[0] = 0x33900000u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 16u && r.smd.geo_spt == 44u && r.smd.geo_max_cyl == 1024u,
          "0x33900000 bytes: 825 MB XMD");

    /* An Eagle-sized image (20 * 24 * 842 sectors): nd100x never picks the
     * Eagle by size, so it is the largest default that fits, DT288
     * (suspected nd100x bug, see nd100x BUGS.md and SMD_LAYOUTS). */
    rig_init(&r, 0);
    r.store.size[0] = 20u * 24u * 842u * 1024u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 19u && r.smd.geo_spt == 18u && r.smd.geo_max_cyl == 823u,
          "Eagle-sized image: DT288, as nd100x");

    /* An exact 825 MB XMD image is under nd100x's 0x33900000 window, so it
     * too is the largest default that fits: DT450. */
    rig_init(&r, 0);
    r.store.size[0] = 16u * 44u * 1024u * 1024u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 24u && r.smd.geo_spt == 26u && r.smd.geo_max_cyl == 711u,
          "XMD-sized image: DT450, as nd100x");
}

/* M9 SELECT_RELEASE: the oracle returns with NO completion (a real guest would
 * HANG) and nulls the drive selection. Our port MUST complete AND null the
 * selection - the anti-hang divergence, mirroring test_m8_completes for M8. */
static void test_select_release_no_hang(void)
{
    static rig r;
    printf("test_select_release_no_hang\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 0, 0, 0, 0, 0);       /* selects the unit */
    CHECK(r.smd.disk_selected, "unit selected before M9");

    smd_go(&r, 0, ND_SMD_OP_SELECT_RELEASE, CW_INT_EN);
    rig_run(&r);

    CHECK(!r.smd.active, "M9 clears active (does not hang)");
    CHECK_EQ(r.smd.phase, ND_SMD_PHASE_IDLE, "M9 returns to IDLE (does not hang)");
    CHECK(!r.smd.disk_selected, "M9 nulls the drive selection");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M9 raises interrupt when enabled");
    /* NB: not asserting ST_READY here - after releasing the drive the status
     * register reads back NOT ready (even though smd_read_end sets the internal
     * ready_for_transfer flag). That is plausibly correct for a release op, but
     * it is an oracle-truth question, so this test does not pin it. */
}

/* Codes 10-15 are not defined (ND-11.020.01 sec 2.6). As nd100x (execute_go,
 * "default: break") the GO does nothing and never ends: the controller stays
 * active, no interrupt, until a device clear (suspected nd100x bug, see nd100x
 * BUGS.md). */
static void test_undefined_opcodes_stay_active(void)
{
    static rig r;
    unsigned op;
    printf("test_undefined_opcodes_stay_active\n");

    for (op = 10u; op <= 15u; op++)
    {
        rig_init(&r, 0);
        smd_program(&r, 0, 0, 0, 0, 0, 0);
        smd_go(&r, 0, op, CW_INT_EN | CW_ERR_INT);
        rig_run(&r);
        /* Well past the end delay and the M6 search timeout. */
        for (uint32_t t = 0; t < 300000u; t++)
            rig_tick(&r);

        CHECK(rreg(&r, R_STATUS) & ST_ACTIVE, "undefined opcode: stays active");
        CHECK(r.smd.active, "undefined opcode: core active");
        CHECK_EQ(r.dev->interrupt_bits, 0, "undefined opcode: no interrupt");

        /* A device clear (bit 4) still recovers the controller. */
        wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
        CHECK(!(rreg(&r, R_STATUS) & ST_ACTIVE), "undefined opcode: device clear ends it");
    }
}

/* A BUS ERROR partway through a READ's DMA-to-memory phase must END the request
 * cleanly (READ_ERROR: unit not-ready, error interrupt, back to IDLE) and never
 * hang - the error-isolation the concurrency design relies on. This path
 * (smd_dma_complete: req->error -> smd_handle_error) had no coverage because the
 * fake bus never faulted. */
static void test_dma_error_isolation(void)
{
    static rig r;
    const uint32_t MEM = 200, WC = 64;
    printf("test_dma_error_isolation\n");
    rig_init(&r, 0);

    for (uint32_t i = 0; i < WC; i++)        /* real disk data to read back */
    {
        uint16_t w = wpat(i);
        r.store.media[0][1024u + 2u * i]      = (uint8_t)(w >> 8);
        r.store.media[0][1024u + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    /* Fault the 4th DMA word (well inside the first block). */
    r.bus.force_err      = true;
    r.bus.force_err_addr = MEM + 3u;

    smd_program(&r, 0, MEM, 0, 0, 1, WC);
    smd_go(&r, 0, ND_SMD_OP_READ, CW_ERR_INT);   /* error interrupt enabled */
    rig_run(&r);

    CHECK(!r.smd.active, "DMA bus error clears active (no hang)");
    CHECK_EQ(r.smd.phase, ND_SMD_PHASE_IDLE, "DMA bus error returns to IDLE");
    /* ND-11.020.01 sec 2.5: status bit 11 is "FIFO over/underrun or ND-100 Bus
     * error"; sec 3.7.1 has it in bit 4; sec 3.7.2 does not have it among the
     * abnormal ends, so the word is lost and the transfer runs on. */
    {
        uint16_t st = rreg(&r, R_STATUS);
        CHECK(st & ST_CHANNEL, "M0 bus error: b11");
        CHECK(!(st & ST_ABNORMAL), "M0 bus error: no abnormal completion (sec 3.7.2)");
        CHECK(st & ST_INCL_OR, "M0 bus error: in bit 4 (sec 3.7.1)");
    }
    CHECK_EQ(r.smd.core_address, MEM + WC, "M0 bus error: the counters step past the word");
    CHECK_EQ(r.smd.word_counter, 0, "M0 bus error: the transfer runs to its end");
    CHECK_EQ(r.bus.ram[MEM + 2u], wpat(2), "M0 bus error: the word before is written");
    CHECK_EQ(r.bus.ram[MEM + 4u], wpat(4), "M0 bus error: the word after is written");
    CHECK_EQ(r.dev->interrupt_bits, 0,
             "M0 bus error: no interrupt with only bit 1 set");
    CHECK_EQ(r.bus.ram[MEM + 3u], 0, "the faulting word never reached ND memory");

    /* M1: a failed memory read ends the operation with b11 and b12, the counters
     * on the failing word (nd100x handle_error(READ_ERROR) + finish_operation;
     * its b13 is overwritten by the status read). */
    rig_init(&r, 0);
    r.bus.force_err      = true;
    r.bus.force_err_addr = MEM + 5u;
    smd_program(&r, 0, MEM, 0, 0, 1, WC);
    smd_go(&r, 0, ND_SMD_OP_WRITE, CW_INT_EN);
    rig_run(&r);
    {
        uint16_t st = rreg(&r, R_STATUS);
        CHECK(st & ST_ABNORMAL, "M1 bus error: abnormal completion b12");
        CHECK((st & ST_CHANNEL) && (st & ST_INCL_OR), "M1 bus error: b11, and so b4");
        CHECK(!(st & ST_NOTREADY), "M1 bus error: not b13");
        CHECK(!(st & ST_ACTIVE), "M1 bus error: ended");
    }
    CHECK_EQ(r.smd.core_address, MEM + 5u, "M1 bus error: address on the failing word");
    CHECK_EQ(r.smd.word_counter, WC - 5u, "M1 bus error: words left from it");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M1 bus error: end interrupt (bit 0)");

    /* M3: a failed memory read is a compare error with b12 (nd100x). */
    rig_init(&r, 0);
    put_pattern(&r, 0, 1024u, WC);               /* the disk side equals memory */
    for (uint32_t i = 0; i < WC; i++) r.bus.ram[MEM + i] = wpat(i);
    r.bus.force_err      = true;
    r.bus.force_err_addr = MEM + 7u;
    smd_program(&r, 0, MEM, 0, 0, 1, WC);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, 0);
    rig_run(&r);
    {
        uint16_t st = rreg(&r, R_STATUS);
        CHECK(st & ST_COMPARE, "M3 bus error: compare error b10");
        CHECK(st & ST_ABNORMAL, "M3 bus error: abnormal completion b12");
        CHECK(st & ST_CHANNEL, "M3 bus error: b11");
    }
    CHECK_EQ(r.smd.core_address, MEM + 7u, "M3 bus error: address on the failing word");

    /* M5: a failed field read is taken as 0 and the fetch goes on (nd100x
     * "v < 0 ? 0 : v"). Natural fields of C0 H1 with word 3 failing: that word
     * (sector 1's head/sector word, 0x0101) reads as 0, so the track is kept. */
    rig_init(&r, 0);
    for (uint32_t i = 0; i < 18u; i++)
    {
        r.bus.ram[MEM + 2u * i]      = 0;
        r.bus.ram[MEM + 2u * i + 1u] = (uint16_t)((1u << 8) | i);
    }
    r.bus.force_err      = true;
    r.bus.force_err_addr = MEM + 3u;
    smd_program(&r, 0, MEM, 0, 1, 0, 36);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    rig_run(&r);
    CHECK((rreg(&r, R_STATUS) & (ST_CHANNEL | ST_ABNORMAL)) == ST_CHANNEL,
          "M5 bus error: b11, a normal end");
    CHECK_EQ(r.smd.format_count, 1, "M5 bus error: the track is kept (word read as 0)");
    CHECK(r.smd.formats[0].field[1][1] == 0 && r.smd.formats[0].field[2][1] == 0x0102u,
          "M5 bus error: the failing word is 0, the next one is fetched");
}

/* MASS-storage AUTOLOAD (boot) contract.
 *
 * There is NO special hardware autoload on the SMD - unlike the floppy's
 * `1560&` PIO byte server, booting from an SMD is driven entirely by the
 * ND-120 CPU microcode ("MASS storage load" path), which just programs the
 * ORDINARY registers to do a single M0-Read of block 0 into physical memory
 * address 0, then starts the CPU at 0. So the controller only has to serve a
 * normal M0 read - which the tests above already exercise. This test pins the
 * SPECIFIC boot parameters end-to-end so a regression that broke booting (e.g.
 * block-0 addressing, the zero core address, or the 1024-word/2-sector count)
 * would be caught here rather than only on real hardware.
 *
 * The register sequence mirrors the microcode MASS path
 *   (nd-120/Code/Microcode/nd-120-delilah-L-from-K.uc, label MASS: 5870-5957):
 *     IOX N+1 = 0  (core address, HI then LO)  -> DMA target = phys addr 0
 *     IOX N+3 = 0  (block address I: head/sector 0; cylinder defaults 0) -> LBA 0
 *     IOX N+7 = 2000 oct = 1024 (word counter)  -> one ND page = two sectors
 *     IOX N+5 = 4  (control word: Active + M0)   -> GO, read transfer
 *     poll IOX N+4 bit 2 (Active) until clear, then START at 0.
 *
 * WORD-COUNTER WRITE COUNT:
 *   The delilah MASS boot microcode writes the WORD COUNTER (N+7) only ONCE with
 *   002000 oct. The 15MHz SMD word counter is "increased from 16 to 24 bits ...
 *   loaded by two successive instructions" (ND-11.020.01 sec.2.8), but on the
 *   card the FIRST write of a pair loads all 24 bits (bits 16-23 from A bits
 *   0-7, bits 0-15 from A; card 3044 logic diagram, ND-11.020.01 scan page 118;
 *   see test_ma_wc_flipflop). So a single write of 002000 gives 00 002000 =
 *   1024 words on the 15MHz card too. (An earlier reading here took the first
 *   write as "HI byte only", which made it a zero-length boot.) The OLDER ECC
 *   disk controller
 *   loads both the core address and the word counter in a SINGLE write: its own
 *   IOX examples (ND-11.013.01A EN sec.8.1) show "LDA WC / IOX WC" and "IOX LCA"
 *   as single loads, with the word count range 1-2000B (16-bit). The ECC card
 *   answers the SAME IOX base/ident as the 15MHz SMD (that manual's sec: IOX
 *   1550, ident 20), i.e. 1540/1550 is one slot served by either generation.
 *
 *   So the mass-storage boot works on both cards, which nd_smd models via
 *   nd_smd_set_controller / has_flipflops (default 15MHz flip-flop card;
 *   ND_SMD_CTRL_ECC_DISC = single-write). This test uses the 15MHz model and the
 *   documented two-write contract (the SINTRAN driver sequence);
 *   test_mass_autoload_ecc below replays the REAL single +7 boot write against
 *   the ECC model, and test_15mhz_single_write_loads_24_bits the same write on
 *   the 15MHz card. nd100x gates LoadWordCounter on hasFlipFlops the same way. */
static void test_mass_autoload(void)
{
    static rig r;
    const unsigned UNIT = 0;
    const uint32_t MEM  = 0;      /* boot block lands at physical address 0    */
    const uint32_t WC   = 1024;   /* 2000 oct = one ND page = two 512w sectors */
    /* CHS(0,0,0) -> LBA 0, byte position 0 (return-to-zero boot block). */
    const uint32_t POS  = 0;

    printf("test_mass_autoload\n");
    rig_init(&r, 0);
    /* This test drives the documented TWO-write SINTRAN driver sequence on the
     * 15MHz card, selected explicitly (it is also the default;
     * test_mass_autoload_ecc covers the single +7 boot write on the ECC model). */
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);

    /* Lay a distinctive big-endian "boot block" at block 0 of unit 0. */
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(0xB007u + i);
        r.store.media[UNIT][POS + 2u * i]      = (uint8_t)(w >> 8);
        r.store.media[UNIT][POS + 2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    /* Program exactly the boot parameters (documented two-write contract) and
     * GO with M0 read - no interrupt enable, the microcode polls status bit 2. */
    smd_program(&r, UNIT, MEM, 0 /*cyl*/, 0 /*head*/, 0 /*sector*/, WC);
    smd_go(&r, UNIT, ND_SMD_OP_READ, 0);
    rig_run(&r);

    /* The whole boot block reached ND memory starting at address 0, word for
     * word, big-endian - this is what the CPU then autostarts into at 0. */
    int mism = 0;
    for (uint32_t i = 0; i < WC; i++)
        if (r.bus.ram[MEM + i] != wpat(0xB007u + i)) mism++;
    CHECK_EQ(mism, 0, "MASS autoload: 1024-word boot block lands at ND memory 0");

    /* The very first boot word is at physical address 0 (the CPU's start). */
    CHECK_EQ(r.bus.ram[0], wpat(0xB007u), "boot word 0 is at physical address 0");

    /* Core address advanced by exactly the words moved (0 -> 1024): confirms a
     * full-length transfer ran, not a truncated/zero-length one. */
    CHECK_EQ(r.smd.core_address, WC, "core address advanced by the 1024 words read");

    /* The controller polls clean: ready set, active clear, no error - which is
     * exactly what the microcode's status-bit-2 poll waits for before START. */
    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_READY, "status ready after boot read (microcode poll released)");
    CHECK(!(st & ST_ACTIVE), "status active clear after boot read");
    CHECK(!(st & ST_INCL_OR), "status no error after boot read");
}

/* MASS autoload on the ECC (single-write, no-flip-flop) controller.
 *
 * This replays the ND-120 delilah MASS boot microcode VERBATIM - including the
 * word counter written to N+7 exactly ONCE - against the ECC controller model
 * (nd_smd_set_controller(ND_SMD_CTRL_ECC_DISC)). On this card the single +7
 * write loads the full 16-bit count, so the boot transfers 1024 words. This is
 * the faithful boot-contract test on that card (test_mass_autoload above uses the
 * two-write SINTRAN driver sequence on the default 15MHz model). Primary sources:
 * ND-11.013.01A EN sec.8.1 (ECC single-write LDA WC/IOX WC, IOX LCA);
 * nd-120-delilah-L-from-K.uc MASS: 5870-5957 (the single +7 IOXG at :5909). */
static void test_mass_autoload_ecc(void)
{
    static rig r;
    const unsigned UNIT = 0;
    const uint32_t WC   = 1024;   /* 2000 oct = one ND page = two 512w sectors */

    printf("test_mass_autoload_ecc\n");
    rig_init(&r, 0);

    /* Select the ECC controller model: no register-load flip-flops. */
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_ECC_DISC);
    CHECK(!nd_smd_has_flipflops(&r.smd), "ECC controller reports no flip-flops");

    /* Distinctive big-endian boot block at block 0 (LBA 0, byte position 0). */
    for (uint32_t i = 0; i < WC; i++)
    {
        uint16_t w = wpat(0xEC00u + i);
        r.store.media[UNIT][2u * i]      = (uint8_t)(w >> 8);
        r.store.media[UNIT][2u * i + 1u] = (uint8_t)(w & 0xFFu);
    }

    /* The microcode MASS register writes, VERBATIM (each IOX exactly as issued):
     *   N+1 = 0, N+1 = 0   (core address; two writes, both 0 -> addr 0)
     *   N+3 = 0            (block address I: head/sector 0; cylinder II stays 0)
     *   N+7 = 002000       (word counter: ONE write = 1024 on this single-write card)
     *   N+5 = GO, M0 read
     * No smd_program() here - that helper does the two-write driver sequence; the
     * whole point is to prove the SINGLE +7 write loads the full count. */
    wreg(&r, R_CONTROL, cw(UNIT, 0, 0));     /* select unit 0, CWR=0            */
    wreg(&r, R_LOAD_MEM, 0);                 /* core address (single write)     */
    wreg(&r, R_LOAD_MEM, 0);                 /* microcode writes N+1 twice      */
    wreg(&r, R_LOAD_BLOCK, 0);               /* block address I = 0             */
    wreg(&r, R_LOAD_WC, 02000);              /* WORD COUNTER: ONE write = 1024  */

    /* The single write really loaded the full count (the crux of the whole boot). */
    CHECK_EQ(r.smd.word_counter, WC, "ECC: single +7 write loads full 1024-word count");
    CHECK_EQ(r.smd.word_counter_hi, 0, "ECC: word count HI stays 0 (16-bit count)");

    smd_go(&r, UNIT, ND_SMD_OP_READ, 0);     /* N+5 = GO, M0 read               */
    rig_run(&r);

    /* The whole boot block reached ND memory 0, word for word - so the single
     * +7 write really booted (not a zero-length transfer). */
    int mism = 0;
    for (uint32_t i = 0; i < WC; i++)
        if (r.bus.ram[i] != wpat(0xEC00u + i)) mism++;
    CHECK_EQ(mism, 0, "ECC MASS boot: 1024-word block lands at ND memory 0");
    CHECK_EQ(r.smd.core_address, WC, "ECC: core address advanced by the 1024 words");

    uint16_t st = rreg(&r, R_STATUS);
    CHECK(st & ST_READY, "ECC boot: status ready after read");
    CHECK(!(st & ST_ACTIVE), "ECC boot: status active clear after read");
    CHECK(!(st & ST_INCL_OR), "ECC boot: status no error after read");
}

/* The PRODUCTION default after nd_smd_init is the 15MHz card with the memory
 * address / word count flip-flop, as in nd100x (CONTR_SMD_15MHZ) and ND_SMD.v in
 * nd-120 (HAS_WC_FLIPFLOP = 1). Checked straight after init, before any
 * nd_smd_set_controller override. */
static void test_default_is_15mhz(void)
{
    static rig r;
    printf("test_default_is_15mhz\n");
    rig_init(&r, 0);
    CHECK(nd_smd_has_flipflops(&r.smd), "default model is the 15MHz flip-flop card");
    CHECK_EQ(r.smd.controller, ND_SMD_CTRL_SMD_15MHZ, "default controller is ND_SMD_CTRL_SMD_15MHZ");

    /* And the boot primitive works on the default: a single +7 write of 002000
     * is the first of a pair, so it loads all 24 bits = 00 002000 = 1024. */
    wreg(&r, R_CONTROL, cw(0, 0, 0));   /* select unit 0, CWR=0 */
    wreg(&r, R_LOAD_WC, 02000);         /* ONE write */
    CHECK_EQ(r.smd.word_counter, 02000, "default 15MHz: single +7 write loads 1024 count");
    CHECK_EQ(r.smd.word_counter_hi, 0, "default 15MHz: HI count byte = A bits 0-7 = 0");
}

/* The 15MHz card: the first write of a pair loads all 24 bits (bits 16-23 from
 * A bits 0-7, bits 0-15 from A), the second loads bits 0-15 only (card 3044
 * logic diagram, ND-11.020.01 scan page 118). This pins the single boot write on
 * the flip-flop card. (This test used to pin the opposite - a single write
 * leaving the count at 0 - from the earlier "first write = HI byte only"
 * reading of the card.) */
static void test_15mhz_single_write_loads_24_bits(void)
{
    static rig r;
    printf("test_15mhz_single_write_loads_24_bits\n");
    rig_init(&r, 0);
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);
    CHECK(nd_smd_has_flipflops(&r.smd), "15MHz model has flip-flops");

    wreg(&r, R_CONTROL, cw(0, 0, 0));        /* select unit 0, CWR=0            */
    wreg(&r, R_LOAD_WC, 02000);              /* ONE write -> all 24 bits        */
    CHECK_EQ(r.smd.word_counter, 02000, "15MHz: single +7 write loads bits 0-15 = 002000");
    CHECK_EQ(r.smd.word_counter_hi, 0, "15MHz: bits 16-23 = A bits 0-7 of 002000 = 0");
    CHECK(r.smd.ma_wc_ff, "15MHz: the flip-flop now points at the second write");
}

/* Seek-condition bit 12 is the card-generation discriminator SINTRAN and the
 * disk test programs read to tell an SMD apart from an ECC controller: 1 on the
 * 10/15MHz SMD, 0 on the ECC/BIG-DISC card (ND-11.020.01 sec.2.3 "always 1" vs
 * ND-11.013.01A EN Read Seek Condition bit 12 "not defined"). It must track the
 * selected controller model, not be hard-coded. */
static void test_controller_discriminator_bit(void)
{
    static rig r;
    printf("test_controller_discriminator_bit\n");

    /* 15MHz SMD: seek-condition bit 12 set, ECC-pattern bit 14 clear. (The
     * 15MHz card is the default; it is selected explicitly anyway.) */
    rig_init(&r, 0);
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);
    wreg(&r, R_CONTROL, cw(0, 0, 0));   /* select unit 0 so reads report */
    CHECK(rreg(&r, R_SEEK) & (1u << 12), "15MHz SMD: seek-condition bit 12 SET (is-SMD)");
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));           /* CWR=1 -> +4 = ECC pattern */
    CHECK(!(rreg(&r, R_STATUS) & (1u << 14)), "15MHz SMD: ECC-pattern bit 14 CLEAR");

    /* ECC controller: bit 12 clear + ECC-pattern bit 14 set - the two bits a
     * driver reads to detect ECC vs SMD. */
    rig_init(&r, 0);
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_ECC_DISC);
    wreg(&r, R_CONTROL, cw(0, 0, 0));
    CHECK(!(rreg(&r, R_SEEK) & (1u << 12)), "ECC: seek-condition bit 12 CLEAR (is-ECC)");
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    CHECK(rreg(&r, R_STATUS) & (1u << 14), "ECC: ECC-pattern bit 14 SET (is-ECC)");
}

/* ===================================================================== *
 * Behaviour ported from nd100x device_smd.c (2026-10-30). Each test names
 * the nd100x function or the ND-11.020.01 section it comes from.
 * ===================================================================== */

#define ST_TIMEOUT  (1u << 6)
#define ST_HWERR    (1u << 7)
#define ST_DATAERR  (1u << 9)
#define ST_DMAERR   (1u << 11)

/* Tick n times. */
static void rig_ticks(rig *r, unsigned n)
{
    unsigned i;
    for (i = 0; i < n; i++)
        rig_tick(r);
}

/* A GO on a unit that is not there (4) or has no pack mounted: hardware error
 * b7, not ready b13, abnormal b12, and the operation ends at once with b3 set
 * (nd100x smd_write, "GO on a not-specified unit"). The registers read with no
 * unit selected (nd100x smd_read). */
static void test_go_on_missing_unit(void)
{
    static rig r;
    uint16_t st;
    printf("test_go_on_missing_unit\n");

    rig_init(&r, 0);
    smd_go(&r, 4, ND_SMD_OP_READ, CW_INT_EN);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_HWERR, "unit 4: hardware error b7");
    CHECK(st & ST_NOTREADY, "unit 4: not ready b13");
    CHECK(st & ST_ABNORMAL, "unit 4: abnormal completion b12");
    CHECK(st & ST_READY, "unit 4: finished b3");
    CHECK(!(st & ST_ACTIVE), "unit 4: not active");
    CHECK(!(st & ST_ONCYL), "unit 4: not on cylinder");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "unit 4: end interrupt (bit 0)");
    CHECK_EQ((rreg(&r, R_SEEK) >> 8) & 7u, 4, "seek condition shows unit 4");

    rig_init(&r, 0);
    r.store.attached[2] = false;
    smd_program(&r, 2, 0, 0, 0, 1, 512);
    smd_go(&r, 2, ND_SMD_OP_READ, 0);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_HWERR, "no pack: hardware error b7");
    CHECK(st & ST_NOTREADY, "no pack: not ready b13");
    CHECK(!(st & ST_ACTIVE), "no pack: the operation ended");
    CHECK(!(st & ST_ONCYL), "no pack: b14 is 0 whatever the drive flag says");
    CHECK(r.smd.on_cylinder[2], "no pack: (the per-unit flag itself is still set)");
    CHECK_EQ(r.store.reads, 0, "no pack: nothing read");
}

/* A data transfer ends LATER, through tick(), when the drive is done with it
 * (nd100x dev_queue_io_delay with smd_transfer_ticks). Status bit 3
 * drops at the GO and returns at the end (nd100x smd_write). */
static void test_transfer_ends_later(void)
{
    static rig r;
    printf("test_transfer_ends_later\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 100, 0, 0, 1, 0);      /* zero words: no data phase */
    CHECK(rreg(&r, R_STATUS) & ST_READY, "b3 set before the GO");
    smd_go(&r, 0, ND_SMD_OP_READ, CW_INT_EN);
    {
        uint16_t st = rreg(&r, R_STATUS);
        CHECK(st & ST_ACTIVE, "active straight after the GO");
        CHECK(!(st & ST_READY), "b3 drops at the GO");
    }
    /* The clock is at 0, with the start of the track under the heads: sector 1
     * comes after one sector time. */
    rig_tick(&r);                               /* now the pack's layout is known */
    rig_ticks(&r, ND_SMD_REVOLUTION_TICKS / r.smd.geo_spt - 2u);
    CHECK_EQ(r.smd.phase, ND_SMD_PHASE_END_PENDING, "zero words: waiting to end");
    CHECK(r.smd.active, "still active one tick before the drive is done");
    CHECK_EQ(r.dev->interrupt_bits, 0, "no interrupt before the end");
    rig_tick(&r);
    CHECK(!r.smd.active, "ends when the drive is done");
    CHECK(rreg(&r, R_STATUS) & ST_READY, "b3 back at the end");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "end interrupt at the end");
}

/* The control word is a register too: loading it while active is an illegal
 * load (b5), the controller stays active. Device clear is the exception and
 * stops the controller (nd100x smd_write, Load Control Word). */
static void test_control_word_while_active(void)
{
    static rig r;
    uint16_t st;
    printf("test_control_word_while_active\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 100, 0, 0, 1, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    wreg(&r, R_CONTROL, cw(1, 0, CW_INT_EN));   /* not a device clear */
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_ILLEGAL, "control word while active: illegal load b5");
    CHECK(st & ST_ACTIVE, "control word while active: still active");
    CHECK_EQ(r.smd.selected_unit, 0, "control word while active: dropped");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    CHECK(!r.smd.active, "device clear while active: accepted, not active");
    CHECK(!r.smd.illegal_load, "device clear while active: errors cleared");
    rig_run(&r);
}

/* Illegal load while a unit is off cylinder (nd100x load_is_illegal, from
 * DISC-TEMA's status-bit table), on every data register including the ECC
 * control; and the error interrupt of Fig. 14 when control bit 1 is set. */
static void test_illegal_load_off_cylinder(void)
{
    static rig r;
    printf("test_illegal_load_off_cylinder\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 0, 10, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, CW_ERR_INT);
    CHECK(!r.smd.active, "M4 ended at once");
    CHECK(!(rreg(&r, R_STATUS) & ST_ONCYL), "M4: off cylinder while the heads move");
    CHECK_EQ(r.dev->interrupt_bits, 0, "M4 without bit 0: no end interrupt");

    wreg(&r, R_LOAD_BLOCK, 0x0005);
    CHECK(r.smd.illegal_load, "block address off cylinder: illegal load");
    CHECK_EQ(r.smd.block_address_i, 0, "block address off cylinder: dropped");
    CHECK_EQ(r.dev->interrupt_bits, 0, "illegal load with bit 1: no interrupt (nd100x)");

    r.smd.illegal_load = false;
    wreg(&r, R_LOAD_MEM, 0x0123);
    CHECK(r.smd.illegal_load, "core address off cylinder: illegal load");
    r.smd.illegal_load = false;
    wreg(&r, R_LOAD_WC, 0x0010);
    CHECK(r.smd.illegal_load, "word count off cylinder: illegal load");
    r.smd.illegal_load = false;
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR | CW_ERR_INT));  /* control word is allowed */
    CHECK(!r.smd.illegal_load, "control word off cylinder: allowed");
    wreg(&r, R_LOAD_WC, 0x0004);
    CHECK(r.smd.illegal_load, "ECC control off cylinder: illegal load");
    CHECK_EQ(r.smd.ecc_control, 0, "ECC control off cylinder: dropped");

    rig_run(&r);                                 /* the heads arrive */
    r.smd.illegal_load = false;
    wreg(&r, R_CONTROL, cw(0, 0, 0));
    wreg(&r, R_LOAD_BLOCK, 0x0005);
    CHECK(!r.smd.illegal_load, "on cylinder again: loads are legal");
    CHECK_EQ(r.smd.block_address_i, 0x0005, "on cylinder again: loaded");
}

/* M4 and M7 end at once; the drive drops on-cylinder and raises it again
 * after its seek; only M4 gives a seek-complete pulse (nd100x execute_go,
 * smd_seek_end, smd_rtz_end). M4 checks the cylinder even in test mode. */
static void test_seek_timing(void)
{
    static rig r;
    uint16_t sc;
    printf("test_seek_timing\n");

    rig_init(&r, 0);
    smd_program(&r, 1, 0, 100, 0, 0, 0);
    smd_go(&r, 1, ND_SMD_OP_INITIATE_SEEK, CW_INT_EN);
    {
        uint16_t st = rreg(&r, R_STATUS);
        CHECK(!(st & ST_ACTIVE), "M4: ends inside the activating IOX");
        CHECK(st & ST_READY, "M4: finished b3");
        CHECK(!(st & ST_ONCYL), "M4: on-cylinder drops at once");
    }
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M4: end interrupt with bit 0");
    CHECK_EQ(rreg(&r, R_SEEK) & 0xFFu, 0, "M4: no seek-complete before the heads arrive");
    /* 100 of 411 cylinders: 6 ms and 99/135 of the way from there to 30 ms (a
     * third of the stroke is 136). In ticks 3165 + 12660 * 99 / 135. */
    rig_ticks(&r, 12449u - 1u);
    CHECK(!r.smd.on_cylinder[1], "M4: still seeking one tick early");
    rig_tick(&r);
    CHECK(r.smd.on_cylinder[1], "M4: on cylinder when the heads arrive");
    sc = rreg(&r, R_SEEK);
    CHECK_EQ(sc & 0xFFu, 1u << 1, "M4: seek-complete pulse for unit 1");

    /* M7: on cylinder again, no seek-complete pulse. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_RETURN_TO_ZERO, 0);
    CHECK(!r.smd.active, "M7: ends at once");
    CHECK(!(rreg(&r, R_STATUS) & ST_ONCYL), "M7: on-cylinder drops (DISC-TEMA 'remained 1')");
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ONCYL, "M7: on cylinder at cylinder 0");
    CHECK_EQ(rreg(&r, R_SEEK) & 0xFFu, 0, "M7: no seek-complete pulse");

    /* M4 to a cylinder past the last one, in test mode: seek error. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 411, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, CW_TEST);
    CHECK(rreg(&r, R_SEEK) & (1u << 11), "M4 test mode, cylinder 411: seek error");
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "M4 test mode, cylinder 411: b8");
    CHECK(r.smd.on_cylinder[0], "M4 rejected: the heads did not move");
    CHECK_EQ(r.smd.word_counter, 0, "M4: registers not touched");
}

/* M6 (nd100x execute_go, smd_search_tick, smd_timeout_end; ND-11.020.01 M6
 * and sec 3.7.2 normal end 5). */
static void test_seek_complete_search(void)
{
    static rig r;
    uint16_t st;
    printf("test_seek_complete_search\n");

    /* M6 while an M4's heads are still moving: active until they arrive. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 20, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    smd_go(&r, 0, ND_SMD_OP_SEEK_COMPLETE, CW_INT_EN);
    CHECK(r.smd.active, "M6: active while the search waits");
    rig_ticks(&r, ND_SMD_END_DELAY_TICKS - 1u);
    CHECK(r.smd.active, "M6: still waiting before the pulse");
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_ACTIVE), "M6: ends on the seek-complete pulse");
    CHECK(!(st & ST_TIMEOUT), "M6: no timeout");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M6: end interrupt");

    /* M6 is "independent of the unit select code": a seek on unit 1, M6 given
     * with unit 0 selected, still finds it. */
    rig_init(&r, 0);
    smd_program(&r, 1, 0, 5, 0, 0, 0);
    smd_go(&r, 1, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_run(&r);
    CHECK(!(rreg(&r, R_STATUS) & ST_TIMEOUT), "M6 on unit 0 finds unit 1's seek");
    CHECK(r.smd.seek_complete_bits & 2, "M6 does not consume the pulse");

    /* M6 with no seek given: active for the whole window, then timeout b6. */
    rig_init(&r, 0);
    r.smd.seek_error = true;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_SEEK_COMPLETE, CW_ERR_INT);
    rig_ticks(&r, ND_SMD_TIMEOUT_TICKS - 1u);
    CHECK(r.smd.active, "M6 no seek: active until the window ends (DISC-TEMA)");
    rig_tick(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_ACTIVE), "M6 no seek: ends at the window");
    CHECK(st & ST_TIMEOUT, "M6 no seek: timeout b6");
    CHECK(st & ST_ABNORMAL, "M6 no seek: abnormal completion b12");
    CHECK(st & ST_INCL_OR, "M6 no seek: error OR b4");
    CHECK(r.smd.seek_error, "M6 no seek: the seek error is not cleared (nd100x)");
    CHECK_EQ(r.dev->interrupt_bits, 0, "M6 timeout with only bit 1: no interrupt (nd100x)");

    /* A transfer uses up the seek: M6 after it times out. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    smd_program(&r, 0, 100, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK_EQ(r.smd.seek_issued_mask, 0, "a transfer uses up the seek");
    smd_go(&r, 0, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_TIMEOUT, "M6 after a transfer: timeout");
    CHECK(rreg(&r, R_STATUS) & ST_TIMEOUT, "status read keeps b6 (cleared at the next GO)");
    smd_program(&r, 0, 100, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    CHECK(!r.smd.time_out, "the next GO clears b6");
    rig_run(&r);

    /* Device clear forgets the seeks given. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    rig_run(&r);
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    CHECK_EQ(r.smd.seek_issued_mask, 0, "device clear forgets the seek");

    /* M7 marks a seek given but gives no pulse, so M6 after it times out. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_RETURN_TO_ZERO, 0);
    rig_run(&r);
    smd_go(&r, 0, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_TIMEOUT, "M6 after M7: no pulse, timeout (nd100x)");
}

/* The end interrupt follows control bit 0 alone, error end or not; bit 1 is
 * not looked at (nd100x smd_read_end / finish_operation). Suspected nd100x
 * bug, see nd100x BUGS.md: ND-11.020.01 Fig. 14 also takes status bit 4 AND
 * control bit 1. */
static void test_error_interrupt_rule(void)
{
    static rig r;
    printf("test_error_interrupt_rule\n");

    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 5, 0, 0);          /* head 5: address mismatch */
    smd_go(&r, 0, ND_SMD_OP_READ, CW_ERR_INT);
    rig_run(&r);
    CHECK(!r.smd.active && r.smd.address_mismatch, "head 5: ended in error");
    CHECK_EQ(r.dev->interrupt_bits, 0, "error end, bit 1 only: no interrupt (nd100x)");

    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 5, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK_EQ(r.dev->interrupt_bits, 0, "error end, neither bit: no interrupt");

    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 5, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, CW_INT_EN);
    rig_run(&r);
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "error end, bit 0 only: end interrupt");

    rig_init(&r, 0);
    smd_program(&r, 0, 100, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, CW_ERR_INT);
    rig_run(&r);
    CHECK_EQ(r.dev->interrupt_bits, 0, "good end, bit 1 only: no interrupt");
}

/* Whole sectors (nd100x execute_go block_counter; BUGS.md S5): a short read
 * moves only the words counted; a short write fills the sector with zero. */
static void test_whole_sectors(void)
{
    static rig r;
    uint32_t i;
    int bad;
    printf("test_whole_sectors\n");
    rig_init(&r, 0);

    put_pattern(&r, 0, 1024u, 512u);
    for (i = 0; i < 600u; i++) r.bus.ram[100u + i] = 0xBEEFu;
    smd_program(&r, 0, 100, 0, 0, 1, 100);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[199], wpat(99), "short read: word 99 moved");
    CHECK_EQ(r.bus.ram[200], 0xBEEFu, "short read: nothing past the count");
    CHECK_EQ(r.smd.core_address, 200, "short read: address on by the count");

    for (i = 0; i < 100u; i++) r.bus.ram[3000u + i] = (uint16_t)(0x4000u + i);
    smd_program(&r, 0, 3000, 0, 0, 1, 100);
    smd_go(&r, 0, ND_SMD_OP_WRITE, 0);
    rig_run(&r);
    CHECK_EQ(((uint16_t)r.store.media[0][1024u + 198u] << 8) | r.store.media[0][1024u + 199u],
             0x4000u + 99u, "short write: word 99 written");
    bad = 0;
    for (i = 200u; i < 1024u; i++)
        if (r.store.media[0][1024u + i] != 0u) bad++;
    CHECK_EQ(bad, 0, "short write: the rest of the sector is zero");
    CHECK_EQ(r.store.media[0][2048u], 0u, "short write: the next sector untouched (was 0)");
}

/* Media write fault: abnormal completion b12 only (it used to be compare
 * error b10). nd100x handle_error WRITE_ERROR sets b13 in a status copy that
 * its status read overwrites from the unit, so b13 is not shown. */
static void test_write_fault(void)
{
    static rig r;
    uint16_t st;
    printf("test_write_fault\n");
    rig_init(&r, 0);
    smd_program(&r, 0, 100, 0, 3, 9, 512);       /* LBA 63, the last fake sector */
    smd_go(&r, 0, ND_SMD_OP_WRITE, 0);
    rig_run(&r);
    CHECK(!(rreg(&r, R_STATUS) & ST_INCL_OR), "write to the last fake sector works");

    smd_program(&r, 0, 100, 0, 4, 0, 512);       /* LBA 72, past the fake media */
    smd_go(&r, 0, ND_SMD_OP_WRITE, 0);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_NOTREADY), "write fault: b13 not shown (nd100x)");
    CHECK(!(st & ST_COMPARE), "write fault: not a compare error");
    CHECK(st & ST_ABNORMAL, "write fault: abnormal completion");
    CHECK(!(st & ST_ACTIVE), "write fault: ended");
}

/* M3 compare: the first difference ends the operation with b10 and b12
 * (nd100x). Suspected nd100x bug, see nd100x BUGS.md: sec 3.7.2 and Fig. 14
 * do not list compare error among the abnormal ends. */
static void test_compare_not_abnormal(void)
{
    static rig r;
    uint16_t st;
    printf("test_compare_not_abnormal\n");
    rig_init(&r, 0);
    put_pattern(&r, 0, 1024u, 512u);
    for (uint32_t i = 0; i < 512u; i++) r.bus.ram[100u + i] = wpat(i);
    r.bus.ram[100u + 7u] ^= 1u;
    smd_program(&r, 0, 100, 0, 0, 1, 512);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, 0);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_COMPARE, "compare mismatch: b10");
    CHECK(st & ST_ABNORMAL, "compare mismatch: abnormal completion b12 (nd100x)");
    CHECK_EQ(r.smd.core_address, 107, "compare mismatch: stops at the differing word");
}

/* TEST MODE (sec 4.4, nd100x smd_test_pattern_word): M0 delivers 052525,
 * 125252, ... and ends with status 041030; M3 compares memory with the same
 * stream. No disk access, no address check. */
static void test_test_mode(void)
{
    static rig r;
    uint32_t i;
    int bad;
    uint16_t st;
    printf("test_test_mode\n");
    rig_init(&r, 0);

    smd_program(&r, 0, 1000, 0, 7, 0, 1100);     /* head 7: illegal, not checked */
    smd_go(&r, 0, ND_SMD_OP_READ, CW_TEST);
    CHECK(r.smd.active, "test M0: active after the GO");
    rig_run(&r);
    bad = 0;
    for (i = 0; i < 1100u; i++)
        if (r.bus.ram[1000u + i] != ((i & 1u) ? 0125252u : 0052525u)) bad++;
    CHECK_EQ(bad, 0, "test M0: memory holds 052525, 125252, ...");
    CHECK_EQ(r.store.reads, 0, "test M0: the disk is not read");
    st = rreg(&r, R_STATUS);
    CHECK_EQ(st, 041030, "test M0: status 041030 (sec 4.4)");
    CHECK_EQ(r.smd.core_address, 1000u + 1100u, "test M0: address on by the count");
    CHECK_EQ(r.smd.word_counter, 0, "test M0: word count 0");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 1000, 0, 7, 0, 1100);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, CW_TEST);
    rig_run(&r);
    CHECK_EQ(rreg(&r, R_STATUS), 041030, "test M3 on the pattern: status 041030");

    r.bus.ram[1000u + 1050u] ^= 0x10u;
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 1000, 0, 7, 0, 1100);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, CW_TEST);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_COMPARE, "test M3 mismatch: compare error b10");
    CHECK(st & ST_DATAERR, "test M3 mismatch: data error b9");
    CHECK(st & ST_ABNORMAL, "test M3 mismatch: abnormal completion b12 (nd100x)");
    CHECK_EQ(r.smd.core_address, 1000u + 1050u, "test M3 mismatch: stops at the differing word");

    /* M1 and M2: DISC-TEMA FUNCTION test 5 writes with cylinder 52525B. */
    r.store.writes = 0;
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 1000, 052525, 0252, 0252, 1100);
    smd_go(&r, 0, ND_SMD_OP_WRITE, CW_TEST);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & (ST_ABNORMAL | ST_ACTIVE)) && (st & ST_READY), "test M1: a normal end");
    CHECK_EQ(r.smd.core_address, 1000u + 1100u, "test M1: the words were counted");
    smd_program(&r, 0, 1000, 0, 0, 0, 1100);         /* an address that exists */
    smd_go(&r, 0, ND_SMD_OP_WRITE, CW_TEST);
    rig_run(&r);
    CHECK_EQ(r.store.writes, 0, "test M1: nothing is written on the disc");
    i = (uint32_t)r.bus.dma_starts;
    smd_program(&r, 0, 1000, 052525, 0, 0, 1100);
    smd_go(&r, 0, ND_SMD_OP_READ_PARITY, CW_TEST);
    rig_run(&r);
    CHECK_EQ(rreg(&r, R_STATUS), 041030, "test M2: status as the other test reads");
    CHECK_EQ(r.smd.core_address, 1000u + 1100u, "test M2: the words were counted");
    CHECK_EQ(r.bus.dma_starts, i, "test M2: no memory cycles");
    CHECK_EQ(r.store.reads, 0, "test M2: the disc is not read");

    /* "Count memory address & word count": only while the control word NOW has
     * test mode and marginal recovery - no command has to be given first. */
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 1000, 0, 0, 0, 10);
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR | (1u << 10)));
    wreg(&r, R_LOAD_MEM, 0);
    CHECK_EQ(r.smd.core_address, 1000, "count: not outside test mode");
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR | CW_TEST | (1u << 10)));
    wreg(&r, R_LOAD_MEM, 0);
    CHECK_EQ(r.smd.core_address, 1001, "count: address on by one");
    CHECK_EQ(r.smd.word_counter, 9, "count: word count down by one");
}

/* ECC control: ONE write loads it (sec 2.8; nd100x). Long mode (bit 2): 516
 * words per sector in memory, the ECC of sec 3.4.1, data error b9 at the end
 * (sec 5.4 item 11). */
static void test_long_mode(void)
{
    static rig r;
    uint32_t i;
    int bad;
    uint16_t st;
    /* The remainder of X^56 by G(X) is G(X) without its X^56 term, so a data
     * field whose only 1 is its very last bit has exactly those terms as its
     * ECC. Terms from ND-11.020.01 sec 3.4.1. */
    static const unsigned terms[] = { 55, 49, 45, 41, 39, 38, 37, 36, 31, 22, 19,
                                      17, 16, 15, 14, 12, 11, 9, 5, 1, 0 };
    uint64_t ecc = 0, all;
    printf("test_long_mode\n");
    for (i = 0; i < sizeof(terms) / sizeof(terms[0]); i++)
        ecc |= (uint64_t)1u << terms[i];
    all = (ecc << 8) | 0xFFu;

    rig_init(&r, 0);
    memset(r.store.media[0] + 1024u, 0, 1024u);
    r.store.media[0][1024u + 1023u] = 0x01u;     /* the last bit of sector 1 */
    for (i = 0; i < 600u; i++) r.bus.ram[100u + i] = 0xBEEFu;

    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    wreg(&r, R_LOAD_WC, 1u << 2);                /* ONE write: long */
    CHECK_EQ(r.smd.ecc_control, 4, "ECC control loaded by one write");
    smd_program(&r, 0, 100, 0, 0, 1, 516);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK_EQ(r.bus.ram[100u + 511u], 1, "long M0: data word 511");
    CHECK_EQ(r.bus.ram[100u + 512u], (uint16_t)(all >> 48), "long M0: ECC word 0");
    CHECK_EQ(r.bus.ram[100u + 513u], (uint16_t)(all >> 32), "long M0: ECC word 1");
    CHECK_EQ(r.bus.ram[100u + 514u], (uint16_t)(all >> 16), "long M0: ECC word 2");
    CHECK_EQ(r.bus.ram[100u + 515u], (uint16_t)all, "long M0: ECC low + end of record 377");
    CHECK_EQ(r.bus.ram[100u + 516u], 0xBEEFu, "long M0: nothing past 516 words");
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_DATAERR, "long M0: data error b9 (sec 5.4 item 11)");
    CHECK(!(st & ST_ABNORMAL), "long M0: not an abnormal end");

    /* A memory write that fails half way: the word is lost, the ECC still
     * covers the whole sector (the disk side did not stop). */
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    wreg(&r, R_LOAD_WC, 1u << 2);
    for (i = 0; i < 600u; i++) r.bus.ram[100u + i] = 0xBEEFu;
    r.bus.force_err = true;
    r.bus.force_err_addr = 100 + 300;
    smd_program(&r, 0, 100, 0, 0, 1, 516);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    r.bus.force_err = false;
    CHECK_EQ(r.bus.ram[100u + 300u], 0xBEEFu, "long M0 failed write: the word is lost");
    CHECK_EQ(r.bus.ram[100u + 511u], 1, "long M0 failed write: runs on to word 511");
    CHECK_EQ(r.bus.ram[100u + 512u], (uint16_t)(all >> 48), "long M0 failed write: ECC word 0");
    CHECK_EQ(r.bus.ram[100u + 515u], (uint16_t)all, "long M0 failed write: ECC low + 377");
    r.bus.ram[100u + 300u] = 0;                  /* for the long M3 below */

    /* All-zero data: ECC 0, end of record 377. Two sectors, 1032 words. */
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    wreg(&r, R_LOAD_WC, 1u << 2);
    memset(r.store.media[0] + 2048u, 0, 2048u);
    smd_program(&r, 0, 2000, 0, 0, 2, 1032);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.bus.ram[2000u + 512u] == 0 && r.bus.ram[2000u + 515u] == 0x00FFu,
          "long M0 zero sector: ECC 0, end of record 377");
    CHECK(r.bus.ram[2000u + 516u + 515u] == 0x00FFu, "long M0: second sector has its own 4 words");

    /* Long M3 against what M0 delivered: equal, data error only. */
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    wreg(&r, R_LOAD_WC, 1u << 2);
    smd_program(&r, 0, 100, 0, 0, 1, 516);
    smd_go(&r, 0, ND_SMD_OP_COMPARE, 0);
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_COMPARE), "long M3 on the long read: equal");
    CHECK(st & ST_DATAERR, "long M3: data error b9");

    /* Long M1: 516 words, the 4 extra are not kept (BUGS.md S3). */
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    wreg(&r, R_CONTROL, cw(0, 0, CW_CWR));
    wreg(&r, R_LOAD_WC, 1u << 2);
    for (i = 0; i < 516u; i++) r.bus.ram[4000u + i] = (uint16_t)(0x1100u + i);
    smd_program(&r, 0, 4000, 0, 0, 4, 516);
    smd_go(&r, 0, ND_SMD_OP_WRITE, 0);
    rig_run(&r);
    bad = 0;
    for (i = 0; i < 512u; i++)
        if ((((uint16_t)r.store.media[0][4096u + 2u * i] << 8) |
             r.store.media[0][4096u + 2u * i + 1u]) != (uint16_t)(0x1100u + i)) bad++;
    CHECK_EQ(bad, 0, "long M1: the 512 data words reach the disk");
    CHECK_EQ(r.smd.core_address, 4000u + 516u, "long M1: address on by 516");
    CHECK(!(rreg(&r, R_STATUS) & ST_DATAERR), "long M1: no data error");
}

/* Write Format, M5 (nd100x execute_go DEVICE_OP_WRITE_FORMAT,
 * smd_store_track_format, smd_address_fields_found; sec 2.8). 38 MB: 18
 * sectors, so one track of fields is 36 words. */
static void test_write_format(void)
{
    static rig r;
    uint32_t i, t;
    uint16_t st;
    printf("test_write_format\n");
    rig_init(&r, 0);

    /* A count that is not a whole number of tracks: timeout b6 at once. */
    smd_program(&r, 0, 100, 0, 0, 0, 30);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_TIMEOUT, "M5 count 30: timeout b6");
    CHECK(st & ST_ABNORMAL, "M5 count 30: abnormal completion");
    CHECK(!(st & ST_ACTIVE), "M5 count 30: ended at once");

    /* Track C0 H1 with its sectors numbered 040-061 (DISC-TEMA FUNCTION 5). */
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    for (i = 0; i < 18u; i++)
    {
        r.bus.ram[100u + 2u * i]      = 0;
        r.bus.ram[100u + 2u * i + 1u] = (uint16_t)((1u << 8) | (040u + i));
    }
    smd_program(&r, 0, 100, 0, 1, 0, 36);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    CHECK(r.smd.active, "M5: active after the GO");
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(!(st & ST_INCL_OR), "M5 good count: no error");
    CHECK_EQ(r.smd.format_count, 1, "M5: the non-natural track is kept");
    CHECK_EQ(r.smd.core_address, 100, "M5: memory address register not stepped");
    CHECK_EQ(r.smd.word_counter, 36, "M5: word count register not stepped");

    smd_program(&r, 0, 2000, 0, 1, 0, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    CHECK(r.smd.active, "read of the renumbered track: active (ends later)");
    rig_run(&r);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_ADDR_MISMATCH, "read C0 H1 S0 after renumbering: address mismatch");
    CHECK(st & ST_ABNORMAL, "address mismatch: abnormal completion");
    CHECK_EQ(r.smd.core_address, 2000, "address mismatch: no data moved");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 2000, 0, 1, 040, 512);    /* sector 040 is past the track */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "sector 040 is out of range anyway");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 2000, 0, 0, 17, 1024);    /* C0 H0 S17 then on to H1 S0 */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "a transfer running onto H1: mismatch");

    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    smd_program(&r, 0, 2000, 0, 2, 0, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(!(rreg(&r, R_STATUS) & ST_INCL_OR), "another track reads as before");

    /* Formatting the natural fields back forgets the track. */
    for (i = 0; i < 18u; i++)
        r.bus.ram[100u + 2u * i + 1u] = (uint16_t)((1u << 8) | i);
    smd_program(&r, 0, 100, 0, 1, 0, 36);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    rig_run(&r);
    CHECK_EQ(r.smd.format_count, 0, "natural fields again: the track is forgotten");
    smd_program(&r, 0, 2000, 0, 1, 0, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(!(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH), "natural fields: the read works");

    /* Two tracks in one M5 from head 4: H4, then the next cylinder's H0. */
    for (t = 0; t < 2u; t++)
        for (i = 0; i < 18u; i++)
        {
            r.bus.ram[100u + 36u * t + 2u * i]      = 0x7777u;
            r.bus.ram[100u + 36u * t + 2u * i + 1u] = (uint16_t)i;
        }
    smd_program(&r, 0, 100, 0, 4, 0, 72);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    rig_run(&r);
    CHECK_EQ(r.smd.format_count, 2, "M5 two tracks: both kept");
    CHECK(r.smd.formats[0].cylinder == 0 && r.smd.formats[0].head == 4, "first track C0 H4");
    CHECK(r.smd.formats[1].cylinder == 1 && r.smd.formats[1].head == 0, "then C1 H0");

    /* The table holds ND_SMD_MAX_FORMATTED_TRACKS; one more is not kept and
     * is reported on the trace. */
    for (t = 0; t < ND_SMD_MAX_FORMATTED_TRACKS - 1u; t++)
    {
        smd_program(&r, 0, 100, (uint16_t)(10u + t), 0, 0, 36);
        smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
        rig_run(&r);
    }
    CHECK_EQ(r.smd.format_count, ND_SMD_MAX_FORMATTED_TRACKS, "table full");
    CHECK_EQ(r.bus.format_full_traces, 1, "the format that did not fit was traced");

    /* Write protect: not ready b13, ended at once. */
    rig_init(&r, 0);
    r.store.read_only[0] = true;
    smd_program(&r, 0, 100, 0, 0, 0, 36);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    st = rreg(&r, R_STATUS);
    CHECK(st & ST_NOTREADY, "M5 write protected: not ready b13");
    CHECK(!(st & ST_ACTIVE), "M5 write protected: ended");
    CHECK_EQ(r.smd.format_count, 0, "M5 write protected: nothing kept");

    /* The table outlives a master clear (it stands for the packs). */
    rig_init(&r, 0);
    for (i = 0; i < 18u; i++)
    {
        r.bus.ram[100u + 2u * i]      = 5u;
        r.bus.ram[100u + 2u * i + 1u] = (uint16_t)i;
    }
    smd_program(&r, 0, 100, 0, 0, 0, 36);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    rig_run(&r);
    r.dev->vt->reset(r.dev);
    CHECK_EQ(r.smd.format_count, 1, "master clear keeps the format table");
}

/* The bus write that starts a data transfer only takes the registers over:
 * nothing is asked of the disc or of memory in it, and tick() starts one thing
 * at a time. A real bus waits 8 us for the write and for a read after it. */
static void test_start_in_steps(void)
{
    static const nd_smd_op ops[] = { ND_SMD_OP_READ, ND_SMD_OP_WRITE,
                                     ND_SMD_OP_READ_PARITY, ND_SMD_OP_COMPARE };
    static rig r;
    unsigned i;
    printf("test_start_in_steps\n");

    for (i = 0; i < sizeof(ops) / sizeof(ops[0]); i++)
    {
        unsigned ticks = 0;
        uint16_t st;

        rig_init(&r, 0);
        smd_program(&r, 0, 100, 0, 0, 1, 512);
        smd_go(&r, 0, ops[i], CW_INT_EN);
        CHECK(nd_dma_engine_idle(&r.eng) && nd_storage_queue_idle(&r.queue),
              "the write starts no DMA and no disc access");
        CHECK_EQ(r.smd.geo_heads, 0, "the write does not search the disc table");
        st = rreg(&r, R_STATUS);
        CHECK((st & ST_ACTIVE) && !(st & ST_READY), "active, not finished, at once");
        while (nd_dma_engine_idle(&r.eng) && nd_storage_queue_idle(&r.queue) &&
               ticks < 20u)
        {
            r.dev->vt->tick(r.dev);
            ticks++;
        }
        CHECK_EQ(ticks, 3, "layout, check, run: three ticks");

        /* What the registers held at the GO is what counts. */
        wreg(&r, R_LOAD_WC, 7);
        CHECK(r.smd.illegal_load, "a register load meanwhile is an illegal load");
        rig_run(&r);
        CHECK(!r.smd.active, "the transfer ends");
        CHECK_EQ(r.smd.core_address, 612, "all 512 words counted");
    }

    /* Seeks and the like stay in the write (DISC-TEMA reads on-cylinder 0
     * straight after them). */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 3, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    CHECK(!(rreg(&r, R_STATUS) & (ST_ONCYL | ST_ACTIVE)), "M4 is done in the write");
}

/* A device clear between the write and any of the steps: the command is gone,
 * nothing of it happens later, and the next one works. */
static void test_device_clear_while_starting(void)
{
    static rig r;
    unsigned n;
    printf("test_device_clear_while_starting\n");

    for (n = 0; n < 3u; n++)
    {
        rig_init(&r, 0);
        smd_program(&r, 0, 100, 0, 0, 1, 512);
        smd_go(&r, 0, ND_SMD_OP_READ, CW_INT_EN);
        rig_ticks(&r, n);
        wreg(&r, R_CONTROL, CW_DEVCLEAR);
        rig_ticks(&r, 100);
        CHECK(!r.smd.active, "cleared");
        CHECK_EQ(r.store.reads, 0, "nothing read from the disc");
        CHECK_EQ(r.dev->interrupt_bits, 0, "no interrupt from the cleared command");
        smd_program(&r, 0, 100, 0, 0, 1, 512);
        smd_go(&r, 0, ND_SMD_OP_READ, CW_INT_EN);
        rig_run(&r);
        CHECK_EQ(r.store.reads, 1, "the next command reads");
        CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "and interrupts");
    }
}

/* The CPU breaks in at EVERY place where the disc side lets the bus side in, from
 * the start of a command to its end: device clear, and at once another command.
 * That one must run as if the first had never been: its data, its counters, one
 * interrupt, no error of the other. */
static rig      *g_brk;
static unsigned  g_brk_at, g_brk_seen;
static nd_smd_op g_brk_op;

static void break_in(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    wreg(g_brk, R_CONTROL, CW_DEVCLEAR);
    smd_program(g_brk, 0, 5000, 0, 0, 2, 512);
    smd_go(g_brk, 0, g_brk_op, CW_INT_EN);
}

static void test_break_in_everywhere(void)
{
    static const nd_smd_op first[] = { ND_SMD_OP_READ, ND_SMD_OP_WRITE, ND_SMD_OP_READ_PARITY,
                                       ND_SMD_OP_COMPARE, ND_SMD_OP_WRITE_FORMAT };
    static rig r;
    unsigned i, places = 0;
    printf("test_break_in_everywhere\n");

    for (i = 0; i < sizeof(first) / sizeof(first[0]); i++)
    {
        for (g_brk_at = 0; ; g_brk_at++)
        {
            uint16_t st;
            unsigned w, wrong = 0, early, spoilt = 0;
            char msg[96];

            rig_init(&r, 0);
            for (w = 0; w < 1024u; w++)     /* sector 2 */
                r.store.media[0][2u * 1024u + w] = (uint8_t)(w * 7u + 3u);
            /* The address fields a Write Format fetches: the natural ones of
             * cylinder 0, head 0. A format that is already on the pack when the
             * CPU breaks in stays there, and with other fields the next read
             * would rightly end in an address mismatch. */
            for (w = 0; w < 18u; w++)
            {
                r.bus.ram[100u + 2u * w]      = 0;
                r.bus.ram[100u + 2u * w + 1u] = (uint16_t)w;
            }
            smd_program(&r, 0, 100, 0, 0, 4, first[i] == ND_SMD_OP_WRITE_FORMAT ? 36 : 1536);
            smd_go(&r, 0, first[i], CW_INT_EN);
            g_brk      = &r;
            g_brk_op   = ND_SMD_OP_READ;
            g_brk_seen = 0;
            g_bus_hook = break_in;
            early      = 0;
            for (w = 0; w < 200000u && (!nd_smd_idle(&r.smd) || !nd_dma_engine_idle(&r.eng) ||
                                        !nd_storage_queue_idle(&r.queue)); w++)
            {
                rig_tick(&r);
                /* The end of the first command must not show as the end of the
                 * second. */
                if (r.dev->interrupt_bits != 0u && !nd_smd_idle(&r.smd))
                    early++;
                /* The registers the CPU has loaded meanwhile must not get the
                 * counters of the command it cleared. */
                if (r.smd.go_pending && (r.smd.core_address != 5000u || r.smd.word_counter != 512u))
                    spoilt++;
            }
            g_bus_hook = NULL;
            if (g_brk_seen <= g_brk_at)
                break;                      /* past the end of the first command */
            places++;

            st = rreg(&r, R_STATUS);
            for (w = 0; w < 512u; w++)
                if (r.bus.ram[5000u + w] != (uint16_t)(((uint8_t)(2u * w * 7u + 3u) << 8) |
                                                       (uint8_t)((2u * w + 1u) * 7u + 3u)))
                    wrong++;
            snprintf(msg, sizeof msg, "M%u broken into at place %u, status %06o",
                     (unsigned)first[i], g_brk_at, (unsigned)st);
            CHECK(wrong == 0u && early == 0u && spoilt == 0u && (st & (ST_ACTIVE | ST_READY | ST_INCL_OR | ST_ABNORMAL)) == ST_READY &&
                  r.smd.core_address == 5512u && r.smd.word_counter == 0u &&
                  r.dev->interrupt_bits == (1u << 11), msg);
        }
    }
    printf("  %u places\n", places);
    CHECK(places > 40u, "there were places to break in");
}

/* MASTER CLEAR in the middle of a command, at every place where the bus side may
 * come in - and it is cleared there, the bus waits for nothing. From then on the
 * registers are those of a card just switched on, whatever the old command still
 * has in the queues, and not one more of its words is started on the bus. Alone,
 * and with a new command given at once. */
static bool     g_clr_go;
static uint16_t g_clr_ram[RAM_WORDS];
static uint16_t g_clr_reg[6];
static uint32_t g_clr_flight;           /* the word on the bus at the clear */

static void registers(rig *r, uint16_t *v)
{
    v[0] = r->smd.core_address;  v[1] = r->smd.word_counter;
    v[2] = rreg(r, R_STATUS);    v[3] = rreg(r, R_SEEK);
    v[4] = rreg(r, R_READ_BLOCK); v[5] = r->dev->interrupt_bits;
}

static void clear_in(void)
{
    if (g_brk_seen++ != g_brk_at)
        return;
    g_brk->dev->vt->reset(g_brk->dev);
    memcpy(g_clr_ram, g_brk->bus.ram, sizeof g_clr_ram);
    g_clr_flight = g_brk->bus.pending ? g_brk->bus.addr : 0xFFFFFFFFu;
    registers(g_brk, g_clr_reg);
    if (g_clr_go)
    {
        smd_program(g_brk, 0, 5000, 0, 0, 2, 512);
        smd_go(g_brk, 0, ND_SMD_OP_READ, CW_INT_EN);
    }
}

static void test_master_clear_everywhere(void)
{
    static const nd_smd_op first[] = { ND_SMD_OP_READ, ND_SMD_OP_WRITE, ND_SMD_OP_READ_PARITY,
                                       ND_SMD_OP_COMPARE, ND_SMD_OP_WRITE_FORMAT };
    static rig r;
    uint16_t   fresh[6];
    unsigned   i, places = 0;
    printf("test_master_clear_everywhere\n");

    rig_init(&r, 0);
    registers(&r, fresh);
    for (i = 0; i < 2u * sizeof(first) / sizeof(first[0]); i++)
    {
        const nd_smd_op op = first[i / 2u];

        g_clr_go = (i & 1u) != 0u;
        for (g_brk_at = 0; ; g_brk_at++)
        {
            uint16_t after[6];
            unsigned w, late = 0, wrong = 0;
            char     msg[96];

            rig_init(&r, 0);
            for (w = 0; w < 1024u; w++)
                r.store.media[0][2u * 1024u + w] = (uint8_t)(w * 7u + 3u);
            for (w = 0; w < 4096u; w++)         /* what the first command reads: not zero */
                r.store.media[0][4u * 1024u + w] = 0x5Au;
            for (w = 0; w < 18u; w++)
            {
                r.bus.ram[100u + 2u * w]      = 0;
                r.bus.ram[100u + 2u * w + 1u] = (uint16_t)w;
            }
            smd_program(&r, 0, 100, 0, 0, 4, op == ND_SMD_OP_WRITE_FORMAT ? 36 : 1536);
            smd_go(&r, 0, op, CW_INT_EN);
            g_brk      = &r;
            g_brk_seen = 0;
            g_bus_hook = clear_in;
            rig_run(&r);
            g_bus_hook = NULL;
            if (g_brk_seen <= g_brk_at)
                break;
            places++;

            for (w = 0; w < RAM_WORDS; w++)
            {
                const bool new_data = g_clr_go && w >= 5000u && w < 5512u;

                if (!new_data && w != g_clr_flight && r.bus.ram[w] != g_clr_ram[w])
                    late++;
                if (new_data && r.bus.ram[w] != (uint16_t)(((uint8_t)(2u * (w - 5000u) * 7u + 3u) << 8) |
                                                           (uint8_t)((2u * (w - 5000u) + 1u) * 7u + 3u)))
                    wrong++;
            }
            snprintf(msg, sizeof msg, "M%u cleared at place %u%s", (unsigned)op, g_brk_at,
                     g_clr_go ? ", new command" : "");
            CHECK(memcmp(g_clr_reg, fresh, sizeof fresh) == 0, msg);
            CHECK(late == 0u && wrong == 0u && nd_smd_idle(&r.smd), msg);
            if (g_clr_go)
            {
                const uint16_t st = rreg(&r, R_STATUS);
                CHECK((st & (ST_ACTIVE | ST_READY | ST_INCL_OR | ST_ABNORMAL)) == ST_READY &&
                      r.smd.core_address == 5512u && r.smd.word_counter == 0u &&
                      r.dev->interrupt_bits == (1u << 11), msg);
            }
            else
            {
                registers(&r, after);
                CHECK(memcmp(after, fresh, sizeof fresh) == 0, msg);
            }
        }
    }
    /* Right after the GO, before the disc side has seen it. */
    rig_init(&r, 0);
    smd_program(&r, 0, 100, 0, 0, 4, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, CW_INT_EN);
    r.dev->vt->reset(r.dev);
    rig_run(&r);
    registers(&r, g_clr_reg);
    CHECK(memcmp(g_clr_reg, fresh, sizeof fresh) == 0, "a GO not yet begun is gone");
    CHECK_EQ(r.bus.dma_starts, 0, "... and moves nothing");

    printf("  %u places\n", places);
    CHECK(places > 80u, "there were places to clear at");
}

/* With a clock the delays are times, however seldom tick() is called; a delay
 * does not count the time before it began. */
static uint64_t g_clock;
static uint64_t fk_ticks(void *ctx) { (void)ctx; return g_clock; }

static void test_delays_by_the_clock(void)
{
    static rig        r;
    static nd_bus_hal hal;
    unsigned          i;
    printf("test_delays_by_the_clock\n");

    hal = FAKE_HAL;
    hal.ticks = fk_ticks;
    g_clock = 5000000u;
    rig_init(&r, 0);
    r.smd.base.hal = &hal;
    rig_tick(&r);
    CHECK(!nd_smd_has_work(&r.smd), "nothing to do");

    /* A seek: any number of ticks at one moment is no time. */
    smd_program(&r, 0, 0, 3, 0, 0, 0);
    g_clock += 100000u;                         /* idle for long before it */
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    CHECK(!nd_smd_has_work(&r.smd), "a GO is taken in the write: nothing for tick()");
    rig_ticks(&r, 50u);
    CHECK_EQ(r.smd.seek_delay[0], 3165u + 12660u * 2u / 135u, "3 cylinders; no time has gone by");
    CHECK(!r.smd.on_cylinder[0] && !nd_smd_has_work(&r.smd),
          "heads on their way: nothing to do meanwhile");
    g_clock += r.smd.seek_delay[0] - 1u;
    rig_ticks(&r, 3u);
    CHECK(!r.smd.on_cylinder[0] && !nd_smd_has_work(&r.smd), "one tick too early");
    g_clock += 1u;
    CHECK(nd_smd_has_work(&r.smd), "the heads arrive: work");
    rig_tick(&r);
    CHECK(r.smd.on_cylinder[0], "on cylinder");
    CHECK(!nd_smd_has_work(&r.smd), "and nothing to do");

    /* The search that finds nothing: 500 ms, looked at once a ms. */
    rig_init(&r, 0);
    r.smd.base.hal = &hal;
    rig_tick(&r);
    g_clock += 300000u;
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_ticks(&r, 20u);
    CHECK(r.smd.active && !nd_smd_has_work(&r.smd), "searching: no reason to call often");
    for (i = 0; i < 499u; i++)
    {
        g_clock += 527u;
        rig_tick(&r);
    }
    CHECK(r.smd.active, "still searching after 499 ms");
    g_clock += 1000u;
    rig_ticks(&r, 2u);
    CHECK(!r.smd.active && (rreg(&r, R_STATUS) & ST_TIMEOUT), "the window has ended");
}

/* Test mode, `count` words, the memory moving `words` words in every `ticks` of
 * the clock. @return the status word when it has ended. */
static uint16_t run_paced(rig *r, unsigned op, uint32_t count, unsigned words, unsigned ticks)
{
    uint32_t guard = 0, i;

    wreg(r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    rig_run(r);
    smd_program(r, 0, 0, 052525, 0252, 0252, count);
    smd_go(r, 0, op, CW_TEST);
    while (r->smd.active && guard++ < 1000000u)
    {
        const int before = r->bus.dma_starts;
        for (i = 0; i < 20u * words && r->bus.dma_starts - before < (int)words; i++)
        {
            r->dev->vt->tick(r->dev);
            nd_dma_engine_tick(&r->eng);
        }
        g_clock += ticks;
    }
    return rreg(r, R_STATUS);
}

/* Status bit 11, "FIFO over/underrun" (ND-11.020.01 sec 2.5): in test mode the
 * card's oscillator moves 16 words in 9 ticks (15 MHz) whatever the bus does, and
 * the buffer between it and the memory is 4096 words. */
static void test_buffer_over_and_underrun(void)
{
    static const unsigned OPS[3] = { ND_SMD_OP_READ, ND_SMD_OP_WRITE, ND_SMD_OP_COMPARE };
    static rig        r;
    static nd_bus_hal hal;
    unsigned          k;
    uint16_t          st;
    printf("test_buffer_over_and_underrun\n");

    hal = FAKE_HAL;
    hal.ticks = fk_ticks;
    rig_init(&r, 0);
    r.smd.base.hal = &hal;

    for (k = 0; k < 3u; k++)
    {
        const bool compare = (OPS[k] == ND_SMD_OP_COMPARE);
        uint32_t   i;

        for (i = 0; i < RAM_WORDS; i++)
            r.bus.ram[i] = (i & 1u) ? 0125252u : 0052525u;

        /* The bus held by IOX 0: one word in 5 ticks (10 us). */
        st = run_paced(&r, OPS[k], 8000u, 1u, 5u);
        CHECK((st & ST_CHANNEL) && (st & ST_INCL_OR), "a held bus: data lost, b11 and b4");
        CHECK(!(st & (ST_ABNORMAL | ST_ACTIVE)), "it is no abnormal end (sec 3.7.2)");
        CHECK_EQ(r.smd.core_address, 8000u, "and all words are counted");

        /* The memory keeps up: 2 words a tick. */
        st = run_paced(&r, OPS[k], 8000u, 2u, 1u);
        CHECK(!(st & ST_CHANNEL), "a memory that keeps up loses nothing");
        CHECK(!compare || !(st & ST_COMPARE), "compare: equal");

        /* No longer than the buffer: it all fits. */
        st = run_paced(&r, OPS[k], 4096u, 1u, 5u);
        CHECK(!(st & ST_CHANNEL), "4096 words fit in the buffer, however slow the bus");
    }

    /* The limit: 6000 words are made in 3375 ticks. With 1 word in 2 ticks the
     * memory has 1687 of them then, 4313 wait; with 2 in 3 it has 2250, 3750 wait. */
    st = run_paced(&r, ND_SMD_OP_READ, 6000u, 1u, 2u);
    CHECK(st & ST_CHANNEL, "4313 words waiting: too many");
    st = run_paced(&r, ND_SMD_OP_READ, 6000u, 2u, 3u);
    CHECK(!(st & ST_CHANNEL), "3750 words waiting: room for them");

    /* It reports on its own command, and a device clear takes it away. */
    st = run_paced(&r, ND_SMD_OP_READ, 8000u, 1u, 5u);
    CHECK(st & ST_CHANNEL, "again");
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    CHECK(!(rreg(&r, R_STATUS) & ST_CHANNEL), "gone with a device clear");

    /* With a disc the data waits for the memory: nothing is lost. */
    smd_program(&r, 0, 0, 0, 0, 0, 8192u);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    for (k = 0; r.smd.active && k < 200000u; k++)
    {
        rig_tick(&r);
        g_clock += 5u;
    }
    CHECK(!(rreg(&r, R_STATUS) & (ST_CHANNEL | ST_ACTIVE)), "a disc: no overrun");

    /* Nor when a device clear ended a test mode transfer half way before it: the
     * oscillator stops with the command it belongs to. */
    smd_program(&r, 0, 0, 052525, 0252, 0252, 8000u);
    smd_go(&r, 0, ND_SMD_OP_READ, CW_TEST);
    for (k = 0; k < 200u; k++)
        rig_tick(&r);
    CHECK(r.smd.active, "a test mode transfer under way");
    wreg(&r, R_CONTROL, cw(0, 0, CW_DEVCLEAR));
    rig_run(&r);
    smd_program(&r, 0, 0, 0, 0, 0, 8192u);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    for (k = 0; r.smd.active && k < 200000u; k++)
    {
        rig_tick(&r);
        g_clock += 5u;
    }
    CHECK(!(rreg(&r, R_STATUS) & (ST_CHANNEL | ST_ACTIVE)), "a disc after it: no overrun");
}

/* How long the drive takes (CDC 976x: 6, 30 and 55 ms, 3600 r/min; nd100x
 * smd_seek_ticks, smd_transfer_ticks). On a 75 MB pack: 823 cylinders, 18 sectors. */
static void test_drive_times(void)
{
    static rig        r;
    static nd_bus_hal hal;
    static const struct { uint16_t to; uint32_t ticks; const char *what; } seeks[] = {
        {   1,  3165u, "one cylinder: 6 ms" },
        { 275, 15825u, "a third of the stroke: 30 ms" },
        { 275,    10u, "the cylinder it is on" },
        { 822, 15825u + 13187u * 273u / 548u, "547 cylinders" },
        {   0, 29012u, "the full stroke: 55 ms" },
    };
    const uint32_t sector = 8809u / 18u;            /* 489 ticks */
    unsigned       i;
    printf("test_drive_times\n");

    hal = FAKE_HAL;
    hal.ticks = fk_ticks;
    g_clock = 0u;
    rig_init(&r, 0);
    r.store.size[0] = 75847680u;
    r.smd.base.hal = &hal;
    for (i = 0; i < sizeof(seeks) / sizeof(seeks[0]); i++)
    {
        smd_program(&r, 0, 0, seeks[i].to, 0, 0, 0);
        smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
        CHECK_EQ(r.smd.seek_delay[0], seeks[i].ticks, seeks[i].what);
        g_clock += r.smd.seek_delay[0];
        rig_tick(&r);
        CHECK(r.smd.on_cylinder[0], "arrived");
    }
    smd_program(&r, 0, 0, 1, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    g_clock += 3165u;
    rig_tick(&r);
    smd_go(&r, 0, ND_SMD_OP_RETURN_TO_ZERO, 0);
    CHECK_EQ(r.smd.seek_delay[0], 3165u, "return to zero from cylinder 1: 6 ms");
    g_clock += 3165u;
    rig_tick(&r);

    /* Sector 5 with the start of sector 3 under the heads, two sectors long. */
    g_clock = 18u * sector * 1000u + 3u * sector;
    smd_program(&r, 0, 100, 0, 0, 5, 1024);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_ticks(&r, 5000u);                       /* the data has long been moved */
    CHECK_EQ(r.smd.phase, ND_SMD_PHASE_END_PENDING, "the data is there, the drive not done");
    CHECK(!nd_smd_has_work(&r.smd), "nothing to do till then");
    g_clock += 4u * sector - 1u;
    rig_ticks(&r, 3u);
    CHECK(r.smd.active, "active till sector 6 has passed");
    g_clock += 1u;
    CHECK(nd_smd_has_work(&r.smd), "sector 6 has passed: work");
    rig_tick(&r);
    CHECK(!r.smd.active && !(rreg(&r, R_STATUS) & ST_ABNORMAL), "the read has ended");

    /* A transfer moves the heads itself, and leaves them there. */
    smd_program(&r, 0, 100, 1, 0, 0, 512);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_ticks(&r, 5000u);
    CHECK(r.smd.end_delay >= 3165u + sector && r.smd.end_delay < 3165u + 19u * sector,
          "a seek, the wait for sector 0, one sector");
    CHECK_EQ(r.smd.arm[0], 1u, "the heads stay on cylinder 1");
    g_clock += r.smd.end_delay;
    rig_tick(&r);

    /* The heads are where they are after a master clear too. */
    r.dev->vt->reset(r.dev);
    CHECK_EQ(r.smd.arm[0], 1u, "a master clear moves nothing");

    /* A format begins at sector 0: here that is just under the heads. */
    g_clock = 18u * sector * 2000u;
    smd_program(&r, 0, 100, 1, 0, 0, 2u * 36u);
    smd_go(&r, 0, ND_SMD_OP_WRITE_FORMAT, 0);
    rig_ticks(&r, 500u);
    CHECK_EQ(r.smd.end_delay, 2u * 18u * sector, "two tracks: two revolutions");
}

/* The layout is found when a pack is mounted, and the seek uses what was found. */
static void test_layout_found_beforehand(void)
{
    static rig r;
    printf("test_layout_found_beforehand\n");

    rig_init(&r, 0);
    CHECK_EQ(r.smd.pack[0].heads, 0, "not looked at yet");
    rig_ticks(&r, ND_SMD_PACK_TICKS * ND_SMD_MAX_UNITS);
    CHECK_EQ(r.smd.pack[0].heads, 5, "unit 0: 5 heads");
    CHECK_EQ(r.smd.pack[3].spt, 18, "unit 3: 18 sectors");

    r.store.size[1] = 0x12000000u;               /* a 288 MB pack on unit 1 */
    rig_ticks(&r, ND_SMD_PACK_TICKS * ND_SMD_MAX_UNITS);
    CHECK(r.smd.pack[1].image_bytes == 0x12000000u && r.smd.pack[1].heads != 5u, "another pack is seen");

    r.smd.pack[0].cylinders = 7;                 /* a mark: is this what a seek uses? */
    smd_program(&r, 0, 0, 3, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, 0);
    CHECK_EQ(r.smd.geo_max_cyl, 7, "the seek did not search");
}

/* With a reformatted track on the pack every sector of a transfer is looked for,
 * one a tick, on to the next head: the bad one is found wherever it is. */
static void test_field_search_one_a_tick(void)
{
    static rig r;
    unsigned ticks = 0;
    uint32_t f;
    nd_smd_track_format *t;
    printf("test_field_search_one_a_tick\n");

    rig_init(&r, 0);
    smd_program(&r, 0, 100, 0, 0, 0, 512);      /* one command to set the layout */
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);

    /* Cylinder 0, head 1: sector 2 has another number. */
    t = &r.smd.formats[0];
    t->unit = 0;
    t->head = 1;
    t->cylinder = 0;
    for (f = 0; f < ND_SMD_MAX_SECTORS_PER_TRACK; f++)
    {
        t->field[f][0] = 0;
        t->field[f][1] = (uint16_t)((1u << 8) | (f == 2u ? 99u : f));
    }
    r.smd.format_count = 1;

    /* From head 0 sector 0, as far as the sector before it: found. */
    smd_program(&r, 0, 100, 0, 0, 0, (r.smd.geo_spt + 2u) * 512u);
    smd_go(&r, 0, ND_SMD_OP_READ_PARITY, 0);
    rig_run(&r);
    CHECK(!(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH), "up to the bad sector: no error");

    /* One more sector: address mismatch, after one tick a sector. */
    r.store.reads = 0;
    smd_program(&r, 0, 100, 0, 0, 0, (r.smd.geo_spt + 3u) * 512u);
    smd_go(&r, 0, ND_SMD_OP_READ_PARITY, 0);
    rig_ticks(&r, 2);                           /* layout, check */
    while (r.smd.phase == ND_SMD_PHASE_START_FIELDS && ticks < 1000u)
    {
        rig_tick(&r);
        ticks++;
    }
    CHECK_EQ(ticks, r.smd.geo_spt + 3u, "one sector a tick");
    rig_run(&r);
    CHECK(rreg(&r, R_STATUS) & ST_ADDR_MISMATCH, "the bad sector: address mismatch");
    CHECK_EQ(r.store.reads, 0, "nothing read");
}

/* Every test, or with an argument one part of them: "places" the ones that try
 * every place the bus side can come in (seconds each), "clear" the master clear
 * alone, "rest" all others. CTest runs the parts side by side. */
int main(int argc, char **argv)
{
    const char *part = argc > 1 ? argv[1] : "";

    printf("=== NDDeviceCore: SMD DISC CONTROLLER (15MHz) ===\n");

    if (*part == 0 || strcmp(part, "places") == 0)
        test_break_in_everywhere();
    if (*part == 0 || strcmp(part, "clear") == 0)
        test_master_clear_everywhere();
    if (*part == 0 || strcmp(part, "rest") == 0)
    {
        test_addressing();
        test_register_multiplex();
        test_flipflop_loading();
        test_ma_wc_flipflop();
        test_read_transfer();
        test_write_transfer();
        test_read_parity();
        test_read_parity_fault();
        test_disk_not_ready();
        test_illegal_load();
        test_seek_error_on_illegal_address();
        test_seek_ops();
        test_no_interrupt_when_disabled();
        test_device_clear();
        test_m8_completes();
        test_m3_compare();
        test_m2_counts();
        test_range_check();
        test_seek_complete_rules();
        test_failed_transfer_progress();
        test_oncyl_and_illegal_per_op();
        test_geometry_by_size();
        test_select_release_no_hang();
        test_dma_error_isolation();
        test_mass_autoload();
        test_mass_autoload_ecc();
        test_default_is_15mhz();
        test_15mhz_single_write_loads_24_bits();
        test_controller_discriminator_bit();
        test_go_on_missing_unit();
        test_transfer_ends_later();
        test_control_word_while_active();
        test_illegal_load_off_cylinder();
        test_seek_timing();
        test_seek_complete_search();
        test_error_interrupt_rule();
        test_whole_sectors();
        test_write_fault();
        test_undefined_opcodes_stay_active();
        test_compare_not_abnormal();
        test_test_mode();
        test_long_mode();
        test_write_format();
        test_start_in_steps();
        test_device_clear_while_starting();
        test_layout_found_beforehand();
        test_drive_times();
        test_buffer_over_and_underrun();
        test_delays_by_the_clock();
        test_field_search_one_a_tick();
    }

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
