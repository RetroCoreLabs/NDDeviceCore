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
**   - 24-bit core address + word count flip-flop loading (HI then LO)   **
**   - CHS -> LBA (S as-is): a read at C/H/S=0/1/2 lands the sector at    **
**     LBA 20 (= (0*5+1)*18+2) for the 38MB geometry                     **
**   - M0 read: correct big-endian sectors reach ND RAM (spanning >1 DMA **
**     block so chunking runs); M1 write: ND RAM reaches the image       **
**   - status: ready after completion; diskUnitNotReady forced with no   **
**     attached disk; illegalLoad when loading a register while active   **
**   - seek: M4/M6/M7 set seekComplete/onCylinder, M7 clears seekError   **
**   - interrupt only when enabled; IDENT returns 017 and clears it      **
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

static const nd_bus_hal FAKE_HAL = {
    .irq_set   = fk_irq_set,
    .dma_start = fk_dma_start,
    .dma_poll  = fk_dma_poll,
    .dma_busy  = fk_dma_busy,
    .ticks     = NULL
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

static uint16_t cw(unsigned unit, unsigned opcode, unsigned flags)
{
    return (uint16_t)(flags | ((unit & 7u) << 7) | ((opcode & 0xFu) << 11));
}

static void rig_init(rig *r, uint8_t thumbwheel)
{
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

/* Tick {device, engine, storage} until the phase machine is idle. */
static void rig_run(rig *r)
{
    int guard = 0;
    while ((r->smd.phase != ND_SMD_PHASE_IDLE ||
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

    /* Core address: HI 8 bits then LO 16 (maw flip-flop). */
    wreg(r, R_LOAD_MEM, (uint16_t)((mem >> 16) & 0xFFu));
    wreg(r, R_LOAD_MEM, (uint16_t)(mem & 0xFFFFu));

    /* Word count: HI 8 bits then LO 16 (wcw flip-flop). */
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
     * 15MHz card (the default is now the single-write ECC card). */
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);

    /* Reads return 0 until a unit is selected. */
    CHECK_EQ(rreg(&r, R_STATUS), 0, "no read before a unit is selected");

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
    /* This test is about the 15MHz card's HI/LO register flip-flops; the default
     * model is now the single-write ECC card, so select the 15MHz card. */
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

    /* M6 seek-complete-search: onCylinder + seek-complete, ALSO clears a pending
     * seek error (oracle SEEK_COMPLETE sets seekError=0). */
    rig_init(&r, 0);
    r.smd.seek_error = true;
    smd_program(&r, 1, 0, 0, 0, 0, 0);
    smd_go(&r, 1, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_run(&r);
    CHECK(r.smd.on_cylinder[1], "M6 sets on-cylinder");
    CHECK(r.smd.seek_complete_bits & (1 << 1), "M6 sets seek-complete for the unit");
    CHECK(!r.smd.seek_error, "M6 clears the seek error (oracle: M4/M6/M7 all do)");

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
    CHECK(r.smd.seek_complete_bits & (1 << 0), "device clear sets seek-complete bit");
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
    CHECK(r.smd.disk_unit_not_ready[0],
          "DMA bus error flags the unit not-ready (READ_ERROR)");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11),
             "DMA bus error raises the error interrupt");
    CHECK_EQ(r.bus.ram[MEM + 3u], 0, "the faulting word never reached ND memory");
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
 * WORD-COUNTER WRITE COUNT - resolved from primary sources:
 *   The delilah MASS boot microcode writes the WORD COUNTER (N+7) only ONCE with
 *   002000 oct. The 15MHz SMD word counter is a two-write HI8-then-LO16 flip-flop
 *   (ND-11.020.01 sec.2.8: "increased from 16 to 24 bits ... loaded by two
 *   successive instructions"), so a single write there loads only the HI byte
 *   (002000 & 0xFF == 0) -> a zero-length boot. But the OLDER ECC disk controller
 *   loads both the core address and the word counter in a SINGLE write: its own
 *   IOX examples (ND-11.013.01A EN sec.8.1) show "LDA WC / IOX WC" and "IOX LCA"
 *   as single loads, with the word count range 1-2000B (16-bit). The ECC card
 *   answers the SAME IOX base/ident as the 15MHz SMD (that manual's sec: IOX
 *   1550, ident 20), i.e. 1540/1550 is one slot served by either generation.
 *
 *   So the mass-storage boot works on the SINGLE-WRITE (non-flip-flop) controller
 *   - which is what nd_smd now models via nd_smd_set_controller / has_flipflops
 *   (default 15MHz two-write; ND_SMD_CTRL_ECC_DISC = single-write). This
 *   test keeps the DEFAULT 15MHz model and uses the documented two-write contract
 *   (the SINTRAN driver sequence); test_mass_autoload_ecc below proves the
 *   REAL single +7 boot write against the ECC model. The nd100x oracle agrees
 *   (deviceSMD.c:620 gates LoadWordCounter on hasFlipFlops). */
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
    /* This test drives the documented TWO-write SINTRAN driver sequence, so it
     * selects the 15MHz card (the default is now the single-write ECC card;
     * test_mass_autoload_ecc covers the single +7 boot write on that model). */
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
 * the faithful boot-contract test (test_mass_autoload above uses the two-write
 * SINTRAN driver sequence on the default 15MHz model). Primary sources:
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

/* The PRODUCTION default after nd_smd_init is the ECC / single-write card (no
 * register flip-flops), matching ND_SMD.v's HAS_WC_FLIPFLOP=0 default, so a
 * plain build boots the SMD image. Checked straight after init, before any
 * nd_smd_set_controller override. */
static void test_default_is_ecc(void)
{
    static rig r;
    printf("test_default_is_ecc\n");
    rig_init(&r, 0);
    CHECK(!nd_smd_has_flipflops(&r.smd), "default model is ECC (single-write, no flip-flops)");
    CHECK_EQ(r.smd.controller, ND_SMD_CTRL_ECC_DISC, "default controller is ND_SMD_CTRL_ECC_DISC");

    /* And the boot primitive works on the default: a single +7 write of 002000
     * loads the full 1024 count (not 0 as it would on a flip-flop card). */
    wreg(&r, R_CONTROL, cw(0, 0, 0));   /* select unit 0, CWR=0 */
    wreg(&r, R_LOAD_WC, 02000);         /* ONE write */
    CHECK_EQ(r.smd.word_counter, 02000, "default ECC: single +7 write loads full 1024 count");
    CHECK_EQ(r.smd.word_counter_hi, 0, "default ECC: HI count byte stays 0");
}

/* The 15MHz model still REQUIRES two writes: a single +7 write must
 * leave the count at 0 (HI byte only). This pins the divergence the boot hinges
 * on - the exact behavior that makes the ECC model necessary. */
static void test_15mhz_single_write_is_zero(void)
{
    static rig r;
    printf("test_15mhz_single_write_is_zero\n");
    rig_init(&r, 0);
    /* Select the 15MHz card explicitly (the default is now the single-write ECC
     * card); this test pins the two-write requirement that model still has. */
    nd_smd_set_controller(&r.smd, ND_SMD_CTRL_SMD_15MHZ);
    CHECK(nd_smd_has_flipflops(&r.smd), "15MHz model has flip-flops");

    wreg(&r, R_CONTROL, cw(0, 0, 0));        /* select unit 0, CWR=0            */
    wreg(&r, R_LOAD_WC, 02000);              /* ONE write -> HI byte only       */
    CHECK_EQ(r.smd.word_counter, 0, "15MHz: single +7 write leaves LO count 0");
    CHECK_EQ(r.smd.word_counter_hi, 0, "15MHz: 002000 & 0xFF == 0 in the HI byte");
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

    /* 15MHz SMD: seek-condition bit 12 set, ECC-pattern bit 14 clear. (Default
     * is now the ECC card, so select the 15MHz card explicitly.) */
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

int main(void)
{
    printf("=== NDDeviceCore: SMD DISC CONTROLLER (15MHz) ===\n");

    test_addressing();
    test_register_multiplex();
    test_flipflop_loading();
    test_read_transfer();
    test_write_transfer();
    test_disk_not_ready();
    test_illegal_load();
    test_seek_error_on_illegal_address();
    test_seek_ops();
    test_no_interrupt_when_disabled();
    test_device_clear();
    test_m8_completes();
    test_select_release_no_hang();
    test_dma_error_isolation();
    test_mass_autoload();
    test_mass_autoload_ecc();
    test_default_is_ecc();
    test_15mhz_single_write_is_zero();
    test_controller_discriminator_bit();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
