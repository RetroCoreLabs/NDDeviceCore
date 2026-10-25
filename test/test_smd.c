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
**   - seek: M4/M6/M7 set seekComplete/onCylinder, M7 clears seekError   **
**   - interrupt only when enabled; IDENT returns 017 and clears it      **
**   - device clear resets state                                         **
**   - M8 run-ECC COMPLETES (does not hang) - the anti-hang divergence   **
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

    int      irq_calls;
    bool     irq_last_active;
    int      dma_starts;    /* memory cycles the controller asked for */
} fake_bus;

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
    if (out_err)
        *out_err = false;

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
    int      reads;         /* READ_BLOCK requests served */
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
#define ST_ABNORMAL (1u << 12)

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
 * media), so the command ends through the same error path as an M0 - the unit
 * goes not-ready, the command stops, and no memory cycle is made. */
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
    CHECK(st & ST_NOTREADY, "M2 fault: unit not ready (b13)");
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

    rig_run(&r); /* drain the aborted transfer's outstanding request */
}

static void test_seek_ops(void)
{
    static rig r;
    printf("test_seek_ops\n");

    /* M4 initiate-seek: completes, sets this unit's seek-complete bit. */
    rig_init(&r, 0);
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_INITIATE_SEEK, CW_INT_EN);
    rig_run(&r);
    CHECK(r.smd.seek_complete_bits & (1 << 0), "M4 sets seek-complete for the unit");
    CHECK(!r.smd.active, "M4 completes (not active)");
    CHECK_EQ(r.dev->interrupt_bits, (1u << 11), "M4 raises interrupt when enabled");

    /* M6 seek-complete-search: onCylinder + seek-complete for the unit. */
    rig_init(&r, 0);
    smd_program(&r, 1, 0, 0, 0, 0, 0);
    smd_go(&r, 1, ND_SMD_OP_SEEK_COMPLETE, 0);
    rig_run(&r);
    CHECK(r.smd.on_cylinder[1], "M6 sets on-cylinder");
    CHECK(r.smd.seek_complete_bits & (1 << 1), "M6 sets seek-complete for the unit");

    /* M7 return-to-zero: clears the seek error (only M7 does). */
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
    CHECK_EQ(r.smd.core_address, MEM + WC, "M3 mismatch: ran to the word count");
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
 * 1536), not the values loaded before the GO. Abnormal completion (b12) and
 * not-ready (b13) are set. The fake media is 64 KB: LBA 62 + 3072 bytes runs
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
    CHECK(st & ST_NOTREADY, "failed transfer: not-ready b13");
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

    rig_init(&r, 0);
    r.store.size[0] = 20u * 1024u * 1024u;      /* smaller than every drive */
    smd_program(&r, 0, 0, 0, 0, 0, 0);
    smd_go(&r, 0, ND_SMD_OP_READ, 0);
    rig_run(&r);
    CHECK(r.smd.geo_heads == 5u && r.smd.geo_max_cyl == 411u, "20 MiB: smallest entry (5/411)");
}

int main(void)
{
    printf("=== NDDeviceCore: SMD DISC CONTROLLER (15MHz) ===\n");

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

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
