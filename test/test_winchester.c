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

static const nd_bus_hal FAKE_HAL = {
    .irq_set   = fk_irq_set,
    .dma_start = fk_dma_start,
    .dma_poll  = fk_dma_poll,
    .dma_busy  = fk_dma_busy,
    .ticks     = NULL
};

/* --- Fake Winchester image (block backend) ------------------------------ *
 * The unit REPORTS the smallest tabled Winchester (CDC-9415-5 Wren:
 * 5 heads * 9 spt * 697 cyl * 1024 bytes) so nd_winchester selects that
 * geometry, while the backing RAM slice is tiny; every test keeps its LBAs
 * inside it. */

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
#define ST_NOT_USED12 (1u << 12)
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
    while ((r->wd.phase != ND_WD_PHASE_IDLE ||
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
    CHECK((st & ST_NOT_USED12) == 0, "status bit 12 is always 0");
    CHECK((st & ST_CONTR_ID) != 0, "3041: status bit 13 always 1");

    nd_winchester_set_controller(&r.wd, ND_WD_CONTR_3038);
    st = status(&r);
    CHECK((st & ST_CONTR_ID) == 0,
          "3038: status bit 13 follows the r/w gate, idle = 0");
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

        CHECK(r.wd.phase != ND_WD_PHASE_IDLE || r.wd.words_left == 0,
              "M0 left IDLE - the phase machine started");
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
        CHECK_EQ(r.wd.cylinder_pos[0], 697,
                 "M4: arm clamps at the last cylinder of the selected geometry");

        /* Each unit has its OWN arm. */
        wreg(&r, R_LOAD_WC, 42);
        wreg(&r, R_CONTROL, cw(1, ND_WD_OP_SEEK, 0, CW_ACTIVE | CW_DIRECTION));
        rig_run(&r);
        CHECK_EQ(r.wd.cylinder_pos[1], 42, "unit 1 has its own arm position");
        CHECK_EQ(r.wd.cylinder_pos[0], 697, "unit 0's arm did not move");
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

        /* Head 9 does not exist on a 5-head drive. */
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 9, CW_ACTIVE));
        rig_run(&r);
        CHECK((status(&r) & ST_ADDR_MISM) != 0, "head past the head count mismatches");

        /* Test mode bypasses the bounds check (sec 3.4). */
        rig_init(&r, 0);
        setup_transfer(&r, 0x0100, 0, 20, 0);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE | CW_TEST));
        rig_run(&r);
        CHECK((status(&r) & ST_ADDR_MISM) == 0,
              "test mode bypasses the address bounds check");
    }

    /* --- 18. a DMA bus error becomes a channel error (status b11) -------- */
    {
        rig_init(&r, 0);
        r.bus.force_err = true;
        r.bus.force_err_addr = 0x0100;

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE));
        rig_run(&r);

        st = status(&r);
        CHECK((st & ST_DMA_ERR) != 0,
              "a DMA bus error sets status b11 (FIFO/DMA channel error)");
        CHECK((st & ST_ACTIVE) == 0, "a DMA bus error terminates - no hang");
        CHECK_EQ(r.wd.phase, ND_WD_PHASE_IDLE, "phase machine returned to IDLE");
    }

    /* --- 19. a media read fault becomes a CRC error (status b9) ---------- */
    {
        rig_init(&r, 0);
        /* Position past the fake media slice makes fs_poll report an error. */
        setup_transfer(&r, 0x0100, 60, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ACTIVE | CW_TEST));
        rig_run(&r);

        st = status(&r);
        CHECK((st & ST_CRC_ERR) != 0, "a media read fault sets the CRC error bit");
        CHECK((st & ST_ACTIVE) == 0,  "a media read fault terminates - no hang");
    }

    /* --- 20. device clear zeroes the transfer registers ------------------ */
    {
        rig_init(&r, 0);
        setup_transfer(&r, 0x1234, 9, 3, 0777);
        wreg(&r, R_CONTROL, CW_DEVCLEAR);

        CHECK_EQ(r.wd.memory_address, 0,    "device clear zeroed the memory address");
        CHECK_EQ(r.wd.memory_address_hi, 0, "device clear zeroed the address HI byte");
        CHECK_EQ(r.wd.word_counter, 0,      "device clear zeroed the word count");
        CHECK_EQ(r.wd.block_address, 0,     "device clear zeroed the block address");
        CHECK((status(&r) & ST_ACTIVE) == 0, "device clear leaves the card inactive");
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

    /* --- 23. an ERROR completion interrupts when error interrupts are on - */
    {
        rig_init(&r, 0);
        r.store.attached[0] = false;

        setup_transfer(&r, 0x0100, 0, 0, 512);
        wreg(&r, R_CONTROL, cw(0, ND_WD_OP_READ, 0, CW_ERR_INT | CW_ACTIVE));
        rig_run(&r);

        CHECK((r.dev->interrupt_bits & L11) != 0,
              "an error completion interrupts when error interrupts are enabled");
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

    printf("=== %d of %d checks passed ===\n", g_checks - g_failures, g_checks);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");
    return g_failures ? 1 : 0;
}
