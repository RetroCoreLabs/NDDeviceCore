/**************************************************************************
** ND MULTI-CONTROLLER CONTENTION unit tests (DMA-STORAGE-CONCURRENCY §5.1) **
**                                                                       **
** GAP A of docs/design/DMA-STORAGE-CONCURRENCY.md: nothing drove TWO     **
** driver phase machines (each with its own storage<->DMA interleave)     **
** through the SAME shared nd_dma_engine + nd_storage_queue at once. The   **
** engine's own test_arbitration submits two BARE requests to the engine; **
** it never exercises two drivers that each do storage-read -> DMA-to-mem  **
** per block, contending for BOTH shared resources - which is exactly the  **
** floppy path where the "masked race" (GAP B) lives.                      **
**                                                                       **
** This test builds two synthetic drivers (the floppy's shape: submit a    **
** storage read that fills a block buffer, then on completion submit a DMA **
** that moves that buffer into ND memory, then the next block) sharing ONE **
** engine and ONE queue, and ENFORCES:                                     **
**   1. SINGLE BUS MASTER  - the fake bus fails any dma_start issued while  **
**      another word is in flight; a correct engine must never provoke it  **
**      (concurrent_start_attempts stays 0 across full contention).         **
**   2. NO CROSS-CONTAMINATION - after both finish, each driver's memory    **
**      region holds EXACTLY its own pattern and never a byte of the other. **
**   3. LIVENESS / FIFO      - both drivers complete within a bounded tick  **
**      budget (no starvation, no hang on a corrupt FIFO link).            **
**   4. CANARIES INTACT      - guard words bracket the shared engine, the   **
**      shared queue and each driver's block buffer; any wild write (the    **
**      GAP-B failure mode: a stray store landing on the engine's .bss or   **
**      past a block buffer) is caught here in a debuggable single process, **
**      not only as a hang on hardware.                                     **
**                                                                       **
** Teeth (a test never seen to FAIL is not a test): a final case DELIBERATELY**
** plants a foreign byte and a canary stomp and asserts the detectors fire. **
**                                                                       **
** Prints the machine-checkable verdict TB_RESULT: PASS/FAIL.             **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_dma.h"
#include "nd_storage.h"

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

/* ---- geometry ---------------------------------------------------------- */

#define RAM_WORDS        8192u
#define BLOCK_WORDS      64u            /* one storage block = 64 words = 128 B */
#define BLOCKS_PER_DRV   4u             /* each driver moves 4 blocks           */
#define DMA_LATENCY      3              /* >1 so the per-word poll is exercised */
#define STORE_LATENCY    2              /* polls before a block read completes  */

/* The word a driver expects at ND-memory word address `a`. Includes the driver
 * id so a byte that leaked from the other driver is unmistakable. */
static uint16_t pat(unsigned id, uint32_t a)
{
    return (uint16_t)(0xA000u | (id << 12) ^ (a * 2654435761u) ^ (a << 3));
}

/* ====================================================================== *
 *  Fake bus (the single DMA master) + RAM                                *
 * ====================================================================== */

typedef struct
{
    uint16_t ram[RAM_WORDS];

    bool     pending;              /* one word in flight */
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;

    int      starts;                       /* accepted dma_start calls */
    int      concurrent_start_attempts;    /* start issued while pending (MUST be 0) */
} fake_bus;

static bool fk_dma_start(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    fake_bus *b = (fake_bus *)ctx;
    if (b->pending)
    {
        /* A correct single-master engine never gets here: it only issues a new
         * word after its own poll cleared the previous one. If two drivers'
         * words ever overlapped on the bus, THIS fires - the collision GAP B
         * is about. */
        b->concurrent_start_attempts++;
        return false;
    }
    b->pending  = true;
    b->addr     = address;
    b->is_write = is_write;
    b->wdata    = wdata;
    b->latency  = DMA_LATENCY;
    b->starts++;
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

static bool fk_dma_busy(void *ctx) { return ((fake_bus *)ctx)->pending; }

static const nd_bus_hal FAKE_HAL = {
    .irq_set = NULL, .dma_start = fk_dma_start, .dma_poll = fk_dma_poll,
    .dma_busy = fk_dma_busy, .ticks = NULL
};

/* ====================================================================== *
 *  Fake storage backend (fills a block buffer with a per-unit pattern)   *
 * ====================================================================== */

typedef struct
{
    nd_storage_request *cur;
    int latency;
} fake_store;

static bool st_start(void *ctx, nd_storage_request *req)
{
    fake_store *s = (fake_store *)ctx;
    if (s->cur != NULL)
        return false;              /* backend serialises: one at a time */
    s->cur     = req;
    s->latency = STORE_LATENCY;
    return true;
}

static bool st_poll(void *ctx, nd_storage_request *req)
{
    fake_store *s = (fake_store *)ctx;
    if (s->cur != req)
        return false;
    if (--s->latency > 0)
        return false;
    s->cur = NULL;

    /* Fill the buffer so that word W of the media (media word = position/2 + i)
     * carries pat(unit, W). The driver DMAs 1:1 into RAM at mem_addr == media
     * word, so after DMA RAM[mem_addr + i] must equal pat(unit, mem_addr + i). */
    if (req->op == ND_STORAGE_READ_BLOCK && req->buffer != NULL)
    {
        uint32_t words = req->byte_count / 2u;
        uint32_t base  = (uint32_t)(req->position / 2u);
        uint16_t *w    = (uint16_t *)req->buffer;
        uint32_t i;
        for (i = 0; i < words; i++)
            w[i] = pat(req->unit, base + i);
    }
    req->result = (int32_t)req->byte_count;
    req->error  = false;
    req->done   = true;
    return true;
}

static bool st_busy(void *ctx) { return ((fake_store *)ctx)->cur != NULL; }

/* ====================================================================== *
 *  Synthetic driver: storage-read -> DMA-to-mem, one block at a time     *
 * ====================================================================== *
 * Same phase shape as nd_floppy_dma's FETCH -> STORAGE_READ -> DMA_TO_MEM  *
 * chain, but stripped to the two shared-resource submissions so the test   *
 * is about CONTENTION, not floppy specifics. Both drivers share ONE engine *
 * and ONE queue (passed in), proving the invariant of DMA-STORAGE-CONCURRENCY.*/

#define CANARY_LO 0xC0DEFACEu
#define CANARY_HI 0xFEEDBEEFu

typedef struct
{
    unsigned id;
    nd_dma_engine    *eng;         /* SHARED */
    nd_storage_queue *stq;         /* SHARED */

    uint32_t canary_pre;           /* brackets block_buf: catch OOB DMA write */
    uint16_t block_buf[BLOCK_WORDS];
    uint32_t canary_post;

    uint32_t mem_addr;             /* current ND-mem word address (== media word) */
    uint32_t blocks_left;

    nd_storage_request sreq;
    nd_dma_request     dreq;

    enum { PH_IDLE, PH_STORAGE, PH_DMA, PH_DONE } phase;
    bool     failed;               /* a submit was rejected unexpectedly */
} mc_driver;

/* forward */
static void drv_start_block(mc_driver *d);

static void drv_on_storage(void *requester, nd_storage_request *req)
{
    mc_driver *d = (mc_driver *)requester;
    if (req->error) { d->failed = true; d->phase = PH_DONE; return; }

    /* Block is in block_buf; now DMA it 1:1 into ND memory at mem_addr. */
    memset(&d->dreq, 0, sizeof d->dreq);
    d->dreq.dir         = ND_DMA_TO_MEMORY;
    d->dreq.mem_addr    = d->mem_addr;
    d->dreq.buffer      = d->block_buf;
    d->dreq.word_count  = BLOCK_WORDS;
    d->dreq.requester   = d;
    d->dreq.on_complete = NULL;    /* polled below via req.done */
    d->phase = PH_DMA;
    if (!nd_dma_submit(d->eng, &d->dreq))
        d->failed = true;
}

static void drv_start_block(mc_driver *d)
{
    memset(&d->sreq, 0, sizeof d->sreq);
    d->sreq.op          = ND_STORAGE_READ_BLOCK;
    d->sreq.unit        = (uint8_t)d->id;
    d->sreq.position    = (uint64_t)d->mem_addr * 2u;     /* media word == mem word */
    d->sreq.buffer      = (uint8_t *)d->block_buf;
    d->sreq.byte_count  = BLOCK_WORDS * 2u;
    d->sreq.requester   = d;
    d->sreq.on_complete = drv_on_storage;
    d->phase = PH_STORAGE;
    if (!nd_storage_submit(d->stq, &d->sreq))
        d->failed = true;
}

static void drv_init(mc_driver *d, unsigned id, uint32_t base_addr,
                     nd_dma_engine *eng, nd_storage_queue *stq)
{
    memset(d, 0, sizeof *d);
    d->id          = id;
    d->eng         = eng;
    d->stq         = stq;
    d->canary_pre  = CANARY_LO;
    d->canary_post = CANARY_HI;
    d->mem_addr    = base_addr;
    d->blocks_left = BLOCKS_PER_DRV;
    d->phase       = PH_IDLE;
}

/* Advance the driver's own phase machine (the DMA/storage FIFOs are ticked by
 * the caller). Returns true while still working. */
static bool drv_step(mc_driver *d)
{
    switch (d->phase)
    {
    case PH_IDLE:
        if (d->blocks_left == 0) { d->phase = PH_DONE; return false; }
        drv_start_block(d);
        return true;
    case PH_STORAGE:
        return true;               /* waiting on storage completion callback */
    case PH_DMA:
        if (d->dreq.done)
        {
            if (d->dreq.error) { d->failed = true; d->phase = PH_DONE; return false; }
            d->mem_addr    += BLOCK_WORDS;
            d->blocks_left -= 1u;
            d->phase = PH_IDLE;
        }
        return true;
    case PH_DONE:
    default:
        return false;
    }
}

static bool drv_canaries_ok(const mc_driver *d)
{
    return d->canary_pre == CANARY_LO && d->canary_post == CANARY_HI;
}

/* ====================================================================== *
 *  The contention test                                                   *
 * ====================================================================== */

/* Shared resources bracketed by canaries: a wild write onto the engine or
 * queue .bss (the GAP-B failure mode) trips one of these. */
typedef struct
{
    uint32_t         canary0;
    nd_dma_engine    engine;
    uint32_t         canary1;
    nd_storage_queue queue;
    uint32_t         canary2;
} guarded_shared;

static void test_two_drivers_contend(void)
{
    printf("test_two_drivers_contend\n");

    static fake_bus       bus;
    static fake_store     store;
    static guarded_shared sh;
    static mc_driver      A, B;

    memset(&bus, 0, sizeof bus);
    memset(&store, 0, sizeof store);
    memset(&sh, 0, sizeof sh);
    sh.canary0 = sh.canary1 = sh.canary2 = CANARY_LO;

    static const nd_storage_dev STORE_DEV = { st_start, st_poll, st_busy, NULL, &store };

    CHECK(nd_dma_engine_init(&sh.engine, &FAKE_HAL, &bus), "engine init");
    CHECK(nd_storage_queue_init(&sh.queue, &STORE_DEV), "queue init");

    /* Distinct, well-separated memory regions so any overlap is a real leak. */
    drv_init(&A, 1u, 100u,  &sh.engine, &sh.queue);
    drv_init(&B, 2u, 4000u, &sh.engine, &sh.queue);

    /* Kick BOTH on the same pass, then tick everything together so their
     * storage and DMA phases interleave through the one engine + one queue. */
    bool canary_tripped = false;
    int  guard = 0;
    const int GUARD_MAX = 200000;

    while ((A.phase != PH_DONE || B.phase != PH_DONE) && guard < GUARD_MAX)
    {
        drv_step(&A);
        drv_step(&B);

        /* Drain the shared DMA engine fully (SRAM-fast, like the firmware), and
         * advance the shared storage queue one step (async on real HW). */
        int dg = 0;
        while (!nd_dma_engine_idle(&sh.engine) && ++dg < 100000)
            nd_dma_engine_tick(&sh.engine);
        nd_storage_queue_tick(&sh.queue);

        if (sh.canary0 != CANARY_LO || sh.canary1 != CANARY_LO ||
            sh.canary2 != CANARY_LO || !drv_canaries_ok(&A) || !drv_canaries_ok(&B))
            canary_tripped = true;

        guard++;
    }

    CHECK(guard < GUARD_MAX, "both drivers completed within the tick budget (no hang)");
    CHECK(A.phase == PH_DONE && B.phase == PH_DONE, "both drivers reached DONE");
    CHECK(!A.failed && !B.failed, "no unexpected submit rejection");
    CHECK(!canary_tripped, "engine/queue/buffer canaries intact (no wild write)");

    /* (1) SINGLE MASTER: the fake bus never saw a second word start mid-flight. */
    CHECK_EQ(bus.concurrent_start_attempts, 0,
             "never two DMA words in flight at once (single bus master)");

    /* (3) exactly the words we expect were moved: 2 drivers x 4 blocks x 64. */
    CHECK_EQ(bus.starts, 2u * BLOCKS_PER_DRV * BLOCK_WORDS,
             "exactly the expected number of bus words issued");

    /* (2) NO CROSS-CONTAMINATION: each region holds EXACTLY its own pattern. */
    int a_bad = 0, b_bad = 0, a_has_b = 0, b_has_a = 0;
    for (uint32_t i = 0; i < BLOCKS_PER_DRV * BLOCK_WORDS; i++)
    {
        uint32_t aa = 100u  + i;
        uint32_t ba = 4000u + i;
        if (bus.ram[aa] != pat(1u, aa)) a_bad++;
        if (bus.ram[ba] != pat(2u, ba)) b_bad++;
        /* a byte carrying the OTHER driver's id in this region == a leak */
        if (bus.ram[aa] == pat(2u, aa)) a_has_b++;
        if (bus.ram[ba] == pat(1u, ba)) b_has_a++;
    }
    CHECK_EQ(a_bad, 0, "driver A region holds A's data word-for-word");
    CHECK_EQ(b_bad, 0, "driver B region holds B's data word-for-word");
    CHECK_EQ(a_has_b, 0, "no B data leaked into A's region");
    CHECK_EQ(b_has_a, 0, "no A data leaked into B's region");
}

/* TEETH: prove the contamination scan and the canary check actually fire, so a
 * green run above is meaningful and not a detector that can never fail. */
static void test_detectors_have_teeth(void)
{
    printf("test_detectors_have_teeth\n");

    /* Contamination detector: plant B's pattern inside A's region, confirm the
     * same scan the real test uses flags it. */
    static uint16_t ram[RAM_WORDS];
    memset(ram, 0, sizeof ram);
    for (uint32_t i = 0; i < BLOCK_WORDS; i++)
        ram[100u + i] = pat(1u, 100u + i);
    ram[100u + 5u] = pat(2u, 100u + 5u);          /* the planted foreign word */

    int leak = 0;
    for (uint32_t i = 0; i < BLOCK_WORDS; i++)
        if (ram[100u + i] == pat(2u, 100u + i)) leak++;
    CHECK(leak == 1, "contamination scan detects a planted foreign word (teeth)");

    /* Canary check: a stomped canary must read as tripped. */
    mc_driver d;
    drv_init(&d, 1u, 0u, NULL, NULL);
    CHECK(drv_canaries_ok(&d), "canaries read intact before stomp");
    d.canary_post = 0xDEADDEADu;
    CHECK(!drv_canaries_ok(&d), "canary check detects a stomp (teeth)");
}

/* ====================================================================== *
 *  REAL controllers: SMD and Winchester on the SAME interrupt level      *
 * ====================================================================== *
 * The two synthetic drivers above deliberately have no identity, so they
 * cannot catch the failure mode that matters once TWO REAL disc cores are
 * installed in one machine: both answer INTERRUPT LEVEL 11.
 *
 *   floppy DMA   1560-1567  ident 021
 *   SMD 15MHz    1540-1547  ident 017
 *   Winchester    500-507   ident 001
 *
 * If either core answers an IDENT PL11 that it did not raise, it steals the
 * other's interrupt and the guest services the wrong device. That is a
 * one-line mistake (comparing the LEVEL NUMBER instead of testing the
 * pending-interrupt bit) and nothing else in this suite would see it.
 *
 * This section installs both REAL cores on ONE shared nd_dma_engine and ONE
 * shared nd_storage_queue and checks identity, IDENT arbitration, and that
 * concurrent transfers keep the single-bus-master invariant with no
 * cross-contamination.
 */

#include "nd_smd.h"
#include "nd_winchester.h"

#define RC_UNITS        2u
#define RC_SMD_BYTES    37877760u   /* 5 * 18 * 411 * 1024 - the 38 MB SMD  */
#define RC_WD_BYTES     32117760u   /* 5 *  9 * 697 * 1024 - the 32 MB Wren */
#define RC_L11          ((uint16_t)(1u << 11))

/* A storage backend that SYNTHESISES data from the request position, so it
 * needs no backing array and can serve any LBA either card asks for. Word W
 * of the media reads back as pat(unit, W) - the same helper the synthetic
 * drivers use, so a byte that leaked from the other transfer is unmistakable. */
typedef struct
{
    nd_storage_request *cur;
    int latency;
} rc_store;

static bool rc_st_start(void *ctx, nd_storage_request *req)
{
    rc_store *s = (rc_store *)ctx;
    if (s->cur != NULL)
        return false;               /* backend serialises: one at a time */
    s->cur     = req;
    s->latency = STORE_LATENCY;
    return true;
}

static bool rc_st_poll(void *ctx, nd_storage_request *req)
{
    rc_store *s = (rc_store *)ctx;
    if (s->cur != req)
        return false;
    if (--s->latency > 0)
        return false;
    s->cur = NULL;

    if (req->op == ND_STORAGE_READ_BLOCK && req->buffer != NULL)
    {
        /* The cores read BIG-ENDIAN media bytes, so lay the pattern down as
         * bytes and let the core pack it - that also exercises the packing. */
        uint32_t words = req->byte_count / 2u;
        uint32_t base  = (uint32_t)(req->position / 2u);
        uint8_t *b     = req->buffer;
        uint32_t i;
        for (i = 0; i < words; i++)
        {
            uint16_t v = pat(req->unit, base + i);
            b[2u * i]      = (uint8_t)(v >> 8);
            b[2u * i + 1u] = (uint8_t)(v & 0xFFu);
        }
    }
    req->result = (int32_t)req->byte_count;
    req->error  = false;
    req->done   = true;
    return true;
}

static bool rc_st_busy(void *ctx) { return ((rc_store *)ctx)->cur != NULL; }

static bool rc_st_info(void *ctx, uint8_t unit, uint64_t *sz, bool *ro, bool *att)
{
    (void)ctx;
    if (unit >= RC_UNITS)
        return false;
    /* Both cards see a unit of their own smallest tabled geometry. The size is
     * per-CARD, not per-unit, but a single backend cannot tell them apart -
     * so use the SMD size, which is larger, and let the Winchester pick its
     * largest geometry. Neither test below depends on which one is chosen;
     * they depend on the two transfers landing in their own memory. */
    if (sz)  *sz  = RC_SMD_BYTES;
    if (ro)  *ro  = false;
    if (att) *att = true;
    return true;
}

static void test_real_controllers_coexist(void)
{
    static fake_bus  bus;
    static rc_store  store;
    nd_storage_dev   sdev;
    nd_dma_engine    eng;
    nd_storage_queue queue;
    static nd_smd        smd;
    static nd_winchester wd;
    nd_device *dsmd;
    nd_device *dwd;
    int guard;
    uint32_t i;

    memset(&bus, 0, sizeof(bus));
    memset(&store, 0, sizeof(store));

    sdev.start = rc_st_start;
    sdev.poll  = rc_st_poll;
    sdev.busy  = rc_st_busy;
    sdev.info  = rc_st_info;
    sdev.ctx   = &store;

    nd_dma_engine_init(&eng, &FAKE_HAL, &bus);
    nd_storage_queue_init(&queue, &sdev);

    CHECK(nd_smd_init(&smd, 0, &FAKE_HAL, &bus, &eng, &queue),
          "SMD core initialised on the shared engine and queue");
    CHECK(nd_winchester_init(&wd, 0, &FAKE_HAL, &bus, &eng, &queue),
          "Winchester core initialised on the SAME engine and queue");

    dsmd = nd_smd_device(&smd);
    dwd  = nd_winchester_device(&wd);

    /* ---- 1. distinct identity on a shared level ------------------------ */
    CHECK_EQ(dsmd->int_level, 11, "SMD is on interrupt level 11");
    CHECK_EQ(dwd->int_level,  11, "Winchester is on interrupt level 11 too");
    CHECK(dsmd->ident_code != dwd->ident_code,
          "the two cards have DIFFERENT ident codes on that shared level");
    CHECK_EQ(dsmd->ident_code, 017, "SMD ident 17 (octal)");
    CHECK_EQ(dwd->ident_code,  001, "Winchester ident 1");

    /* ---- 2. no IOX address overlap ------------------------------------- */
    CHECK(dwd->end_address < dsmd->start_address ||
          dsmd->end_address < dwd->start_address,
          "the two address blocks do not overlap");
    CHECK(!nd_device_claims(dsmd, dwd->start_address),
          "SMD does not claim the Winchester's base address");
    CHECK(!nd_device_claims(dwd, dsmd->start_address),
          "Winchester does not claim the SMD's base address");

    /* ---- 3. IDENT arbitration: only the card that raised it answers ---- *
     * Arm the WINCHESTER only, by enabling its interrupt on an idle
     * controller (sec 4.1). The SMD has raised nothing. */
    dwd->vt->write(dwd, dwd->start_address + 5, 0x0001);   /* control: int enable */
    CHECK((dwd->interrupt_bits & RC_L11) != 0, "Winchester raised level 11");
    CHECK((dsmd->interrupt_bits & RC_L11) == 0, "SMD raised nothing");

    CHECK_EQ(dsmd->vt->ident(dsmd, 11), 0,
             "the SMD must NOT answer an IDENT it did not raise");
    CHECK_EQ(dwd->vt->ident(dwd, 11), 001,
             "the Winchester answers its own IDENT with code 1");
    CHECK((dwd->interrupt_bits & RC_L11) == 0, "IDENT cleared the Winchester's line");

    /* Now the other way round: arm the SMD only. A control word with the
     * interrupt enable and no GO leaves it ready and interrupting. */
    dsmd->vt->write(dsmd, dsmd->start_address + 5, 0x0001);
    CHECK((dsmd->interrupt_bits & RC_L11) != 0, "SMD raised level 11");
    CHECK((dwd->interrupt_bits & RC_L11) == 0, "Winchester raised nothing");

    CHECK_EQ(dwd->vt->ident(dwd, 11), 0,
             "the Winchester must NOT answer an IDENT it did not raise");
    CHECK_EQ(dsmd->vt->ident(dsmd, 11), 017,
             "the SMD answers its own IDENT with code 17");

    /* Both armed at once: each answers with its OWN code and clears only its
     * own line - the daisy chain resolves them one at a time. */
    dsmd->vt->write(dsmd, dsmd->start_address + 5, 0x0001);
    dwd->vt->write(dwd, dwd->start_address + 5, 0x0001);
    CHECK((dsmd->interrupt_bits & RC_L11) != 0 &&
          (dwd->interrupt_bits & RC_L11) != 0, "both cards pending on level 11");

    CHECK_EQ(dwd->vt->ident(dwd, 11), 001, "Winchester answers first IDENT");
    CHECK((dsmd->interrupt_bits & RC_L11) != 0,
          "the SMD is STILL pending - one IDENT clears one card only");
    CHECK_EQ(dsmd->vt->ident(dsmd, 11), 017, "the SMD answers the next IDENT");
    CHECK((dsmd->interrupt_bits & RC_L11) == 0 &&
          (dwd->interrupt_bits & RC_L11) == 0, "both lines now clear");

    /* ---- 4. concurrent transfers over the shared engine and queue ------ *
     * SMD reads 256 words into RAM at 0x0400 from its CHS(0,0,2);
     * Winchester reads 256 words into RAM at 0x0800 from cylinder 0
     * sector 4. Different media positions, so different patterns - a byte
     * that crossed over is unmistakable. Both are started before either is
     * pumped, so they genuinely contend. */
    {
        const uint32_t SMD_MEM = 0x0400u, WD_MEM = 0x0800u;
        const uint32_t WORDS   = 256u;
        uint32_t smd_base, wd_base;

        /* SMD: core address in ONE write, block address I (head b8-15, sector
         * b0-7), word count in ONE write, then GO. On the default 15MHz card
         * the core address write is the first access of the shared flip-flop
         * and loads all 24 bits (bits 16-23 from A bits 0-7, which are 0 for
         * 0x0400); the word count write is the second access and loads bits
         * 0-15. On the single-write ECC card each write loads the whole value.
         * Either way the controller ends up with 0x0400 and 256. */
        dsmd->vt->write(dsmd, dsmd->start_address + 1, (uint16_t)SMD_MEM);
        dsmd->vt->write(dsmd, dsmd->start_address + 3, 0x0002); /* head 0, sector 2 */
        dsmd->vt->write(dsmd, dsmd->start_address + 7, (uint16_t)WORDS);
        dsmd->vt->write(dsmd, dsmd->start_address + 5,
                        (uint16_t)(0x0004u | (0u << 7) | (0u << 11))); /* GO, M0 */

        /* Winchester: memory address HI then LO, block address
         * (cylinder b15-5, sector b4-0), word count in ONE write, then GO. */
        dwd->vt->write(dwd, dwd->start_address + 1, 0x0000);        /* HI */
        dwd->vt->write(dwd, dwd->start_address + 1, (uint16_t)WD_MEM); /* LO */
        dwd->vt->write(dwd, dwd->start_address + 3, 0x0004);        /* cyl 0, sect 4 */
        dwd->vt->write(dwd, dwd->start_address + 7, (uint16_t)WORDS);
        dwd->vt->write(dwd, dwd->start_address + 5, 0x0004);        /* GO, M0 */

        /* Pump both to completion. */
        guard = 0;
        while ((smd.phase != ND_SMD_PHASE_IDLE ||
                wd.phase  != ND_WD_PHASE_IDLE  ||
                !nd_dma_engine_idle(&eng) ||
                !nd_storage_queue_idle(&queue)) && guard < 2000000)
        {
            dsmd->vt->tick(dsmd);
            dwd->vt->tick(dwd);
            nd_dma_engine_tick(&eng);
            nd_storage_queue_tick(&queue);
            guard++;
        }
        CHECK(guard < 2000000, "both real controllers completed - no starvation");

        /* THE invariant: one bus master. The engine must never have issued a
         * dma_start while another word was in flight. */
        CHECK_EQ(bus.concurrent_start_attempts, 0,
                 "single bus master held with two REAL controllers contending");

        /* Each transfer's own pattern, and only its own. The media word for a
         * transfer starting at byte position P is P/2. */
        smd_base = (2u * 1024u) / 2u;          /* SMD LBA 2, 1024-byte sectors */
        wd_base  = (4u * 1024u) / 2u;          /* WD  LBA 4, 1024-byte sectors */

        for (i = 0; i < WORDS; i++)
        {
            if (bus.ram[SMD_MEM + i] != pat(0, smd_base + i))
            {
                CHECK(false, "SMD region holds its own pattern, uncontaminated");
                break;
            }
        }
        if (i == WORDS)
            CHECK(true, "SMD region holds its own pattern, uncontaminated");

        for (i = 0; i < WORDS; i++)
        {
            if (bus.ram[WD_MEM + i] != pat(0, wd_base + i))
            {
                CHECK(false, "Winchester region holds its own pattern, uncontaminated");
                break;
            }
        }
        if (i == WORDS)
            CHECK(true, "Winchester region holds its own pattern, uncontaminated");

        /* Neither ran past its word count into the other's region. */
        CHECK_EQ(bus.ram[SMD_MEM + WORDS], 0, "SMD did not overrun its word count");
        CHECK_EQ(bus.ram[WD_MEM + WORDS], 0, "Winchester did not overrun its word count");
    }
}

int main(void)
{
    printf("=== NDDeviceCore: MULTI-CONTROLLER CONTENTION ===\n");

    test_two_drivers_contend();
    test_detectors_have_teeth();
    test_real_controllers_coexist();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");
    return (g_failures == 0) ? 0 : 1;
}
