/**************************************************************************
** ND DMA ENGINE unit tests                                              **
**                                                                       **
** Exercises nd_dma.c against a fake bus with a realistic non-blocking   **
** DMA model (a transfer takes DMA_LATENCY polls, so the per-word start/ **
** poll handshake is actually exercised, not short-circuited). Proves:   **
**   - a memory WRITE lands the buffer in RAM, word for word             **
**   - a memory READ pulls RAM into the buffer, word for word            **
**   - the engine is a SINGLE bus master: when two devices submit at     **
**     once, the second does not advance until the first has finished,   **
**     and completions fire in strict FIFO order                         **
**   - a bus error ends its request and does NOT stall the queue         **
**   - a zero-word request completes with no bus cycle (completion       **
**     sequencing for a driver phase machine)                            **
**                                                                       **
** Prints the machine-checkable verdict TB_RESULT: PASS/FAIL.            **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_dma.h"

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

/* --- Fake bus: RAM + a non-blocking DMA master with real latency -------- */

#define RAM_WORDS   4096
#define DMA_LATENCY 3        /* polls before a word completes (>1 => real polling) */

typedef struct
{
    uint16_t ram[RAM_WORDS];

    /* the single in-flight word */
    bool     pending;
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;

    long     force_err_addr;   /* address that faults, or -1 for none */

    /* instrumentation */
    int      starts;           /* how many dma_start were ACCEPTED */
} fake_bus;

static bool fk_dma_start(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    fake_bus *b = (fake_bus *)ctx;
    if (b->pending)
        return false;                 /* master busy - only one word at a time */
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
        return false;                 /* still in flight */

    b->pending = false;

    bool err = (b->force_err_addr >= 0 && (uint32_t)b->force_err_addr == b->addr);
    if (out_err)
        *out_err = err;

    if (!err)
    {
        if (b->is_write)
        {
            if (b->addr < RAM_WORDS)
                b->ram[b->addr] = b->wdata;
        }
        else
        {
            if (out_rdata)
                *out_rdata = (b->addr < RAM_WORDS) ? b->ram[b->addr] : 0u;
        }
    }
    return true;
}

static bool fk_dma_busy(void *ctx)
{
    fake_bus *b = (fake_bus *)ctx;
    return b->pending;
}

static const nd_bus_hal FAKE_HAL = {
    .irq_set   = NULL,
    .dma_start = fk_dma_start,
    .dma_poll  = fk_dma_poll,
    .dma_busy  = fk_dma_busy,
    .ticks     = NULL
};

static void fake_bus_reset(fake_bus *b)
{
    memset(b, 0, sizeof(*b));
    b->force_err_addr = -1;
}

/* --- Completion instrumentation ---------------------------------------- */

/* A requester tag; on_complete appends its id to a global order log so the
 * test can prove FIFO completion order across two "devices". */
static int  g_order[8];
static int  g_order_len = 0;
static bool g_last_error[8];   /* indexed by requester id */

static void on_complete(void *requester, nd_dma_request *req)
{
    int id = (int)(long)requester;
    if (g_order_len < (int)(sizeof(g_order) / sizeof(g_order[0])))
        g_order[g_order_len++] = id;
    g_last_error[id] = req->error;
}

/* Run the engine until it is idle (bounded, so a hang fails instead of loops) */
static int drain(nd_dma_engine *e)
{
    int ticks = 0;
    while (!nd_dma_engine_idle(e) && ticks < 100000)
    {
        nd_dma_engine_tick(e);
        ticks++;
    }
    return ticks;
}

/* pattern helper - a predictable word for address a */
static uint16_t pat(uint32_t a) { return (uint16_t)(0x5A5Au ^ a ^ (a << 3)); }

/* --- Tests ------------------------------------------------------------- */

static void test_write_to_memory(void)
{
    fake_bus bus; nd_dma_engine e; nd_dma_request req;
    uint16_t buf[16];

    printf("test_write_to_memory\n");
    fake_bus_reset(&bus);
    CHECK(nd_dma_engine_init(&e, &FAKE_HAL, &bus), "engine init");
    CHECK(nd_dma_engine_idle(&e), "idle at start");

    for (int i = 0; i < 16; i++)
        buf[i] = pat(1000u + i);

    memset(&req, 0, sizeof(req));
    req.dir         = ND_DMA_TO_MEMORY;
    req.mem_addr    = 1000;
    req.buffer      = buf;
    req.word_count  = 16;
    req.requester   = (void *)(long)0;
    req.on_complete = on_complete;

    g_order_len = 0;
    CHECK(nd_dma_submit(&e, &req), "submit write");
    CHECK(!nd_dma_engine_idle(&e), "busy after submit");

    drain(&e);

    CHECK(req.done, "request done");
    CHECK(!req.error, "no error");
    CHECK_EQ(g_order_len, 1, "one completion");
    CHECK_EQ(bus.starts, 16, "exactly 16 bus words issued");

    int mismatch = 0;
    for (uint32_t i = 0; i < 16; i++)
        if (bus.ram[1000 + i] != pat(1000 + i)) mismatch++;
    CHECK_EQ(mismatch, 0, "RAM matches buffer word-for-word");
}

static void test_read_from_memory(void)
{
    fake_bus bus; nd_dma_engine e; nd_dma_request req;
    uint16_t buf[16];

    printf("test_read_from_memory\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);

    for (uint32_t i = 0; i < 16; i++)
        bus.ram[2000 + i] = pat(2000 + i);
    memset(buf, 0, sizeof(buf));

    memset(&req, 0, sizeof(req));
    req.dir         = ND_DMA_FROM_MEMORY;
    req.mem_addr    = 2000;
    req.buffer      = buf;
    req.word_count  = 16;
    req.requester   = (void *)(long)0;
    req.on_complete = on_complete;

    g_order_len = 0;
    CHECK(nd_dma_submit(&e, &req), "submit read");
    drain(&e);

    CHECK(req.done && !req.error, "read completed cleanly");
    int mismatch = 0;
    for (uint32_t i = 0; i < 16; i++)
        if (buf[i] != pat(2000 + i)) mismatch++;
    CHECK_EQ(mismatch, 0, "buffer matches RAM word-for-word");
}

/* Per-word work (nd_dma_submit_words): media byte order both ways, and a master
 * that refuses a word is offered the SAME word again, not the next one. */
static int g_refuse;            /* refuse this many dma_start calls in a row */
static int g_fetches;

static bool fk_dma_start_refusing(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    if (g_refuse > 0)
    {
        g_refuse--;
        return false;
    }
    g_refuse = 1;
    return fk_dma_start(ctx, address, is_write, wdata);
}

static uint16_t count_fetch(void *requester, const nd_dma_request *req, uint32_t index)
{
    g_fetches++;
    return nd_dma_media_fetch(requester, req, index);
}

static void test_words_as_they_pass(void)
{
    static const nd_bus_hal refusing = {
        .dma_start = fk_dma_start_refusing, .dma_poll = fk_dma_poll,
        .dma_busy = fk_dma_busy
    };
    fake_bus bus; nd_dma_engine e; nd_dma_request req;
    uint16_t buf[8];
    uint8_t *b = (uint8_t *)buf;
    uint32_t i;
    int bad = 0;

    printf("test_words_as_they_pass\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &refusing, &bus);
    g_refuse = 3;
    g_fetches = 0;

    for (i = 0; i < 16u; i++)
        b[i] = (uint8_t)(0x10u + i);

    memset(&req, 0xA5, sizeof(req));
    req._queued     = false;
    req.dir         = ND_DMA_TO_MEMORY;
    req.mem_addr    = 100;
    req.buffer      = buf;
    req.word_count  = 8;
    req.requester   = NULL;
    req.on_complete = NULL;
    CHECK(nd_dma_submit_words(&e, &req, count_fetch, NULL), "submit media write");
    drain(&e);
    for (i = 0; i < 8u; i++)
        if (bus.ram[100u + i] != (uint16_t)(((0x10u + 2u * i) << 8) | (0x11u + 2u * i))) bad++;
    CHECK_EQ(bad, 0, "media bytes reach memory high byte first");
    CHECK(g_fetches > 8, "refused words were asked for again");

    memset(buf, 0, sizeof(buf));
    req.dir = ND_DMA_FROM_MEMORY;
    CHECK(nd_dma_submit_words(&e, &req, NULL, nd_dma_media_store), "submit media read");
    drain(&e);
    bad = 0;
    for (i = 0; i < 16u; i++)
        if (b[i] != (uint8_t)(0x10u + i)) bad++;
    CHECK_EQ(bad, 0, "memory words become media bytes high byte first");

    /* A plain submit of the same struct afterwards does no per-word work. */
    CHECK(nd_dma_submit(&e, &req), "plain submit after a per-word one");
    drain(&e);
    CHECK_EQ(buf[0], 0x1011u, "plain submit moves host words");
}

/* Two devices submit at once: prove single-master arbitration + FIFO order. */
/* The bus master's interrupt takes a word and starts the next: a whole transfer
 * with no tick at all, and the completion only in the next tick. */
static void test_words_without_ticks(void)
{
    fake_bus bus; nd_dma_engine e; nd_dma_request req;
    uint16_t buf[32];
    unsigned i, calls = 0, wrong = 0;

    printf("test_words_without_ticks\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);
    CHECK(!nd_dma_engine_word(&e), "nothing queued");
    for (i = 0; i < 32u; i++)
        buf[i] = pat(300u + i);
    memset(&req, 0, sizeof(req));
    req.dir = ND_DMA_TO_MEMORY; req.mem_addr = 300; req.buffer = buf; req.word_count = 32;
    req.on_complete = on_complete;
    g_order_len = 0;
    nd_dma_submit(&e, &req);
    nd_dma_engine_tick(&e);                     /* the first word */
    while (!nd_dma_engine_word(&e) && calls < 1000u)
        calls++;
    for (i = 0; i < 32u; i++)
        if (bus.ram[300u + i] != pat(300u + i))
            wrong++;
    CHECK(wrong == 0u && bus.starts == 32, "all words moved without a tick");
    CHECK(g_order_len == 0 && !req.done, "not told from the interrupt");
    CHECK(nd_dma_engine_word(&e) && bus.starts == 32, "nothing more happens there");
    CHECK(nd_dma_engine_tick(&e) && g_order_len == 1 && req.done && !req.error &&
          req.words_moved == 32u, "the next tick tells it, once");
    CHECK(nd_dma_engine_idle(&e), "idle");

    /* A bus error in the interrupt. */
    bus.force_err_addr = 305;
    nd_dma_submit(&e, &req);
    nd_dma_engine_tick(&e);
    for (calls = 0; !nd_dma_engine_word(&e) && calls < 1000u; calls++) { }
    CHECK(nd_dma_engine_tick(&e) && req.error && req.words_moved == 5u, "error: told by the tick, 5 words");
}

/* Our own memory, 01000-01770 (not a whole number of ticks): never a bus cycle for it, and a transfer runs
 * from bus memory into it and out again. */
#define OWN_FIRST 01000u
#define OWN_LAST  01770u
#define OWN_WORDS (OWN_LAST - OWN_FIRST + 1u)
static unsigned g_own_outside;      /* asked for a word that is not ours */
static uint16_t g_own[OWN_LAST - OWN_FIRST + 1u];
static bool own_claims(void *ctx, uint32_t a) { (void)ctx; return a >= OWN_FIRST && a <= OWN_LAST; }
static uint16_t own_read(void *ctx, uint32_t a)
{
    if (own_claims(ctx, a))
        return g_own[a - OWN_FIRST];
    g_own_outside++;
    return 0;
}
static void own_write(void *ctx, uint32_t a, uint16_t d)
{
    if (own_claims(ctx, a))
        g_own[a - OWN_FIRST] = d;
    else
        g_own_outside++;
}

static void test_own_memory(void)
{
    static const nd_dma_local own = { own_claims, own_read, own_write, NULL };
    static uint16_t buf[ND_DMA_MAX_WORDS], back[ND_DMA_MAX_WORDS];
    static fake_bus bus;
    nd_dma_engine e; nd_dma_request req;
    unsigned i, by_irq;

    printf("test_own_memory\n");
    for (by_irq = 0; by_irq < 2u; by_irq++)
    {
        const uint32_t first = OWN_FIRST - 100u;
        unsigned wrong = 0, guard;

        fake_bus_reset(&bus);
        memset(g_own, 0, sizeof g_own);
        nd_dma_engine_init(&e, &FAKE_HAL, &bus);
        nd_dma_engine_set_local(&e, &own);
        for (i = 0; i < 700u; i++)
            buf[i] = pat(i);
        memset(&req, 0, sizeof(req));
        req.dir = ND_DMA_TO_MEMORY; req.mem_addr = first; req.buffer = buf; req.word_count = 700;
        nd_dma_submit(&e, &req);
        for (guard = 0; !nd_dma_engine_idle(&e) && guard < 100000u; guard++)
        {
            unsigned k;
            for (k = 0; by_irq && k < 2u * DMA_LATENCY + 1u; k++)
                nd_dma_engine_word(&e);         /* the interrupt never touches own words */
            nd_dma_engine_tick(&e);
        }
        for (i = 0; i < 700u; i++)
        {
            const uint32_t a = first + i;
            if ((own_claims(NULL, a) ? g_own[a - OWN_FIRST] : bus.ram[a]) != pat(i))
                wrong++;
            if (own_claims(NULL, a) && bus.ram[a] != 0u)
                wrong++;
        }
        CHECK_EQ(wrong, 0, "each word in the memory that has its address");
        CHECK_EQ(bus.starts, 700 - OWN_WORDS, "no bus cycle for our own words");

        req.dir = ND_DMA_FROM_MEMORY; req.buffer = back;
        nd_dma_submit(&e, &req);
        drain(&e);
        CHECK(memcmp(buf, back, 700u * 2u) == 0 && req.words_moved == 700u, "and read back");
        CHECK_EQ(bus.starts, 2 * (700 - OWN_WORDS), "again only the others on the bus");
        CHECK_EQ(g_own_outside, 0, "and only our own words here");
    }
}

/* A consumer with the bus on a core of its own: that side only calls
 * nd_dma_engine_word(), the other only nd_dma_engine_work(). The master may only
 * be touched from the bus side, and the bus side gets in at every place where the
 * other one lets go of the lock. */
static bool           g_bus_side;           /* in nd_dma_engine_word() now     */
static bool           g_bus_barges;         /* it comes at every unlock        */
static unsigned       g_wrong_side;         /* the master touched from the other */
static int            g_held;
static nd_dma_engine *g_two;

static bool two_start(void *ctx, uint32_t a, bool w, uint16_t d)
{
    if (!g_bus_side) g_wrong_side++;
    return FAKE_HAL.dma_start(ctx, a, w, d);
}
static bool two_poll(void *ctx, uint16_t *d, bool *err)
{
    if (!g_bus_side) g_wrong_side++;
    return FAKE_HAL.dma_poll(ctx, d, err);
}
static bool bus_side_word(void)
{
    bool done;
    g_bus_side = true;
    done = nd_dma_engine_word(g_two);
    g_bus_side = false;
    return done;
}
static uint32_t two_lock(void *ctx) { (void)ctx; return (uint32_t)g_held++; }
static void two_unlock(void *ctx, uint32_t was)
{
    (void)ctx;
    g_held = (int)was;
    if (g_held == 0 && g_bus_barges)
        (void)bus_side_word();
}

static void test_two_sides(void)
{
    static const nd_dma_local own = { own_claims, own_read, own_write, NULL };
    static uint16_t buf[ND_DMA_MAX_WORDS], back[ND_DMA_MAX_WORDS];
    nd_bus_hal hal = FAKE_HAL;
    unsigned barge;

    printf("test_two_sides\n");
    hal.dma_start = two_start; hal.dma_poll = two_poll;
    hal.lock = two_lock; hal.unlock = two_unlock;
    for (barge = 0; barge < 2u; barge++)
    {
        fake_bus bus; nd_dma_engine e; nd_dma_request req, none;
        const uint32_t first = OWN_FIRST - 50u;
        unsigned i, wrong = 0, guard;

        fake_bus_reset(&bus);
        memset(g_own, 0, sizeof g_own);
        g_own_outside = 0; g_wrong_side = 0; g_held = 0; g_two = &e;
        g_bus_barges = (barge != 0u);
        nd_dma_engine_init(&e, &hal, &bus);
        nd_dma_engine_set_local(&e, &own);
        for (i = 0; i < 700u; i++)
            buf[i] = pat(i + 7u);
        memset(&req, 0, sizeof(req));
        req.on_complete = on_complete;
        none = req;                             /* no words: only its place in the row */
        req.dir = ND_DMA_TO_MEMORY; req.mem_addr = first; req.buffer = buf; req.word_count = 700;
        g_order_len = 0;
        nd_dma_submit(&e, &req);
        nd_dma_submit(&e, &none);
        for (guard = 0; !nd_dma_engine_idle(&e) && guard < 100000u; guard++)
        {
            bus_side_word();
            if (guard % 5u == 0u)               /* the other side is the slow one */
                nd_dma_engine_work(&e);
        }
        for (i = 0; i < 700u; i++)
            if ((own_claims(NULL, first + i) ? g_own[first + i - OWN_FIRST] : bus.ram[first + i]) != pat(i + 7u))
                wrong++;
        CHECK_EQ(wrong, 0, "each word in the memory that has its address");
        CHECK_EQ(bus.starts, 700 - OWN_WORDS, "no bus cycle too many");
        CHECK_EQ(g_order_len, 2, "each request told once");

        req.dir = ND_DMA_FROM_MEMORY; req.buffer = back;
        nd_dma_submit(&e, &req);
        for (guard = 0; !nd_dma_engine_idle(&e) && guard < 100000u; guard++)
        {
            bus_side_word();
            nd_dma_engine_work(&e);
        }
        CHECK(memcmp(buf, back, 700u * 2u) == 0 && req.words_moved == 700u && !req.error, "and read back");
        CHECK_EQ(bus.starts, 2 * (700 - OWN_WORDS), "again only the others on the bus");
        CHECK_EQ(g_own_outside, 0, "only our own words in our own memory");
        CHECK_EQ(g_wrong_side, 0, "only the bus side touches the bus master");
    }
    g_bus_barges = false;
}

static void test_arbitration_two_devices(void)
{
    fake_bus bus; nd_dma_engine e;
    nd_dma_request rA, rB;
    uint16_t bufA[8], bufB[8];

    printf("test_arbitration_two_devices\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);

    for (int i = 0; i < 8; i++) bufA[i] = pat(100u + i);
    for (uint32_t i = 0; i < 8; i++) bus.ram[200 + i] = pat(9000u + i);
    memset(bufB, 0, sizeof(bufB));

    /* Device A: write RAM[100..107]. Device B: read RAM[200..207]. */
    memset(&rA, 0, sizeof(rA));
    rA.dir = ND_DMA_TO_MEMORY;   rA.mem_addr = 100; rA.buffer = bufA;
    rA.word_count = 8; rA.requester = (void *)(long)0; rA.on_complete = on_complete;

    memset(&rB, 0, sizeof(rB));
    rB.dir = ND_DMA_FROM_MEMORY; rB.mem_addr = 200; rB.buffer = bufB;
    rB.word_count = 8; rB.requester = (void *)(long)1; rB.on_complete = on_complete;

    g_order_len = 0;
    CHECK(nd_dma_submit(&e, &rA), "submit A");
    CHECK(nd_dma_submit(&e, &rB), "submit B (queued behind A)");

    /* Tick one at a time; until A is done, B must not have advanced at all. */
    int guard = 0;
    bool violated = false;
    bool wrong_return = false;
    while (!nd_dma_engine_idle(&e) && guard < 100000)
    {
        int before = g_order_len;
        if (nd_dma_engine_tick(&e) != (g_order_len != before))
            wrong_return = true;
        guard++;
        if (!rA.done && (rB._index != 0 || rB.done))
            violated = true;    /* B moved while A still running -> two masters */
    }

    CHECK(!violated, "B never advances while A is active (single master)");
    CHECK(!wrong_return, "tick says true exactly when a completion ran");
    CHECK(rA.done && rB.done, "both completed");
    CHECK_EQ(g_order_len, 2, "two completions");
    CHECK_EQ(g_order[0], 0, "A completed first (FIFO)");
    CHECK_EQ(g_order[1], 1, "B completed second (FIFO)");

    int mism = 0;
    for (uint32_t i = 0; i < 8; i++) if (bus.ram[100 + i] != pat(100 + i)) mism++;
    for (uint32_t i = 0; i < 8; i++) if (bufB[i] != pat(9000 + i)) mism++;
    CHECK_EQ(mism, 0, "both transfers correct");
}

static void test_bus_error_does_not_stall_queue(void)
{
    fake_bus bus; nd_dma_engine e;
    nd_dma_request rBad, rGood;
    uint16_t bufBad[8], bufGood[8];

    printf("test_bus_error_does_not_stall_queue\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);

    /* Fault on address 303 (the 4th word of the bad transfer at 300). */
    bus.force_err_addr = 303;

    for (int i = 0; i < 8; i++) bufBad[i] = pat(300u + i);
    for (int i = 0; i < 8; i++) bufGood[i] = pat(400u + i);

    memset(&rBad, 0, sizeof(rBad));
    rBad.dir = ND_DMA_TO_MEMORY; rBad.mem_addr = 300; rBad.buffer = bufBad;
    rBad.word_count = 8; rBad.requester = (void *)(long)0; rBad.on_complete = on_complete;

    memset(&rGood, 0, sizeof(rGood));
    rGood.dir = ND_DMA_TO_MEMORY; rGood.mem_addr = 400; rGood.buffer = bufGood;
    rGood.word_count = 8; rGood.requester = (void *)(long)1; rGood.on_complete = on_complete;

    g_order_len = 0;
    g_last_error[0] = g_last_error[1] = false;
    nd_dma_submit(&e, &rBad);
    nd_dma_submit(&e, &rGood);
    drain(&e);

    CHECK(rBad.done && rBad.error, "bad request completed WITH error");
    CHECK(g_last_error[0], "error reported to requester 0");
    CHECK(rGood.done && !rGood.error, "good request still ran after the error");
    CHECK(!g_last_error[1], "good request had no error");
    CHECK_EQ(rBad.words_moved, 3, "bad request reports 3 words moved before the fault");
    CHECK_EQ(rGood.words_moved, 8, "good request reports all 8 words moved");
    /* The bad transfer stopped at the faulting word: 100..102 written, 103 not. */
    CHECK_EQ(bus.ram[300], pat(300), "word before fault was written");
    CHECK_EQ(bus.ram[303], 0, "faulting word was NOT written");
    int mism = 0;
    for (uint32_t i = 0; i < 8; i++) if (bus.ram[400 + i] != pat(400 + i)) mism++;
    CHECK_EQ(mism, 0, "good transfer fully correct");
}

static void test_zero_word_request(void)
{
    fake_bus bus; nd_dma_engine e; nd_dma_request req;

    printf("test_zero_word_request\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);

    memset(&req, 0, sizeof(req));
    req.dir = ND_DMA_TO_MEMORY; req.mem_addr = 0; req.buffer = NULL;
    req.word_count = 0; req.requester = (void *)(long)0; req.on_complete = on_complete;

    g_order_len = 0;
    CHECK(nd_dma_submit(&e, &req), "submit zero-word request");
    drain(&e);
    CHECK(req.done && !req.error, "zero-word completed cleanly");
    CHECK_EQ(bus.starts, 0, "no bus cycle issued for a zero-word request");
    CHECK_EQ(g_order_len, 1, "completion still fired");
}

static void test_rejects_bad_submits(void)
{
    fake_bus bus; nd_dma_engine e; nd_dma_request req;
    uint16_t one;

    printf("test_rejects_bad_submits\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);

    /* word_count > 0 but NULL buffer */
    memset(&req, 0, sizeof(req));
    req.dir = ND_DMA_TO_MEMORY; req.buffer = NULL; req.word_count = 4;
    CHECK(!nd_dma_submit(&e, &req), "reject non-zero count with NULL buffer");

    /* larger than one block */
    req.buffer = &one; req.word_count = ND_DMA_MAX_WORDS + 1;
    CHECK(!nd_dma_submit(&e, &req), "reject > one block (driver must chunk)");

    /* exactly one block is allowed */
    req.word_count = ND_DMA_MAX_WORDS;
    CHECK(nd_dma_submit(&e, &req), "accept exactly one block");

    /* double-submit of an already-queued request */
    CHECK(!nd_dma_submit(&e, &req), "reject re-submit of a queued request");
}

/* A master clear: the bus master drops the word it had on the bus and never answers
 * it, and the device calls its request off. The request ends, the queue goes on. */
static void test_dropped_word(void)
{
    fake_bus bus; nd_dma_engine e; nd_dma_request req, next;
    uint16_t buf[8] = {1, 2, 3, 4, 5, 6, 7, 8}, other = 0123;
    volatile bool cancel = false;
    unsigned i;

    printf("test_dropped_word\n");
    fake_bus_reset(&bus);
    nd_dma_engine_init(&e, &FAKE_HAL, &bus);
    memset(&req, 0, sizeof(req));
    req.dir = ND_DMA_TO_MEMORY; req.mem_addr = 300; req.buffer = buf; req.word_count = 8;
    req.on_complete = on_complete;
    next = req;
    next.mem_addr = 400; next.buffer = &other; next.word_count = 1;
    g_order_len = 0;
    CHECK(nd_dma_submit_guarded(&e, &req, NULL, NULL, &cancel), "submit");
    CHECK(nd_dma_submit(&e, &next), "submit the next");
    nd_dma_engine_tick(&e);
    CHECK_EQ(bus.starts, 1, "first word on the bus");
    bus.pending = false;                        /* dropped */
    for (i = 0; i < 10u; i++)
        nd_dma_engine_tick(&e);
    CHECK(!req.done, "without a clear it is waited for");
    cancel = true;
    for (i = 0; i < 50u && !next.done; i++)
        nd_dma_engine_tick(&e);
    CHECK(req.done && req.error && req.words_moved == 0u, "called off: ends with an error");
    CHECK(next.done && !next.error && bus.ram[400] == 0123, "the next request goes on");
    CHECK_EQ(bus.starts, 2, "no more words of the first");
}

int main(void)
{
    printf("=== NDDeviceCore: DMA ENGINE ===\n");

    test_write_to_memory();
    test_read_from_memory();
    test_words_as_they_pass();
    test_words_without_ticks();
    test_dropped_word();
    test_own_memory();
    test_two_sides();
    test_arbitration_two_devices();
    test_bus_error_does_not_stall_queue();
    test_zero_word_request();
    test_rejects_bad_submits();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
