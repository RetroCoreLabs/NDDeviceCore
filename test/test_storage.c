/**************************************************************************
** ND STORAGE QUEUE unit tests                                           **
**                                                                       **
** Exercises nd_storage.c against a fake backing store with real poll    **
** latency and two units. Proves:                                        **
**   - block write then read round-trips byte-for-byte                   **
**   - character read streams bytes and reports EOF as -1 (not an error) **
**   - character write lands a byte                                      **
**   - the queue serialises: with two devices submitted at once, the     **
**     second does not start until the first finishes; completions are   **
**     FIFO                                                              **
**   - a backend error (write-protect / out of range) ends its request   **
**     and does not stall the queue                                      **
**   - info() reports unit size / read-only                              **
**                                                                       **
** Prints TB_RESULT: PASS/FAIL.                                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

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
        if ((long)(actual) != (long)(expected)) {                           \
            printf("  FAIL: %s - expected %ld, got %ld  (%s:%d)\n",         \
                   (msg), (long)(expected), (long)(actual),                 \
                   __FILE__, __LINE__);                                      \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

/* --- Fake backing store ------------------------------------------------- */

#define MEDIA_BYTES 8192
#define UNITS       2
#define ST_LATENCY  2

typedef struct
{
    uint8_t  media[UNITS][MEDIA_BYTES];
    uint64_t size[UNITS];
    bool     read_only[UNITS];
    bool     attached[UNITS];

    bool     pending;
    int      latency;
    int      starts;
} fake_store;

static bool fs_start(void *ctx, nd_storage_request *req)
{
    fake_store *s = (fake_store *)ctx;
    (void)req;
    if (s->pending)
        return false;
    s->pending = true;
    s->latency = ST_LATENCY;
    s->starts++;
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

    /* Perform the op now (completion tick). */
    if (req->unit >= UNITS || !s->attached[req->unit])
    {
        req->error  = true;
        req->result = -1;
        return true;
    }

    uint8_t *m = s->media[req->unit];
    uint64_t sz = s->size[req->unit];

    switch (req->op)
    {
    case ND_STORAGE_READ_BLOCK:
        if (req->position + req->byte_count > sz)
        {
            req->error = true;             /* out of range */
            req->result = 0;
            break;
        }
        memcpy(req->buffer, m + req->position, req->byte_count);
        req->result = (int32_t)req->byte_count;
        break;

    case ND_STORAGE_WRITE_BLOCK:
        if (s->read_only[req->unit])
        {
            req->error = true;             /* write protected */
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

    case ND_STORAGE_READ_CHAR:
        if (req->position >= sz)
        {
            req->result = -1;              /* EOF is NOT an error */
            break;
        }
        req->result = m[req->position];
        break;

    case ND_STORAGE_WRITE_CHAR:
        if (s->read_only[req->unit])
        {
            req->error = true;
            req->result = 0;
            break;
        }
        m[req->position] = req->byte_value;
        req->result = 1;
        break;
    }
    return true;
}

static bool fs_busy(void *ctx)
{
    fake_store *s = (fake_store *)ctx;
    return s->pending;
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

static nd_storage_dev make_dev(fake_store *s)
{
    nd_storage_dev d;
    d.start = fs_start;
    d.poll  = fs_poll;
    d.busy  = fs_busy;
    d.info  = fs_info;
    d.ctx   = s;
    return d;
}

/* --- Completion instrumentation ---------------------------------------- */

static int  g_order[8];
static int  g_order_len = 0;

static void on_complete(void *requester, nd_storage_request *req)
{
    (void)req;
    int id = (int)(long)requester;
    if (g_order_len < (int)(sizeof(g_order) / sizeof(g_order[0])))
        g_order[g_order_len++] = id;
}

static int drain(nd_storage_queue *q)
{
    int ticks = 0;
    while (!nd_storage_queue_idle(q) && ticks < 100000)
    {
        nd_storage_queue_tick(q);
        ticks++;
    }
    return ticks;
}

/* --- Tests ------------------------------------------------------------- */

static void test_block_roundtrip(void)
{
    fake_store s; nd_storage_dev dev; nd_storage_queue q;
    nd_storage_request wr, rd;
    uint8_t out[64], in[64];

    printf("test_block_roundtrip\n");
    fake_store_reset(&s);
    dev = make_dev(&s);
    CHECK(nd_storage_queue_init(&q, &dev), "queue init");
    CHECK(nd_storage_queue_idle(&q), "idle at start");

    for (int i = 0; i < 64; i++) out[i] = (uint8_t)(i * 7 + 3);

    memset(&wr, 0, sizeof(wr));
    wr.op = ND_STORAGE_WRITE_BLOCK; wr.unit = 0; wr.position = 1024;
    wr.buffer = out; wr.byte_count = 64;
    wr.requester = (void *)(long)0; wr.on_complete = on_complete;

    g_order_len = 0;
    CHECK(nd_storage_submit(&q, &wr), "submit write_block");
    drain(&q);
    CHECK(wr.done && !wr.error, "write_block done, no error");
    CHECK_EQ(wr.result, 64, "write reported 64 bytes");

    memset(in, 0, sizeof(in));
    memset(&rd, 0, sizeof(rd));
    rd.op = ND_STORAGE_READ_BLOCK; rd.unit = 0; rd.position = 1024;
    rd.buffer = in; rd.byte_count = 64;
    rd.requester = (void *)(long)0; rd.on_complete = on_complete;

    CHECK(nd_storage_submit(&q, &rd), "submit read_block");
    drain(&q);
    CHECK(rd.done && !rd.error, "read_block done, no error");
    CHECK_EQ(rd.result, 64, "read reported 64 bytes");
    CHECK_EQ(memcmp(out, in, 64), 0, "block round-trips byte-for-byte");
}

static void test_char_stream_and_eof(void)
{
    fake_store s; nd_storage_dev dev; nd_storage_queue q;
    nd_storage_request rc;

    printf("test_char_stream_and_eof\n");
    fake_store_reset(&s);
    s.size[0] = 3;
    s.media[0][0] = 0x12; s.media[0][1] = 0x34; s.media[0][2] = 0xFF;
    dev = make_dev(&s);
    nd_storage_queue_init(&q, &dev);

    int expect[3] = { 0x12, 0x34, 0xFF };
    for (int i = 0; i < 3; i++)
    {
        memset(&rc, 0, sizeof(rc));
        rc.op = ND_STORAGE_READ_CHAR; rc.unit = 0; rc.position = (uint64_t)i;
        CHECK(nd_storage_submit(&q, &rc), "submit read_char");
        drain(&q);
        CHECK(rc.done && !rc.error, "read_char clean");
        CHECK_EQ(rc.result, expect[i], "char value");
    }

    /* Past the end -> -1, and that is NOT flagged as an error. */
    memset(&rc, 0, sizeof(rc));
    rc.op = ND_STORAGE_READ_CHAR; rc.unit = 0; rc.position = 3;
    nd_storage_submit(&q, &rc);
    drain(&q);
    CHECK_EQ(rc.result, -1, "EOF returns -1");
    CHECK(!rc.error, "EOF is not an error");
}

static void test_char_write(void)
{
    fake_store s; nd_storage_dev dev; nd_storage_queue q;
    nd_storage_request wc;

    printf("test_char_write\n");
    fake_store_reset(&s);
    dev = make_dev(&s);
    nd_storage_queue_init(&q, &dev);

    memset(&wc, 0, sizeof(wc));
    wc.op = ND_STORAGE_WRITE_CHAR; wc.unit = 1; wc.position = 42; wc.byte_value = 0xAB;
    nd_storage_submit(&q, &wc);
    drain(&q);
    CHECK(wc.done && !wc.error, "write_char clean");
    CHECK_EQ(s.media[1][42], 0xAB, "byte landed in media");
}

static void test_serialise_two_devices(void)
{
    fake_store s; nd_storage_dev dev; nd_storage_queue q;
    nd_storage_request rA, rB;
    uint8_t bufA[16], bufB[16];

    printf("test_serialise_two_devices\n");
    fake_store_reset(&s);
    for (int i = 0; i < 16; i++) { s.media[0][100 + i] = (uint8_t)(i + 1); s.media[1][200 + i] = (uint8_t)(i + 100); }
    dev = make_dev(&s);
    nd_storage_queue_init(&q, &dev);

    memset(&rA, 0, sizeof(rA));
    rA.op = ND_STORAGE_READ_BLOCK; rA.unit = 0; rA.position = 100; rA.buffer = bufA; rA.byte_count = 16;
    rA.requester = (void *)(long)0; rA.on_complete = on_complete;
    memset(&rB, 0, sizeof(rB));
    rB.op = ND_STORAGE_READ_BLOCK; rB.unit = 1; rB.position = 200; rB.buffer = bufB; rB.byte_count = 16;
    rB.requester = (void *)(long)1; rB.on_complete = on_complete;

    g_order_len = 0;
    nd_storage_submit(&q, &rA);
    nd_storage_submit(&q, &rB);

    int guard = 0; bool overlap = false;
    while (!nd_storage_queue_idle(&q) && guard < 100000)
    {
        nd_storage_queue_tick(&q);
        guard++;
        /* B must not finish before A: with one in flight it can't. */
        if (!rA.done && rB.done) overlap = true;
    }
    CHECK(!overlap, "B never completes before A (serialised)");
    CHECK(rA.done && rB.done, "both done");
    CHECK_EQ(g_order_len, 2, "two completions");
    CHECK_EQ(g_order[0], 0, "A first (FIFO)");
    CHECK_EQ(g_order[1], 1, "B second (FIFO)");
    CHECK_EQ(bufA[0], 1, "A data correct");
    CHECK_EQ(bufB[0], 100, "B data correct");
}

static void test_error_does_not_stall(void)
{
    fake_store s; nd_storage_dev dev; nd_storage_queue q;
    nd_storage_request rBad, rGood;
    uint8_t out[8], in[8];

    printf("test_error_does_not_stall\n");
    fake_store_reset(&s);
    s.read_only[0] = true;               /* unit 0 write-protected */
    dev = make_dev(&s);
    nd_storage_queue_init(&q, &dev);

    for (int i = 0; i < 8; i++) out[i] = (uint8_t)(i + 1);

    memset(&rBad, 0, sizeof(rBad));
    rBad.op = ND_STORAGE_WRITE_BLOCK; rBad.unit = 0; rBad.position = 0; rBad.buffer = out; rBad.byte_count = 8;
    rBad.requester = (void *)(long)0; rBad.on_complete = on_complete;

    memset(&rGood, 0, sizeof(rGood));
    rGood.op = ND_STORAGE_READ_BLOCK; rGood.unit = 1; rGood.position = 0; rGood.buffer = in; rGood.byte_count = 8;
    rGood.requester = (void *)(long)1; rGood.on_complete = on_complete;

    g_order_len = 0;
    nd_storage_submit(&q, &rBad);
    nd_storage_submit(&q, &rGood);
    drain(&q);

    CHECK(rBad.done && rBad.error, "write-protected op flagged error");
    CHECK(rGood.done && !rGood.error, "next op still ran after the error");
    CHECK_EQ(g_order_len, 2, "both completed");
}

static void test_info_and_rejects(void)
{
    fake_store s; nd_storage_dev dev; nd_storage_queue q;
    nd_storage_request req;
    uint64_t sz = 0; bool ro = true, att = false;

    printf("test_info_and_rejects\n");
    fake_store_reset(&s);
    s.size[1] = 4096; s.read_only[1] = true;
    dev = make_dev(&s);
    nd_storage_queue_init(&q, &dev);

    CHECK(dev.info(dev.ctx, 1, &sz, &ro, &att), "info unit 1");
    CHECK_EQ(sz, 4096, "info size");
    CHECK(ro, "info read-only");
    CHECK(att, "info attached");
    CHECK(!dev.info(dev.ctx, 5, &sz, &ro, &att), "info rejects unknown unit");

    /* block op with NULL buffer must be rejected */
    memset(&req, 0, sizeof(req));
    req.op = ND_STORAGE_READ_BLOCK; req.unit = 0; req.buffer = NULL; req.byte_count = 8;
    CHECK(!nd_storage_submit(&q, &req), "reject block op with NULL buffer");
}

int main(void)
{
    printf("=== NDDeviceCore: STORAGE QUEUE ===\n");

    test_block_roundtrip();
    test_char_stream_and_eof();
    test_char_write();
    test_serialise_two_devices();
    test_error_does_not_stall();
    test_info_and_rejects();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
