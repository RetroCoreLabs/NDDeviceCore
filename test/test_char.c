/**************************************************************************
** ND CHARACTER QUEUE unit tests                                         **
**                                                                       **
** Exercises nd_char.c against two fake endpoints: a FILE-backed tape    **
** (GET streams bytes, EOF -> -1, reset rewinds) and a LIVE console      **
** (PUT collects output, GET honours rx_ready). Proves:                  **
**   - GET streams a file endpoint byte-for-byte and reports EOF as -1   **
**   - reset() rewinds a file endpoint                                   **
**   - PUT delivers a byte to a live endpoint                            **
**   - GET on an empty live endpoint completes with have_byte == false   **
**   - the queue serialises across two devices, FIFO completion order    **
**                                                                       **
** Prints TB_RESULT: PASS/FAIL.                                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_char.h"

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

/* --- Fake endpoints ----------------------------------------------------- */

#define CH_LATENCY 2

/* One file-backed channel (0) + one live console channel (1). */
typedef struct
{
    /* file channel */
    uint8_t  file[8];
    int      file_len;
    int      file_pos;

    /* live console channel */
    uint8_t  tx[64];        /* bytes PUT to the console */
    int      tx_len;
    uint8_t  rx[64];        /* bytes waiting to be read */
    int      rx_len;
    int      rx_pos;

    bool     pending;
    int      latency;
} fake_char;

static bool fc_start(void *ctx, nd_char_request *req)
{
    fake_char *c = (fake_char *)ctx;
    (void)req;
    if (c->pending)
        return false;
    c->pending = true;
    c->latency = CH_LATENCY;
    return true;
}

static bool fc_poll(void *ctx, nd_char_request *req)
{
    fake_char *c = (fake_char *)ctx;
    if (!c->pending)
        return false;
    if (--c->latency > 0)
        return false;
    c->pending = false;

    if (req->op == ND_CHAR_PUT)
    {
        if (req->channel == 1)
        {
            if (c->tx_len < (int)sizeof(c->tx))
                c->tx[c->tx_len++] = req->value;
            req->have_byte = false;
        }
        else
        {
            req->error = true;   /* file channel is read-only here */
        }
        return true;
    }

    /* GET */
    if (req->channel == 0)
    {
        if (c->file_pos >= c->file_len)
        {
            req->have_byte = false;
            req->value_in  = -1;          /* EOF */
        }
        else
        {
            req->have_byte = true;
            req->value_in  = c->file[c->file_pos++];
        }
    }
    else
    {
        if (c->rx_pos >= c->rx_len)
        {
            req->have_byte = false;       /* live line idle - no byte yet */
            req->value_in  = -1;
        }
        else
        {
            req->have_byte = true;
            req->value_in  = c->rx[c->rx_pos++];
        }
    }
    return true;
}

static bool fc_busy(void *ctx)
{
    fake_char *c = (fake_char *)ctx;
    return c->pending;
}

static bool fc_rx_ready(void *ctx, uint8_t channel)
{
    fake_char *c = (fake_char *)ctx;
    if (channel == 1)
        return c->rx_pos < c->rx_len;
    return c->file_pos < c->file_len;
}

static void fc_reset(void *ctx, uint8_t channel)
{
    fake_char *c = (fake_char *)ctx;
    if (channel == 0)
        c->file_pos = 0;      /* rewind the tape */
}

static nd_char_dev make_dev(fake_char *c)
{
    nd_char_dev d;
    d.start    = fc_start;
    d.poll     = fc_poll;
    d.busy     = fc_busy;
    d.rx_ready = fc_rx_ready;
    d.reset    = fc_reset;
    d.ctx      = c;
    return d;
}

/* --- Instrumentation ---------------------------------------------------- */

static int g_order[8];
static int g_order_len = 0;

static void on_complete(void *requester, nd_char_request *req)
{
    (void)req;
    int id = (int)(long)requester;
    if (g_order_len < (int)(sizeof(g_order) / sizeof(g_order[0])))
        g_order[g_order_len++] = id;
}

static int drain(nd_char_queue *q)
{
    int ticks = 0;
    while (!nd_char_queue_idle(q) && ticks < 100000)
    {
        nd_char_queue_tick(q);
        ticks++;
    }
    return ticks;
}

/* --- Tests -------------------------------------------------------------- */

static void test_file_get_stream_and_eof_and_rewind(void)
{
    fake_char c; nd_char_dev dev; nd_char_queue q;
    nd_char_request rq;

    printf("test_file_get_stream_and_eof_and_rewind\n");
    memset(&c, 0, sizeof(c));
    c.file[0] = 0x12; c.file[1] = 0x34; c.file[2] = 0xFF; c.file_len = 3;
    dev = make_dev(&c);
    CHECK(nd_char_queue_init(&q, &dev), "queue init");

    int expect[3] = { 0x12, 0x34, 0xFF };
    for (int i = 0; i < 3; i++)
    {
        memset(&rq, 0, sizeof(rq));
        rq.op = ND_CHAR_GET; rq.channel = 0;
        CHECK(nd_char_submit(&q, &rq), "submit GET");
        drain(&q);
        CHECK(rq.done && !rq.error && rq.have_byte, "GET got a byte");
        CHECK_EQ(rq.value_in, expect[i], "byte value");
    }

    /* EOF */
    memset(&rq, 0, sizeof(rq));
    rq.op = ND_CHAR_GET; rq.channel = 0;
    nd_char_submit(&q, &rq);
    drain(&q);
    CHECK(!rq.have_byte, "no byte at EOF");
    CHECK_EQ(rq.value_in, -1, "EOF returns -1");
    CHECK(!rq.error, "EOF is not an error");

    /* Rewind and read the first byte again. */
    nd_char_reset_channel(&q, 0);
    memset(&rq, 0, sizeof(rq));
    rq.op = ND_CHAR_GET; rq.channel = 0;
    nd_char_submit(&q, &rq);
    drain(&q);
    CHECK(rq.have_byte, "byte available after rewind");
    CHECK_EQ(rq.value_in, 0x12, "first byte again after rewind");
}

static void test_live_put_and_empty_get(void)
{
    fake_char c; nd_char_dev dev; nd_char_queue q;
    nd_char_request rq;

    printf("test_live_put_and_empty_get\n");
    memset(&c, 0, sizeof(c));
    dev = make_dev(&c);
    nd_char_queue_init(&q, &dev);

    /* PUT 'A','B' to the live console (channel 1). */
    memset(&rq, 0, sizeof(rq));
    rq.op = ND_CHAR_PUT; rq.channel = 1; rq.value = 'A';
    nd_char_submit(&q, &rq); drain(&q);
    CHECK(rq.done && !rq.error, "PUT A clean");

    memset(&rq, 0, sizeof(rq));
    rq.op = ND_CHAR_PUT; rq.channel = 1; rq.value = 'B';
    nd_char_submit(&q, &rq); drain(&q);
    CHECK_EQ(c.tx_len, 2, "two bytes reached the console");
    CHECK(c.tx[0] == 'A' && c.tx[1] == 'B', "console received A B");

    /* GET on an idle live line: completes with no byte, not an error. */
    CHECK(!dev.rx_ready(dev.ctx, 1), "rx not ready when idle");
    memset(&rq, 0, sizeof(rq));
    rq.op = ND_CHAR_GET; rq.channel = 1;
    nd_char_submit(&q, &rq); drain(&q);
    CHECK(rq.done && !rq.have_byte, "idle GET has no byte");

    /* Now inject input and prove rx_ready + GET deliver it. */
    c.rx[0] = 'Z'; c.rx_len = 1;
    CHECK(dev.rx_ready(dev.ctx, 1), "rx ready after input arrives");
    memset(&rq, 0, sizeof(rq));
    rq.op = ND_CHAR_GET; rq.channel = 1;
    nd_char_submit(&q, &rq); drain(&q);
    CHECK(rq.have_byte, "GET delivers the injected byte");
    CHECK_EQ(rq.value_in, 'Z', "injected byte value");
}

static void test_serialise_two_devices(void)
{
    fake_char c; nd_char_dev dev; nd_char_queue q;
    nd_char_request rA, rB;

    printf("test_serialise_two_devices\n");
    memset(&c, 0, sizeof(c));
    c.file[0] = 0x77; c.file_len = 1;
    dev = make_dev(&c);
    nd_char_queue_init(&q, &dev);

    memset(&rA, 0, sizeof(rA));
    rA.op = ND_CHAR_GET; rA.channel = 0; rA.requester = (void *)(long)0; rA.on_complete = on_complete;
    memset(&rB, 0, sizeof(rB));
    rB.op = ND_CHAR_PUT; rB.channel = 1; rB.value = 'Q'; rB.requester = (void *)(long)1; rB.on_complete = on_complete;

    g_order_len = 0;
    nd_char_submit(&q, &rA);
    nd_char_submit(&q, &rB);

    int guard = 0; bool overlap = false;
    while (!nd_char_queue_idle(&q) && guard < 100000)
    {
        nd_char_queue_tick(&q);
        guard++;
        if (!rA.done && rB.done) overlap = true;
    }
    CHECK(!overlap, "B never completes before A (serialised)");
    CHECK(rA.done && rB.done, "both done");
    CHECK_EQ(g_order_len, 2, "two completions");
    CHECK_EQ(g_order[0], 0, "A first (FIFO)");
    CHECK_EQ(g_order[1], 1, "B second (FIFO)");
    CHECK_EQ(rA.value_in, 0x77, "A read its byte");
    CHECK_EQ(c.tx[0], 'Q', "B wrote its byte");
}

int main(void)
{
    printf("=== NDDeviceCore: CHARACTER QUEUE ===\n");

    test_file_get_stream_and_eof_and_rewind();
    test_live_put_and_empty_get();
    test_serialise_two_devices();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
