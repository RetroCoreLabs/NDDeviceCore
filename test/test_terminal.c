/**************************************************************************
** ND TERMINAL unit tests                                                 **
**                                                                        **
** Exercises nd_terminal.c against a fake nd_char_dev backend (a small     **
** in-RAM rx/tx buffer with rx_ready, like test_char.c) wrapped in a REAL  **
** nd_char_queue. Every scenario drives {device tick, char queue tick} to  **
** idle. Proves:                                                          **
**   - addressing: base / end / ident for thumbwheels 0..4 (with the       **
**     oracle's decrement quirk) and rejection of an invalid thumbwheel    **
**   - TX: CPU writes +5, the byte reaches the backend tx; transmitter     **
**     ready toggles; level-10 raised only when the transmitter interrupt  **
**     is enabled; IDENT on level 10 returns the ident code and clears     **
**   - RX: inject a byte, the device buffers it, receiver status shows     **
**     data-available, level-12 raised when the receiver interrupt is on;   **
**     IDENT on level 12 clears; a +0 read returns the byte and drops 12   **
**   - both interrupts pending at once; IDENT on each clears only its own  **
**   - test-mode loopback: a TX'd char re-appears as an RX char and does   **
**     NOT reach the backend                                              **
**   - device clear (receiver control b4) resets state                     **
**                                                                        **
** Prints TB_RESULT: PASS/FAIL plus a check count.                        **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_terminal.h"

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

/* --- IOX register offsets (mirror nd_terminal.c) ----------------------- */
enum {
    OFF_READ_INPUT_DATA    = 0,
    OFF_WRITE_NO_OP        = 1,
    OFF_READ_INPUT_STATUS  = 2,
    OFF_WRITE_INPUT_CTRL   = 3,
    OFF_READ_RETURN0       = 4,
    OFF_WRITE_DATA         = 5,
    OFF_READ_OUTPUT_STATUS = 6,
    OFF_WRITE_OUTPUT_CTRL  = 7
};

/* Status / control bit masks used by the tests. */
#define RXS_INT_ENABLED (1u << 0)
#define RXS_ACTIVE      (1u << 2)
#define RXS_READY       (1u << 3)
#define TXS_INT_ENABLED (1u << 0)
#define TXS_READY       (1u << 3)

#define RXC_INT_ENABLE  (1u << 0)
#define RXC_ACTIVATE    (1u << 2)
#define RXC_TEST_MODE   (1u << 3)
#define RXC_DEVICE_CLR  (1u << 4)
#define RXC_CHARLEN_7   (1u << 11)   /* bits 11-12 = 01 -> 7-bit */

#define LVL10_BIT (1u << 10)   /* transmitter interrupt */
#define LVL12_BIT (1u << 12)   /* receiver interrupt    */

/* --- fake nd_char backend (single line) -------------------------------- */

#define BK_LATENCY 2

typedef struct
{
    uint8_t tx[64]; int tx_len;          /* bytes PUT by the terminal */
    uint8_t rx[64]; int rx_len; int rx_pos;  /* bytes waiting for the CPU */
    bool    pending;
    int     latency;
} fake_backend;

static bool bk_start(void *ctx, nd_char_request *req)
{
    fake_backend *b = (fake_backend *)ctx;
    (void)req;
    if (b->pending)
        return false;
    b->pending = true;
    b->latency = BK_LATENCY;
    return true;
}

static bool bk_poll(void *ctx, nd_char_request *req)
{
    fake_backend *b = (fake_backend *)ctx;
    if (!b->pending)
        return false;
    if (--b->latency > 0)
        return false;
    b->pending = false;

    if (req->op == ND_CHAR_PUT)
    {
        if (b->tx_len < (int)sizeof(b->tx))
            b->tx[b->tx_len++] = req->value;
        req->have_byte = false;
        return true;
    }

    /* GET */
    if (b->rx_pos >= b->rx_len)
    {
        req->have_byte = false;
        req->value_in  = -1;
    }
    else
    {
        req->have_byte = true;
        req->value_in  = b->rx[b->rx_pos++];
    }
    return true;
}

static bool bk_busy(void *ctx)
{
    fake_backend *b = (fake_backend *)ctx;
    return b->pending;
}

static bool bk_rx_ready(void *ctx, uint8_t channel)
{
    fake_backend *b = (fake_backend *)ctx;
    (void)channel;
    return b->rx_pos < b->rx_len;
}

static nd_char_dev make_backend(fake_backend *b)
{
    nd_char_dev d;
    d.start    = bk_start;
    d.poll     = bk_poll;
    d.busy     = bk_busy;
    d.rx_ready = bk_rx_ready;
    d.reset    = NULL;         /* a live line does not rewind */
    d.ctx      = b;
    return d;
}

/* Push one live input byte at the backend. */
static void inject_rx(fake_backend *b, uint8_t byte)
{
    if (b->rx_len < (int)sizeof(b->rx))
        b->rx[b->rx_len++] = byte;
}

/* --- terminal driving helpers ------------------------------------------ */

static uint16_t iox_read(nd_terminal *t, uint32_t off)
{
    nd_device *d = nd_terminal_device(t);
    return d->vt->read(d, d->start_address + off);
}

static void iox_write(nd_terminal *t, uint32_t off, uint16_t v)
{
    nd_device *d = nd_terminal_device(t);
    d->vt->write(d, d->start_address + off, v);
}

static uint16_t term_ident(nd_terminal *t, uint16_t level)
{
    nd_device *d = nd_terminal_device(t);
    return d->vt->ident(d, level);
}

static uint16_t int_bits(nd_terminal *t)
{
    return nd_terminal_device(t)->interrupt_bits;
}

/* Drive both the device and the char queue until everything settles. */
static void pump(nd_terminal *t, nd_char_queue *q)
{
    int guard = 0;
    nd_device *d = nd_terminal_device(t);
    while (guard++ < 100000)
    {
        d->vt->tick(d);
        nd_char_queue_tick(q);
        if (nd_char_queue_idle(q) && !t->req_busy && !t->pending_tx && !t->loop_have)
            break;
    }
}

/* --- tests ------------------------------------------------------------- */

static void test_addressing(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;

    printf("test_addressing\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);

    /* thumbwheel 0 -> table index 0 (base 0300, ident 01). */
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init tw0");
    CHECK_EQ(nd_terminal_device(&t)->start_address, 0300, "tw0 base 0300");
    CHECK_EQ(nd_terminal_device(&t)->end_address, 0307, "tw0 end 0307");
    CHECK_EQ(nd_terminal_device(&t)->ident_code, 01, "tw0 ident 01");

    /* thumbwheel 1 -> ALSO index 0 (oracle decrement quirk). */
    CHECK(nd_terminal_init(&t, 1, NULL, NULL, &q), "init tw1");
    CHECK_EQ(nd_terminal_device(&t)->start_address, 0300, "tw1 base 0300 (quirk)");
    CHECK_EQ(nd_terminal_device(&t)->ident_code, 01, "tw1 ident 01 (quirk)");

    /* thumbwheel 2 -> index 1 (base 0310, ident 05). */
    CHECK(nd_terminal_init(&t, 2, NULL, NULL, &q), "init tw2");
    CHECK_EQ(nd_terminal_device(&t)->start_address, 0310, "tw2 base 0310");
    CHECK_EQ(nd_terminal_device(&t)->end_address, 0317, "tw2 end 0317");
    CHECK_EQ(nd_terminal_device(&t)->ident_code, 05, "tw2 ident 05");

    /* thumbwheel 3 -> index 2 (base 0320, ident 06). */
    CHECK(nd_terminal_init(&t, 3, NULL, NULL, &q), "init tw3");
    CHECK_EQ(nd_terminal_device(&t)->start_address, 0320, "tw3 base 0320");
    CHECK_EQ(nd_terminal_device(&t)->ident_code, 06, "tw3 ident 06");

    /* thumbwheel 4 -> index 3 (base 0330, ident 07). */
    CHECK(nd_terminal_init(&t, 4, NULL, NULL, &q), "init tw4");
    CHECK_EQ(nd_terminal_device(&t)->start_address, 0330, "tw4 base 0330");
    CHECK_EQ(nd_terminal_device(&t)->ident_code, 07, "tw4 ident 07");

    /* invalid thumbwheels are rejected. */
    CHECK(!nd_terminal_init(&t, 52, NULL, NULL, &q), "tw52 rejected");
    CHECK(!nd_terminal_init(&t, 200, NULL, NULL, &q), "tw200 rejected");

    /* NULL required args rejected. */
    CHECK(!nd_terminal_init(&t, 0, NULL, NULL, NULL), "NULL queue rejected");
    CHECK(!nd_terminal_init(NULL, 0, NULL, NULL, &q), "NULL self rejected");
}

static void test_tx(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;

    printf("test_tx\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init");

    /* After reset the transmitter is ready and no interrupt is enabled. */
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) != 0, "tx ready after init");
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_INT_ENABLED) == 0, "tx int off after init");

    /* Transmit 'H' with NO interrupt enabled. */
    iox_write(&t, OFF_WRITE_DATA, 'H');
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) == 0, "tx not ready mid-transmit");
    pump(&t, &q);
    CHECK_EQ(b.tx_len, 1, "one byte reached backend tx");
    CHECK_EQ(b.tx[0], 'H', "backend got 'H'");
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) != 0, "tx ready again after WriteEnd");
    CHECK_EQ(int_bits(&t) & LVL10_BIT, 0, "no level 10 when tx int disabled");

    /* Enable the transmitter interrupt; since it is ready, level 10 asserts. */
    iox_write(&t, OFF_WRITE_OUTPUT_CTRL, TXS_INT_ENABLED);
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_INT_ENABLED) != 0, "tx int enabled");
    CHECK((int_bits(&t) & LVL10_BIT) != 0, "level 10 raised on enable (ready)");

    /* IDENT on level 10 returns the ident code and clears level 10 + enable. */
    CHECK_EQ(term_ident(&t, 10), nd_terminal_device(&t)->ident_code, "ident(10) returns code");
    CHECK_EQ(int_bits(&t) & LVL10_BIT, 0, "level 10 cleared by ident");
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_INT_ENABLED) == 0, "tx int cleared by ident");
    /* IDENT again with nothing pending returns 0 (pass the daisy chain). */
    CHECK_EQ(term_ident(&t, 10), 0, "ident(10) with no pending returns 0");

    /* Transmit again with the interrupt re-enabled to prove a real transmit
     * raises level 10 on completion. */
    iox_write(&t, OFF_WRITE_OUTPUT_CTRL, TXS_INT_ENABLED);
    /* The +5 write clears ready-for-transfer, which drops the immediate
     * ready-raise; the completion below re-raises it. */
    iox_write(&t, OFF_WRITE_DATA, 'I');
    CHECK_EQ(int_bits(&t) & LVL10_BIT, 0, "level 10 dropped while transmitting");
    pump(&t, &q);
    CHECK_EQ(b.tx[1], 'I', "backend got 'I'");
    CHECK((int_bits(&t) & LVL10_BIT) != 0, "level 10 raised on transmit completion");

    /* A NUL write is a documented no-op (no byte, no state change). */
    iox_write(&t, OFF_WRITE_DATA, 0);
    pump(&t, &q);
    CHECK_EQ(b.tx_len, 2, "NUL write dropped (still 2 bytes)");
}

static void test_rx(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;
    uint16_t st;

    printf("test_rx\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init");

    /* Enable the receiver interrupt + activate (8-bit, bits 11-12 = 0). */
    iox_write(&t, OFF_WRITE_INPUT_CTRL, RXC_INT_ENABLE | RXC_ACTIVATE);
    st = iox_read(&t, OFF_READ_INPUT_STATUS);
    CHECK((st & RXS_INT_ENABLED) != 0, "rx int enabled bit");
    CHECK((st & RXS_ACTIVE) != 0, "rx active bit");
    CHECK((st & RXS_READY) == 0, "rx not ready yet");
    CHECK_EQ(int_bits(&t) & LVL12_BIT, 0, "no level 12 before a byte");

    /* Inject 'A' (0x41, even parity -> unchanged in 8-bit mode). */
    inject_rx(&b, 'A');
    pump(&t, &q);
    st = iox_read(&t, OFF_READ_INPUT_STATUS);
    CHECK((st & RXS_READY) != 0, "rx data available after byte");
    CHECK((int_bits(&t) & LVL12_BIT) != 0, "level 12 raised (rx int on)");

    /* IDENT on level 12 returns the code and clears level 12 + enable. */
    CHECK_EQ(term_ident(&t, 12), nd_terminal_device(&t)->ident_code, "ident(12) returns code");
    CHECK_EQ(int_bits(&t) & LVL12_BIT, 0, "level 12 cleared by ident");
    CHECK((iox_read(&t, OFF_READ_INPUT_STATUS) & RXS_INT_ENABLED) == 0, "rx int cleared by ident");

    /* The buffered byte is still readable; reading +0 returns it and clears
     * data-available. */
    CHECK_EQ(iox_read(&t, OFF_READ_INPUT_DATA), 'A', "read +0 returns 'A'");
    CHECK((iox_read(&t, OFF_READ_INPUT_STATUS) & RXS_READY) == 0, "data-available cleared by read");

    /* Now prove a +0 read DROPS level 12: re-enable, inject, pump, read. */
    iox_write(&t, OFF_WRITE_INPUT_CTRL, RXC_INT_ENABLE | RXC_ACTIVATE);
    inject_rx(&b, 'B');
    pump(&t, &q);
    CHECK((int_bits(&t) & LVL12_BIT) != 0, "level 12 raised for 'B'");
    CHECK_EQ(iox_read(&t, OFF_READ_INPUT_DATA), 'B', "read +0 returns 'B'");
    CHECK_EQ(int_bits(&t) & LVL12_BIT, 0, "read +0 drops level 12");
    CHECK_EQ(iox_read(&t, OFF_READ_RETURN0), 0, "read +4 returns 0");
}

static void test_both_interrupts(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;

    printf("test_both_interrupts\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init");

    /* Raise the receiver interrupt (enable + a byte). */
    iox_write(&t, OFF_WRITE_INPUT_CTRL, RXC_INT_ENABLE | RXC_ACTIVATE);
    inject_rx(&b, 'C');
    pump(&t, &q);
    CHECK((int_bits(&t) & LVL12_BIT) != 0, "level 12 pending");
    CHECK_EQ(int_bits(&t) & LVL10_BIT, 0, "level 10 not yet");

    /* Enable the transmitter interrupt; ready -> level 10 asserts too. */
    iox_write(&t, OFF_WRITE_OUTPUT_CTRL, TXS_INT_ENABLED);
    CHECK((int_bits(&t) & LVL10_BIT) != 0, "level 10 now pending too");
    CHECK((int_bits(&t) & LVL12_BIT) != 0, "level 12 still pending");

    /* IDENT on 12 clears ONLY level 12. */
    CHECK_EQ(term_ident(&t, 12), nd_terminal_device(&t)->ident_code, "ident(12) code");
    CHECK_EQ(int_bits(&t) & LVL12_BIT, 0, "level 12 cleared");
    CHECK((int_bits(&t) & LVL10_BIT) != 0, "level 10 untouched by ident(12)");

    /* IDENT on 10 clears level 10. */
    CHECK_EQ(term_ident(&t, 10), nd_terminal_device(&t)->ident_code, "ident(10) code");
    CHECK_EQ(int_bits(&t) & LVL10_BIT, 0, "level 10 cleared");
    CHECK_EQ(int_bits(&t), 0, "no interrupts left");
}

static void test_loopback(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;

    printf("test_loopback\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init");

    /* Test mode + activate + rx interrupt + 7-bit (so no parity surprise). */
    iox_write(&t, OFF_WRITE_INPUT_CTRL,
              RXC_TEST_MODE | RXC_ACTIVATE | RXC_INT_ENABLE | RXC_CHARLEN_7);

    /* Transmit 'E'; in loopback it must come back as a receive char and must
     * NOT reach the backend. */
    iox_write(&t, OFF_WRITE_DATA, 'E');
    pump(&t, &q);
    CHECK_EQ(b.tx_len, 0, "loopback byte never reached backend tx");
    CHECK((iox_read(&t, OFF_READ_INPUT_STATUS) & RXS_READY) != 0, "loopback data available");
    CHECK((int_bits(&t) & LVL12_BIT) != 0, "loopback raised level 12");
    CHECK_EQ(iox_read(&t, OFF_READ_INPUT_DATA), 'E', "loopback char reads back as 'E'");

    /* Transmitter completed and is ready again. */
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) != 0, "tx ready after loopback");
}

static void test_device_clear(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;
    uint16_t st;

    printf("test_device_clear\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init");

    /* Build up state: enable rx interrupt, receive a byte -> level 12 set. */
    iox_write(&t, OFF_WRITE_INPUT_CTRL, RXC_INT_ENABLE | RXC_ACTIVATE);
    inject_rx(&b, 'Z');
    pump(&t, &q);
    CHECK((int_bits(&t) & LVL12_BIT) != 0, "level 12 pending before clear");

    /* Device clear (receiver control b4) -> full reset. */
    iox_write(&t, OFF_WRITE_INPUT_CTRL, RXC_DEVICE_CLR);
    CHECK_EQ(int_bits(&t), 0, "all interrupts cleared by device clear");

    st = iox_read(&t, OFF_READ_INPUT_STATUS);
    CHECK((st & RXS_READY) == 0, "rx not ready after clear");
    CHECK((st & RXS_INT_ENABLED) == 0, "rx int disabled after clear");
    CHECK((st & RXS_ACTIVE) != 0, "rx active after clear (reset default)");
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) != 0, "tx ready after clear");
}

/* A device clear while a character is on its way to the line, and at once a new
 * one: the new one must reach the line, and the transmitter must not say ready
 * before it has. */
static void test_device_clear_while_sending(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;
    int n, early = 0;

    printf("test_device_clear_while_sending\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    nd_terminal_init(&t, 0, NULL, NULL, &q);

    iox_write(&t, OFF_WRITE_DATA, 'A');
    t.base.vt->tick(&t.base);
    nd_char_queue_tick(&q);                     /* 'A' is on its way */
    iox_write(&t, OFF_WRITE_INPUT_CTRL, RXC_DEVICE_CLR);
    iox_write(&t, OFF_WRITE_DATA, 'B');
    for (n = 0; n < 50; n++)
    {
        if ((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) != 0 &&
            !(b.tx_len == 2 && b.tx[1] == 'B'))
            early++;
        t.base.vt->tick(&t.base);
        nd_char_queue_tick(&q);
    }
    CHECK(b.tx_len == 2 && b.tx[1] == 'B', "the new character reaches the line");
    CHECK_EQ(early, 0, "ready only after it");
    CHECK((iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY) != 0, "and then ready");
}

/* A master clear throws away a character nobody took (nd_char_queue started anew,
 * the request let go of). The next one must go out. */
static void test_dropped_character(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_terminal t;

    printf("test_dropped_character\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_terminal_init(&t, 0, NULL, NULL, &q), "init");

    iox_write(&t, OFF_WRITE_DATA, 'A');
    nd_terminal_device(&t)->vt->tick(nd_terminal_device(&t));
    CHECK(t.creq._queued, "the character is in the queue");
    nd_terminal_device(&t)->vt->reset(nd_terminal_device(&t));
    t.creq._queued = false;
    nd_char_queue_init(&q, &dev);
    b.pending = false;

    iox_write(&t, OFF_WRITE_DATA, 'B');
    pump(&t, &q);
    CHECK_EQ(b.tx_len, 1, "one character out");
    CHECK_EQ(b.tx[0], 'B', "the new one");
    CHECK(iox_read(&t, OFF_READ_OUTPUT_STATUS) & TXS_READY, "ready again");
}

int main(void)
{
    printf("=== NDDeviceCore: TERMINAL ===\n");

    test_addressing();
    test_tx();
    test_rx();
    test_both_interrupts();
    test_loopback();
    test_device_clear();
    test_dropped_character();
    test_device_clear_while_sending();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
