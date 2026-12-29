/**************************************************************************
** ND LINE PRINTER unit tests                                             **
**                                                                        **
** Exercises nd_lineprinter.c against a fake nd_char_dev backend (a small   **
** in-RAM tx buffer with a couple of ticks of latency, like test_char.c /   **
** test_terminal.c) wrapped in a REAL nd_char_queue. Every scenario drives  **
** {device tick, char queue tick} to idle. Proves:                         **
**   - addressing: base / end / ident for thumbwheels 0 and 1, and         **
**     rejection of any other thumbwheel (the oracle implements only two)   **
**   - print: CPU writes +1, the byte reaches the backend tx; ready-for-    **
**     transfer clears during the print and is set again on completion;      **
**     level 10 is raised only when the interrupt is enabled                 **
**   - control: interrupt-enable raises level 10 (printer already ready);    **
**     IDENT on level 10 returns the ident code and clears enable + level    **
**   - status word assembly (active bit, error-any computed on read)         **
**   - the 7-bit mask on the printed character                              **
**   - device clear (control b4) resets state and drops the interrupt        **
**                                                                        **
** Prints TB_RESULT: PASS/FAIL plus a check count.                         **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_lineprinter.h"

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

/* --- IOX register offsets (mirror nd_lineprinter.c) -------------------- */
enum {
    OFF_READ_DATA     = 0,
    OFF_WRITE_DATA    = 1,
    OFF_READ_STATUS   = 2,
    OFF_WRITE_CONTROL = 3
};

/* Status / control bit masks used by the tests. */
#define ST_INT_ENABLED (1u << 0)
#define ST_ACTIVE      (1u << 2)
#define ST_READY       (1u << 3)
#define ST_ERROR_ANY   (1u << 4)

#define CT_INT_ENABLE  (1u << 0)
#define CT_ACTIVATE    (1u << 2)
#define CT_TEST_MODE   (1u << 3)
#define CT_DEVICE_CLR  (1u << 4)

#define LVL10_BIT (1u << 10)   /* the single printer interrupt */

/* --- fake nd_char backend (single line, tx only) ----------------------- */

#define BK_LATENCY 2

typedef struct
{
    uint8_t tx[64]; int tx_len;   /* bytes PUT by the printer */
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

    /* The printer only ever PUTs. Capture the byte on the "paper". */
    if (req->op == ND_CHAR_PUT)
    {
        if (b->tx_len < (int)sizeof(b->tx))
            b->tx[b->tx_len++] = req->value;
    }
    req->have_byte = false;
    return true;
}

static bool bk_busy(void *ctx)
{
    fake_backend *b = (fake_backend *)ctx;
    return b->pending;
}

static nd_char_dev make_backend(fake_backend *b)
{
    nd_char_dev d;
    d.start    = bk_start;
    d.poll     = bk_poll;
    d.busy     = bk_busy;
    d.rx_ready = NULL;   /* output-only device: no receive path */
    d.reset    = NULL;   /* a live line does not rewind */
    d.ctx      = b;
    return d;
}

/* --- printer driving helpers ------------------------------------------- */

static uint16_t iox_read(nd_lineprinter *lp, uint32_t off)
{
    nd_device *d = nd_lineprinter_device(lp);
    return d->vt->read(d, d->start_address + off);
}

static void iox_write(nd_lineprinter *lp, uint32_t off, uint16_t v)
{
    nd_device *d = nd_lineprinter_device(lp);
    d->vt->write(d, d->start_address + off, v);
}

static uint16_t lp_ident(nd_lineprinter *lp, uint16_t level)
{
    nd_device *d = nd_lineprinter_device(lp);
    return d->vt->ident(d, level);
}

static uint16_t int_bits(nd_lineprinter *lp)
{
    return nd_lineprinter_device(lp)->interrupt_bits;
}

/* Drive both the device and the char queue until everything settles. */
static void pump(nd_lineprinter *lp, nd_char_queue *q)
{
    int guard = 0;
    nd_device *d = nd_lineprinter_device(lp);
    while (guard++ < 100000)
    {
        d->vt->tick(d);
        nd_char_queue_tick(q);
        if (nd_char_queue_idle(q) && !lp->req_busy && !lp->pending_tx)
            break;
    }
}

/* --- tests ------------------------------------------------------------- */

static void test_addressing(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_lineprinter lp;

    printf("test_addressing\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);

    /* thumbwheel 0 -> base 0430, ident 03. */
    CHECK(nd_lineprinter_init(&lp, 0, NULL, NULL, &q), "init tw0");
    CHECK_EQ(nd_lineprinter_device(&lp)->start_address, 0430, "tw0 base 0430");
    CHECK_EQ(nd_lineprinter_device(&lp)->end_address, 0433, "tw0 end 0433");
    CHECK_EQ(nd_lineprinter_device(&lp)->ident_code, 003, "tw0 ident 03");
    CHECK_EQ(nd_lineprinter_device(&lp)->int_level, 10, "tw0 level 10");

    /* thumbwheel 1 -> base 0434, ident 023 (no decrement quirk). */
    CHECK(nd_lineprinter_init(&lp, 1, NULL, NULL, &q), "init tw1");
    CHECK_EQ(nd_lineprinter_device(&lp)->start_address, 0434, "tw1 base 0434");
    CHECK_EQ(nd_lineprinter_device(&lp)->end_address, 0437, "tw1 end 0437");
    CHECK_EQ(nd_lineprinter_device(&lp)->ident_code, 023, "tw1 ident 023");

    /* any other thumbwheel is rejected (oracle implements only 0 and 1). */
    CHECK(!nd_lineprinter_init(&lp, 2, NULL, NULL, &q), "tw2 rejected");
    CHECK(!nd_lineprinter_init(&lp, 200, NULL, NULL, &q), "tw200 rejected");

    /* NULL required args rejected. */
    CHECK(!nd_lineprinter_init(&lp, 0, NULL, NULL, NULL), "NULL queue rejected");
    CHECK(!nd_lineprinter_init(NULL, 0, NULL, NULL, &q), "NULL self rejected");
}

static void test_print(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_lineprinter lp;

    printf("test_print\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_lineprinter_init(&lp, 0, NULL, NULL, &q), "init");

    /* After reset the printer is ready and no interrupt is enabled. */
    CHECK((iox_read(&lp, OFF_READ_STATUS) & ST_READY) != 0, "ready after init");
    CHECK((iox_read(&lp, OFF_READ_STATUS) & ST_INT_ENABLED) == 0, "int off after init");
    CHECK_EQ(int_bits(&lp) & LVL10_BIT, 0, "no level 10 after init");

    /* Print 'H' with NO interrupt enabled. */
    iox_write(&lp, OFF_WRITE_DATA, 'H');
    CHECK((iox_read(&lp, OFF_READ_STATUS) & ST_READY) == 0, "not ready mid-print");
    pump(&lp, &q);
    CHECK_EQ(b.tx_len, 1, "one byte reached the paper");
    CHECK_EQ(b.tx[0], 'H', "paper got 'H'");
    CHECK((iox_read(&lp, OFF_READ_STATUS) & ST_READY) != 0, "ready again after print");
    CHECK_EQ(int_bits(&lp) & LVL10_BIT, 0, "no level 10 when int disabled");

    /* Enable the interrupt; since the printer is ready, level 10 asserts. */
    iox_write(&lp, OFF_WRITE_CONTROL, CT_INT_ENABLE);
    CHECK((iox_read(&lp, OFF_READ_STATUS) & ST_INT_ENABLED) != 0, "int enabled bit");
    CHECK((int_bits(&lp) & LVL10_BIT) != 0, "level 10 raised on enable (ready)");

    /* IDENT on level 10 returns the ident code and clears level 10 + enable. */
    CHECK_EQ(lp_ident(&lp, 10), nd_lineprinter_device(&lp)->ident_code, "ident(10) returns code");
    CHECK_EQ(int_bits(&lp) & LVL10_BIT, 0, "level 10 cleared by ident");
    CHECK((iox_read(&lp, OFF_READ_STATUS) & ST_INT_ENABLED) == 0, "int cleared by ident");
    /* IDENT again with nothing pending returns 0 (pass the daisy chain). */
    CHECK_EQ(lp_ident(&lp, 10), 0, "ident(10) with no pending returns 0");
}

static void test_print_interrupt_on_completion(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_lineprinter lp;

    printf("test_print_interrupt_on_completion\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_lineprinter_init(&lp, 0, NULL, NULL, &q), "init");

    /* Enable the interrupt (printer ready -> level 10 asserts immediately). */
    iox_write(&lp, OFF_WRITE_CONTROL, CT_INT_ENABLE);
    CHECK((int_bits(&lp) & LVL10_BIT) != 0, "level 10 pending after enable");

    /* Writing the data buffer clears ready and drops level 10 for the print. */
    iox_write(&lp, OFF_WRITE_DATA, 'X');
    CHECK_EQ(int_bits(&lp) & LVL10_BIT, 0, "level 10 dropped while printing");

    /* Completion re-raises level 10 (interrupt still enabled). */
    pump(&lp, &q);
    CHECK_EQ(b.tx[0], 'X', "paper got 'X'");
    CHECK((int_bits(&lp) & LVL10_BIT) != 0, "level 10 raised on print completion");
}

static void test_status_and_mask(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_lineprinter lp;
    uint16_t st;

    printf("test_status_and_mask\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_lineprinter_init(&lp, 0, NULL, NULL, &q), "init");

    /* Activate (control b2) shows up in the status word; no fault -> no error. */
    iox_write(&lp, OFF_WRITE_CONTROL, CT_ACTIVATE);
    st = iox_read(&lp, OFF_READ_STATUS);
    CHECK((st & ST_ACTIVE) != 0, "active bit set from control");
    CHECK((st & ST_ERROR_ANY) == 0, "no error-any (no fault modelled)");
    CHECK((st & ST_READY) != 0, "ready after control write");

    /* Test mode is accepted and does not stop the byte reaching the paper
     * (readback is not modelled; +0 stays a nop). */
    iox_write(&lp, OFF_WRITE_CONTROL, CT_ACTIVATE | CT_TEST_MODE);
    CHECK_EQ(iox_read(&lp, OFF_READ_DATA), 0, "read +0 is a nop (returns 0)");

    /* The printed character is masked to 7 bits (0xC1 -> 0x41 = 'A'). */
    iox_write(&lp, OFF_WRITE_DATA, 0xC1);
    pump(&lp, &q);
    CHECK_EQ(b.tx_len, 1, "byte printed in test mode too");
    CHECK_EQ(b.tx[0], 'A', "high bit masked off (0xC1 -> 'A')");
}

static void test_device_clear(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_lineprinter lp;
    uint16_t st;

    printf("test_device_clear\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_lineprinter_init(&lp, 0, NULL, NULL, &q), "init");

    /* Build up state: enable interrupt (ready) -> level 10 set, active set. */
    iox_write(&lp, OFF_WRITE_CONTROL, CT_INT_ENABLE | CT_ACTIVATE);
    CHECK((int_bits(&lp) & LVL10_BIT) != 0, "level 10 pending before clear");

    /* Device clear (control b4) -> full reset. */
    iox_write(&lp, OFF_WRITE_CONTROL, CT_DEVICE_CLR);
    CHECK_EQ(int_bits(&lp), 0, "all interrupts cleared by device clear");

    st = iox_read(&lp, OFF_READ_STATUS);
    CHECK((st & ST_INT_ENABLED) == 0, "int disabled after clear");
    CHECK((st & ST_ACTIVE) == 0, "active cleared after clear");
    CHECK((st & ST_READY) != 0, "ready after clear (reset default)");
}

/* A master clear throws away a character nobody took (nd_char_queue started anew,
 * the request let go of). The next one must go out. */
static void test_dropped_character(void)
{
    fake_backend b; nd_char_dev dev; nd_char_queue q;
    nd_lineprinter lp;

    printf("test_dropped_character\n");
    memset(&b, 0, sizeof(b));
    dev = make_backend(&b);
    nd_char_queue_init(&q, &dev);
    CHECK(nd_lineprinter_init(&lp, 0, NULL, NULL, &q), "init");

    iox_write(&lp, OFF_WRITE_DATA, 'A');
    nd_lineprinter_device(&lp)->vt->tick(nd_lineprinter_device(&lp));
    CHECK(lp.creq._queued, "the character is in the queue");
    nd_lineprinter_device(&lp)->vt->reset(nd_lineprinter_device(&lp));
    lp.creq._queued = false;
    nd_char_queue_init(&q, &dev);
    b.pending = false;

    iox_write(&lp, OFF_WRITE_DATA, 'B');
    pump(&lp, &q);
    CHECK_EQ(b.tx_len, 1, "one character out");
    CHECK_EQ(b.tx[0], 'B', "the new one");
    CHECK(iox_read(&lp, OFF_READ_STATUS) & ST_READY, "ready again");
}

int main(void)
{
    printf("=== NDDeviceCore: LINE PRINTER ===\n");

    test_addressing();
    test_print();
    test_print_interrupt_on_completion();
    test_status_and_mask();
    test_device_clear();
    test_dropped_character();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
