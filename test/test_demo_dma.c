/**************************************************************************
** DEMO DMA core unit tests                                              **
**                                                                       **
** Exercises nd_demo_dma.c against a fake bus HAL that models a small RAM **
** and a NON-BLOCKING DMA engine - it deliberately makes each transfer   **
** take several polls, so the core's start/poll state machine is really  **
** tested, not short-circuited. No Verilator, no MCU. The proof that the **
** core matches ND_DMA_MASTER is make test-democore in nd-120; this file **
** proves the core's own logic.                                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_demo_dma.h"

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

/* --- Fake bus: small RAM + non-blocking one-word DMA engine ------------- */

#define FAKE_RAM_WORDS 256

typedef struct
{
    uint16_t ram[FAKE_RAM_WORDS];

    /* Non-blocking DMA engine state. A transfer takes DMA_LATENCY polls to
     * ack, so the core genuinely has to poll - a start/complete-in-one engine
     * would hide state-machine bugs. */
    bool     busy;
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;       /* polls remaining before ack */
    bool     force_err;     /* make the next transfer report a bus error */

    /* Interrupt push (optional path). */
    int      irq_calls;
    bool     irq_last_active;
} fake_bus;

#define DMA_LATENCY 3

static bool fake_dma_start(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    fake_bus *b = (fake_bus *)ctx;
    if (b->busy)
        return false;               /* master occupied - core must retry */
    b->busy     = true;
    b->addr     = address;
    b->is_write = is_write;
    b->wdata    = wdata;
    b->latency  = DMA_LATENCY;
    return true;
}

static bool fake_dma_poll(void *ctx, uint16_t *out_rdata, bool *out_err)
{
    fake_bus *b = (fake_bus *)ctx;
    if (!b->busy)
        return false;

    if (--b->latency > 0)
        return false;               /* not done yet */

    /* Complete the word. */
    b->busy = false;

    if (b->force_err)
    {
        if (out_err) *out_err = true;
        b->force_err = false;
        return true;
    }
    if (out_err) *out_err = false;

    if (b->addr < FAKE_RAM_WORDS)
    {
        if (b->is_write)
            b->ram[b->addr] = b->wdata;         /* device writes memory */
        else if (out_rdata)
            *out_rdata = b->ram[b->addr];       /* device reads memory */
    }
    else if (out_rdata)
    {
        *out_rdata = 0;
    }
    return true;
}

static bool fake_dma_busy(void *ctx)
{
    return ((fake_bus *)ctx)->busy;
}

static void fake_irq_set(void *ctx, uint16_t level, bool active)
{
    fake_bus *b = (fake_bus *)ctx;
    (void)level;
    b->irq_calls++;
    b->irq_last_active = active;
}

static const nd_bus_hal FAKE_HAL = {
    .irq_set   = fake_irq_set,
    .dma_start = fake_dma_start,
    .dma_poll  = fake_dma_poll,
    .dma_busy  = fake_dma_busy,
    .ticks     = NULL
};

/* --- Helpers ------------------------------------------------------------ */

/* Run the device until it is no longer busy, or a tick budget expires. */
static int run_until_idle(nd_device *dev, nd_demo_dma *d, int max_ticks)
{
    int t = 0;
    while (d->busy && t < max_ticks)
    {
        dev->vt->tick(dev);
        t++;
    }
    return t;
}

#define CTL_INT_ENABLE   0001
#define CTL_DIR_WRITE    0002
#define CTL_DEVICE_CLEAR 0020
#define GO               0100000u   /* bit 15 */

/* --- Tests -------------------------------------------------------------- */

static void test_init_and_addressing(void)
{
    nd_demo_dma d; fake_bus b; nd_device *dev;

    printf("test_init_and_addressing\n");
    memset(&b, 0, sizeof(b));

    CHECK(nd_demo_dma_init(&d, &FAKE_HAL, &b), "init ok with full DMA hal");
    dev = nd_demo_dma_device(&d);
    CHECK_EQ(dev->start_address, 0500, "base address");
    CHECK_EQ(dev->ident_code,    077,  "ident code");
    CHECK_EQ(dev->int_level,     11,   "interrupt level");
    CHECK(nd_device_claims(dev, 0502), "claims 502");
    CHECK_EQ(dev->end_address,   0507, "claims the full 8-register window");
    CHECK(nd_device_claims(dev, 0507), "claims 507 (count+GO lives here)");

    /* REGRESSION GUARD - address parity IS the bus direction bit.
     *
     * The original map put "write addr low" at +0 and "write count+GO" at +2,
     * both EVEN, i.e. addresses a real ND-100 issues as READ cycles - so the
     * device could never be given an address or started at all from real IOX.
     * The virtual harness injects decoded writes and never consults parity,
     * which is why no existing test caught it.
     *
     * These checks pin the invariant itself, not just today's numbers: every
     * register that CHANGES STATE must sit at an ODD offset. */
    {
        uint32_t off;
        for (off = 0; off <= 6; off += 2)
        {
            /* Writing an EVEN offset must be inert: even addresses are reads
             * on the real bus, so a write there can only be a decode bug. */
            uint32_t before_addr  = d.addr;
            uint16_t before_count = d.count;
            bool     before_busy  = d.busy;

            dev->vt->write(dev, 0500 + off, 0xFFFF);

            CHECK(d.addr  == before_addr,  "write to even offset does not change addr");
            CHECK(d.count == before_count, "write to even offset does not change count");
            CHECK(d.busy  == before_busy,  "write to even offset does not start a transfer");
        }
    }

    /* A hal missing the DMA members must be rejected - this IS the DMA demo. */
    nd_bus_hal no_dma = FAKE_HAL;
    no_dma.dma_start = NULL;
    CHECK(!nd_demo_dma_init(&d, &no_dma, &b), "init rejects a DMA-less hal");
}

static void test_dma_write(void)
{
    nd_demo_dma d; fake_bus b; nd_device *dev;
    const uint16_t COUNT = 8;
    const uint32_t ADDR  = 16;

    printf("test_dma_write\n");
    memset(&b, 0, sizeof(b));
    nd_demo_dma_init(&d, &FAKE_HAL, &b);
    dev = nd_demo_dma_device(&d);

    /* Program: control = write + int enable, address, then count+GO. */
    dev->vt->write(dev, 0503, CTL_DIR_WRITE | CTL_INT_ENABLE);
    dev->vt->write(dev, 0501, (uint16_t)(ADDR & 0xFFFF));
    dev->vt->write(dev, 0505, (uint16_t)(ADDR >> 16));
    dev->vt->write(dev, 0507, COUNT | GO);

    CHECK(d.busy, "busy after GO");
    CHECK_EQ(dev->vt->read(dev, 0500) & 0x02, 0x02, "status shows busy");

    int ticks = run_until_idle(dev, &d, 1000);
    CHECK(ticks >= COUNT * DMA_LATENCY, "took at least latency*count ticks (really polled)");
    CHECK(!d.busy, "idle after transfer");
    CHECK(d.done, "done flag set");
    CHECK(!d.error, "no error");
    CHECK_EQ(dev->vt->read(dev, 0504), COUNT, "words transferred == count");

    /* Verify the device actually wrote the predictable pattern into RAM. */
    int mismatches = 0;
    for (uint16_t i = 0; i < COUNT; i++)
        if (b.ram[ADDR + i] != nd_demo_dma_pattern(ADDR + i))
            mismatches++;
    CHECK_EQ(mismatches, 0, "RAM contents match the device pattern");

    /* Interrupt raised on completion. */
    CHECK_EQ(dev->interrupt_bits, (1u << 11), "interrupt pending on level 11");
    CHECK(b.irq_last_active, "HAL told to assert the line");

    /* IDENT answers and drops the line; checksum/count still readable. */
    CHECK_EQ(dev->vt->ident(dev, 11), 077, "IDENT returns ident code");
    CHECK_EQ(dev->interrupt_bits, 0, "interrupt cleared after IDENT");
    CHECK_EQ(dev->vt->read(dev, 0504), COUNT, "count still readable after IDENT");
}

static void test_dma_read_checksum(void)
{
    nd_demo_dma d; fake_bus b; nd_device *dev;
    const uint16_t COUNT = 10;
    const uint32_t ADDR  = 32;

    printf("test_dma_read_checksum\n");
    memset(&b, 0, sizeof(b));

    /* Pre-load RAM with a known pattern the device will read + checksum. */
    for (uint16_t i = 0; i < COUNT; i++)
        b.ram[ADDR + i] = (uint16_t)(0x1000 + i * 7);

    /* Compute the expected checksum the same way the core does. */
    uint32_t expect = 0;
    for (uint16_t i = 0; i < COUNT; i++)
    {
        uint16_t w = b.ram[ADDR + i];
        expect = (expect + w) & 0xFFFFFFFFu;
        expect ^= ((uint32_t)w << 8);
    }

    nd_demo_dma_init(&d, &FAKE_HAL, &b);
    dev = nd_demo_dma_device(&d);

    dev->vt->write(dev, 0503, CTL_INT_ENABLE);              /* read mode */
    dev->vt->write(dev, 0501, (uint16_t)(ADDR & 0xFFFF));
    dev->vt->write(dev, 0505, 0);
    dev->vt->write(dev, 0507, COUNT | GO);

    run_until_idle(dev, &d, 1000);

    CHECK(d.done && !d.error, "read transfer completed cleanly");
    CHECK_EQ(dev->vt->read(dev, 0502), (uint16_t)(expect & 0xFFFF),
             "checksum register matches independently computed value");
    CHECK_EQ(d.checksum, expect, "full checksum matches");
}

static void test_dma_error(void)
{
    nd_demo_dma d; fake_bus b; nd_device *dev;

    printf("test_dma_error\n");
    memset(&b, 0, sizeof(b));
    b.force_err = true;             /* first DMA word will report a bus error */

    nd_demo_dma_init(&d, &FAKE_HAL, &b);
    dev = nd_demo_dma_device(&d);

    dev->vt->write(dev, 0503, CTL_INT_ENABLE);
    dev->vt->write(dev, 0501, 0);
    dev->vt->write(dev, 0505, 0);
    dev->vt->write(dev, 0507, 5 | GO);

    run_until_idle(dev, &d, 1000);

    CHECK(!d.busy, "stopped after error");
    CHECK(d.error, "error flag set");
    CHECK_EQ(dev->vt->read(dev, 0506), 1, "error register reads 1");
    CHECK_EQ(dev->vt->read(dev, 0500) & 0x08, 0x08, "status error bit set");
    /* An interrupt still fires on completion (error is a completion). */
    CHECK_EQ(dev->interrupt_bits, (1u << 11), "interrupt raised on error completion");
}

static void test_no_interrupt_when_disabled(void)
{
    nd_demo_dma d; fake_bus b; nd_device *dev;

    printf("test_no_interrupt_when_disabled\n");
    memset(&b, 0, sizeof(b));
    nd_demo_dma_init(&d, &FAKE_HAL, &b);
    dev = nd_demo_dma_device(&d);

    /* Control = 0: interrupt disabled, read mode. */
    dev->vt->write(dev, 0503, 0);
    dev->vt->write(dev, 0501, 0);
    dev->vt->write(dev, 0505, 0);
    dev->vt->write(dev, 0507, 4 | GO);
    run_until_idle(dev, &d, 1000);

    CHECK(d.done, "done");
    CHECK_EQ(dev->interrupt_bits, 0, "no interrupt when disabled");
    CHECK_EQ(dev->vt->ident(dev, 11), 0, "IDENT does not answer without a pending interrupt");
}

static void test_device_clear(void)
{
    nd_demo_dma d; fake_bus b; nd_device *dev;

    printf("test_device_clear\n");
    memset(&b, 0, sizeof(b));
    nd_demo_dma_init(&d, &FAKE_HAL, &b);
    dev = nd_demo_dma_device(&d);

    dev->vt->write(dev, 0503, CTL_INT_ENABLE);
    dev->vt->write(dev, 0501, 0);
    dev->vt->write(dev, 0507, 4 | GO);
    run_until_idle(dev, &d, 1000);
    CHECK_EQ(dev->interrupt_bits, (1u << 11), "interrupt pending before clear");

    /* Device clear resets everything and drops the interrupt. */
    dev->vt->write(dev, 0503, CTL_DEVICE_CLEAR);
    CHECK(!d.busy && !d.done && !d.error, "state cleared");
    CHECK_EQ(d.index, 0, "index cleared");
    CHECK_EQ(dev->interrupt_bits, 0, "interrupt dropped by device clear");
}

int main(void)
{
    printf("=== NDDeviceCore: DEMO DMA ===\n");

    test_init_and_addressing();
    test_dma_write();
    test_dma_read_checksum();
    test_dma_error();
    test_no_interrupt_when_disabled();
    test_device_clear();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
