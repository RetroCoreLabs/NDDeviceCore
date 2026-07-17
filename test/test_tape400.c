/**************************************************************************
** TAPE-400 core unit tests                                               **
**                                                                        **
** Exercises nd_tape400.c against a fake HAL and a fake byte source. No   **
** Verilator, no MCU, no files. These prove the core's INTERNAL logic;    **
** the proof that it matches the ND-120 RTL is `make test-tape-core` in   **
** the nd-120 repo, not this file.                                        **
**                                                                        **
** Prints a machine-checkable verdict (TB_RESULT: PASS/FAIL), matching    **
** the nd-120 testbench convention - a test that can pass silently can    **
** fail silently.                                                         **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_tape400.h"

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
            printf("  FAIL: %s - expected %lo, got %lo (octal)  (%s:%d)\n", \
                   (msg), (unsigned long)(expected),                        \
                   (unsigned long)(actual), __FILE__, __LINE__);            \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

/* --- Fake byte source --------------------------------------------------- */

typedef struct
{
    const uint8_t *data;
    size_t len;
    size_t pos;
    int rewind_count;
} fake_tape;

static int fake_get_byte(void *ctx)
{
    fake_tape *f = (fake_tape *)ctx;
    if (f->pos >= f->len)
        return -1;                    /* honest EOF - see nd_storage.h */
    return (int)f->data[f->pos++];
}

static void fake_rewind(void *ctx)
{
    fake_tape *f = (fake_tape *)ctx;
    f->pos = 0;
    f->rewind_count++;
}

/* --- Fake HAL ----------------------------------------------------------- */

typedef struct
{
    int  irq_calls;
    bool last_active;
    uint16_t last_level;
} fake_hal_state;

static void fake_irq_set(void *ctx, uint16_t level, bool active)
{
    fake_hal_state *h = (fake_hal_state *)ctx;
    h->irq_calls++;
    h->last_level = level;
    h->last_active = active;
}

/* TAPE-400 has no DMA, so every dma_* member is NULL. Designated initialisers
 * so this cannot silently break if the struct gains members. */
static const nd_bus_hal FAKE_HAL = {
    .irq_set   = fake_irq_set,
    .dma_start = NULL,
    .dma_poll  = NULL,
    .dma_busy  = NULL,
    .ticks     = NULL
};

/* --- Fixture ------------------------------------------------------------ */

static const uint8_t TAPE_IMAGE[] = { 0x12, 0x34, 0xFF };

static void setup(nd_tape400 *t, fake_tape *tape, fake_hal_state *hal)
{
    nd_storage st;

    memset(tape, 0, sizeof(*tape));
    tape->data = TAPE_IMAGE;
    tape->len  = sizeof(TAPE_IMAGE);

    memset(hal, 0, sizeof(*hal));

    memset(&st, 0, sizeof(st));
    st.get_byte = fake_get_byte;
    st.rewind   = fake_rewind;
    st.ctx      = tape;

    if (!nd_tape400_init(t, 0, &FAKE_HAL, hal, &st))
        printf("  FAIL: setup nd_tape400_init returned false\n");
}

/* Control word helpers - bit0 int enable, bit2 activate, bit4 device clear */
#define CTRL_INT_ENABLE   0001
#define CTRL_ACTIVATE     0004
#define CTRL_DEVICE_CLEAR 0020

/* --- Tests -------------------------------------------------------------- */

static void test_addressing(void)
{
    nd_tape400 t; fake_tape tape; fake_hal_state hal;
    nd_device *d;

    printf("test_addressing\n");
    setup(&t, &tape, &hal);
    d = nd_tape400_device(&t);

    CHECK_EQ(d->start_address, 0400, "thumbwheel 0 start address");
    CHECK_EQ(d->end_address,   0403, "thumbwheel 0 end address");
    CHECK_EQ(d->ident_code,    002,  "thumbwheel 0 ident code");
    CHECK_EQ(d->int_level,     12,   "interrupt level");

    CHECK(!nd_device_claims(d, 0377), "does not claim 377");
    CHECK(nd_device_claims(d, 0400),  "claims 400");
    CHECK(nd_device_claims(d, 0403),  "claims 403");
    CHECK(!nd_device_claims(d, 0404), "does not claim 404");

    /* Thumbwheel 1 lands on the second device slot. */
    setup(&t, &tape, &hal);
    CHECK(nd_tape400_init(&t, 1, &FAKE_HAL, &hal, &t.storage), "init thumbwheel 1");
    CHECK_EQ(t.base.start_address, 0404, "thumbwheel 1 start address");
    CHECK_EQ(t.base.ident_code,    022,  "thumbwheel 1 ident code");

    /* Invalid thumbwheel is rejected, not thrown/aborted. */
    CHECK(!nd_tape400_init(&t, 2, &FAKE_HAL, &hal, &t.storage), "thumbwheel 2 rejected");
}

static void test_read_sequence(void)
{
    nd_tape400 t; fake_tape tape; fake_hal_state hal;
    nd_device *d;

    printf("test_read_sequence\n");
    setup(&t, &tape, &hal);
    d = nd_tape400_device(&t);

    CHECK_EQ(d->vt->read(d, 0402), 0, "status is 0 at power-on");

    /* Activate: fetch the first byte. RFT (bit 3) must rise, read active
     * (bit 2) must fall - the fetch is instant, per the C++ model. */
    d->vt->write(d, 0403, CTRL_ACTIVATE);
    CHECK_EQ(d->vt->read(d, 0402), 0010, "status after activate: RFT set, active clear");

    /* Read the data register: returns the byte and consumes it. */
    CHECK_EQ(d->vt->read(d, 0400), 0x12, "first byte");
    CHECK_EQ(d->vt->read(d, 0402), 0000, "RFT clears after reading data");

    d->vt->write(d, 0403, CTRL_ACTIVATE);
    CHECK_EQ(d->vt->read(d, 0400), 0x34, "second byte");

    d->vt->write(d, 0403, CTRL_ACTIVATE);
    CHECK_EQ(d->vt->read(d, 0400), 0xFF, "third byte");

    /* 401 is the writer's register - writing must not disturb the reader. */
    d->vt->write(d, 0401, 0xAA);
    CHECK_EQ(d->vt->read(d, 0402), 0000, "write to 401 is ignored");
}

static void test_eof(void)
{
    nd_tape400 t; fake_tape tape; fake_hal_state hal;
    nd_device *d;

    printf("test_eof\n");
    setup(&t, &tape, &hal);
    d = nd_tape400_device(&t);

    d->vt->write(d, 0403, CTRL_ACTIVATE);
    d->vt->read(d, 0400);
    d->vt->write(d, 0403, CTRL_ACTIVATE);
    d->vt->read(d, 0400);
    d->vt->write(d, 0403, CTRL_ACTIVATE);
    d->vt->read(d, 0400);

    /* Tape exhausted. Activating again must NOT raise RFT - the loader's
     * status poll simply never completes. Both upstream references get this
     * wrong (they mask EOF to 0377 and would stream it forever); we do not. */
    d->vt->write(d, 0403, CTRL_ACTIVATE);
    CHECK_EQ(d->vt->read(d, 0402), 0000, "no RFT at end of tape");
}

static void test_interrupt_and_ident(void)
{
    nd_tape400 t; fake_tape tape; fake_hal_state hal;
    nd_device *d;

    printf("test_interrupt_and_ident\n");
    setup(&t, &tape, &hal);
    d = nd_tape400_device(&t);

    /* Interrupt enabled but nothing ready yet -> no interrupt. */
    d->vt->write(d, 0403, CTRL_INT_ENABLE);
    CHECK_EQ(d->interrupt_bits, 0, "enable alone does not raise an interrupt");

    /* Enable + activate -> byte lands, RFT rises, pending = enable AND RFT. */
    d->vt->write(d, 0403, CTRL_INT_ENABLE | CTRL_ACTIVATE);
    CHECK_EQ(d->interrupt_bits, (1u << 12), "interrupt pending on level 12");
    CHECK_EQ(d->vt->tick(d), (1u << 12), "tick reports the pending interrupt");
    CHECK(hal.irq_calls > 0 && hal.last_active && hal.last_level == 12,
          "HAL was told to assert level 12");

    /* IDENT on the wrong level must not answer - the daisy chain passes on. */
    CHECK_EQ(d->vt->ident(d, 11), 0, "IDENT level 11 does not answer");
    CHECK_EQ(d->interrupt_bits, (1u << 12), "level 12 still pending");

    /* IDENT on our level answers with the ident code and drops the line. */
    CHECK_EQ(d->vt->ident(d, 12), 002, "IDENT level 12 returns ident code 02");
    CHECK_EQ(d->interrupt_bits, 0, "interrupt cleared after IDENT");
    CHECK(!hal.last_active, "HAL was told to release the line");

    /* The DATA survives IDENT - only the enable bit was cleared. */
    CHECK_EQ(d->vt->read(d, 0400), 0x12, "data still readable after IDENT");

    /* A second IDENT with nothing pending must not answer. */
    CHECK_EQ(d->vt->ident(d, 12), 0, "IDENT with no pending interrupt returns 0");
}

static void test_device_clear(void)
{
    nd_tape400 t; fake_tape tape; fake_hal_state hal;
    nd_device *d;

    printf("test_device_clear\n");
    setup(&t, &tape, &hal);
    d = nd_tape400_device(&t);

    d->vt->write(d, 0403, CTRL_INT_ENABLE | CTRL_ACTIVATE);
    CHECK_EQ(d->vt->read(d, 0400), 0x12, "byte fetched before clear");

    /* Device clear: buffer emptied, RFT and active dropped, tape rewound
     * (matching ND_TAPE_400.v:122, which the C++ model omits). */
    d->vt->write(d, 0403, CTRL_DEVICE_CLEAR);
    CHECK_EQ(d->vt->read(d, 0402), 0000, "status cleared by device clear");
    CHECK_EQ(d->vt->read(d, 0400), 0x00, "buffer emptied by device clear");
    CHECK_EQ(tape.rewind_count, 1, "device clear rewound the tape");
    CHECK_EQ(d->interrupt_bits, 0, "device clear dropped the interrupt");

    /* Rewound, so the next activate re-reads the first byte. */
    d->vt->write(d, 0403, CTRL_ACTIVATE);
    CHECK_EQ(d->vt->read(d, 0400), 0x12, "first byte again after rewind");

    /* Device clear beats a simultaneous activate. */
    d->vt->write(d, 0403, CTRL_ACTIVATE | CTRL_DEVICE_CLEAR);
    CHECK_EQ(d->vt->read(d, 0402), 0000, "device clear wins over activate");

    /* Reset() rewinds and leaves registers alone. */
    d->vt->reset(d);
    CHECK_EQ(tape.rewind_count, 3, "reset rewound the tape");
}

int main(void)
{
    printf("=== NDDeviceCore: TAPE-400 ===\n");

    test_addressing();
    test_read_sequence();
    test_eof();
    test_interrupt_and_ident();
    test_device_clear();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");

    return (g_failures == 0) ? 0 : 1;
}
