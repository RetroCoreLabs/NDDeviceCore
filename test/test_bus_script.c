/**************************************************************************
** SCRIPTED-CPU BUS TESTS                                                **
**                                                                       **
** Every core on ONE fake ND bus, driven by a small scripted CPU that    **
** sends exactly the IOX / IDENT sequences real programs send. This is   **
** the fast (milliseconds) replay of what the nd-120 Verilator boot      **
** gates spend hours on, so a device-core fault shows here first.        **
**                                                                       **
** On the bus (the same set and addresses as the nd-120 harness):        **
**   floppy 3112  IOX 1560-1567 ident 021 level 11                       **
**   tape 400     IOX 0400-0403 ident 002 level 12                       **
**   lineprinter  IOX 0430-0433 ident 003 level 10                       **
**   terminal     IOX 0300-0307 ident 001 level 10/12                    **
**   demo DMA     IOX 0500-0503 ident 077 level 11                       **
**   SMD          IOX 1540-1547 ident 017 level 11                       **
**                                                                       **
** Scripts:                                                              **
**   1. read every IOX address of every device after reset: documented   **
**      power-on status words, no interrupt raised, IDENT 10-13 all 0    **
**      (the sweep INSTRUCTION-B does right after it starts)             **
**   2. write 0 to every IOX address: still no interrupt, IDENT all 0    **
**   3. interrupt + IDENT daisy chain: one device per level, then two    **
**      on level 11 (floppy before demo DMA), each answered once         **
**   4. `400$` papertape load through tape400, with the microcode's own  **
**      loader steps, then the state the loaded program inherits         **
**   5. `1560&` floppy autoload of the REAL diskette (FLOPPY.IMG head),  **
**      then the booted program's first command (DMA read into memory)   **
**                                                                       **
** THE LOADER MODEL (scripts 4 and 5) is the ND-120 microcode's BPUN     **
** loader, read from nd-120 Code/Microcode/nd-120-delilah-K.uc:          **
**   ETLO1 :6132  sends DVACT once, then reads characters with INCH      **
**   INCH  :6258  IOX N+2, loop until bit 3 (mask 010) is set;           **
**                IOX N (data), mask with STS; then DVACT again          **
**   DVACT :6287  IOX N+3 <- 4005 (octal 004005)                         **
** So every character read is FOLLOWED by a new activate: the device is  **
** always one character ahead of the CPU. After the action byte one more **
** activate has been sent. Stream grammar (leader, big-endian address,   **
** count, data, 16-bit ADD checksum, one action byte) is from            **
** docs/floppy-autoload-microcode-contract.md sections 2-5.              **
**                                                                       **
** Prints TB_RESULT: PASS/FAIL.                                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_floppy_dma.h"
#include "nd_tape400.h"
#include "nd_lineprinter.h"
#include "nd_terminal.h"
#include "nd_demo_dma.h"
#include "nd_smd.h"
#include "nd_trace.h"

#include "fixture_floppy_head.h"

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

/* Values are printed in OCTAL - the ND-100 is an octal machine. */
#define CHECK_EQ(actual, expected, msg)                                     \
    do {                                                                    \
        g_checks++;                                                         \
        if ((unsigned long)(actual) != (unsigned long)(expected)) {         \
            printf("  FAIL: %s - expected %06lo, got %06lo  (%s:%d)\n",     \
                   (msg), (unsigned long)(expected),                        \
                   (unsigned long)(actual), __FILE__, __LINE__);            \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

/* ======================================================================= *
 * Fake bus: 64K words of RAM + a non-blocking per-word DMA master (same    *
 * model as test_dma.c) + a trace capture.                                  *
 * ======================================================================= */

#define RAM_WORDS   65536u
#define DMA_LATENCY 2

typedef struct
{
    uint16_t ram[RAM_WORDS];
    bool     pending;
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;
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
    if (!b->pending)
        return false;
    if (--b->latency > 0)
        return false;
    b->pending = false;
    if (out_err)
        *out_err = false;
    if (b->is_write)
        b->ram[b->addr % RAM_WORDS] = b->wdata;
    else if (out_rdata)
        *out_rdata = b->ram[b->addr % RAM_WORDS];
    return true;
}

static bool fk_dma_busy(void *ctx)
{
    return ((fake_bus *)ctx)->pending;
}

#define TRACE_CAP 8192
typedef struct { uint16_t evt; uint32_t a, b, c; } trace_rec;
static trace_rec g_trace[TRACE_CAP];
static uint32_t  g_trace_n;

static void capture_trace(void *ctx, uint16_t evt, uint32_t a, uint32_t b, uint32_t c)
{
    (void)ctx;
    if (g_trace_n < TRACE_CAP)
    {
        g_trace[g_trace_n].evt = evt;
        g_trace[g_trace_n].a   = a;
        g_trace[g_trace_n].b   = b;
        g_trace[g_trace_n].c   = c;
        g_trace_n++;
    }
}

static const trace_rec *trace_first(uint16_t evt)
{
    for (uint32_t i = 0; i < g_trace_n; i++)
        if (g_trace[i].evt == evt)
            return &g_trace[i];
    return NULL;
}

/* irq_set NULL: like the nd-120 shim, the bus polls interrupt_bits. */
static const nd_bus_hal FAKE_HAL = {
    NULL, fk_dma_start, fk_dma_poll, fk_dma_busy, NULL, capture_trace
};

/* ======================================================================= *
 * Fake block media (floppy and SMD each get their own).                   *
 * ======================================================================= */

#define MEDIA_BYTES 8192u
#define ST_LATENCY  2

typedef struct
{
    uint8_t  media[MEDIA_BYTES];
    uint64_t size;
    bool     attached;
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
    if (!s->pending)
        return false;
    if (--s->latency > 0)
        return false;
    s->pending = false;

    if (req->unit != 0u || !s->attached ||
        req->position + req->byte_count > s->size)
    {
        req->error  = true;
        req->result = -1;
        return true;
    }
    if (req->op == ND_STORAGE_READ_BLOCK)
        memcpy(req->buffer, s->media + req->position, req->byte_count);
    else
        memcpy(s->media + req->position, req->buffer, req->byte_count);
    req->result = (int32_t)req->byte_count;
    return true;
}

static bool fs_busy(void *ctx)
{
    return ((fake_store *)ctx)->pending;
}

static bool fs_info(void *ctx, uint8_t unit, uint64_t *sz, bool *ro, bool *att)
{
    fake_store *s = (fake_store *)ctx;
    if (unit != 0u)
    {
        if (att) *att = false;
        return true;
    }
    if (sz)  *sz  = s->size;
    if (ro)  *ro  = false;
    if (att) *att = s->attached;
    return true;
}

/* ======================================================================= *
 * Fake papertape (byte stream) and fake character line.                   *
 * ======================================================================= */

typedef struct
{
    const uint8_t *data;
    uint32_t       len;
    uint32_t       pos;
} fake_tape;

static int tp_get_byte(void *ctx)
{
    fake_tape *t = (fake_tape *)ctx;
    if (t->pos >= t->len)
        return -1;
    return t->data[t->pos++];
}

static void tp_rewind(void *ctx)
{
    ((fake_tape *)ctx)->pos = 0;
}

typedef struct
{
    bool pending;
    int  latency;
} fake_line;

static bool ln_start(void *ctx, nd_char_request *req)
{
    fake_line *l = (fake_line *)ctx;
    (void)req;
    if (l->pending)
        return false;
    l->pending = true;
    l->latency = 2;
    return true;
}

static bool ln_poll(void *ctx, nd_char_request *req)
{
    fake_line *l = (fake_line *)ctx;
    if (!l->pending)
        return false;
    if (--l->latency > 0)
        return false;
    l->pending = false;
    req->have_byte = false;
    req->value_in  = -1;
    return true;
}

static bool ln_busy(void *ctx)
{
    return ((fake_line *)ctx)->pending;
}

static bool ln_rx_ready(void *ctx, uint8_t channel)
{
    (void)ctx;
    (void)channel;
    return false;   /* nobody is typing */
}

/* ======================================================================= *
 * The bus: every device, in daisy-chain order, plus the scripted CPU.     *
 * ======================================================================= */

enum { DEV_FLOPPY, DEV_TAPE, DEV_LP, DEV_TERM, DEV_DEMO, DEV_SMD, DEV_COUNT };

typedef struct
{
    fake_bus          bus;
    fake_store        flp_store, smd_store;
    nd_storage_dev    flp_sdev, smd_sdev;
    nd_storage_queue  flp_queue, smd_queue;
    nd_dma_engine     engine;
    fake_tape         tape;
    nd_storage        tape_io;
    fake_line         line;
    nd_char_dev       line_dev;
    nd_char_queue     chars;

    nd_floppy_dma     flp;
    nd_tape400        tp;
    nd_lineprinter    lp;
    nd_terminal       term;
    nd_demo_dma       demo;
    nd_smd            smd;

    nd_device        *dev[DEV_COUNT];   /* daisy-chain order */
} machine;

static machine g_m;

static void store_dev(nd_storage_dev *d, fake_store *s)
{
    d->start = fs_start;
    d->poll  = fs_poll;
    d->busy  = fs_busy;
    d->info  = fs_info;
    d->ctx   = s;
}

static void machine_init(machine *m, const uint8_t *tape, uint32_t tape_len)
{
    memset(m, 0, sizeof(*m));
    g_trace_n = 0;

    m->flp_store.size = MEDIA_BYTES;
    m->flp_store.attached = true;
    m->smd_store.size = MEDIA_BYTES;
    m->smd_store.attached = false;   /* no SMD pack: the sweep needs none */
    store_dev(&m->flp_sdev, &m->flp_store);
    store_dev(&m->smd_sdev, &m->smd_store);
    nd_storage_queue_init(&m->flp_queue, &m->flp_sdev);
    nd_storage_queue_init(&m->smd_queue, &m->smd_sdev);
    nd_dma_engine_init(&m->engine, &FAKE_HAL, &m->bus);

    m->tape.data = tape;
    m->tape.len  = tape_len;
    m->tape_io.get_byte = tp_get_byte;
    m->tape_io.rewind   = tp_rewind;
    m->tape_io.ctx      = &m->tape;

    m->line_dev.start    = ln_start;
    m->line_dev.poll     = ln_poll;
    m->line_dev.busy     = ln_busy;
    m->line_dev.rx_ready = ln_rx_ready;
    m->line_dev.reset    = NULL;
    m->line_dev.ctx      = &m->line;
    nd_char_queue_init(&m->chars, &m->line_dev);

    CHECK(nd_floppy_dma_init(&m->flp, 0, &FAKE_HAL, &m->bus, &m->engine, &m->flp_queue), "floppy init");
    CHECK(nd_tape400_init(&m->tp, 0, &FAKE_HAL, &m->bus, &m->tape_io), "tape init");
    CHECK(nd_lineprinter_init(&m->lp, 0, &FAKE_HAL, &m->bus, &m->chars), "lineprinter init");
    CHECK(nd_terminal_init(&m->term, 0, &FAKE_HAL, &m->bus, &m->chars), "terminal init");
    CHECK(nd_demo_dma_init(&m->demo, &FAKE_HAL, &m->bus), "demo dma init");
    CHECK(nd_smd_init(&m->smd, 0, &FAKE_HAL, &m->bus, &m->engine, &m->smd_queue), "smd init");

    m->dev[DEV_FLOPPY] = nd_floppy_dma_device(&m->flp);
    m->dev[DEV_TAPE]   = nd_tape400_device(&m->tp);
    m->dev[DEV_LP]     = nd_lineprinter_device(&m->lp);
    m->dev[DEV_TERM]   = nd_terminal_device(&m->term);
    m->dev[DEV_DEMO]   = nd_demo_dma_device(&m->demo);
    m->dev[DEV_SMD]    = nd_smd_device(&m->smd);

    /* Master clear, as the CPU does at power-on. */
    for (int i = 0; i < DEV_COUNT; i++)
        m->dev[i]->vt->reset(m->dev[i]);
}

/* One bus clock: every device, the shared DMA engine and the queues. */
static void bus_tick(machine *m)
{
    for (int i = 0; i < DEV_COUNT; i++)
        m->dev[i]->vt->tick(m->dev[i]);
    nd_dma_engine_tick(&m->engine);
    nd_storage_queue_tick(&m->flp_queue);
    nd_storage_queue_tick(&m->smd_queue);
    nd_char_queue_tick(&m->chars);
}

static nd_device *bus_claim(machine *m, uint32_t address)
{
    for (int i = 0; i < DEV_COUNT; i++)
        if (nd_device_claims(m->dev[i], address))
            return m->dev[i];
    return NULL;
}

/* IOX read: an unclaimed address reads 0 (nothing drives the bus). */
static uint16_t iox_in(machine *m, uint32_t address)
{
    nd_device *d = bus_claim(m, address);
    return (d != NULL) ? d->vt->read(d, address) : 0u;
}

static void iox_out(machine *m, uint32_t address, uint16_t value)
{
    nd_device *d = bus_claim(m, address);
    if (d != NULL)
        d->vt->write(d, address, value);
}

/* IDENT: walk the daisy chain, first device with a code answers. */
static uint16_t bus_ident(machine *m, uint16_t level)
{
    for (int i = 0; i < DEV_COUNT; i++)
    {
        uint16_t code = m->dev[i]->vt->ident(m->dev[i], level);
        if (code != 0u)
            return code;
    }
    return 0;
}

/* Interrupt lines as the CPU sees them (bit N = level N). */
static uint16_t bus_int_lines(machine *m)
{
    uint16_t bits = 0;
    for (int i = 0; i < DEV_COUNT; i++)
        bits |= m->dev[i]->interrupt_bits;
    return bits;
}

/* The IDENT sweep a program does to see who is pending: 10, 11, 12, 13. */
static void expect_ident_sweep_all_zero(machine *m, const char *when)
{
    char msg[128];
    for (uint16_t lvl = 10; lvl <= 13; lvl++)
    {
        snprintf(msg, sizeof(msg), "%s: IDENT level %u answers 0", when, (unsigned)lvl);
        CHECK_EQ(bus_ident(m, lvl), 0, msg);
    }
}

/* ======================================================================= *
 * 1. Read sweep after master clear                                        *
 * ======================================================================= */

static void test_read_sweep_after_reset(void)
{
    machine *m = &g_m;
    char msg[128];

    printf("test_read_sweep_after_reset\n");
    machine_init(m, NULL, 0);

    /* The documented power-on status words (read side only). */
    /* Floppy +2 and +4: bits 15 (dual density) and 14 (streamer interface)
     * are hardware straps, everything else clear after master clear
     * (ND-11.021 sec 3.1 Note 1 and 3.7; nd_floppy_dma.c floppy_reset). */
    CHECK_EQ(iox_in(m, 01562), 0140000, "floppy +2 after reset");
    CHECK_EQ(iox_in(m, 01564), 0140000, "floppy +4 = same word as +2");
    /* Tape 402: int enable / active / RFT all clear (ND_TAPE_400.v:67). */
    CHECK_EQ(iox_in(m, 0402), 0, "tape 402 after reset");
    /* Lineprinter 432: ready for transfer (bit 3) and nothing else (oracle
     * Reset(): status = ReadyForTransfer). */
    CHECK_EQ(iox_in(m, 0432), 0010, "lineprinter 432 after reset");

    /* Every address of every device, twice: reading must never raise an
     * interrupt, and a status read must read the same both times. */
    for (int i = 0; i < DEV_COUNT; i++)
    {
        nd_device *d = m->dev[i];
        for (uint32_t a = d->start_address; a <= d->end_address; a++)
        {
            (void)iox_in(m, a);
            bus_tick(m);
        }
    }
    for (int i = 0; i < 64; i++)
        bus_tick(m);

    snprintf(msg, sizeof(msg), "no interrupt line up after the read sweep (lines %06o)",
             (unsigned)bus_int_lines(m));
    CHECK(bus_int_lines(m) == 0u, msg);
    expect_ident_sweep_all_zero(m, "after read sweep");

    /* Status words unchanged by the sweep. */
    CHECK_EQ(iox_in(m, 01562), 0140000, "floppy +2 after sweep");
    CHECK_EQ(iox_in(m, 0402), 0, "tape 402 after sweep");
    CHECK_EQ(iox_in(m, 0432), 0010, "lineprinter 432 after sweep");

    /* Addresses next to the devices are not claimed: nothing answers. */
    CHECK(bus_claim(m, 0404) == NULL, "0404 not claimed (tape thumbwheel 0)");
    CHECK(bus_claim(m, 01557) == NULL, "1557 not claimed");
    CHECK(bus_claim(m, 01570) == NULL, "1570 not claimed (floppy thumbwheel 0)");
}

/* ======================================================================= *
 * 2. Write 0 to every address                                             *
 * ======================================================================= */

static void test_write_zero_sweep(void)
{
    machine *m = &g_m;

    printf("test_write_zero_sweep\n");
    machine_init(m, NULL, 0);

    /* 0 is a safe value on every register: no GO bit, no activate, no
     * enable (a 0 data byte to the terminal is a documented no-op). */
    for (int i = 0; i < DEV_COUNT; i++)
    {
        nd_device *d = m->dev[i];
        for (uint32_t a = d->start_address; a <= d->end_address; a++)
        {
            iox_out(m, a, 0);
            bus_tick(m);
        }
    }
    for (int i = 0; i < 256; i++)
        bus_tick(m);

    CHECK_EQ(bus_int_lines(m), 0, "no interrupt line up after writing 0 everywhere");
    expect_ident_sweep_all_zero(m, "after write-0 sweep");
    CHECK_EQ(iox_in(m, 01562) & 0010, 0, "floppy not ready (no device clear was sent)");
    CHECK_EQ(iox_in(m, 0402), 0, "tape 402 still 0");
}

/* ======================================================================= *
 * 3. Interrupts and the IDENT daisy chain                                 *
 * ======================================================================= */

static void test_interrupt_ident_chain(void)
{
    machine *m = &g_m;
    int guard;

    printf("test_interrupt_ident_chain\n");
    machine_init(m, NULL, 0);

    /* Lineprinter: enable the ready interrupt; it is ready -> level 10. */
    iox_out(m, 0433, 0001);
    /* Tape: interrupt enable + RFT preset (403 bits 0 and 3) -> level 12. */
    iox_out(m, 0403, 0011);
    /* Floppy: device clear (presets RFT) + interrupt enable -> level 11. */
    iox_out(m, 01563, 0022);
    bus_tick(m);

    CHECK_EQ(bus_int_lines(m), (1u << 10) | (1u << 11) | (1u << 12),
             "levels 10, 11, 12 up");
    CHECK_EQ(bus_ident(m, 13), 0, "IDENT 13: nobody");
    CHECK_EQ(bus_ident(m, 10), 003, "IDENT 10 -> lineprinter 003");
    CHECK_EQ(bus_ident(m, 11), 021, "IDENT 11 -> floppy 021");
    CHECK_EQ(bus_ident(m, 12), 002, "IDENT 12 -> tape 002");
    bus_tick(m);
    CHECK_EQ(bus_int_lines(m), 0, "every IDENT dropped its line");
    expect_ident_sweep_all_zero(m, "after each device answered once");

    /* IDENT clears the ENABLE bit, not the ready bit (both references). */
    CHECK_EQ(iox_in(m, 0402), 0010, "tape: RFT kept, enable dropped");
    CHECK_EQ(iox_in(m, 0432), 0010, "lineprinter: ready kept, enable dropped");

    /* Two devices on level 11: the floppy is earlier in the chain. Start a
     * 4-word demo DMA read with its interrupt enabled. Writes on ODD
     * offsets (nd_demo_dma.h): +1 addr low, +5 addr high, +3 control,
     * +7 word count with bit 15 = GO. */
    iox_out(m, 01563, 0022);
    iox_out(m, 0501, 01000);
    iox_out(m, 0505, 0);
    iox_out(m, 0503, 0001);
    iox_out(m, 0507, 0100004);
    for (guard = 0; guard < 10000 && (m->demo.base.interrupt_bits & (1u << 11)) == 0u; guard++)
        bus_tick(m);
    CHECK(guard < 10000, "demo DMA finished and raised level 11");

    CHECK_EQ(bus_ident(m, 11), 021, "IDENT 11 #1 -> floppy (first in chain)");
    CHECK_EQ(bus_ident(m, 11), 077, "IDENT 11 #2 -> demo DMA");
    CHECK_EQ(bus_ident(m, 11), 0,   "IDENT 11 #3 -> nobody left");
}

/* ======================================================================= *
 * The microcode's BPUN loader (ETLO1 / INCH / DVACT), as a scripted CPU.  *
 * ======================================================================= */

typedef struct
{
    uint32_t base;          /* device IOX base N                         */
    uint32_t chars;         /* characters read by INCH                   */
    uint32_t activates;     /* DVACT writes sent                         */
    bool     hung;          /* bit 3 never came: the real CPU hangs here */
    uint16_t status_seen;   /* the status word that released the poll    */
} loader;

static void dvact(machine *m, loader *l)
{
    iox_out(m, l->base + 3u, 004005);      /* DVACT :6287 */
    l->activates++;
}

/* INCH :6258 - poll N+2 bit 3, read N, mask with STS, re-activate. */
static int inch(machine *m, loader *l, uint16_t sts)
{
    uint16_t st;
    uint16_t data;
    int guard = 0;

    while (((st = iox_in(m, l->base + 2u)) & 0010u) == 0u)
    {
        if (++guard > 200000)
        {
            l->hung = true;
            return -1;
        }
        bus_tick(m);
    }
    l->status_seen = st;
    data = iox_in(m, l->base);
    l->chars++;
    dvact(m, l);
    return (int)(data & sts);
}

typedef struct
{
    bool     ok;
    uint32_t p;             /* entry: last octal number before a CR      */
    uint32_t r5;            /* octal number being read when '!' came     */
    uint16_t load_addr;
    uint16_t count;
    uint16_t checksum;
    uint16_t sum;
    int      action;
} bpun_result;

static int bin_word(machine *m, loader *l)
{
    int hi = inch(m, l, 0377);
    int lo;
    if (hi < 0)
        return -1;
    lo = inch(m, l, 0377);
    if (lo < 0)
        return -1;
    return (hi << 8) | lo;   /* BIN: first byte is the HIGH byte */
}

static bpun_result run_bpun_loader(machine *m, loader *l)
{
    bpun_result r;
    int c;
    memset(&r, 0, sizeof(r));
    r.action = -1;

    dvact(m, l);                                /* ETLO1 :6132 */

    /* Leader: 7-bit characters; octal digits build R5, CR latches P. */
    for (;;)
    {
        c = inch(m, l, 0177);
        if (c < 0)
            return r;
        if (c >= '0' && c <= '7')
            r.r5 = ((r.r5 << 3) | (uint32_t)(c - '0')) & 0177777u;
        else if (c == 015)
        {
            r.p  = r.r5;
            r.r5 = 0;
        }
        else if (c == '!')
            break;
    }

    if ((c = bin_word(m, l)) < 0) return r;
    r.load_addr = (uint16_t)c;
    if ((c = bin_word(m, l)) < 0) return r;
    r.count = (uint16_t)c;
    for (uint32_t i = 0; i < r.count; i++)
    {
        if ((c = bin_word(m, l)) < 0) return r;
        m->bus.ram[(uint16_t)(r.load_addr + i)] = (uint16_t)c;
        r.sum = (uint16_t)(r.sum + (uint16_t)c);
    }
    if ((c = bin_word(m, l)) < 0) return r;
    r.checksum = (uint16_t)c;
    r.action = inch(m, l, 0377);                /* ASS8: ONE 8-bit byte */
    r.ok = (r.action >= 0) && (r.sum == r.checksum);
    return r;
}

/* ======================================================================= *
 * 4. 400$ papertape load                                                  *
 * ======================================================================= */

/* A tape shaped like INSTRUCTION-B.BPUN: its real leader tail (bit-7 parity
 * set on some characters, masked off by STS 0177), a small body, then the
 * 126 trailing bytes the real file has after its action byte. */
static uint8_t g_tape[512];

static uint32_t build_tape(uint16_t load_addr, const uint16_t *words, uint16_t n)
{
    static const uint8_t LEADER[] = {
        0xB1, 0xB2, '5', '0', '0', 0xB1, 0x8D, '\n',
        '0', '0', '0', '0', '0', '0', 0x8D, '\n',
        0xB1, '6', '0', '6', 0xB1, '6', '!'
    };
    uint32_t p = 0;
    uint16_t sum = 0;

    memcpy(g_tape, LEADER, sizeof(LEADER));
    p = sizeof(LEADER);
    g_tape[p++] = (uint8_t)(load_addr >> 8);
    g_tape[p++] = (uint8_t)load_addr;
    g_tape[p++] = (uint8_t)(n >> 8);
    g_tape[p++] = (uint8_t)n;
    for (uint16_t i = 0; i < n; i++)
    {
        g_tape[p++] = (uint8_t)(words[i] >> 8);
        g_tape[p++] = (uint8_t)words[i];
        sum = (uint16_t)(sum + words[i]);
    }
    g_tape[p++] = (uint8_t)(sum >> 8);
    g_tape[p++] = (uint8_t)sum;
    g_tape[p++] = 0x00;                 /* action byte 0 = start          */
    memset(g_tape + p, 0, 126);         /* trailing bytes, as on the file */
    return p + 126u;
}

static void test_tape_400_load(void)
{
    static const uint16_t BODY[] = { 0170400, 0124001, 0000005, 0177777, 0052525 };
    machine *m = &g_m;
    loader l;
    bpun_result r;
    uint32_t len = build_tape(01000, BODY, 5);

    printf("test_tape_400_load\n");
    machine_init(m, g_tape, len);
    memset(&l, 0, sizeof(l));
    l.base = 0400;

    r = run_bpun_loader(m, &l);

    CHECK(!l.hung, "400$: status bit 3 always came (no hang)");
    CHECK(r.ok, "400$: checksum matched and action byte read");
    CHECK_EQ(r.p, 0, "400$: entry = last octal before CR (000000)");
    CHECK_EQ(r.r5, 0160616, "400$: number open at '!' (the harness's 'C address')");
    CHECK_EQ(r.load_addr, 01000, "400$: load address");
    CHECK_EQ(r.count, 5, "400$: word count");
    CHECK_EQ(r.action, 0, "400$: action byte 0 = start");
    for (int i = 0; i < 5; i++)
        CHECK_EQ(m->bus.ram[01000 + i], BODY[i], "400$: word stored in memory");
    CHECK_EQ(l.activates, l.chars + 1u, "400$: one DVACT ahead of every character");
    CHECK_EQ(l.status_seen, 0011, "400$: the poll is released with status 011 (enable+RFT)");

    /* What the loaded program inherits. DVACT writes 004005, so bit 0 =
     * interrupt enable on the reader; the activate after the action byte
     * fetched one trailing byte. So the reader is ready WITH its interrupt
     * enabled: level 12 is pending when the program starts. That follows
     * from the microcode, and the real INSTRUCTION-B.BPUN has 126 bytes
     * after its action byte, so it happens on the nd-120 gate too. */
    bus_tick(m);
    CHECK_EQ(iox_in(m, 0402), 0011, "after load: tape 402 = enable + RFT");
    CHECK_EQ(bus_int_lines(m), 1u << 12, "after load: only level 12 is up");

    /* The program's IDENT sweep: 10 and 11 nobody, 12 the reader, once. */
    CHECK_EQ(bus_ident(m, 10), 0, "after load: IDENT 10 -> 0");
    CHECK_EQ(bus_ident(m, 11), 0, "after load: IDENT 11 -> 0");
    CHECK_EQ(bus_ident(m, 12), 002, "after load: IDENT 12 -> tape 002");
    CHECK_EQ(bus_ident(m, 13), 0, "after load: IDENT 13 -> 0");
    bus_tick(m);
    CHECK_EQ(bus_int_lines(m), 0, "after IDENT: no line left up");
    expect_ident_sweep_all_zero(m, "second sweep after load");

    /* And it stays down: nothing re-raises it while the program runs. */
    for (int i = 0; i < 10000; i++)
        bus_tick(m);
    CHECK_EQ(bus_int_lines(m), 0, "10000 ticks later: still no line up");
}

/* ======================================================================= *
 * 5. 1560& floppy autoload of the real diskette                           *
 * ======================================================================= */

static void test_floppy_1560_real_diskette(void)
{
    machine *m = &g_m;
    loader l;
    bpun_result r;
    const trace_rec *t;
    uint32_t i;
    int guard;

    printf("test_floppy_1560_real_diskette\n");
    machine_init(m, NULL, 0);
    memcpy(m->flp_store.media, FLOPPY_IMG_HEAD, FLOPPY_IMG_HEAD_BYTES);
    memset(&l, 0, sizeof(l));
    l.base = 01560;

    r = run_bpun_loader(m, &l);

    CHECK(!l.hung, "1560&: status bit 3 always came (no hang)");
    CHECK(r.ok, "1560&: checksum matched and action byte read");
    /* The real diskette (docs/floppy-autoload-microcode-contract.md sec 6):
     * leader "0/2\r\n2!", load address 0, 0100 words, checksum 024176. */
    CHECK_EQ(r.p, 2, "1560&: entry P = 2");
    CHECK_EQ(r.load_addr, 0, "1560&: load address 0");
    CHECK_EQ(r.count, 0100, "1560&: word count 0100");
    CHECK_EQ(r.checksum, 024176, "1560&: checksum 024176");
    CHECK_EQ(r.action, 0, "1560&: action byte 0 = start");
    for (i = 0; i < 0100u; i++)
    {
        /* stream word k = media word k; data words start at stream word 11 */
        uint32_t k = 11u + 2u * i;
        uint16_t want = (uint16_t)(((FLOPPY_IMG_HEAD[2u * k + 1u] & 0377u) << 8) |
                                   (FLOPPY_IMG_HEAD[2u * (k + 1u) + 1u] & 0377u));
        if (m->bus.ram[i] != want)
        {
            CHECK_EQ(m->bus.ram[i], want, "1560&: loaded word matches the diskette");
            break;
        }
    }
    /* Status while serving: 140010 = straps 15+14 and RFT. The microcode
     * tests ONLY bit 3 (INCH :6258, "B,10"), so bit 14 cannot stop it. */
    CHECK_EQ(l.status_seen, 0140010, "1560&: poll released with status 140010");
    /* 142 characters + the one activate after the action byte = 143 words,
     * exactly the "EXIT after 143 words" the nd-120 gate expects. */
    CHECK_EQ(l.chars, 142, "1560&: 142 characters read");
    CHECK_EQ(l.activates, 143, "1560&: 143 activates");
    CHECK(m->flp.boot_active, "1560&: card still in boot mode before the program runs");

    /* The booted program's first command, from the gate log: +5 <- 0,
     * +7 <- 000072, +3 <- 000400 (GO); its command block reads 1024 words
     * from LBA 0, format 3 (1024-byte sectors), into memory 002000. */
    m->bus.ram[072 + 0] = 007400;   /* func 0 read, unit 0, format 3   */
    m->bus.ram[072 + 1] = 0;        /* LBA 0                           */
    m->bus.ram[072 + 2] = 0;        /* memory address bits 16-23       */
    m->bus.ram[072 + 3] = 002000;   /* memory address bits 0-15        */
    m->bus.ram[072 + 4] = 0100000;  /* word-count mode                 */
    m->bus.ram[072 + 5] = 02000;    /* 1024 words                      */
    iox_out(m, 01565, 0);
    iox_out(m, 01567, 072);
    iox_out(m, 01563, 000400);

    t = trace_first(ND_TRACE_FLP_BOOT_EXIT);
    CHECK(t != NULL, "GO: boot mode left");
    if (t != NULL)
    {
        CHECK_EQ(t->a, 143, "GO: EXIT after 143 words");
        CHECK_EQ(t->b, 1024, "GO: EXIT at byte position 1024");
    }
    t = trace_first(ND_TRACE_FLP_GO);
    CHECK(t != NULL && t->a == 072, "GO: command block at 000072");

    CHECK_EQ(iox_in(m, 01562), 0140004, "GO: busy (140004) while the read runs");
    for (guard = 0; guard < 200000 && (iox_in(m, 01562) & 0010u) == 0u; guard++)
        bus_tick(m);
    CHECK(guard < 200000, "GO: read finished");
    CHECK_EQ(iox_in(m, 01562), 0140010, "GO: ready (140010), no error");
    for (i = 0; i < 1024u; i++)
    {
        uint16_t want = (uint16_t)((FLOPPY_IMG_HEAD[2u * i] << 8) | FLOPPY_IMG_HEAD[2u * i + 1u]);
        if (m->bus.ram[02000u + i] != want)
        {
            CHECK_EQ(m->bus.ram[02000u + i], want, "GO: DMA word matches the diskette");
            break;
        }
    }
    CHECK_EQ(bus_int_lines(m), 0, "GO: no interrupt (not enabled)");
}

int main(void)
{
    printf("=== NDDeviceCore scripted-CPU bus tests ===\n");

    test_read_sweep_after_reset();
    test_write_zero_sweep();
    test_interrupt_ident_chain();
    test_tape_400_load();
    test_floppy_1560_real_diskette();

    printf("\n%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", (g_failures == 0) ? "PASS" : "FAIL");
    return (g_failures == 0) ? 0 : 1;
}
