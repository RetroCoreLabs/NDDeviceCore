/**************************************************************************
** ND HDLC DMA CONTROLLER core unit tests                                 **
**                                                                        **
** Drives nd_hdlc.c through its IOX registers, IDENT and the frame seam,  **
** against a fake ND bus (RAM + a NON-BLOCKING per-word DMA master, as in **
** test_smd.c) wrapped in a REAL nd_dma_engine. Every memory access the   **
** card makes is a real asynchronous bus cycle, logged in order.          **
**                                                                        **
** It proves:                                                             **
**   - thumbwheels 1..5: base address, ident code, bad values rejected    **
**   - register round trips: DMA address, DMA command, TX status/control  **
**     (TERR read-only), receiver/transmitter transfer status: bits 8-14  **
**     cleared by the read, bit 15 kept; IOX+4 reads 0                    **
**   - device clear (IOX+11 bit 5) and master clear; DMA DEVICE CLEAR     **
**   - INITIALIZE: the 7 words read in order in one request, checksum     **
**     0102164 written back only when it was 0; DUMP/LOAD REGISTERS       **
**   - modem status change: level 13, flags latched (no repeat)           **
**   - a SINTRAN-style receive ring with a new-list-pointer at the end:   **
**     frames land in the right blocks, keys and byte counts written      **
**     back, a frame spanning two blocks, the b880944 wrap both ways,     **
**     LIST EMPTY stops the receiver and fires once, RECEIVER CONTINUE    **
**     restarts it                                                        **
**   - a transmit list: frames sent in order (one of two blocks), keys    **
**     marked already-transmitted, blocks already transmitted skipped,    **
**     finished + list end, level 12, transmitter enable dropped; host    **
**     refusal retried; TX displacement                                    **
**   - IDENT on 12 and 13 answers only with the card's own bit set        **
**   - separate RX/TX bank latches; bank bits 0 keep the latched bank     **
**   - the four nd100x test_hdlc_displacement.c cases                     **
**   - a bus error stops the job without inventing data                   **
**                                                                        **
** Prints TB_RESULT: PASS/FAIL.                                           **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_hdlc.h"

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
        unsigned long a_ = (unsigned long)(actual);                         \
        unsigned long e_ = (unsigned long)(expected);                       \
        g_checks++;                                                         \
        if (a_ != e_) {                                                     \
            printf("  FAIL: %s - expected %lo, got %lo (octal)  (%s:%d)\n", \
                   (msg), e_, a_, __FILE__, __LINE__);                      \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

/* --- Fake ND bus: RAM + non-blocking per-word DMA master ---------------- */

#define RAM_WORDS   0x80000u   /* 8 banks of 64K words (the SINTRAN K recording uses banks 4 and 5) */
#define DMA_LATENCY 2
#define LOG_MAX     8192

typedef struct
{
    uint32_t addr;
    bool     is_write;
    uint16_t data;
} bus_op;

typedef struct
{
    uint16_t ram[RAM_WORDS];

    bool     pending;
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;

    bool     force_err;
    uint32_t force_err_addr;

    int      irq_calls;

    bus_op   log[LOG_MAX];
    int      nlog;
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

    bool err = (b->force_err && b->addr == b->force_err_addr);
    if (out_err)
        *out_err = err;
    if (err)
        return true;

    if (b->nlog < LOG_MAX)
    {
        b->log[b->nlog].addr = b->addr;
        b->log[b->nlog].is_write = b->is_write;
        b->log[b->nlog].data = b->is_write ? b->wdata
                                           : (b->addr < RAM_WORDS ? b->ram[b->addr] : 0u);
        b->nlog++;
    }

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
    (void)active;
    b->irq_calls++;
}

/* The bus side may come in wherever the disc side does not hold the lock: the
 * hook runs right before and right after every locked piece. */
static int  g_lock_depth;
static void (*g_bus_hook)(void) = NULL;

static uint32_t fk_lock(void *ctx)
{
    (void)ctx;
    if (g_lock_depth == 0 && g_bus_hook != NULL)
    {
        g_lock_depth = 1;
        g_bus_hook();
        g_lock_depth = 0;
    }
    return (uint32_t)g_lock_depth++;
}

static void fk_unlock(void *ctx, uint32_t was)
{
    (void)ctx;
    g_lock_depth = (int)was;
    if (was == 0u && g_bus_hook != NULL)
    {
        g_lock_depth = 1;               /* the bus side itself is never let in twice */
        g_bus_hook();
        g_lock_depth = 0;
    }
}

static const nd_bus_hal FAKE_HAL = {
    .lock      = fk_lock,
    .unlock    = fk_unlock,
    .irq_set   = fk_irq_set,
    .dma_start = fk_dma_start,
    .dma_poll  = fk_dma_poll,
    .dma_busy  = fk_dma_busy,
    .ticks     = NULL,
    .trace     = NULL
};

/* --- Frame sink (the host side of send_frame) ---------------------------- */

#define SINK_FRAMES 16

typedef struct
{
    uint8_t  data[SINK_FRAMES][1100];
    uint16_t len[SINK_FRAMES];
    int      n;
    int      refuse;   /* refuse this many offers first */
} frame_sink;

static bool sink_send(void *ctx, const uint8_t *frame, uint16_t len)
{
    frame_sink *s = (frame_sink *)ctx;
    if (s->refuse > 0)
    {
        s->refuse--;
        return false;
    }
    if (s->n < SINK_FRAMES)
    {
        for (uint16_t i = 0; i < len && i < 1100; i++)
            s->data[s->n][i] = frame[i];
        s->len[s->n] = len;
    }
    s->n++;
    return true;
}

/* --- Rig ------------------------------------------------------------------ */

static fake_bus      g_bus;
static nd_dma_engine g_eng;
static nd_hdlc       g_h;
static frame_sink    g_sink;

static void rig_setup(void)
{
    memset(&g_bus, 0, sizeof(g_bus));
    memset(&g_sink, 0, sizeof(g_sink));
    nd_dma_engine_init(&g_eng, &FAKE_HAL, &g_bus);
    bool ok = nd_hdlc_init(&g_h, 1, &FAKE_HAL, &g_bus, &g_eng, sink_send, &g_sink);
    CHECK(ok, "init thumbwheel 1");
    nd_hdlc_set_carrier(&g_h, true);
}

static void run(int ticks)
{
    nd_device *d = nd_hdlc_device(&g_h);
    for (int i = 0; i < ticks; i++)
    {
        nd_dma_engine_tick(&g_eng);
        (void)d->vt->tick(d);
    }
}

static void iox_w(uint32_t reg, uint16_t v)
{
    nd_device *d = nd_hdlc_device(&g_h);
    d->vt->write(d, d->start_address + reg, v);
}

static uint16_t iox_r(uint32_t reg)
{
    nd_device *d = nd_hdlc_device(&g_h);
    return d->vt->read(d, d->start_address + reg);
}

static uint16_t ident(uint16_t level)
{
    nd_device *d = nd_hdlc_device(&g_h);
    return d->vt->ident(d, level);
}

/* DMA command with a 20-bit address: bank in bits 0-3 of the IOX+17 word. */
static void dma_cmd(uint8_t cmd, uint32_t addr)
{
    iox_w(ND_HDLC_REG_WRITE_DMA_ADDRESS, (uint16_t)(addr & 0xFFFFu));
    iox_w(ND_HDLC_REG_WRITE_DMA_COMMAND, (uint16_t)(((uint16_t)cmd << 8) | ((addr >> 16) & 0x0Fu)));
}

#define PARAM_ADDR 0000100u

static void card_initialize(uint16_t d1, uint16_t d2, uint16_t max_len)
{
    g_bus.ram[PARAM_ADDR + 0] = 0;      /* parameter control */
    g_bus.ram[PARAM_ADDR + 1] = 0;      /* sync/address */
    g_bus.ram[PARAM_ADDR + 2] = 0;      /* character length */
    g_bus.ram[PARAM_ADDR + 3] = d1;
    g_bus.ram[PARAM_ADDR + 4] = d2;
    g_bus.ram[PARAM_ADDR + 5] = max_len;
    g_bus.ram[PARAM_ADDR + 6] = 0;      /* checksum */
    dma_cmd(ND_HDLC_CMD_INITIALIZE, PARAM_ADDR);
    run(200);
}

/* A receive list: n EMPTY entries, buffer i at buf0 + i*step; entry n is a
 * new-list-pointer when nlp, else key 0 (end). */
static void rx_list(uint32_t lp, int n, uint32_t buf0, uint32_t step, bool nlp)
{
    for (int i = 0; i < n; i++)
    {
        uint32_t e = lp + (uint32_t)i * 4u;
        uint32_t b = buf0 + (uint32_t)i * step;
        g_bus.ram[e + 0] = ND_HDLC_KEY_EMPTY_RX;
        g_bus.ram[e + 1] = 0;
        g_bus.ram[e + 2] = (uint16_t)(b >> 16);
        g_bus.ram[e + 3] = (uint16_t)(b & 0xFFFFu);
    }
    g_bus.ram[lp + (uint32_t)n * 4u] = nlp ? ND_HDLC_KEY_NEW_LIST_PTR : 0;
}

static uint8_t mem_byte(uint32_t word_addr, int index)
{
    uint16_t w = g_bus.ram[word_addr + (uint32_t)(index / 2)];
    return (index % 2) == 0 ? (uint8_t)(w >> 8) : (uint8_t)(w & 0xFF);
}

/* Offer a frame and let the receive job run (its delay is 500 ticks). */
static bool offer(const uint8_t *f, uint16_t len)
{
    bool taken = nd_hdlc_receive_frame(&g_h, f, len, false);
    run(1200);
    return taken;
}

/* RTC for DMA receive: enable receiver + receiver DMA + DMA module IE. */
#define RTC_DMA_RX (ND_HDLC_RTC_ENABLE_RECEIVER | ND_HDLC_RTC_ENABLE_RECEIVER_DMA | \
                    ND_HDLC_RTC_DMA_MODULE_IE)
/* TTC for DMA transmit */
#define TTC_DMA_TX (ND_HDLC_TTC_TRANSMITTER_ENABLED | ND_HDLC_TTC_ENABLE_TX_DMA | \
                    ND_HDLC_TTC_DMA_MODULE_IE)

/* ======================================================================== */

static void test_thumbwheels(void)
{
    printf("test_thumbwheels\n");
    static const uint16_t base[5] = {01640, 01660, 01700, 01720, 01740};
    static const uint16_t idc[5] = {0150, 0151, 0152, 0153, 0154};
    static nd_hdlc h;
    for (uint8_t tw = 1; tw <= 5; tw++)
    {
        CHECK(nd_hdlc_init(&h, tw, &FAKE_HAL, &g_bus, &g_eng, NULL, NULL), "init tw");
        CHECK_EQ(h.base.start_address, base[tw - 1], "base address");
        CHECK_EQ(h.base.end_address, base[tw - 1] + 017u, "end address = base + 17");
        CHECK_EQ(h.base.ident_code, idc[tw - 1], "ident code");
        CHECK_EQ(h.base.int_level, 12, "default level 12");
    }
    CHECK(!nd_hdlc_init(&h, 0, &FAKE_HAL, &g_bus, &g_eng, NULL, NULL), "tw 0 rejected");
    CHECK(!nd_hdlc_init(&h, 6, &FAKE_HAL, &g_bus, &g_eng, NULL, NULL), "tw 6 rejected");
    CHECK(!nd_hdlc_init(&h, 1, &FAKE_HAL, &g_bus, NULL, NULL, NULL), "no DMA engine rejected");
}

static void test_register_round_trips(void)
{
    printf("test_register_round_trips\n");
    rig_setup();

    iox_w(ND_HDLC_REG_WRITE_DMA_ADDRESS, 0123456);
    CHECK_EQ(iox_r(ND_HDLC_REG_READ_DMA_ADDRESS), 0123456, "DMA address read back");

    /* A command shows in IOX+16 while it runs and is cleared when done. */
    g_bus.ram[PARAM_ADDR + 6] = 1;
    dma_cmd(ND_HDLC_CMD_INITIALIZE, PARAM_ADDR);
    CHECK_EQ(iox_r(ND_HDLC_REG_READ_DMA_COMMAND), 0400, "INITIALIZE shown in IOX+16 while running");
    run(100);
    CHECK_EQ(iox_r(ND_HDLC_REG_READ_DMA_COMMAND), 0, "command cleared when done");

    /* TX status/control: TERR (bit 7) is read-only */
    iox_w(ND_HDLC_REG_TX_CONTROL, 0201);
    CHECK_EQ(iox_r(ND_HDLC_REG_TX_STATUS), 0001, "TX control: bit 7 (TERR) not writable");

    /* IOX+4 reads 0 */
    CHECK_EQ(iox_r(ND_HDLC_REG_CHAR_LENGTH), 0, "IOX+4 reads 0");

    /* Transfer status: bits 8-14 cleared by the read, bit 15 kept */
    g_h.rrts = 0177400;
    CHECK_EQ(iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS) & 0177400u, 0177400, "RRTS first read");
    CHECK_EQ(iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS) & 0177400u, 0100000,
             "RRTS second read: only bit 15 (overrun) kept");
    /* nd100x clears the DMA module request bit BEFORE it takes the value, so a
     * read never shows bit 4 (same for IOX+10). */
    g_h.rtts = 0177400 | ND_HDLC_RTTS_DMA_REQUEST;
    CHECK_EQ(iox_r(ND_HDLC_REG_TX_TRANSFER_STATUS) & 0177420u, 0177400,
             "RTTS first read: bits 8-15, DMA request already cleared");
    CHECK_EQ(iox_r(ND_HDLC_REG_TX_TRANSFER_STATUS) & 0177420u, 0100000,
             "RTTS second read: bit 15 kept, 8-14 cleared");

    /* Modem flags latched in on the read: carrier up gives SD + DSR */
    CHECK_EQ(iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS) &
                 (ND_HDLC_RRTS_SIGNAL_DETECTOR | ND_HDLC_RRTS_DATA_SET_READY),
             ND_HDLC_RRTS_SIGNAL_DETECTOR | ND_HDLC_RRTS_DATA_SET_READY, "SD+DSR latched");

    /* Parameter control / sync address reach the chip: DUMP DATA MODULE */
    iox_w(ND_HDLC_REG_PARAMETER_CONTROL, 0042);
    iox_w(ND_HDLC_REG_SYNC_ADDRESS, 0125);
    dma_cmd(ND_HDLC_CMD_DUMP_DATA_MODULE, 02000);
    run(100);
    CHECK_EQ(g_bus.ram[02000], 0042, "dump: parameter control");
    CHECK_EQ(g_bus.ram[02001], 0125, "dump: sync/address");
    CHECK_EQ(g_bus.ram[02004], 0001, "dump: TX status");
}

static void test_clears(void)
{
    printf("test_clears\n");
    rig_setup();

    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
    iox_w(ND_HDLC_REG_WRITE_DMA_ADDRESS, 0777);
    g_h.rrts |= ND_HDLC_RRTS_BLOCK_END;

    /* Device clear: IOX+11 bit 5 resets the card and enters maintenance mode */
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, ND_HDLC_RTC_DEVICE_CLEAR_MAINT);
    CHECK_EQ(g_h.ttc, 0, "device clear: TTC zero");
    CHECK_EQ(g_h.dma_address, 0, "device clear: DMA address zero");
    CHECK_EQ(g_h.rtc & ND_HDLC_RTC_DEVICE_CLEAR_MAINT, 0, "device clear bit not kept");
    CHECK(g_h.maintenance_mode, "maintenance mode on");
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, 0);
    CHECK(!g_h.maintenance_mode, "IOX+11 = 0 leaves maintenance mode");

    /* Master clear (vt reset) */
    iox_w(ND_HDLC_REG_WRITE_DMA_ADDRESS, 0777);
    nd_hdlc_device(&g_h)->vt->reset(nd_hdlc_device(&g_h));
    CHECK_EQ(g_h.dma_address, 0, "master clear: DMA address zero");
    CHECK_EQ(g_h.rx_modem_mask, 0340, "master clear: rx modem mask SD/DSR/RI");
    CHECK_EQ(g_h.tx_modem_mask, 0100, "master clear: tx modem mask RFS");

    /* INITIALIZE: 7 words in order, checksum written back when 0 */
    g_bus.nlog = 0;
    card_initialize(1, 0, 0400);
    CHECK_EQ(g_bus.nlog, 8, "INITIALIZE: 7 reads + 1 write");
    for (int i = 0; i < 7; i++)
    {
        CHECK(!g_bus.log[i].is_write, "INITIALIZE read");
        CHECK_EQ(g_bus.log[i].addr, PARAM_ADDR + (uint32_t)i, "INITIALIZE read order");
    }
    CHECK(g_bus.log[7].is_write, "checksum write");
    CHECK_EQ(g_bus.ram[PARAM_ADDR + 6], 0102164, "checksum 0102164 written back");
    CHECK(g_h.dma_enabled, "DMA module enabled after INITIALIZE");
    CHECK_EQ(g_h.dma_registers[5], 1, "dma reg 5 = displacement 1");
    CHECK_EQ(g_h.dma_registers[7], 0400, "dma reg 7 = max rec block length");

    g_bus.nlog = 0;
    card_initialize(1, 0, 0400);
    g_bus.ram[PARAM_ADDR + 6] = 7;
    g_bus.nlog = 0;
    dma_cmd(ND_HDLC_CMD_INITIALIZE, PARAM_ADDR);
    run(100);
    CHECK_EQ(g_bus.nlog, 7, "INITIALIZE with non-zero checksum: no write");

    /* DUMP REGISTERS: first 5, 3 registers */
    g_bus.ram[03000] = 5;
    g_bus.ram[03001] = 3;
    dma_cmd(ND_HDLC_CMD_DUMP_REGISTERS, 03000);
    run(100);
    CHECK_EQ(g_bus.ram[03002], 1, "dump reg 5");
    CHECK_EQ(g_bus.ram[03004], 0400, "dump reg 7");
    /* both zero: the 16 bit-slice registers 0..15 */
    g_bus.ram[03100] = 0;
    g_bus.ram[03101] = 0;
    dma_cmd(ND_HDLC_CMD_DUMP_REGISTERS, 03100);
    run(200);
    CHECK_EQ(g_bus.ram[03102 + 15], 15, "bit-slice dump");
    /* LOAD REGISTERS, clipped at register 255 */
    g_bus.ram[03200] = 0376;
    g_bus.ram[03201] = 4;
    g_bus.ram[03202] = 01111;
    g_bus.ram[03203] = 02222;
    g_bus.ram[03204] = 03333;
    g_bus.nlog = 0;
    dma_cmd(ND_HDLC_CMD_LOAD_REGISTERS, 03200);
    run(100);
    CHECK_EQ(g_h.dma_registers[0376], 01111, "load reg 376");
    CHECK_EQ(g_h.dma_registers[0377], 02222, "load reg 377");
    CHECK_EQ(g_bus.nlog, 4, "load: 2 header + 2 registers (first+i < 256 only)");

    /* DMA DEVICE CLEAR: lists and frames gone, DMA module off */
    rx_list(010000, 2, 020000, 0400, false);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, 010000);
    run(200);
    static const uint8_t f[2] = {1, 2};
    CHECK(nd_hdlc_receive_frame(&g_h, f, 2, false), "frame queued");
    dma_cmd(ND_HDLC_CMD_DEVICE_CLEAR, 0);
    CHECK_EQ(iox_r(ND_HDLC_REG_READ_DMA_COMMAND), 0, "DMA DEVICE CLEAR: the registers at once");
    run(1);     /* the lists: the disc side's */
    CHECK_EQ(g_h.rx_q_count, 0, "DMA DEVICE CLEAR drops the frames waiting");
    CHECK_EQ(g_h.rx_list_pointer, 0, "DMA DEVICE CLEAR: list pointer 0");
    CHECK(!g_h.dma_enabled, "DMA DEVICE CLEAR: DMA module off");
}

static void test_modem_change(void)
{
    printf("test_modem_change\n");
    rig_setup();
    (void)iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS); /* latch SD/DSR */
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, ND_HDLC_RTC_MODEM_CHANGE_IE);
    CHECK_EQ(g_h.irq13_modem, 0, "no change, no interrupt");
    /* carrier down drops DSR, then SD (nd100x modem_set_carrier_present calls
     * both handlers): each is a change, so two level 13 modem interrupts */
    nd_hdlc_set_carrier(&g_h, false);
    CHECK_EQ(g_h.irq13_modem, 2, "carrier down: DSR change + SD change");
    CHECK(g_h.base.interrupt_bits & (1u << 13), "level 13 raised");
    /* flags were latched: writing IOX+11 again does not fire again */
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, ND_HDLC_RTC_MODEM_CHANGE_IE);
    CHECK_EQ(g_h.irq13_modem, 2, "latched: no repeat on the next IOX+11 write");
}

/* A SINTRAN-style receive ring of 4 blocks + new-list-pointer. */
/* With a clock the time between two received frames is a time, however seldom or
 * often tick() is called. */
static uint64_t g_clock;
static uint64_t fk_ticks(void *ctx) { (void)ctx; return g_clock; }

static void test_receive_delay_by_the_clock(void)
{
    static nd_bus_hal    hal;
    static const uint8_t f[3] = {1, 2, 3};
    const uint32_t LP = 010000;

    printf("test_receive_delay_by_the_clock\n");
    hal = FAKE_HAL;
    hal.ticks = fk_ticks;
    g_clock = 7000000u;
    rig_setup();
    g_h.base.hal = &hal;
    CHECK(!nd_hdlc_has_work(&g_h), "nothing to do");
    card_initialize(0, 0, 16);
    rx_list(LP, 4, 020000, 0400, true);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX | ND_HDLC_RTC_FRAME_END_IE);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, LP);
    CHECK(nd_hdlc_has_work(&g_h), "a command waits");
    run(200);
    CHECK(!nd_hdlc_has_work(&g_h), "done");
    g_clock += 5000u;
    CHECK(nd_hdlc_receive_frame(&g_h, f, 3, false) && nd_hdlc_receive_frame(&g_h, f, 3, false),
          "two frames taken");
    run(3000);
    CHECK_EQ(g_h.frames_rx, 1, "no time gone: only the first is in memory");
    g_clock += 499u;
    run(100);
    CHECK_EQ(g_h.frames_rx, 1, "one tick too early");
    g_clock += 1u;
    run(100);
    CHECK_EQ(g_h.frames_rx, 2, "the second");
}

static void test_receive_ring(void)
{
    printf("test_receive_ring\n");
    rig_setup();
    const uint32_t LP = 010000, BUF = 020000, STEP = 0400;
    card_initialize(0, 0, 16);
    rx_list(LP, 4, BUF, STEP, true);

    static const uint8_t refused[2] = {9, 9};
    CHECK(!nd_hdlc_receive_frame(&g_h, refused, 2, false), "receiver not started: refused");
    CHECK_EQ(nd_hdlc_rx_credit(&g_h), 0, "no credit before RECEIVER START");

    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX | ND_HDLC_RTC_FRAME_END_IE);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, LP);
    run(200);
    CHECK(g_h.rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE, "receiver active");
    CHECK_EQ(nd_hdlc_rx_credit(&g_h), ND_HDLC_RX_QUEUE_FRAMES, "credit = free slots");

    /* Frame 1: 20 bytes, max 16 per block: blocks 0 and 1 */
    uint8_t f1[20];
    for (int i = 0; i < 20; i++)
        f1[i] = (uint8_t)(0100 + i);
    CHECK(offer(f1, 20), "frame 1 taken");
    CHECK_EQ(g_bus.ram[LP + 0], 01401, "block 0 key: full, RSOM only (frame goes on)");
    CHECK_EQ(g_bus.ram[LP + 1], 16, "block 0 byte count 16");
    CHECK_EQ(g_bus.ram[LP + 4], 01403, "block 1 key: full, RSOM+REOM");
    CHECK_EQ(g_bus.ram[LP + 5], 4, "block 1 byte count 4");
    CHECK_EQ(mem_byte(BUF, 0), 0100, "block 0 byte 0");
    CHECK_EQ(mem_byte(BUF, 15), 0117, "block 0 byte 15");
    CHECK_EQ(mem_byte(BUF + STEP, 0), 0120, "block 1 byte 0");
    CHECK_EQ(mem_byte(BUF + STEP, 3), 0123, "block 1 byte 3");
    CHECK_EQ(g_h.frames_rx, 1, "frames_rx 1");
    CHECK(g_h.rrts & ND_HDLC_RRTS_DMA_REQUEST, "DMA request");
    uint16_t s = iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS);
    CHECK(s & ND_HDLC_RRTS_FRAME_END, "frame end");
    CHECK(!(s & ND_HDLC_RRTS_LIST_EMPTY), "no list empty");
    CHECK(g_h.base.interrupt_bits & (1u << 13), "level 13");
    CHECK_EQ(ident(13), 0150, "IDENT 13 answers");

    /* Frames 2 and 3: blocks 2 and 3 (block 3 is the last before the NLP) */
    static const uint8_t f2[3] = {1, 2, 3};
    static const uint8_t f3[2] = {4, 5};
    CHECK(offer(f2, 3), "frame 2 taken");
    CHECK_EQ(g_bus.ram[LP + 8], 01403, "block 2 key");
    CHECK_EQ(g_bus.ram[LP + 9], 3, "block 2 byte count");
    (void)iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS);

    /* b880944: SINTRAN has freed block 0; frame 3 fills block 3, and the
     * "is the next block empty" check must follow the NLP to block 0. */
    g_bus.ram[LP + 0] = ND_HDLC_KEY_EMPTY_RX;
    CHECK(offer(f3, 2), "frame 3 taken");
    CHECK_EQ(g_bus.ram[LP + 12], 01403, "block 3 key");
    s = iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS);
    CHECK(!(s & ND_HDLC_RRTS_LIST_EMPTY), "wrap: next-block check follows the NLP (b880944)");
    CHECK(g_h.rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE, "receiver still active after the wrap");

    /* Frame 4 lands in block 0 again */
    static const uint8_t f4[2] = {6, 7};
    CHECK(offer(f4, 2), "frame 4 taken");
    CHECK_EQ(g_bus.ram[LP + 0], 01403, "frame 4 in block 0 after the wrap");
    CHECK_EQ(mem_byte(BUF, 0), 6, "frame 4 data in block 0");
    (void)iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS);

    /* Block 1 is still full: frame 4 already reported list empty and the receiver stopped */
    CHECK(!(g_h.rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE), "LIST EMPTY stopped the receiver");
    uint32_t irq_before = g_h.irq13_dma;
    CHECK(!nd_hdlc_receive_frame(&g_h, f4, 2, false), "stopped receiver refuses frames");
    run(3000);
    CHECK_EQ(g_h.irq13_dma, irq_before, "LIST EMPTY fired once: nothing more while stopped");

    /* RECEIVER CONTINUE with fresh blocks restarts it */
    rx_list(LP, 4, BUF, STEP, true);
    dma_cmd(ND_HDLC_CMD_RECEIVER_CONTINUE, LP);
    run(200);
    CHECK(g_h.rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE, "RECEIVER CONTINUE: active again");
    CHECK(!(g_h.rrts & ND_HDLC_RRTS_LIST_EMPTY), "RECEIVER CONTINUE clears list empty");
    CHECK(offer(f2, 3), "frame accepted after CONTINUE");
    CHECK_EQ(g_bus.ram[LP + 0], 01403, "frame after CONTINUE in block 0");

    /* An FCS-bad frame is counted and not stored (nd100x passes over one block) */
    uint32_t errs = g_h.frames_rx_errors;
    CHECK(nd_hdlc_receive_frame(&g_h, f2, 3, true), "bad frame taken");
    run(1200);
    CHECK_EQ(g_h.frames_rx_errors, errs + 1, "FCS error counted");
    CHECK_EQ(g_bus.ram[LP + 4], ND_HDLC_KEY_EMPTY_RX, "bad frame not stored in block 1");
    CHECK(offer(f3, 2), "next frame");
    CHECK_EQ(g_bus.ram[LP + 8], 01403, "next frame in block 2: block 1 passed over (nd100x)");
}

/* nd100x c78b0c1: a frame already queued when the list ran out stays queued
 * and re-reports list empty on each receive pass (every ~500 ticks). */
static void test_list_empty_queued_frame(void)
{
    printf("test_list_empty_queued_frame\n");
    rig_setup();
    const uint32_t LP = 010000;
    card_initialize(0, 0, 16);
    rx_list(LP, 1, 020000, 0400, false);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, LP);
    run(200);
    static const uint8_t a[2] = {1, 2};
    CHECK(nd_hdlc_receive_frame(&g_h, a, 2, false), "frame a taken");
    CHECK(nd_hdlc_receive_frame(&g_h, a, 2, false), "frame b taken");
    run(600);
    CHECK_EQ(g_h.frames_rx, 1, "frame a stored");
    CHECK(!(g_h.rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE), "list end: receiver stopped");
    CHECK_EQ(g_h.rx_q_count, 1, "frame b still waiting");
    uint32_t n = g_h.irq13_dma;
    run(1100);
    CHECK(g_h.irq13_dma > n, "queued frame re-reports list empty (nd100x behaviour)");
    CHECK_EQ(g_h.rx_q_count, 1, "frame b still waiting, not lost");
}

static void put_tx_entry(uint32_t e, uint16_t key, uint16_t bc, uint32_t buf)
{
    g_bus.ram[e + 0] = key;
    g_bus.ram[e + 1] = bc;
    g_bus.ram[e + 2] = (uint16_t)(buf >> 16);
    g_bus.ram[e + 3] = (uint16_t)(buf & 0xFFFFu);
}

static void test_transmit_list(void)
{
    printf("test_transmit_list\n");
    rig_setup();
    const uint32_t LP = 040000, BUF = 050000;
    card_initialize(0, 0, 16);

    /* entry 0: already transmitted (skipped); entry 1: frame A (one block);
     * entries 2-3: frame B in two blocks; entry 4: end of list */
    put_tx_entry(LP + 0, ND_HDLC_KEY_TRANSMITTED | 3, 2, BUF + 0300);
    put_tx_entry(LP + 4, ND_HDLC_KEY_TO_TRANSMIT | 3 | 040, 3, BUF);
    put_tx_entry(LP + 8, ND_HDLC_KEY_TO_TRANSMIT | 1, 4, BUF + 0100);
    put_tx_entry(LP + 12, ND_HDLC_KEY_TO_TRANSMIT | 2, 1, BUF + 0200);
    g_bus.ram[LP + 16] = 0;
    g_bus.ram[BUF + 0] = 0x0103;     /* A: 01 03 05 */
    g_bus.ram[BUF + 1] = 0x0500;
    g_bus.ram[BUF + 0100] = 0x1112;  /* B part 1: 11 12 13 14 */
    g_bus.ram[BUF + 0101] = 0x1314;
    g_bus.ram[BUF + 0200] = 0x1500;  /* B part 2: 15 */

    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
    g_sink.refuse = 3;
    g_bus.nlog = 0;
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, LP);
    run(500);

    CHECK_EQ(g_sink.n, 2, "two frames sent");
    CHECK_EQ(g_sink.len[0], 3, "frame A length");
    CHECK(g_sink.data[0][0] == 0x01 && g_sink.data[0][1] == 0x03 && g_sink.data[0][2] == 0x05,
          "frame A bytes");
    CHECK_EQ(g_sink.len[1], 5, "frame B length (two blocks)");
    CHECK(g_sink.data[1][0] == 0x11 && g_sink.data[1][3] == 0x14 && g_sink.data[1][4] == 0x15,
          "frame B bytes in order");
    CHECK_EQ(g_h.tx_host_refusals, 3, "host refused 3 times, retried");
    CHECK_EQ(g_bus.ram[LP + 4], ND_HDLC_KEY_TRANSMITTED | 3 | 040, "A key marked, cost kept");
    CHECK_EQ(g_bus.ram[LP + 8], ND_HDLC_KEY_TRANSMITTED | 1, "B1 key marked");
    CHECK_EQ(g_bus.ram[LP + 12], ND_HDLC_KEY_TRANSMITTED | 2, "B2 key marked");
    CHECK_EQ(g_h.tx_already_sent, 1, "already-transmitted entry skipped");
    uint16_t s = iox_r(ND_HDLC_REG_TX_TRANSFER_STATUS);
    CHECK(s & ND_HDLC_RTTS_TRANSMISSION_FINISHED, "transmission finished");
    CHECK(s & ND_HDLC_RTTS_LIST_END, "list end");
    CHECK(g_h.base.interrupt_bits & (1u << 12), "level 12");
    CHECK(!(g_h.ttc & ND_HDLC_TTC_TRANSMITTER_ENABLED), "transmitter enable dropped");
    CHECK_EQ(g_h.frames_tx, 2, "frames_tx");

    /* each data word read exactly once */
    int reads_buf0 = 0;
    for (int i = 0; i < g_bus.nlog; i++)
        if (!g_bus.log[i].is_write && g_bus.log[i].addr == BUF + 0100)
            reads_buf0++;
    CHECK_EQ(reads_buf0, 1, "data word read once");

    /* TX displacement: d1 for a block with RSOM */
    rig_setup();
    card_initialize(1, 0, 16);
    put_tx_entry(LP, ND_HDLC_KEY_TO_TRANSMIT | 3, 2, BUF);
    g_bus.ram[LP + 4] = 0;
    g_bus.ram[BUF] = 0xAA21;
    g_bus.ram[BUF + 1] = 0x2200;
    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, LP);
    run(300);
    CHECK_EQ(g_sink.n, 1, "displaced frame sent");
    CHECK(g_sink.len[0] == 2 && g_sink.data[0][0] == 0x21 && g_sink.data[0][1] == 0x22,
          "TX displacement 1 skips the first byte");

    /* carrier down: the frame is lost, as nd100x's modem drops it */
    rig_setup();
    card_initialize(0, 0, 16);
    nd_hdlc_set_carrier(&g_h, false);
    put_tx_entry(LP, ND_HDLC_KEY_TO_TRANSMIT | 3, 2, BUF);
    g_bus.ram[LP + 4] = 0;
    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, LP);
    run(300);
    CHECK_EQ(g_sink.n, 0, "carrier down: nothing reaches the host");
    CHECK_EQ(g_h.tx_frames_no_carrier, 1, "counted as lost");
    CHECK_EQ(g_bus.ram[LP], ND_HDLC_KEY_TRANSMITTED | 3, "still marked transmitted");
}

static void test_ident(void)
{
    printf("test_ident\n");
    rig_setup();
    CHECK_EQ(ident(12), 0, "IDENT 12 with no bit: 0");
    CHECK_EQ(ident(13), 0, "IDENT 13 with no bit: 0");

    /* level 12 only (transmit list end) */
    card_initialize(0, 0, 16);
    g_bus.ram[040000] = 0;
    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX | ND_HDLC_TTC_MODEM_CHANGE_IE);
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, 040000);
    run(100);
    CHECK(g_h.base.interrupt_bits & (1u << 12), "level 12 set");
    CHECK_EQ(ident(13), 0, "IDENT 13: not ours (the RTC's), 0");
    CHECK(g_h.base.interrupt_bits & (1u << 12), "level 12 left alone by IDENT 13");
    CHECK_EQ(ident(12), 0150, "IDENT 12 answers 0150");
    CHECK(!(g_h.base.interrupt_bits & (1u << 12)), "level 12 cleared");
    CHECK_EQ(g_h.ttc & 0223u, 0, "IDENT 12 clears TTC bits 0,1,4,7");
    CHECK_EQ(ident(12), 0, "second IDENT 12: 0");

    /* level 13 only */
    rx_list(010000, 1, 020000, 0400, false);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX | ND_HDLC_RTC_MODEM_CHANGE_IE);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, 010000);
    run(200);
    static const uint8_t f[2] = {1, 2};
    CHECK(offer(f, 2), "frame");
    CHECK(g_h.base.interrupt_bits & (1u << 13), "level 13 set");
    CHECK_EQ(ident(12), 0, "IDENT 12 with only 13 set: 0");
    CHECK_EQ(ident(13), 0150, "IDENT 13 answers 0150");
    CHECK_EQ(g_h.rtc & 0223u, 0, "IDENT 13 clears RTC bits 0,1,4,7");
    CHECK_EQ(g_h.ident_count13, 1, "ident count 13");
}

static void test_bank_latches(void)
{
    printf("test_bank_latches\n");
    rig_setup();
    card_initialize(0, 0, 16);

    /* transmit list in bank 2 */
    g_bus.ram[0x20000u + 040000u] = 0;
    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, 0x20000u + 040000u);
    run(100);
    CHECK_EQ(g_h.tx_bank_bits, 2, "TX bank latched 2");

    /* RECEIVER START with bank 0: must NOT reuse the transmitter's bank 2 */
    rx_list(010000, 2, 020000, 0400, false);
    g_bus.nlog = 0;
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, 010000);
    run(100);
    CHECK(g_bus.nlog > 0, "receive list read");
    CHECK_EQ(g_bus.log[0].addr, 010000, "receive list read from bank 0, not bank 2");
    CHECK(g_h.rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE, "receiver active from the bank 0 list");

    /* TRANSMITTER START with bank bits 0 keeps the latched bank 2 */
    g_bus.nlog = 0;
    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, 040000);
    run(100);
    CHECK_EQ(g_bus.log[0].addr, 0x20000u + 040000u, "TX bank 0 bits: latched bank 2 kept");

    /* RECEIVER START bank 3, then RECEIVER CONTINUE bank 0: bank 3 kept */
    rx_list(0x30000u + 010000u, 2, 0x30000u + 020000u, 0400, false);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, 0x30000u + 010000u);
    run(100);
    g_bus.nlog = 0;
    dma_cmd(ND_HDLC_CMD_RECEIVER_CONTINUE, 010000);
    run(100);
    CHECK_EQ(g_bus.log[0].addr, 0x30000u + 010000u, "RX CONTINUE bank 0 bits: bank 3 kept");
    CHECK_EQ(g_h.rx_bank_bits, 3, "RX bank 3");
    CHECK_EQ(g_h.tx_bank_bits, 2, "TX bank still 2");
}

/* --- nd100x test_hdlc_displacement.c, through the card --------------------- *
 * List at 0x100, buffers at 0x1000 + n*0x100, 8 buffers, Displacement1 = 1,
 * Displacement2 = 0 (the COSMOS X.25 link). */
#define D_LP   0x0100u
#define D_BUF  0x1000u
#define D_N    8

static void disp_setup(uint16_t max_len, bool nlp)
{
    rig_setup();
    card_initialize(1, 0, max_len);
    rx_list(D_LP, D_N, D_BUF, 0x100, nlp);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, D_LP);
    run(200);
}

static uint8_t dbuf_byte(int n, int index)
{
    return mem_byte(D_BUF + (uint32_t)n * 0x100u, index);
}

static uint16_t dbyte_count(int n)
{
    return g_bus.ram[D_LP + (uint32_t)n * 4u + 1u];
}

static void test_every_frame_start_gets_displacement1(void)
{
    printf("test_every_frame_start_gets_displacement1\n");
    disp_setup(0x100, false);
    static const uint8_t ua[] = {0x01, 0x73};
    static const uint8_t rr[] = {0x03, 0x01};
    offer(ua, 2);
    offer(rr, 2);
    CHECK_EQ(dbuf_byte(0, 1), 0x01, "buffer 0 address byte after one free byte");
    CHECK_EQ(dbuf_byte(0, 2), 0x73, "buffer 0 control byte");
    CHECK_EQ(dbyte_count(0), 2, "buffer 0 byte count: the 2 frame bytes, not the free byte");
    CHECK_EQ(dbuf_byte(1, 1), 0x03, "buffer 1 starts a frame too: one free byte");
    CHECK_EQ(dbuf_byte(1, 2), 0x01, "buffer 1 control byte");
    CHECK_EQ(dbyte_count(1), 2, "buffer 1 byte count");
}

static void test_continuation_block_gets_displacement2(void)
{
    printf("test_continuation_block_gets_displacement2\n");
    /* max 4 (includes the displacement): the first block takes 3 bytes */
    disp_setup(4, false);
    static const uint8_t frame[] = {0x03, 0x00, 0x10, 0x00, 0xFB};
    static const uint8_t ua[] = {0x01, 0x73};
    offer(frame, 5);
    CHECK_EQ(dbuf_byte(0, 1), 0x03, "first block: one free byte");
    CHECK_EQ(dbuf_byte(0, 3), 0x10, "first block last byte");
    CHECK_EQ(dbyte_count(0), 3, "3 bytes received, the free byte not counted");
    CHECK_EQ(dbuf_byte(1, 0), 0x00, "continuation: data from byte 0");
    CHECK_EQ(dbuf_byte(1, 1), 0xFB, "continuation second byte");
    CHECK_EQ(dbyte_count(1), 2, "continuation byte count");
    offer(ua, 2);
    CHECK_EQ(dbuf_byte(2, 1), 0x01, "next frame start: one free byte");
    CHECK_EQ(dbuf_byte(2, 2), 0x73, "next frame control byte");
}

/* The nd100x case continues one frame across a RECEIVER CONTINUE at the
 * list level. Through the card a frame is never split by an IOX, so the same
 * rule is shown the way the card meets it: a block fills in the middle of a
 * frame, the list runs out, RECEIVER CONTINUE gives a new list - and the next
 * block still gets Displacement 2, because CONTINUE does not reset the
 * frame-start flag. */
static void test_receiver_continue_mid_frame_keeps_displacement2(void)
{
    printf("test_receiver_continue_mid_frame_keeps_displacement2\n");
    rig_setup();
    card_initialize(1, 0, 4);
    rx_list(D_LP, 1, D_BUF, 0x100, false);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, D_LP);
    run(200);
    static const uint8_t frame[] = {0x03, 0x00, 0x10, 0x00, 0xFB};
    offer(frame, 5);
    CHECK_EQ(g_bus.ram[D_LP], 01401, "block filled mid-frame (RSOM only)");
    CHECK(g_h.rrts & ND_HDLC_RRTS_LIST_EMPTY, "list ran out");

    /* RECEIVER CONTINUE: only a new list pointer, no frame-start reset. */
    rx_list(D_LP + 8, 2, D_BUF + 0x200, 0x100, false);
    dma_cmd(ND_HDLC_CMD_RECEIVER_CONTINUE, D_LP + 8);
    run(200);
    static const uint8_t part2[] = {0x00, 0xFB};
    offer(part2, 2);
    CHECK_EQ(dbuf_byte(2, 0), 0x00, "block after CONTINUE: data from byte 0");
    CHECK_EQ(dbuf_byte(2, 1), 0xFB, "second byte");
    CHECK_EQ(dbyte_count(2), 2, "byte count");
}

/* The last entry of SINTRAN's receive ring is a new-list-pointer back to the
 * start (SINTRAN-HDLC.TXT 104666). The after-frame "is the next block empty?"
 * check must follow it to block 0, as the load of the next block does. */
static void test_next_block_check_follows_new_list_pointer(void)
{
    printf("test_next_block_check_follows_new_list_pointer\n");
    disp_setup(0x100, true);
    static const uint8_t f[] = {0x01, 0x73};
    for (int i = 0; i < D_N - 1; i++)
        offer(f, 2);
    CHECK_EQ(g_bus.ram[D_LP + 6u * 4u], 01403, "blocks 0-6 filled");
    g_bus.ram[D_LP] = ND_HDLC_KEY_EMPTY_RX; /* SINTRAN freed block 0 */
    (void)iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS);
    offer(f, 2);
    CHECK_EQ(g_bus.ram[D_LP + 7u * 4u], 01403, "last block filled");
    CHECK(!(iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS) & ND_HDLC_RRTS_LIST_EMPTY),
          "last block: block 0 is empty, so the next block is free");

    /* again, with block 0 still full */
    disp_setup(0x100, true);
    for (int i = 0; i < D_N - 1; i++)
        offer(f, 2);
    (void)iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS);
    offer(f, 2);
    CHECK(iox_r(ND_HDLC_REG_RX_TRANSFER_STATUS) & ND_HDLC_RRTS_LIST_EMPTY,
          "last block: block 0 still full, so the list is empty");
}

static void test_bus_error(void)
{
    printf("test_bus_error\n");
    rig_setup();
    g_bus.force_err = true;
    g_bus.force_err_addr = PARAM_ADDR + 3;
    dma_cmd(ND_HDLC_CMD_INITIALIZE, PARAM_ADDR);
    run(100);
    CHECK_EQ(g_h.bus_errors, 1, "bus error counted");
    CHECK(g_h.dma_fault, "fault flag set");
    CHECK(!g_h.dma_enabled, "INITIALIZE did not complete on made-up data");
    CHECK(nd_hdlc_idle(&g_h), "card idle again");
    CHECK_EQ(iox_r(ND_HDLC_REG_READ_DMA_COMMAND), 0, "command cleared");
}

/* ======================================================================== *
 * IOX-level checks taken over from nd100x tests/test_hdlc_iox.c: the chip  *
 * signals the DMA path uses (receive status available, transmit buffer     *
 * empty, transmitter active, underrun, receiver active), the stored mode / *
 * sync / length / transmitter control, and the recorded SINTRAN K order.   *
 * The rules are in the nd100x HDLC doc com5025-removal.md; this repository *
 * keeps its own copy of the points that matter in docs/hdlc-signals.md.    *
 * ======================================================================== */

#define BANK(n) ((uint32_t)(n) << 16)
#define R_RXDATA ND_HDLC_REG_RX_DATA
#define R_RXST   ND_HDLC_REG_RX_STATUS
#define R_TXST   ND_HDLC_REG_TX_STATUS
#define R_RRTS   ND_HDLC_REG_RX_TRANSFER_STATUS
#define R_RTTS   ND_HDLC_REG_TX_TRANSFER_STATUS
#define R_DMAA   ND_HDLC_REG_READ_DMA_ADDRESS
#define R_DMAC   ND_HDLC_REG_READ_DMA_COMMAND
#define W_PCR    ND_HDLC_REG_PARAMETER_CONTROL
#define W_SAR    ND_HDLC_REG_SYNC_ADDRESS
#define W_TXD    ND_HDLC_REG_TX_DATA
#define W_TXC    ND_HDLC_REG_TX_CONTROL
#define W_RTC    ND_HDLC_REG_RX_TRANSFER_CTRL
#define W_TTC    ND_HDLC_REG_TX_TRANSFER_CTRL
#define W_DMAA   ND_HDLC_REG_WRITE_DMA_ADDRESS
#define W_DMAC   ND_HDLC_REG_WRITE_DMA_COMMAND
#define IDENT1   0150u

static int level(int l)
{
    return (int)((g_h.base.interrupt_bits >> l) & 1u);
}

/* A fresh card; carrier up or down. */
static void rig_line(bool carrier)
{
    rig_setup();
    if (!carrier)
        nd_hdlc_set_carrier(&g_h, false);
    g_h.base.interrupt_bits = 0;
}

/* A DMA command, then the ticks its job needs (nd100x runs it at once). */
static void cmd_run(uint8_t cmd, uint32_t addr)
{
    dma_cmd(cmd, addr);
    run(200);
}

static void params(uint16_t pcr, uint16_t sar, uint16_t chl, uint16_t max_len)
{
    g_bus.ram[PARAM_ADDR + 0] = pcr;
    g_bus.ram[PARAM_ADDR + 1] = sar;
    g_bus.ram[PARAM_ADDR + 2] = chl;
    g_bus.ram[PARAM_ADDR + 3] = 0;
    g_bus.ram[PARAM_ADDR + 4] = 0;
    g_bus.ram[PARAM_ADDR + 5] = max_len;
    g_bus.ram[PARAM_ADDR + 6] = 0;
    cmd_run(ND_HDLC_CMD_INITIALIZE, PARAM_ADDR);
}

#define DUMP 04000u

static void test_reset_state(void)
{
    printf("test_reset_state\n");
    rig_line(false);
    CHECK_EQ(iox_r(R_RRTS), 0, "IOX+10 after reset = 000000");
    CHECK_EQ(iox_r(R_RTTS), ND_HDLC_RTTS_BUFFER_EMPTY, "IOX+12 after reset = 000001 (TBMT)");
    CHECK_EQ(iox_r(R_RXDATA), 0, "IOX+0 after reset");
    CHECK_EQ(iox_r(R_RXST), 0, "IOX+2 after reset");
    CHECK_EQ(iox_r(R_TXST), 0, "IOX+6 after reset");
    CHECK_EQ(iox_r(R_DMAA), 0, "IOX+14 after reset");
    CHECK_EQ(iox_r(R_DMAC), 0, "IOX+16 after reset");
    CHECK_EQ(g_h.base.interrupt_bits, 0, "no interrupt after reset");
}

static void test_iox_unused_directions(void)
{
    printf("test_iox_unused_directions\n");
    rig_line(false);
    static const uint32_t wo[] = {W_PCR, W_SAR, W_TXD, W_TXC, W_RTC, W_TTC, W_DMAA, W_DMAC};
    for (size_t i = 0; i < sizeof wo / sizeof wo[0]; i++)
        CHECK_EQ(iox_r(wo[i]), 0, "read of a write-only offset returns 0");
    CHECK_EQ(iox_r(R_RTTS), ND_HDLC_RTTS_BUFFER_EMPTY, "reads of write-only offsets left IOX+12");
    static const uint32_t ro[] = {R_RXDATA, R_RXST, R_TXST, R_RRTS, R_RTTS, R_DMAA, R_DMAC};
    for (size_t i = 0; i < sizeof ro / sizeof ro[0]; i++)
        iox_w(ro[i], 0177777);
    CHECK_EQ(iox_r(R_RRTS), 0, "IOX+10 unchanged by writes to read offsets");
    CHECK_EQ(iox_r(R_RTTS), ND_HDLC_RTTS_BUFFER_EMPTY, "IOX+12 unchanged by writes to read offsets");
    CHECK_EQ(iox_r(R_TXST), 0, "IOX+6 unchanged");
    CHECK_EQ(iox_r(R_DMAA), 0, "IOX+14 unchanged by a write to IOX+14");
    CHECK_EQ(iox_r(R_DMAC), 0, "IOX+16 unchanged by a write to IOX+16");
    CHECK_EQ(g_h.base.interrupt_bits, 0, "no interrupt from writes to read offsets");
}

static void test_iox_pcr_sar_length(void)
{
    printf("test_iox_pcr_sar_length\n");
    rig_line(false);
    iox_w(W_PCR, 0177625);
    iox_w(W_SAR, 0177452);
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 0], 0225, "DUMP word 0 = IOX+1 low byte");
    CHECK_EQ(g_bus.ram[DUMP + 1], 0052, "DUMP word 1 = IOX+3 low byte");
    CHECK_EQ(iox_r(R_DMAA), DUMP, "IOX+14 = the DUMP address");

    /* IOX+4: a read returns 0 and clears the character length; a write does nothing */
    params(0, 0, 0347, 0200);
    iox_w(ND_HDLC_REG_CHAR_LENGTH, 0);
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 2], 0347, "an IOX+4 write leaves character length 0347");
    CHECK_EQ(iox_r(ND_HDLC_REG_CHAR_LENGTH), 0, "an IOX+4 read returns 0");
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 2], 0, "an IOX+4 read clears character length");
}

static void test_iox7_iox6(void)
{
    printf("test_iox7_iox6\n");
    rig_line(false);
    iox_w(W_TXC, 0177777);
    CHECK_EQ(iox_r(R_TXST), 0177, "IOX+6 after IOX+7 = 177777: 000177");
    iox_w(W_TXC, 0200);
    CHECK_EQ(iox_r(R_TXST), 0, "IOX+7 bit 7 alone (no start of message) reads back 0");
    iox_w(W_TXC, 0020);
    CHECK_EQ(iox_r(R_TXST), 0020, "IOX+6 after IOX+7 = 000020");
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 4], 0020, "DUMP word 4 = transmitter control byte");
    iox_w(W_TXC, 0001);
    CHECK_EQ(iox_r(R_TXST), 0001, "IOX+6 after start of message");
    CHECK_EQ(iox_r(R_RTTS), ND_HDLC_RTTS_BUFFER_EMPTY, "underrun 0 after start of message");
    /* DMA DEVICE CLEAR clears mode, sync and transmitter control */
    iox_w(W_TXC, 0020);
    iox_w(W_PCR, 0033);
    iox_w(W_SAR, 0044);
    cmd_run(ND_HDLC_CMD_DEVICE_CLEAR, 0);
    CHECK_EQ(iox_r(R_TXST), 0, "IOX+6 = 0 after DMA DEVICE CLEAR");
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 0], 0, "DMA DEVICE CLEAR cleared the mode");
    CHECK_EQ(g_bus.ram[DUMP + 1], 0, "DMA DEVICE CLEAR cleared sync/address");
}

/* Programmed I/O: an IOX+5 byte. */
static void test_iox5_tbmt(void)
{
    printf("test_iox5_tbmt\n");
    rig_line(false);
    iox_w(W_TXD, 0101);
    CHECK_EQ(iox_r(R_RTTS), 0, "TBMT drops on an IOX+5 write");
    run(1000);
    CHECK_EQ(iox_r(R_RTTS), 0, "TBMT stays 0 while the transmitter is not enabled");
    iox_w(W_TTC, ND_HDLC_TTC_TRANSMITTER_ENABLED);
    CHECK_EQ(iox_r(R_RTTS), ND_HDLC_RTTS_ACTIVE, "TXE on, buffer still full: 000004");
    run(625);
    CHECK_EQ(iox_r(R_RTTS), ND_HDLC_RTTS_ACTIVE,
             "PIO: nothing takes the byte, TBMT stays 0: 000004 (was 000005)");
    CHECK_EQ(g_h.base.interrupt_bits, 0, "no interrupt without enables");
}

static void test_tbmt_level12(void)
{
    printf("test_tbmt_level12\n");
    rig_line(false);
    iox_w(W_TTC, ND_HDLC_TTC_BUFFER_EMPTY_IE);
    CHECK_EQ(level(12), 0, "IOX+13 TBMT IE alone raises no level 12");
    iox_w(W_RTC, 0);
    CHECK_EQ(level(12), 1, "an IOX+11 write with TBMT and TBMT IE raises level 12");
    CHECK_EQ(ident(12), IDENT1, "IDENT 12 answers 0150");
    CHECK_EQ(level(12), 0, "IDENT 12 drops the request");
    iox_w(W_RTC, 0);
    CHECK_EQ(level(12), 0, "IDENT cleared TBMT IE");
    iox_w(W_TTC, ND_HDLC_TTC_BUFFER_EMPTY_IE);
    iox_w(W_TXD, 0);
    iox_w(W_RTC, 0);
    CHECK_EQ(level(12), 0, "TBMT 0 after IOX+5: IOX+11 raises nothing");
}

static void test_tx_active_rts(void)
{
    printf("test_tx_active_rts\n");
    rig_line(false);
    iox_w(W_TTC, ND_HDLC_TTC_TRANSMITTER_ENABLED);
    CHECK_EQ(iox_r(R_RTTS), 0005, "IOX+13 TXE=1: IOX+12 = 000005");
    iox_w(W_TTC, 0);
    CHECK_EQ(iox_r(R_RTTS), 0001, "IOX+13 TXE=0: IOX+12 = 000001");

    iox_w(W_TTC, ND_HDLC_TTC_REQUEST_TO_SEND | ND_HDLC_TTC_TRANSMITTER_ENABLED);
    CHECK_EQ(iox_r(R_RTTS), 0005, "RTS without carrier: no ready for sending");
    iox_w(W_TTC, 0);
    nd_hdlc_set_carrier(&g_h, true);
    CHECK_EQ(iox_r(R_RRTS), 0140, "carrier: IOX+10 = 000140");
    iox_w(W_TTC, ND_HDLC_TTC_REQUEST_TO_SEND | ND_HDLC_TTC_MODEM_CHANGE_IE);
    CHECK_EQ(level(12), 1, "RTS -> CTS with modem IE raises level 12");
    CHECK_EQ(iox_r(R_RTTS), 0101, "IOX+12 = 000101");
    CHECK_EQ(ident(12), IDENT1, "IDENT 12");
    iox_w(W_TTC, ND_HDLC_TTC_MODEM_CHANGE_IE);
    CHECK_EQ(level(12), 1, "RTS off raises level 12 again");
    CHECK_EQ(iox_r(R_RTTS), 0001, "IOX+12 = 000001 after RTS off");
    (void)ident(12);
    iox_w(W_TTC, ND_HDLC_TTC_TRANSMITTER_ENABLED);
    CHECK_EQ(iox_r(R_RTTS), 0105, "transmitter active raises RTS: 000105");
    iox_w(W_TTC, ND_HDLC_TTC_TRANSMITTER_ENABLED | ND_HDLC_TTC_HALF_DUPLEX);
    CHECK_EQ(iox_r(R_RTTS), 0005, "half duplex holds RTS off: 000005");
}

static void test_dtr_dsr(void)
{
    printf("test_dtr_dsr\n");
    rig_line(false);
    iox_w(W_RTC, ND_HDLC_RTC_DTR | ND_HDLC_RTC_MODEM_CHANGE_IE);
    CHECK_EQ(level(13), 1, "DTR -> DSR with modem IE raises level 13");
    CHECK_EQ(iox_r(R_RRTS), 0100, "IOX+10 = 000100 (DSR)");
    CHECK_EQ(ident(13), IDENT1, "IDENT 13");
    iox_w(W_RTC, ND_HDLC_RTC_DTR);
    CHECK_EQ(level(13), 0, "no change, no level 13");
    iox_w(W_RTC, 0);
    CHECK_EQ(iox_r(R_RRTS), 0, "DTR off: IOX+10 = 000000");
}

/* Maintenance mode (IOX+11 bit 5) and the programmed-I/O loopback. */
static void test_maintenance_loopback(void)
{
    printf("test_maintenance_loopback\n");
    rig_line(false);
    iox_w(W_TTC, ND_HDLC_TTC_TRANSMITTER_ENABLED);
    iox_w(W_RTC, ND_HDLC_RTC_DEVICE_CLEAR_MAINT | ND_HDLC_RTC_ENABLE_RECEIVER);
    CHECK_EQ(iox_r(R_RTTS), 0101, "device clear: TXE gone, RTS forced: IOX+12 = 000101");
    iox_w(W_TTC, ND_HDLC_TTC_TRANSMITTER_ENABLED);
    iox_w(W_TXD, 0101);
    run(625);
    CHECK_EQ(iox_r(R_RXDATA), 0, "PIO: no loopback, IOX+0 = 0 (was 0101)");
    CHECK_EQ(iox_r(R_RTTS), 0104, "PIO: byte not taken, TBMT stays 0: 000104 (was 000105)");
    iox_w(W_TXD, 0176);
    run(625);
    CHECK_EQ(iox_r(R_RXDATA), 0, "PIO: no loopback, IOX+0 = 0 (was 0101)");
    CHECK_EQ(iox_r(R_RTTS) & ND_HDLC_RTTS_BUFFER_EMPTY, 0, "TBMT still 0");
    run(625 * 10);
    CHECK_EQ(iox_r(R_RXDATA), 0, "PIO: no loopback of 0176, IOX+0 = 0 (was 0176)");
    CHECK_EQ(iox_r(R_RTTS), 0104, "PIO: second byte not taken: 000104 (was 000105)");
    /* A second bit-5 write in maintenance does not clear the card again */
    iox_w(W_RTC, ND_HDLC_RTC_DEVICE_CLEAR_MAINT | ND_HDLC_RTC_DTR);
    CHECK(g_h.maintenance_mode, "still in maintenance");
    CHECK_EQ(iox_r(R_RRTS), 0100, "second maintenance write: no clear, DTR -> DSR");
    iox_w(W_RTC, 0);
    iox_w(W_TTC, 0);
    CHECK(!g_h.maintenance_mode, "IOX+11 = 0 leaves maintenance");
    CHECK_EQ(iox_r(R_RTTS), 0, "PIO: out of maintenance, no carrier, TBMT still 0: 000000 (was 000001)");
}

static void test_dump_data_module(void)
{
    printf("test_dump_data_module\n");
    rig_line(false);
    params(0211, 0122, 0340, 0200);
    iox_w(W_TXC, 0003);
    for (uint32_t i = 0; i < 6; i++)
        g_bus.ram[DUMP + i] = 0177777;
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 0], 0211, "DUMP word 0: parameter control");
    CHECK_EQ(g_bus.ram[DUMP + 1], 0122, "DUMP word 1: sync/address");
    CHECK_EQ(g_bus.ram[DUMP + 2], 0340, "DUMP word 2: character length");
    CHECK_EQ(g_bus.ram[DUMP + 3], 0, "DUMP word 3: receive status, nothing received");
    CHECK_EQ(g_bus.ram[DUMP + 4], 0003, "DUMP word 4: transmitter control");
    CHECK_EQ(g_bus.ram[DUMP + 5], 0177777, "DUMP writes exactly 5 words");

    rx_list(010000, 2, 020000, 0400, false);
    cmd_run(ND_HDLC_CMD_RECEIVER_START, 010000);
    static const uint8_t f[2] = {1, 2};
    CHECK(offer(f, 2), "frame");
    (void)iox_r(R_RRTS);
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 3], 0003, "DUMP word 3 after a frame: RSOM+REOM");
    CHECK_EQ(iox_r(R_RRTS) & 0377u, 0017, "IOX+10 low byte after DUMP: status OR'ed in");
    cmd_run(ND_HDLC_CMD_DUMP_DATA_MODULE, DUMP);
    CHECK_EQ(g_bus.ram[DUMP + 3], 0001, "second DUMP: REOM cleared by the first");
}

static void test_rx_gate_and_rxe(void)
{
    printf("test_rx_gate_and_rxe\n");
    rig_line(false);
    card_initialize(0, 0, 16);
    rx_list(010000, 2, 020000, 0400, false);
    cmd_run(ND_HDLC_CMD_RECEIVER_START, 010000);
    CHECK_EQ(iox_r(R_RRTS), ND_HDLC_RRTS_RECEIVER_ACTIVE, "receiver active after RECEIVER START");
    iox_w(W_RTC, ND_HDLC_RTC_ENABLE_RECEIVER | ND_HDLC_RTC_ENABLE_RECEIVER_DMA);
    iox_w(W_RTC, ND_HDLC_RTC_ENABLE_RECEIVER_DMA);
    CHECK_EQ(iox_r(R_RRTS), ND_HDLC_RRTS_RECEIVER_ACTIVE, "RXE 1->0 leaves IOX+10 bit 2 set");
    /* bit 4 is cleared before the value is taken */
    g_h.rrts |= ND_HDLC_RRTS_DMA_REQUEST;
    CHECK_EQ(iox_r(R_RRTS) & ND_HDLC_RRTS_DMA_REQUEST, 0, "IOX+10 never shows bit 4");
}

static void test_rx_status_available(void)
{
    printf("test_rx_status_available\n");
    rig_line(false);
    card_initialize(0, 0, 16);
    rx_list(010000, 8, 020000, 0100, false);
    cmd_run(ND_HDLC_CMD_RECEIVER_START, 010000);
    const uint16_t arm = ND_HDLC_RTC_ENABLE_RECEIVER | ND_HDLC_RTC_ENABLE_RECEIVER_DMA |
                         ND_HDLC_RTC_STATUS_AVAILABLE_IE;
    iox_w(W_RTC, arm);
    static const uint8_t f[2] = {1, 2};
    offer(f, 2);
    CHECK_EQ(level(13), 1, "frame 1: status available raises level 13");
    CHECK_EQ(iox_r(R_RRTS) & ND_HDLC_RRTS_STATUS_AVAILABLE, 0, "bit 1 not visible in DMA mode");
    CHECK_EQ(ident(13), IDENT1, "IDENT 13");
    iox_w(W_RTC, arm);
    offer(f, 2);
    CHECK_EQ(g_bus.ram[010004], 01403, "frame 2 received");
    CHECK_EQ(level(13), 0, "frame 2, no IOX+2 read between: no level 13");
    CHECK_EQ(iox_r(R_RXST), 0003, "IOX+2 = RSOM+REOM");
    CHECK_EQ(iox_r(R_RXST), 0001, "IOX+2 read cleared REOM");
    offer(f, 2);
    CHECK_EQ(level(13), 1, "frame 3 after an IOX+2 read: level 13 again");
    (void)ident(13);
    iox_w(W_RTC, ND_HDLC_RTC_ENABLE_RECEIVER_DMA);
    iox_w(W_RTC, arm);
    offer(f, 2);
    CHECK_EQ(g_bus.ram[010014], 01403, "frame 4 received");
    CHECK_EQ(level(13), 1, "frame 4 after an RXE fall: level 13 again");
    (void)ident(13);
    (void)iox_r(R_RXST);
    iox_w(W_RTC, ND_HDLC_RTC_ENABLE_RECEIVER | ND_HDLC_RTC_ENABLE_RECEIVER_DMA);
    offer(f, 2);
    CHECK_EQ(level(13), 0, "status available with IE off: no level 13");
    /* An IOX+2 read only clears: with status-available IE on and receive DMA
     * off (so the bit would interrupt), the read raises nothing. The first
     * read drops status available left high by the frame above. */
    (void)iox_r(R_RXST);
    iox_w(W_RTC, ND_HDLC_RTC_ENABLE_RECEIVER | ND_HDLC_RTC_STATUS_AVAILABLE_IE);
    CHECK_EQ(level(13), 0, "IE on, nothing pending: no level 13");
    (void)iox_r(R_RXST);
    CHECK_EQ(level(13), 0, "an IOX+2 read does not raise status available");
}

static void test_two_cards(void)
{
    printf("test_two_cards\n");
    rig_line(false);
    static nd_hdlc h2;
    CHECK(nd_hdlc_init(&h2, 2, &FAKE_HAL, &g_bus, &g_eng, NULL, NULL), "card 2");
    nd_device *d2 = nd_hdlc_device(&h2);
    iox_w(W_TXC, 0021);
    d2->vt->write(d2, d2->start_address + W_TXC, 0042);
    CHECK_EQ(iox_r(R_TXST), 0021, "card 1 IOX+6 is its own");
    CHECK_EQ(d2->vt->read(d2, d2->start_address + R_TXST), 0042, "card 2 IOX+6 is its own");
    iox_w(W_RTC, ND_HDLC_RTC_DEVICE_CLEAR_MAINT);
    CHECK_EQ(d2->vt->read(d2, d2->start_address + R_TXST), 0042, "card 1 clear leaves card 2");
    d2->vt->write(d2, d2->start_address + W_TXD, 0);
    CHECK_EQ(iox_r(R_RTTS) & 1u, 1, "card 2 IOX+5 leaves card 1 TBMT");
}

/* --- The recorded SINTRAN K order (nd100x com5025-removal.md section 1) ---- *
 * 'R' read and compare, 'W' write, 'I' IDENT on level `value`, 'L' level
 * `value` requested == expect. A write to IOX+17 is followed by the ticks
 * its DMA job needs (nd100x runs a command inside the IOX). */
typedef struct
{
    char        op;
    uint32_t    reg;
    uint16_t    value;
    int32_t     expect;
    const char *what;
} iox_step;

static void steps(const iox_step *s, size_t n)
{
    for (size_t i = 0; i < n; i++)
    {
        switch (s[i].op)
        {
        case 'W':
            iox_w(s[i].reg, s[i].value);
            if (s[i].reg == W_DMAC)
                run(200);
            break;
        case 'R':
            CHECK_EQ(iox_r(s[i].reg), s[i].expect, s[i].what);
            break;
        case 'I':
            CHECK_EQ(ident(s[i].value), s[i].expect, s[i].what);
            break;
        case 'L':
            CHECK_EQ(level(s[i].value), s[i].expect, s[i].what);
            break;
        default:
            break;
        }
    }
}

#define NSTEPS(t) (sizeof(t) / sizeof((t)[0]))

#define REC_PARAM   0121376u
#define REC_RX_LIST 0121416u
#define REC_TX_LIST (BANK(4) + 0152221u)
#define REC_TX_DATA (BANK(4) + 0152236u)

static const uint32_t REC_RX_BUF[4] = {
    BANK(5) + 032345u, BANK(5) + 031654u, BANK(5) + 031163u, BANK(5) + 030472u};

static const uint8_t REC_FRAME[3][4] = {
    {0001, 0077, 0000, 0144}, {0001, 0163, 0000, 0144}, {0011, 0001, 0000, 0144}};

static const iox_step SEQ_INIT[] = {
    {'R', R_RRTS, 0, 0000140, "start-up: IOX+10 = 000140 (SD+DSR)"},
    {'W', W_SAR, 000020, -1, "+3 <= 000020"},
    {'W', W_TXC, 000020, -1, "+7 <= 000020"},
    {'W', W_TTC, 000020, -1, "+13 <= 000020"},
    {'W', W_DMAC, 000020, -1, "+17 <= 000020 DEVICE CLEAR"},
    {'W', W_TXC, 000002, -1, "+7 <= 000002"},
    {'W', W_RTC, 000100, -1, "+11 <= 000100 DTR"},
    {'W', W_RTC, 000140, -1, "+11 <= 000140 device clear/maintenance + DTR"},
    {'W', W_DMAC, 000140, -1, "+17 <= 000140 DEVICE CLEAR"},
    {'W', W_RTC, 000100, -1, "+11 <= 000100 DTR"},
    {'W', W_DMAA, 0121376, -1, "+15 <= 121376"},
    {'W', W_DMAC, 000400, -1, "+17 <= 000400 INITIALIZE"},
    {'R', R_DMAC, 0, 0, "start-up: IOX+16 = 0"},
    {'L', 0, 12, 0, "no level 12 during start-up"},
    {'L', 0, 13, 0, "no level 13 during start-up"},
};

static const iox_step SEQ_RX_SETUP[] = {
    {'W', W_RTC, 000100, -1, "+11 <= 000100"},
    {'W', W_DMAA, 0121416, -1, "+15 <= 121416"},
    {'W', W_DMAC, 001000, -1, "+17 <= 001000 RECEIVER START"},
    {'R', R_DMAC, 0, 0, "receiver set-up: IOX+16 = 0"},
    {'L', 0, 13, 0, "no level 13 before the 001734 write"},
    {'W', W_RTC, 001734, -1, "+11 <= 001734"},
    {'L', 0, 13, 1, "level 13: receive modem status change"},
    {'I', 0, 13, IDENT1, "IDENT 13"},
    {'R', R_RRTS, 0, 0000144, "IOX+10 = 000144 (receiver active, SD, DSR; 000104 before nd100x H6)"},
    {'W', W_RTC, 001734, -1, "+11 <= 001734 again"},
    {'L', 0, 13, 0, "no level 13 after the second 001734"},
};

static const iox_step SEQ_SEND_START[] = {
    {'W', W_DMAA, 0152221, -1, "+15 <= 152221"},
    {'W', W_DMAC, 002004, -1, "+17 <= 002004 TRANSMITTER START bank 4"},
    {'R', R_DMAC, 0, 0, "send: IOX+16 = 0"},
    {'W', W_TTC, 001134, -1, "+13 <= 001134"},
};
static const iox_step SEQ_SEND_DONE[] = {
    {'L', 0, 12, 1, "send: level 12"},
    {'I', 0, 12, IDENT1, "IDENT 12"},
    {'R', R_RTTS, 0, 0007505, "send: IOX+12 = 007505 (transmitter active stays set)"},
    {'L', 0, 12, 0, "level 12 gone after IDENT"},
};
static const iox_step SEQ_RECEIVE_DONE[] = {
    {'L', 0, 13, 1, "receive: level 13"},
    {'I', 0, 13, IDENT1, "IDENT 13"},
    {'R', R_RRTS, 0, 0001555, "receive: IOX+10 = 001555 (data available, SD; 001515 before nd100x H6)"},
    {'W', W_RTC, 001734, -1, "+11 <= 001734"},
    {'L', 0, 13, 0, "no level 13 after the re-arm"},
};

static void seq_start(void)
{
    rig_line(true);
    g_bus.ram[REC_PARAM + 5] = 01160;
    for (uint32_t i = 0; i < 4; i++)
    {
        uint32_t e = REC_RX_LIST + i * 4u;
        g_bus.ram[e + 0] = ND_HDLC_KEY_EMPTY_RX;
        g_bus.ram[e + 1] = 0;
        g_bus.ram[e + 2] = (uint16_t)(REC_RX_BUF[i] >> 16);
        g_bus.ram[e + 3] = (uint16_t)(REC_RX_BUF[i] & 0xFFFFu);
    }
    steps(SEQ_INIT, NSTEPS(SEQ_INIT));
}

static void test_seq_init(void)
{
    printf("test_seq_init\n");
    seq_start();
    CHECK_EQ(g_bus.ram[REC_PARAM + 6], 0102164, "INITIALIZE wrote back 0102164");
    CHECK(g_h.maintenance_mode, "start-up leaves the card in maintenance mode");
    CHECK_EQ(iox_r(R_RTTS), 0101, "after start-up: IOX+12 = 000101 (maintenance forces RTS)");
}

/* nd100x BUGS.md H6: SINTRAN's IOX+11 device clear (+11 = 000140) resets the
 * card, but signal detect and DSR are line inputs a card-side clear cannot
 * change. After the clear the card shows the stored line state again: +10
 * keeps SD + DSR and the receiver set-up read is 000144. A line that is down
 * stays without signal detect. */
static void test_device_clear_keeps_carrier(void)
{
    printf("test_device_clear_keeps_carrier\n");
    seq_start();
    CHECK_EQ(iox_r(R_RRTS) & 0140, 0140,
             "after +11 = 000140 on a connected line: IOX+10 still shows SD + DSR");

    seq_start();
    iox_w(W_RTC, 000100);
    iox_w(W_DMAA, 0121416);
    iox_w(W_DMAC, 001000);
    run(200);
    iox_w(W_RTC, 001734);
    CHECK(g_h.base.interrupt_bits & (1u << 13), "receiver set-up: level 13");
    CHECK_EQ(iox_r(R_RRTS), 0000144, "receiver set-up: IOX+10 = 000144 (receiver active, SD, DSR)");

    rig_line(false);
    iox_w(W_RTC, 000100);
    iox_w(W_RTC, 000140);
    CHECK_EQ(iox_r(R_RRTS) & 040, 0, "line down: signal detect stays 0 after the device clear");
}

static void test_seq_send_receive(void)
{
    printf("test_seq_send_receive\n");
    seq_start();
    steps(SEQ_RX_SETUP, NSTEPS(SEQ_RX_SETUP));
    CHECK_EQ(g_bus.ram[REC_RX_LIST], ND_HDLC_KEY_EMPTY_RX, "receive list untouched by RECEIVER START");
    for (int f = 0; f < 3; f++)
    {
        put_tx_entry(REC_TX_LIST, ND_HDLC_KEY_TO_TRANSMIT | 3, 4, REC_TX_DATA);
        g_bus.ram[REC_TX_LIST + 4] = 0;
        g_bus.ram[REC_TX_DATA + 0] = (uint16_t)((REC_FRAME[f][0] << 8) | REC_FRAME[f][1]);
        g_bus.ram[REC_TX_DATA + 1] = (uint16_t)((REC_FRAME[f][2] << 8) | REC_FRAME[f][3]);
        int sent = g_sink.n;
        steps(SEQ_SEND_START, NSTEPS(SEQ_SEND_START));
        run(500);
        CHECK_EQ(g_sink.n, sent + 1, "send: one frame out");
        CHECK_EQ(g_sink.len[sent], 4, "send: 4 bytes");
        CHECK(memcmp(g_sink.data[sent], REC_FRAME[f], 4) == 0, "send: bytes");
        CHECK_EQ(g_bus.ram[REC_TX_LIST], 002403, "send: block marked sent, key 002403");
        steps(SEQ_SEND_DONE, NSTEPS(SEQ_SEND_DONE));

        CHECK(offer(REC_FRAME[f], 4), "receive: frame taken");
        uint32_t e = REC_RX_LIST + (uint32_t)f * 4u;
        CHECK_EQ(g_bus.ram[e], 001403, "receive: key 001403");
        CHECK_EQ(g_bus.ram[e + 1], 4, "receive: byte count 4");
        for (int i = 0; i < 4; i++)
            CHECK_EQ(mem_byte(REC_RX_BUF[f], i), REC_FRAME[f][i], "receive: byte");
        steps(SEQ_RECEIVE_DONE, NSTEPS(SEQ_RECEIVE_DONE));
    }
    CHECK_EQ(g_bus.ram[REC_RX_LIST + 12], ND_HDLC_KEY_EMPTY_RX, "fourth receive entry still empty");
}

/* MASTER CLEAR at every place where the bus side may come in, during a receive and
 * a transmit list. The registers are those of a fresh card from then on, not one
 * more word is started, no frame sent. Then again with new commands given at once,
 * which must end as on a fresh card. */
#define EV_LP  040000u
#define EV_BUF 050000u
#define EV_RX  010000u
#define EV_LP2 060000u
#define EV_BF2 061000u

static unsigned g_ev_at, g_ev_seen;
static bool     g_ev_go;
static uint16_t g_ev_ram[RAM_WORDS];
static uint16_t g_ev_reg[9], g_ev_fresh[9];
static uint32_t g_ev_flight;
static int      g_ev_frames;

static void ev_registers(uint16_t *v)
{
    v[0] = g_h.rrts; v[1] = g_h.rtc; v[2] = g_h.rtts; v[3] = g_h.ttc;
    v[4] = g_h.dma_address; v[5] = g_h.dma_command;
    v[6] = nd_hdlc_device(&g_h)->interrupt_bits;
    v[7] = (uint16_t)((g_h.sig.mode << 8) | g_h.sig.sync);
    v[8] = (uint16_t)((g_h.sig.rx_status << 8) | g_h.sig.tx_control);
}

static void ev_start(uint32_t lp)
{
    dma_cmd(ND_HDLC_CMD_TRANSMITTER_START, lp);
    iox_w(ND_HDLC_REG_TX_TRANSFER_CTRL, TTC_DMA_TX);
}

static void ev_clear(void)
{
    nd_device *d = nd_hdlc_device(&g_h);

    if (g_ev_seen++ != g_ev_at)
        return;
    d->vt->reset(d);
    memcpy(g_ev_ram, g_bus.ram, sizeof g_ev_ram);
    g_ev_flight = g_bus.pending ? g_bus.addr : 0xFFFFFFFFu;
    g_ev_frames = g_sink.n;
    ev_registers(g_ev_reg);
    if (g_ev_go)
        ev_start(EV_LP2);
}

static void test_master_clear_everywhere(void)
{
    static const uint8_t f[5] = {1, 2, 3, 4, 5};
    unsigned places = 0;

    printf("test_master_clear_everywhere\n");
    rig_setup();
    ev_registers(g_ev_fresh);
    for (int go = 0; go < 2; go++)
    {
        g_ev_go = go != 0;
        for (g_ev_at = 0; ; g_ev_at++)
        {
            char     msg[80];
            uint16_t after[9];
            unsigned late = 0;
            bool     offered = false;

            rig_setup();
            card_initialize(1, 0, 4);
            rx_list(EV_RX, 4, 020000, 0100, true);
            put_tx_entry(EV_LP, ND_HDLC_KEY_TO_TRANSMIT | 1, 4, EV_BUF);
            put_tx_entry(EV_LP + 4, ND_HDLC_KEY_TO_TRANSMIT | 2, 2, EV_BUF + 0100);
            g_bus.ram[EV_LP + 8] = 0;
            put_tx_entry(EV_LP2, ND_HDLC_KEY_TO_TRANSMIT | 3, 2, EV_BF2);
            g_bus.ram[EV_LP2 + 4] = 0;
            g_bus.ram[EV_BF2] = 0x0077;     /* displacement 1: from the low byte on */
            g_bus.ram[EV_BF2 + 1] = 0x8800;

            iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
            dma_cmd(ND_HDLC_CMD_RECEIVER_START, EV_RX);
            ev_start(EV_LP);
            g_ev_seen = 0;
            g_bus_hook = ev_clear;
            for (int i = 0; i < 1500; i++)
            {
                run(1);
                if (!offered && g_ev_seen <= g_ev_at)
                    offered = nd_hdlc_receive_frame(&g_h, f, 5, false);
            }
            g_bus_hook = NULL;
            run(300);
            if (g_ev_seen <= g_ev_at)
            {
                CHECK(g_h.frames_rx == 1 && g_h.frames_tx == 1, "undisturbed: one frame each way");
                break;
            }
            places++;
            snprintf(msg, sizeof msg, "cleared at place %u%s", g_ev_at, go ? ", new command" : "");

            for (uint32_t w = 0; w < RAM_WORDS; w++)
                if (g_bus.ram[w] != g_ev_ram[w] && w != g_ev_flight && !(go && w == EV_LP2))
                    late++;
            CHECK(memcmp(g_ev_reg, g_ev_fresh, sizeof g_ev_reg) == 0, msg);
            CHECK(late == 0u && nd_hdlc_idle(&g_h) && !g_h.job_abort, msg);
            CHECK_EQ(g_sink.n, g_ev_frames + go, msg);
            ev_registers(after);
            if (go)
            {
                const uint8_t *s = g_sink.data[g_sink.n - 1];
                CHECK(g_sink.len[g_sink.n - 1] == 2 && s[0] == 0x77 && s[1] == 0x88, msg);
                CHECK_EQ(g_bus.ram[EV_LP2], ND_HDLC_KEY_TRANSMITTED | 3, msg);
                CHECK((after[2] & ND_HDLC_RTTS_TRANSMISSION_FINISHED) && after[5] == 0u &&
                      after[6] == (1u << 12), msg);
            }
            else
            {
                CHECK(memcmp(after, g_ev_fresh, sizeof after) == 0, msg);
            }
        }
    }
    printf("  %u places\n", places);
    CHECK(places > 40u, "there were places to clear at");
}

int main(void)
{
    printf("=== nd_hdlc tests ===\n");
    test_thumbwheels();
    test_register_round_trips();
    test_clears();
    test_modem_change();
    test_receive_ring();
    test_receive_delay_by_the_clock();
    test_list_empty_queued_frame();
    test_transmit_list();
    test_ident();
    test_bank_latches();
    test_every_frame_start_gets_displacement1();
    test_continuation_block_gets_displacement2();
    test_receiver_continue_mid_frame_keeps_displacement2();
    test_next_block_check_follows_new_list_pointer();
    test_bus_error();
    test_reset_state();
    test_iox_unused_directions();
    test_iox_pcr_sar_length();
    test_iox7_iox6();
    test_iox5_tbmt();
    test_tbmt_level12();
    test_tx_active_rts();
    test_dtr_dsr();
    test_maintenance_loopback();
    test_dump_data_module();
    test_rx_gate_and_rxe();
    test_rx_status_available();
    test_two_cards();
    test_seq_init();
    test_seq_send_receive();
    test_device_clear_keeps_carrier();
    test_master_clear_everywhere();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", g_failures == 0 ? "PASS" : "FAIL");
    return g_failures == 0 ? 0 : 1;
}
