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

#define RAM_WORDS   0x40000u   /* 4 banks of 64K words */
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

static const nd_bus_hal FAKE_HAL = {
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
    CHECK(g_h.chip.input_pins[5], "COM5025 MSEL (maintenance select) on");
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

    /* DMA DEVICE CLEAR: lists and frames gone, COM5025 clocking back on */
    rx_list(010000, 2, 020000, 0400, false);
    iox_w(ND_HDLC_REG_RX_TRANSFER_CTRL, RTC_DMA_RX);
    dma_cmd(ND_HDLC_CMD_RECEIVER_START, 010000);
    run(200);
    static const uint8_t f[2] = {1, 2};
    CHECK(nd_hdlc_receive_frame(&g_h, f, 2, false), "frame queued");
    dma_cmd(ND_HDLC_CMD_DEVICE_CLEAR, 0);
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

int main(void)
{
    printf("=== nd_hdlc tests ===\n");
    test_thumbwheels();
    test_register_round_trips();
    test_clears();
    test_modem_change();
    test_receive_ring();
    test_list_empty_queued_frame();
    test_transmit_list();
    test_ident();
    test_bank_latches();
    test_every_frame_start_gets_displacement1();
    test_continuation_block_gets_displacement2();
    test_receiver_continue_mid_frame_keeps_displacement2();
    test_next_block_check_follows_new_list_pointer();
    test_bus_error();

    printf("%d checks, %d failures\n", g_checks, g_failures);
    printf("TB_RESULT: %s\n", g_failures == 0 ? "PASS" : "FAIL");
    return g_failures == 0 ? 0 : 1;
}
