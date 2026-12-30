/**************************************************************************
** SCSI BENCH - the ND-100, its memory, the images and SINTRAN's way of  **
** giving a SCSI command, for test_scsi.c and test_scsi_tape.c           **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef SCSI_BENCH_H
#define SCSI_BENCH_H

#include <stdio.h>
#include <string.h>

#include "nd_scsi.h"
#include "nd_scsi_disc.h"
#include "nd_scsi_tape.h"

static int g_checks;
static int g_failed;

#define CHECK(cond, ...) \
    do \
    { \
        g_checks++; \
        if (!(cond)) \
        { \
            g_failed++; \
            printf("FAIL line %d: ", __LINE__); \
            printf(__VA_ARGS__); \
            printf("\n"); \
        } \
    } while (0)

/* ---- the ND-100's memory and time ---------------------------------------- */

#define MEM_WORDS 0x40000u
static uint16_t g_mem[MEM_WORDS];
static uint64_t g_now;
static bool     g_word_runs;
static uint16_t g_word_data;
static bool     g_word_error;
static uint32_t g_bad_address = 0xFFFFFFFFu;

static bool mem_start(void *ctx, uint32_t a, bool wr, uint16_t d)
{
    (void)ctx;
    if (g_word_runs)
    {
        return false;
    }
    g_word_runs = true;
    g_word_error = (a >= MEM_WORDS) || a == g_bad_address;
    g_word_data = 0;
    if (!g_word_error)
    {
        if (wr)
        {
            g_mem[a] = d;
        }
        g_word_data = g_mem[a];
    }
    return true;
}

static bool mem_poll(void *ctx, uint16_t *d, bool *err)
{
    (void)ctx;
    if (!g_word_runs)
    {
        return false;
    }
    g_word_runs = false;
    *d = g_word_data;
    *err = g_word_error;
    return true;
}

static bool mem_busy(void *ctx)
{
    (void)ctx;
    return g_word_runs;
}

static uint64_t ticks(void *ctx)
{
    (void)ctx;
    return g_now;
}

/** Called each time the card lets go of its lock: what the bus side can see. */
static void (*g_on_unlock)(void);

static uint32_t lock(void *ctx)
{
    (void)ctx;
    return 0;
}

static void unlock(void *ctx, uint32_t was)
{
    (void)ctx;
    (void)was;
    if (g_on_unlock)
    {
        g_on_unlock();
    }
}

/* ---- the image: each request takes some rounds --------------------------- */

#define IMAGE_BYTES (ND_SCSI_DISC_BLOCKS * ND_SCSI_DISC_BLOCK_BYTES)
#define KEPT_BLOCKS 64u         /* block n is kept at n % 64 */
static uint8_t  g_image[KEPT_BLOCKS * 1024u];
static bool     g_attached = true;
static bool     g_read_only;
static bool     g_io_error;
static uint32_t g_io_wait;
static uint32_t g_io_rounds = 5;
static bool     g_io_runs;
static uint64_t g_io_position;

/** The tape's image, unit 1: whole. Blank is all FF. */
#define TAPE_UNIT 1u
static uint8_t  g_cartridge[256u * 1024u];
static uint32_t g_cartridge_bytes = sizeof g_cartridge;

static bool io_start(void *ctx, nd_storage_request *r)
{
    (void)ctx;
    (void)r;
    g_io_runs = true;
    g_io_wait = g_io_rounds;
    return true;
}

static bool io_poll(void *ctx, nd_storage_request *r)
{
    uint8_t *at;

    (void)ctx;
    if (g_io_wait > 0)
    {
        g_io_wait--;
        return false;
    }
    g_io_runs = false;
    g_io_position = r->position;
    at = &g_image[(r->position / 1024u % KEPT_BLOCKS) * 1024u];
    if (r->unit == TAPE_UNIT)
    {
        CHECK(r->position + r->byte_count <= g_cartridge_bytes, "outside the tape");
        at = &g_cartridge[r->position];
    }
    if (r->op == ND_STORAGE_READ_BLOCK)
    {
        memcpy(r->buffer, at, r->byte_count);
    }
    else if (!g_io_error)
    {
        memcpy(at, r->buffer, r->byte_count);
    }
    r->error = g_io_error;
    r->result = (int32_t)r->byte_count;
    return true;
}

static bool io_busy(void *ctx)
{
    (void)ctx;
    return g_io_runs;
}

static bool io_info(void *ctx, uint8_t unit, uint64_t *size, bool *ro, bool *attached)
{
    (void)ctx;
    if (size)
    {
        *size = unit == TAPE_UNIT ? g_cartridge_bytes : IMAGE_BYTES;
    }
    if (ro)
    {
        *ro = g_read_only;
    }
    if (attached)
    {
        *attached = g_attached;
    }
    return true;
}

static const nd_bus_hal     HAL = {.dma_start = mem_start, .dma_poll = mem_poll,
                                   .dma_busy = mem_busy, .ticks = ticks,
                                   .lock = lock, .unlock = unlock};
static const nd_storage_dev DEV = {io_start, io_poll, io_busy, io_info, NULL};

static nd_dma_engine    g_dma;
static nd_storage_queue g_queue;
static nd_scsi          g_card;
static nd_scsi_disc     g_disc;
static uint8_t          g_buffer[ND_SCSI_DISC_BUFFER_BYTES];

static nd_scsi_tape     g_tape;
static uint8_t          g_tape_buffer[ND_SCSI_TAPE_BUFFER_BYTES];

#define DISC_ID 2u
#define TAPE_ID 3u

/* Register offsets, octal as in the driver. */
#define RLMAR 0u
#define WLMAR 1u
#define REDAT 2u
#define WRDAT 3u
#define RSTAU 4u
#define WCONT 5u
#define RHMAR 6u
#define WHMAR 7u
#define NCR(r, wr) (040u + 2u * (r) + (wr))

static void power_on(void)
{
    memset(g_mem, 0, sizeof g_mem);
    g_word_runs = false;
    g_io_runs = false;
    g_io_error = false;
    g_attached = true;
    g_read_only = false;
    g_io_rounds = 5;
    g_bad_address = 0xFFFFFFFFu;
    nd_dma_engine_init(&g_dma, &HAL, NULL);
    nd_storage_queue_init(&g_queue, &DEV);
    CHECK(nd_scsi_init(&g_card, 0, &HAL, NULL, &g_dma), "card");
    CHECK(nd_scsi_disc_init(&g_disc, &g_card.bus, DISC_ID, &HAL, NULL, &g_queue, 0, g_buffer),
          "disc");
    CHECK(nd_scsi_connect(&g_card, &g_disc.target), "connect");
    CHECK(nd_scsi_tape_init(&g_tape, &g_card.bus, TAPE_ID, &HAL, NULL, &g_queue, TAPE_UNIT,
                            g_tape_buffer),
          "tape");
    CHECK(nd_scsi_connect(&g_card, &g_tape.target), "connect");
}

static uint16_t rd(uint32_t off)
{
    return g_card.base.vt->read(&g_card.base, g_card.base.start_address + off);
}

static void wr(uint32_t off, uint16_t v)
{
    g_card.base.vt->write(&g_card.base, g_card.base.start_address + off, v);
}

static void round_of_work(void)
{
    g_now++;
    g_card.base.vt->tick(&g_card.base);
    nd_dma_engine_tick(&g_dma);
    nd_storage_queue_tick(&g_queue);
}

static bool pending(void)
{
    return (g_card.base.interrupt_bits & (1u << 11)) != 0;
}

/** Until the card interrupts; takes it with IDENT. */
static bool wait_interrupt(uint32_t rounds)
{
    while (!pending() && rounds > 0)
    {
        round_of_work();
        rounds--;
    }
    if (!pending())
    {
        return false;
    }
    CHECK(g_card.base.vt->ident(&g_card.base, 10) == 0, "IDENT on another level");
    CHECK(g_card.base.vt->ident(&g_card.base, 11) == 0140440, "ident code");
    CHECK(!pending(), "IDENT takes the interrupt away");
    return true;
}

static void set_count(uint32_t n)
{
    wr(NCR(ND_NCR_COUNT_HIGH, 1), (uint16_t)(n >> 16));
    wr(NCR(ND_NCR_COUNT_MID, 1), (uint16_t)((n >> 8) & 0xFFu));
    wr(NCR(ND_NCR_COUNT_LOW, 1), (uint16_t)(n & 0xFFu));
}

static uint32_t get_count(void)
{
    return ((uint32_t)rd(NCR(ND_NCR_COUNT_HIGH, 0)) << 16) |
           ((uint32_t)rd(NCR(ND_NCR_COUNT_MID, 0)) << 8) | rd(NCR(ND_NCR_COUNT_LOW, 0));
}

static void set_mar(uint32_t a)
{
    wr(WHMAR, (uint16_t)(a >> 16));
    wr(WLMAR, (uint16_t)a);
}

static uint32_t get_mar(void)
{
    return ((uint32_t)rd(RHMAR) << 16) | rd(RLMAR);
}

/** The phase out of the auxiliary status register, as ND_SCSI_... lines. */
static uint8_t phase_now(void)
{
    const uint16_t aux = rd(NCR(ND_NCR_AUX_STATUS, 0));
    return (uint8_t)(((aux & ND_NCR_AUX_IO) ? ND_SCSI_IO : 0u) |
                     ((aux & ND_NCR_AUX_CD) ? ND_SCSI_CD : 0u) |
                     ((aux & ND_NCR_AUX_MSG) ? ND_SCSI_MSG : 0u));
}

static uint8_t g_phase;     /* phase at the last interrupt */

/** Rounds between the chip's command and "activate": the card may use them. */
static uint32_t g_before_activate;

/** SINTRAN's DATPH and COMPH: direction, address, count, command. */
static void start_transfer(uint16_t direction, uint32_t at, uint32_t bytes)
{
    uint32_t i;

    wr(WCONT, direction);
    set_mar(at);
    set_count(bytes);
    wr(NCR(ND_NCR_COMMAND, 1), 0224);
    for (i = 0; i < g_before_activate; i++)
    {
        round_of_work();
    }
}

/** Activates, waits, and gives the chip's interrupt register (0 = none came). */
static uint8_t go(uint16_t control)
{
    uint8_t i;

    wr(WCONT, (uint16_t)(control | 5u));
    if (!wait_interrupt(100000))
    {
        return 0;
    }
    CHECK(rd(RSTAU) & ND_SCSI_STAT_READY, "ready after the interrupt");
    g_phase = phase_now();
    i = (uint8_t)rd(NCR(ND_NCR_INTERRUPT, 0));
    return i;
}

static uint8_t select_drive(uint8_t id, bool atn)
{
    wr(WCONT, 0);
    wr(NCR(ND_NCR_DEST_ID, 1), id);
    set_count(0310);                    /* SINTRAN's waiting time */
    wr(NCR(ND_NCR_COMMAND, 1), atn ? 010 : 011);
    return go(0);
}

#define CDB_AT 0x100u

typedef struct result
{
    bool     ok;            /* went through all phases */
    uint8_t  status;
    uint8_t  message;
    uint32_t left;          /* bytes of the data count not moved */
    uint32_t mar;
} result;

static result command(uint8_t id, const uint8_t *cdb, uint32_t cdb_bytes, uint32_t data_at,
                      uint32_t data_bytes)
{
    result r = {false, 0xFF, 0xFF, data_bytes, 0};
    uint32_t guard;
    uint32_t i;

    for (i = 0; i < cdb_bytes; i += 2)
    {
        g_mem[CDB_AT + i / 2] =
            (uint16_t)((cdb[i] << 8) | (i + 1 < cdb_bytes ? cdb[i + 1] : 0));
    }
    if (select_drive(id, true) != ND_NCR_INT_FUNCTION_COMPLETE)
    {
        return r;
    }
    if (go(0) != ND_NCR_INT_BUS_SERVICE)
    {
        return r;
    }
    for (guard = 0; guard < 20; guard++)
    {
        uint8_t was = g_phase;
        uint8_t got;

        switch (was)
        {
        case ND_SCSI_MSG_OUT:
            wr(NCR(ND_NCR_COMMAND, 1), 0124);
            wr(NCR(ND_NCR_DATA, 1), 0200);
            got = go(0);
            break;
        case ND_SCSI_COMMAND:
            start_transfer(ND_SCSI_CTRL_DMA, CDB_AT, cdb_bytes);
            got = go(ND_SCSI_CTRL_DMA);
            break;
        case ND_SCSI_DATA_IN:
        case ND_SCSI_DATA_OUT:
            start_transfer((uint16_t)(ND_SCSI_CTRL_DMA |
                                      (was == ND_SCSI_DATA_IN ? ND_SCSI_CTRL_TO_MEMORY : 0)),
                           data_at, data_bytes);
            got = go((uint16_t)(ND_SCSI_CTRL_DMA |
                                (was == ND_SCSI_DATA_IN ? ND_SCSI_CTRL_TO_MEMORY : 0)));
            r.left = get_count();
            r.mar = get_mar();
            break;
        case ND_SCSI_STATUS:
            wr(NCR(ND_NCR_COMMAND, 1), 0124);
            got = go(0);
            CHECK(rd(NCR(ND_NCR_AUX_STATUS, 0)) & ND_NCR_AUX_DATA_FULL, "status byte is there");
            r.status = (uint8_t)rd(NCR(ND_NCR_DATA, 0));
            CHECK(!(rd(NCR(ND_NCR_AUX_STATUS, 0)) & ND_NCR_AUX_DATA_FULL), "and taken");
            break;
        case ND_SCSI_MSG_IN:
            wr(NCR(ND_NCR_COMMAND, 1), 0124);
            got = go(0);
            CHECK(got == ND_NCR_INT_FUNCTION_COMPLETE, "message in: %02x", got);
            r.message = (uint8_t)rd(NCR(ND_NCR_DATA, 0));
            CHECK(rd(RSTAU) & ND_SCSI_STAT_ACK, "ACK stays on for the message");
            wr(NCR(ND_NCR_COMMAND, 1), 4);
            got = go(0);
            CHECK(got == ND_NCR_INT_DISCONNECTED, "bus free: %02x", got);
            CHECK(!(rd(RSTAU) & (ND_SCSI_STAT_BSY | ND_SCSI_STAT_REQ | ND_SCSI_STAT_ACK)),
                  "no line on");
            r.ok = got == ND_NCR_INT_DISCONNECTED;
            return r;
        default:
            return r;
        }
        if (got != ND_NCR_INT_BUS_SERVICE)
        {
            return r;
        }
    }
    return r;
}

static uint8_t mem_byte(uint32_t word, uint32_t n)
{
    const uint16_t w = g_mem[word + n / 2];
    return (uint8_t)((n & 1u) ? w : (w >> 8));
}

#endif /* SCSI_BENCH_H */
