/**************************************************************************
** WINCHESTER CONFORMANCE TRACE - Pico / NDDeviceCore side                **
**                                                                        **
** Walks WD_CONFORMANCE_SEQ (test/wd_conformance_seq.h) against the       **
** portable core nd_winchester.c and prints a canonical trace on stdout.  **
**                                                                        **
** The counterpart driver lives in the nd100x repository as               **
** tests/wd_trace.c and walks the byte-identical copy of the same         **
** sequence header against the synchronous nd100x model. Diffing the two  **
** traces is what proves the port is bit-identical rather than merely     **
** similar - see docs, and the runner script tools/wd-crosscheck.sh.      **
**                                                                        **
** The trace format is deliberately dumb and stable:                      **
**   NNN OP ARG VALUE                                                     **
** with every number in octal, so a divergence is a one-line diff.        **
** The trailing description is NOT printed - it would make an edit to a   **
** comment look like a behavioural difference.                            **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_winchester.h"
#include "wd_conformance_seq.h"

/* --- minimal fake bus: RAM + a non-blocking per-word DMA master --------- */

#define RAM_WORDS   8192
#define DMA_LATENCY 2

typedef struct
{
    uint16_t ram[RAM_WORDS];
    bool     pending;
    uint32_t addr;
    bool     is_write;
    uint16_t wdata;
    int      latency;
} tr_bus;

static bool tr_dma_start(void *ctx, uint32_t address, bool is_write, uint16_t wdata)
{
    tr_bus *b = (tr_bus *)ctx;
    if (b->pending)
        return false;
    b->pending  = true;
    b->addr     = address;
    b->is_write = is_write;
    b->wdata    = wdata;
    b->latency  = DMA_LATENCY;
    return true;
}

static bool tr_dma_poll(void *ctx, uint16_t *out_rdata, bool *out_err)
{
    tr_bus *b = (tr_bus *)ctx;
    if (!b->pending)
        return false;
    if (--b->latency > 0)
        return false;
    b->pending = false;
    if (out_err)
        *out_err = false;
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

static bool tr_dma_busy(void *ctx) { return ((tr_bus *)ctx)->pending; }

static const nd_bus_hal TR_HAL = {
    .irq_set = NULL, .dma_start = tr_dma_start, .dma_poll = tr_dma_poll,
    .dma_busy = tr_dma_busy, .ticks = NULL
};

/* --- minimal fake media ------------------------------------------------- *
 * Reports the smallest tabled Winchester (CDC-9415-5 Wren) so both sides
 * select the same 5/9/697 geometry. Reads return zeros; the DATA is not part
 * of the cross-check, only the register behaviour is. */

#define TR_MEDIA_BYTES 65536u
#define TR_WD_BYTES    32117760u   /* 5 * 9 * 697 * 1024 */

typedef struct
{
    uint8_t media[TR_MEDIA_BYTES];
    bool    pending;
    int     latency;
} tr_store;

static bool tr_st_start(void *ctx, nd_storage_request *req)
{
    tr_store *s = (tr_store *)ctx;
    (void)req;
    if (s->pending)
        return false;
    s->pending = true;
    s->latency = 2;
    return true;
}

static bool tr_st_poll(void *ctx, nd_storage_request *req)
{
    tr_store *s = (tr_store *)ctx;
    if (!s->pending)
        return false;
    if (--s->latency > 0)
        return false;
    s->pending = false;

    if (req->position + req->byte_count > TR_MEDIA_BYTES)
    {
        req->error  = true;
        req->result = 0;
        req->done   = true;
        return true;
    }

    if (req->op == ND_STORAGE_READ_BLOCK)
        memcpy(req->buffer, s->media + req->position, req->byte_count);
    else
        memcpy(s->media + req->position, req->buffer, req->byte_count);

    req->result = (int32_t)req->byte_count;
    req->error  = false;
    req->done   = true;
    return true;
}

static bool tr_st_busy(void *ctx) { return ((tr_store *)ctx)->pending; }

static bool tr_st_info(void *ctx, uint8_t unit, uint64_t *sz, bool *ro, bool *att)
{
    (void)ctx;
    if (unit >= ND_WD_MAX_UNITS)
        return false;
    if (sz)  *sz  = TR_WD_BYTES;
    if (ro)  *ro  = false;
    if (att) *att = true;
    return true;
}

/* ------------------------------------------------------------------------ */

static tr_bus   g_bus;
static tr_store g_store;

int main(void)
{
    nd_storage_dev   sdev;
    nd_dma_engine    eng;
    nd_storage_queue queue;
    static nd_winchester wd;
    nd_device *dev;
    size_t i;

    memset(&g_bus, 0, sizeof(g_bus));
    memset(&g_store, 0, sizeof(g_store));

    sdev.start = tr_st_start;
    sdev.poll  = tr_st_poll;
    sdev.busy  = tr_st_busy;
    sdev.info  = tr_st_info;
    sdev.ctx   = &g_store;

    nd_dma_engine_init(&eng, &TR_HAL, &g_bus);
    nd_storage_queue_init(&queue, &sdev);

    if (!nd_winchester_init(&wd, 0, &TR_HAL, &g_bus, &eng, &queue))
    {
        printf("INIT FAILED\n");
        return 1;
    }
    dev = nd_winchester_device(&wd);

    for (i = 0; i < WD_CONFORMANCE_SEQ_LEN; i++)
    {
        const wds_step *s = &WD_CONFORMANCE_SEQ[i];

        switch (s->op)
        {
        case WDS_RESET:
            dev->vt->reset(dev);
            printf("%03u RESET\n", (unsigned)i);
            break;

        case WDS_WRITE:
            dev->vt->write(dev, dev->start_address + s->arg, (uint16_t)s->val);
            printf("%03u WRITE %u %06o\n", (unsigned)i, s->arg, s->val);
            break;

        case WDS_READ:
        {
            uint16_t v = dev->vt->read(dev, dev->start_address + s->arg);
            printf("%03u READ %u %06o\n", (unsigned)i, s->arg, v);
            break;
        }

        case WDS_IDENT:
        {
            uint16_t v = dev->vt->ident(dev, (uint16_t)s->arg);
            printf("%03u IDENT %u %06o\n", (unsigned)i, s->arg, v);
            break;
        }

        case WDS_INTBITS:
            printf("%03u INTBITS %u\n", (unsigned)i,
                   (dev->interrupt_bits & (uint16_t)(1u << 11)) ? 1u : 0u);
            break;

        case WDS_SETTLE:
        {
            /* The Pico core is asynchronous: pump the shared engines until the
             * phase machine is idle. The nd100x counterpart is synchronous and
             * treats this step as a no-op - which is exactly why SETTLE prints
             * nothing, so the two traces still line up. */
            int guard = 0;
            while ((wd.phase != ND_WD_PHASE_IDLE ||
                    !nd_dma_engine_idle(&eng) ||
                    !nd_storage_queue_idle(&queue)) && guard < 2000000)
            {
                dev->vt->tick(dev);
                nd_dma_engine_tick(&eng);
                nd_storage_queue_tick(&queue);
                guard++;
            }
            break;
        }
        }
    }

    printf("END %u\n", (unsigned)WD_CONFORMANCE_SEQ_LEN);
    return 0;
}
