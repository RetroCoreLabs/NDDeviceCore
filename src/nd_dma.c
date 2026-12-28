/**************************************************************************
** ND DMA ENGINE - the single arbitrated bus master                      **
**                                                                        **
** See nd_dma.h for the contract. The engine is a tiny FIFO + a per-word **
** start/poll state machine over hal->dma_start / hal->dma_poll. It does **
** exactly ONE bus action per tick (issue one word, or poll the word in  **
** flight), so it never blocks the caller and can never have two masters **
** on the bus at once: a second device's request simply sits in the      **
** queue behind the first.                                                **
**                                                                        **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_dma.h"

#include <stddef.h>

bool nd_dma_engine_init(nd_dma_engine *e, const nd_bus_hal *hal, void *ctx)
{
    if (e == NULL || hal == NULL)
        return false;

    /* The engine IS the DMA master; these primitives are mandatory. */
    if (hal->dma_start == NULL || hal->dma_poll == NULL || hal->dma_busy == NULL)
        return false;

    e->hal       = hal;
    e->ctx       = ctx;
    e->_head     = NULL;
    e->_tail     = NULL;
    e->_inflight = false;
    return true;
}

uint16_t nd_dma_media_fetch(void *requester, const nd_dma_request *req, uint32_t index)
{
    (void)requester;
    return nd_media_word(req->buffer, index);
}

void nd_dma_media_store(void *requester, nd_dma_request *req, uint32_t index,
                        uint16_t value)
{
    (void)requester;
    nd_media_set_word(req->buffer, index, value);
}

bool nd_dma_submit(nd_dma_engine *e, nd_dma_request *req)
{
    return nd_dma_submit_words(e, req, NULL, NULL);
}

bool nd_dma_submit_words(nd_dma_engine *e, nd_dma_request *req,
                         nd_dma_fetch_fn fetch, nd_dma_store_fn store)
{
    if (e == NULL || req == NULL)
        return false;

    /* A buffer is mandatory for any real transfer; a zero-word request (used
     * to sequence a completion with no bus cycle) may omit it. */
    if (req->word_count > 0 && req->buffer == NULL)
        return false;

    /* One block is the hard cap: larger transfers are the DRIVER's job to
     * chunk, so a request that exceeds it is a driver bug, not a queue entry. */
    if (req->word_count > ND_DMA_MAX_WORDS)
        return false;

    /* Refuse a request that is already sitting in some queue. */
    if (req->_queued)
        return false;

    req->_next   = NULL;
    req->_index  = 0;
    req->_queued = true;
    req->_fetch  = fetch;
    req->_store  = store;
    req->done    = false;
    req->error   = false;

    /* Append to the FIFO tail - strict in-order service. */
    if (e->_tail == NULL)
        e->_head = req;      /* queue was empty */
    else
        e->_tail->_next = req;
    e->_tail = req;

    return true;
}

/*
 * Retire the request at the head of the queue: dequeue it, publish its result,
 * and MESSAGE the requester. Called from tick() only. on_complete may safely
 * submit the device's next-phase request - by the time it runs, the head has
 * already advanced and _inflight is clear.
 */
static void finish_head(nd_dma_engine *e, bool error)
{
    nd_dma_request *req = e->_head;

    e->_head = req->_next;
    if (e->_head == NULL)
        e->_tail = NULL;

    req->_next   = NULL;
    req->_queued = false;
    req->error   = error;
    req->words_moved = req->_index;   /* the failing word is not counted */
    req->done    = true;
    e->_inflight = false;

    if (req->on_complete != NULL)
        req->on_complete(req->requester, req);
}

bool nd_dma_engine_tick(nd_dma_engine *e)
{
    if (e == NULL)
        return false;

    nd_dma_request *req = e->_head;   /* the active request is always the head */
    if (req == NULL)
        return false;                       /* nothing queued */

    /* A zero-word request finishes with no bus cycle - it only exists to route
     * an ordered completion. */
    if (req->word_count == 0)
    {
        finish_head(e, false);
        return true;
    }

    if (!e->_inflight)
    {
        /* Issue one word. On a memory write we present the buffer word; on a
         * read the master ignores wdata. */
        uint32_t a        = req->mem_addr + req->_index;
        bool     is_write = (req->dir == ND_DMA_TO_MEMORY);
        uint16_t wdata    = 0u;

        if (is_write)
            wdata = (req->_fetch != NULL)
                        ? req->_fetch(req->requester, req, req->_index)
                        : req->buffer[req->_index];

        if (e->hal->dma_start(e->ctx, a, is_write, wdata))
            e->_inflight = true;
        /* If the master would not accept it we are not really the sole master;
         * harmless - just retry next tick. */
    }
    else
    {
        uint16_t rdata = 0;
        bool     err   = false;

        if (e->hal->dma_poll(e->ctx, &rdata, &err))
        {
            /* This word completed. */
            e->_inflight = false;

            if (err)
            {
                /* Bus error/timeout ends the whole request immediately. */
                finish_head(e, true);
                return true;
            }

            if (req->dir == ND_DMA_FROM_MEMORY)
            {
                if (req->_store != NULL)
                    req->_store(req->requester, req, req->_index, rdata);
                else
                    req->buffer[req->_index] = rdata;
            }

            req->_index++;
            if (req->_index >= req->word_count)
            {
                finish_head(e, false);
                return true;
            }
        }
        /* Not acked yet - poll again next tick. */
    }
    return false;
}

bool nd_dma_engine_idle(const nd_dma_engine *e)
{
    if (e == NULL)
        return true;
    return (e->_head == NULL) && !e->_inflight;
}
