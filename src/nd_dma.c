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
    e->_finished = false;
    e->_failed   = false;
    e->_local    = NULL;
    e->_single   = NULL;
    e->_single_inflight = false;
    return true;
}

void nd_dma_engine_set_local(nd_dma_engine *e, const nd_dma_local *local)
{
    if (e != NULL)
        e->_local = local;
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
    return nd_dma_submit_guarded(e, req, fetch, store, NULL);
}

static bool submit(nd_dma_engine *e, nd_dma_request *req,
                   nd_dma_fetch_fn fetch, nd_dma_store_fn store,
                   const volatile bool *cancel, bool all_words)
{
    uint32_t was;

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
    req->_cancel = cancel;
    req->_all_words = all_words;
    req->done    = false;
    req->error   = false;

    /* Append to the FIFO tail - strict in-order service. */
    was = nd_hal_lock(e->hal, e->ctx);
    if (e->_tail == NULL)
        e->_head = req;      /* queue was empty */
    else
        e->_tail->_next = req;
    e->_tail = req;
    nd_hal_unlock(e->hal, e->ctx, was);

    return true;
}

bool nd_dma_submit_guarded(nd_dma_engine *e, nd_dma_request *req,
                           nd_dma_fetch_fn fetch, nd_dma_store_fn store,
                           const volatile bool *cancel)
{
    return submit(e, req, fetch, store, cancel, false);
}

bool nd_dma_submit_all_words(nd_dma_engine *e, nd_dma_request *req,
                             nd_dma_fetch_fn fetch, nd_dma_store_fn store,
                             const volatile bool *cancel)
{
    return submit(e, req, fetch, store, cancel, true);
}

static void single_done(nd_dma_engine *e, nd_dma_single *s, uint16_t rdata, bool error)
{
    e->_single = NULL;
    if (!s->is_write && !error)
        s->data = rdata;
    s->pending = false;
    if (s->on_done != NULL)
        s->on_done(s->requester, s, error);
}

bool nd_dma_single_word(nd_dma_engine *e, nd_dma_single *s)
{
    const uint32_t was = nd_hal_lock(e->hal, e->ctx);
    const bool     ok  = e->_single == NULL && !s->pending;

    if (ok)
    {
        e->_single    = s;
        s->pending    = true;
        s->called_off = false;
        if (e->_local != NULL && e->_local->claims(e->_local->ctx, s->mem_addr))
        {
            uint16_t rdata = 0;
            if (s->is_write)
                e->_local->write(e->_local->ctx, s->mem_addr, s->data);
            else
                rdata = e->_local->read(e->_local->ctx, s->mem_addr);
            single_done(e, s, rdata, false);
        }
    }
    nd_hal_unlock(e->hal, e->ctx, was);
    return ok;
}

/* The device has called its request off: it ends here, before its next word.
 * Not while a word is on the bus, that one is taken first. */
static bool called_off(nd_dma_engine *e)
{
    const nd_dma_request *req = e->_head;

    if (e->_finished || req->_cancel == NULL || !*req->_cancel)
        return false;
    e->_failed   = true;
    e->_finished = true;
    return true;
}

/* Is the next word of the head request in our own memory? */
static bool next_is_local(const nd_dma_engine *e)
{
    return e->_local != NULL &&
           e->_local->claims(e->_local->ctx, e->_head->mem_addr + e->_head->_index);
}

/* Move words of our own memory, no bus cycle. Only with no word on the bus: the
 * bus side leaves the request alone then (nd_dma_engine_word). It is kept out
 * for one word at a time, because it answers the CPU's cycles to this same
 * memory and must not meet a word that is half stored.
 * The step to the next word is under the lock too: where the bus side runs on
 * another core it looks at the request at any moment, and between "one further"
 * and "that was the last" it would start a word behind the end. */
static void local_words(nd_dma_engine *e)
{
    nd_dma_request *req = e->_head;
    uint32_t        n;

    for (n = 0; n < ND_DMA_LOCAL_WORDS_PER_TICK && !e->_finished && next_is_local(e); n++)
    {
        const uint32_t i    = req->_index;
        const uint32_t addr = req->mem_addr + i;
        uint32_t       was;
        uint16_t       data;

        if (req->dir == ND_DMA_TO_MEMORY)
        {
            data = (req->_fetch != NULL) ? req->_fetch(req->requester, req, i) : req->buffer[i];
            was  = nd_hal_lock(e->hal, e->ctx);
            if (called_off(e))
            {
                nd_hal_unlock(e->hal, e->ctx, was);
                return;
            }
            e->_local->write(e->_local->ctx, addr, data);
        }
        else
        {
            was  = nd_hal_lock(e->hal, e->ctx);
            data = e->_local->read(e->_local->ctx, addr);
            nd_hal_unlock(e->hal, e->ctx, was);
            if (req->_store != NULL)
                req->_store(req->requester, req, i, data);
            else
                req->buffer[i] = data;
            was = nd_hal_lock(e->hal, e->ctx);
        }
        if (++req->_index >= req->word_count)
            e->_finished = true;
        nd_hal_unlock(e->hal, e->ctx, was);
    }
}

/* Start the next word of the head request, if one is to be started. Bus side:
 * called with the bus side kept out, or from it. */
static void start_word(nd_dma_engine *e)
{
    nd_dma_request *req = e->_head;   /* the active request is always the head */
    uint16_t wdata = 0u;
    bool     is_write;

    if (e->_single != NULL)
    {
        /* Goes first. While it waits for the bus master nothing else starts. */
        nd_dma_single *s = e->_single;
        if (!e->_inflight && e->hal->dma_start(e->ctx, s->mem_addr, s->is_write, s->data))
        {
            e->_inflight        = true;
            e->_single_inflight = true;
        }
        return;
    }

    if (req == NULL || req->word_count == 0u || e->_inflight || e->_finished ||
        called_off(e) || next_is_local(e))
        return;                       /* our own memory: local_words() */

    /* On a memory write we present the buffer word; on a read the master
     * ignores wdata. */
    is_write = (req->dir == ND_DMA_TO_MEMORY);
    if (is_write)
        wdata = (req->_fetch != NULL) ? req->_fetch(req->requester, req, req->_index)
                                      : req->buffer[req->_index];

    /* If the master would not accept it we are not really the sole master;
     * harmless - the next tick tries again. */
    if (e->hal->dma_start(e->ctx, req->mem_addr + req->_index, is_write, wdata))
        e->_inflight = true;
}

/* Take the word in flight if the master has finished it. Bus side, as above.
 * @return true if a word was taken. */
static bool take_word(nd_dma_engine *e)
{
    nd_dma_request *req = e->_head;
    uint16_t rdata = 0;
    bool     err   = false;

    if (!e->_inflight)
        return false;
    if (e->_single_inflight)
    {
        nd_dma_single *s = e->_single;
        if (!e->hal->dma_poll(e->ctx, &rdata, &err))
        {
            /* As below: a master clear makes the bus master drop its word. */
            if (!s->called_off || e->hal->dma_busy(e->ctx))
                return false;
            err = true;
        }
        e->_inflight        = false;
        e->_single_inflight = false;
        single_done(e, s, rdata, err);
        return true;
    }
    if (!e->hal->dma_poll(e->ctx, &rdata, &err))
    {
        /* Not acked yet - or never: a master clear makes the bus master drop its
         * word, and calls the request off too (nd_dma_submit_guarded). */
        if (req->_cancel == NULL || !*req->_cancel || e->hal->dma_busy(e->ctx))
            return false;
        err = true;
    }

    e->_inflight = false;
    if (err)
    {
        /* Bus error/timeout ends the whole request immediately - but for a card
         * that counts on (nd_dma_submit_all_words). Called off ends that too. */
        e->_failed = true;
        if (!req->_all_words || (req->_cancel != NULL && *req->_cancel))
        {
            e->_finished = true;
            return true;
        }
    }

    if (req->dir == ND_DMA_FROM_MEMORY)
    {
        if (req->_store != NULL)
            req->_store(req->requester, req, req->_index, rdata);
        else
            req->buffer[req->_index] = rdata;
    }
    if (++req->_index >= req->word_count)
        e->_finished = true;
    return true;
}

bool nd_dma_engine_word(nd_dma_engine *e)
{
    if (e == NULL)
        return false;
    (void)take_word(e);
    start_word(e);                      /* nothing if a word is in flight */
    return e->_finished;
}

/* ONE bus action, and if that was the last of the request (or it had ended in
 * nd_dma_engine_word): dequeue it, publish its result, and MESSAGE the
 * requester. on_complete may safely submit the device's next-phase request - by
 * the time it runs, the head has already advanced. It runs with the bus side
 * let in again: it may take long.
 * bus: this thread is the bus side too (nd_dma_engine_tick). */
ND_UNLOCKED_LOOK static const nd_dma_single *look_single(const nd_dma_engine *e)
{
    return e->_single;
}

static bool engine_step(nd_dma_engine *e, bool bus)
{
    nd_dma_request *req;
    uint32_t        was;

    if (e == NULL || (e->_head == NULL && look_single(e) == NULL))
        return false;                       /* nothing queued */

    was = nd_hal_lock(e->hal, e->ctx);
    req = e->_head;
    if (req == NULL || (e->_single != NULL && !e->_finished))
    {
        /* Only the single word, or the single word first. */
        if (bus)
            (void)nd_dma_engine_word(e);
        nd_hal_unlock(e->hal, e->ctx, was);
        return false;
    }
    if (req->word_count == 0u)
        e->_finished = true;                /* no bus cycle: it only exists to  *
                                             * route an ordered completion      */
    else if (e->_inflight)
    {
        if (bus)
            (void)take_word(e);
    }
    else if (!e->_finished && !called_off(e) && next_is_local(e))
    {
        nd_hal_unlock(e->hal, e->ctx, was);
        local_words(e);
        was = nd_hal_lock(e->hal, e->ctx);
    }
    else if (bus)
        start_word(e);

    if (!e->_finished)
    {
        nd_hal_unlock(e->hal, e->ctx, was);
        return false;
    }

    e->_head = req->_next;
    if (e->_head == NULL)
        e->_tail = NULL;
    req->_next       = NULL;
    req->_queued     = false;
    req->error       = e->_failed;
    req->words_moved = req->_index;         /* the failing word is not counted */
    req->done        = true;
    e->_finished     = false;
    e->_failed       = false;
    nd_hal_unlock(e->hal, e->ctx, was);

    if (req->on_complete != NULL)
        req->on_complete(req->requester, req);
    return true;
}

bool nd_dma_engine_tick(nd_dma_engine *e)
{
    return engine_step(e, true);
}

bool nd_dma_engine_work(nd_dma_engine *e)
{
    return engine_step(e, false);
}

bool nd_dma_engine_has_work(const nd_dma_engine *e)
{
    const nd_dma_request *req = (e != NULL) ? e->_head : NULL;

    return req != NULL && !e->_inflight &&
           (e->_finished || req->word_count == 0u || next_is_local(e));
}

ND_UNLOCKED_LOOK bool nd_dma_engine_idle(const nd_dma_engine *e)
{
    if (e == NULL)
        return true;
    return (e->_head == NULL) && !e->_inflight && e->_single == NULL;
}
