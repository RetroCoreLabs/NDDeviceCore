/**************************************************************************
** ND CHARACTER QUEUE - byte-at-a-time device seam                       **
**                                                                       **
** See nd_char.h. Same FIFO + one-in-flight discipline as nd_dma.c /     **
** nd_storage.c: character devices share one endpoint set without racing **
** and without blocking core 1. The queue is op-agnostic; GET vs PUT and **
** live-vs-file behaviour all live in the nd_char_dev backend.           **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_char.h"

#include <stddef.h>

bool nd_char_queue_init(nd_char_queue *q, const nd_char_dev *dev)
{
    if (q == NULL || dev == NULL)
        return false;

    if (dev->start == NULL || dev->poll == NULL || dev->busy == NULL)
        return false;

    q->dev       = dev;
    q->_head     = NULL;
    q->_tail     = NULL;
    q->_inflight = false;
    return true;
}

bool nd_char_submit(nd_char_queue *q, nd_char_request *req)
{
    if (q == NULL || req == NULL)
        return false;

    if (req->_queued)
        return false;

    req->_next      = NULL;
    req->_queued    = true;
    req->done       = false;
    req->error      = false;
    req->have_byte  = false;
    req->value_in   = -1;

    if (q->_tail == NULL)
        q->_head = req;
    else
        q->_tail->_next = req;
    q->_tail = req;

    return true;
}

static void finish_head(nd_char_queue *q)
{
    nd_char_request *req = q->_head;

    q->_head = req->_next;
    if (q->_head == NULL)
        q->_tail = NULL;

    req->_next   = NULL;
    req->_queued = false;
    req->done    = true;
    q->_inflight = false;

    if (req->on_complete != NULL)
        req->on_complete(req->requester, req);
}

void nd_char_queue_tick(nd_char_queue *q)
{
    if (q == NULL)
        return;

    nd_char_request *req = q->_head;
    if (req == NULL)
        return;

    if (!q->_inflight)
    {
        if (q->dev->start(q->dev->ctx, req))
            q->_inflight = true;
    }
    else
    {
        if (q->dev->poll(q->dev->ctx, req))
            finish_head(q);
    }
}

bool nd_char_queue_idle(const nd_char_queue *q)
{
    if (q == NULL)
        return true;
    return (q->_head == NULL) && !q->_inflight;
}

void nd_char_reset_channel(nd_char_queue *q, uint8_t channel)
{
    if (q == NULL || q->dev == NULL)
        return;
    if (q->dev->reset != NULL)
        q->dev->reset(q->dev->ctx, channel);
}
