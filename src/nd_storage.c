/**************************************************************************
** ND STORAGE QUEUE - centralized async block/char storage               **
**                                                                       **
** See nd_storage.h. Structurally identical to nd_dma.c: a FIFO with one **
** request in flight at a time, driven non-blocking over the backing     **
** store's start/poll. It exists so every device shares ONE SD/FAT stack **
** without blocking core 1 and without two devices racing on it.         **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_storage.h"

bool nd_storage_queue_init(nd_storage_queue *q, const nd_storage_dev *dev)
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

bool nd_storage_submit(nd_storage_queue *q, nd_storage_request *req)
{
    if (q == NULL || req == NULL)
        return false;

    /* A block op must have somewhere to move bytes to/from. */
    if ((req->op == ND_STORAGE_READ_BLOCK || req->op == ND_STORAGE_WRITE_BLOCK) &&
        req->buffer == NULL)
        return false;

    if (req->_queued)
        return false;

    req->_next   = NULL;
    req->_queued = true;
    req->done    = false;
    req->error   = false;
    req->result  = 0;

    if (q->_tail == NULL)
        q->_head = req;      /* queue was empty */
    else
        q->_tail->_next = req;
    q->_tail = req;

    return true;
}

/*
 * Retire the head request and message its requester. on_complete may submit the
 * device's next-phase request; the head has already advanced by then.
 */
static void finish_head(nd_storage_queue *q)
{
    nd_storage_request *req = q->_head;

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

void nd_storage_queue_tick(nd_storage_queue *q)
{
    if (q == NULL)
        return;

    nd_storage_request *req = q->_head;   /* active request is the head */
    if (req == NULL)
        return;

    if (!q->_inflight)
    {
        if (q->dev->start(q->dev->ctx, req))
            q->_inflight = true;
        /* backend busy with a prior request that hasn't been polled out yet -
         * retry next tick. */
    }
    else
    {
        if (q->dev->poll(q->dev->ctx, req))
        {
            /* Backend filled req->result / req->error. */
            finish_head(q);
        }
        /* not done yet - poll again next tick */
    }
}

bool nd_storage_queue_idle(const nd_storage_queue *q)
{
    if (q == NULL)
        return true;
    return (q->_head == NULL) && !q->_inflight;
}
