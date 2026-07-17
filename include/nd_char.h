/**************************************************************************
** ND CHARACTER SEAM - byte-at-a-time devices                            **
**                                                                       **
** The one seam shared by every CHARACTER device: papertape reader/punch,**
** terminals, serial lines, the line printer. These are byte-at-a-time   **
** and IOX-driven - NOT block/DMA - so they do not touch nd_dma_engine   **
** or nd_storage (which is block-only). A character device buffers ONE   **
** byte in each direction (exactly what the ND papertape/terminal        **
** registers do) and uses this seam to fill/drain that one byte.         **
**                                                                       **
** WHY A SEPARATE SEAM (not nd_storage):                                 **
**   - A live endpoint (terminal, serial) has no media position; forcing **
**     a byte-position onto it is meaningless.                           **
**   - Input on a live endpoint is PUSHED (the user types) - there is no **
**     position to read from, a byte simply arrives.                     **
**   - A file-backed stream (papertape) needs REWIND on device clear,    **
**     which a block/position model does not express.                    **
**                                                                       **
** BACKING IS HIDDEN. The same seam serves a tape image FILE (core 0),   **
** a USB-CDC console, or a TCP socket; only the nd_char_dev implementation**
** differs. On the RP2350 that backend lives on core 0; a character      **
** device on core 1 never blocks. In host tests / the sim the backend    **
** answers on the same tick and the identical device code runs unchanged.**
**                                                                       **
** ASYNC, like the DMA and storage seams: a device SUBMITS a get/put and **
** is MESSAGED back. But get() may also complete with "no byte yet"      **
** (out.have_byte == false) so a reader can poll a live line without      **
** blocking, and the backend may PUSH input independently (rx_ready).    **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_CHAR_H
#define ND_CHAR_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    ND_CHAR_GET = 0,  /**< pull one byte IN  from the endpoint (rx)  */
    ND_CHAR_PUT = 1   /**< push one byte OUT to the endpoint  (tx)   */
} nd_char_op;

typedef struct nd_char_request nd_char_request;

/** Completion message, fired from nd_char_queue_tick() on the finishing tick. */
typedef void (*nd_char_complete_fn)(void *requester, nd_char_request *req);

/**
 * One queued character request. The device owns this struct.
 */
struct nd_char_request
{
    nd_char_op op;
    uint8_t    channel;             /**< line / unit (terminal number, tape drive) */
    uint8_t    value;               /**< PUT: the byte to send                 */

    void      *requester;
    nd_char_complete_fn on_complete;

    /* ---- result, valid once done == true ---- */
    bool       done;
    bool       error;               /**< endpoint gone / write failed          */
    bool       have_byte;           /**< GET: a byte was available (else none) */
    int32_t    value_in;            /**< GET: the byte (0..255), or -1 at EOF  */

    /* ---- queue-private ---- */
    nd_char_request *_next;
    bool       _queued;
};

/**
 * A character endpoint (tape file / console / socket). The queue drives it
 * non-blocking: start begins one op, poll finishes it. Optional rx_ready lets
 * a live endpoint report unsolicited input so a device can raise its receive
 * interrupt without polling.
 */
typedef struct nd_char_dev
{
    /** Begin req. Return true if accepted, false if the backend is busy. */
    bool (*start)(void *ctx, nd_char_request *req);

    /** Poll req. Return true once finished (fills have_byte/value_in/error). */
    bool (*poll)(void *ctx, nd_char_request *req);

    /** True while a request is in flight. */
    bool (*busy)(void *ctx);

    /**
     * OPTIONAL. True if the channel has an input byte waiting (live rx). Lets a
     * terminal driver assert receive-ready without issuing a GET first. NULL
     * for pure file backends (papertape), where a GET is always answered.
     */
    bool (*rx_ready)(void *ctx, uint8_t channel);

    /**
     * OPTIONAL. Reset a channel's stream (papertape rewind on device clear).
     * NULL for live endpoints, where rewind is meaningless.
     */
    void (*reset)(void *ctx, uint8_t channel);

    void *ctx;
} nd_char_dev;

/**
 * The shared character queue (one per endpoint set). Serialises byte ops from
 * all character devices onto the backend, one at a time, in FIFO order.
 */
typedef struct nd_char_queue
{
    const nd_char_dev *dev;
    nd_char_request   *_head;
    nd_char_request   *_tail;
    bool               _inflight;
} nd_char_queue;

/** @return false if q or dev is NULL, or dev lacks start/poll/busy. */
bool nd_char_queue_init(nd_char_queue *q, const nd_char_dev *dev);

/** Submit a request (FIFO). Must stay alive until completion. */
bool nd_char_submit(nd_char_queue *q, nd_char_request *req);

/** Advance by at most one backend action. Never blocks. Fires on_complete. */
void nd_char_queue_tick(nd_char_queue *q);

/** True when nothing is active or queued. */
bool nd_char_queue_idle(const nd_char_queue *q);

/** Convenience: reset a channel's stream if the backend supports it. */
void nd_char_reset_channel(nd_char_queue *q, uint8_t channel);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_CHAR_H */
