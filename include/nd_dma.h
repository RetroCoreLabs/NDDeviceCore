/**************************************************************************
** ND DMA ENGINE - the single arbitrated bus master                      **
**                                                                        **
** There is exactly ONE DMA master on an ND-100 bus at a time (real bus  **
** arbitration: BREQ / INGRANT grant the bus to one card). So this       **
** engine is a shared, serialised resource: device cores never touch the **
** bus (hal->dma_*) themselves - they SUBMIT a request and are MESSAGED  **
** back on completion. The engine owns a FIFO queue and services exactly **
** one request at a time, so two devices asking to DMA at once can never **
** collide on the bus interface; the second simply waits its turn.       **
**                                                                        **
** The engine is the ONLY thing that is non-blocking against the seam:   **
** it drives hal->dma_start / dma_poll one bus word per tick (mirroring  **
** ND_DMA_MASTER.v's client port and runSim's dma_test_tick). A device   **
** driver stays close to the C# oracle (RetroCore NDBusDeviceBase): it   **
** fills or drains a plain word buffer via storage I/O, hands the buffer **
** to this engine, and does its status write-back + interrupt when the   **
** completion message arrives. Nothing in a driver ever blocks.          **
**                                                                        **
** This mirrors how the real 3112 / SMD cards work: the card's Z80 has a **
** local buffer and a DMA sequencer; the sequencer is the bus master and **
** the command logic sits on top of it.                                  **
**                                                                        **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_DMA_H
#define ND_DMA_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_bus_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * The DMA block size, in bytes and words. This is the ND page size (2048
 * bytes) and the largest single DMA transfer any ND card does. Every driver
 * owns ONE statically-allocated buffer of this size (no malloc/free anywhere)
 * and CHUNKS a larger transfer into block-at-a-time DMA requests: fill/drain
 * the block buffer via storage I/O, submit one <= ND_DMA_MAX_WORDS request,
 * repeat. So the engine never sees a request larger than one block.
 */
#define ND_DMA_BLOCK_BYTES 2048u
#define ND_DMA_MAX_WORDS   (ND_DMA_BLOCK_BYTES / 2u) /* 1024 words */

/*
 * WHERE THIS RUNS: the engine is ticked on the core that owns the PIO and the
 * bus interface signals - core 1 on the RP2350 (bare metal), the eval loop in
 * the sim. The device drivers run on that SAME core, so completion messages
 * are ordinary same-core calls, not a cross-core hand-off. Core 0 (FreeRTOS,
 * UI, SD) never touches the engine.
 */

/** Transfer direction, from the requesting device's point of view. */
typedef enum
{
    ND_DMA_TO_MEMORY   = 0, /**< device buffer -> ND memory  (bus WRITE) */
    ND_DMA_FROM_MEMORY = 1  /**< ND memory -> device buffer  (bus READ)  */
} nd_dma_dir;

typedef struct nd_dma_request nd_dma_request;

/**
 * Completion message. Called from nd_dma_engine_tick() on the tick the
 * request finishes (or fails), on the same core that ticks the engine - so it
 * runs in the core-1 bus loop / the sim eval, and must itself never block.
 * @param requester the request's requester pointer (route back to the device)
 * @param req       the completed request (req->error tells you if it failed)
 */
typedef void (*nd_dma_complete_fn)(void *requester, nd_dma_request *req);

/**
 * Per-word work, done as each word passes - as a real controller does it, on
 * the serial stream, not on a whole sector afterwards.
 *
 * WHY: everything here runs in the loop that answers the ND-100 bus, and the
 * CPU gives up after 8 us. A loop over a whole sector in a completion callback
 * (byte order, compare) held that loop for 21 us (floppy) and 63 us (SMD) on
 * the RP2350. One word at a time costs next to nothing, and takes
 * no extra ticks.
 *
 * fetch: ND_DMA_TO_MEMORY, gives word 'index' of the request. Words are asked
 *        for in order, but the same word may be asked for AGAIN when the bus
 *        master did not accept it.
 * store: ND_DMA_FROM_MEMORY, takes word 'index', once, after it arrived
 *        without error.
 */
typedef uint16_t (*nd_dma_fetch_fn)(void *requester, const nd_dma_request *req,
                                    uint32_t index);
typedef void (*nd_dma_store_fn)(void *requester, nd_dma_request *req,
                                uint32_t index, uint16_t value);

/**
 * One queued DMA request. The DEVICE owns the storage for this struct and for
 * the word buffer; the engine borrows both from submit until completion. Do
 * not touch a request (or its buffer) between submit and completion.
 */
struct nd_dma_request
{
    /* ---- filled by the device before nd_dma_submit() ---- */
    nd_dma_dir dir;                 /**< direction                              */
    uint32_t   mem_addr;            /**< ND WORD address of the first word      */
    uint16_t  *buffer;             /**< device buffer, >= word_count words     */
    uint32_t   word_count;          /**< number of words to move (0 is legal)   */
    void      *requester;           /**< opaque, handed back on completion      */
    nd_dma_complete_fn on_complete; /**< completion message; may be NULL (poll) */

    /* ---- result, valid once done == true ---- */
    bool done;                      /**< set true when the transfer finishes    */
    bool error;                     /**< true on a bus error/timeout            */
    /** Words that completed before the request ended. word_count on success;
     *  on a bus error, the index of the word that failed (that word did not
     *  move; after nd_dma_submit_all_words it is word_count). A device whose address counter steps with every word moved -
     *  the Winchester compare, for one - reads this to leave its counters at
     *  the failing word, as the card does. */
    uint32_t words_moved;

    /* ---- engine-private; do not read or write ---- */
    nd_dma_request *_next;          /**< FIFO link                              */
    uint32_t        _index;         /**< words moved so far                     */
    bool            _queued;        /**< owned by an engine right now           */
    nd_dma_fetch_fn _fetch;         /**< NULL: buffer[index] as it is           */
    nd_dma_store_fn _store;         /**< NULL: buffer[index] as it is           */
    const volatile bool *_cancel;   /**< NULL, or see nd_dma_submit_guarded     */
    bool            _all_words;     /**< see nd_dma_submit_all_words            */
};

/**
 * The engine. One instance per bus (i.e. one per consumer). All the device
 * cores on that bus share it.
 */
struct nd_dma_local;

/**
 * One word NOW, in front of whatever is queued: see nd_dma_single_word(). The
 * device owns the struct and leaves it alone while pending is true.
 */
typedef struct nd_dma_single
{
    uint32_t mem_addr;
    bool     is_write;              /**< towards the ND-100's memory          */
    uint16_t data;                  /**< the word to write, or the word read  */
    void    *requester;
    /** The word is over. Runs on the BUS side, under the lock, so it is as
     *  short as a register access. */
    void   (*on_done)(void *requester, struct nd_dma_single *s, bool error);
    bool     pending;               /**< waits, or is on the bus              */
    bool     called_off;            /**< set by the device at a master clear  */
} nd_dma_single;

typedef struct nd_dma_engine
{
    const nd_bus_hal *hal;
    void             *ctx;          /**< passed to every hal->dma_* call        */

    nd_dma_request *_head;          /**< FIFO front (the active request)        */
    nd_dma_request *_tail;          /**< FIFO back                              */
    bool            _inflight;      /**< a dma_start is issued, awaiting poll   */
    bool            _finished;      /**< the head's words are done, not yet told */
    bool            _failed;        /**< ... it ended on a bus error            */
    const struct nd_dma_local *_local; /**< our own memory, or NULL             */
    nd_dma_single  *_single;        /**< the word that goes first, or NULL      */
    bool            _single_inflight; /**< the word in flight is that one       */
} nd_dma_engine;

/**
 * Initialise the engine.
 * @return false if hal is NULL or lacks dma_start/dma_poll/dma_busy.
 */
bool nd_dma_engine_init(nd_dma_engine *e, const nd_bus_hal *hal, void *ctx);

/**
 * Submit a request. It is appended to the FIFO and serviced in order. The
 * request struct and its buffer must stay alive and untouched until the
 * request completes (done == true, or on_complete fires).
 *
 * @return false if e or req is NULL, req->buffer is NULL with word_count > 0,
 *         or req is already queued somewhere.
 */
bool nd_dma_submit(nd_dma_engine *e, nd_dma_request *req);

/**
 * As nd_dma_submit, with per-word work. Either may be NULL: then the words are
 * plain buffer[index], as nd_dma_submit moves them.
 */
bool nd_dma_submit_words(nd_dma_engine *e, nd_dma_request *req,
                         nd_dma_fetch_fn fetch, nd_dma_store_fn store);

/**
 * As nd_dma_submit_words, for a transfer that can be called off. As long as
 * *cancel is true no word of the request is started: it ends with an error, and
 * on_complete is told as for any other. The word already on the bus is the bus
 * master's to finish or to drop.
 *
 * WHY a flag and not a call: a master clear comes on the bus side, at any point
 * of the device's work - also just before the device submits its next request.
 * The device sets its flag in reset(); whatever it submits for the old command
 * after that moves nothing either.
 */
bool nd_dma_submit_guarded(nd_dma_engine *e, nd_dma_request *req,
                           nd_dma_fetch_fn fetch, nd_dma_store_fn store,
                           const volatile bool *cancel);

/**
 * As nd_dma_submit_guarded, for a card whose DMA chip counts on when a word gets
 * a bus error: every word of the request has its bus cycle, and error tells at
 * the end that one or more failed. A word that failed on a bus READ is stored as
 * the bus master hands it over, with what the data lines carried.
 *
 * WHY: the Am9517A of the 3112 floppy card knows nothing of the bus error. That
 * is a bit beside it, which the card's program looks at when the count is done
 * (ROM 34300G, 05AAH-05E6H).
 */
bool nd_dma_submit_all_words(nd_dma_engine *e, nd_dma_request *req,
                             nd_dma_fetch_fn fetch, nd_dma_store_fn store,
                             const volatile bool *cancel);

/**
 * Media byte order. A disk image holds each ND word BIG-ENDIAN: byte[2i] is the
 * HIGH byte, byte[2i+1] the LOW byte. This is Device_IO_BufferReadWord in the
 * nd100x reference and the C# oracle's `(block[o] << 8) | block[o+1]` read /
 * `hi=data>>8, lo=data` write.
 *
 * The storage queue moves raw BYTES into and out of a device's block buffer;
 * these read and write ND words in such a buffer, whatever the host's own byte
 * order is.
 */
static inline uint16_t nd_media_word(const uint16_t *buffer, uint32_t index)
{
    const uint8_t *b = (const uint8_t *)&buffer[index];
    return (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
}

/** Put an ND word into a buffer of media bytes, high byte first. */
static inline void nd_media_set_word(uint16_t *buffer, uint32_t index, uint16_t value)
{
    uint8_t *b = (uint8_t *)&buffer[index];
    b[0] = (uint8_t)(value >> 8);
    b[1] = (uint8_t)(value & 0xFFu);
}

/** Ready-made fetch and store for a request whose buffer holds media bytes. */
uint16_t nd_dma_media_fetch(void *requester, const nd_dma_request *req, uint32_t index);
/** The store that goes with nd_dma_media_fetch(). */
void     nd_dma_media_store(void *requester, nd_dma_request *req, uint32_t index,
                            uint16_t value);

/**
 * Advance the engine by at most one bus action (one dma_start OR one dma_poll),
 * exactly like ND_DMA_MASTER's per-word handshake. NEVER blocks. Call it every
 * tick from the core-1 bus loop / the sim. Fires on_complete for a request that
 * finishes on this tick.
 *
 * @return true if a request finished on this tick, so its on_complete has run -
 *         which may be much more work than moving a word. A caller that has to
 *         look at the bus often does nothing more in that round.
 */
bool nd_dma_engine_tick(nd_dma_engine *e);

/**
 * nd_dma_engine_tick() without its bus actions: the words of our own memory, and
 * the end of a request with its on_complete.
 *
 * For a consumer that gives the bus to a thread or a core of its own. That side
 * calls nd_dma_engine_word(), this one never touches the bus master: only one
 * side then ever calls hal->dma_start and hal->dma_poll. The hal needs a lock()
 * that keeps the other core out.
 *
 * @return as nd_dma_engine_tick().
 */
bool nd_dma_engine_work(nd_dma_engine *e);

/** nd_dma_engine_work() would get something done now: it does not wait for a word
 *  on the bus. To ask from its own side. */
bool nd_dma_engine_has_work(const nd_dma_engine *e);

/**
 * The bus side: take the word in flight if it is done, and start the next one
 * (or the first one of a new request), at once. Call it with the hal's lock held.
 *
 * OPTIONAL. For a consumer whose bus master interrupts when a word is done
 * (the RP2350): called from that interrupt, the words of a transfer follow each
 * other whatever the thread that ticks the engine is doing. It never calls
 * on_complete - after the last word the next nd_dma_engine_tick() does, in the
 * thread of the devices' own work. The per-word fetch and store do run here.
 *
 * @return true if a request has finished and waits for that tick.
 */
bool nd_dma_engine_word(nd_dma_engine *e);

/**
 * Memory that this card itself is (a memory card emulated beside the disc
 * controllers). A card cannot be master and slave of one bus cycle, so such
 * words never go on the bus: the engine reads and writes them here. Decided
 * word by word - a transfer may run from one kind of memory into the other.
 */
typedef struct nd_dma_local
{
    bool     (*claims)(void *ctx, uint32_t address);
    uint16_t (*read)  (void *ctx, uint32_t address);
    void     (*write) (void *ctx, uint32_t address, uint16_t data);
    void      *ctx;
} nd_dma_local;

/**
 * One word before all queued ones, between two words of a running transfer.
 *
 * WHY: the SCSI card in test mode does a memory cycle when the program READS its
 * address register, and the program takes the word from the data register with
 * its next instruction. Behind a disc transfer of another controller the word
 * would come a millisecond late, and the program would take an old one.
 *
 * Bus side, from a register access. A word of our own memory is done, with its
 * on_done, before this returns; one on the bus is started by the next
 * nd_dma_engine_word() or nd_dma_engine_tick().
 * @return false if another single word is still pending
 */
bool nd_dma_single_word(nd_dma_engine *e, nd_dma_single *s);

/** Set (or with NULL take away) our own memory. *local must stay valid.
 *  nd_dma_engine_init() starts without. */
void nd_dma_engine_set_local(nd_dma_engine *e, const nd_dma_local *local);

/** Most words of our own memory that one tick moves. */
#define ND_DMA_LOCAL_WORDS_PER_TICK 16u

/** True when nothing is active or queued. */
bool nd_dma_engine_idle(const nd_dma_engine *e);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_DMA_H */
