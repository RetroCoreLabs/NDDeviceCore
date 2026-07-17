/**************************************************************************
** ND STORAGE BACKEND                                                     **
**                                                                        **
** Where a device core gets its media from. Deliberately the same         **
** request/deliver shape as the existing backend ports that already work  **
** in nd-120 (process_verilog_tape / _floppy / _smd in                    **
** simDevices/NDBus.cpp, and the byte_req/byte_valid port on              **
** ND_TAPE_400.v), so a host file and an SD card are interchangeable      **
** without the core noticing.                                             **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_STORAGE_H
#define ND_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>   /* NULL only */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * A byte/block source. Members not relevant to a device are NULL
 * (TAPE-400 uses get_byte + rewind only).
 */
typedef struct nd_storage
{
    /**
     * Fetch the next byte from a sequential stream (papertape).
     *
     * @return 0..255 on success, or -1 at end of media / no media.
     *
     * NOTE the -1. Both existing implementations mask the result
     * (`getc(f) & 0377` in NDDevices.cpp:165, `w & 0xFF` in the
     * process_verilog_tape server), which turns EOF into 0377 and makes
     * their EOF branch dead code. This contract does NOT repeat that:
     * EOF is reported honestly and nd_tape400.c handles it explicitly.
     */
    int (*get_byte)(void *ctx);

    /** Rewind a sequential stream to the start. Used on device clear. */
    void (*rewind)(void *ctx);

    /** Random-access block read (floppy/SMD). Phase 3. */
    bool (*read_block)(void *ctx, uint32_t lba, uint16_t *buffer, uint32_t words);

    /** Random-access block write (floppy/SMD). Phase 3. */
    bool (*write_block)(void *ctx, uint32_t lba, const uint16_t *buffer, uint32_t words);

    /** Passed back to every call above. */
    void *ctx;
} nd_storage;

/* =======================================================================
** CENTRALIZED ASYNC BLOCK STORAGE  (disks: floppy, SMD, SCSI)            **
**                                                                        **
** The one BLOCK storage layer shared by every disk device. Character     **
** devices (papertape, terminal, serial, line printer) do NOT use this -  **
** they are byte-at-a-time with no media-block model and live behind the  **
** dedicated character seam (nd_char.h).                                  **
**                                                                        **
** ASYNC by design: on the RP2350 the backing store (SD card + FatFs)    **
** lives on CORE 0, while the device drivers run on CORE 1; a driver      **
** must never block core 1 waiting for an SD/FAT access. So a driver      **
** SUBMITS an nd_storage_request and is MESSAGED back on completion -     **
** exactly the shape of nd_dma_engine, so a driver's phase machine treats **
** "move a block to/from media" and "move a block to/from ND memory" the **
** same way.                                                              **
**                                                                        **
** In the host tests and the Verilator sim there is no core split: the    **
** backend is a plain file/RAM that completes on the same tick, and the   **
** identical driver code runs unchanged. The two-core hand-off exists     **
** ONLY inside the RP2350 backend implementation, never in a driver.      **
**                                                                        **
** Positions are BYTE positions in a unit's media (the driver passes      **
** lba*block_size). Block size is the DRIVER's business (512/1024 etc.),  **
** not the storage layer's - the layer just moves bytes at a position on  **
** a unit.                                                                 **
** ======================================================================= */

typedef enum
{
    ND_STORAGE_READ_BLOCK  = 0, /**< media -> buffer, byte_count bytes        */
    ND_STORAGE_WRITE_BLOCK = 1  /**< buffer -> media, byte_count bytes        */
} nd_storage_op;

typedef struct nd_storage_request nd_storage_request;

/**
 * Completion message, fired from nd_storage_queue_tick() on the tick the
 * request finishes. Runs on the core that ticks the queue (core 1 / the sim),
 * so it must not block.
 */
typedef void (*nd_storage_complete_fn)(void *requester, nd_storage_request *req);

/**
 * One queued storage request. The DEVICE owns this struct and (for block ops)
 * the byte buffer; the queue borrows both from submit until completion.
 */
struct nd_storage_request
{
    /* ---- filled by the device before nd_storage_submit() ---- */
    nd_storage_op op;
    uint8_t   unit;                 /**< drive / unit number                  */
    uint64_t  position;             /**< BYTE position in the unit's media    */
    uint8_t  *buffer;              /**< byte buffer (>= byte_count bytes)      */
    uint32_t  byte_count;           /**< bytes to move                        */

    void     *requester;            /**< opaque, handed back on completion    */
    nd_storage_complete_fn on_complete; /**< completion message; may be NULL  */

    /* ---- result, valid once done == true ---- */
    bool      done;
    bool      error;                /**< no media / out of range / protected  */
    int32_t   result;              /**< bytes actually moved                  */

    /* ---- queue-private; do not touch ---- */
    nd_storage_request *_next;
    bool      _queued;
};

/**
 * The backing store itself (SD+FatFs on core 0; a host file/RAM in tests).
 * The queue drives it NON-BLOCKING, like nd_bus_hal drives DMA: start() begins
 * one request, poll() finishes it. On the host both happen on one tick; on the
 * RP2350 start() posts to core 0 and poll() checks the reply ring.
 */
typedef struct nd_storage_dev
{
    /** Begin req. Return true if accepted, false if the backend is busy. */
    bool (*start)(void *ctx, nd_storage_request *req);

    /** Poll req. Return true once it is finished (fills req->result/error). */
    bool (*poll)(void *ctx, nd_storage_request *req);

    /** True while a request is in flight. */
    bool (*busy)(void *ctx);

    /**
     * Cheap synchronous query of a unit (size in bytes, read-only, attached).
     * Any out pointer may be NULL. Safe to call any time. Return false if the
     * unit is unknown.
     */
    bool (*info)(void *ctx, uint8_t unit,
                 uint64_t *out_size_bytes, bool *out_read_only, bool *out_attached);

    void *ctx;
} nd_storage_dev;

/**
 * The shared storage queue (one per backing store). Serialises requests from
 * all devices onto the single SD/FAT stack, one at a time, in FIFO order -
 * same reason the DMA engine serialises the bus.
 */
typedef struct nd_storage_queue
{
    const nd_storage_dev *dev;
    nd_storage_request   *_head;
    nd_storage_request   *_tail;
    bool                  _inflight;
} nd_storage_queue;

/** @return false if q or dev is NULL, or dev lacks start/poll/busy. */
bool nd_storage_queue_init(nd_storage_queue *q, const nd_storage_dev *dev);

/**
 * Submit a request (appended to the FIFO). The request and its buffer must
 * stay alive and untouched until completion.
 * @return false if q/req NULL, a block op has a NULL buffer, or req is already queued.
 */
bool nd_storage_submit(nd_storage_queue *q, nd_storage_request *req);

/** Advance by at most one backend action. Never blocks. Fires on_complete. */
void nd_storage_queue_tick(nd_storage_queue *q);

/** True when nothing is active or queued. */
bool nd_storage_queue_idle(const nd_storage_queue *q);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_STORAGE_H */
