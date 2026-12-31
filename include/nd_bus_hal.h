/**************************************************************************
** ND BUS HAL - the seam                                                  **
**                                                                        **
** What a device core is allowed to call OUT to. Every consumer supplies  **
** its own implementation:                                                **
**                                                                        **
**   nd-120 sim  -> simDevices/NDCoreShim.cpp   (drives ND120_TOP ports)  **
**   LOKI        -> src/hal/{rp2350-card,rig-tang}/  (PIO / pins)         **
**   unit tests  -> a fake HAL that records calls                         **
**                                                                        **
** A core NEVER learns which one it got. That is the whole point: the     **
** identical .c compiles into the Verilator sim and the RP2350 firmware.  **
**                                                                        **
** THE SEAM IS NON-BLOCKING. This is FORCED, not a style choice. A device **
** core runs inside a Verilator eval() step on the sim side and inside a  **
** bare-metal core-1 bus loop on hardware; NEITHER may block. So DMA is a **
** start/poll state machine, mirroring ND_DMA_MASTER.v's client port      **
** (dma_req/dma_wr/dma_addr/dma_wdata -> dma_rdata/dma_ack/dma_err/        **
** dma_busy) exactly - which is also proven behaviour: runSim's           **
** dma_test_tick() already drives that port this way (pulse req, return,  **
** poll ack on a later tick). A core that wants a word therefore becomes  **
** a small state machine, which is what a real ND DMA controller IS.      **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_BUS_HAL_H
#define ND_BUS_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>   /* NULL only */

#include "nd_trace.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Bus services available to a device core.
 *
 * Optional members may be NULL - a core MUST check before calling. TAPE-400
 * is not a DMA device, so it is built with all the dma_* members NULL.
 */
typedef struct nd_bus_hal
{
    /**
     * Assert or release an interrupt line (level 10..13).
     *
     * OPTIONAL - may be NULL. When NULL, the consumer polls
     * nd_device.interrupt_bits via tick() instead of being pushed to. The
     * nd-120 shim can do exactly that (drive BINT10-13 from the tick()
     * return), so it may pass NULL here.
     */
    void (*irq_set)(void *ctx, uint16_t level, bool active);

    /* --- DMA master: non-blocking, mirrors ND_DMA_MASTER's client port --- *
     * Usage per transfer, all from inside tick()/read()/write(), never
     * blocking:
     *   1. when !dma_busy(): dma_start(addr, is_write, wdata)   [one word]
     *   2. on later ticks: poll dma_poll(&rdata, &err) until it returns true
     *   3. true  => transfer complete; rdata valid on a read, err set on a
     *               bus error/timeout. Block transfers re-issue per word.
     * All OPTIONAL - NULL for non-DMA devices.                             */

    /**
     * Begin one word transfer. Accepted only when the master is idle.
     * @param is_write false = memory read (rdata comes back), true = memory write.
     * @return true if the request was accepted (was idle), false if busy.
     */
    bool (*dma_start)(void *ctx, uint32_t address, bool is_write, uint16_t wdata);

    /**
     * Poll the in-flight transfer. Non-blocking: returns immediately.
     * @param out_rdata read data, valid only when the return is true and the
     *                  transfer was a read. May be NULL.
     * @param out_err   set true on bus error/timeout, valid with a true return.
     *                  May be NULL.
     * @return true exactly once, on the tick the transfer completes (ack).
     */
    bool (*dma_poll)(void *ctx, uint16_t *out_rdata, bool *out_err);

    /** True while a transfer is in flight (between dma_start and its ack). */
    bool (*dma_busy)(void *ctx);

    /**
     * Free-running clock for the delays and timeouts of the cores (seek, end
     * of a transfer, HDLC receive). OPTIONAL - may be NULL.
     *
     * The unit is nd100x's: one tick is one ND-100 instruction, 527.5 a ms. The
     * delays are nd100x's numbers. With NULL a delay counts calls of tick()
     * instead: for a consumer that calls tick() once an instruction, and for
     * tests. A consumer that calls tick() when it has something to do needs the
     * clock, or a delay lasts as long as nobody calls. (nd_hal_now, nd_hal_elapsed)
     */
    uint64_t (*ticks)(void *ctx);

    /**
     * Structured trace sink. OPTIONAL - NULL disables tracing entirely, at
     * the cost of one NULL test per would-be record.
     *
     * Cores emit fixed-size NUMERIC records (never strings, never printf -
     * see nd_trace.h for why); the consumer formats them. This is what makes
     * a run observable in the Verilator gate and over the Pico's debug pipe
     * without either one leaking into the portable code.
     */
    nd_trace_fn trace;

    /**
     * Keep the bus side out for a few instructions. OPTIONAL - both NULL where
     * one thread does everything (the sim, most tests).
     *
     * On the RP2350 the bus side - a device's read(), write() and ident(), and
     * the words of a DMA transfer - runs on the other processor, at any
     * point of the disc side: tick() and the completion callbacks. The disc side
     * takes this lock where it changes something a register read shows, or
     * something a register write changes too. The ND-100 waits for as long as it
     * is held, so: a fixed handful of stores, never a loop over data, never a
     * call to the storage. Where the two sides are two processors, the consumer
     * takes it too around each call of the bus side; the cores need not.
     *
     * @return what unlock has to be given back (locks may be nested).
     */
    uint32_t (*lock)(void *ctx);
    void     (*unlock)(void *ctx, uint32_t was);
} nd_bus_hal;

/** Take the lock, where there is one. @return what nd_hal_unlock() has to be given */
static inline uint32_t nd_hal_lock(const nd_bus_hal *hal, void *ctx)
{
    return (hal != NULL && hal->lock != NULL) ? hal->lock(ctx) : 0u;
}

/** Give the lock back. */
static inline void nd_hal_unlock(const nd_bus_hal *hal, void *ctx, uint32_t was)
{
    if (hal != NULL && hal->unlock != NULL)
        hal->unlock(ctx, was);
}

/** Ticks since the last call with the same `last`: 1 without a clock. */
static inline uint32_t nd_hal_elapsed(const nd_bus_hal *hal, void *ctx, uint64_t *last)
{
    uint64_t now, d;

    if (hal == NULL || hal->ticks == NULL)
        return 1u;
    now   = hal->ticks(ctx);
    d     = now - *last;
    *last = now;
    return (d > 0x7FFFFFFFu) ? 0x7FFFFFFFu : (uint32_t)d;
}

/** The time now, for a delay kept as its start. Without a clock: `calls`, which
 *  the device counts up at the start of each tick(). */
static inline uint64_t nd_hal_now(const nd_bus_hal *hal, void *ctx, const uint64_t *calls)
{
    return (hal != NULL && hal->ticks != NULL) ? hal->ticks(ctx) : *calls;
}

/** What is left of a delay after `n` ticks. */
static inline uint32_t nd_ticks_left(uint32_t left, uint32_t n)
{
    return (left > n) ? left - n : 0u;
}

/* --- a look at the other side's data WITHOUT the lock ---------------------- *
 * Allowed for one aligned byte or word, where an old value does no harm: the
 * reader looks again with the lock before it acts, or comes round again. These
 * say so in the code, and to the thread checker (-fsanitize=thread), which
 * reports every other unlocked use. */
#if defined(__clang__)
#define ND_UNLOCKED_LOOK __attribute__((no_sanitize("thread"), unused))
#elif defined(__GNUC__) && defined(__SANITIZE_THREAD__)
#define ND_UNLOCKED_LOOK __attribute__((no_sanitize_thread, unused))
#else
#define ND_UNLOCKED_LOOK
#endif

/** Look at a flag of the other side without the lock. */
ND_UNLOCKED_LOOK static inline bool nd_look_flag(const volatile bool *p)
{
    return *p;
}

/** Look at a byte of the other side without the lock. */
ND_UNLOCKED_LOOK static inline uint8_t nd_look_8(const volatile uint8_t *p)
{
    return *p;
}

/** Look at a word of the other side without the lock. */
ND_UNLOCKED_LOOK static inline uint16_t nd_look_16(const volatile uint16_t *p)
{
    return *p;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_BUS_HAL_H */
