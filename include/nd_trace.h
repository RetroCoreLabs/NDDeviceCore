/**************************************************************************
** ND DEVICE TRACE - structured, allocation-free, printf-free logging     **
**                                                                        **
** WHY NOT printf. A device core runs (a) inside a Verilator eval() step  **
** and (b) inside the RP2350 bus loop on core 1, where printf is slow,     **
** non-reentrant, touches newlib locks, and would blow the 8 us ND bus     **
** cycle it is trying to observe. And NOTHING under NDDeviceCore may       **
** include stdio at all - that single property is what lets the identical  **
** .c compile into the sim, the firmware and the host tests.               **
**                                                                        **
** So a core EMITS fixed-size numeric records and the CONSUMER formats     **
** them: the nd-120 shim printf()s them, the Pico ships them over the      **
** core1 -> core0 ring and formats on core 0, the host tests can assert on **
** them directly (a trace record is a machine-checkable fact, unlike a     **
** log line). Same discipline as the debug pipe in NDModulE.               **
**                                                                        **
** Tracing is entirely OPTIONAL: with hal->trace == NULL every ND_TRACE    **
** costs one predictable NULL test and nothing else.                       **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_TRACE_H
#define ND_TRACE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Trace event ids.
 *
 * Ranges are reserved per layer so a consumer can filter cheaply on a range
 * test, and so adding a device never renumbers another device's events:
 *
 *    0x0000-0x00FF  generic device layer (IOX, interrupt, IDENT)
 *    0x0100-0x01FF  the shared engines (DMA, storage, char)
 *    0x0200-0x02FF  floppy-DMA 3112
 *    0x0300-0x03FF  SMD
 *    0x0400-0x04FF  character devices (terminal, line printer)
 *    0x0500-0x05FF  Winchester 3041/3038
 *
 * NEVER renumber an existing id: consumers and captured logs refer to them.
 * Append instead.
 */
typedef enum
{
    /* --- generic device layer ------------------------------------------ */
    ND_TRACE_IOX_READ      = 0x0001, /**< a=abs address, b=value returned    */
    ND_TRACE_IOX_WRITE     = 0x0002, /**< a=abs address, b=value written     */
    ND_TRACE_IRQ           = 0x0003, /**< a=level,       b=1 assert/0 clear  */
    ND_TRACE_IDENT         = 0x0004, /**< a=level asked, b=code answered (0=pass) */
    ND_TRACE_RESET         = 0x0005, /**< a=start address                    */

    /* --- shared engines ------------------------------------------------- */
    ND_TRACE_DMA_SUBMIT    = 0x0101, /**< a=word addr, b=word count, c=dir   */
    ND_TRACE_DMA_DONE      = 0x0102, /**< a=word addr, b=words moved, c=err  */
    ND_TRACE_STORAGE_SUBMIT= 0x0111, /**< a=byte position, b=bytes, c=op     */
    ND_TRACE_STORAGE_DONE  = 0x0112, /**< a=byte position, b=bytes moved, c=err */

    /* --- floppy-DMA 3112 ------------------------------------------------ */
    ND_TRACE_FLP_CONTROL   = 0x0201, /**< a=control word written             */
    ND_TRACE_FLP_STATUS    = 0x0202, /**< a=hardware status word returned    */
    ND_TRACE_FLP_GO        = 0x0203, /**< a=command-block address            */
    ND_TRACE_FLP_COMMAND   = 0x0204, /**< a=function, b=unit, c=word count   */
    ND_TRACE_FLP_PHASE     = 0x0205, /**< a=new phase, b=words left          */
    ND_TRACE_FLP_MARK_FULL = 0x0207, /**< a=mark not kept, b=unit, c=sector    */
    ND_TRACE_FLP_DONE      = 0x0206, /**< a=words moved, b=error code        */

    /* autoload (`1560&`) byte server - see
     * docs/floppy-autoload-microcode-contract.md */
    ND_TRACE_FLP_BOOT_ENTER   = 0x0210, /**< a=unit                          */
    ND_TRACE_FLP_BOOT_ACTIVATE= 0x0211, /**< a=word index in chunk, b=have data */
    ND_TRACE_FLP_BOOT_REFILL  = 0x0212, /**< a=byte position of the chunk    */
    ND_TRACE_FLP_BOOT_WORD    = 0x0213, /**< a=stream index, b=word served   */
    ND_TRACE_FLP_BOOT_FAIL    = 0x0214, /**< a=reason (see nd_trace_reason)  */
    ND_TRACE_FLP_BOOT_EXIT    = 0x0215, /**< a=stream words served in total  */

    /* --- SMD ------------------------------------------------------------ */
    /** A Write Format (M5) laid down address fields other than the natural
     *  ones, and the controller's table of such tracks was already full, so
     *  the fields were NOT kept: a later read of that track finds the natural
     *  fields. a=unit, b=cylinder, c=head. See ND_SMD_MAX_FORMATTED_TRACKS. */
    ND_TRACE_SMD_FORMAT_FULL = 0x0301,

    /* --- character devices ---------------------------------------------- */
    ND_TRACE_CHAR_PUT      = 0x0401, /**< a=channel, b=byte                  */
    ND_TRACE_CHAR_GET      = 0x0402, /**< a=channel, b=byte (-1 = none)      */

    /* --- Winchester 3041/3038 ------------------------------------------- */
    /** A Write Format (M5) laid down address fields other than the natural
     *  ones, and the unit's table of such tracks was already full, so the
     *  fields were NOT kept: a later read of that track finds the natural
     *  fields. a=unit, b=cylinder, c=head. See ND_WD_MAX_FORMATTED_TRACKS. */
    ND_TRACE_WD_FORMAT_FULL = 0x0501
} nd_trace_event;

/** Reasons carried by ND_TRACE_FLP_BOOT_FAIL. */
typedef enum
{
    ND_TRACE_REASON_NO_MEDIA  = 1, /**< no diskette in the drive             */
    ND_TRACE_REASON_END_MEDIA = 2, /**< stream ran off the end of the media  */
    ND_TRACE_REASON_IO_ERROR  = 3  /**< the backend reported a read error    */
} nd_trace_reason;

/**
 * The trace sink. Installed by the consumer in nd_bus_hal.trace; NULL = off.
 *
 * MUST NOT block and MUST NOT allocate: it is called from inside bus cycles.
 * A consumer that cannot afford the work should drop the record (and count
 * the drop) rather than slow the caller down.
 *
 * @param ctx  the hal ctx, exactly as passed to the core.
 * @param evt  an nd_trace_event.
 * @param a,b,c event-specific values - see the comment on each event id.
 *              Unused fields are 0.
 */
typedef void (*nd_trace_fn)(void *ctx, uint16_t evt,
                            uint32_t a, uint32_t b, uint32_t c);

/**
 * Emit a record if a sink is installed. `hal_` is an `const nd_bus_hal *`.
 * Written as a macro so the arguments are not even evaluated when tracing is
 * off - a trace call must never be able to cost anything on the hot path.
 */
#define ND_TRACE3(hal_, ctx_, evt_, a_, b_, c_)                            \
    do {                                                                    \
        if ((hal_) != NULL && (hal_)->trace != NULL)                        \
            (hal_)->trace((ctx_), (uint16_t)(evt_),                         \
                          (uint32_t)(a_), (uint32_t)(b_), (uint32_t)(c_));  \
    } while (0)

#define ND_TRACE2(hal_, ctx_, evt_, a_, b_) ND_TRACE3(hal_, ctx_, evt_, a_, b_, 0)
#define ND_TRACE1(hal_, ctx_, evt_, a_)     ND_TRACE3(hal_, ctx_, evt_, a_, 0, 0)

/**
 * Human-readable name of an event id, for a consumer that formats records.
 * Returns a static string; never NULL ("?" for an unknown id). Pure lookup -
 * no stdio, safe to call from anywhere.
 */
const char *nd_trace_event_name(uint16_t evt);

/** Human-readable name of an nd_trace_reason. Never NULL. */
const char *nd_trace_reason_name(uint32_t reason);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_TRACE_H */
