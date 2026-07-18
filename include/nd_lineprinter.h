/**************************************************************************
** ND LINE PRINTER (CDC 9380-style parallel line printer interface)       **
**                                                                        **
** A CHARACTER (byte-at-a-time) device on the portable nd_char seam, and   **
** the OUTPUT-ONLY sibling of the terminal (nd_terminal.c). Where the       **
** terminal is a full-duplex UART with a receiver AND a transmitter, the    **
** line printer is JUST the transmit half: the CPU writes a character to    **
** the buffer register and the interface prints it. There is no receive     **
** path, so this core drives a SINGLE interrupt level (10, "ready for       **
** transfer") and buffers exactly ONE byte in the outgoing direction.       **
**                                                                        **
** Like every char device it is a PURE PHASE MACHINE over the shared        **
** nd_char_queue: at most ONE nd_char_request (a PUT) is ever outstanding,   **
** and it NEVER blocks. tick() submits the queued byte; the request's       **
** completion callback marks the printer ready again and raises level 10    **
** if the interrupt is enabled - exactly the terminal's TX model.           **
**                                                                        **
** ---------------------------------------------------------------------- **
** IOX register map (offsets from the 4-word thumbwheel base):             **
**                                                                        **
**   +0  R  Read data register. Test-mode readback of the buffer is NOT     **
**          modelled (the oracle returns nothing here) - returns 0.         **
**   +1  W  Write data buffer. Latches the character to print; this core    **
**          routes it to the nd_char backend (the "paper"). Masked to 7     **
**          bits, like the oracle.                                          **
**   +2  R  Read status word - see the status bits below.                   **
**   +3  W  Write control word - see the control bits below.                **
**                                                                        **
** Status word (read +2):                                                  **
**   b0 interrupt enabled (ready)   b1 interrupt enabled (error)            **
**   b2 active   b3 ready-for-transfer   b4 error = OR(b5,b6), on read       **
**   b5 line-printer-not-ready   b6 out-of-paper   b7 compressed-pitch       **
**   b8 LP9   b9 inhibit   b11-12 band-detect  (b8/b9/b11-12 not modelled)   **
** Control word (write +3):                                                 **
**   b0 int-enable (ready)   b1 int-enable (error)   b2 activate             **
**   b3 test mode   b4 device+interface clear                               **
**                                                                        **
** AUTHORITY. Ported from the authoritative C# oracle                       **
**   RetroCore/Emulated.HW/ND/CPU/NDBUS/NDBusLinePrinter.cs                 **
** (register semantics from ND-06.016.01 "NORD 100 Input Output system",    **
** the CDC 9380 interface spec). Where this core must diverge from the      **
** oracle to fit the async, non-blocking nd_char seam (and to avoid a       **
** stuck interrupt on the bare-metal bus loop) the divergence is marked     **
** "DIVERGENCE:" at the point of code - the same treatment the terminal     **
** received.                                                                **
**                                                                        **
** Card docs: ND-100 line printer interface, device 0430-0433 / 0434-0437. **
**   http://norsk-data.com/hardware/nd-100/                                 **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_LINEPRINTER_H
#define ND_LINEPRINTER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "nd_device.h"
#include "nd_char.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * A single line printer interface.
 *
 * Allocate it yourself; this library never allocates. The printer is modelled
 * as one transmit half sharing an nd_char_queue endpoint. Only ONE
 * nd_char_request (creq) is ever in flight.
 */
typedef struct nd_lineprinter
{
    nd_device      base;      /**< must be first (the nd_device view)         */

    nd_char_queue *chan;      /**< the shared byte seam (PUT = print a byte)  */
    uint8_t        channel;   /**< this printer's channel on the seam         */

    /* --- status, reported at read +2 ------------------------------------ *
     * These map 1:1 onto StatusBits in the oracle. The only interrupt this   *
     * device drives is LEVEL 10 ("ready for transfer").                       */
    bool     int_enabled;     /**< status b0 - ready interrupt armed          */
    bool     err_int_enabled; /**< status b1 - error interrupt armed (latched */
                              /**<   only; no error is ever generated here)   */
    bool     active;          /**< status b2 - device activated               */
    bool     ready;           /**< status b3 - ready for the next character   */
    bool     not_ready;       /**< status b5 - printer offline (never set)    */
    bool     out_of_paper;    /**< status b6 - out of paper   (never set)     */
    bool     compressed_pitch;/**< status b7 - compressed pitch (never set)   */

    /* --- control, latched from write +3 --------------------------------- */
    bool     test_mode;       /**< control b3 - test mode (readback not       */
                              /**<   modelled; the byte still prints)         */

    /* --- phase-machine bookkeeping (ONE outstanding nd_char_request) ----- */
    nd_char_request creq;     /**< the single borrowed request struct         */
    bool     req_busy;        /**< a PUT is currently in flight                */
    bool     pending_tx;      /**< a print byte is queued for the backend     */
    uint8_t  tx_char;         /**< the byte to PUT once the seam is free       */
} nd_lineprinter;

/**
 * Initialise a line-printer core.
 *
 * @param lp         instance to initialise (not allocated by this call).
 * @param thumbwheel printer selector. The oracle constructor implements only
 *                   two positions: 0 -> base 0430, ident 03; 1 -> base 0434,
 *                   ident 023 (octal). Both interrupt on level 10. Any other
 *                   value is rejected (returns false) - the oracle throws.
 * @param hal        bus services (passed to nd_device for optional irq_set).
 * @param ctx        HAL context passed back to every hal call.
 * @param chan       the shared character queue (REQUIRED - this is a char dev).
 * @return true on success, false on a NULL required arg or a bad thumbwheel.
 */
bool nd_lineprinter_init(nd_lineprinter *lp,
                         uint8_t thumbwheel,
                         const nd_bus_hal *hal,
                         void *ctx,
                         nd_char_queue *chan);

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_lineprinter_device(nd_lineprinter *lp)
{
    return &lp->base;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_LINEPRINTER_H */
