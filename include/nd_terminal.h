/**************************************************************************
** ND ASYNCHRONOUS TERMINAL / SERIAL LINE (the 3010-family "current-loop" **
** console + terminal groups)                                            **
**                                                                        **
** The FIRST character device on the portable seam, and the sibling of    **
** the block/DMA cores (nd_floppy_dma.c / nd_smd.c). UNLIKE those, a       **
** terminal is BYTE-AT-A-TIME and IOX-driven, so it drives the nd_char     **
** seam (nd_char.h) instead of the nd_dma / nd_storage seams. It buffers   **
** exactly ONE byte in each direction (exactly what the real receiver /    **
** transmitter registers hold) and is a PURE PHASE MACHINE over the shared **
** nd_char_queue: it keeps at most ONE nd_char_request outstanding and     **
** NEVER blocks. All forward progress happens from the request's           **
** completion callback and from tick().                                    **
**                                                                        **
** TWO INTERRUPT LEVELS ON ONE DEVICE. This is what makes the terminal     **
** unusual: the RECEIVER (input, "data available") interrupts on LEVEL 12  **
** and the TRANSMITTER (output, "ready for transfer") interrupts on        **
** LEVEL 10, independently. nd_device only carries a single int_level, so  **
** this core manages BOTH bits explicitly via                             **
** nd_device_set_interrupt_level(dev, active, 10|12) and answers IDENT on  **
** either level.                                                           **
**                                                                        **
** ---------------------------------------------------------------------- **
** IOX register map (offsets from the 8-word thumbwheel base). The card    **
** presents an independent RECEIVER (input) and TRANSMITTER (output) UART: **
**                                                                        **
**   +0  R  Read input data.  Returns the last received char and, as a     **
**          side effect, clears "data available" (receiver ready) and      **
**          DROPS the level-12 receiver interrupt.                         **
**   +1  W  No operation.                                                  **
**   +2  R  Read input (receiver) status - see ReceiverStatus bits.        **
**   +3  W  Set input (receiver) control  - see ReceiverControl bits.      **
**   +4  R  Returns 0, no side effect.                                     **
**   +5  W  Write output data (the transmitter char). Writing 0 is a       **
**          documented NO-OP (the oracle drops a NUL).                     **
**   +6  R  Read output (transmitter) status - see TransmitterStatus bits. **
**   +7  W  Set output (transmitter) control.                             **
**                                                                        **
** Receiver status (read +2):                                             **
**   b0 interrupt enabled   b2 active   b3 ready-for-transfer(data avail)  **
**   b4 error = OR(b5,b6,b7), COMPUTED ON READ                            **
**   b5 framing  b6 parity  b7 overrun   b11 no-carrier                    **
** Receiver control (write +3):                                           **
**   b0 int-enable  b2 activate  b3 test mode (loopback)  b4 device clear  **
**   b11-12 char length (00=8,01=7,10=6,11=5)  b13 stop bits               **
**   b14 parity generation                                               **
** Transmitter status (read +6):  b0 int enabled   b3 ready-for-transfer.  **
** Transmitter control (write +7): b0 int-enable.                          **
**                                                                        **
** AUTHORITY. Ported from the authoritative C# oracle                      **
**   RetroCore/Emulated.HW/ND/CPU/NDBUS/NDBusTerminal.cs                   **
** cross-checked against nd100x src/devices/terminal/deviceTerminal.c/.h.  **
** The two references AGREE on this device (including the thumbwheel-decode **
** quirk); where they would disagree the C# oracle wins and the divergence **
** is marked "DIVERGENCE:" at the point of code.                           **
**                                                                        **
** Card docs: ND-100 current-loop console (device 300-307) + the 3010/3111 **
** terminal groups.  http://norsk-data.com/hardware/nd-100/               **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_TERMINAL_H
#define ND_TERMINAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "nd_device.h"
#include "nd_char.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * A single asynchronous terminal / serial line.
 *
 * Allocate it yourself; this library never allocates. The receiver and the
 * transmitter are modelled as two independent UART halves that share the one
 * nd_char_queue endpoint. Only ONE nd_char_request (creq) is ever in flight.
 */
typedef struct nd_terminal
{
    nd_device      base;      /**< must be first (the nd_device view)         */

    nd_char_queue *chan;      /**< the shared byte seam (GET rx / PUT tx)     */
    uint8_t        channel;   /**< this line's channel on the seam            */

    /* --- receiver (input) status, reported at read +2 ------------------- *
     * These map 1:1 onto ReceiverStatusBits in the oracle. The receiver      *
     * interrupt is LEVEL 12.                                                  */
    bool     rx_int_enabled;  /**< status b0 - data-available interrupt armed */
    bool     rx_active;       /**< status b2 - receiver activated             */
    bool     rx_ready;        /**< status b3 - a char is available (data avl) */
    bool     err_framing;     /**< status b5                                  */
    bool     err_parity;      /**< status b6                                  */
    bool     err_overrun;     /**< status b7                                  */
    bool     no_carrier;      /**< status b11 - 1 = no carrier on the line    */
    uint16_t rx_char;         /**< the one buffered receive char (uart_inbuf) */

    /* --- receiver control, latched from write +3 ------------------------ */
    uint16_t rx_control;      /**< raw last receiver control word             */
    bool     test_mode;       /**< control b3 - loopback tx -> rx             */
    bool     parity_gen;      /**< control b14 - parity generation on 7-bit   */
    uint8_t  char_len;        /**< derived char length: 5 / 6 / 7 / 8         */

    /* --- transmitter (output) status, reported at read +6 --------------- *
     * The transmitter interrupt is LEVEL 10.                                  */
    bool     tx_int_enabled;  /**< status b0 - ready-for-transfer int armed   */
    bool     tx_ready;        /**< status b3 - can accept a new char          */

    /* --- phase-machine bookkeeping (ONE outstanding nd_char_request) ---- */
    nd_char_request creq;     /**< the single borrowed request struct         */
    bool     req_busy;        /**< a GET or a PUT is currently in flight       */
    bool     pending_tx;      /**< a transmit byte is queued for the backend  */
    uint8_t  tx_char;         /**< the byte to PUT once the seam is free       */
    bool     loop_have;       /**< a loopback (test-mode) byte awaits rx       */
    uint8_t  loop_char;       /**< the loopback byte                          */
} nd_terminal;

/**
 * Initialise a terminal core.
 *
 * @param t          instance to initialise (not allocated by this call).
 * @param thumbwheel terminal-group selector. Decoded through the oracle's
 *                   DeviceDefinitions table WITH the oracle's own decrement
 *                   quirk (see nd_terminal.c): thumbwheel 0 AND 1 both select
 *                   table index 0 (base 0300, ident 01); thumbwheel 2 -> 0310
 *                   ident 05; 3 -> 0320 ident 06; 4 -> 0330 ident 07; ... up to
 *                   thumbwheel 51. Any value >= 52 is rejected (returns false).
 * @param hal        bus services (passed to nd_device for optional irq_set).
 * @param ctx        HAL context passed back to every hal call.
 * @param chan       the shared character queue (REQUIRED - this is a char dev).
 * @return true on success, false on a NULL required arg or a bad thumbwheel.
 */
bool nd_terminal_init(nd_terminal *t,
                      uint8_t thumbwheel,
                      const nd_bus_hal *hal,
                      void *ctx,
                      nd_char_queue *chan);

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_terminal_device(nd_terminal *t)
{
    return &t->base;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_TERMINAL_H */
