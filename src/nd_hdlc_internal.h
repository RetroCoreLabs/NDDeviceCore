/**************************************************************************
** ND HDLC - names shared by nd_hdlc.c, nd_hdlc_signals.c, nd_hdlc_dma.c   **
**                                                                        **
** Not a public header: consumers use include/nd_hdlc.h only.             **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_HDLC_INTERNAL_H
#define ND_HDLC_INTERNAL_H

#include "nd_hdlc.h"

/* Held where the disc side changes what a register shows (nd_bus_hal.h, lock). */
#define HDLC_LOCK(h_)         nd_hal_lock((h_)->base.hal, (h_)->base.ctx)
#define HDLC_UNLOCK(h_, was_) nd_hal_unlock((h_)->base.hal, (h_)->base.ctx, (was_))

/* --- Receive status byte (IOX+2, DUMP DATA MODULE word 3), COM5025 layout -- */
#define HDLC_RXS_RSOM 0001u /* receiver start of message               */
#define HDLC_RXS_REOM 0002u /* receiver end of message                 */
#define HDLC_RXS_RAB  0004u /* abort / go-ahead received               */
#define HDLC_RXS_ROR  0010u /* receiver overrun                        */
#define HDLC_RXS_ABC  0160u /* assembled bit count                     */
#define HDLC_RXS_RERR 0200u /* checksum error                          */

/* Bits an IOX+2 read or a receiver-enable fall clears (RSOM and RERR stay). */
#define HDLC_RXS_CLEARED_BY_READ (HDLC_RXS_REOM | HDLC_RXS_RAB | HDLC_RXS_ROR | HDLC_RXS_ABC)

/* --- Transmitter control byte (IOX+7 / IOX+6) ------------------------------ */
#define HDLC_TXC_TSOM 0001u /* transmitter start of message            */
#define HDLC_TXC_TERR 0200u /* transmitter error: read-only, never set */

/* --- The chip outputs; each change goes to hdlc_on_signal_changed --------- */
#define HDLC_SIG_RXA  0 /* receiver active        -> IOX+10 bit 2              */
#define HDLC_SIG_RSA  1 /* status available       -> IOX+10 bit 1, level 13 check */
#define HDLC_SIG_TXA  2 /* transmitter active     -> IOX+12 bit 2, RTS logic   */
#define HDLC_SIG_TBMT 3 /* transmit buffer empty  -> IOX+12 bit 0, level 12 check */
#define HDLC_SIG_TXU  4 /* transmitter underrun   -> IOX+12 bit 1, level 12 check */

/* --- nd_hdlc_signals.c ----------------------------------------------------- */
/** Power-on / IOX+11 device clear: every pin and register 0 without a
 *  report, then TBMT rises (reported). */
void    hdlc_sig_power_clear(nd_hdlc *h);
/** The chip's reset input (DMA DEVICE CLEAR): registers and inputs to 0
 *  without an edge, TBMT to 1. RXA, RSA, TXA and TXU keep their state. */
void    hdlc_sig_reset(nd_hdlc *h);
/** Receiver enable. A 1->0 edge clears RSA and the end-of-message group of
 *  the receive status; RXA is not touched. */
void    hdlc_sig_set_rxe(nd_hdlc *h, bool value);
/** Transmitter enable; TXA follows it. */
void    hdlc_sig_set_txe(nd_hdlc *h, bool value);
/** Receiver active (RECEIVER START / CONTINUE: 1, list empty: 0). Reported on
 *  every call, as the DMA receiver also ORs IOX+10 bit 2 in by itself. */
void    hdlc_sig_set_rxa(nd_hdlc *h, bool value);
/** Load a new receive status byte; RSA rises when a bit other than RSOM
 *  goes 0->1. */
void    hdlc_sig_set_rx_status(nd_hdlc *h, uint8_t status);
/** IOX+2 / DUMP DATA MODULE: the byte, then the end-of-message group and RSA
 *  cleared. */
uint8_t hdlc_sig_read_rx_status(nd_hdlc *h);
/** IOX+5: TBMT drops. Nothing takes the byte. */
void    hdlc_sig_write_tx_data(nd_hdlc *h);
/** IOX+7: stored with bit 7 as 0; start of message clears underrun. */
void    hdlc_sig_write_tx_control(nd_hdlc *h, uint8_t value);

/* --- nd_hdlc.c: what the signal block and the DMA module call back into --- */
/** A chip output changed (nd100x hdlc_on_signal_changed). */
void hdlc_on_signal_changed(nd_hdlc *h, int signal, bool value);
/** The DMA module raises an interrupt (nd100x hdlc_on_dma_set_interrupt_bit). */
void hdlc_on_dma_interrupt(nd_hdlc *h, uint16_t level);
/** Hand a finished outbound frame to the transport. Returns false if the
 *  host refused it (the caller waits and offers it again). */
bool hdlc_send_outbound(nd_hdlc *h);

/* --- nd_hdlc_dma.c -------------------------------------------------------- */
void hdlc_dma_init(nd_hdlc *h);
/** Bus side, an IOX+17 write: queue the DMA command for the next tick. */
void hdlc_dma_command(nd_hdlc *h, uint8_t cmd, uint32_t address);
/** Per tick: receiver then transmitter (nd100x dma_engine_tick). */
void hdlc_dma_tick(nd_hdlc *h);
/** Bus side, device clear / master clear: drop queued commands, call off a job. */
void hdlc_dma_abort_job(nd_hdlc *h);

#endif /* ND_HDLC_INTERNAL_H */
