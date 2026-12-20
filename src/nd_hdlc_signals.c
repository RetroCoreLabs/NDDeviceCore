/**************************************************************************
** ND HDLC - the COM5025 chip signals the DMA path uses                   **
**                                                                        **
** Port of nd100x src/devices/hdlc/hdlc_signals.c. The card moves frames  **
** by DMA and the host does the line framing, so the COM5025 on the card  **
** only gives a handful of signals SINTRAN reads in the status registers. **
** This file models exactly those, one block per card (h->sig), and      **
** nothing of the chip's serial side: no bit shifter, no bit stuffing, no **
** chip checksum, no character lengths, no timers, no clock. Programmed   **
** I/O (a byte written at IOX+5, read at IOX+0, the maintenance loopback) **
** therefore does not work: an IOX+5 write drops TBMT and nothing raises  **
** it again until a reset.                                                **
**                                                                        **
** The rules are the ones the old chip model followed, pinned by          **
** test/test_hdlc.c; docs/hdlc-signals.md lists them.                     **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_hdlc_internal.h"

/* Change an output and report it to the card, only when it really changes. */
static void set_output(nd_hdlc *h, int signal, bool *pin, bool value)
{
    if (*pin == value)
        return;
    *pin = value;
    hdlc_on_signal_changed(h, signal, value);
}

void hdlc_sig_power_clear(nd_hdlc *h)
{
    nd_hdlc_signals *s = &h->sig;

    /* Silent: the card clears its own status registers at the same time. */
    s->rxe = false;
    s->txe = false;
    s->rxa = false;
    s->rsa = false;
    s->txa = false;
    s->tbmt = false;
    s->txu = false;

    hdlc_sig_reset(h);
}

void hdlc_sig_reset(nd_hdlc *h)
{
    nd_hdlc_signals *s = &h->sig;

    /* COM5025 reset: "clear all flags and status conditions, set TBMT = 1".
     * The inputs drop without an edge, so TXA stays as it was and an RXE
     * fall is not seen. */
    s->rx_status = 0;
    s->tx_control = 0;
    s->mode = 0;
    s->sync = 0;
    s->length = 0;
    s->rxe = false;
    s->txe = false;
    set_output(h, HDLC_SIG_TBMT, &s->tbmt, true);
}

void hdlc_sig_set_rxe(nd_hdlc *h, bool value)
{
    nd_hdlc_signals *s = &h->sig;
    bool was = s->rxe;

    s->rxe = value;
    if (was && !value)
    {
        /* "A low level ... resets RDA, RSA and RXACT". RDA and RXACT are
         * never raised in DMA use: IOX+10 bit 2 stays set. */
        set_output(h, HDLC_SIG_RSA, &s->rsa, false);
        s->rx_status = (uint8_t)(s->rx_status & ~HDLC_RXS_CLEARED_BY_READ);
    }
}

void hdlc_sig_set_txe(nd_hdlc *h, bool value)
{
    h->sig.txe = value;
    set_output(h, HDLC_SIG_TXA, &h->sig.txa, value);
}

void hdlc_sig_set_rxa(nd_hdlc *h, bool value)
{
    h->sig.rxa = value;
    hdlc_on_signal_changed(h, HDLC_SIG_RXA, value);
}

void hdlc_sig_set_rx_status(nd_hdlc *h, uint8_t status)
{
    nd_hdlc_signals *s = &h->sig;
    uint8_t old_bits = (uint8_t)(s->rx_status & ~HDLC_RXS_RSOM);
    uint8_t new_bits = (uint8_t)(status & ~HDLC_RXS_RSOM);
    uint8_t rising = (uint8_t)(~old_bits & new_bits);

    s->rx_status = status;
    if (rising != 0)
        set_output(h, HDLC_SIG_RSA, &s->rsa, true);
}

uint8_t hdlc_sig_read_rx_status(nd_hdlc *h)
{
    nd_hdlc_signals *s = &h->sig;
    uint8_t value = s->rx_status;

    s->rx_status = (uint8_t)(s->rx_status & ~HDLC_RXS_CLEARED_BY_READ);
    set_output(h, HDLC_SIG_RSA, &s->rsa, false);
    return value;
}

void hdlc_sig_write_tx_data(nd_hdlc *h)
{
    /* "TBMT = 0 on any write access to TDB". No transmitter takes the byte,
     * so TBMT stays 0 until a reset (programmed I/O is not modelled). */
    set_output(h, HDLC_SIG_TBMT, &h->sig.tbmt, false);
}

void hdlc_sig_write_tx_control(nd_hdlc *h, uint8_t value)
{
    nd_hdlc_signals *s = &h->sig;

    /* Bit 7 (TERR) is read-only and never set, so it reads back 0. */
    s->tx_control = (uint8_t)(value & ~HDLC_TXC_TERR);
    if ((s->tx_control & HDLC_TXC_TSOM) != 0)
        set_output(h, HDLC_SIG_TXU, &s->txu, false);
}
