/**************************************************************************
** ND HDLC DMA CONTROLLER - registers, interrupts, modem lines, transport **
**                                                                        **
** Port of nd100x src/devices/hdlc/device_hdlc.c and the line-signal part **
** of modem.c. See include/nd_hdlc.h for what differs from nd100x and     **
** why. The DMA module is in nd_hdlc_dma.c, the few COM5025 chip signals **
** the DMA path uses in nd_hdlc_signals.c.                                **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_hdlc_internal.h"

/* IDENT masks to clear interrupt enable bits (nd100x HDLC_RTC/TTC_MASK_CLEAR_IDENT):
 * data/buffer-empty IE, status/underrun IE, DMA module IE, modem status change IE. */
#define RTC_MASK_CLEAR_IDENT ((uint16_t)~((1u << 0) | (1u << 1) | (1u << 4) | (1u << 7)))
#define TTC_MASK_CLEAR_IDENT ((uint16_t)~((1u << 0) | (1u << 1) | (1u << 4) | (1u << 7)))

/* Device definitions (nd100x g_hdlc_device_definitions), octal. */
static const struct
{
    uint16_t address_base;
    uint16_t ident_code;
} HDLC_DEFS[5] = {
    {01640, 0150}, /* thumbwheel 1  HDLC/MEGALINK 1 */
    {01660, 0151}, /* thumbwheel 2 */
    {01700, 0152}, /* thumbwheel 3 */
    {01720, 0153}, /* thumbwheel 4 */
    {01740, 0154}, /* thumbwheel 5 */
};

static void check_trigger_interrupt_12(nd_hdlc *h);
static void check_trigger_interrupt_13(nd_hdlc *h);
static void check_trigger_interrupt(nd_hdlc *h);
static void update_rqts(nd_hdlc *h);

static inline void irq(nd_hdlc *h, uint16_t level)
{
    /* nd100x dev_set_interrupt_status(self, true, level) */
    nd_device_set_interrupt_level(&h->base, true, level);
}

/* ------------------------------------------------------------------------ *
 * Modem line signals (nd100x modem.c, the signal functions only). In a
 * point-to-point setup DTR loops back to DSR and RTS to CTS.
 * ------------------------------------------------------------------------ */

static void on_modem_data_set_ready(nd_hdlc *h, bool value)
{
    if (value)
        h->rx_modem_flags |= ND_HDLC_RRTS_DATA_SET_READY;
    else
        h->rx_modem_flags &= (uint16_t)~ND_HDLC_RRTS_DATA_SET_READY;
    check_trigger_interrupt_13(h);
}

static void on_modem_signal_detector(nd_hdlc *h, bool value)
{
    if (value)
        h->rx_modem_flags |= ND_HDLC_RRTS_SIGNAL_DETECTOR;
    else
        h->rx_modem_flags &= (uint16_t)~ND_HDLC_RRTS_SIGNAL_DETECTOR;
    check_trigger_interrupt_13(h);
}

static void on_modem_clear_to_send(nd_hdlc *h, bool value)
{
    /* Equivalent to C# Modem_OnClearToSend */
    if (value)
        h->tx_modem_flags |= ND_HDLC_RTTS_READY_FOR_SENDING;
    else
        h->tx_modem_flags &= (uint16_t)~ND_HDLC_RTTS_READY_FOR_SENDING;
    check_trigger_interrupt_12(h);
}

static void modem_set_dsr(nd_hdlc *h, bool value)
{
    if (h->m_dsr == value)
        return;
    h->m_dsr = value;
    on_modem_data_set_ready(h, value);
}

static void modem_set_cts(nd_hdlc *h, bool value)
{
    if (h->m_cts == value)
        return;
    h->m_cts = value;
    on_modem_clear_to_send(h, value);
}

static void modem_set_dtr(nd_hdlc *h, bool value)
{
    if (h->m_dtr == value)
        return;
    h->m_dtr = value;
    modem_set_dsr(h, value);
    /* Then the card's on-DTR handler: "In point-to-point setup, DTR connects
     * to DSR" - modem_set_dsr(value) again, which changes nothing now. */
    modem_set_dsr(h, value);
}

static void modem_set_rts(nd_hdlc *h, bool value)
{
    if (h->m_rts == value)
        return;
    h->m_rts = value;
    modem_set_cts(h, value);
    /* The card's on-RTS handler: "In point-to-point setup, RTS connects to
     * CTS" - modem_set_cts(value) again, a no-op now. */
    modem_set_cts(h, value);
}

void nd_hdlc_set_carrier(nd_hdlc *h, bool up)
{
    uint32_t was;

    if (h == NULL)
        return;
    was = HDLC_LOCK(h);
    /* nd100x modem_set_carrier_present: the levels are set directly (no
     * changed-test) and both handlers are called every time. */
    h->m_connected = up;
    h->m_dsr = up;
    h->m_sd = up;
    on_modem_data_set_ready(h, up);
    on_modem_signal_detector(h, up);
    HDLC_UNLOCK(h, was);
}

/* ------------------------------------------------------------------------ *
 * Reset (nd100x hdlc_reset): master clear, and the IOX+11 device clear.
 * The DMA module (lists, parameters, enabled) is NOT touched - as in nd100x.
 * ------------------------------------------------------------------------ */

static void hdlc_reset_card(nd_hdlc *h)
{
    /* Not in nd100x: a job in flight is given up (see nd_hdlc.h point 4). */
    hdlc_dma_abort_job(h);

    /* Clear all registers and status */
    h->rrts = 0;
    h->rtc = 0;
    h->rtts = 0;
    h->ttc = 0;

    /* The chip registers SINTRAN sees (mode, sync, transmit control) live in
     * h->sig and are reset by hdlc_sig_power_clear below. */

    /* Reset DMA state */
    h->dma_address = 0;
    h->dma_bank_bits = 0;
    h->rx_bank_bits = 0;
    h->tx_bank_bits = 0;
    h->dma_command = 0;

    /* Reset internal state */
    h->maintenance_mode = false;

    /* The chip signals: all 0 without a report, then TBMT rises */
    hdlc_sig_power_clear(h);

    /* Modem signal flags and masks.
     *
     * Signal detect, DSR and ready for sending (CTS) are inputs from the line,
     * not card state: a card reset cannot change them. The modem side reports
     * each one only when it changes (signal detect only at carrier up), so
     * zeroing the card's copy lost it for good: after SINTRAN's IOX+11 device
     * clear (+11 = 000140) IOX+10 never showed signal detect again (000104 /
     * 001515 instead of 000144 / 001555; nd100x BUGS.md H6, fixed the same
     * way there). So the card copies the stored line levels back in. With the
     * line down they are all false and the flags stay 0. This model has no
     * ring indicator input, so RI stays 0. */
    h->rx_modem_flags = 0;
    h->tx_modem_flags = 0;
    if (h->m_sd)
        h->rx_modem_flags |= ND_HDLC_RRTS_SIGNAL_DETECTOR;
    if (h->m_dsr)
        h->rx_modem_flags |= ND_HDLC_RRTS_DATA_SET_READY;
    if (h->m_cts)
        h->tx_modem_flags |= ND_HDLC_RTTS_READY_FOR_SENDING;
    h->rx_modem_mask = ND_HDLC_RRTS_SIGNAL_DETECTOR | ND_HDLC_RRTS_DATA_SET_READY |
                       ND_HDLC_RRTS_RING_INDICATOR;
    h->tx_modem_mask = ND_HDLC_RTTS_READY_FOR_SENDING;

    h->baud_rate = 6; /* HDLC_BAUD_9600 */
}

static void hdlc_reset(nd_device *d)
{
    hdlc_reset_card((nd_hdlc *)d);
    /* Master clear: the enable bits are 0, so neither level is asked for. */
    nd_device_set_interrupt_level(d, false, 12);
    nd_device_set_interrupt_level(d, false, 13);
}

/* ------------------------------------------------------------------------ *
 * Tick
 * ------------------------------------------------------------------------ */

static uint16_t hdlc_tick(nd_device *d)
{
    nd_hdlc *h = (nd_hdlc *)d;

    /* nd100x: modem_tick (frames now arrive through nd_hdlc_receive_frame),
     * then the DMA engine: receiver before transmitter. The chip has no
     * clock to run: its serial side is not modelled. */
    hdlc_dma_tick(h);

    return nd_look_16(&h->base.interrupt_bits);
}

/* ------------------------------------------------------------------------ *
 * IOX read
 * ------------------------------------------------------------------------ */

static uint16_t hdlc_read(nd_device *d, uint32_t address)
{
    nd_hdlc *h = (nd_hdlc *)d;
    uint16_t value = 0;

    switch (nd_device_register(d, address))
    {
    case ND_HDLC_REG_RX_DATA: /* IOX +0: Read Receiver Data Register */
        /* Only programmed-I/O reception ever filled it; that is not modelled. */
        value = 0;
        break;

    case ND_HDLC_REG_RX_STATUS: /* IOX +2: Read Receiver Status Register */
        value = hdlc_sig_read_rx_status(h);
        break;

    case ND_HDLC_REG_CHAR_LENGTH: /* IOX +4: Character Length (read operation) */
        /* nd100x clears the character length and returns 0. */
        h->sig.length = 0;
        value = 0;
        break;

    case ND_HDLC_REG_TX_STATUS: /* IOX +6: Read Transmitter Status Register */
        value = h->sig.tx_control;
        break;

    case ND_HDLC_REG_RX_TRANSFER_STATUS: /* IOX +10 */
        h->rrts &= (uint16_t)~ND_HDLC_RRTS_DMA_REQUEST;

        /* Latch modem signals (RI, SD, DSR) on read of this register */
        h->rrts &= (uint16_t)~h->rx_modem_mask;
        h->rrts |= (uint16_t)(h->rx_modem_flags & h->rx_modem_mask);

        value = h->rrts;

        /* Clear DMA bits 8-14 after read (bit 15 receiverOverrun is NOT auto-cleared) */
        h->rrts &= (uint16_t)~(ND_HDLC_RRTS_BLOCK_END | ND_HDLC_RRTS_FRAME_END |
                               ND_HDLC_RRTS_LIST_END | ND_HDLC_RRTS_LIST_EMPTY |
                               ND_HDLC_RRTS_UNDEFINED12 | ND_HDLC_RRTS_X21D |
                               ND_HDLC_RRTS_X21S);
        break;

    case ND_HDLC_REG_TX_TRANSFER_STATUS: /* IOX +12 */
        h->rtts &= (uint16_t)~ND_HDLC_RTTS_DMA_REQUEST;

        /* Latch ReadyForSending (CTS) on read of this register */
        h->rtts &= (uint16_t)~h->tx_modem_mask;
        h->rtts |= (uint16_t)(h->tx_modem_flags & h->tx_modem_mask);

        value = h->rtts;

        /* Clear DMA bits 8-14 after read (bit 15 is NOT auto-cleared) */
        h->rtts &= (uint16_t)~(ND_HDLC_RTTS_BLOCK_END | ND_HDLC_RTTS_FRAME_END |
                               ND_HDLC_RTTS_LIST_END | ND_HDLC_RTTS_TRANSMISSION_FINISHED |
                               ND_HDLC_RTTS_UNDEFINED12 | ND_HDLC_RTTS_UNDEFINED13 |
                               ND_HDLC_RTTS_UNDEFINED14);
        break;

    case ND_HDLC_REG_READ_DMA_ADDRESS: /* IOX +14 */
        value = h->dma_address;
        break;

    case ND_HDLC_REG_READ_DMA_COMMAND: /* IOX +16 */
        value = (uint16_t)((uint16_t)h->dma_command << 8);
        break;

    default:
        break;
    }

    return value;
}

/* ------------------------------------------------------------------------ *
 * IOX write
 * ------------------------------------------------------------------------ */

static void write_dma_command(nd_hdlc *h, uint16_t value)
{
    h->dma_command = (uint8_t)((value >> 8) & 0x07);

    uint8_t new_bank = (uint8_t)(value & 0x0F);
    /* Bank bits ride in this IOX+17 word with the command, paired with the low
     * address written at IOX+15. D>0 latches the carried bank for that channel;
     * D=0 reuses the bank last latched for the SAME channel (XSSDATA sets D=0 to
     * reuse the bank a preceding XSSND put on the transmit channel).
     *
     * Keep the transmit and receive banks SEPARATE so a transmitter bank can
     * never bleed into a receiver command. This was the SINTRAN K li-route
     * crash: TRANSMITTER_START latched bank 4, then RECEIVER_START arrived with
     * D=0; the old single shared latch reused 4, so the RX descriptor list was
     * read from bank 4 (garbage at 0x04A30E) instead of bank 0 (0x00A30E) and the
     * reply frame was DMA'd to an unmapped address -> crash on -C:li-rout. */
    switch (h->dma_command)
    {
    case ND_HDLC_CMD_RECEIVER_START:
    case ND_HDLC_CMD_RECEIVER_CONTINUE:
        if (new_bank != 0)
            h->rx_bank_bits = new_bank;
        h->dma_bank_bits = h->rx_bank_bits;
        break;
    case ND_HDLC_CMD_TRANSMITTER_START:
        if (new_bank != 0)
            h->tx_bank_bits = new_bank;
        h->dma_bank_bits = h->tx_bank_bits;
        break;
    default:
        /* INITIALIZE / DUMP / LOAD / DEVICE_CLEAR: use the carried bank,
         * falling back to the last resolved bank when D=0 (INITIALIZE
         * carries bank=1). */
        if (new_bank != 0)
            h->dma_bank_bits = new_bank;
        break;
    }

    /* Combine bank bits with 16-bit DMA address to form 20-bit physical address */
    uint32_t full_dma_address = ((uint32_t)h->dma_bank_bits << 16) | h->dma_address;

    if (h->dma_command == ND_HDLC_CMD_TRANSMITTER_START)
    {
        h->tx_starts++;
        h->tx_last_list_ptr = full_dma_address;
    }

    hdlc_dma_command(h, h->dma_command, full_dma_address);
}

static void hdlc_write(nd_device *d, uint32_t address, uint16_t value)
{
    nd_hdlc *h = (nd_hdlc *)d;

    switch (nd_device_register(d, address))
    {
    case ND_HDLC_REG_PARAMETER_CONTROL: /* IOX +1 */
        h->sig.mode = (uint8_t)value; /* stored for DUMP DATA MODULE */
        break;

    case ND_HDLC_REG_SYNC_ADDRESS: /* IOX +3 */
        h->sig.sync = (uint8_t)value; /* stored for DUMP DATA MODULE */
        break;

    case ND_HDLC_REG_TX_DATA: /* IOX +5 */
        (void)value; /* nothing takes a programmed-I/O byte: TBMT just drops */
        hdlc_sig_write_tx_data(h);
        break;

    case ND_HDLC_REG_TX_CONTROL: /* IOX +7 */
        hdlc_sig_write_tx_control(h, (uint8_t)value);
        break;

    case ND_HDLC_REG_RX_TRANSFER_CTRL: /* IOX +11 */
        h->rtc = value;
        if (value == 0)
            h->maintenance_mode = false; /* Clear maintenance/loopback mode */

        /* Handle device clear/maintenance mode */
        if (!h->maintenance_mode && (h->rtc & ND_HDLC_RTC_DEVICE_CLEAR_MAINT))
        {
            hdlc_reset_card(h);
            h->rtc &= (uint16_t)~ND_HDLC_RTC_DEVICE_CLEAR_MAINT;
            h->maintenance_mode = true;
        }

        /* Receiver enable to the chip */
        hdlc_sig_set_rxe(h, (h->rtc & ND_HDLC_RTC_ENABLE_RECEIVER) != 0);

        /* Maintenance forces request to send (the chip's maintenance-select
         * loopback is programmed I/O and not modelled) */
        if (h->maintenance_mode)
            update_rqts(h);

        /* DTR signal to the modem */
        modem_set_dtr(h, (h->rtc & ND_HDLC_RTC_DTR) != 0);

        /* Check for interrupt triggers */
        check_trigger_interrupt_13(h);
        check_trigger_interrupt(h);
        break;

    case ND_HDLC_REG_TX_TRANSFER_CTRL: /* IOX +13 */
        h->iox13_write_count++;
        h->ttc = value;

        /* Transmitter enable to the chip; transmitter active follows */
        hdlc_sig_set_txe(h, (h->ttc & ND_HDLC_TTC_TRANSMITTER_ENABLED) != 0);

        /* Update RQTS signal logic */
        update_rqts(h);

        /* Check modem status change -> IRQ 12 (matches C#: CheckModemStatusChangeTriggerIRQ12) */
        check_trigger_interrupt_12(h);

        /* DMAModuleIE enabled while DMAModuleRequest is already pending (matches C# -
         * does NOT check TBMT/underrun here, only DMA completion state) */
        if ((h->ttc & ND_HDLC_TTC_DMA_MODULE_IE) && (h->rtts & ND_HDLC_RTTS_DMA_REQUEST))
        {
            h->irq12_count++;
            irq(h, 12);
        }
        break;

    case ND_HDLC_REG_WRITE_DMA_ADDRESS: /* IOX +15 */
        /* Stored; combined with the bank bits when IOX+17 is written */
        h->dma_address = value;
        break;

    case ND_HDLC_REG_WRITE_DMA_COMMAND: /* IOX +17 */
        write_dma_command(h, value);
        break;

    default:
        /* IOX +4 write (character length) is not handled by nd100x either. */
        break;
    }
}

/* ------------------------------------------------------------------------ *
 * IDENT
 * ------------------------------------------------------------------------ */

static uint16_t hdlc_ident(nd_device *d, uint16_t level)
{
    nd_hdlc *h = (nd_hdlc *)d;

    /* Only respond if OUR interrupt bit is set for this level.
     * Level 13 is shared with RTC - must not claim RTC's interrupts. */
    if (level > 15u || !(d->interrupt_bits & (1u << level)))
        return 0; /* Not our interrupt */

    if (level == 12)
    {
        h->ident_count12++;
        h->ttc &= TTC_MASK_CLEAR_IDENT;
    }

    if (level == 13)
    {
        h->ident_count13++;
        h->rtc &= RTC_MASK_CLEAR_IDENT;
    }

    nd_device_set_interrupt_level(d, false, level);
    return d->ident_code;
}

static const nd_device_vt HDLC_VT = {
    .reset = hdlc_reset,
    .tick  = hdlc_tick,
    .read  = hdlc_read,
    .write = hdlc_write,
    .ident = hdlc_ident,
};

/* ------------------------------------------------------------------------ *
 * Interrupt checks (nd100x device_hdlc.c)
 * ------------------------------------------------------------------------ */

static void check_trigger_interrupt_12(nd_hdlc *h)
{
    /* Check if TRANSMIT interrupt is enabled for modem status change */
    if (!(h->ttc & ND_HDLC_TTC_MODEM_CHANGE_IE))
        return;

    /* Signal difference between modem signals and status register? */
    uint16_t write_signals = (uint16_t)(h->rtts & h->tx_modem_mask);
    uint16_t modem_signals = (uint16_t)(h->tx_modem_flags & h->tx_modem_mask);

    /* TMCS (Transmit Modem Status Change) set => Trigger interrupt 12 on change */
    if (write_signals != modem_signals)
    {
        h->irq12_count++;
        irq(h, 12);
    }
}

static void check_trigger_interrupt_13(nd_hdlc *h)
{
    /* Check if RECEIVE interrupt is enabled for modem status change */
    if (!(h->rtc & ND_HDLC_RTC_MODEM_CHANGE_IE))
        return;

    uint16_t read_signals = (uint16_t)(h->rrts & h->rx_modem_mask);
    uint16_t modem_signals = (uint16_t)(h->rx_modem_flags & h->rx_modem_mask);

    /* RMSC (Receive Modem Status Change) set => Trigger interrupt 13 on change */
    if (read_signals != modem_signals)
    {
        h->irq13_modem++;

        /* Latch modem flags into status register NOW so the mismatch resolves.
         * Without this, the same mismatch fires on every IOX+11 write (because
         * SINTRAN re-enables modemStatusChangeIE before reading IOX+10).
         * IOX+10 read also latches - this is the same operation done proactively. */
        h->rrts &= (uint16_t)~h->rx_modem_mask;
        h->rrts |= (uint16_t)(h->rx_modem_flags & h->rx_modem_mask);

        irq(h, 13);
    }
}

static void check_trigger_interrupt(nd_hdlc *h)
{
    /*** LEVEL 13 RX ***/
    if (h->rrts & ND_HDLC_RRTS_DATA_AVAILABLE)
    {
        if (h->rtc & ND_HDLC_RTC_ENABLE_RECEIVER_DMA)
            h->rrts &= (uint16_t)~ND_HDLC_RRTS_DATA_AVAILABLE;
        if (h->rtc & ND_HDLC_RTC_DATA_AVAILABLE_IE)
        {
            h->irq13_data_avail++;
            irq(h, 13);
        }
    }

    if (h->rrts & ND_HDLC_RRTS_STATUS_AVAILABLE)
    {
        if (h->rtc & ND_HDLC_RTC_ENABLE_RECEIVER_DMA)
            h->rrts &= (uint16_t)~ND_HDLC_RRTS_STATUS_AVAILABLE;
        if (h->rtc & ND_HDLC_RTC_STATUS_AVAILABLE_IE)
        {
            h->irq13_status_avail++;
            irq(h, 13);
        }
    }

    /*** LEVEL 12 TX ***/
    if ((h->rtts & ND_HDLC_RTTS_BUFFER_EMPTY) && (h->ttc & ND_HDLC_TTC_BUFFER_EMPTY_IE))
    {
        h->irq12_count++;
        irq(h, 12);
    }

    if ((h->rtts & ND_HDLC_RTTS_UNDERRUN) && (h->ttc & ND_HDLC_TTC_UNDERRUN_IE))
        irq(h, 12);
}

static void update_rqts(nd_hdlc *h)
{
    /* In maintenance mode, always set RTS */
    if (h->maintenance_mode)
    {
        modem_set_rts(h, true);
        return;
    }

    /* A = Negated Signal Detect */
    bool a = !(h->rx_modem_flags & ND_HDLC_RRTS_SIGNAL_DETECTOR);

    /* B = RequestToSend OR TransmitterActive, then negated */
    bool b = (h->ttc & ND_HDLC_TTC_REQUEST_TO_SEND) || (h->rtts & ND_HDLC_RTTS_ACTIVE);
    b = !b;

    /* C = Half Duplex mode */
    bool c = (h->ttc & ND_HDLC_TTC_HALF_DUPLEX) != 0;

    /* RQTS is a 3-input Negated-OR (NOR) from A, B and C */
    modem_set_rts(h, !(a || b || c));
}

/* ------------------------------------------------------------------------ *
 * Callbacks from the chip and the DMA module
 * ------------------------------------------------------------------------ */

static void set_bit(uint16_t *reg, uint16_t bit, bool value)
{
    if (value)
        *reg |= bit;
    else
        *reg &= (uint16_t)~bit;
}

void hdlc_on_signal_changed(nd_hdlc *h, int signal, bool value)
{
    /* As the old chip model's pin handler (C# Com5025_OnPinValueChanged):
     * - RXA: status only, no interrupt check
     * - RSA: status + interrupt check (rising edge only)
     * - TXA: status + request-to-send update, no interrupt check
     * - TBMT, TXU: status + interrupt check
     * The chip's sync/flag-received and data-available pins are gone: DMA
     * traffic never raised them. */
    switch (signal)
    {
    case HDLC_SIG_RXA:
        set_bit(&h->rrts, ND_HDLC_RRTS_RECEIVER_ACTIVE, value);
        break;

    case HDLC_SIG_TXA:
        set_bit(&h->rtts, ND_HDLC_RTTS_ACTIVE, value);
        update_rqts(h);
        break;

    case HDLC_SIG_TBMT:
        set_bit(&h->rtts, ND_HDLC_RTTS_BUFFER_EMPTY, value);
        check_trigger_interrupt(h);
        break;

    case HDLC_SIG_TXU:
        set_bit(&h->rtts, ND_HDLC_RTTS_UNDERRUN, value);
        check_trigger_interrupt(h);
        break;

    case HDLC_SIG_RSA:
        set_bit(&h->rrts, ND_HDLC_RRTS_STATUS_AVAILABLE, value);
        if (value)
            check_trigger_interrupt(h);
        break;

    default:
        break;
    }
}

void hdlc_on_dma_interrupt(nd_hdlc *h, uint16_t level)
{
    if (level == 12)
        h->irq12_count++;
    if (level == 13)
    {
        h->irq13_count++;
        h->irq13_dma++;
    }
    irq(h, level);
}

bool hdlc_send_outbound(nd_hdlc *h)
{
    /* nd100x send_outbound_frame: only with a send callback and a non-empty
     * buffer; then the device counts the frame and the modem drops it when not
     * connected. The wire framing (flags, stuffing, FCS) is the host's job now,
     * so nd100x's "stuffed frame does not fit HDLC_MAX_FRAME_SIZE + 10" drop
     * is not here (see nd_hdlc.h). */
    if (h->outbound_size == 0 || h->send_frame == NULL || h->job_abort)
        return true;

    if (!h->m_connected)
    {
        /* Not connected - frame dropped (SINTRAN may send before the line is up) */
        h->frames_tx++;
        h->tx_frames_no_carrier++;
        return true;
    }

    if (!h->send_frame(h->send_ctx, h->outbound, h->outbound_size))
    {
        h->tx_host_refusals++;
        return false;
    }
    h->frames_tx++;
    return true;
}

/* ------------------------------------------------------------------------ *
 * Receive side of the transport
 * ------------------------------------------------------------------------ */

bool nd_hdlc_receive_frame(nd_hdlc *h, const uint8_t *frame, uint16_t len, bool fcs_bad)
{
    if (h == NULL || (frame == NULL && len > 0))
        return false;

    /* C# guard: ignore data when receiver is not active (e.g. after LIST_EMPTY).
     * nd100x throws the bytes away here; this core refuses them so the host
     * keeps the frame. */
    if (!(h->rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE))
    {
        h->rx_frames_refused++;
        return false;
    }

    if (len > ND_HDLC_MAX_RX_FRAME)
    {
        /* nd100x's frame machine runs out of room and drops the frame. */
        h->rx_frames_too_long++;
        return true;
    }

    if (h->rx_q_count >= ND_HDLC_RX_QUEUE_FRAMES)
    {
        h->rx_frames_refused++;
        return false;
    }

    nd_hdlc_rx_slot *s = &h->rx_queue[(h->rx_q_head + h->rx_q_count) % ND_HDLC_RX_QUEUE_FRAMES];
    for (uint16_t i = 0; i < len; i++)
        s->data[i] = frame[i];
    s->len = len;
    s->fcs_bad = fcs_bad;
    h->rx_q_count++;
    return true;
}

uint8_t nd_hdlc_rx_credit(const nd_hdlc *h)
{
    if (h == NULL || !(h->rrts & ND_HDLC_RRTS_RECEIVER_ACTIVE))
        return 0;
    return (uint8_t)(ND_HDLC_RX_QUEUE_FRAMES - h->rx_q_count);
}

/* ------------------------------------------------------------------------ *
 * Init
 * ------------------------------------------------------------------------ */

bool nd_hdlc_init(nd_hdlc *h, uint8_t thumbwheel, const nd_bus_hal *hal, void *ctx,
                  nd_dma_engine *dma, nd_hdlc_send_frame_fn send_frame, void *send_ctx)
{
    if (h == NULL || dma == NULL || thumbwheel < 1 || thumbwheel > 5)
        return false;

    /* Fresh state, as nd100x's memset of HDLCData. */
    uint8_t *p = (uint8_t *)h;
    for (size_t i = 0; i < sizeof(*h); i++)
        p[i] = 0;

    const int idx = thumbwheel - 1;
    h->base.vt = &HDLC_VT;
    h->base.hal = hal;
    h->base.ctx = ctx;
    h->base.start_address = HDLC_DEFS[idx].address_base;
    h->base.end_address = HDLC_DEFS[idx].address_base + 15u; /* 16 registers */
    h->base.ident_code = HDLC_DEFS[idx].ident_code;
    h->base.int_level = 12; /* Default to transmitter interrupt level */
    h->base.interrupt_bits = 0;

    h->dma = dma;
    h->send_frame = send_frame;
    h->send_ctx = send_ctx;
    h->thumbwheel = thumbwheel;

    hdlc_dma_init(h);
    hdlc_reset_card(h);
    return true;
}
