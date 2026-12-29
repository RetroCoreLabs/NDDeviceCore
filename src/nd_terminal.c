/**************************************************************************
** ND ASYNCHRONOUS TERMINAL / SERIAL LINE - see nd_terminal.h for the      **
** register map, the two-interrupt-level model, doc references and the     **
** authority note.                                                         **
**                                                                        **
** SHAPE. A PHASE MACHINE over the shared, serialised nd_char_queue. The   **
** driver NEVER touches an endpoint directly and NEVER blocks: it keeps at **
** most ONE nd_char_request outstanding and advances from that request's   **
** completion callback plus tick(). Two independent half-UARTs share the   **
** one seam:                                                              **
**   RX (receiver, level 12): tick() pulls a byte with an nd_char GET when  **
**     the backend reports one waiting (rx_ready), buffers it (masks to the **
**     char length + optional parity), sets "data available" and raises    **
**     level 12 if the receiver interrupt is enabled. Reading +0 returns    **
**     the byte and drops level 12.                                        **
**   TX (transmitter, level 10): writing +5 queues a byte; tick() PUTs it   **
**     via nd_char; on completion it sets "ready for transfer" and raises   **
**     level 10 if the transmitter interrupt is enabled.                    **
**   TEST MODE (receiver control b3): loopback - the transmitted byte is    **
**     fed straight back into the receive path instead of the backend.      **
**                                                                        **
** AUTHORITY. Ported from the C# oracle NDBusTerminal.cs, cross-checked     **
** against nd100x deviceTerminal.c. Divergences are marked "DIVERGENCE:".   **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_terminal.h"

/* IOX register offsets from the base address. Mirrors the oracle's Register
 * enum (and nd100x TerminalRegister). Even offsets read, odd offsets write. */
enum
{
    REG_READ_INPUT_DATA    = 0, /* R  last received char (clears data-avail)  */
    REG_WRITE_NO_OP        = 1, /* W  no operation                            */
    REG_READ_INPUT_STATUS  = 2, /* R  receiver status                         */
    REG_WRITE_INPUT_CTRL   = 3, /* W  receiver control                        */
    REG_READ_RETURN0       = 4, /* R  returns 0                               */
    REG_WRITE_DATA         = 5, /* W  transmitter char                        */
    REG_READ_OUTPUT_STATUS = 6, /* R  transmitter status                      */
    REG_WRITE_OUTPUT_CTRL  = 7  /* W  transmitter control                     */
};

/* Receiver status bit positions (read +2). Mirrors ReceiverStatusBits. */
enum
{
    RXS_INT_ENABLED = 0,
    RXS_ACTIVE      = 2,
    RXS_READY       = 3,   /* data available / ready for transfer            */
    RXS_ERROR_ANY   = 4,   /* OR of framing|parity|overrun, computed on read */
    RXS_FRAMING     = 5,
    RXS_PARITY      = 6,
    RXS_OVERRUN     = 7,
    RXS_NO_CARRIER  = 11
};

/* Receiver control bit positions (write +3). Mirrors ReceiverControlBits. */
enum
{
    RXC_INT_ENABLE   = 0,
    RXC_ACTIVATE     = 2,
    RXC_TEST_MODE    = 3,   /* loopback                                       */
    RXC_DEVICE_CLEAR = 4,
    RXC_CHARLEN_LO   = 11,  /* bits 11-12: 00=8, 01=7, 10=6, 11=5             */
    RXC_CHARLEN_HI   = 12,
    RXC_STOP_BITS    = 13,  /* not modelled (no baud/framing timing)          */
    RXC_PARITY_GEN   = 14
};

/* Transmitter status bit positions (read +6). Mirrors TransmitterStatusBits. */
enum
{
    TXS_INT_ENABLED = 0,
    TXS_READY       = 3
};

/* Transmitter control bit positions (write +7). */
enum
{
    TXC_INT_ENABLE = 0
};

/* The two interrupt levels this one device drives, independently. */
#define RX_LEVEL 12  /* receiver: data available    */
#define TX_LEVEL 10  /* transmitter: ready for xfer */

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* Odd-parity lookup, copied VERBATIM from the oracle's oddParity[256] table.
 * oddParity[v] == 1 iff v has an ODD number of set bits; used to set bit 7 as
 * the (odd) parity bit in 8-bit mode and in 7-bit mode with parity generation.
 * Kept as a table (not computed) to stay bit-identical to the oracle. */
static const uint8_t ODD_PARITY[256] = {
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    1,0,0,1,0,1,1,0,0,1,1,0,1,0,0,1,
    0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0
};

/* --- interrupt lines --------------------------------------------------- *
 * The receiver interrupt (level 12) fires iff its enable AND data-available
 * are both set; the transmitter interrupt (level 10) iff its enable AND
 * ready-for-transfer are both set. Both mirror the oracle's
 * SetInterruptBit(level, enable && ready) calls exactly. */
static void term_update_rx_int(nd_terminal *t)
{
    nd_device_set_interrupt_level(&t->base,
                                  t->rx_int_enabled && t->rx_ready,
                                  RX_LEVEL);
}

static void term_update_tx_int(nd_terminal *t)
{
    nd_device_set_interrupt_level(&t->base,
                                  t->tx_int_enabled && t->tx_ready,
                                  TX_LEVEL);
}

/* --- full reset (power-on AND receiver-control device-clear b4) --------- *
 * Mirrors the oracle Reset(): input queue cleared, receiver left ACTIVE and
 * not-ready, transmitter left ready-for-transfer, char length 7.
 * DIVERGENCE: the C# Reset() does NOT clear the pending interrupt bits (a
 * latent bug - a stale level-10/12 could stay asserted). We clear BOTH levels
 * on reset so a device clear truly quiesces the line, matching device-clear
 * intent and avoiding a stuck interrupt on the bare-metal bus loop. */
static void term_reset(nd_device *dev)
{
    nd_terminal *t = (nd_terminal *)dev;

    /* Abandon any queued / loopback work (a reset drops in-flight bytes). The
     * one nd_char_request may still be owned by the queue: a device clear from
     * the CPU comes at any time. Then we stay busy until it is back, or the next
     * character would be submitted on it, refused and lost. */
    t->req_busy   = t->creq._queued;
    t->pending_tx = false;
    t->loop_have  = false;
    t->tx_char    = 0;
    t->loop_char  = 0;

    /* Receiver: active, no data available, no errors, carrier present. */
    t->rx_int_enabled = false;
    t->rx_active      = true;   /* oracle Reset(): receiverStatus = Active     */
    t->rx_ready       = false;
    t->err_framing    = false;
    t->err_parity     = false;
    t->err_overrun    = false;
    t->no_carrier     = false;
    t->rx_char        = 0;

    t->rx_control = 0;
    t->test_mode  = false;
    t->parity_gen = false;
    t->char_len   = 7;          /* oracle Reset(): characterLen = 7            */

    /* Transmitter: idle and ready to accept a char. */
    t->tx_int_enabled = false;
    t->tx_ready       = true;   /* oracle Reset(): transmitterStatus = Ready   */

    /* Drop both interrupt levels (see DIVERGENCE above). */
    nd_device_clear_interrupt(dev, RX_LEVEL);
    nd_device_clear_interrupt(dev, TX_LEVEL);
}

/* --- receive delivery -------------------------------------------------- *
 * Take one raw input byte, apply the character-length mask and (in 8-bit mode
 * always, in 7-bit mode when parity generation is on) the odd-parity bit,
 * buffer it, set data-available and raise level 12 if enabled. This mirrors
 * the oracle Clock()/nd100x Terminal_Tick() dequeue-and-mask block EXACTLY.
 * The caller guarantees the gate (!rx_ready) so there is no overrun path -
 * same as the oracle, whose delivery is guarded by "ready == 0". */
static void term_deliver_rx(nd_terminal *t, uint8_t raw)
{
    uint16_t value = raw;

    switch (t->char_len)
    {
    case 8:
        value &= 0xFFu;
        if (ODD_PARITY[value] == 1u)
            value |= (uint16_t)(1u << 7);
        break;
    case 7:
        value &= 0x7Fu;
        if (t->parity_gen && ODD_PARITY[value] == 1u)
            value |= (uint16_t)(1u << 7);
        break;
    case 6:
        value &= 0x3Fu;
        break;
    case 5:
        value &= 0x1Fu;
        break;
    default:
        value &= 0xFFu;   /* defensive - char_len is always 5..8 */
        break;
    }

    t->rx_char  = value;
    t->rx_ready = true;
    term_update_rx_int(t);
}

/* --- the one shared completion callback -------------------------------- *
 * Fired by nd_char_queue_tick() when our GET or PUT finishes. This is where
 * the phase machine advances: a PUT completing is "transmit done" (WriteEnd),
 * a GET completing with a byte is "receive arrived". */
static void term_char_complete(void *requester, nd_char_request *req)
{
    nd_terminal *t = (nd_terminal *)requester;

    const uint32_t was = nd_hal_lock(t->base.hal, t->base.ctx);

    t->req_busy = false;

    if (req->op == ND_CHAR_PUT)
    {
        /* Transmit finished. Oracle WriteEnd(): ready-for-transfer <- true,
         * raise level 10 if the transmitter interrupt is enabled. */
        /* Not with a new character waiting: a device clear in the middle of
         * this one made the transmitter ready early, and it was used. */
        if (!t->pending_tx)
            t->tx_ready = true;
        term_update_tx_int(t);
    }
    else /* ND_CHAR_GET */
    {
        /* A backend receive byte. If none was actually available (a live line
         * polled idle) we simply do nothing; tick() only issues a GET when the
         * backend reports one waiting, so this is the belt-and-braces branch. */
        if (!req->error && req->have_byte && req->value_in >= 0)
            term_deliver_rx(t, (uint8_t)(req->value_in & 0xFF));
    }
    nd_hal_unlock(t->base.hal, t->base.ctx, was);
}

/* Submit one byte op onto the shared seam and mark ourselves busy. */
static void term_submit(nd_terminal *t, nd_char_op op, uint8_t value)
{
    t->creq.op          = op;
    t->creq.channel     = t->channel;
    t->creq.value       = value;
    t->creq.requester   = t;
    t->creq.on_complete = term_char_complete;

    if (nd_char_submit(t->chan, &t->creq))
        t->req_busy = true;
}

/* --- device vtable ----------------------------------------------------- */

/* tick(): the single submission point. With ONE request outstanding at a time
 * we prioritise, in order: a pending transmit (PUT), a pending loopback
 * delivery, then a backend receive pull (GET). The phase progress itself
 * happens in term_char_complete; tick() only starts the next op. */
static uint16_t term_tick(nd_device *dev)
{
    nd_terminal *t = (nd_terminal *)dev;
    uint32_t was;

    /* A request the consumer dropped from the queue (a byte nobody took, thrown
     * away at a master clear) never completes: the line is free again. */
    if (t->req_busy && !t->creq._queued)
        t->req_busy = false;

    if (!t->req_busy)
    {
        if (nd_look_flag(&t->pending_tx))
        {
            /* Push the queued transmit byte to the endpoint. */
            uint8_t c;

            was = nd_hal_lock(dev->hal, dev->ctx);
            c = t->tx_char;
            t->pending_tx = false;
            nd_hal_unlock(dev->hal, dev->ctx, was);
            term_submit(t, ND_CHAR_PUT, c);
        }
        else if (nd_look_flag(&t->loop_have) && !nd_look_flag(&t->rx_ready) &&
                 nd_look_flag(&t->tx_ready))
        {
            /* Test-mode loopback: the transmitted byte becomes a receive byte.
             * No backend request is used (the char never leaves the device).
             * Delivered without a receiver-active gate, exactly like the
             * oracle's inputQueue drain, which does not check "active". */
            was = nd_hal_lock(dev->hal, dev->ctx);
            if (t->loop_have)           /* not cleared by the CPU just now */
            {
                t->loop_have = false;
                term_deliver_rx(t, t->loop_char);
            }
            nd_hal_unlock(dev->hal, dev->ctx, was);
        }
        else if (nd_look_flag(&t->rx_active) && !nd_look_flag(&t->rx_ready) &&
                 nd_look_flag(&t->tx_ready))
        {
            /* Pull a live receive byte ONLY when the backend reports one
             * waiting. Gating on rx_ready is essential: it stops an endless
             * stream of empty GETs (which would never let the seam go idle).
             * A backend that cannot report readiness (rx_ready == NULL, e.g. a
             * pure file stream) is not auto-polled here - a terminal endpoint
             * always provides rx_ready. */
            const nd_char_dev *d = (t->chan != NULL) ? t->chan->dev : NULL;
            if (d != NULL && d->rx_ready != NULL &&
                d->rx_ready(d->ctx, t->channel))
            {
                term_submit(t, ND_CHAR_GET, 0);
            }
        }
    }

    return nd_look_16(&dev->interrupt_bits);
}

static uint16_t term_read(nd_device *dev, uint32_t address)
{
    nd_terminal *t = (nd_terminal *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_READ_INPUT_DATA:
    {
        /* Return the buffered char, then clear it and drop data-available.
         * Oracle: uart_inputbuf read, then ReadyForTransfer cleared and the
         * level-12 interrupt recomputed (-> dropped, since ready is now 0). */
        uint16_t v = t->rx_char;
        t->rx_char  = 0;
        t->rx_ready = false;
        term_update_rx_int(t);
        return v;
    }

    case REG_READ_INPUT_STATUS:
    {
        /* Assemble the receiver status word. Bit 4 (error-any) is the OR of
         * the error bits and is COMPUTED ON READ, per the oracle. */
        uint16_t v = 0;
        if (t->rx_int_enabled) v |= (uint16_t)(1u << RXS_INT_ENABLED);
        if (t->rx_active)      v |= (uint16_t)(1u << RXS_ACTIVE);
        if (t->rx_ready)       v |= (uint16_t)(1u << RXS_READY);
        if (t->err_framing)    v |= (uint16_t)(1u << RXS_FRAMING);
        if (t->err_parity)     v |= (uint16_t)(1u << RXS_PARITY);
        if (t->err_overrun)    v |= (uint16_t)(1u << RXS_OVERRUN);
        if (t->no_carrier)     v |= (uint16_t)(1u << RXS_NO_CARRIER);
        if (t->err_framing || t->err_parity || t->err_overrun)
            v |= (uint16_t)(1u << RXS_ERROR_ANY);
        return v;
    }

    case REG_READ_RETURN0:
        return 0;   /* oracle: returns 0, no side effect */

    case REG_READ_OUTPUT_STATUS:
    {
        uint16_t v = 0;
        if (t->tx_int_enabled) v |= (uint16_t)(1u << TXS_INT_ENABLED);
        if (t->tx_ready)       v |= (uint16_t)(1u << TXS_READY);
        return v;
    }

    default:
        /* +1, +3, +5, +7 are write-only registers - reads return 0. */
        return 0;
    }
}

static void term_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_terminal *t = (nd_terminal *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_WRITE_NO_OP:
        break;   /* oracle: do nothing */

    case REG_WRITE_INPUT_CTRL:
    {
        t->rx_control = value;

        /* Receiver interrupt-enable and active follow the control bits. */
        t->rx_int_enabled = bit_set(value, RXC_INT_ENABLE);
        t->rx_active      = bit_set(value, RXC_ACTIVATE);

        /* Recompute the level-12 line from the new enable + current ready. */
        term_update_rx_int(t);

        /* Device clear (b4): a full reset.
         * DIVERGENCE: the C# oracle falls through after Reset() and then
         * recomputes characterLen from the just-zeroed control (giving 8) and
         * re-clears errors. We treat a device clear as a clean full reset and
         * RETURN, leaving char_len at its reset default of 7. The reset's own
         * defaults are the intended post-clear state. */
        if (bit_set(value, RXC_DEVICE_CLEAR))
        {
            term_reset(dev);
            return;
        }

        /* Derived character length from bits 11-12 (00=8,01=7,10=6,11=5). */
        switch (((unsigned)value >> RXC_CHARLEN_LO) & 0x3u)
        {
        case 0: t->char_len = 8; break;
        case 1: t->char_len = 7; break;
        case 2: t->char_len = 6; break;
        case 3: t->char_len = 5; break;
        default: t->char_len = 7; break;   /* unreachable */
        }

        t->test_mode  = bit_set(value, RXC_TEST_MODE);
        t->parity_gen = bit_set(value, RXC_PARITY_GEN);

        /* Clear the error bits on a control write, like the oracle. */
        t->err_framing = false;
        t->err_parity  = false;
        t->err_overrun = false;
        break;
    }

    case REG_WRITE_DATA:
    {
        uint8_t c;

        /* Oracle: writing 0 is a documented NO-OP (a NUL is dropped). */
        if (value == 0)
            break;

        c = (uint8_t)(value & 0x7Fu);   /* transmit is masked to 7 bits */

        /* Begin a transmit: clear ready-for-transfer and drop level 10 (it is
         * re-raised on completion). */
        t->tx_ready = false;
        term_update_tx_int(t);

        if (t->test_mode)
        {
            /* Loopback: the char feeds the receive path instead of a backend
             * PUT. The transmit still "completes" immediately (WriteEnd) so the
             * transmitter is ready again and level 10 re-raises if enabled. */
            t->loop_char = c;
            t->loop_have = true;

            t->tx_ready = true;
            term_update_tx_int(t);
        }
        else
        {
            /* Normal path: queue the byte for a backend PUT. tick() submits it
             * (keeping the ONE-outstanding-request discipline even if a GET is
             * in flight right now). */
            t->tx_char    = c;
            t->pending_tx = true;
        }
        break;
    }

    case REG_WRITE_OUTPUT_CTRL:
        /* Transmitter interrupt-enable follows control bit 0; recompute the
         * level-10 line from the new enable + current ready. */
        t->tx_int_enabled = bit_set(value, TXC_INT_ENABLE);
        term_update_tx_int(t);
        break;

    default:
        /* +0, +2, +4, +6 are read-only registers - ignore writes. */
        break;
    }
}

/* IDENT on the queried level. Answer ONLY if we have a pending interrupt on
 * that exact level; then clear that level's enable + interrupt bit and return
 * the ident code, else 0 so the daisy chain passes on. This device answers on
 * BOTH level 10 (transmitter) and level 12 (receiver). Mirrors nd100x
 * Terminal_Ident and the oracle IDENT override (which clears the matching
 * InterruptEnabled). */
static uint16_t term_ident(nd_device *dev, uint16_t level)
{
    nd_terminal *t = (nd_terminal *)dev;

    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
        return 0;

    if (level == RX_LEVEL)
        t->rx_int_enabled = false;
    else if (level == TX_LEVEL)
        t->tx_int_enabled = false;

    nd_device_clear_interrupt(dev, level);
    return dev->ident_code;
}

static const nd_device_vt TERM_VT = {
    term_reset,
    term_tick,
    term_read,
    term_write,
    term_ident
};

/* --- thumbwheel -> base / ident table ---------------------------------- *
 * The full DeviceDefinitions table from the C# oracle (52 entries), values in
 * OCTAL as on the real card. Fields: base address, logical device number
 * (informational only - the device core does not use it), ident code.
 * endAddress is always base + 7.
 *
 * The nd100x C reference carries the identical table, so it is doubly
 * confirmed. A couple of oracle rows differ from the header's prose comment
 * (e.g. row 1 "TERMINAL 2" ident 05, not the header's "IDENT 121"); we follow
 * the DeviceDefinitions array, which both authoritative sources agree on. */
typedef struct
{
    uint16_t base;      /* IOX base address (octal on the card)   */
    uint16_t logical;   /* logical device number (informational)  */
    uint16_t ident;     /* ident code                             */
} term_def;

static const term_def TERM_DEFS[] = {
    /*  0 */ { 0300,  01,  01 },  /* CONSOLE / TERMINAL 1 */
    /*  1 */ { 0310,  011, 05 },  /* TERMINAL 2  */
    /*  2 */ { 0320,  042, 06 },  /* TERMINAL 3  */
    /*  3 */ { 0330,  043, 07 },  /* TERMINAL 4  */
    /*  4 */ { 0340,  044, 044 }, /* TERMINAL 5  */
    /*  5 */ { 0350,  045, 045 }, /* TERMINAL 6  */
    /*  6 */ { 0360,  046, 046 }, /* TERMINAL 7  */
    /*  7 */ { 0370,  047, 047 }, /* TERMINAL 8  */
    /*  8 */ { 01300, 060, 050 }, /* TERMINAL 9  */
    /*  9 */ { 01310, 061, 051 }, /* TERMINAL 10 */
    /* 10 */ { 01320, 062, 052 }, /* TERMINAL 11 */
    /* 11 */ { 01330, 063, 053 }, /* TERMINAL 12 */
    /* 12 */ { 01340, 064, 054 }, /* TERMINAL 13 */
    /* 13 */ { 01350, 065, 055 }, /* TERMINAL 14 */
    /* 14 */ { 01360, 066, 056 }, /* TERMINAL 15 */
    /* 15 */ { 01370, 067, 057 }, /* TERMINAL 16 */
    /* 16 */ { 0200,  07,  060 }, /* TERMINAL 17 */
    /* 17 */ { 0210,  017, 061 }, /* TERMINAL 18 */
    /* 18 */ { 0220,  052, 062 }, /* TERMINAL 19 */
    /* 19 */ { 0230,  053, 063 }, /* TERMINAL 20 */
    /* 20 */ { 0240,  054, 064 }, /* TERMINAL 21 */
    /* 21 */ { 0250,  055, 065 }, /* TERMINAL 22 */
    /* 22 */ { 0260,  056, 066 }, /* TERMINAL 23 */
    /* 23 */ { 0270,  057, 067 }, /* TERMINAL 24 */
    /* 24 */ { 01200, 070, 070 }, /* TERMINAL 25 */
    /* 25 */ { 01210, 071, 071 }, /* TERMINAL 26 */
    /* 26 */ { 01220, 072, 072 }, /* TERMINAL 27 */
    /* 27 */ { 01230, 073, 073 }, /* TERMINAL 28 */
    /* 28 */ { 01240, 074, 074 }, /* TERMINAL 29 */
    /* 29 */ { 01250, 075, 075 }, /* TERMINAL 30 */
    /* 30 */ { 01260, 076, 076 }, /* TERMINAL 31 */
    /* 31 */ { 01270, 077, 077 }, /* TERMINAL 32 */
    /* 32 */ { 0640,  01040, 0124 }, /* TERMINAL 33 */
    /* 33 */ { 0650,  01041, 0125 }, /* TERMINAL 34 */
    /* 34 */ { 0660,  01042, 0126 }, /* TERMINAL 35 */
    /* 35 */ { 0670,  01043, 0127 }, /* TERMINAL 36 */
    /* 36 */ { 01100, 01044, 0130 }, /* TERMINAL 37 */
    /* 37 */ { 01110, 01045, 0131 }, /* TERMINAL 38 */
    /* 38 */ { 01120, 01046, 0132 }, /* TERMINAL 39 */
    /* 39 */ { 01130, 01047, 0133 }, /* TERMINAL 40 */
    /* 40 */ { 01140, 01050, 0134 }, /* TERMINAL 41 */
    /* 41 */ { 01150, 01051, 0135 }, /* TERMINAL 42 */
    /* 42 */ { 01160, 01052, 0136 }, /* TERMINAL 43 */
    /* 43 */ { 01170, 01053, 0137 }, /* TERMINAL 44 */
    /* 44 */ { 01400, 01054, 0140 }, /* TERMINAL 45 */
    /* 45 */ { 01410, 01055, 0141 }, /* TERMINAL 46 */
    /* 46 */ { 01420, 01056, 0142 }, /* TERMINAL 47 */
    /* 47 */ { 01430, 01057, 0143 }, /* TERMINAL 48 */
    /* 48 */ { 01500, 01060, 0144 }, /* TERMINAL 49 */
    /* 49 */ { 01510, 01061, 0145 }, /* TERMINAL 50 */
    /* 50 */ { 01520, 01062, 0146 }, /* TERMINAL 51 */
    /* 51 */ { 01530, 01063, 0147 }  /* TERMINAL 52 */
};
#define TERM_DEFS_COUNT (sizeof(TERM_DEFS) / sizeof(TERM_DEFS[0]))

bool nd_terminal_init(nd_terminal *t,
                      uint8_t thumbwheel,
                      const nd_bus_hal *hal,
                      void *ctx,
                      nd_char_queue *chan)
{
    unsigned idx;

    if (t == NULL || chan == NULL)
        return false;

    /* Thumbwheel decode, VERBATIM from the oracle constructor (and identical
     * in nd100x CreateTerminalDevice):
     *   if (thumbwheel < count) { if (thumbwheel > 0) thumbwheel--; ... }
     *   else reject.
     * GOTCHA: because of the decrement, thumbwheel 0 AND thumbwheel 1 BOTH map
     * to table index 0 (base 0300, ident 01); thumbwheel 2 -> index 1 (0310),
     * and so on. The oracle comment explains it: "ID=0 doesn't really exist,
     * so it will be ID=1 = ID0". We reproduce the quirk exactly rather than
     * inventing a cleaner mapping. */
    if (thumbwheel >= TERM_DEFS_COUNT)
        return false;   /* oracle throws; on the bare-metal loop we reject */

    idx = thumbwheel;
    if (idx > 0)
        idx--;

    t->base.vt             = &TERM_VT;
    t->base.hal            = hal;
    t->base.ctx            = ctx;
    t->base.interrupt_bits = 0;

    /* nd_device carries a single int_level; the oracle sets it to 10 (output).
     * We do the same for parity with the oracle, but this core never relies on
     * it - it drives levels 10 and 12 explicitly (see term_update_*_int). */
    t->base.int_level = TX_LEVEL;

    t->base.ident_code    = TERM_DEFS[idx].ident;
    t->base.start_address = TERM_DEFS[idx].base;
    t->base.end_address   = (uint32_t)TERM_DEFS[idx].base + 7u;

    t->chan    = chan;
    /* One channel per line on the shared seam: use the table index so distinct
     * terminals sharing one queue address distinct backend channels. */
    t->channel = (uint8_t)idx;

    /* Zero the borrowed request struct at power-on. This is essential: the
     * caller may hand us an uninitialised nd_terminal, and nd_char_submit()
     * REJECTS a request whose queue-private _queued flag is already set. Not
     * clearing it here would silently drop every GET/PUT. */
    t->creq.op          = ND_CHAR_GET;
    t->creq.channel     = 0;
    t->creq.value       = 0;
    t->creq.requester   = NULL;
    t->creq.on_complete = NULL;
    t->creq.done        = false;
    t->creq.error       = false;
    t->creq.have_byte   = false;
    t->creq.value_in    = -1;
    t->creq._next       = NULL;
    t->creq._queued     = false;

    term_reset(&t->base);
    return true;
}
