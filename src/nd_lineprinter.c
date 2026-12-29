/**************************************************************************
** ND LINE PRINTER - see nd_lineprinter.h for the register map, the         **
** single-interrupt-level model, doc references and the authority note.     **
**                                                                        **
** SHAPE. A PHASE MACHINE over the shared, serialised nd_char_queue - the    **
** OUTPUT-ONLY sibling of the terminal (nd_terminal.c). The driver NEVER     **
** touches an endpoint directly and NEVER blocks: it keeps at most ONE       **
** nd_char_request (a PUT) outstanding and advances from that request's      **
** completion callback plus tick():                                         **
**   PRINT (level 10): writing +1 latches a byte; tick() PUTs it via         **
**     nd_char; on completion the printer becomes ready-for-transfer again   **
**     and raises level 10 if the interrupt is enabled.                      **
**                                                                        **
** AUTHORITY. Ported from the C# oracle NDBusLinePrinter.cs. Divergences     **
** are marked "DIVERGENCE:".                                                **
**                                                                        **
** DIVERGENCES from the oracle, all shared with the terminal's TX half:      **
**   1. The oracle prints SYNCHRONOUSLY on the +1 write and keeps            **
**      ready-for-transfer permanently set. To route the byte through the    **
**      async nd_char seam (so it reaches a real, testable backend and       **
**      honours the ONE-request-outstanding rule) we clear ready-for-        **
**      transfer while the PUT is in flight and re-raise it - plus level 10  **
**      if the interrupt is enabled - on completion. This is also the more   **
**      faithful hardware model of the "ready for transfer" interrupt.       **
**   2. The oracle's device-clear branch (control b4) is an EMPTY stub. We   **
**      treat a device+interface clear as a full reset, exactly as the       **
**      terminal does, so a clear truly quiesces the line and cannot leave   **
**      a stale level-10 asserted on the bare-metal bus loop.                **
**   3. Illegal-control-character filtering (codes 0-37 octal, except        **
**      HT/LF/FF/CR/VFU) is not modelled - the oracle does not filter        **
**      either; it prints whatever byte is written, masked to 7 bits.        **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_lineprinter.h"

/* IOX register offsets from the base address. Mirrors the oracle's Register
 * enum. +0/+2 read, +1/+3 write. */
enum
{
    REG_READ_DATA     = 0, /* R  read data register (readback not modelled)  */
    REG_WRITE_DATA    = 1, /* W  write data buffer (the char to print)       */
    REG_READ_STATUS   = 2, /* R  status word                                 */
    REG_WRITE_CONTROL = 3  /* W  control word                                */
};

/* Status word bit positions (read +2). Mirrors StatusBits. */
enum
{
    ST_INT_ENABLED       = 0,  /* ready interrupt enabled                    */
    ST_ERR_INT_ENABLED   = 1,  /* error interrupt enabled                    */
    ST_ACTIVE            = 2,
    ST_READY             = 3,  /* ready for transfer                         */
    ST_ERROR_ANY         = 4,  /* OR of not-ready|out-of-paper, on read      */
    ST_NOT_READY         = 5,
    ST_OUT_OF_PAPER      = 6,
    ST_COMPRESSED_PITCH  = 7
};

/* Control word bit positions (write +3). Mirrors ControlBits. */
enum
{
    CT_INT_ENABLE      = 0,  /* enable interrupt on ready for transfer       */
    CT_ERR_INT_ENABLE  = 1,  /* enable interrupt on error                    */
    CT_ACTIVATE        = 2,  /* activate device (print buffered char)        */
    CT_TEST_MODE       = 3,
    CT_DEVICE_CLEAR    = 4   /* device and interface clear                   */
};

/* The single interrupt level this device drives. */
#define LP_LEVEL 10  /* "ready for transfer" */

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/* --- interrupt line ---------------------------------------------------- *
 * The ready interrupt (level 10) fires iff its enable AND ready-for-transfer
 * are both set. This mirrors the oracle's SetInterruptBit(level, enable &&
 * ready) contract; the error interrupt (b1) is latched into status only, as
 * this core never generates an error condition. */
static void lp_update_int(nd_lineprinter *lp)
{
    nd_device_set_interrupt_level(&lp->base,
                                  lp->int_enabled && lp->ready,
                                  LP_LEVEL);
}

/* --- full reset (power-on AND device-clear control b4) ------------------ *
 * Mirrors the oracle Reset(): status = ReadyForTransfer (i.e. ready, nothing
 * else). See DIVERGENCE 2 in the file header for the device-clear handling. */
static void lp_reset(nd_device *dev)
{
    nd_lineprinter *lp = (nd_lineprinter *)dev;

    /* Abandon any queued print (a reset drops the waiting byte). The one
     * nd_char_request may still be owned by the queue: a device clear from the
     * CPU comes at any time. Then we stay busy until it is back, or the next
     * character would be submitted on it, refused and lost. */
    lp->req_busy   = lp->creq._queued;
    lp->pending_tx = false;
    lp->tx_char    = 0;

    lp->int_enabled      = false;
    lp->err_int_enabled  = false;
    lp->active           = false;
    lp->ready            = true;   /* oracle Reset(): status = ReadyForTransfer */
    lp->not_ready        = false;
    lp->out_of_paper     = false;
    lp->compressed_pitch = false;
    lp->test_mode        = false;

    /* Drop the interrupt level (see DIVERGENCE 2 - oracle stubs device clear). */
    nd_device_clear_interrupt(dev, LP_LEVEL);
}

/* --- the one shared completion callback -------------------------------- *
 * Fired by nd_char_queue_tick() when our PUT finishes. Only PUTs are ever
 * submitted (there is no receive path). A PUT completing is "print done":
 * the printer is ready for the next char and raises level 10 if enabled. */
static void lp_char_complete(void *requester, nd_char_request *req)
{
    nd_lineprinter *lp = (nd_lineprinter *)requester;
    uint32_t was;

    (void)req;   /* op is always ND_CHAR_PUT; nothing to read back */

    was = nd_hal_lock(lp->base.hal, lp->base.ctx);
    lp->req_busy = false;
    if (!lp->pending_tx)        /* a control write made it ready early, and the *
                                 * CPU has already given the next character     */
        lp->ready = true;
    lp_update_int(lp);
    nd_hal_unlock(lp->base.hal, lp->base.ctx, was);
}

/* Submit one PUT onto the shared seam and mark ourselves busy. */
static void lp_submit(nd_lineprinter *lp, uint8_t value)
{
    lp->creq.op          = ND_CHAR_PUT;
    lp->creq.channel     = lp->channel;
    lp->creq.value       = value;
    lp->creq.requester   = lp;
    lp->creq.on_complete = lp_char_complete;

    if (nd_char_submit(lp->chan, &lp->creq))
        lp->req_busy = true;
}

/* --- device vtable ----------------------------------------------------- */

/* tick(): the single submission point. With ONE request outstanding at a time
 * we simply PUT the queued print byte when the seam is free. The phase
 * progress (ready + interrupt) happens in lp_char_complete. */
static uint16_t lp_tick(nd_device *dev)
{
    nd_lineprinter *lp = (nd_lineprinter *)dev;

    /* A request the consumer dropped from the queue never completes. */
    if (lp->req_busy && !lp->creq._queued)
        lp->req_busy = false;

    if (!lp->req_busy && nd_look_flag(&lp->pending_tx))
    {
        const uint32_t was = nd_hal_lock(dev->hal, dev->ctx);
        const uint8_t  c   = lp->tx_char;

        lp->pending_tx = false;
        nd_hal_unlock(dev->hal, dev->ctx, was);
        lp_submit(lp, c);
    }

    return nd_look_16(&dev->interrupt_bits);
}

static uint16_t lp_read(nd_device *dev, uint32_t address)
{
    nd_lineprinter *lp = (nd_lineprinter *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_READ_DATA:
        /* Oracle: nop. Test-mode buffer readback is not modelled. */
        return 0;

    case REG_READ_STATUS:
    {
        /* Assemble the status word. Bit 4 (error-any) is the OR of the two
         * fault bits and is COMPUTED ON READ, mirroring the terminal/oracle. */
        uint16_t v = 0;
        if (lp->int_enabled)      v |= (uint16_t)(1u << ST_INT_ENABLED);
        if (lp->err_int_enabled)  v |= (uint16_t)(1u << ST_ERR_INT_ENABLED);
        if (lp->active)           v |= (uint16_t)(1u << ST_ACTIVE);
        if (lp->ready)            v |= (uint16_t)(1u << ST_READY);
        if (lp->not_ready)        v |= (uint16_t)(1u << ST_NOT_READY);
        if (lp->out_of_paper)     v |= (uint16_t)(1u << ST_OUT_OF_PAPER);
        if (lp->compressed_pitch) v |= (uint16_t)(1u << ST_COMPRESSED_PITCH);
        if (lp->not_ready || lp->out_of_paper)
            v |= (uint16_t)(1u << ST_ERROR_ANY);
        return v;
    }

    default:
        /* +1, +3 are write-only registers - reads return 0. */
        return 0;
    }
}

static void lp_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_lineprinter *lp = (nd_lineprinter *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_WRITE_DATA:
    {
        /* Latch the character to print, masked to 7 bits like the oracle.
         * Begin the transmit: clear ready-for-transfer and drop level 10 (it
         * is re-raised on completion). tick() submits the PUT, preserving the
         * ONE-outstanding-request discipline. See DIVERGENCE 1. */
        uint8_t c = (uint8_t)(value & 0x7Fu);

        lp->ready = false;
        lp_update_int(lp);

        lp->tx_char    = c;
        lp->pending_tx = true;
        break;
    }

    case REG_WRITE_CONTROL:
    {
        lp->int_enabled     = bit_set(value, CT_INT_ENABLE);
        lp->err_int_enabled = bit_set(value, CT_ERR_INT_ENABLE);
        lp->active          = bit_set(value, CT_ACTIVATE);
        lp->test_mode       = bit_set(value, CT_TEST_MODE);

        /* Device+interface clear (b4): a full reset (see DIVERGENCE 2 - the
         * oracle stubs this branch empty; we quiesce the line). */
        if (bit_set(value, CT_DEVICE_CLEAR))
        {
            lp_reset(dev);
            return;
        }

        /* Oracle forces ReadyForTransfer on every control write, with the
         * standing TODO "Find out where to set this correctly". We reproduce
         * it: the printer reports ready and raises level 10 if the interrupt
         * is now enabled. If the enable bit is clear this recompute drops the
         * interrupt instead. */
        lp->ready = true;
        lp_update_int(lp);
        break;
    }

    default:
        /* +0, +2 are read-only registers - ignore writes. */
        break;
    }
}

/* IDENT on the queried level. Answer ONLY if we have a pending interrupt on
 * that exact level; then clear the ready interrupt-enable + the level and
 * return the ident code, else 0 so the daisy chain passes on. This device
 * answers on level 10 only. Mirrors the oracle IDENT override (which clears
 * InterruptEnabled before returning the code). */
static uint16_t lp_ident(nd_device *dev, uint16_t level)
{
    nd_lineprinter *lp = (nd_lineprinter *)dev;

    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
        return 0;

    lp->int_enabled = false;   /* oracle IDENT(): clears InterruptEnabled */
    nd_device_clear_interrupt(dev, level);
    return dev->ident_code;
}

static const nd_device_vt LP_VT = {
    lp_reset,
    lp_tick,
    lp_read,
    lp_write,
    lp_ident
};

/* --- thumbwheel -> base / ident table ---------------------------------- *
 * The oracle constructor implements exactly two positions (values in OCTAL as
 * on the real card). endAddress is always base + 3 (a 4-word device). All
 * positions interrupt on level 10.
 *
 * NB: unlike the terminal, the line printer has NO decrement quirk -
 * thumbwheel 0 -> index 0, thumbwheel 1 -> index 1, directly. */
typedef struct
{
    uint16_t base;   /* IOX base address (octal on the card) */
    uint16_t ident;  /* ident code                           */
} lp_def;

static const lp_def LP_DEFS[] = {
    /* 0 */ { 0430, 003 },  /* LINE PRINTER 1 (0430-0433, ident 03)  */
    /* 1 */ { 0434, 023 }   /* LINE PRINTER 2 (0434-0437, ident 023) */
};
#define LP_DEFS_COUNT (sizeof(LP_DEFS) / sizeof(LP_DEFS[0]))

bool nd_lineprinter_init(nd_lineprinter *lp,
                         uint8_t thumbwheel,
                         const nd_bus_hal *hal,
                         void *ctx,
                         nd_char_queue *chan)
{
    if (lp == NULL || chan == NULL)
        return false;

    /* The oracle constructor throws for any thumbwheel other than 0 or 1; on
     * the bare-metal loop we reject instead of throwing. */
    if (thumbwheel >= LP_DEFS_COUNT)
        return false;

    lp->base.vt             = &LP_VT;
    lp->base.hal            = hal;
    lp->base.ctx            = ctx;
    lp->base.interrupt_bits = 0;
    lp->base.int_level      = LP_LEVEL;   /* oracle: InterruptLevel = 10 */

    lp->base.ident_code    = LP_DEFS[thumbwheel].ident;
    lp->base.start_address = LP_DEFS[thumbwheel].base;
    lp->base.end_address   = (uint32_t)LP_DEFS[thumbwheel].base + 3u;

    lp->chan    = chan;
    /* One channel per printer on the shared seam: use the thumbwheel index so
     * two printers sharing one queue address distinct backend channels. */
    lp->channel = thumbwheel;

    /* Zero the borrowed request struct at power-on. Essential: the caller may
     * hand us an uninitialised nd_lineprinter, and nd_char_submit() REJECTS a
     * request whose queue-private _queued flag is already set - not clearing
     * it here would silently drop every PUT. */
    lp->creq.op          = ND_CHAR_PUT;
    lp->creq.channel     = 0;
    lp->creq.value       = 0;
    lp->creq.requester   = NULL;
    lp->creq.on_complete = NULL;
    lp->creq.done        = false;
    lp->creq.error       = false;
    lp->creq.have_byte   = false;
    lp->creq.value_in    = -1;
    lp->creq._next       = NULL;
    lp->creq._queued     = false;

    lp_reset(&lp->base);
    return true;
}
