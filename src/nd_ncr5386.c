/**************************************************************************
** NCR 5386 - see nd_ncr5386.h for the documents and who calls what      **
**                                                                       **
** DS = "NCR 5385E SCSI Protocol Controller Data Sheet", May 1985.       **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_ncr5386.h"

#include <stddef.h>

/* Command codes, DS 5.1. */
#define CMD_CHIP_RESET       0x00u
#define CMD_DISCONNECT       0x01u
#define CMD_PAUSE            0x02u
#define CMD_SET_ATN          0x03u
#define CMD_MESSAGE_ACCEPTED 0x04u
#define CMD_CHIP_DISABLE     0x05u
#define CMD_FIRST_INTERRUPTING 0x08u
#define CMD_SELECT_ATN       0x08u
#define CMD_SELECT           0x09u
#define CMD_RESELECT         0x0Au
#define CMD_DIAGNOSTIC       0x0Bu
#define CMD_TRANSFER_INFO    0x14u
#define CMD_TRANSFER_PAD     0x15u

/* Diagnostic status, DS 4.9. */
#define DIAG_SELF_TEST_DONE  0x80u
#define DIAG_RESULT_MASK     0x78u
#define DIAG_GOOD_PARITY     (3u << 3)
#define DIAG_BAD_PARITY      (4u << 3)

/* The select timeout counts periods of 1024 clocks (DS 4.10). ND's card feeds
 * the chip from a 10 MHz oscillator (OSC1 to pin 16, card 3207 sheet 19), so a
 * period is 102.4 us. One HAL tick is 1/527.5 ms (nd_bus_hal.h):
 *   102.4 us = 54.016 ticks.
 * SINTRAN loads 200 (WATFS in its driver): 20.5 ms. */
#define SELECT_PERIOD_TICKS_X1000 54016u

/* Leaving the bus after a timeout: the ID bits go off, SEL stays for 100 us so
 * that a target that is just answering is still heard (DS 5.5.7, tTOD). */
#define SELECT_ABORT_TICKS 53u

/* Kept out of the way of a running transfer, where every step counts: a byte
 * that nd_scsi.c's data_bytes() does not take goes through here twice. */
#if defined(__GNUC__) || defined(__clang__)
#define SELDOM __attribute__((noinline))
#else
#define SELDOM
#endif

static uint8_t code_of(const nd_ncr5386 *c)
{
    return c->command & ND_NCR_CMD_CODE;
}

/** Sets an interrupt. The phase bits stand still from here until the interrupt
 *  register is read ("only held while INT is active", DS 4.5). */
static void raise_interrupt(nd_ncr5386 *c, uint8_t bits)
{
    if (c->interrupt == 0)
    {
        c->held_phase = nd_scsi_lines(c->bus) & ND_SCSI_PHASE_MASK;
    }
    c->interrupt |= bits;
}

static void release_bus(nd_ncr5386 *c)
{
    c->bus->ctrl_i = 0;
    c->bus->data_i = 0;
    c->initiator = false;
}

static bool is_dma(const nd_ncr5386 *c)
{
    return (c->command & ND_NCR_CMD_DMA) != 0;
}

/** The transfer has moved all the bytes it was told to. */
static bool transfer_done(const nd_ncr5386 *c)
{
    return (c->command & ND_NCR_CMD_SINGLE_BYTE) ? c->single_done : c->count == 0;
}

static void count_byte(nd_ncr5386 *c)
{
    if (c->command & ND_NCR_CMD_SINGLE_BYTE)
    {
        c->single_done = true;      /* the counter is "neither used nor altered" */
    }
    else
    {
        c->count--;
    }
}

void nd_ncr5386_reset(nd_ncr5386 *c)
{
    release_bus(c);
    c->data = 0;
    c->command = 0;
    c->control = 0;
    c->dest_id = 0;
    c->interrupt = 0;
    c->count = 0;
    c->data_full = false;
    c->paused = false;
    c->pause_asked = false;
    c->disabled = false;
    c->state = ND_NCR_IDLE;
    c->phase = 0;
    c->held_phase = 0;
    c->single_done = false;
    c->pad_loaded = false;
    c->message_in = false;
    c->since = 0;
    c->hold_end = false;
    c->end_waits = false;
    /* The self test takes under 350 clocks (User's Guide): 35 us at 10 MHz. It
     * always passes here, and is done before a program can look. */
    c->diag_status = DIAG_SELF_TEST_DONE;
}

void nd_ncr5386_init(nd_ncr5386 *c, nd_scsi_bus *bus, uint8_t strap_id)
{
    c->bus = bus;
    c->strap_id = strap_id & 7u;
    nd_ncr5386_reset(c);
}

/** Data Turnaround (DS 5.5.10): the byte goes through the chip's registers and
 *  back. Bit 6 of the command asks for bad parity on the way. */
static void run_diagnostic(nd_ncr5386 *c)
{
    c->diag_status &= (uint8_t)~DIAG_RESULT_MASK;
    c->diag_status |= (c->command & ND_NCR_CMD_SINGLE_BYTE) ? DIAG_BAD_PARITY
                                                           : DIAG_GOOD_PARITY;
    c->state = ND_NCR_IDLE;
    raise_interrupt(c, ND_NCR_INT_FUNCTION_COMPLETE);
}

static void immediate_command(nd_ncr5386 *c, uint8_t value)
{
    switch (value & ND_NCR_CMD_CODE)
    {
    case CMD_CHIP_RESET:
        nd_ncr5386_reset(c);
        break;
    case CMD_DISCONNECT:
        /* "Not valid when Disconnected: ignored". While a Select runs the user
         * state is still Disconnected, and Pause is the way out of that. */
        if (c->initiator)
        {
            release_bus(c);
            c->state = ND_NCR_IDLE;
        }
        break;
    case CMD_PAUSE:
        if (!c->initiator)
        {
            c->pause_asked = true;
        }
        break;
    case CMD_SET_ATN:
        if (c->initiator)
        {
            c->bus->ctrl_i |= ND_SCSI_ATN;
        }
        break;
    case CMD_MESSAGE_ACCEPTED:
        /* ACK of the last message byte is what the target waits for. In any
         * other state the chip runs ACK itself. */
        if (c->initiator && c->state != ND_NCR_TRANSFER)
        {
            c->bus->ctrl_i &= (uint8_t)~ND_SCSI_ACK;
        }
        break;
    case CMD_CHIP_DISABLE:
        release_bus(c);
        c->state = ND_NCR_IDLE;
        c->disabled = true;
        break;
    default:                        /* reserved: ignored */
        break;
    }
}

static void interrupting_command(nd_ncr5386 *c, uint8_t value)
{
    c->command = value;
    c->data_full = false;           /* DS 4.5: always, for these commands */
    c->paused = false;
    c->pause_asked = false;
    c->single_done = false;
    c->pad_loaded = false;
    c->message_in = false;
    c->end_waits = false;

    switch (value & ND_NCR_CMD_CODE)
    {
    case CMD_SELECT_ATN:
    case CMD_SELECT:
    case CMD_RESELECT:
        if (!c->initiator)
        {
            c->state = ND_NCR_ARBITRATE;
            return;
        }
        break;
    case CMD_DIAGNOSTIC:
        if (!c->initiator)
        {
            c->state = ND_NCR_DIAGNOSTIC;
            return;
        }
        break;
    case CMD_TRANSFER_INFO:
    case CMD_TRANSFER_PAD:
        if (c->initiator)
        {
            c->phase = nd_scsi_lines(c->bus) & ND_SCSI_PHASE_MASK;
            c->state = ND_NCR_TRANSFER;
            return;
        }
        break;
    default:
        break;
    }
    raise_interrupt(c, ND_NCR_INT_INVALID_COMMAND);
}

uint8_t nd_ncr5386_read(nd_ncr5386 *c, uint8_t reg)
{
    uint8_t value = 0;
    uint8_t phase;

    if (c->disabled)
    {
        return 0;
    }
    switch (reg)
    {
    case ND_NCR_DATA:
        value = c->data;
        c->data_full = false;
        break;
    case ND_NCR_COMMAND:
        value = c->command;
        break;
    case ND_NCR_CONTROL:
        value = c->control;
        break;
    case ND_NCR_DEST_ID:
        value = c->dest_id;
        break;
    case ND_NCR_AUX_STATUS:
        phase = c->interrupt ? c->held_phase
                             : (uint8_t)(nd_scsi_lines(c->bus) & ND_SCSI_PHASE_MASK);
        value |= c->data_full ? ND_NCR_AUX_DATA_FULL : 0u;
        value |= (phase & ND_SCSI_MSG) ? ND_NCR_AUX_MSG : 0u;
        value |= (phase & ND_SCSI_CD) ? ND_NCR_AUX_CD : 0u;
        value |= (phase & ND_SCSI_IO) ? ND_NCR_AUX_IO : 0u;
        value |= c->paused ? ND_NCR_AUX_PAUSED : 0u;
        value |= (c->count == 0) ? ND_NCR_AUX_COUNT_ZERO : 0u;
        break;
    case ND_NCR_OWN_ID:
        value = c->strap_id;
        break;
    case ND_NCR_INTERRUPT:
        value = c->interrupt;
        c->interrupt = 0;
        break;
    case ND_NCR_SOURCE_ID:
        /* Who last selected US. Nobody does. The strap is what nd100x and
         * RetroCore show here. */
        value = c->strap_id;
        break;
    case ND_NCR_DIAG_STATUS:
        value = c->diag_status;
        break;
    case ND_NCR_COUNT_HIGH:
        value = (uint8_t)(c->count >> 16);
        break;
    case ND_NCR_COUNT_MID:
        value = (uint8_t)(c->count >> 8);
        break;
    case ND_NCR_COUNT_LOW:
        value = (uint8_t)c->count;
        break;
    default:
        break;
    }
    return value;
}

void nd_ncr5386_write(nd_ncr5386 *c, uint8_t reg, uint8_t value)
{
    if (c->disabled && !(reg == ND_NCR_COMMAND && value == CMD_CHIP_RESET))
    {
        return;
    }
    switch (reg)
    {
    case ND_NCR_DATA:
        c->data = value;
        c->data_full = true;
        if (c->state == ND_NCR_DIAGNOSTIC)
        {
            run_diagnostic(c);
        }
        break;
    case ND_NCR_COMMAND:
        if ((value & ND_NCR_CMD_CODE) < CMD_FIRST_INTERRUPTING)
        {
            immediate_command(c, value);
        }
        else
        {
            interrupting_command(c, value);
        }
        break;
    case ND_NCR_CONTROL:
        /* The 5386's own bits are kept as well: ND's SCSI-TV reads them back.
         *   Bit 3, Valid Phase Enable: "an interrupt for phase changes only when
         *   REQ becomes active" (NCR SCSI Engineering Notebook Rev 2, item 2).
         *   step_transfer() works that way with the bit off too: the only
         *   difference is that the interrupt comes with REQ and not before it.
         *   Bit 4: "reserved for synchronized operation" (User's Guide). */
        c->control = value & 0x1Fu;
        break;
    case ND_NCR_DEST_ID:
        c->dest_id = value & 7u;
        break;
    case ND_NCR_COUNT_HIGH:
        c->count = (c->count & 0x00FFFFu) | ((uint32_t)value << 16);
        break;
    case ND_NCR_COUNT_MID:
        c->count = (c->count & 0xFF00FFu) | ((uint32_t)value << 8);
        break;
    case ND_NCR_COUNT_LOW:
        c->count = (c->count & 0xFFFF00u) | value;
        break;
    default:                        /* read only */
        break;
    }
}

uint32_t nd_ncr5386_dma_left(const nd_ncr5386 *c)
{
    uint32_t left;

    if (c->state != ND_NCR_TRANSFER || !is_dma(c) || transfer_done(c))
    {
        return 0;
    }
    left = (c->command & ND_NCR_CMD_SINGLE_BYTE) ? 1u : c->count;
    if (code_of(c) == CMD_TRANSFER_PAD)
    {
        /* Out: one byte, sent over and over. In: none reaches the card. */
        return ((c->phase & ND_SCSI_IO) || c->pad_loaded || c->data_full) ? 0u : 1u;
    }
    /* Out: a byte in the data register is one the chip already has. */
    if (!(c->phase & ND_SCSI_IO) && c->data_full)
    {
        left--;
    }
    return left;
}

bool nd_ncr5386_dreq(const nd_ncr5386 *c)
{
    if (c->state != ND_NCR_TRANSFER || !is_dma(c))
    {
        return false;
    }
    if (c->phase & ND_SCSI_IO)
    {
        return c->data_full && code_of(c) == CMD_TRANSFER_INFO;
    }
    return !c->data_full && nd_ncr5386_dma_left(c) > 0;
}

uint8_t nd_ncr5386_dma_take(nd_ncr5386 *c)
{
    c->data_full = false;
    return c->data;
}

void nd_ncr5386_dma_give(nd_ncr5386 *c, uint8_t value)
{
    c->data = value;
    c->data_full = true;
}

/** Ends a transfer or a connection with an interrupt - but not before the card
 *  has the last bytes in memory. @return true if it did. */
static SELDOM bool end_with(nd_ncr5386 *c, uint8_t bits, nd_ncr_state next)
{
    if (is_dma(c) && c->state == ND_NCR_TRANSFER &&
        (c->hold_end || ((c->phase & ND_SCSI_IO) && nd_ncr5386_dreq(c))))
    {
        c->end_waits = true;
        return false;
    }
    c->end_waits = false;
    c->state = next;
    raise_interrupt(c, bits);
    return true;
}

/** The target let go of BSY while we were connected. */
static SELDOM bool step_disconnected(nd_ncr5386 *c)
{
    if (!end_with(c, ND_NCR_INT_DISCONNECTED, ND_NCR_IDLE))
    {
        return false;
    }
    release_bus(c);
    return true;
}

static bool step_transfer(nd_ncr5386 *c, uint8_t lines)
{
    nd_scsi_bus *b = c->bus;
    const bool pad = code_of(c) == CMD_TRANSFER_PAD;
    uint8_t phase = lines & ND_SCSI_PHASE_MASK;

    if (c->message_in)
    {
        if (!end_with(c, ND_NCR_INT_FUNCTION_COMPLETE, ND_NCR_WAIT_REQ))
        {
            return false;
        }
        c->message_in = false;
        return true;
    }

    /* Second half of a byte: the target has let go of REQ, so ACK goes off. */
    if (b->ctrl_i & ND_SCSI_ACK)
    {
        if (lines & ND_SCSI_REQ)
        {
            return false;
        }
        nd_ncr5386_ack_off(c);
        return true;
    }

    /* The target wants something this command cannot give it: another phase, or
     * more bytes than it was told to move. The phase is looked at only together
     * with REQ. The data sheet's "early notification" (an interrupt when the
     * lines change before REQ) is allowed, not promised. */
    if (!(lines & ND_SCSI_REQ))
    {
        return false;
    }
    if (phase != c->phase || transfer_done(c))
    {
        return end_with(c, ND_NCR_INT_BUS_SERVICE, ND_NCR_IDLE);
    }

    if (c->phase & ND_SCSI_IO)
    {
        if (!pad)
        {
            if (c->data_full)
            {
                return false;       /* nobody has taken the last byte yet */
            }
            nd_ncr5386_latch(c);
        }
        count_byte(c);
        nd_ncr5386_ack_on(c);
        if (c->phase == ND_SCSI_MSG_IN && transfer_done(c))
        {
            /* ACK stays on, so that the program can Set ATN before the target
             * goes on (DS 5.5.5). Message Accepted takes it off. */
            c->message_in = true;
        }
        return true;
    }

    if (!c->pad_loaded)
    {
        if (!c->data_full)
        {
            return false;           /* the byte has not come yet */
        }
        c->data_full = false;
        c->pad_loaded = pad;        /* Transfer Pad sends this one every time */
    }
    nd_ncr5386_put(c);
    count_byte(c);
    if (c->phase == ND_SCSI_MSG_OUT && transfer_done(c))
    {
        b->ctrl_i &= (uint8_t)~ND_SCSI_ATN;     /* before ACK of the last byte */
    }
    nd_ncr5386_ack_on(c);
    return true;
}

uint32_t nd_ncr5386_bytes_ahead(const nd_ncr5386 *c)
{
    const nd_scsi_bus *b = c->bus;

    if (c->state != ND_NCR_TRANSFER || c->command != (CMD_TRANSFER_INFO | ND_NCR_CMD_DMA) ||
        c->disabled || c->interrupt || !c->initiator || c->message_in || c->pad_loaded ||
        c->end_waits || c->count == 0)
    {
        return 0;
    }
    /* Our side pulls nothing (no ACK, no ATN), and the drive asks for a byte of
     * the phase the transfer began in. */
    if (b->rst || b->ctrl_i != 0 || b->ctrl_t != (ND_SCSI_BSY | ND_SCSI_REQ | c->phase))
    {
        return 0;
    }
    /* In: the data register is free. Out: it holds the byte. */
    if (c->data_full == ((c->phase & ND_SCSI_IO) != 0))
    {
        return 0;
    }
    return c->count - 1u;
}

static bool step_select_wait(nd_ncr5386 *c, uint8_t lines, uint64_t now)
{
    nd_scsi_bus *b = c->bus;

    if (lines & ND_SCSI_BSY)
    {
        /* The target is there. It has the bus now, and waits for SEL to go. */
        b->data_i = 0;
        b->ctrl_i &= (uint8_t)~(ND_SCSI_SEL | ND_SCSI_IO);
        c->initiator = true;
        c->state = ND_NCR_WAIT_REQ;
        raise_interrupt(c, ND_NCR_INT_FUNCTION_COMPLETE);
        return true;
    }
    if (c->state == ND_NCR_SELECT_ABORT)
    {
        if (now - c->since < SELECT_ABORT_TICKS)
        {
            return false;
        }
        release_bus(c);
        c->state = ND_NCR_IDLE;
        if (c->pause_asked)
        {
            c->pause_asked = false;
            c->paused = true;
        }
        else
        {
            raise_interrupt(c, ND_NCR_INT_DISCONNECTED);
        }
        return true;
    }
    /* Counter 0: wait for ever (DS 4.10); Pause is then the only way out. */
    if (c->pause_asked ||
        (c->count != 0 &&
         now - c->since >= (uint64_t)c->count * SELECT_PERIOD_TICKS_X1000 / 1000u))
    {
        b->data_i = 0;
        c->since = now;
        c->state = ND_NCR_SELECT_ABORT;
        return true;
    }
    return false;
}

/** Every state but a transfer. */
static SELDOM bool step_other(nd_ncr5386 *c, uint8_t lines, uint64_t now)
{
    nd_scsi_bus *b = c->bus;

    switch (c->state)
    {
    case ND_NCR_ARBITRATE:
        if (c->pause_asked)
        {
            c->pause_asked = false;
            c->paused = true;
            c->state = ND_NCR_IDLE;
            return true;
        }
        if (b->rst || (lines & (ND_SCSI_BSY | ND_SCSI_SEL)))
        {
            return false;
        }
        /* We are the only initiator, so arbitration is always won. */
        b->data_i = (uint8_t)((1u << c->strap_id) | (1u << c->dest_id));
        b->ctrl_i = ND_SCSI_SEL;
        if (code_of(c) == CMD_SELECT_ATN)
        {
            b->ctrl_i |= ND_SCSI_ATN;
        }
        else if (code_of(c) == CMD_RESELECT)
        {
            b->ctrl_i |= ND_SCSI_IO;    /* the mark of a reselection */
        }
        c->since = now;
        c->state = ND_NCR_SELECT_WAIT;
        return true;

    case ND_NCR_SELECT_WAIT:
    case ND_NCR_SELECT_ABORT:
        return step_select_wait(c, lines, now);

    case ND_NCR_WAIT_REQ:
        /* ACK still on: the last message byte is not accepted yet. */
        if ((lines & ND_SCSI_REQ) && !(b->ctrl_i & ND_SCSI_ACK))
        {
            c->state = ND_NCR_IDLE;
            raise_interrupt(c, ND_NCR_INT_BUS_SERVICE);
            return true;
        }
        return false;

    case ND_NCR_IDLE:
        if (c->pause_asked)         /* Pause with nothing to abort */
        {
            c->pause_asked = false;
            c->paused = true;
            return true;
        }
        return false;

    case ND_NCR_TRANSFER:           /* step_transfer() */
    case ND_NCR_DIAGNOSTIC:
    default:
        return false;
    }
}

bool nd_ncr5386_step(nd_ncr5386 *c, uint64_t now)
{
    const uint8_t lines = nd_scsi_lines(c->bus);

    /* Every event waits until the last interrupt has been read ("after the
     * interrupt status has been read, another interrupt may occur", DS 5.5.7). */
    if (c->disabled || c->interrupt)
    {
        return false;
    }
    if (c->initiator && !(lines & ND_SCSI_BSY))
    {
        return step_disconnected(c);
    }
    if (c->state == ND_NCR_TRANSFER)
    {
        return step_transfer(c, lines);
    }
    return step_other(c, lines, now);
}
