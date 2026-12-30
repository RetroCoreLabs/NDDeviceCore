/**************************************************************************
** SCSI TARGET - see nd_scsi_target.h                                    **
**                                                                       **
** Every step looks at the lines and changes them under one hold of the  **
** lock; the drive's own work (ops) is called after the lock is let go.  **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_scsi_target.h"

#include <stddef.h>

/* Messages from the initiator, ANSI X3.131-1986 table 5-2. */
#define MSG_COMMAND_COMPLETE 0x00u
#define MSG_EXTENDED         0x01u     /* a length byte follows, then that many */
#define MSG_ABORT            0x06u
#define MSG_BUS_DEVICE_RESET 0x0Cu
#define MSG_IDENTIFY         0x80u

/* What a step found to do for the drive, after the lock. */

/** Length of a command from its first byte. Groups 3, 6 and 7 are not defined
 *  by SCSI-1; both drives here take them as 6 bytes and then refuse them. */
static uint8_t command_length(uint8_t opcode)
{
    switch (opcode >> 5)
    {
    case 1:
    case 2:
        return 10;
    case 4:
        return 16;
    case 5:
        return 12;
    default:
        return 6;
    }
}

static uint8_t phase_of(nd_scsi_target_state state)
{
    switch (state)
    {
    case ND_SCSI_T_MSG_OUT:  return ND_SCSI_MSG_OUT;
    case ND_SCSI_T_COMMAND:  return ND_SCSI_COMMAND;
    case ND_SCSI_T_DATA_IN:  return ND_SCSI_DATA_IN;
    case ND_SCSI_T_STATUS:   return ND_SCSI_STATUS;
    case ND_SCSI_T_MSG_IN:   return ND_SCSI_MSG_IN;
    default:                 return ND_SCSI_DATA_OUT;
    }
}

static void go_free(nd_scsi_target *t)
{
    t->state = ND_SCSI_T_FREE;
    t->req_on = false;
    t->ack_wait = false;
    t->bus->ctrl_t = 0;
    t->bus->data_t = 0;
}

/** Into the next phase - or first a message, when the initiator has one: a
 *  target answers ATN between two phases (SCSI-1 5.1.5). */
static void enter(nd_scsi_target *t, nd_scsi_target_state state)
{
    if ((t->bus->ctrl_i & ND_SCSI_ATN) && state != ND_SCSI_T_MSG_OUT)
    {
        t->resume = state;
        state = ND_SCSI_T_MSG_OUT;
        t->message_have = 0;
    }
    t->state = state;
}

void nd_scsi_target_init(nd_scsi_target *t, nd_scsi_bus *bus, uint8_t id,
                         const nd_bus_hal *hal, void *hal_ctx,
                         const nd_scsi_target_ops *ops, void *owner)
{
    t->bus = bus;
    t->hal = hal;
    t->hal_ctx = hal_ctx;
    t->ops = ops;
    t->owner = owner;
    t->id = id & 7u;
    t->state = ND_SCSI_T_FREE;
    t->resume = ND_SCSI_T_FREE;
    t->req_on = false;
    t->ack_wait = false;
    t->cdb_have = 0;
    t->cdb_need = 6;
    t->message_have = 0;
    t->identified = false;
    t->identify_lun = 0;
    t->buffer = NULL;
    t->length = 0;
    t->position = 0;
    t->status = ND_SCSI_GOOD;
}

static void start_data(nd_scsi_target *t, uint8_t *buffer, uint32_t length,
                       nd_scsi_target_state state)
{
    /* Dropped by a reset or an ABORT while the drive was at work: too late. */
    if (t->state != ND_SCSI_T_DRIVE)
    {
        return;
    }
    t->buffer = buffer;
    t->length = length;
    t->position = 0;
    t->state = state;
}

void nd_scsi_target_send(nd_scsi_target *t, const uint8_t *buffer, uint32_t length)
{
    /* Only read from in the DATA IN phase; one pointer serves both ways. */
    start_data(t, (uint8_t *)(uintptr_t)buffer, length, ND_SCSI_T_DATA_IN);
}

void nd_scsi_target_receive(nd_scsi_target *t, uint8_t *buffer, uint32_t length)
{
    start_data(t, buffer, length, ND_SCSI_T_DATA_OUT);
}

void nd_scsi_target_finish(nd_scsi_target *t, uint8_t status)
{
    if (t->state == ND_SCSI_T_DRIVE)
    {
        t->status = status;
        t->state = ND_SCSI_T_STATUS;
    }
}

uint8_t nd_scsi_target_lun(const nd_scsi_target *t)
{
    return t->identified ? t->identify_lun : (uint8_t)(t->cdb[1] >> 5);
}

void nd_scsi_target_bus_reset(nd_scsi_target *t)
{
    const uint32_t was = nd_hal_lock(t->hal, t->hal_ctx);
    if (t->state != ND_SCSI_T_FREE)
    {
        go_free(t);
    }
    nd_hal_unlock(t->hal, t->hal_ctx, was);
    t->ops->reset(t->owner);
}

/** The message so far has all its bytes. */
static bool message_whole(const nd_scsi_target *t)
{
    if (t->message[0] == MSG_EXTENDED)
    {
        /* Length 0 stands for 256. */
        return t->message_have >= 2u &&
               t->message_have >= 2u + (t->message[1] ? t->message[1] : 256u);
    }
    if ((t->message[0] & 0xF0u) == 0x20u)
    {
        return t->message_have >= 2u;   /* the two-byte messages of SCSI-2 */
    }
    return true;
}

/** A byte of the message phase is over. As long as ATN is on there is more: the
 *  rest of this message, or another one (IDENTIFY and then ABORT, say).
 *  @return what the drive has to do about it. */
static nd_scsi_target_event message_byte_over(nd_scsi_target *t)
{
    const bool more = (t->bus->ctrl_i & ND_SCSI_ATN) != 0;
    const uint8_t m = t->message[0];

    if (!message_whole(t))
    {
        if (!more)
        {
            t->state = t->resume;       /* cut short: as if it never came */
        }
        return ND_SCSI_EVENT_NONE;
    }
    t->message_have = 0;
    if (m & MSG_IDENTIFY)
    {
        t->identified = true;
        t->identify_lun = m & 7u;
    }
    else if (m == MSG_ABORT)
    {
        go_free(t);
        return ND_SCSI_EVENT_ABORT;
    }
    else if (m == MSG_BUS_DEVICE_RESET)
    {
        go_free(t);
        return ND_SCSI_EVENT_RESET;
    }
    /* The others (NO OPERATION, MESSAGE REJECT, INITIATOR DETECTED ERROR,
     * extended messages) change nothing here: neither of these drives
     * disconnects, renegotiates or sends a phase again. */
    if (!more)
    {
        t->state = t->resume;
    }
    return ND_SCSI_EVENT_NONE;
}

/** A byte from the initiator has been taken off the bus. */
static void byte_taken(nd_scsi_target *t, uint8_t value)
{
    switch (t->state)
    {
    case ND_SCSI_T_MSG_OUT:
        if (t->message_have < sizeof t->message)
        {
            t->message[t->message_have] = value;
        }
        t->message_have++;
        break;
    case ND_SCSI_T_COMMAND:
        if (t->cdb_have == 0)
        {
            t->cdb_need = command_length(value);
        }
        t->cdb[t->cdb_have++] = value;
        break;
    default:
        t->buffer[t->position++] = value;
        break;
    }
}

/** ACK is off again: the byte is over. What comes now? */
static nd_scsi_target_event byte_over(nd_scsi_target *t)
{
    switch (t->state)
    {
    case ND_SCSI_T_MSG_OUT:
        return message_byte_over(t);
    case ND_SCSI_T_COMMAND:
        if (t->cdb_have < t->cdb_need)
        {
            return ND_SCSI_EVENT_NONE;
        }
        t->state = ND_SCSI_T_DRIVE;
        return ND_SCSI_EVENT_COMMAND;
    case ND_SCSI_T_STATUS:
        enter(t, ND_SCSI_T_MSG_IN);
        return ND_SCSI_EVENT_NONE;
    case ND_SCSI_T_MSG_IN:
        /* COMMAND COMPLETE is over. A last message (an ABORT, say) may still
         * come; after it there is nothing left to go on with. */
        if (t->bus->ctrl_i & ND_SCSI_ATN)
        {
            enter(t, ND_SCSI_T_FREE);
        }
        else
        {
            go_free(t);
        }
        return ND_SCSI_EVENT_NONE;
    default:
        return ND_SCSI_EVENT_NONE;
    }
}

static bool step_locked(nd_scsi_target *t, nd_scsi_target_event *event)
{
    nd_scsi_bus *b = t->bus;
    const uint8_t in = b->ctrl_i;

    /* The information phases, one REQ/ACK handshake at a time. Looked at first:
     * a byte of a block comes here twice. Outside those phases neither of the
     * two flags is on. */
    if (t->req_on)
    {
        if (!(in & ND_SCSI_ACK))
        {
            return false;
        }
        if (t->state == ND_SCSI_T_DATA_IN)
        {
            b->data_t = 0;
            t->position++;
        }
        else if (phase_of(t->state) & ND_SCSI_IO)
        {
            b->data_t = 0;
        }
        else
        {
            byte_taken(t, b->data_i);
        }
        nd_scsi_target_req_off(t);
        return true;
    }
    if (t->ack_wait)
    {
        if (in & ND_SCSI_ACK)
        {
            return false;
        }
        t->ack_wait = false;
        if (t->state != ND_SCSI_T_DATA_IN && t->state != ND_SCSI_T_DATA_OUT)
        {
            *event = byte_over(t);
            return true;
        }
        /* In a data phase the next REQ comes as soon as ACK is off. */
    }

    switch (t->state)
    {
    case ND_SCSI_T_FREE:
        /* Selection: SEL and our ID, nobody's BSY, and I/O off - with I/O on
         * it is a target that reselects an initiator (SCSI-1 5.1.3, 5.1.4). */
        if ((in & ND_SCSI_SEL) && !(nd_scsi_lines(b) & (ND_SCSI_BSY | ND_SCSI_IO)) &&
            (b->data_i & (1u << t->id)))
        {
            b->ctrl_t = ND_SCSI_BSY;
            t->state = ND_SCSI_T_SELECTED;
            t->identified = false;
            t->cdb_have = 0;
            t->cdb[1] = 0;
            return true;
        }
        return false;

    case ND_SCSI_T_SELECTED:
        if (in & ND_SCSI_SEL)
        {
            return false;
        }
        enter(t, ND_SCSI_T_COMMAND);
        return true;

    case ND_SCSI_T_DRIVE:
        /* The drive is at work. An initiator that does not want to wait any
         * longer raises ATN; the message is taken now. */
        if (in & ND_SCSI_ATN)
        {
            enter(t, ND_SCSI_T_DRIVE);
            return true;
        }
        return false;

    default:
        break;
    }

    if (t->state == ND_SCSI_T_DATA_IN || t->state == ND_SCSI_T_DATA_OUT)
    {
        if (t->position >= t->length)
        {
            t->state = ND_SCSI_T_DRIVE;
            *event = ND_SCSI_EVENT_NEXT;
            return true;
        }
    }
    if ((in & ND_SCSI_ATN) && t->state != ND_SCSI_T_MSG_OUT)
    {
        enter(t, t->state);
        return true;
    }
    if (t->state == ND_SCSI_T_FREE)     /* came here from a last message */
    {
        go_free(t);
        return true;
    }

    /* The phase lines, the byte and REQ together. On the cable REQ comes 400 ns
     * after the phase; whoever looks here sees them all or none. */
    if (t->state == ND_SCSI_T_DATA_IN)
    {
        b->data_t = t->buffer[t->position];
    }
    else if (t->state == ND_SCSI_T_STATUS)
    {
        b->data_t = t->status;
    }
    else
    {
        b->data_t = MSG_COMMAND_COMPLETE;
    }
    nd_scsi_target_req_on(t, phase_of(t->state));
    return true;
}

bool nd_scsi_target_move(nd_scsi_target *t, nd_scsi_target_event *event)
{
    if (t->bus->rst)
    {
        /* RST is held: nothing moves. What a reset does to the drive comes when
         * the card tells all drives of the pulse (nd_scsi_target_bus_reset). */
        return false;
    }
    return step_locked(t, event);
}

void nd_scsi_target_tell(nd_scsi_target *t, nd_scsi_target_event event)
{
    switch (event)
    {
    case ND_SCSI_EVENT_COMMAND:
        t->ops->command(t->owner);
        break;
    case ND_SCSI_EVENT_NEXT:
        t->ops->next(t->owner);
        break;
    case ND_SCSI_EVENT_RESET:
        t->ops->reset(t->owner);
        break;
    case ND_SCSI_EVENT_ABORT:
        t->ops->abort(t->owner);
        break;
    case ND_SCSI_EVENT_NONE:
    default:
        break;
    }
}
