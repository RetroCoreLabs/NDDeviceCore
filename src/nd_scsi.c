/**************************************************************************
** ND SCSI CONTROLLER - see nd_scsi.h                                    **
**                                                                       **
** Two sides. read(), write(), ident() and reset() come on the bus side, **
** with the lock held by the caller, and touch registers only. tick()    **
** is the disc side: it steps the chip, the drives and the DMA, and      **
** takes the lock for each small move. No drive code ever runs inside a  **
** register access.                                                      **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_scsi.h"

#include <stddef.h>

#define MAR_MASK 0x00FFFFFFu

/* How much is done under one lock: the bus side of the card waits for as long,
 * and an ND-100 bus cycle is 8 us. Longest wait measured on LOKI at 150 MHz,
 * reading a disc: 1 move and 6 bytes 3.9 us, 1 and 8 4.7 us, 2 moves and 4 to
 * 8 bytes 5.0 to 5.4 us. */

/** Moves of chip and drives: commands, status, and the first and last byte of a
 *  block. */
#ifndef MOVES_PER_TURN                   /* the test sets its own */
#define MOVES_PER_TURN 1u
#endif
/** Bytes in the middle of a block (data_bytes). 183 KB/s on LOKI, against 82
 *  when each byte was two moves. */
#ifndef BYTES_PER_TURN
#define BYTES_PER_TURN 6u
#endif
/** Turns in one tick(), before other controllers get theirs. LOKI gives disc
 *  work 600 us of every millisecond: a tick has to fit in that several times. */
#ifndef TURNS_PER_TICK
#define TURNS_PER_TICK 32u
#endif
/** The clock is only for waits of tenths of milliseconds and more: not read every time. */
#define TURNS_PER_CLOCK 16u

/* RetroCore's header and nd100x; the PROMs that hold them on the card (3207:22,
 * 11F and 10F) have not been read out. */
static const uint32_t BASE[ND_SCSI_THUMBWHEELS] = {0144300u, 0144400u, 0144500u, 0144600u};
static const uint16_t IDENT[ND_SCSI_THUMBWHEELS] = {0140440u, 0140441u, 0140442u, 0140443u};
#define SCSI_LEVEL 11u

static nd_scsi *self_of(nd_device *d)
{
    return (nd_scsi *)(void *)d;
}

/* ---- status and interrupt ----------------------------------------------- */

/**
 * The "busy" flip-flop (3207:23, 14C) is set by a control word with activate,
 * and cleared by SCSI RST, a DMA error, a clear, or the chip's interrupt. The
 * card interrupts as long as it is enabled and not busy (2A pin 4).
 *
 * The chip's interrupt goes through a gate with an output of a PAL that has not
 * been read. Taken here as "the DMA is finished": without that the program would
 * be told before the last word is in memory.
 */
static void update(nd_scsi *s)
{
    bool wanted;

    if (s->bus.rst || (nd_ncr5386_int(&s->chip) && !s->chip.hold_end))
    {
        s->busy = false;
    }
    wanted = s->int_enabled && !s->busy;
    if (wanted != (((s->base.interrupt_bits >> SCSI_LEVEL) & 1u) != 0u))
    {
        nd_device_set_interrupt(&s->base, wanted);
    }
}

static uint16_t status_word(const nd_scsi *s)
{
    const uint8_t lines = nd_scsi_lines(&s->bus);
    uint16_t v = 0;

    v |= s->int_enabled ? ND_SCSI_STAT_INT_ENABLED : 0u;
    v |= s->busy ? ND_SCSI_STAT_BUSY : ND_SCSI_STAT_READY;
    v |= s->dma_error ? (ND_SCSI_STAT_ERROR | ND_SCSI_STAT_DMA_ERROR) : 0u;
    /* Reads 1 while this card holds RST. The flip-flop behind it remembers a
     * reset by ANOTHER controller on the cable; after our own a capacitor (C30)
     * holds it clear until RST is long gone. */
    v |= s->bus.rst ? ND_SCSI_STAT_BUS_RESET : 0u;
    v |= nd_ncr5386_dreq(&s->chip) ? ND_SCSI_STAT_DREQ : 0u;
    v |= nd_ncr5386_int(&s->chip) ? ND_SCSI_STAT_NCR_INT : 0u;
    v |= (lines & ND_SCSI_BSY) ? ND_SCSI_STAT_BSY : 0u;
    v |= (lines & ND_SCSI_REQ) ? ND_SCSI_STAT_REQ : 0u;
    v |= (lines & ND_SCSI_ACK) ? ND_SCSI_STAT_ACK : 0u;
    return v;
}

/* ---- bus side ------------------------------------------------------------ */

/** Forget the words on their way, in both directions. */
static void drop_dma(nd_scsi *s)
{
    s->words_have = 0;
    s->words_at = 0;
    s->low_byte = false;
    s->chip.hold_end = false;
    if (s->dma_runs)
    {
        s->dma_drop = true;
    }
}

/** Master clear and control word bit 4 (SMC, 3207:23). */
static void clear_card(nd_scsi *s)
{
    s->mar = 0;
    s->int_enabled = false;
    s->busy = false;
    s->dma_error = false;
    drop_dma(s);
    s->test_word.called_off = true;
    nd_ncr5386_reset(&s->chip);
}

static void test_word_done(void *requester, nd_dma_single *w, bool error)
{
    nd_scsi *s = (nd_scsi *)requester;

    if (w->called_off)
    {
        return;
    }
    if (error)
    {
        s->dma_error = true;
        s->busy = false;
    }
    else if (!w->is_write)
    {
        s->data = w->data;
    }
}

/**
 * Test mode: each read of the low address register gives the address and then
 * does one memory cycle there, from or into the data register, if DMA is on.
 *
 * SINTRAN needs it in normal work. When a transfer INTO memory ends on an odd
 * byte, that byte sits in the high half of the data register; the driver writes
 * control word 150 (test, DMA, to memory) and reads the address register to
 * "force last byte to memory". Here as on the card (3207:24, latches 15E/16E and
 * 13F/17E) the DMA puts its bytes together in the data register itself, so the
 * right byte is there.
 */
static uint16_t test_mode_read(nd_scsi *s)
{
    const uint16_t low = (uint16_t)s->mar;

    if (s->control & ND_SCSI_CTRL_DMA)
    {
        nd_dma_single *w = &s->test_word;

        if (w->pending)
        {
            /* The last cycle has not had the bus yet. On the card the processor
             * could not have got here. The address stays, so nothing is lost
             * unseen. */
            return low;
        }
        w->mem_addr = s->mar;
        w->is_write = (s->control & ND_SCSI_CTRL_TO_MEMORY) != 0;
        w->data = s->data;
        w->requester = s;
        w->on_done = test_word_done;
        if (!nd_dma_single_word(s->dma, w))
        {
            return low;
        }
    }
    s->mar = (s->mar + 1u) & MAR_MASK;
    return low;
}

/**
 * The control word. DMA goes by its bits 5 and 6 and the chip's request alone: the
 * two PALs that make the memory requests (3207:23, 14B and 15F) do not get the
 * busy flip-flop. SINTRAN's order fits that: control word with the direction,
 * address, count, the chip's command - and from there on the words may move - and
 * the same control word with "activate" last. That one must not disturb them.
 */
static void write_control(nd_scsi *s, uint16_t v)
{
    const uint16_t path = ND_SCSI_CTRL_DMA | ND_SCSI_CTRL_TO_MEMORY;
    const bool activate = (v & ND_SCSI_CTRL_ACTIVATE) != 0;

    if (v & ND_SCSI_CTRL_CLEAR)
    {
        clear_card(s);
    }
    if ((v ^ s->control) & path)
    {
        drop_dma(s);
    }
    s->control = v;
    s->int_enabled = (v & ND_SCSI_CTRL_INT_ENABLE) != 0;
    s->busy = activate;
    s->dma_error = false;       /* by every control word (drawing 350007 sheet 23: SLOCW~ to 2B) */
    nd_scsi_bus_set_rst(&s->bus, (v & ND_SCSI_CTRL_BUS_RESET) != 0);
}

static uint16_t scsi_read(nd_device *self, uint32_t address)
{
    nd_scsi *s = self_of(self);
    const uint32_t reg = nd_device_register(self, address);
    uint16_t v = 0;

    if (reg >= 040u)
    {
        v = nd_ncr5386_read(&s->chip, (uint8_t)((reg - 040u) >> 1));
        /* The interrupt register read, or the data register emptied: both let
         * the chip go on. */
        s->more = true;
        return v;
    }
    switch (reg)
    {
    case 0:
        v = (s->control & ND_SCSI_CTRL_TEST) ? test_mode_read(s) : (uint16_t)s->mar;
        break;
    case 2:
        v = s->data;
        break;
    case 4:
        v = status_word(s);
        break;
    case 6:
        v = (uint16_t)(s->mar >> 16);
        break;
    default:
        /* 10 and 12 are a second word counter of the later cards. It has no
         * effect a program has been seen to use. */
        break;
    }
    return v;
}

static void scsi_write(nd_device *self, uint32_t address, uint16_t value)
{
    nd_scsi *s = self_of(self);
    const uint32_t reg = nd_device_register(self, address);

    if (reg == 040u + 2u * ND_NCR_COMMAND + 1u && !(s->control & ND_SCSI_CTRL_TO_MEMORY))
    {
        /* Words read ahead for the last command are not for this one: a drive may
         * have ended it early. (Words into memory are all there by now: the chip's
         * interrupt was held for them.) */
        drop_dma(s);
    }
    if (reg >= 040u)
    {
        nd_ncr5386_write(&s->chip, (uint8_t)((reg - 040u) >> 1), (uint8_t)value);
    }
    else
    {
        switch (reg)
        {
        case 1:
            s->mar = (s->mar & 0xFF0000u) | value;
            break;
        case 3:
            s->data = value;
            break;
        case 5:
            write_control(s, value);
            break;
        case 7:
            s->mar = (s->mar & 0x00FFFFu) | ((uint32_t)(value & 0xFFu) << 16);
            break;
        default:
            break;
        }
    }
    /* The diagnostic command, and an interrupt that was there already when the
     * program activates, end right here. */
    update(s);
    s->more = true;
}

/** The IDENT cycle also takes the enable away (3207:23, 2A pin 10). */
static uint16_t scsi_ident(nd_device *self, uint16_t level)
{
    nd_scsi *s = self_of(self);

    if (level != SCSI_LEVEL || !(self->interrupt_bits & (1u << SCSI_LEVEL)))
    {
        return 0;
    }
    s->int_enabled = false;
    update(s);
    return self->ident_code;
}

static void scsi_reset(nd_device *self)
{
    nd_scsi *s = self_of(self);
    const uint32_t was = nd_hal_lock(self->hal, self->ctx);

    clear_card(s);
    s->control = 0;
    s->data = 0;
    nd_scsi_bus_set_rst(&s->bus, false);
    update(s);
    s->more = true;
    nd_hal_unlock(self->hal, self->ctx, was);
}

/* ---- disc side ----------------------------------------------------------- */

static void dma_done(void *requester, nd_dma_request *req)
{
    nd_scsi *s = (nd_scsi *)requester;
    const uint32_t was = nd_hal_lock(s->base.hal, s->base.ctx);

    s->dma_runs = false;
    s->more = true;
    if (s->dma_drop)
    {
        s->dma_drop = false;            /* cleared meanwhile: nothing of it counts */
    }
    else if (req->error)
    {
        /* DMAERR makes the card ready, so the program is told, and stops the
         * transfer: the address register is at the word that failed. */
        if (req->dir == ND_DMA_TO_MEMORY)
        {
            s->mar = (s->mar + req->words_moved) & MAR_MASK;
        }
        s->words_have = 0;
        s->words_at = 0;
        s->dma_error = true;
        s->busy = false;
        s->chip.hold_end = false;
        update(s);
    }
    else if (req->dir == ND_DMA_TO_MEMORY)
    {
        s->mar = (s->mar + req->word_count) & MAR_MASK;
        s->words_have = 0;
        s->chip.hold_end = false;
    }
    else
    {
        s->words_have = req->word_count;
        s->words_at = 0;
    }
    nd_hal_unlock(s->base.hal, s->base.ctx, was);
}

static void start_dma(nd_scsi *s, nd_dma_dir dir, uint32_t count)
{
    nd_dma_request *r = &s->dma_request;

    r->dir = dir;
    r->mem_addr = s->mar;
    r->buffer = s->words;
    r->word_count = count;
    r->requester = s;
    r->on_complete = dma_done;
    s->dma_runs = nd_dma_submit_guarded(s->dma, r, NULL, NULL, &s->dma_drop);
}

/** The card takes a byte from the chip: the first of a word is the high one. */
static void card_takes(nd_scsi *s)
{
    const uint8_t byte = s->chip.data;

    s->chip.data_full = false;
    if (!s->low_byte)
    {
        s->data = (uint16_t)((s->data & 0x00FFu) | ((uint32_t)byte << 8));
        s->low_byte = true;
    }
    else
    {
        s->data = (uint16_t)((s->data & 0xFF00u) | byte);
        s->low_byte = false;
        s->words[s->words_have++] = s->data;
        s->chip.hold_end = true;
    }
}

/** The card gives the chip its next byte. */
static void card_gives(nd_scsi *s)
{
    if (!s->low_byte)
    {
        s->data = s->words[s->words_at];
        s->mar = (s->mar + 1u) & MAR_MASK;
        s->low_byte = true;
        s->chip.data = (uint8_t)(s->data >> 8);
    }
    else
    {
        s->words_at++;
        s->low_byte = false;
        s->chip.data = (uint8_t)s->data;
    }
    s->chip.data_full = true;
}

/**
 * Moves one byte between chip and card, or starts the memory side. Under the
 * lock. @return true if something changed
 */
static bool pump(nd_scsi *s)
{
    nd_ncr5386 *c = &s->chip;
    const bool to_memory = (s->control & ND_SCSI_CTRL_TO_MEMORY) != 0;
    bool wants;

    if (s->dma_runs || s->dma_error)
    {
        return false;
    }
    /* DREQ to memory is a full data register, from memory an empty one: that is
     * quick to see, and rules out every other call. */
    wants = (s->control & ND_SCSI_CTRL_DMA) && c->data_full == to_memory && nd_ncr5386_dreq(c) &&
            nd_ncr5386_dreq_in(c) == to_memory;

    if (to_memory)
    {
        if (wants && s->words_have < ND_SCSI_DMA_WORDS)
        {
            card_takes(s);
            return true;
        }
        /* The buffer is full, or no more will come: the chip wants to tell the
         * program, or has stopped. */
        if (s->words_have == ND_SCSI_DMA_WORDS ||
            (s->words_have > 0 && (c->end_waits || c->state != ND_NCR_TRANSFER)))
        {
            start_dma(s, ND_DMA_TO_MEMORY, s->words_have);
            return true;
        }
        return false;
    }

    if (!wants)
    {
        return false;
    }
    if (s->words_at < s->words_have)
    {
        card_gives(s);
        return true;
    }
    /* No further than the transfer goes: what lies behind may not be memory. */
    {
        const uint32_t left = (nd_ncr5386_dma_left(c) + 1u) / 2u;
        s->words_have = 0;
        s->words_at = 0;
        start_dma(s, ND_DMA_FROM_MEMORY, left < ND_SCSI_DMA_WORDS ? left : ND_SCSI_DMA_WORDS);
    }
    return true;
}

/**
 * Bytes in the middle of a block, under the lock. move() finds out twice for
 * every byte what comes next, and that took LOKI longer than the SD card. Here
 * it is known: neither side changes phase, stops, or runs out before the last
 * of these bytes, and nobody else can touch a line while the lock is held. The
 * lines go through the same four changes for each byte, with the same work
 * between them and in the same order as in move(). The first and the last byte
 * of anything are move()'s.
 * @return true if any byte was moved
 */
static bool data_bytes(nd_scsi *s)
{
    nd_ncr5386 *c = &s->chip;
    nd_scsi_target *t = s->active;
    const bool in = (c->phase & ND_SCSI_IO) != 0;
    uint32_t n = nd_ncr5386_bytes_ahead(c);
    uint32_t room;

    if (n == 0 || !t || s->dma_runs || s->dma_error || !(s->control & ND_SCSI_CTRL_DMA) ||
        ((s->control & ND_SCSI_CTRL_TO_MEMORY) != 0) != in)
    {
        return false;
    }
    room = nd_scsi_target_bytes_ahead(t);
    n = room < n ? room : n;
    /* In: not the byte that fills the buffer. Out: as many as are there. */
    room = in ? 2u * (ND_SCSI_DMA_WORDS - s->words_have) : 2u * (s->words_have - s->words_at);
    room -= (s->low_byte && room > 0) ? 1u : 0u;
    room -= (in && room > 0) ? 1u : 0u;
    n = room < n ? room : n;
    n = BYTES_PER_TURN < n ? BYTES_PER_TURN : n;
    if (n == 0)
    {
        return false;
    }

    for (room = n; room > 0; room--)
    {
        if (in)
        {
            nd_ncr5386_latch(c);
            c->count--;
            nd_ncr5386_ack_on(c);
            card_takes(s);
            s->bus.data_t = 0;
            t->position++;
            nd_scsi_target_req_off(t);
            nd_ncr5386_ack_off(c);
            t->ack_wait = false;
            s->bus.data_t = t->buffer[t->position];
            nd_scsi_target_req_on(t, ND_SCSI_DATA_IN);
        }
        else
        {
            nd_ncr5386_put(c);
            c->data_full = false;
            c->count--;
            nd_ncr5386_ack_on(c);
            card_gives(s);
            t->buffer[t->position++] = s->bus.data_i;
            nd_scsi_target_req_off(t);
            nd_ncr5386_ack_off(c);
            t->ack_wait = false;
            nd_scsi_target_req_on(t, ND_SCSI_DATA_OUT);
        }
    }
    return true;
}

static void bus_reset(nd_scsi *s)
{
    uint32_t i;

    for (i = 0; i < ND_SCSI_DRIVES; i++)
    {
        if (s->drives[i])
        {
            nd_scsi_target_bus_reset(s->drives[i]);
        }
    }
}

/** One move of the chip, the card's data path and the drives, under the lock.
 *  The drive that has the bus is the only one that can do anything; without one
 *  any of them may be the one that is selected.
 *  @param event what the drive s->active has to do now */
static bool move(nd_scsi *s, uint64_t now, nd_scsi_target_event *event)
{
    bool changed = nd_ncr5386_step(&s->chip, now);
    uint32_t i;

    changed |= pump(s);
    if (s->active && s->active->state != ND_SCSI_T_FREE)
    {
        return changed | nd_scsi_target_move(s->active, event);
    }
    s->active = NULL;
    for (i = 0; i < ND_SCSI_DRIVES && !s->active; i++)
    {
        if (s->drives[i])
        {
            changed |= nd_scsi_target_move(s->drives[i], event);
            if (s->drives[i]->state != ND_SCSI_T_FREE)
            {
                s->active = s->drives[i];
            }
        }
    }
    return changed;
}

static uint16_t scsi_tick(nd_device *self)
{
    nd_scsi *s = self_of(self);
    bool changed = true;
    uint64_t now = 0;
    uint32_t n;
    uint32_t was;
    uint16_t interrupts = 0;

    s->calls++;
    was = nd_hal_lock(self->hal, self->ctx);
    s->more = false;
    nd_hal_unlock(self->hal, self->ctx, was);

    for (n = 0; n < TURNS_PER_TICK && changed; n++)
    {
        nd_scsi_target_event event = ND_SCSI_EVENT_NONE;
        nd_scsi_target *t;
        uint32_t m;
        bool reset;

        if (n % TURNS_PER_CLOCK == 0)
        {
            now = nd_hal_now(self->hal, self->ctx, &s->calls);
        }
        was = nd_hal_lock(self->hal, self->ctx);
        reset = s->bus.rst_seen;
        s->bus.rst_seen = false;
        t = NULL;
        changed = !reset && data_bytes(s);
        for (m = changed ? MOVES_PER_TURN : 0; m < MOVES_PER_TURN && !reset &&
             event == ND_SCSI_EVENT_NONE; m++)
        {
            if (!move(s, now, &event))
            {
                break;
            }
            changed = true;
            t = s->active;
            /* A block's bytes begin here: the next turn starts with them. */
            if (event == ND_SCSI_EVENT_NONE && nd_ncr5386_bytes_ahead(&s->chip) > 0)
            {
                break;
            }
        }
        update(s);
        interrupts = self->interrupt_bits;
        nd_hal_unlock(self->hal, self->ctx, was);
        if (reset)
        {
            bus_reset(s);
            changed = true;
        }
        if (event != ND_SCSI_EVENT_NONE && t)
        {
            nd_scsi_target_tell(t, event);
        }
    }
    if (changed)
    {
        was = nd_hal_lock(self->hal, self->ctx);
        s->more = true;                 /* the budget ended, not the work */
        nd_hal_unlock(self->hal, self->ctx, was);
    }
    return interrupts;
}

ND_UNLOCKED_LOOK bool nd_scsi_has_work(const nd_scsi *s)
{
    return s->more;
}

/* ---- start --------------------------------------------------------------- */

static const nd_device_vt SCSI_VT = {scsi_reset, scsi_tick, scsi_read, scsi_write, scsi_ident};

uint32_t nd_scsi_base(unsigned thumbwheel)
{
    return thumbwheel < ND_SCSI_THUMBWHEELS ? BASE[thumbwheel] : 0u;
}

bool nd_scsi_init(nd_scsi *s, unsigned thumbwheel, const nd_bus_hal *hal, void *ctx,
                  nd_dma_engine *dma)
{
    uint32_t i;

    if (thumbwheel >= ND_SCSI_THUMBWHEELS || !dma)
    {
        return false;
    }
    s->base.vt = &SCSI_VT;
    s->base.hal = hal;
    s->base.ctx = ctx;
    s->base.start_address = BASE[thumbwheel];
    s->base.end_address = BASE[thumbwheel] + ND_SCSI_REGISTERS - 1u;
    s->base.ident_code = IDENT[thumbwheel];
    s->base.int_level = SCSI_LEVEL;
    s->base.interrupt_bits = 0;
    s->dma = dma;
    s->bus.ctrl_i = 0;
    s->bus.data_i = 0;
    s->bus.ctrl_t = 0;
    s->bus.data_t = 0;
    s->bus.rst = false;
    s->bus.rst_seen = false;
    for (i = 0; i < ND_SCSI_DRIVES; i++)
    {
        s->drives[i] = NULL;
    }
    s->active = NULL;
    s->dma_runs = false;
    s->dma_drop = false;
    s->dma_request._queued = false;
    s->test_word.pending = false;
    s->calls = 0;
    nd_ncr5386_init(&s->chip, &s->bus, ND_SCSI_OWN_ID);
    scsi_reset(&s->base);
    return true;
}

bool nd_scsi_connect(nd_scsi *s, nd_scsi_target *drive)
{
    if (drive->id >= ND_SCSI_DRIVES || s->drives[drive->id])
    {
        return false;
    }
    s->drives[drive->id] = drive;
    return true;
}
