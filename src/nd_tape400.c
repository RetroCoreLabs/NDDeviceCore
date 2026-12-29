/**************************************************************************
** ND-100 PAPERTAPE READER, DEVICE 400 (octal)                            **
**                                                                        **
**   IOX 400  read data      returns the character buffer, clears RFT     **
**   IOX 401  write data     (papertape WRITER only - ignored)            **
**   IOX 402  read status    bit0 = interrupt enabled                     **
**                           bit2 = read active                           **
**                           bit3 = ready for transfer (RFT)              **
**   IOX 403  write control  bit0 = interrupt enable                      **
**                           bit2 = activate (fetch next byte)            **
**                           bit3 = ready for transfer preset             **
**                           bit4 = device clear                          **
**                                                                        **
** Ident code 02 (octal), interrupt level 12.                             **
** Interrupt pending = interruptEnabled AND readyForTransfer.             **
** IDENT on level 12 with a pending interrupt returns the ident code and  **
** clears the interrupt-enable bit (which drops pending).                 **
**                                                                        **
** Ported from class PaperTape (simDevices/NDDevices.cpp:32-202), which   **
** ND_TAPE_400.v was in turn written to match. Byte fetch is synchronous  **
** on activate - the same "instant fetch" the C++ model does. The RTL     **
** instead raises RFT when its async byte_valid arrives; ND_TAPE_400.v's  **
** own header notes that difference and that the polling loader tolerates **
** it by design (it polls status bit 3).                                  **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_tape400.h"

/* Register offsets from the device's base address. Mirrors
 * PaperTape::Registers (NDDevices.h). */
enum
{
    REG_READ_DATA     = 0, /* 400: read data register (8 bit)      */
    REG_WRITE_DATA    = 1, /* 401: write data buffer (writer only) */
    REG_READ_STATUS   = 2, /* 402: read status register            */
    REG_WRITE_CONTROL = 3  /* 403: write control word              */
};

/* Control/status word bit positions. Identical layout in both references:
 * ND_TAPE_400.v:67  s_status = {12'd0, s_rft, s_read_active, 1'b0, s_int_enabled} */
enum
{
    BIT_INT_ENABLE   = 0,
    BIT_READ_ACTIVE  = 2,
    BIT_RFT          = 3,
    BIT_DEVICE_CLEAR = 4
};

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/** Assemble the status register exactly as ND_TAPE_400.v:67 does. */
static uint16_t tape400_status(const nd_tape400 *t)
{
    uint16_t s = 0;

    if (t->int_enabled)
        s |= (uint16_t)(1u << BIT_INT_ENABLE);
    if (t->read_active)
        s |= (uint16_t)(1u << BIT_READ_ACTIVE);
    if (t->rft)
        s |= (uint16_t)(1u << BIT_RFT);

    return s;
}

/**
 * Interrupt pending = int_enabled AND rft.
 *
 * Both references re-evaluate this after every state change rather than
 * edge-triggering it (the C++ model calls SetInterruptStatus() twice inside
 * one control write; the RTL wires it combinationally as `s_pending`).
 * Keep that - the loader depends on the level being a function of state.
 */
static void tape400_update_interrupt(nd_tape400 *t)
{
    nd_device_set_interrupt(&t->base, t->int_enabled && t->rft);
}

static void tape400_reset(nd_device *dev)
{
    nd_tape400 *t = (nd_tape400 *)dev;

    /* PaperTape::Reset() rewinds the tape and nothing else - it deliberately
     * leaves the register state alone. */
    if (t->storage.rewind != NULL)
        t->storage.rewind(t->storage.ctx);
}

static uint16_t tape400_tick(nd_device *dev)
{
    /* PaperTape::Tick() calls TickIODelay() then returns interruptBits.
     * TAPE-400 queues no delayed I/O, so the tick is pure bookkeeping. */
    return nd_look_16(&dev->interrupt_bits);
}

static uint16_t tape400_read(nd_device *dev, uint32_t address)
{
    nd_tape400 *t = (nd_tape400 *)dev;
    uint16_t data = 0;

    switch (nd_device_register(dev, address))
    {
    case REG_READ_DATA:
        /* Reading the data register consumes the byte: RFT drops. */
        t->rft = false;
        data = t->char_buffer;

        /* The C++ model does NOT re-evaluate the interrupt here, and neither
         * does the RTL need to (its s_pending is combinational, so it falls
         * on its own). We must, because our interrupt_bits is a latch. */
        tape400_update_interrupt(t);
        break;

    case REG_READ_STATUS:
        data = tape400_status(t);
        break;

    default:
        /* 401 and anything else read back as 0, per the C++ model's default
         * arm and the RTL's OR-bus (drive 0 when not addressed). */
        break;
    }

    return data;
}

static void tape400_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_tape400 *t = (nd_tape400 *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_WRITE_DATA:
        /* Papertape WRITER only - the reader ignores it. */
        break;

    case REG_WRITE_CONTROL:
        t->int_enabled = bit_set(value, BIT_INT_ENABLE);
        t->read_active = bit_set(value, BIT_READ_ACTIVE);
        t->rft         = bit_set(value, BIT_RFT);

        if (bit_set(value, BIT_DEVICE_CLEAR))
        {
            /* Device clear wins over activate: both references check it
             * first, so the byte fetch below is skipped (C++ clears
             * readActive, so its `if (readActive)` is false; the RTL uses an
             * explicit else-if). */
            t->read_active = false;
            t->rft         = false;
            t->char_buffer = 0;

            /* DIVERGENCE, resolved in favour of the RTL: ND_TAPE_400.v:122
             * pulses source_rewind on device clear. The C++ model only has a
             * comment saying it should ("spool papertape back to start") and
             * never does it. Both pass `make test-tape`, so the loader cannot
             * be issuing device clear once reading is under way - but the RTL
             * is the hardware truth, so follow it. */
            if (t->storage.rewind != NULL)
                t->storage.rewind(t->storage.ctx);
        }

        /* First evaluation: matters when device clear just dropped RFT. */
        tape400_update_interrupt(t);

        if (t->read_active)
        {
            int byte;

            t->rft = false;

            byte = (t->storage.get_byte != NULL)
                       ? t->storage.get_byte(t->storage.ctx)
                       : -1;

            if (byte >= 0)
            {
                t->char_buffer = (uint8_t)byte;
                t->rft         = true;
            }
            /* else: end of tape. char_buffer holds its previous value and RFT
             * stays low, so the loader's status poll simply never completes.
             *
             * NEITHER reference actually reaches this branch: both mask the
             * fetch (`getc(f) & 0377` at NDDevices.cpp:165, `w & 0xFF` in
             * process_verilog_tape), which turns EOF's -1 into 0377 and makes
             * their EOF handling dead code - the C++ model would hand the CPU
             * an endless stream of 0377 bytes. nd_storage reports EOF honestly
             * (see nd_storage.h) and we handle it. This cannot affect
             * `make test-tape-core`: INSTRUCTION-B.BPUN is fully consumed
             * before EOF, which is exactly why the bug survived. */

            /* Unconditional, per the C++ model. The RTL leaves read_active set
             * until byte_valid arrives, so on EOF only, the RTL would keep it
             * high where we drop it. Unreachable in the references (see above)
             * and untested by the gate. */
            t->read_active = false;
        }

        /* Second evaluation, after the fetch settled RFT. */
        tape400_update_interrupt(t);
        break;

    default:
        /* 400 and 402 are read-only; writes are ignored. */
        break;
    }
}

static uint16_t tape400_ident(nd_device *dev, uint16_t level)
{
    nd_tape400 *t = (nd_tape400 *)dev;

    /* Answer only with a pending interrupt on the queried level; otherwise
     * return 0 so the daisy chain passes on to the next card. */
    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
        return 0;

    /* Both references clear the ENABLE bit, not RFT: the data is still in the
     * buffer and the CPU is about to come and read it. Dropping enable is what
     * releases the interrupt line. */
    t->int_enabled = false;
    nd_device_clear_interrupt(dev, level);

    return dev->ident_code;
}

static const nd_device_vt TAPE400_VT = {
    tape400_reset,
    tape400_tick,
    tape400_read,
    tape400_write,
    tape400_ident
};

bool nd_tape400_init(nd_tape400 *t,
                     uint8_t thumbwheel,
                     const nd_bus_hal *hal,
                     void *ctx,
                     const nd_storage *storage)
{
    if (t == NULL || storage == NULL || storage->get_byte == NULL)
        return false;

    t->base.vt  = &TAPE400_VT;
    t->base.hal = hal;
    t->base.ctx = ctx;
    t->base.interrupt_bits = 0;
    t->base.int_level = 12;

    /* Thumbwheel decode, verbatim from PaperTape::PaperTape(). The C++ version
     * throws on an invalid value; we return false - this code runs on a
     * bare-metal core-1 bus loop where throwing or aborting is not an option. */
    switch (thumbwheel)
    {
    case 0:
        t->base.ident_code    = 002; /* octal */
        t->base.start_address = 0400;
        t->base.end_address   = 0403;
        break;

    case 1:
        t->base.ident_code    = 022; /* octal */
        t->base.start_address = 0404;
        t->base.end_address   = 0407;
        break;

    default:
        return false;
    }

    t->storage     = *storage;
    t->int_enabled = false;
    t->read_active = false;
    t->rft         = false;
    t->char_buffer = 0;

    return true;
}
