/**************************************************************************
** ND DEMO DMA DEVICE - the seam's pipe-cleaner                          **
**                                                                       **
** See nd_demo_dma.h for the register model and GO sequence. This is the **
** first core to drive the non-blocking DMA seam, so its tick() is a     **
** state machine: it issues one dma_start, waits for dma_poll to ack,    **
** advances, and repeats until the whole block is done. It NEVER blocks - **
** every call returns promptly, exactly as the sim eval and the core-1   **
** bus loop both require.                                                **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_demo_dma.h"

/* IOX register offsets from the base address.
 *
 * ADDRESS PARITY IS THE BUS'S DIRECTION BIT - this is not a style choice.
 * On the ND-100 bus an IOX to an EVEN address is a READ and an ODD address is
 * a WRITE. So a register can only ever be one or the other, and read/write
 * pairs must live at DIFFERENT offsets. Every real device obeys this; compare
 * nd_floppy_dma.c (R +0/+2/+4, W +3/+5/+7) and TAPE-400 (R 400/402,
 * W 401/403).
 *
 * FIXED 20-JUL-2026. The original map put "W: addr low" at offset 0 and
 * "W: count + GO" at offset 2 - both EVEN, i.e. addresses a real CPU can only
 * ever READ. A real ND-100 could therefore never load the address nor set the
 * GO bit, making this core impossible to start from an actual IOX sequence.
 * It went unnoticed because the virtual bus harness injects a decoded
 * "iox write <addr>" directly and never consults parity; no gate had ever
 * driven this core from the CPU. */
enum
{
    /* READ - even offsets */
    REG_R_STATUS   = 0, /* R: status bits                       */
    REG_R_CHECKSUM = 2, /* R: running checksum (low 16)         */
    REG_R_XFERED   = 4, /* R: words transferred so far          */
    REG_R_ERROR    = 6, /* R: last error                        */

    /* WRITE - odd offsets */
    REG_W_ADDR_LO  = 1, /* W: memory address bits 15..0         */
    REG_W_CONTROL  = 3, /* W: control word                      */
    REG_W_ADDR_HI  = 5, /* W: memory address bits 23..16        */
    REG_W_COUNT_GO = 7  /* W: word count, bit 15 = GO           */
};

/* Control word bits (write +3). */
enum
{
    CTL_INT_ENABLE   = 0,
    CTL_DIRECTION    = 1,   /* 0 = read memory, 1 = write memory */
    CTL_DEVICE_CLEAR = 4
};

/* Status word bits (read +0). */
enum
{
    ST_INT_ENABLED = 0,
    ST_BUSY        = 1,
    ST_DONE        = 2,
    ST_ERROR       = 3
};

/* GO bit in the count word (write +2). */
#define COUNT_GO_BIT   15

static inline bool bit_set(uint16_t value, unsigned bit)
{
    return (value & (uint16_t)(1u << bit)) != 0u;
}

/** Re-evaluate the interrupt line: pending = int_enabled AND done. */
static void demo_update_interrupt(nd_demo_dma *d)
{
    /* Same "pending is a function of state, re-evaluated on every change"
     * rule the other cores follow, so it matches the RTL and survives the
     * gate. */
    nd_device_set_interrupt(&d->base, d->int_enabled && d->done);
}

static void demo_reset(nd_device *dev)
{
    nd_demo_dma *d = (nd_demo_dma *)dev;

    d->int_enabled  = false;
    d->dir          = NDDEMO_DIR_READ;
    d->addr         = 0;
    d->count        = 0;
    d->busy         = false;
    d->done         = false;
    d->error        = false;
    d->dma_inflight = false;
    d->index        = 0;
    d->checksum     = 0;

    nd_device_clear_interrupt(dev, dev->int_level);
}

/*
 * The state machine. Called every tick; drives at most one DMA word per
 * completed transfer and returns immediately otherwise.
 */
static uint16_t demo_tick(nd_device *dev)
{
    nd_demo_dma *d = (nd_demo_dma *)dev;
    const nd_bus_hal *hal = dev->hal;

    if (d->busy)
    {
        if (!d->dma_inflight)
        {
            /* Start the next word. On write, stamp the predictable pattern;
             * on read, wdata is ignored by the master. */
            uint32_t a = d->addr + d->index;
            bool is_write = (d->dir == NDDEMO_DIR_WRITE);
            uint16_t wdata = is_write ? nd_demo_dma_pattern(a) : 0;

            if (hal->dma_start(dev->ctx, a, is_write, wdata))
                d->dma_inflight = true;
            /* if not accepted (master busy with someone else), retry next tick */
        }
        else
        {
            uint16_t rdata = 0;
            bool err = false;

            if (hal->dma_poll(dev->ctx, &rdata, &err))
            {
                /* This word finished. */
                d->dma_inflight = false;

                if (err)
                {
                    d->error = true;
                    d->busy  = false;
                    d->done  = true;
                    demo_update_interrupt(d);
                }
                else
                {
                    if (d->dir == NDDEMO_DIR_READ)
                    {
                        /* Fold the read word into the checksum so a test can
                         * verify the device actually saw the memory contents. */
                        d->checksum = (d->checksum + rdata) & 0xFFFFFFFFu;
                        d->checksum ^= ((uint32_t)rdata << 8);
                    }

                    d->index++;
                    if (d->index >= d->count)
                    {
                        /* Whole block done. */
                        d->busy = false;
                        d->done = true;
                        demo_update_interrupt(d);
                    }
                }
            }
            /* not acked yet -> just return, poll again next tick */
        }
    }

    return nd_look_16(&dev->interrupt_bits);
}

static uint16_t demo_read(nd_device *dev, uint32_t address)
{
    nd_demo_dma *d = (nd_demo_dma *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_R_STATUS:
    {
        uint16_t s = 0;
        if (d->int_enabled) s |= (uint16_t)(1u << ST_INT_ENABLED);
        if (d->busy)        s |= (uint16_t)(1u << ST_BUSY);
        if (d->done)        s |= (uint16_t)(1u << ST_DONE);
        if (d->error)       s |= (uint16_t)(1u << ST_ERROR);
        return s;
    }

    case REG_R_ERROR:
        return d->error ? 1u : 0u;

    case REG_R_CHECKSUM:
        /* Report the low 16 bits of the checksum. */
        return (uint16_t)(d->checksum & 0xFFFFu);

    case REG_R_XFERED:
        return d->index;

    default:
        return 0;
    }
}

static void demo_write(nd_device *dev, uint32_t address, uint16_t value)
{
    nd_demo_dma *d = (nd_demo_dma *)dev;

    switch (nd_device_register(dev, address))
    {
    case REG_W_ADDR_LO:
        /* Address low 16 bits. */
        d->addr = (d->addr & 0x00FF0000u) | value;
        break;

    case REG_W_ADDR_HI:
        /* Address high 8 bits (bits 16..23). */
        d->addr = (d->addr & 0x0000FFFFu) | (((uint32_t)(value & 0x00FFu)) << 16);
        break;

    case REG_W_COUNT_GO:
        /* Count + optional GO. Starting a transfer clears the previous
         * result and kicks the state machine; tick() does the work. */
        d->count = (uint16_t)(value & 0x7FFFu);
        if (bit_set(value, COUNT_GO_BIT) && d->count > 0 && !d->busy)
        {
            d->index        = 0;
            d->checksum     = 0;
            d->error        = false;
            d->done         = false;
            d->dma_inflight = false;
            d->busy         = true;
            demo_update_interrupt(d);   /* done just went false */
        }
        break;

    case REG_W_CONTROL:
        d->int_enabled = bit_set(value, CTL_INT_ENABLE);
        d->dir = bit_set(value, CTL_DIRECTION) ? NDDEMO_DIR_WRITE : NDDEMO_DIR_READ;

        if (bit_set(value, CTL_DEVICE_CLEAR))
            demo_reset(dev);
        else
            demo_update_interrupt(d);
        break;

    default:
        break;
    }
}

static uint16_t demo_ident(nd_device *dev, uint16_t level)
{
    nd_demo_dma *d = (nd_demo_dma *)dev;

    if ((dev->interrupt_bits & (uint16_t)(1u << level)) == 0u)
        return 0;

    /* Answered: drop the interrupt. The 'done' flag stays set so the CPU can
     * still read the checksum/count after IDENT (like the tape keeps its
     * data buffer). Clearing int_enabled is what releases the line. */
    d->int_enabled = false;
    nd_device_clear_interrupt(dev, level);
    return dev->ident_code;
}

static const nd_device_vt DEMO_VT = {
    demo_reset,
    demo_tick,
    demo_read,
    demo_write,
    demo_ident
};

bool nd_demo_dma_init(nd_demo_dma *d, const nd_bus_hal *hal, void *ctx)
{
    if (d == NULL || hal == NULL)
        return false;

    /* This is the DMA demo - the DMA path is mandatory, unlike TAPE-400. */
    if (hal->dma_start == NULL || hal->dma_poll == NULL || hal->dma_busy == NULL)
        return false;

    d->base.vt  = &DEMO_VT;
    d->base.hal = hal;
    d->base.ctx = ctx;
    d->base.interrupt_bits = 0;

    d->base.ident_code    = 077;    /* octal */
    d->base.int_level     = 11;
    d->base.start_address = 0500;   /* octal */
    /* EIGHT addresses, not four: read/write pairs must sit at different
     * offsets because address parity IS the direction bit (see the register
     * enum). Widened 20-JUL-2026 together with the map fix - with 0500-0503
     * the write registers at +5 and +7 would not even be decoded. */
    d->base.end_address   = 0507;   /* octal - eight registers */

    demo_reset(&d->base);
    return true;
}
