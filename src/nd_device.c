/**************************************************************************
** ND DEVICE - shared helpers                                             **
**                                                                        **
** Direct port of the interrupt bookkeeping from the C++ base class        **
** NDDevice (nd-120/Verilog/simDevices/NDDevices.h), which ND_TAPE_400.v   **
** was written to match. Behaviour is preserved exactly, including the     **
** level guard.                                                            **
**                                                                        **
** Ronny Hansen                                                            **
***************************************************************************/

#include "nd_device.h"

/* The ND bus has interrupt levels 10..13 only. The C++ base class silently
 * ignores anything outside that range rather than erroring, and the Verilog
 * encodes the same four levels in its int_pending[3:0] vector. Keep it. */
static inline bool nd_level_valid(uint16_t level)
{
    return (level >= 10u) && (level <= 13u);
}

void nd_device_raise_interrupt(nd_device *d, uint16_t level)
{
    if (!nd_level_valid(level))
        return;

    d->interrupt_bits |= (uint16_t)(1u << level);

    /* Push to the consumer only if it asked to be pushed to. The nd-120 shim
     * passes irq_set == NULL and polls interrupt_bits via tick() instead. */
    if (d->hal != NULL && d->hal->irq_set != NULL)
        d->hal->irq_set(d->ctx, level, true);
}

void nd_device_clear_interrupt(nd_device *d, uint16_t level)
{
    if (!nd_level_valid(level))
        return;

    d->interrupt_bits &= (uint16_t)~(1u << level);

    if (d->hal != NULL && d->hal->irq_set != NULL)
        d->hal->irq_set(d->ctx, level, false);
}

void nd_device_set_interrupt_level(nd_device *d, bool active, uint16_t level)
{
    if (active)
        nd_device_raise_interrupt(d, level);
    else
        nd_device_clear_interrupt(d, level);
}

void nd_device_set_interrupt(nd_device *d, bool active)
{
    nd_device_set_interrupt_level(d, active, d->int_level);
}
