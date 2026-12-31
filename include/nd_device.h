/**************************************************************************
** ND DEVICE CONTRACT                                                     **
**                                                                        **
** The interface every portable ND bus device core implements. This is a  **
** plain C99 vtable, deliberately mirroring the proven C++ NDDevice       **
** shape in nd-120/Verilog/simDevices/NDDevices.h - same five entry       **
** points, same semantics, no C++ ABI.                                    **
**                                                                        **
** THE RULE THAT MAKES THIS LIBRARY WORK:                                 **
**   Nothing under NDDeviceCore/ may include pico-sdk, FreeRTOS,          **
**   Verilator or stdio. A core sees only these headers. That is the      **
**   only reason the identical .c compiles into BOTH the ND-120           **
**   Verilator simulation and the RP2350 firmware - which in turn is      **
**   what lets `make test-tape-core` prove the firmware's logic against   **
**   the real CPU RTL before it ever touches an ND-100 backplane.         **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_DEVICE_H
#define ND_DEVICE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>   /* NULL only - NOT stdio; see the rule above */

#include "nd_bus_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct nd_device nd_device;

/**
 * Device entry points. Called from the bus side: the Verilator harness shim
 * in sim, the bare-metal core-1 bus loop on the RP2350.
 *
 * These must never block and never allocate.
 */
typedef struct nd_device_vt
{
    /** Master clear. Return the device to power-on state. */
    void (*reset)(nd_device *self);

    /**
     * Called once per CPU tick.
     * @return bitmask of asserted interrupt levels (bit N = level N).
     *         Matches NDDevice::Tick()'s interruptBits return.
     */
    uint16_t (*tick)(nd_device *self);

    /** IOX read of an absolute bus address this device claims. */
    uint16_t (*read)(nd_device *self, uint32_t address);

    /** IOX write to an absolute bus address this device claims. */
    void (*write)(nd_device *self, uint32_t address, uint16_t value);

    /**
     * IDENT on the given interrupt level.
     * @return this device's ident code if it has a pending interrupt on
     *         that level, otherwise 0 (= not mine, pass the daisy chain on).
     */
    uint16_t (*ident)(nd_device *self, uint16_t level);
} nd_device_vt;

/**
 * A device instance. Concrete cores embed this as their first member and
 * keep their own state in ctx.
 */
struct nd_device
{
    const nd_device_vt *vt;   /**< entry points                              */
    const nd_bus_hal   *hal;  /**< what this core may call OUT to            */
    void               *ctx;  /**< HAL context, passed back to every hal call */

    uint32_t start_address;   /**< first IOX address claimed, inclusive      */
    uint32_t end_address;     /**< last IOX address claimed, inclusive       */

    uint16_t ident_code;      /**< returned by ident() when we answer        */
    uint16_t int_level;       /**< 10..13                                    */

    uint16_t interrupt_bits;  /**< bit N set = level N asserted              */
};

/**
 * True if address falls in [start_address, end_address].
 * Mirrors NDDevice::IsInAddress().
 */
static inline bool nd_device_claims(const nd_device *d, uint32_t address)
{
    return (address >= d->start_address) && (address <= d->end_address);
}

/**
 * Address offset relative to start_address - i.e. the register index.
 * Mirrors NDDevice::RegisterAddress().
 */
static inline uint32_t nd_device_register(const nd_device *d, uint32_t address)
{
    return address - d->start_address;
}

/* --- Interrupt helpers -------------------------------------------------- *
 * Mirror NDDevice::GenerateInterrupt / ClearInterrupt / SetInterruptStatus.
 * The level guard (10..13) is deliberate and copied from the C++ base class:
 * only those four levels exist on the ND bus, and silently ignoring anything
 * else is the established behaviour the Verilog was matched against.        */

/** Turn an interrupt level (10..13) on. Tells the consumer through irq_set, if there is one. */
void nd_device_raise_interrupt(nd_device *d, uint16_t level);
/** Turn an interrupt level (10..13) off. */
void nd_device_clear_interrupt(nd_device *d, uint16_t level);

/** active ? raise : clear, on the device's own level. */
void nd_device_set_interrupt(nd_device *d, bool active);

/** active ? raise : clear, on an explicit level. */
void nd_device_set_interrupt_level(nd_device *d, bool active, uint16_t level);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_DEVICE_H */
