/**************************************************************************
** ND BUS HAL                                                             **
**                                                                        **
** What a device core is allowed to call OUT to. Every consumer supplies  **
** its own implementation:                                                **
**                                                                        **
**   nd-120 sim  -> simDevices/NDCoreShim.cpp   (irq via interruptBits)   **
**   NDModulE    -> src/hal/rp2350/             (irq via /BINT open-drain)**
**   unit tests  -> test/fake_hal.c             (records calls)           **
**                                                                        **
** A core NEVER learns which one it got. That is the whole point.         **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_BUS_HAL_H
#define ND_BUS_HAL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Bus services available to a device core.
 *
 * Optional members may be NULL - a core MUST check before calling. TAPE-400
 * is not a DMA device, so it is constructed with dma_read/dma_write NULL.
 */
typedef struct nd_bus_hal
{
    /**
     * Assert or release an interrupt line (level 10..13).
     *
     * OPTIONAL - may be NULL. When NULL, the consumer is polling
     * nd_device.interrupt_bits via tick() instead of being pushed to.
     * The nd-120 shim does exactly that (NDBus.cpp drives BINT10-13 from
     * DeviceManager::Tick()'s return), so it passes NULL here.
     */
    void (*irq_set)(void *ctx, uint16_t level, bool active);

    /**
     * DMA read of one word from ND memory, as bus master.
     *
     * OPTIONAL - NULL for non-DMA devices, and CURRENTLY NULL EVERYWHERE:
     * the Verilator harness has no DMA at all (the BMEM_n handler in
     * simDevices/NDBus.cpp is commented out), so FloppyDMA and SMD cannot be
     * gated through the C seam until that is written. See plan phase 4.
     *
     * @return true on success, false on bus error/timeout.
     */
    bool (*dma_read)(void *ctx, uint32_t address, uint16_t *out_value);

    /** DMA write of one word to ND memory, as bus master. OPTIONAL - see above. */
    bool (*dma_write)(void *ctx, uint32_t address, uint16_t value);

    /**
     * Free-running tick counter, for cores that need to measure elapsed time
     * (seek delays, timeouts). OPTIONAL - may be NULL.
     *
     * Units are consumer-defined and NOT wall-clock: CPU ticks in the sim,
     * whatever core 1 counts on hardware. Cores must only ever compare
     * differences, never assume a rate.
     */
    uint64_t (*ticks)(void *ctx);
} nd_bus_hal;

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_BUS_HAL_H */
