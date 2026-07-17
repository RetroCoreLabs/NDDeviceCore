/**************************************************************************
** ND-100 PAPERTAPE READER, DEVICE 400 (octal)                            **
**                                                                        **
** Portable core. Behavioural references, both of which this must match:  **
**   nd-120/Verilog/simDevices/NDDevices.cpp   class PaperTape   (C++)    **
**   nd-120/Verilog/ND-BUS-DEVICES/TAPE-400/circuit/ND_TAPE_400.v (RTL)   **
**                                                                        **
** Proven by `make test-tape-core` in nd-120: SINTRAN INSTRUCTION-B must   **
** boot through this core and produce RAM checks byte-identical to the     **
** ND_TAPE_400.v run.                                                      **
**                                                                        **
** Ronny Hansen                                                            **
***************************************************************************/

#ifndef ND_TAPE400_H
#define ND_TAPE400_H

#include <stdint.h>

#include "nd_device.h"
#include "nd_storage.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Instance state. Allocate it yourself (static on the MCU, member in the sim
 * shim) - this library never allocates.
 */
typedef struct nd_tape400
{
    nd_device base;         /**< must be first                              */
    nd_storage storage;     /**< byte source: file in sim, SD-FAT on HW     */

    /* Register state. Bit positions per ND_TAPE_400.v lines 61-67. */
    bool    int_enabled;    /**< status/control bit 0                       */
    bool    read_active;    /**< status/control bit 2                       */
    bool    rft;            /**< status/control bit 3, ready for transfer   */
    uint8_t char_buffer;    /**< byte last read from the tape               */
} nd_tape400;

/**
 * Initialise a TAPE-400 core.
 *
 * @param t         instance to initialise (not allocated by this call)
 * @param thumbwheel 0 -> IOX 400-403, ident 02, level 12
 *                   1 -> IOX 404-407, ident 22, level 12
 *                   Any other value is rejected.
 * @param hal       bus services; irq_set/dma_* may be NULL (TAPE-400 has no DMA)
 * @param ctx       passed back to every hal call
 * @param storage   byte source; get_byte is required, rewind may be NULL
 *
 * @return true on success, false if thumbwheel is invalid or storage has no
 *         get_byte. The C++ original throws here; this library never throws
 *         and never aborts - it must be safe on a bare-metal core-1 loop.
 */
bool nd_tape400_init(nd_tape400 *t,
                     uint8_t thumbwheel,
                     const nd_bus_hal *hal,
                     void *ctx,
                     const nd_storage *storage);

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_tape400_device(nd_tape400 *t)
{
    return &t->base;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_TAPE400_H */
