/**************************************************************************
** ND DEMO DMA DEVICE - the seam's pipe-cleaner                          **
**                                                                       **
** A synthetic ND bus device that exercises EVERY part of the seam with  **
** no real-peripheral complexity to debug at the same time: IOX register **
** read/write, DMA master read+write of a block, an interrupt on         **
** completion, and an IDENT response. It is the first core to use the    **
** non-blocking DMA path, so it is the thing that proves dma_start/       **
** dma_poll/dma_busy against ND_DMA_MASTER in the Verilator gate          **
** (make test-democore).                                                 **
**                                                                       **
** Register model (IOX, offsets from the base address):                  **
**   +0  W  address low 16   / R  status                                 **
**   +1  W  address high 8   / R  last DMA error (0 = ok)                 **
**   +2  W  word count + GO  / R  running checksum of the DMA'd data      **
**   +3  W  control          / R  words transferred so far               **
**                                                                       **
** Control word bits (write +3):                                         **
**   bit 0  interrupt enable                                             **
**   bit 1  direction: 0 = DMA READ from memory, 1 = DMA WRITE to memory **
**   bit 4  device clear                                                 **
**                                                                       **
** Status word bits (read +0):                                          **
**   bit 0  interrupt enabled                                            **
**   bit 1  busy (a transfer is running)                                **
**   bit 2  done (transfer finished; set until +2 GO or device clear)    **
**   bit 3  error (last transfer hit a bus error)                        **
**                                                                       **
** GO sequence (how the CPU drives it):                                  **
**   1. write +1 = addr low, +5 = addr high    (24-bit memory address)   **
**   2. write +7 = word count, with bit 15 = GO, to start                **
**   3. the device DMA-transfers <count> words starting at <addr>:       **
**        READ  mode: reads memory, accumulates a checksum (verify RAM)   **
**        WRITE mode: writes a known pattern (052525 ^ addr) to memory    **
**   4. on the last word it raises its interrupt (if enabled)            **
**   5. IDENT returns the ident code and drops the interrupt             **
**   6. CPU reads +2 (checksum), +4 (count), +6 (error) to check         **
**                                                                       **
** REGISTER MAP - reads on EVEN offsets, writes on ODD, because ADDRESS  **
** PARITY IS THE BUS'S DIRECTION BIT (even = read, odd = write). A       **
** read/write pair can never share an offset. Kept as a warning: the      **
** original map had "write addr low" at +0 and "write count+GO" at +2,   **
** both even, so a real ND-100 could never start this device at all.     **
**                                                                       **
**   R +0 status     W +1 addr low                                       **
**   R +2 checksum   W +3 control                                        **
**   R +4 xfered     W +5 addr high                                      **
**   R +6 error      W +7 count + GO                                     **
**                                                                       **
** Ident code 077 (octal), interrupt level 11, IOX base 0500 (octal) -   **
** an unused corner of the IOX map, chosen not to collide with TAPE-400  **
** (400), FLOPPY (1560) or SMD (1540).                                   **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_DEMO_DMA_H
#define ND_DEMO_DMA_H

#include <stdint.h>

#include "nd_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/** DMA transfer direction, from the control word's bit 1. */
typedef enum
{
    NDDEMO_DIR_READ  = 0,   /**< read memory, checksum it        */
    NDDEMO_DIR_WRITE = 1    /**< write a known pattern to memory */
} nddemo_dir;

/**
 * Instance state. Allocate it yourself; this library never allocates.
 * The DMA loop is a small state machine because the seam is non-blocking.
 */
typedef struct nd_demo_dma
{
    nd_device base;         /**< must be first */

    /* Programmed by the CPU via IOX writes. */
    bool     int_enabled;   /**< control bit 0 */
    nddemo_dir dir;         /**< control bit 1 */
    uint32_t addr;          /**< 24-bit start address (+0 low, +1 high)    */
    uint16_t count;         /**< words to transfer (+2, GO in bit 15)      */

    /* Live transfer state. */
    bool     busy;          /**< a transfer is running   */
    bool     done;          /**< finished; sticky until next GO / clear    */
    bool     error;         /**< last transfer hit a bus error             */
    bool     dma_inflight;  /**< a dma_start was issued, awaiting dma_poll  */
    uint16_t index;         /**< words transferred so far                  */
    uint32_t checksum;      /**< running checksum of the transferred data  */
} nd_demo_dma;

/**
 * Initialise a demo DMA core.
 *
 * @param d    instance to initialise (not allocated by this call)
 * @param hal  bus services - dma_start/dma_poll/dma_busy are REQUIRED here
 *             (this is the DMA demo); irq_set may be NULL (poll via tick()).
 * @param ctx  passed back to every hal call
 * @return true on success, false if hal or its dma_* members are NULL.
 */
bool nd_demo_dma_init(nd_demo_dma *d, const nd_bus_hal *hal, void *ctx);

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_demo_dma_device(nd_demo_dma *d)
{
    return &d->base;
}

/** The write-mode pattern this device stamps into memory at a given address. */
static inline uint16_t nd_demo_dma_pattern(uint32_t address)
{
    /* Same shape as runSim's dmat_pattern (052525 ^ a ^ a<<7), so a test can
     * predict exactly what the device writes and verify RAM directly. */
    return (uint16_t)(052525u ^ address ^ (address << 7));
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_DEMO_DMA_H */
