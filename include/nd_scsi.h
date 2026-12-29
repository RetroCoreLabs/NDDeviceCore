/**************************************************************************
** ND SCSI CONTROLLER (ND-3201, 3204, 3207) - the SCSI half              **
**                                                                       **
** The ND-100 side: a status and a control word, a 24-bit memory address **
** register, a 16-bit data register, and the registers of the NCR 5386   **
** protocol chip straight through. Everything SCSI is done by the        **
** program with that chip; the card moves the data bytes to and from     **
** memory, and interrupts on level 11.                                   **
**                                                                       **
** Sources, in this order:                                               **
**   - the drawing of card 3207 (sheets 19-24), as read in the           **
**     ND-Schematics repository. Written "3207:<sheet>" below.           **
**   - SINTRAN's driver, IP-P2-SCSI-DRIV.NPL                             **
**   - nd100x and RetroCore (same author)                                **
**                                                                       **
** IOX, offset octal; even = read, odd = write:                          **
**   0/1  memory address, bits 0-15       4  status                     **
**   2/3  data register                    5  control                    **
**   6/7  memory address, bits 16-23      40-75  NCR 5386, two each      **
**                                                                       **
** Not here: the floppy half of the card, and the Z80 with its autoload. **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_SCSI_H
#define ND_SCSI_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_device.h"
#include "nd_dma.h"
#include "nd_ncr5386.h"
#include "nd_scsi_bus.h"
#include "nd_scsi_target.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Status word (3207:21, chips 12B and 13B). */
#define ND_SCSI_STAT_INT_ENABLED 0x0001u
#define ND_SCSI_STAT_BUSY        0x0004u    /**< the opposite of READY        */
#define ND_SCSI_STAT_READY       0x0008u
#define ND_SCSI_STAT_ERROR       0x0010u    /**< DMA error                    */
#define ND_SCSI_STAT_BUS_RESET   0x0020u
#define ND_SCSI_STAT_DISABLED    0x0040u    /**< the switch on the card is off */
#define ND_SCSI_STAT_DREQ        0x0100u
#define ND_SCSI_STAT_NCR_INT     0x0200u
#define ND_SCSI_STAT_DACK        0x0400u
#define ND_SCSI_STAT_DMA_ERROR   0x0800u    /**< the same line as bit 4       */
#define ND_SCSI_STAT_BSY         0x1000u
#define ND_SCSI_STAT_REQ         0x2000u
#define ND_SCSI_STAT_ACK         0x4000u

/** Control word (3207:23, chips 14C and 15A). */
#define ND_SCSI_CTRL_INT_ENABLE  0x0001u
#define ND_SCSI_CTRL_ACTIVATE    0x0004u
#define ND_SCSI_CTRL_TEST        0x0008u
#define ND_SCSI_CTRL_CLEAR       0x0010u
#define ND_SCSI_CTRL_DMA         0x0020u
#define ND_SCSI_CTRL_TO_MEMORY   0x0040u
#define ND_SCSI_CTRL_BUS_RESET   0x0400u

#define ND_SCSI_REGISTERS   64u
#define ND_SCSI_THUMBWHEELS 4u
#define ND_SCSI_OWN_ID      7u      /**< the card on the SCSI bus             */
#define ND_SCSI_DRIVES      7u      /**< drives have ID 0-6                   */

/** Words between chip and memory. Half a disc block; the word a program can
 *  see is only the data register. */
#define ND_SCSI_DMA_WORDS 512u

typedef struct nd_scsi
{
    nd_device        base;          /**< must stay first                      */
    nd_dma_engine   *dma;

    nd_scsi_bus      bus;
    nd_ncr5386       chip;
    nd_scsi_target  *drives[ND_SCSI_DRIVES];    /**< NULL: nothing there      */
    nd_scsi_target  *active;                    /**< the one that has the bus */

    uint32_t mar;                   /**< word address, 24 bits                */
    uint16_t data;                  /**< the data register                    */
    uint16_t control;
    bool     int_enabled;
    bool     busy;                  /**< a program's activate, until the end  */
    bool     dma_error;
    bool     low_byte;              /**< the next DMA byte is a word's second */

    /* Words from the chip that are not in memory yet, or words from memory
     * the chip has not had yet. */
    uint16_t words[ND_SCSI_DMA_WORDS];
    uint32_t words_have;
    uint32_t words_at;              /**< to the drive: the next one           */
    nd_dma_request dma_request;
    bool          dma_runs;
    volatile bool dma_drop;         /**< the running request is called off    */

    nd_dma_single test_word;        /**< the memory cycle of test mode        */

    bool     more;                  /**< tick() has something to do           */
    uint64_t calls;                 /**< clock for a HAL without one          */
} nd_scsi;

/**
 * Power on, with no drive.
 * @param thumbwheel 0-3: IOX 0144300, 0144400, 0144500 or 0144600
 * @return false if the thumbwheel is out of range or dma is NULL
 */
bool nd_scsi_init(nd_scsi *s, unsigned thumbwheel, const nd_bus_hal *hal, void *ctx,
                  nd_dma_engine *dma);

/** Connects a drive; its ID is the target's. Before the ND-100 runs.
 *  @return false if the ID is taken, or the card's own. */
bool nd_scsi_connect(nd_scsi *s, nd_scsi_target *drive);

/** tick() would get something done now, whatever the time is. */
bool nd_scsi_has_work(const nd_scsi *s);

/** The first IOX address for a thumbwheel, 0 when there is no such setting. */
uint32_t nd_scsi_base(unsigned thumbwheel);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_SCSI_H */
