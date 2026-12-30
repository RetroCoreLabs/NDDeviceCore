/**************************************************************************
** MICROPOLIS 1375 (ND) - the SCSI hard disc behind ND's SCSI card       **
**                                                                       **
** 898 cylinders, 8 heads, 18 sectors of 1024 bytes: 129312 blocks. The  **
** image is the blocks after each other, block 0 first.                  **
**                                                                       **
** Sources:                                                              **
**   - Micropolis 1370 Series product description, 101689 rev D: the     **
**     command list (table 2-4) and the mode pages (Appendix B)          **
**   - SCSI-2, X3T9.2/86-109, for the commands' formats                  **
**   - nd100x (same author), whose disc SINTRAN mounts and ND's own test **
**     programs SCSI-TV and DISK-MM accept: the reply layouts            **
**                                                                       **
** Runs on the disc side only. A block is read or written with a request **
** to the storage queue; while it runs the drive simply does not ask for **
** bytes.                                                                **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_SCSI_DISC_H
#define ND_SCSI_DISC_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_scsi_target.h"
#include "nd_storage.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ND_SCSI_DISC_CYLINDERS   898u
#define ND_SCSI_DISC_HEADS       8u
#define ND_SCSI_DISC_SECTORS     18u
#define ND_SCSI_DISC_BLOCK_BYTES 1024u
#define ND_SCSI_DISC_BLOCKS \
    (ND_SCSI_DISC_CYLINDERS * ND_SCSI_DISC_HEADS * ND_SCSI_DISC_SECTORS)

/** The drive's own data buffer, for READ BUFFER and WRITE BUFFER. */
#define ND_SCSI_DISC_BUFFER_BYTES 16384u

#define ND_SCSI_SENSE_BYTES     18u
#define ND_SCSI_DISC_PAGES      4u      /**< mode pages 1 to 4               */
#define ND_SCSI_DISC_PAGE_BYTES 24u

/** What the drive does when the running data phase or block is over. */
typedef enum nd_scsi_disc_work
{
    ND_SCSI_DISC_IDLE = 0,
    ND_SCSI_DISC_REPLY,         /**< a short answer; then GOOD                */
    ND_SCSI_DISC_READ,          /**< a block has been sent                    */
    ND_SCSI_DISC_WRITE,         /**< a block has come                         */
    ND_SCSI_DISC_VERIFY,        /**< a block is read, and goes nowhere        */
    ND_SCSI_DISC_COMPARE,       /**< a block has come; the disc's is next     */
    ND_SCSI_DISC_BUFFER_OUT,    /**< READ BUFFER: header sent, now the data   */
    ND_SCSI_DISC_BUFFER_IN,     /**< WRITE BUFFER: header came, now the data  */
    ND_SCSI_DISC_MODE_LIST,     /**< the MODE SELECT list has come            */
    ND_SCSI_DISC_REASSIGN_HEAD, /**< REASSIGN BLOCKS: how many blocks         */
    ND_SCSI_DISC_REASSIGN_LIST, /**< and their numbers                        */
    ND_SCSI_DISC_FORMAT         /**< the defect list header has come          */
} nd_scsi_disc_work;

typedef struct nd_scsi_disc
{
    nd_scsi_target     target;
    nd_storage_queue  *storage;
    uint8_t            unit;            /**< unit number in the storage        */
    uint8_t           *buffer;          /**< ND_SCSI_DISC_BUFFER_BYTES         */

    nd_scsi_disc_work  work;
    uint32_t           lba;
    uint32_t           blocks_left;
    uint32_t           rest;            /**< bytes of the buffer still to go   */

    nd_storage_request request;
    bool               request_runs;
    bool               request_dropped; /**< its command was given up          */
    bool               command_waits;   /**< came while a dropped one runs     */

    uint8_t            sense[ND_SCSI_SENSE_BYTES];
    uint8_t            mode_now[ND_SCSI_DISC_PAGES][ND_SCSI_DISC_PAGE_BYTES];
    uint8_t            mode_saved[ND_SCSI_DISC_PAGES][ND_SCSI_DISC_PAGE_BYTES];
    uint8_t            list[256];       /**< short answers and parameter lists */
    uint8_t            sector[ND_SCSI_DISC_BLOCK_BYTES];
} nd_scsi_disc;

/**
 * Power on.
 * @param buffer ND_SCSI_DISC_BUFFER_BYTES of the consumer's memory (slow memory
 *               will do: only the disc side touches it)
 * @return false if storage or buffer is NULL
 */
bool nd_scsi_disc_init(nd_scsi_disc *d, nd_scsi_bus *bus, uint8_t id,
                       const nd_bus_hal *hal, void *hal_ctx,
                       nd_storage_queue *storage, uint8_t unit, uint8_t *buffer);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_SCSI_DISC_H */
