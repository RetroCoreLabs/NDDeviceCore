/**************************************************************************
** TANDBERG TDC 3600 - the SCSI streamer behind ND's SCSI card           **
**                                                                       **
** Blocks of 512 bytes and filemarks on a cartridge (nd_tape.h). ND's    **
** test program SCSI-TV knows the drive by "TANDBERG" " TDC 3600".       **
**                                                                       **
** Source: Tandberg Data, TDC 3620/3640/3660 Streaming Tape Cartridge    **
** Drive Reference Manual, chapter 9 and appendices A and B. "9.3.x" in  **
** nd_scsi_tape.c is a section of it.                                    **
**                                                                       **
** ASSUMPTIONS, not proved:                                              **
**   - ND's 125 MB streamer is the TDC 3640 with the 64 KB buffer.       **
**     INQUIRY gives the same name for the whole series                  **
**   - a filemark has a block address of its own (the manual writes it   **
**     as a block, chapter 6, but does not say how it counts)            **
**   - REQUEST SENSE as the first command after a reset returns UNIT     **
**     ATTENTION and takes it away                                       **
** The INQUIRY answer's revision and date are not known: blanks.         **
**                                                                       **
** Not there: COPY and linked commands. Both are refused.                **
**                                                                       **
** Runs on the disc side only, as nd_scsi_disc.                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_SCSI_TAPE_H
#define ND_SCSI_TAPE_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_scsi_target.h"
#include "nd_tape.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ND_SCSI_TAPE_BLOCK_BYTES  512u
/** The drive's own data buffer, for READ BUFFER and WRITE BUFFER. */
#define ND_SCSI_TAPE_BUFFER_BYTES 65536u

#define ND_SCSI_TAPE_SENSE_BYTES  25u
#define ND_SCSI_TAPE_VENDOR_BYTES 12u

/** What the drive does when the running data phase or motion is over. */
typedef enum nd_scsi_tape_work
{
    ND_SCSI_TAPE_IDLE = 0,
    ND_SCSI_TAPE_REPLY,         /**< a short answer; then GOOD                */
    ND_SCSI_TAPE_READ,          /**< a block from the tape                    */
    ND_SCSI_TAPE_READ_SEND,     /**< ... goes to the controller               */
    ND_SCSI_TAPE_APPEND,        /**< may a write start here?                  */
    ND_SCSI_TAPE_WRITE_TAKE,    /**< a block from the controller              */
    ND_SCSI_TAPE_WRITE,         /**< ... goes to the tape                     */
    ND_SCSI_TAPE_MARKS,
    ND_SCSI_TAPE_VERIFY,        /**< a block from the tape                    */
    ND_SCSI_TAPE_VERIFY_TAKE,   /**< ... and the one to compare it with       */
    ND_SCSI_TAPE_SPACE,
    ND_SCSI_TAPE_SEEK,
    ND_SCSI_TAPE_ERASE,
    ND_SCSI_TAPE_MODE_LIST,
    ND_SCSI_TAPE_BUFFER_OUT,
    ND_SCSI_TAPE_BUFFER_IN,
    ND_SCSI_TAPE_FINISH         /**< all on the medium, then the status       */
} nd_scsi_tape_work;

/** For the sense block's counters (9.3.14.2). */
typedef enum nd_scsi_tape_mode
{
    ND_SCSI_TAPE_POSITIONS = 0,
    ND_SCSI_TAPE_READS,
    ND_SCSI_TAPE_WRITES
} nd_scsi_tape_mode;

/** What MODE SELECT sets (9.3.5). */
typedef struct nd_scsi_tape_parameters
{
    uint8_t density;
    bool    buffered;
    uint8_t vendor[ND_SCSI_TAPE_VENDOR_BYTES];
} nd_scsi_tape_parameters;

typedef struct nd_scsi_tape
{
    nd_scsi_target target;
    nd_tape        tape;
    uint8_t       *buffer;              /**< ND_SCSI_TAPE_BUFFER_BYTES         */

    bool     cartridge;                 /**< one is in the drive               */
    bool     loaded;
    bool     swapped;                   /**< told from outside; under the lock */
    bool     unit_attention;            /**< after power on, reset, cartridge  */

    nd_scsi_tape_work work;
    bool     dropped;                   /**< the motion's command was given up */
    bool     command_waits;             /**< came while a dropped one runs     */
    uint8_t  status;                    /**< for ND_SCSI_TAPE_FINISH           */

    uint32_t blocks;                    /**< the command asked for             */
    uint32_t blocks_done;
    uint32_t rest;                      /**< bytes of the buffer still to go   */

    nd_scsi_tape_mode mode;
    uint32_t block_counter;
    uint16_t filemark_counter;
    bool     written;                   /**< since the last rewind             */
    bool     write_error;
    bool     warned;                    /**< the end was announced             */

    nd_scsi_tape_parameters now;
    nd_scsi_tape_parameters saved;

    uint8_t  sense[ND_SCSI_TAPE_SENSE_BYTES];
    uint8_t  list[64];                  /**< short answers, parameter lists    */
    uint8_t  block[ND_SCSI_TAPE_BLOCK_BYTES];
    uint8_t  other[ND_SCSI_TAPE_BLOCK_BYTES];  /**< the one to compare with    */
} nd_scsi_tape;

/**
 * Power on.
 * @param unit   the tape image's number in the storage
 * @param buffer ND_SCSI_TAPE_BUFFER_BYTES of the consumer's memory (slow memory
 *               will do: only the disc side touches it)
 * @return false if storage or buffer is NULL
 */
bool nd_scsi_tape_init(nd_scsi_tape *d, nd_scsi_bus *bus, uint8_t id,
                       const nd_bus_hal *hal, void *hal_ctx,
                       nd_storage_queue *storage, uint8_t unit, uint8_t *buffer);

/** Another cartridge is in, or none: the next command sees it. From any task. */
void nd_scsi_tape_swapped(nd_scsi_tape *d);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_SCSI_TAPE_H */
