/**************************************************************************
** TAPE - a cartridge held in a SIMH .tap image                          **
**                                                                       **
** The image is the whole tape, from its start to its physical end:      **
**   - a block is its length (32 bits, low byte first), the data, one    **
**     more byte if the length is odd, and the length again, so that a   **
**     tape can be read backwards                                        **
**   - a length word 00000000 is a filemark                              **
**   - FFFFFFFF is the end of the recorded data, FFFFFFFE an erased gap  **
**   - the top four bits of a length say what kind of block it is: 0 a   **
**     good one, 8 one with an error in it, the others private           **
** (SIMH Magtape Representation and Handling, R. Supnik.) A file full of **
** FF bytes is therefore a blank tape, and its size is the tape's length.**
**                                                                       **
** The medium behind the storage queue may take milliseconds for each    **
** 1024 bytes, and a tape is searched by reading it. So a motion here is **
** started, goes on each time a piece has arrived, and ends in a call to **
** the drive. Nothing ever waits.                                        **
**                                                                       **
** After each write comes FFFFFFFF: on a streamer the recorded data ends **
** where the last write ended, whatever an older recording left behind   **
** it.                                                                   **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_TAPE_H
#define ND_TAPE_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_storage.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ND_TAPE_PIECE_BYTES 1024u   /**< what one storage request moves       */

typedef enum nd_tape_result
{
    ND_TAPE_OK = 0,
    ND_TAPE_FILEMARK,       /**< ended at a filemark; the tape is past it, in
                                 the direction it moved                       */
    ND_TAPE_END_OF_DATA,
    ND_TAPE_END_OF_TAPE,    /**< the physical end; nothing was written        */
    ND_TAPE_START_OF_TAPE,
    ND_TAPE_ERROR           /**< the medium failed, or it is not a tape image */
} nd_tape_result;

typedef enum nd_tape_motion
{
    ND_TAPE_IDLE = 0,
    ND_TAPE_READ,           /**< one block of `count` bytes into buffer       */
    ND_TAPE_WRITE,          /**< one block of `count` bytes (even)            */
    ND_TAPE_WRITE_MARKS,    /**< `count` filemarks                            */
    ND_TAPE_LOOK,           /**< END_OF_DATA or OK; the tape does not move    */
    ND_TAPE_SPACE_BLOCKS,   /**< forward over `count` blocks                  */
    ND_TAPE_SPACE_MARKS,    /**< forward over `count` filemarks               */
    ND_TAPE_SPACE_ROW,      /**< ... that follow each other with no block     */
    ND_TAPE_SPACE_END,      /**< to the end of the recorded data              */
    ND_TAPE_BACK_BLOCKS,
    ND_TAPE_BACK_MARKS,
    ND_TAPE_SEEK,           /**< to where `count` records lie behind          */
    ND_TAPE_ERASE,          /**< from the start of the tape                   */
    ND_TAPE_FLUSH           /**< what is written is on the medium             */
} nd_tape_motion;

typedef struct nd_tape
{
    nd_storage_queue  *storage;
    uint8_t            unit;
    void             (*on_done)(void *owner, nd_tape_result result);
    void              *owner;

    uint64_t           size;            /**< the tape's length in bytes       */
    uint64_t           at;              /**< where it stands                  */
    uint32_t           record;          /**< blocks and filemarks behind it   */
    bool               read_only;

    nd_tape_motion     motion;
    bool               stop;            /**< end a search as soon as possible */
    uint8_t            step;            /**< of a read or write               */
    uint8_t           *buffer;
    uint32_t           count;
    uint32_t           done;            /**< blocks or marks passed           */
    uint32_t           length;          /**< of the block being read          */
    bool               bad;             /**< it is one with an error in it    */

    uint32_t           moved;           /**< bytes of the piece that runs     */
    uint8_t            word[4];

    uint8_t            piece[ND_TAPE_PIECE_BYTES];
    uint32_t           piece_no;
    bool               piece_valid;
    bool               piece_changed;   /**< not on the medium yet            */
    bool               medium_failed;

    nd_storage_request request;
    bool               request_runs;
} nd_tape;

/** Power on, with no cartridge. on_done() is called at the end of each motion. */
void nd_tape_init(nd_tape *t, nd_storage_queue *storage, uint8_t unit,
                  void (*on_done)(void *owner, nd_tape_result result), void *owner);

/** What is in the drive now. @return false = no cartridge */
bool nd_tape_media(const nd_tape *t, uint64_t *size, bool *read_only);

/** A cartridge was put in: it stands at its start. Only while idle. */
void nd_tape_load(nd_tape *t, uint64_t size, bool read_only);

/** Back to the start, or on to the physical end. Only while idle. */
void nd_tape_rewind(nd_tape *t, bool to_the_end);

/**
 * Starts a motion; on_done() comes when it is over, maybe before this returns.
 * Only while idle. t->done then says how many blocks or marks were passed.
 */
void nd_tape_start(nd_tape *t, nd_tape_motion motion, uint32_t count, uint8_t *buffer);

/** The drive no longer wants what runs. A search ends at the next record; a
 *  write is finished. on_done() still comes. */
void nd_tape_stop(nd_tape *t);

/** No motion runs: a new one may be started. */
static inline bool nd_tape_idle(const nd_tape *t)
{
    return t->motion == ND_TAPE_IDLE;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_TAPE_H */
