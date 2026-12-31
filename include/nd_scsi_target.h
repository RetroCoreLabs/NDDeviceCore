/**************************************************************************
** SCSI TARGET - the bus side of one drive                               **
**                                                                       **
** Answers selection, takes messages and the command, and runs the data, **
** status and message phases a byte at a time against the chip's lines.  **
** What the command DOES is the drive's business (disc or tape): it gets **
** its commands through nd_scsi_target_ops and answers with               **
** nd_scsi_target_send(), _receive() and _finish(), at once or later.    **
** Until it answers, the drive keeps the bus and does not ask for bytes,  **
** as a drive does that never disconnects.                               **
**                                                                       **
** Phase order: ANSI X3.131-1986 (SCSI-1), chapter 5.                    **
**                                                                       **
** Runs on the disc side only.                                           **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_SCSI_TARGET_H
#define ND_SCSI_TARGET_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_bus_hal.h"
#include "nd_scsi_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Status bytes. */
#define ND_SCSI_GOOD            0x00u
#define ND_SCSI_CHECK_CONDITION 0x02u
#define ND_SCSI_CONDITION_MET   0x04u
#define ND_SCSI_BUSY            0x08u

/** The longest command there is (group 4). */
#define ND_SCSI_CDB_MAX 16u

typedef struct nd_scsi_target nd_scsi_target;

typedef struct nd_scsi_target_ops
{
    /** A whole command is in t->cdb. Answer with send, receive or finish. */
    void (*command)(void *owner);
    /** All bytes of the last send or receive have crossed the bus. */
    void (*next)(void *owner);
    /** SCSI bus reset or BUS DEVICE RESET: forget the command, go to the
     *  state of power on. */
    void (*reset)(void *owner);
    /** The initiator gave the command up (ABORT message). */
    void (*abort)(void *owner);
} nd_scsi_target_ops;

typedef enum nd_scsi_target_state
{
    ND_SCSI_T_FREE = 0,     /**< not connected                                */
    ND_SCSI_T_SELECTED,     /**< BSY on, waits for SEL to go off              */
    ND_SCSI_T_MSG_OUT,
    ND_SCSI_T_COMMAND,
    ND_SCSI_T_DRIVE,        /**< the drive works; no REQ                      */
    ND_SCSI_T_DATA_IN,
    ND_SCSI_T_DATA_OUT,
    ND_SCSI_T_STATUS,
    ND_SCSI_T_MSG_IN
} nd_scsi_target_state;

struct nd_scsi_target
{
    nd_scsi_bus              *bus;
    const nd_bus_hal         *hal;
    void                     *hal_ctx;
    const nd_scsi_target_ops *ops;
    void                     *owner;
    uint8_t                   id;

    nd_scsi_target_state state;
    nd_scsi_target_state resume;    /**< where to go on after a message       */
    bool     req_on;                /**< REQ is on, waits for ACK             */
    bool     ack_wait;              /**< REQ is off, waits for ACK to go off  */

    uint8_t  cdb[ND_SCSI_CDB_MAX];
    uint8_t  cdb_have;
    uint8_t  cdb_need;
    uint8_t  message[2];            /**< what tells a message and its length  */
    uint16_t message_have;          /**< bytes of it so far                   */

    bool     identified;            /**< an IDENTIFY came ...                 */
    uint8_t  identify_lun;          /**< ... with this unit in it             */

    uint8_t *buffer;                /**< the running data phase               */
    uint32_t length;
    uint32_t position;

    uint8_t  status;
};

/** Power on: a drive with this SCSI ID. ops and owner are what the bus side calls
 *  when a command has come (nd_scsi_target_ops). */
void nd_scsi_target_init(nd_scsi_target *t, nd_scsi_bus *bus, uint8_t id,
                         const nd_bus_hal *hal, void *hal_ctx,
                         const nd_scsi_target_ops *ops, void *owner);

/** Data to the controller, then ops->next(). 0 bytes is allowed. */
void nd_scsi_target_send(nd_scsi_target *t, const uint8_t *buffer, uint32_t length);

/** Data from the controller into buffer, then ops->next(). */
void nd_scsi_target_receive(nd_scsi_target *t, uint8_t *buffer, uint32_t length);

/** The command is over: status, COMMAND COMPLETE, bus free. */
void nd_scsi_target_finish(nd_scsi_target *t, uint8_t status);

/** The logical unit the command is for: IDENTIFY's when there was one, else the
 *  one in the command's second byte. */
uint8_t nd_scsi_target_lun(const nd_scsi_target *t);

/** A SCSI bus reset: lets go of the bus at once, then ops->reset(). */
void nd_scsi_target_bus_reset(nd_scsi_target *t);

/** What a move leaves for the drive to do. */
typedef enum nd_scsi_target_event
{
    ND_SCSI_EVENT_NONE = 0,
    ND_SCSI_EVENT_COMMAND,
    ND_SCSI_EVENT_NEXT,
    ND_SCSI_EVENT_RESET,
    ND_SCSI_EVENT_ABORT
} nd_scsi_target_event;

/** One small move, under the caller's lock.
 *  @param event set when the drive has to do something: no further move before
 *               it was told (nd_scsi_target_tell), without the lock
 *  @return true if something changed */
bool nd_scsi_target_move(nd_scsi_target *t, nd_scsi_target_event *event);

/* The drive's half of one byte's REQ/ACK handshake, line by line. Used by
 * nd_scsi_target_move() and by the card in the middle of a block (nd_scsi.c,
 * data_bytes). */

/** ACK is on: the drive takes its REQ away and waits for ACK to go off. */
static inline void nd_scsi_target_req_off(nd_scsi_target *t)
{
    t->bus->ctrl_t &= (uint8_t)~ND_SCSI_REQ;
    t->req_on = false;
    t->ack_wait = true;
}

/** The phase lines and REQ. */
static inline void nd_scsi_target_req_on(nd_scsi_target *t, uint8_t phase)
{
    t->bus->ctrl_t = (uint8_t)(ND_SCSI_BSY | ND_SCSI_REQ | phase);
    t->req_on = true;
}

/** Bytes, but for the last, of the data phase whose REQ is on. 0: no such. */
static inline uint32_t nd_scsi_target_bytes_ahead(const nd_scsi_target *t)
{
    return ((t->state == ND_SCSI_T_DATA_IN || t->state == ND_SCSI_T_DATA_OUT) && t->req_on &&
            t->position < t->length) ? t->length - t->position - 1u : 0u;
}

/** Calls the drive's function for `event`. Not under the lock: it may take long. */
void nd_scsi_target_tell(nd_scsi_target *t, nd_scsi_target_event event);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_SCSI_TARGET_H */
