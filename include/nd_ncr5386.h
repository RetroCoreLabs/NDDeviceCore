/**************************************************************************
** NCR 5386 - the SCSI protocol controller chip on the ND SCSI card      **
**                                                                       **
** Written from NCR's own documents:                                     **
**   - "NCR 5385E SCSI Protocol Controller Data Sheet", May 1985 (DS)    **
**   - "NCR 5385E/5386 SCSI Protocol Controller User's Guide", May 1985  **
**   - "NCR SCSI Engineering Notebook", Rev 2, October 1985: what the    **
**     5386 has that the 5385E has not                                   **
**                                                                       **
** Initiator only. The ND card is always the one that selects, so the    **
** target commands (Send, Receive) are never valid, and the chip answers **
** them with Invalid Command, as DS 5.3 says it does in that state.      **
**                                                                       **
** Two callers. The register functions run on the bus side and end in    **
** constant time; nd_ncr5386_step() runs on the disc side and does ONE   **
** small move of the chip's own sequencer. The caller holds the HAL's    **
** lock round every function here.                                       **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_NCR5386_H
#define ND_NCR5386_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_scsi_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Register addresses, A3-A0. */
#define ND_NCR_DATA        0x0u
#define ND_NCR_COMMAND     0x1u
#define ND_NCR_CONTROL     0x2u
#define ND_NCR_DEST_ID     0x3u
#define ND_NCR_AUX_STATUS  0x4u   /**< read only */
#define ND_NCR_OWN_ID      0x5u   /**< read only: strapped by the ID pins */
#define ND_NCR_INTERRUPT   0x6u   /**< read only, and reading clears it */
#define ND_NCR_SOURCE_ID   0x7u   /**< read only */
#define ND_NCR_DIAG_STATUS 0x9u   /**< read only */
#define ND_NCR_COUNT_HIGH  0xCu
#define ND_NCR_COUNT_MID   0xDu
#define ND_NCR_COUNT_LOW   0xEu

/* Interrupt register. */
#define ND_NCR_INT_FUNCTION_COMPLETE 0x01u
#define ND_NCR_INT_BUS_SERVICE       0x02u
#define ND_NCR_INT_DISCONNECTED      0x04u
#define ND_NCR_INT_INVALID_COMMAND   0x40u

/* Auxiliary status register. */
#define ND_NCR_AUX_COUNT_ZERO 0x02u
#define ND_NCR_AUX_PAUSED     0x04u
#define ND_NCR_AUX_IO         0x08u
#define ND_NCR_AUX_CD         0x10u
#define ND_NCR_AUX_MSG        0x20u
#define ND_NCR_AUX_DATA_FULL  0x80u

/* Command register. */
#define ND_NCR_CMD_CODE        0x1Fu
#define ND_NCR_CMD_SINGLE_BYTE 0x40u
#define ND_NCR_CMD_DMA         0x80u

typedef enum nd_ncr_state
{
    ND_NCR_IDLE = 0,        /**< waits for a command (connected or not)       */
    ND_NCR_ARBITRATE,       /**< Select: waits for a free bus                 */
    ND_NCR_SELECT_WAIT,     /**< Select: waits for the target's BSY           */
    ND_NCR_SELECT_ABORT,    /**< Select: nobody there, leaving the bus        */
    ND_NCR_WAIT_REQ,        /**< connected: the target's next REQ gives Bus
                                 Service                                      */
    ND_NCR_TRANSFER,        /**< Transfer Info or Transfer Pad                */
    ND_NCR_DIAGNOSTIC       /**< Data Turnaround: waits for its byte          */
} nd_ncr_state;

typedef struct nd_ncr5386
{
    nd_scsi_bus *bus;

    uint8_t  data;
    uint8_t  command;
    uint8_t  control;
    uint8_t  dest_id;
    uint8_t  strap_id;      /**< the ID pins                                  */
    uint8_t  interrupt;
    uint8_t  diag_status;
    uint32_t count;         /**< the 24-bit transfer counter                  */

    bool data_full;
    bool paused;
    bool pause_asked;
    bool disabled;          /**< after Chip Disable: only a reset helps       */
    bool initiator;         /**< connected; false = Disconnected              */

    nd_ncr_state state;
    uint8_t  phase;         /**< the phase the running transfer started in    */
    uint8_t  held_phase;    /**< the phase lines when the interrupt came      */
    bool     single_done;   /**< a single byte transfer has had its byte      */
    bool     pad_loaded;    /**< Transfer Pad out has its byte                */
    bool     message_in;    /**< the last byte of a message is in, ACK is on  */
    uint64_t since;         /**< ticks when the select wait began             */

    /**
     * Set by the card while bytes it took from this chip are still on their
     * way to the ND-100's memory. The interrupt that ends a transfer waits for
     * it: with the real card's one-word buffer the last word is in memory a bus
     * cycle after the last byte, long before a program can look.
     */
    bool hold_end;
    bool end_waits;         /**< the chip would end the transfer now          */
} nd_ncr5386;

/** Power on. strap_id is what the ID pins say (7 on ND's card). */
void nd_ncr5386_init(nd_ncr5386 *c, nd_scsi_bus *bus, uint8_t strap_id);

/** The reset pin and the Chip Reset command. */
void nd_ncr5386_reset(nd_ncr5386 *c);

/** Read one of the chip's registers. Some reads change the chip, as on the real one. */
uint8_t nd_ncr5386_read(nd_ncr5386 *c, uint8_t reg);
/** Write one of the chip's registers. */
void    nd_ncr5386_write(nd_ncr5386 *c, uint8_t reg, uint8_t value);

/** The INT pin. */
static inline bool nd_ncr5386_int(const nd_ncr5386 *c)
{
    return c->interrupt != 0;
}

/** The DREQ pin: in DMA mode the chip has a byte to give, or wants one. */
bool nd_ncr5386_dreq(const nd_ncr5386 *c);

/** The DREQ above is for a byte FROM the chip. */
static inline bool nd_ncr5386_dreq_in(const nd_ncr5386 *c)
{
    return (c->phase & ND_SCSI_IO) != 0;
}

/** DACK with RD or WR: one DMA byte. Only while nd_ncr5386_dreq(). */
uint8_t nd_ncr5386_dma_take(nd_ncr5386 *c);
/** One DMA byte to the chip. Only while nd_ncr5386_dreq(). */
void    nd_ncr5386_dma_give(nd_ncr5386 *c, uint8_t value);

/** Bytes the running transfer still wants over DMA (0 = none runs). */
uint32_t nd_ncr5386_dma_left(const nd_ncr5386 *c);

/* The chip's half of one byte's REQ/ACK handshake, line by line. Used by
 * nd_ncr5386_step(), which finds out each time what comes next, and by the card
 * in the middle of a block, where it is known (nd_scsi.c, data_bytes). */

/** In: the byte on the lines goes into the data register. */
static inline void nd_ncr5386_latch(nd_ncr5386 *c)
{
    c->data = c->bus->data_t;
    c->data_full = true;
}

/** Out: the byte in the data register goes on the lines. */
static inline void nd_ncr5386_put(nd_ncr5386 *c)
{
    c->bus->data_i = c->data;
}

/** ACK on: the byte has been taken, or lies on the lines. */
static inline void nd_ncr5386_ack_on(nd_ncr5386 *c)
{
    c->bus->ctrl_i |= ND_SCSI_ACK;
}

/** ACK off, and the data lines let go: the byte is over. */
static inline void nd_ncr5386_ack_off(nd_ncr5386 *c)
{
    c->bus->ctrl_i &= (uint8_t)~ND_SCSI_ACK;
    c->bus->data_i = 0;
}

/** Bytes, but for the last, of a DMA Transfer Info that is running and has REQ
 *  for its next byte. 0: nothing of the kind, or something else to look at. */
uint32_t nd_ncr5386_bytes_ahead(const nd_ncr5386 *c);

/**
 * One move of the sequencer.
 * @param now the time in HAL ticks, for the select timeout
 * @return true if something changed
 */
bool nd_ncr5386_step(nd_ncr5386 *c, uint64_t now);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_NCR5386_H */
