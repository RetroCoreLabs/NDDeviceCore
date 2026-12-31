/**************************************************************************
** THE SCSI BUS INSIDE THE EMULATOR - two sets of lines, nothing else    **
**                                                                       **
** On the cable every line is open collector: a line is active when      **
** anybody pulls it. Here the controller chip has its own set of lines   **
** and the one drive that is connected has its own; what the bus shows   **
** is the two together.                                                  **
**                                                                       **
** WHY no calls between chip and drive: the ND-100 writes a chip         **
** register on the bus side (on the RP2350 an interrupt on core 1),      **
** while a drive reads its disc on the disc side. A chip that CALLED the **
** drive when a line changes would run disc work inside a register       **
** write, and the ND-100 gives up after 8 us. So each side sets its own  **
** lines and LOOKS at the other's in its own next step, as the real      **
** boxes at the two ends of the cable do.                                **
**                                                                       **
** All of it changes only under the HAL's lock.                          **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_SCSI_BUS_H
#define ND_SCSI_BUS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The control lines, one bit each. RST is not here: see nd_scsi_bus.rst. */
#define ND_SCSI_IO  0x01u   /**< target:    1 = towards the controller       */
#define ND_SCSI_CD  0x02u   /**< target:    1 = control, 0 = data            */
#define ND_SCSI_MSG 0x04u   /**< target:    message                          */
#define ND_SCSI_REQ 0x08u   /**< target:    a byte, please / here is a byte  */
#define ND_SCSI_BSY 0x10u   /**< both:      the bus is taken                 */
#define ND_SCSI_SEL 0x20u   /**< initiator: selecting                        */
#define ND_SCSI_ACK 0x40u   /**< initiator: answer to REQ                    */
#define ND_SCSI_ATN 0x80u   /**< initiator: I have a message for you         */

/** The information phases: I/O, C/D and MSG together. */
#define ND_SCSI_PHASE_MASK 0x07u
#define ND_SCSI_DATA_OUT   0x00u
#define ND_SCSI_DATA_IN    (ND_SCSI_IO)
#define ND_SCSI_COMMAND    (ND_SCSI_CD)
#define ND_SCSI_STATUS     (ND_SCSI_CD | ND_SCSI_IO)
#define ND_SCSI_MSG_OUT    (ND_SCSI_MSG | ND_SCSI_CD)
#define ND_SCSI_MSG_IN     (ND_SCSI_MSG | ND_SCSI_CD | ND_SCSI_IO)

typedef struct nd_scsi_bus
{
    uint8_t ctrl_i;     /**< control lines the controller chip pulls          */
    uint8_t data_i;     /**< data lines the controller chip pulls             */
    uint8_t ctrl_t;     /**< control lines the connected drive pulls          */
    uint8_t data_t;     /**< data lines the connected drive pulls             */

    bool rst;           /**< the card holds RST now (control word bit 10)     */
    /** RST has been on since the drives last looked. The ND-100 may set and
     *  clear RST between two looks of the disc side; the pulse must not be
     *  lost. The drives clear this. */
    bool rst_seen;
} nd_scsi_bus;

/** The control lines as everybody on the bus sees them: what either side pulls. */
static inline uint8_t nd_scsi_lines(const nd_scsi_bus *b)
{
    return (uint8_t)(b->ctrl_i | b->ctrl_t);
}

/** The card pulls or lets go of RST. A target lets go of every line within a
 *  bus clear delay (800 ns), so its lines go off right here, not at its next
 *  look. */
static inline void nd_scsi_bus_set_rst(nd_scsi_bus *b, bool on)
{
    b->rst = on;
    if (on)
    {
        b->rst_seen = true;
        b->ctrl_t = 0;
        b->data_t = 0;
    }
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_SCSI_BUS_H */
