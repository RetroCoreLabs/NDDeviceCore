/**************************************************************************
** ND HDLC - names shared by nd_hdlc.c, nd_hdlc_com5025.c, nd_hdlc_dma.c   **
**                                                                        **
** Not a public header: consumers use include/nd_hdlc.h only.             **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_HDLC_INTERNAL_H
#define ND_HDLC_INTERNAL_H

#include "nd_hdlc.h"

/* --- COM5025 byte registers (BYTE OP = 1; nd100x COM5025RegistersByte) --- */
#define COM_REG_RECEIVER_DATA_BUFFER   0
#define COM_REG_RECEIVER_STATUS        1
#define COM_REG_TRANSMITTER_DATA       2
#define COM_REG_TX_STATUS_CONTROL      3
#define COM_REG_SYNC_ADDRESS           4
#define COM_REG_MODE_CONTROL           5
#define COM_REG_NOT_USED               6
#define COM_REG_DATA_LENGTH_SELECT     7

/* --- COM5025 receiver status (word view, high byte; nd100x) --- */
#define COM_RX_STATUS_RSOM    (1u << 8)
#define COM_RX_STATUS_REOM    (1u << 9)
#define COM_RX_STATUS_RAB_GA  (1u << 10)
#define COM_RX_STATUS_ROR     (1u << 11)
#define COM_RX_STATUS_ABC_A   (1u << 12)
#define COM_RX_STATUS_ABC_B   (1u << 13)
#define COM_RX_STATUS_ABC_C   (1u << 14)
#define COM_RX_STATUS_ERR_CHK (1u << 15)

/* --- COM5025 output pins (nd100x COM5025SignalPinOut) --- */
#define COM_PIN_OUT_SFR   0  /* sync/flag received            */
#define COM_PIN_OUT_RSA   1  /* receiver status available     */
#define COM_PIN_OUT_RXACT 2  /* receiver active               */
#define COM_PIN_OUT_RDA   3  /* receiver data available       */
#define COM_PIN_OUT_TXACT 4  /* transmitter active            */
#define COM_PIN_OUT_TBMT  5  /* transmitter buffer empty      */
#define COM_PIN_OUT_TSA   6  /* transmitter status available  */
#define COM_PIN_OUT_TSO   7  /* transmitter serial output     */
#define COM_MAX_OUT_PINS  8

/* --- COM5025 input pins (nd100x COM5025SignalPinIn) --- */
#define COM_PIN_IN_RCP    0
#define COM_PIN_IN_RSI    1
#define COM_PIN_IN_RXENA  2
#define COM_PIN_IN_MR     3
#define COM_PIN_IN_TXENA  4
#define COM_PIN_IN_MSEL   5
#define COM_MAX_IN_PINS   6

/* --- nd_hdlc_com5025.c ---------------------------------------------------- */
void    hdlc_chip_init(nd_hdlc *h);
void    hdlc_chip_reset(nd_hdlc *h);
uint8_t hdlc_chip_read_byte(nd_hdlc *h, int reg);
void    hdlc_chip_write_byte(nd_hdlc *h, int reg, uint8_t value);
void    hdlc_chip_set_input_pin(nd_hdlc *h, int pin, bool value);
void    hdlc_chip_clock_receiver(nd_hdlc *h);
void    hdlc_chip_clock_transmitter(nd_hdlc *h);
void    hdlc_chip_reg_clock(nd_hdlc *h);
void    hdlc_chip_set_receiver_status(nd_hdlc *h, uint16_t new_rx_status);

/* --- nd_hdlc.c: what the chip and the DMA module call back into ---------- */
/** COM5025 output pin changed (nd100x hdlc_on_com5025_pin_value_changed). */
void hdlc_on_pin_changed(nd_hdlc *h, int pin, bool value);
/** The DMA module raises an interrupt (nd100x hdlc_on_dma_set_interrupt_bit). */
void hdlc_on_dma_interrupt(nd_hdlc *h, uint16_t level);
/** Hand a finished outbound frame to the transport. Returns false if the
 *  host refused it (the caller waits and offers it again). */
bool hdlc_send_outbound(nd_hdlc *h);

/* --- nd_hdlc_dma.c -------------------------------------------------------- */
void hdlc_dma_init(nd_hdlc *h);
/** An IOX+17 write: run the DMA command now, or queue it behind a job. */
void hdlc_dma_command(nd_hdlc *h, uint8_t cmd, uint32_t address);
/** Per tick: receiver then transmitter (nd100x dma_engine_tick). */
void hdlc_dma_tick(nd_hdlc *h);
/** Device clear / master clear while a job runs: give the job up. */
void hdlc_dma_abort_job(nd_hdlc *h);

#endif /* ND_HDLC_INTERNAL_H */
