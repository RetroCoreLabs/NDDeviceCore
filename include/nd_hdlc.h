/**************************************************************************
** ND HDLC DMA CONTROLLER (COM5025 data module + DMA module)              **
**                                                                        **
** Ported from nd100x src/devices/hdlc/ (device_hdlc.c, chip_com5025*.c,  **
** dma_engine.c, dma_control_blocks.c, dma_dcb.c, dma_receiver.c,         **
** dma_transmitter.c, dma_param_buf.c), which follows the ND manual       **
** ND-12.018.01 and the RetroCore C# card. The card's logic, its order of **
** memory accesses, its status bits and its interrupt timing are kept as  **
** nd100x has them, including the fixes made there:                      **
**   - separate receive and transmit DMA bank latches (c481be9);          **
**   - bank bits zero in the IOX+17 word keep the latched bank (59d60ab); **
**   - IDENT answers only when this card's own bit is set (level 13 is    **
**     shared with the real-time clock) (952a85a);                        **
**   - LIST EMPTY stops the receiver (receiver active = 0) until          **
**     RECEIVER START / CONTINUE; frames offered then are refused         **
**     (c78b0c1);                                                         **
**   - the after-frame "is the next receive block empty?" check follows   **
**     the new-list-pointer at the end of SINTRAN's ring back to block 0  **
**     (b880944);                                                         **
**   - Displacement 1 for a block that starts a frame, Displacement 2 for **
**     the other blocks; the byte count written back leaves the           **
**     displacement out (abc107d);                                        **
**   - modem status flags latched when a change raises level 13          **
**     (e8cd293).                                                         **
**                                                                        **
** WHAT IS DIFFERENT FROM nd100x, AND WHY                                  **
**   1. Memory. nd100x reads and writes ND memory at once (dev_dma_read /  **
**      dev_dma_write). Here every access is a bus cycle through the ONE   **
**      shared nd_dma_engine and completes later, so each list operation  **
**      is a small resumable routine that submits a request and goes on   **
**      in the completion callback. The accesses are the same words in    **
**      the same order; only consecutive words nd100x reads one after the **
**      other (the INITIALIZE block, the 3 words after a key, a transmit   **
**      data buffer, the DUMP/LOAD register blocks) go in one request.    **
**      Only ONE such job runs at a time (a DMA command, the receive of    **
**      one frame, or one transmit pass); DMA commands written while a job **
**      runs wait in a short queue and run in order.                     **
**   2. Transport. nd100x's modem/TCP/serial code is not here. A frame is  **
**      address + control + information, WITHOUT the FCS, handed over     **
**      whole: send_frame() out, nd_hdlc_receive_frame() in. The modem    **
**      line signals nd100x's modem gives the card come from              **
**      nd_hdlc_set_carrier().                                            **
**   3. A bus error on a DMA cycle (nd100x has no such thing) stops the    **
**      running job, counts it in bus_errors and sets dma_fault. It does  **
**      not invent a value. Nothing else of the card changes.            **
**   4. A device clear (IOX+11 bit 5) or master clear while a job is in    **
**      flight abandons that job at its next memory cycle (jobs_aborted)  **
**      and drops DMA commands still queued. In nd100x a job never spans  **
**      an IOX, so it has no such case.                                  **
**                                                                        **
** IOX map (offsets from the thumbwheel base; octal):                     **
**   +0  R receiver data (COM5025 RxDB)  +1  W parameter control (mode)   **
**   +2  R receiver status               +3  W sync/address               **
**   +4  R character length (see code)   +5  W transmitter data           **
**   +6  R transmitter status            +7  W transmitter control        **
**   +10 R receiver transfer status      +11 W receiver transfer control  **
**   +12 R transmitter transfer status   +13 W transmitter transfer ctl  **
**   +14 R DMA address                   +15 W DMA address               **
**   +16 R DMA command                   +17 W DMA command + bank         **
**                                                                        **
** Thumbwheels 1..5: base 01640, 01660, 01700, 01720, 01740, ident 0150..  **
** 0154 (octal). Interrupt level 12 = transmitter, 13 = receiver; the     **
** same ident code answers on both.                                      **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_HDLC_H
#define ND_HDLC_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "nd_device.h"
#include "nd_dma.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --- Sizes ---------------------------------------------------------------- */

/** Largest frame (address + control + information, no FCS) the receiver
 *  takes. nd100x's receive frame buffer is HDLC_MAX_FRAME_SIZE = 1024 bytes
 *  INCLUDING the 2 FCS bytes; a longer frame never completes there (the frame
 *  machine goes to its error state) and is lost. */
#define ND_HDLC_MAX_RX_FRAME 1022u

/** nd100x's outbound frame buffer: HDLC_MAX_FRAME_SIZE + 64. Transmit bytes
 *  past it are still read from memory but not kept. */
#define ND_HDLC_OUTBOUND_BYTES 1088u

/** Frames the core holds between nd_hdlc_receive_frame() and the receive
 *  job that puts them in ND memory. This stands where nd100x's TCP receive
 *  buffer stood. */
#ifndef ND_HDLC_RX_QUEUE_FRAMES
#define ND_HDLC_RX_QUEUE_FRAMES 2u
#endif

/** DMA commands that can wait behind a running job. */
#define ND_HDLC_CMD_QUEUE 4u

/** COM5025 receive queue size (nd100x HDLC_MAX_RECEIVE_QUEUE_SIZE). */
#define ND_HDLC_COM5025_QUEUE 1000u

/* --- IOX register offsets (nd100x HDLCRegister) ----------------------------- */
#define ND_HDLC_REG_RX_DATA            000u /* R  RxDR                       */
#define ND_HDLC_REG_PARAMETER_CONTROL  001u /* W  PCSARH                     */
#define ND_HDLC_REG_RX_STATUS          002u /* R  receiver status            */
#define ND_HDLC_REG_SYNC_ADDRESS       003u /* W  SAR                        */
#define ND_HDLC_REG_CHAR_LENGTH        004u /* R  character length          */
#define ND_HDLC_REG_TX_DATA            005u /* W  transmitter data           */
#define ND_HDLC_REG_TX_STATUS          006u /* R  TxSR                       */
#define ND_HDLC_REG_TX_CONTROL         007u /* W  TxCW                       */
#define ND_HDLC_REG_RX_TRANSFER_STATUS 010u /* R  RRTS                       */
#define ND_HDLC_REG_RX_TRANSFER_CTRL   011u /* W  WRTC                       */
#define ND_HDLC_REG_TX_TRANSFER_STATUS 012u /* R  RTTS                       */
#define ND_HDLC_REG_TX_TRANSFER_CTRL   013u /* W  WTTC                       */
#define ND_HDLC_REG_READ_DMA_ADDRESS   014u /* R  DMA address                */
#define ND_HDLC_REG_WRITE_DMA_ADDRESS  015u /* W  DMA address                */
#define ND_HDLC_REG_READ_DMA_COMMAND   016u /* R  DMA command (bits 8-10)    */
#define ND_HDLC_REG_WRITE_DMA_COMMAND  017u /* W  DMA command + bank bits    */

/* --- DMA commands (IOX+17 bits 8-10; bits 0-3 are the bank) ----------------- */
#define ND_HDLC_CMD_DEVICE_CLEAR       0u
#define ND_HDLC_CMD_INITIALIZE         1u
#define ND_HDLC_CMD_RECEIVER_START     2u
#define ND_HDLC_CMD_RECEIVER_CONTINUE  3u
#define ND_HDLC_CMD_TRANSMITTER_START  4u
#define ND_HDLC_CMD_DUMP_DATA_MODULE   5u
#define ND_HDLC_CMD_DUMP_REGISTERS     6u
#define ND_HDLC_CMD_LOAD_REGISTERS     7u

/* --- Receiver transfer status, IOX+10 (nd100x RTSBits) ---------------------- */
#define ND_HDLC_RRTS_DATA_AVAILABLE   (1u << 0)
#define ND_HDLC_RRTS_STATUS_AVAILABLE (1u << 1)
#define ND_HDLC_RRTS_RECEIVER_ACTIVE  (1u << 2)
#define ND_HDLC_RRTS_SYNC_FLAG        (1u << 3)
#define ND_HDLC_RRTS_DMA_REQUEST      (1u << 4)  /* cleared by reading IOX+10 */
#define ND_HDLC_RRTS_SIGNAL_DETECTOR  (1u << 5)
#define ND_HDLC_RRTS_DATA_SET_READY   (1u << 6)
#define ND_HDLC_RRTS_RING_INDICATOR   (1u << 7)
#define ND_HDLC_RRTS_BLOCK_END        (1u << 8)  /* bits 8-14 cleared by read */
#define ND_HDLC_RRTS_FRAME_END        (1u << 9)
#define ND_HDLC_RRTS_LIST_END         (1u << 10)
#define ND_HDLC_RRTS_LIST_EMPTY       (1u << 11)
#define ND_HDLC_RRTS_UNDEFINED12      (1u << 12)
#define ND_HDLC_RRTS_X21D             (1u << 13)
#define ND_HDLC_RRTS_X21S             (1u << 14)
#define ND_HDLC_RRTS_RECEIVER_OVERRUN (1u << 15) /* NOT cleared by read       */

/* --- Receiver transfer control, IOX+11 (nd100x RTCBits) --------------------- */
#define ND_HDLC_RTC_DATA_AVAILABLE_IE   (1u << 0)
#define ND_HDLC_RTC_STATUS_AVAILABLE_IE (1u << 1)
#define ND_HDLC_RTC_ENABLE_RECEIVER     (1u << 2)
#define ND_HDLC_RTC_ENABLE_RECEIVER_DMA (1u << 3)
#define ND_HDLC_RTC_DMA_MODULE_IE       (1u << 4)
#define ND_HDLC_RTC_DEVICE_CLEAR_MAINT  (1u << 5)
#define ND_HDLC_RTC_DTR                 (1u << 6)
#define ND_HDLC_RTC_MODEM_CHANGE_IE     (1u << 7)
#define ND_HDLC_RTC_BLOCK_END_IE        (1u << 8)
#define ND_HDLC_RTC_FRAME_END_IE        (1u << 9)
#define ND_HDLC_RTC_LIST_END_IE         (1u << 10)

/* --- Transmitter transfer status, IOX+12 (nd100x TTSBits) ------------------- */
#define ND_HDLC_RTTS_BUFFER_EMPTY     (1u << 0)
#define ND_HDLC_RTTS_UNDERRUN         (1u << 1)
#define ND_HDLC_RTTS_ACTIVE           (1u << 2)
#define ND_HDLC_RTTS_DMA_REQUEST      (1u << 4)  /* cleared by reading IOX+12 */
#define ND_HDLC_RTTS_READY_FOR_SENDING (1u << 6)
#define ND_HDLC_RTTS_BLOCK_END        (1u << 8)  /* bits 8-14 cleared by read */
#define ND_HDLC_RTTS_FRAME_END        (1u << 9)
#define ND_HDLC_RTTS_LIST_END         (1u << 10)
#define ND_HDLC_RTTS_TRANSMISSION_FINISHED (1u << 11)
#define ND_HDLC_RTTS_UNDEFINED12      (1u << 12)
#define ND_HDLC_RTTS_UNDEFINED13      (1u << 13)
#define ND_HDLC_RTTS_UNDEFINED14      (1u << 14)
#define ND_HDLC_RTTS_ILLEGAL          (1u << 15) /* NOT cleared by read       */

/* --- Transmitter transfer control, IOX+13 (nd100x TTCBits) ------------------ */
#define ND_HDLC_TTC_BUFFER_EMPTY_IE   (1u << 0)
#define ND_HDLC_TTC_UNDERRUN_IE       (1u << 1)
#define ND_HDLC_TTC_TRANSMITTER_ENABLED (1u << 2)
#define ND_HDLC_TTC_ENABLE_TX_DMA     (1u << 3)
#define ND_HDLC_TTC_DMA_MODULE_IE     (1u << 4)
#define ND_HDLC_TTC_HALF_DUPLEX       (1u << 5)
#define ND_HDLC_TTC_REQUEST_TO_SEND   (1u << 6)
#define ND_HDLC_TTC_MODEM_CHANGE_IE   (1u << 7)
#define ND_HDLC_TTC_BLOCK_END_IE      (1u << 8)
#define ND_HDLC_TTC_FRAME_END_IE      (1u << 9)
#define ND_HDLC_TTC_LIST_END_IE       (1u << 10)

/* --- Buffer list keys (nd100x KeyFlags). A list entry is 4 words:          *
 * key, byte count, data address bits 16-23 (low byte), data address 0-15.   */
#define ND_HDLC_KEY_RSOM          (1u << 0)   /* start of message (RCOST)   */
#define ND_HDLC_KEY_REOM          (1u << 1)   /* end of message (RCOST)     */
#define ND_HDLC_KEY_EMPTY_RX      (02u << 8)  /* 001000 empty receiver block */
#define ND_HDLC_KEY_FULL_RX       (03u << 8)  /* 001400 full receiver block  */
#define ND_HDLC_KEY_TO_TRANSMIT   (04u << 8)  /* 002000 block to transmit    */
#define ND_HDLC_KEY_TRANSMITTED   (05u << 8)  /* 002400 already transmitted  */
#define ND_HDLC_KEY_NEW_LIST_PTR  (06u << 8)  /* 003000 new list pointer     */
#define ND_HDLC_KEY_DONE_BIT      (01u << 8)
#define ND_HDLC_KEY_MASK          (07u << 8)
#define ND_HDLC_KEY_COST_MASK     0377u

/* --- Internal state types. Callers allocate nd_hdlc and must not touch these. */

/** COM5025 register file (nd100x COM5025Registers). The receive queue and
 *  the I/O timers are kept although nothing in the card reads them back,
 *  because nd100x keeps them; see nd_hdlc_com5025.c. */
typedef struct
{
    uint16_t receiver_status;
    uint16_t tx_status_and_control;
    uint16_t mode_control;
    uint16_t data_length_select;
    uint8_t  txdl;
    uint8_t  rxdl;
    uint16_t receiver_data_buffer;
    uint16_t data_from_receive_queue;
    uint8_t  transmitter_data_buffer;
    uint8_t  transmitter_shift_register;
    uint8_t  transmitter_shift_register_bit;
    bool     tsr_enable_bit_stuffing;
    uint8_t  tsr_count_ones;
    uint8_t  sync_secondary_address;
    uint8_t  transmitter_state;
    uint8_t  receiver_state;
    uint8_t  crc_mode;
    int32_t  tx_timer_ticks;
    int32_t  tx_timer_param;
    bool     tx_timer_active;
    int32_t  rx_timer_ticks;
    int32_t  rx_timer_param;
    bool     rx_timer_active;
    uint16_t queue[ND_HDLC_COM5025_QUEUE];
    uint16_t queue_head;
    uint16_t queue_count;
    int32_t  ror_count;
    bool     byte_stuffing_detected;
    uint16_t rx_crc;
    uint16_t tx_crc;
} nd_hdlc_com5025_regs;

/** COM5025 chip (nd100x COM5025State). In nd100x the register file is ONE
 *  static shared by every card; here each card has its own. */
typedef struct
{
    uint8_t  receiver_data_buffer;
    uint16_t receiver_status_register;
    bool     input_pins[6];
    bool     output_pins[8];
    uint8_t  mode;
    bool     maintenance_mode;
    uint16_t crc_register;
    uint8_t  receiver_shift_register;
    int32_t  bit_counter;
    int32_t  character_length;
    int32_t  clock_counter;
    bool     flag_detected;
    bool     abort_detected;
    nd_hdlc_com5025_regs regs;
} nd_hdlc_com5025;

/** A buffer description loaded from a list (nd100x HdlcDCB). valid = false
 *  where nd100x has a NULL pointer. */
typedef struct
{
    bool     valid;
    uint32_t buffer_address;   /* where the 4 words were read from            */
    uint16_t offset_from_lp;
    uint16_t key_value;
    uint16_t byte_count;
    uint16_t most_address;
    uint16_t least_address;
    uint16_t displacement;
    uint32_t list_pointer;
    uint32_t dma_address;      /* next data word                              */
    int32_t  dma_bytes_read;
    int32_t  dma_bytes_written;
    int32_t  dma_read_data;    /* -1 = not read                               */
} nd_hdlc_dcb;

/** One frame waiting for the receive job. */
typedef struct
{
    uint16_t len;
    bool     fcs_bad;
    uint8_t  data[ND_HDLC_MAX_RX_FRAME];
} nd_hdlc_rx_slot;

/** A DMA command waiting behind a running job. */
typedef struct
{
    uint8_t  cmd;
    uint32_t address;          /* bank << 16 | IOX+15 address                 */
} nd_hdlc_cmd_entry;

/** Resume points and saved locals of the resumable routines (nd_hdlc_dma.c).
 *  One field per routine: none of them is ever active twice at once. */
typedef struct
{
    uint16_t lc_job, lc_cmd, lc_load_desc, lc_load_rx, lc_load_tx;
    uint16_t lc_next_rx, lc_next_tx, lc_next_valid, lc_rxflag, lc_find_next;
    uint16_t lc_mark_rx, lc_mark_tx, lc_write_byte, lc_rx_byte, lc_frame;
    uint16_t lc_tx_byte, lc_send_all, lc_outbound, lc_rx_state;

    /* small word buffer for single-word and short DMA transfers */
    uint16_t sw[8];
    /* load_desc */
    uint32_t ld_lp;
    bool     ld_is_rx;
    uint32_t ld_actual;
    uint16_t ld_offset;
    /* results */
    bool     r_next_rx, r_next_tx, r_next_valid, r_find_next, r_send_all;
    uint8_t  r_rx_byte;
    uint8_t  r_tx_byte;
    /* set_rxdma_flag */
    uint16_t rxflag;
    /* mark_buffer_received */
    uint8_t  mark_status;
    /* write_next_byte */
    uint8_t  wb_data;
    uint32_t wb_addr;
    int32_t  wb_bytes;
    /* receive byte */
    uint8_t  rb_data;
    /* frame */
    int32_t  fr_j;
    bool     fr_success;
    /* transmit pass */
    uint16_t tx_tmp_tsb;
    uint16_t tx_bytes_to_send;
    uint32_t pf_start;         /* first word address held in mbuf           */
    uint32_t pf_count;         /* words held in mbuf (0 = none)             */
    uint32_t pf_last;          /* last word the current block may read      */
    /* command */
    uint8_t  cmd;
    uint32_t cmd_addr;
    uint16_t cmd_first, cmd_num;
} nd_hdlc_co;

/* --- The card --------------------------------------------------------------- */

/**
 * Called with a complete transmitted frame: address + control + information,
 * no FCS. Return false if the host cannot take it now; the core keeps the
 * transmit pass where it is and offers the same frame again on a later tick.
 */
typedef bool (*nd_hdlc_send_frame_fn)(void *send_ctx, const uint8_t *frame, uint16_t len);

typedef struct nd_hdlc
{
    nd_device base;                /**< must be first                          */

    nd_dma_engine        *dma;     /**< the one shared bus master              */
    nd_hdlc_send_frame_fn send_frame;
    void                 *send_ctx;

    uint8_t  thumbwheel;           /**< 1..5                                   */
    uint8_t  baud_rate;            /**< nd100x HDLCBaudRate; 6 = 9600, unused  */

    /* Card registers (nd100x HDLCData). */
    uint16_t rrts;                 /**< receiver transfer status   (IOX+10)    */
    uint16_t rtc;                  /**< receiver transfer control  (IOX+11)    */
    uint16_t rtts;                 /**< transmitter transfer status (IOX+12)   */
    uint16_t ttc;                  /**< transmitter transfer control (IOX+13)  */
    uint16_t dma_address;          /**< IOX+15                                 */
    uint8_t  dma_bank_bits;        /**< bank the DMA address resolves through  */
    uint8_t  rx_bank_bits;         /**< bank last latched by a RECEIVER command */
    uint8_t  tx_bank_bits;         /**< bank last latched by a TRANSMITTER command */
    uint8_t  dma_command;          /**< IOX+16 bits 8-10                       */
    uint8_t  rx_data_register;
    uint8_t  rx_status_register;
    uint8_t  tx_data_register;
    uint8_t  tx_status_register;
    uint8_t  parameter_control_register;
    uint8_t  sync_address_register;
    uint8_t  character_length;
    uint8_t  tx_control_register;
    bool     maintenance_mode;
    uint16_t rx_modem_flags;       /**< SD / DSR / RI from the modem            */
    uint16_t tx_modem_flags;       /**< ready for sending (CTS) from the modem  */
    uint16_t rx_modem_mask;
    uint16_t tx_modem_mask;
    int32_t  cpu_ticks;
    int32_t  cpu_ticks_per_tx;     /**< COM5025 clock divider, 625             */

    /* Modem line signals (nd100x ModemState, signals only). */
    bool     m_connected;          /**< carrier: frames go out only when up    */
    bool     m_dtr, m_rts, m_dsr, m_cts, m_sd;

    nd_hdlc_com5025 chip;

    /* DMA module (nd100x DMAEngine + DMAControlBlocks + ParameterBuffer). */
    bool     dma_enabled;          /**< INITIALIZE done; stops COM5025 clocking */
    uint16_t dma_registers[256];
    uint32_t current_dma_address;
    int32_t  p_control_register, p_sync_address, p_character_length;
    int32_t  p_displacement1, p_displacement2, p_max_rx_block_length;
    nd_hdlc_dcb tx_dcb;
    nd_hdlc_dcb rx_dcb;
    uint32_t tx_list_pointer;
    int32_t  tx_list_offset;
    uint32_t rx_list_pointer;
    int32_t  rx_list_offset;
    bool     rx_next_block_starts_frame;
    uint8_t  outbound[ND_HDLC_OUTBOUND_BYTES];
    uint16_t outbound_size;
    int32_t  dma_sender_state;     /**< 0 stopped, 1 block ready to send       */
    int32_t  dma_wait_ticks;
    bool     tx_active;
    int32_t  tx_bytes_sent;
    int32_t  rx_bytes_received;
    int32_t  rx_process_delay;     /**< ticks before the next receive job       */

    /* Receive frames from the host (stands for nd100x's TCP receive buffer). */
    nd_hdlc_rx_slot rx_queue[ND_HDLC_RX_QUEUE_FRAMES];
    uint8_t  rx_q_head, rx_q_count;
    bool     rx_consumed;          /**< the running receive job took the frame */

    /* Job runner. */
    uint8_t  job;                  /**< 0 none, 1 command, 2 receive, 3 transmit */
    bool     job_wait_dma;
    bool     job_wait_host;
    bool     job_fault;
    bool     job_abort;
    nd_hdlc_cmd_entry cmd_queue[ND_HDLC_CMD_QUEUE];
    uint8_t  cmd_q_head, cmd_q_count;
    nd_hdlc_co co;
    nd_dma_request dreq;
    uint16_t mbuf[ND_DMA_MAX_WORDS];

    /* Counters (nd100x HDLCData statistics; nd100x's LOG calls are gone). */
    uint32_t frames_tx, frames_rx, frames_rx_errors;
    uint32_t tx_starts, tx_send_calls, tx_already_sent;
    uint32_t tx_last_list_ptr;
    uint32_t dcb_tx_marked, dcb_rx_marked;
    uint32_t ident_count12, ident_count13;
    uint32_t irq12_count, irq13_count;
    uint32_t irq13_data_avail, irq13_status_avail, irq13_modem, irq13_dma;
    uint32_t iox13_write_count;
    /* Counters this port adds. */
    uint32_t tx_frames_no_carrier; /**< sent while the carrier was down: lost, as nd100x's modem */
    uint32_t tx_host_refusals;     /**< send_frame returned false              */
    uint32_t rx_frames_refused;    /**< nd_hdlc_receive_frame returned false   */
    uint32_t rx_frames_too_long;   /**< longer than ND_HDLC_MAX_RX_FRAME: lost  */
    uint32_t rx_frames_flushed;    /**< dropped by DMA DEVICE CLEAR            */
    uint32_t cmd_queue_overflow;   /**< DMA command lost: queue full           */
    uint32_t jobs_aborted;         /**< job given up by a device/master clear  */
    uint32_t cmds_dropped;         /**< queued DMA commands dropped by a clear */
    uint32_t bus_errors;           /**< DMA cycle ended with a bus error       */
    uint32_t last_bus_error_addr;
    bool     dma_fault;            /**< sticky: a bus error happened          */
    uint32_t chip_tx_bytes;        /**< COM5025 serial output bytes (discarded) */
} nd_hdlc;

/**
 * Initialise an HDLC card.
 * @param thumbwheel 1..5 (nd100x numbering); anything else is rejected.
 * @param hal        bus services (irq_set may be NULL).
 * @param ctx        HAL context.
 * @param dma        the shared DMA engine (required).
 * @param send_frame transmitted-frame sink. May be NULL: then, as nd100x
 *                   without a send callback, no frame leaves and none is
 *                   counted.
 * @param send_ctx   passed back to send_frame.
 * @return false on a NULL h / dma or a bad thumbwheel.
 */
bool nd_hdlc_init(nd_hdlc *h, uint8_t thumbwheel, const nd_bus_hal *hal, void *ctx,
                  nd_dma_engine *dma, nd_hdlc_send_frame_fn send_frame, void *send_ctx);

/** The nd_device view of this core. */
static inline nd_device *nd_hdlc_device(nd_hdlc *h)
{
    return &h->base;
}

/**
 * A frame from the line: address + control + information, no FCS.
 * @param fcs_bad the FCS check failed on the line; the card counts it
 *                (frames_rx_errors) and does not store it, as nd100x.
 * @return false if the card cannot take it now (receiver not active, e.g.
 *         after LIST EMPTY, or the frame queue is full): the host keeps it.
 *         true if taken (a frame longer than ND_HDLC_MAX_RX_FRAME is taken
 *         and lost, as nd100x loses it).
 */
bool nd_hdlc_receive_frame(nd_hdlc *h, const uint8_t *frame, uint16_t len, bool fcs_bad);

/**
 * Carrier / line ready (nd100x modem_set_carrier_present): sets the modem's
 * connected, data set ready and signal detector to up and tells the card,
 * which may raise level 13 on a modem status change.
 */
void nd_hdlc_set_carrier(nd_hdlc *h, bool up);

/** Frames nd_hdlc_receive_frame() would take now (0 when the receiver is
 *  not active). This does not look at ND memory: whether the guest has an
 *  empty receive block is only known when the receive job reads the list. */
uint8_t nd_hdlc_rx_credit(const nd_hdlc *h);

/** True when no job runs and no DMA command waits. */
bool nd_hdlc_idle(const nd_hdlc *h);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_HDLC_H */
