/**************************************************************************
** ND HDLC - COM5025 multi-protocol communications controller             **
**                                                                        **
** Port of nd100x src/devices/hdlc/chip_com5025.c and                     **
** chip_com5025_registers.c (and the CCITT / CRC-16 tables of hdlc_crc.c).**
** Same logic; the differences:                                           **
**   - the register file is per card (h->chip.regs). nd100x keeps ONE     **
**     static register file for every COM5025, so two HDLC cards there    **
**     share it;                                                          **
**   - the receive queue is a fixed array of ND_HDLC_COM5025_QUEUE words  **
**     instead of malloc'd list nodes. Same limit (1000), same "queue     **
**     full: data lost" rule. Nothing in the card ever takes data out of  **
**     it (in nd100x too); what is seen is receiver_data_buffer, which    **
**     the enqueue sets;                                                  **
**   - the pin and serial-output callbacks call the card directly.        **
** Not ported because nothing in the card calls them: com5025_read_word / **
** write_word, com5025_receive_data, com5025_transmit_data, and the       **
** register-file queue readers (data_received, is_next_byte_sync,         **
** mark_data_as_received), calc_rx_crc, calc_final_tx_crc, set_callback.  **
** The I/O timers are kept: nothing ever starts one (nd100x adjust_timer **
** always passes enable = false), so clocking them changes nothing.       **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_hdlc_internal.h"

/* Mode control bits (word view; nd100x COM5025ModeControlFlags). */
#define COM_MODE_X     (1u << 8)
#define COM_MODE_Y     (1u << 9)
#define COM_MODE_Z     (1u << 10)
#define COM_MODE_PROTO (1u << 14)

/* TX status and control (word view; nd100x COM5025TXStatusFlags). */
#define COM_TX_TSOM (1u << 8)
#define COM_TX_TERR (1u << 15)

#define COM_MODE_BOP 0
#define COM_MODE_CCP 1

/* CRC modes (nd100x COM5025CrcMode). */
#define CRC_MODE_CCITT_INIT_TO_1 0
#define CRC_MODE_CCITT_INIT_TO_0 1
#define CRC_MODE_CRC16           3
#define CRC_MODE_INHIBIT         7

#define HDLC_FRAME_DELIMITER 0x7E /* 01111110 */
#define HDLC_GO_AHEAD        0xFE /* 11111110 */
#define HDLC_ESCAPE_OCTET    0x7D /* 01111101 */
#define HDLC_INVERT_OCTET    0x20 /* inverts bit 5 of an escaped octet */

/* Masks for clearing receiver status on a status read / receiver disable. */
#define COM_RX_MASK_CLEAR                                                         \
    ((uint16_t)~(COM_RX_STATUS_REOM | COM_RX_STATUS_RAB_GA | COM_RX_STATUS_ROR |  \
                 COM_RX_STATUS_ABC_A | COM_RX_STATUS_ABC_B | COM_RX_STATUS_ABC_C))

/* Precalculated FCS lookup table for CCITT CRC, polynomial x^16 + x^12 + x^5 + 1
 * (nd100x hdlc_crc.c fcstab). */
static const uint16_t fcstab[256] = {
    0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
    0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
    0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
    0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
    0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
    0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
    0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
    0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
    0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
    0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
    0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
    0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
    0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
    0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
    0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
    0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
    0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
    0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
    0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
    0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
    0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
    0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

/* CRC16 polynomial x^16 + x^15 + x^2 + 1 (0xA001), LSB nibble lookup table. */
static const uint16_t crc16_nibble[16] = {0x0000, 0xCC01, 0xD801, 0x1400, 0xF001, 0x3C00,
                                          0x2800, 0xE401, 0xA001, 0x6C00, 0x7800, 0xB401,
                                          0x5000, 0x9C01, 0x8801, 0x4400};

static uint16_t crc_ccitt(uint16_t fcs, uint8_t byte)
{
    return (uint16_t)((fcs >> 8) ^ fcstab[(fcs ^ byte) & 0xff]);
}

static uint16_t crc_16(uint16_t crc, uint8_t byte)
{
    crc = (uint16_t)((crc >> 4) ^ crc16_nibble[(byte ^ crc) & 0xF]);
    crc = (uint16_t)((crc >> 4) ^ crc16_nibble[((byte >> 4) ^ crc) & 0xF]);
    return crc;
}

/* ------------------------------------------------------------------------ *
 * Register file (nd100x chip_com5025_registers.c)
 * ------------------------------------------------------------------------ */

static void regs_clear_txcrc(nd_hdlc_com5025_regs *r)
{
    r->tx_crc = (r->crc_mode == CRC_MODE_CCITT_INIT_TO_1) ? 0xFFFFu : 0u;
}

static void regs_clear_rxcrc(nd_hdlc_com5025_regs *r)
{
    r->rx_crc = (r->crc_mode == CRC_MODE_CCITT_INIT_TO_1) ? 0xFFFFu : 0u;
}

static void regs_clear(nd_hdlc_com5025_regs *r)
{
    r->receiver_status = 0;
    r->tx_status_and_control = 0;
    r->mode_control = 0;
    r->data_length_select = 0;
    r->ror_count = 0;

    r->receiver_data_buffer = 0;
    r->data_from_receive_queue = 0;

    /* Clear receive queue */
    r->queue_head = 0;
    r->queue_count = 0;

    r->transmitter_data_buffer = 0;
    r->transmitter_shift_register = 0;
    r->transmitter_shift_register_bit = 0;
    r->tsr_enable_bit_stuffing = true;
    r->tsr_count_ones = 0;

    r->sync_secondary_address = 0;

    r->transmitter_state = 0; /* COM5025_TX_STATE_IDLE */
    r->receiver_state = 0;    /* COM5025_RX_STATE_IDLE */

    regs_clear_txcrc(r);
    regs_clear_rxcrc(r);

    r->tx_timer_ticks = 0;
    r->tx_timer_param = 0;
    r->tx_timer_active = false;
    r->rx_timer_ticks = 0;
    r->rx_timer_param = 0;
    r->rx_timer_active = false;

    r->byte_stuffing_detected = false;
}

/* nd100x com5025_reg_init: memset, clear, timers init. */
static void regs_init(nd_hdlc_com5025_regs *r)
{
    uint8_t *p = (uint8_t *)r;
    for (size_t i = 0; i < sizeof(*r); i++)
        p[i] = 0;
    regs_clear(r);
}

static void regs_set_mode_control(nd_hdlc_com5025_regs *r, uint16_t mode_control)
{
    /* Reset state machines */
    r->receiver_state = 0;
    r->transmitter_state = 0;

    r->mode_control = mode_control;

    /* Update CRC mode based on X, Y, Z bits */
    int mode = 0;
    mode |= (mode_control & COM_MODE_Z) ? (1 << 2) : 0;
    mode |= (mode_control & COM_MODE_Y) ? (1 << 1) : 0;
    mode |= (mode_control & COM_MODE_X) ? (1 << 0) : 0;
    r->crc_mode = (uint8_t)mode;
}

static bool regs_is_protocol_mode_ccp(const nd_hdlc_com5025_regs *r)
{
    return (r->mode_control & COM_MODE_PROTO) != 0;
}

/* nd100x com5025_reg_queue_received_data. */
static bool regs_queue_received_data(nd_hdlc_com5025_regs *r, uint16_t data)
{
    data &= 0xFF; /* Mask to 8 bits */

    if (data == HDLC_ESCAPE_OCTET)
    {
        r->byte_stuffing_detected = true;
        return false;
    }

    if (r->byte_stuffing_detected)
    {
        /* Invert bit 5 */
        data = (uint8_t)(data ^ HDLC_INVERT_OCTET);
        data |= 1u << 8; /* bit 8: this data has been "escaped" */
        r->byte_stuffing_detected = false;
    }

    r->receiver_data_buffer = data;

    if (r->queue_count < ND_HDLC_COM5025_QUEUE)
    {
        uint32_t slot = ((uint32_t)r->queue_head + r->queue_count) % ND_HDLC_COM5025_QUEUE;
        r->queue[slot] = data;
        r->queue_count++;
    }
    else
    {
        /* Queue is full - data lost */
        return false;
    }

    return true;
}

static uint16_t regs_calc_crc(const nd_hdlc_com5025_regs *r, uint16_t crc, uint8_t data)
{
    switch (r->crc_mode)
    {
    case CRC_MODE_CCITT_INIT_TO_1:
    case CRC_MODE_CCITT_INIT_TO_0:
        crc = crc_ccitt(crc, data);
        break;
    case CRC_MODE_CRC16:
        crc = crc_16(crc, data);
        break;
    default:
        /* Parity modes and inhibit: no CRC accumulated (nd100x). */
        break;
    }
    return crc;
}

static void regs_aggregate_tx_crc(nd_hdlc_com5025_regs *r, uint8_t data)
{
    if (r->crc_mode == CRC_MODE_INHIBIT)
        return;
    r->tx_crc = regs_calc_crc(r, r->tx_crc, data);
}

/* nd100x com5025_io_timer_clock: a timer only runs when active, and nothing
 * ever makes one active; kept to keep the clocking order. */
static void regs_timer_clock(int32_t *ticks, bool *active)
{
    if (!*active)
        return;
    if (*ticks > 0)
    {
        (*ticks)--;
        if (*ticks == 0)
            *active = false; /* nd100x then calls a callback nobody sets */
    }
}

void hdlc_chip_reg_clock(nd_hdlc *h)
{
    regs_timer_clock(&h->chip.regs.tx_timer_ticks, &h->chip.regs.tx_timer_active);
    regs_timer_clock(&h->chip.regs.rx_timer_ticks, &h->chip.regs.rx_timer_active);
}

/* ------------------------------------------------------------------------ *
 * Chip (nd100x chip_com5025.c)
 * ------------------------------------------------------------------------ */

static void set_output_pin(nd_hdlc *h, int pin, bool value)
{
    if (pin < 0 || pin >= COM_MAX_OUT_PINS)
        return;

    bool old_value = h->chip.output_pins[pin];
    h->chip.output_pins[pin] = value;

    /* Notify the card of a pin value change */
    if (old_value != value)
        hdlc_on_pin_changed(h, pin, value);
}

static void clear_all_input_pins(nd_hdlc *h)
{
    for (int i = 0; i < COM_MAX_IN_PINS; i++)
        h->chip.input_pins[i] = false;
}

void hdlc_chip_init(nd_hdlc *h)
{
    nd_hdlc_com5025 *c = &h->chip;
    uint8_t *p = (uint8_t *)c;
    for (size_t i = 0; i < sizeof(*c); i++)
        p[i] = 0;
    regs_init(&c->regs);

    c->mode = COM_MODE_BOP;
    c->character_length = 8;
    c->crc_register = 0xFFFF;
}

void hdlc_chip_reset(nd_hdlc *h)
{
    /* RESET SIGNAL
     * This input should be pulsed high after power turn on. This will: clear all flags, and
     * status conditions, set TBMT = 1, TSO = 1 and place the device in the primary
     * BOP mode with 8 bit TX/ RX data length, CRC CCITT initialized to all 1's. */
    regs_clear(&h->chip.regs);

    clear_all_input_pins(h);

    /* RSI stays 0 after ClearAllInputPins - matches C# exactly */

    /* Transmitter buffer empty */
    set_output_pin(h, COM_PIN_OUT_TBMT, true);

    /* Transmitter Serial Output => "MARK" (high) */
    set_output_pin(h, COM_PIN_OUT_TSO, true);
}

static void chip_master_reset(nd_hdlc *h)
{
    hdlc_chip_reset(h);

    h->chip.input_pins[COM_PIN_IN_MR] = false;
    h->chip.input_pins[COM_PIN_IN_RXENA] = false;
    h->chip.input_pins[COM_PIN_IN_TXENA] = false;
    h->chip.input_pins[COM_PIN_IN_MSEL] = false;
}

void hdlc_chip_set_receiver_status(nd_hdlc *h, uint16_t new_rx_status)
{
    nd_hdlc_com5025_regs *r = &h->chip.regs;

    /* Apply the mask to ignore RSOM in both statuses */
    uint16_t masked_original_status = (uint16_t)(r->receiver_status & ~COM_RX_STATUS_RSOM);
    uint16_t masked_new_status = (uint16_t)(new_rx_status & ~COM_RX_STATUS_RSOM);

    /* Find bits that were 0 and are now 1, excluding RSOM */
    uint16_t bits_from0_to1 = (uint16_t)(~masked_original_status & masked_new_status);

    r->receiver_status = new_rx_status;

    /* Do we have bits going to 1? */
    if (bits_from0_to1 != 0)
        set_output_pin(h, COM_PIN_OUT_RSA, true); /* trigger RSA */
}

uint8_t hdlc_chip_read_byte(nd_hdlc *h, int reg)
{
    nd_hdlc_com5025_regs *r = &h->chip.regs;
    uint8_t data = 0;

    switch (reg)
    {
    case COM_REG_RECEIVER_DATA_BUFFER:
        data = (uint8_t)r->receiver_data_buffer;
        set_output_pin(h, COM_PIN_OUT_RDA, false); /* turn off "Receiver Data Available" */
        break;

    case COM_REG_RECEIVER_STATUS:
        data = (uint8_t)(r->receiver_status >> 8);
        hdlc_chip_set_receiver_status(h, (uint16_t)(r->receiver_status & COM_RX_MASK_CLEAR));
        set_output_pin(h, COM_PIN_OUT_RSA, false);
        break;

    case COM_REG_TRANSMITTER_DATA:
        data = r->transmitter_data_buffer;
        break;

    case COM_REG_TX_STATUS_CONTROL:
        data = (uint8_t)(r->tx_status_and_control >> 8);
        break;

    case COM_REG_SYNC_ADDRESS:
        data = r->sync_secondary_address;
        break;

    case COM_REG_MODE_CONTROL:
        data = (uint8_t)(r->mode_control >> 8);
        break;

    case COM_REG_DATA_LENGTH_SELECT:
        data = (uint8_t)(r->data_length_select >> 8);
        break;

    default: /* COM_REG_NOT_USED */
        data = 0;
        break;
    }

    return data;
}

static uint8_t map_bits_to_character_length(uint8_t bits)
{
    return (bits == 0) ? 8 : bits;
}

static void write_transmitter_data_buffer(nd_hdlc *h, uint8_t data)
{
    h->chip.regs.transmitter_data_buffer = data;

    /* When you write a byte to the Transmitter Data Buffer (TDB), the TBMT signal is cleared.
     * TBMT = 0 on any write access to TDB or 'TX Status and Control Register' */
    set_output_pin(h, COM_PIN_OUT_TBMT, false);
}

void hdlc_chip_write_byte(nd_hdlc *h, int reg, uint8_t value)
{
    nd_hdlc_com5025_regs *r = &h->chip.regs;

    switch (reg)
    {
    case COM_REG_RECEIVER_DATA_BUFFER:
    case COM_REG_RECEIVER_STATUS:
        /* read-only registers */
        break;

    case COM_REG_TRANSMITTER_DATA:
        write_transmitter_data_buffer(h, value);
        break;

    case COM_REG_TX_STATUS_CONTROL:
        /* TERR bit is READ ONLY */
        value &= 0x7F;
        if (r->tx_status_and_control & COM_TX_TERR)
            value |= 1u << 7;

        r->tx_status_and_control = (uint16_t)((uint16_t)value << 8);

        if (r->tx_status_and_control & COM_TX_TSOM)
        {
            set_output_pin(h, COM_PIN_OUT_TSA, false); /* Clear underflow */
            r->tx_status_and_control &= (uint16_t)~COM_TX_TERR;
        }
        break;

    case COM_REG_SYNC_ADDRESS:
        r->sync_secondary_address = value;
        break;

    case COM_REG_MODE_CONTROL:
        regs_set_mode_control(r, (uint16_t)((uint16_t)value << 8));
        break;

    case COM_REG_DATA_LENGTH_SELECT:
        r->data_length_select = (uint16_t)((uint16_t)value << 8);
        r->txdl = map_bits_to_character_length((uint8_t)((value >> 5) & 0x07));
        r->rxdl = map_bits_to_character_length((uint8_t)(value & 0x07));
        break;

    default: /* COM_REG_NOT_USED */
        break;
    }
}

void hdlc_chip_set_input_pin(nd_hdlc *h, int pin, bool value)
{
    if (pin < 0 || pin >= COM_MAX_IN_PINS)
        return;

    bool old_value = h->chip.input_pins[pin];
    h->chip.input_pins[pin] = value;

    switch (pin)
    {
    case COM_PIN_IN_MR:
        if (value && !old_value)
            chip_master_reset(h);
        break;

    case COM_PIN_IN_RXENA:
        if (!value && old_value)
        {
            /* Disable receiver
             * A low level disables the RDP and resets RDA, RSA and RXACT. */
            set_output_pin(h, COM_PIN_OUT_RDA, false);
            set_output_pin(h, COM_PIN_OUT_RSA, false);
            set_output_pin(h, COM_PIN_OUT_RXACT, false);

            hdlc_chip_set_receiver_status(
                h, (uint16_t)(h->chip.regs.receiver_status & COM_RX_MASK_CLEAR));
        }
        break;

    case COM_PIN_IN_TXENA:
        set_output_pin(h, COM_PIN_OUT_TXACT, value);
        break;

    case COM_PIN_IN_MSEL:
        h->chip.maintenance_mode = value;
        break;

    default: /* RCP, RSI */
        break;
    }
}

static void send_one_byte(nd_hdlc *h, uint8_t data)
{
    /* Loopback? */
    if (h->chip.input_pins[COM_PIN_IN_MSEL]) /* maintenance mode? */
        (void)regs_queue_received_data(&h->chip.regs, data);

    /* Send it! (even in maintenance mode, the output is wanted). The card's
     * handler throws it away: in burst mode the DMA module sends frames, and
     * character-mode output must not mix idle flags into the frame stream
     * (nd100x hdlc_on_com5025_transmitter_output). It is counted here. */
    h->chip_tx_bytes++;
}

static void transmit_byte_output(nd_hdlc *h, uint8_t data, bool is_data)
{
    if (is_data)
        regs_aggregate_tx_crc(&h->chip.regs, data);

    /* if we are sending data, we might need to do byte stuffing */
    if (is_data)
    {
        /* A control octet (frame boundary or escape) is escaped */
        if (!regs_is_protocol_mode_ccp(&h->chip.regs) &&
            (data == HDLC_FRAME_DELIMITER || data == HDLC_ESCAPE_OCTET))
        {
            send_one_byte(h, HDLC_ESCAPE_OCTET);
            send_one_byte(h, (uint8_t)(data ^ HDLC_INVERT_OCTET));
        }
        else
        {
            send_one_byte(h, data);
        }
    }
    else
    {
        send_one_byte(h, data);
    }
}

static void write_data_to_shift_register(nd_hdlc *h, uint8_t data)
{
    nd_hdlc_com5025_regs *r = &h->chip.regs;

    /* Transmit data for the BYTE oriented connection, and calculate CRC */
    transmit_byte_output(h, data, true);

    /* Shift register logic starts here */
    r->transmitter_shift_register = data;
    r->transmitter_shift_register_bit = 8;
    r->tsr_count_ones = 0;
    r->tsr_enable_bit_stuffing = true; /* enable bit stuffing */
}

static void move_data_buffer_to_shift_register(nd_hdlc *h)
{
    write_data_to_shift_register(h, h->chip.regs.transmitter_data_buffer);
    h->chip.regs.transmitter_data_buffer = 0;

    /* Tell host that TDB is empty and ready to accept the next byte */
    set_output_pin(h, COM_PIN_OUT_TBMT, true);
}

void hdlc_chip_clock_transmitter(nd_hdlc *h)
{
    nd_hdlc_com5025 *c = &h->chip;
    nd_hdlc_com5025_regs *r = &c->regs;

    if (!c->input_pins[COM_PIN_IN_TXENA])
        return;

    /* Transmitter is enabled AND active */
    if (c->input_pins[COM_PIN_IN_TXENA] && c->output_pins[COM_PIN_OUT_TXACT])
    {
        if (r->transmitter_shift_register_bit == 0)
        { /* TSR is empty */
            /* Do we have data to fill up the TSR? Is transmitbufferEmpty = False? */
            if (!c->output_pins[COM_PIN_OUT_TBMT])
                move_data_buffer_to_shift_register(h); /* also sets TBMT = true */
        }

        if (r->transmitter_shift_register_bit > 0)
        {
            /* Check for five consecutive 1s for bit stuffing */
            bool found5ones = (r->tsr_count_ones == 5);

            /* Send LSB */
            bool tso = (r->transmitter_shift_register & 1) != 0;

            /* If we are sending DATA, bit-stuffing is enabled. When sending Flags not. */
            if (r->tsr_enable_bit_stuffing)
            {
                if (tso)
                    r->tsr_count_ones++;
                else
                    r->tsr_count_ones = 0;
            }

            if (found5ones)
            {
                /* Send a Zero! */
                r->tsr_count_ones = 0;
                set_output_pin(h, COM_PIN_OUT_TSO, false);
            }
            else
            {
                /* Normal shift */
                set_output_pin(h, COM_PIN_OUT_TSO, tso);

                r->transmitter_shift_register = (uint8_t)(r->transmitter_shift_register >> 1);

                /* Reduce remaining number of bits to send */
                r->transmitter_shift_register_bit--;

                if (r->transmitter_shift_register_bit == 0)
                {
                    r->transmitter_shift_register = 0;

                    /* trigger DMA after SYN byte has been sent */
                    if (!r->tsr_enable_bit_stuffing)
                        set_output_pin(h, COM_PIN_OUT_TBMT, true);
                }
            }
        }
        else
        {
            /* Transmitter is not enabled or active: TSO => "MARK" (high) */
            set_output_pin(h, COM_PIN_OUT_TSO, true);
        }
    }

    c->clock_counter++;
}

static void process_bit(nd_hdlc *h, bool bit)
{
    nd_hdlc_com5025 *c = &h->chip;

    c->receiver_shift_register = (uint8_t)((c->receiver_shift_register << 1) | (bit ? 1 : 0));
    c->bit_counter++;

    if (c->mode == COM_MODE_BOP)
    {
        if ((c->receiver_shift_register & 0xFF) == HDLC_FRAME_DELIMITER)
        {
            c->flag_detected = true;
            set_output_pin(h, COM_PIN_OUT_SFR, true);

            if (c->bit_counter >= c->character_length)
            {
                c->receiver_status_register |= COM_RX_STATUS_REOM;
                set_output_pin(h, COM_PIN_OUT_RSA, true);
            }

            c->bit_counter = 0;
        }
        else if ((c->receiver_shift_register & 0xFF) == HDLC_GO_AHEAD)
        {
            c->abort_detected = true;
            c->receiver_status_register |= COM_RX_STATUS_RAB_GA;
            set_output_pin(h, COM_PIN_OUT_RSA, true);
            c->bit_counter = 0;
        }
    }

    if (c->bit_counter >= c->character_length)
    {
        /* In BOP mode, only assemble characters AFTER a FLAG has been detected.
         * Before FLAG, the receiver is in hunt mode - bits are discarded. */
        if (c->mode != COM_MODE_BOP || c->flag_detected)
        {
            c->receiver_data_buffer =
                (uint8_t)(c->receiver_shift_register & ((1 << c->character_length) - 1));
            set_output_pin(h, COM_PIN_OUT_RDA, true);
            set_output_pin(h, COM_PIN_OUT_RXACT, true);
        }

        c->bit_counter = 0;
        c->receiver_shift_register = 0;
    }
}

void hdlc_chip_clock_receiver(nd_hdlc *h)
{
    if (!h->chip.input_pins[COM_PIN_IN_RXENA])
        return;

    process_bit(h, h->chip.input_pins[COM_PIN_IN_RSI]);
}
