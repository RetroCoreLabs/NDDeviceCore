/**************************************************************************
** ND HDLC - DMA module: commands, buffer lists, receiver, transmitter    **
**                                                                        **
** Port of nd100x src/devices/hdlc/dma_engine.c, dma_control_blocks.c,    **
** dma_dcb.c, dma_receiver.c, dma_transmitter.c and dma_param_buf.c.      **
**                                                                        **
** HOW THE MEMORY ACCESSES ARE DONE HERE                                  **
** nd100x reads and writes ND memory at once. Here every access goes      **
** through the shared nd_dma_engine and finishes on a later tick. Each    **
** nd100x routine that touches memory is therefore written as a small     **
** resumable routine ("coroutine"): it keeps its place in its own lc      **
** field in h->co, submits ONE DMA request and returns CO_WAIT; the       **
** request's completion callback runs the job again, and every routine    **
** goes on from the line where it stopped. All state that must survive a  **
** wait lives in h->co or in the card, never in a C local variable.       **
**                                                                        **
** Only one such job runs at a time: a DMA command (IOX+17), the receive  **
** of one frame, or one transmit pass over the list. Commands written     **
** while a job runs wait in h->cmd_queue and run in order, before the     **
** receiver and transmitter get the next turn.                            **
**                                                                        **
** The memory accesses are the same words in the same order as nd100x.    **
** Words nd100x reads one after the other go in one request:              **
**   - INITIALIZE: the 7 parameter words;                                 **
**   - a list entry: the key, then (only for a key other than 0) the      **
**     3 words after it - exactly the reads nd100x makes;                 **
**   - a transmit block: the data words it touches, up to 1024 a request; **
**   - DUMP DATA MODULE: the 5 words; DUMP / LOAD REGISTERS: the 2-word   **
**     header, then the register block.                                   **
** A received byte stays read word, write word, write byte count, one at  **
** a time, as nd100x does: those three are not consecutive words.         **
**                                                                        **
** TWO SIDES (nd_bus_hal.h, lock). All of this file is the disc side, called **
** from tick() and from the DMA completions, except hdlc_dma_command() and **
** hdlc_dma_abort_job(): those are called by a register write or a master  **
** clear, may come at any point of the rest, and only leave a note. What a **
** register read shows is changed under the lock, and not any more once    **
** job_abort is set: then the registers are those of a cleared card.       **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_hdlc_internal.h"

/* Internal command: the part of DEVICE CLEAR that no register shows. */
#define CMD_CLEAR_LISTS 0xFFu

/* --- Coroutine helpers ---------------------------------------------------- *
 * CO_BEGIN/CO_END open and close a routine's body. CO_DMA submits a request
 * and resumes after it. CO_CALL runs a sub-routine and waits while it waits.
 * The "if (0) { case N:; }" form puts the resume label where control cannot
 * fall into it, so the compiler sees no implicit fall-through.             */
#define CO_DONE 0
#define CO_WAIT 1

#define CO_BEGIN(lc) switch (lc) { case 0:
#define CO_END(lc)   } (lc) = 0; return CO_DONE
#define CO_RETURN(lc) do { (lc) = 0; return CO_DONE; } while (0)

#define CO_DMA(lc, dir_, addr_, buf_, n_)                                    \
    do                                                                       \
    {                                                                        \
        (lc) = __LINE__;                                                     \
        dma_start(h, (dir_), (addr_), (buf_), (n_));                         \
        return CO_WAIT;                                                      \
        case __LINE__:;                                                      \
    } while (0)

#define CO_CALL(lc, call)                                                    \
    do                                                                       \
    {                                                                        \
        (lc) = __LINE__;                                                     \
        if (0)                                                               \
        {                                                                    \
            case __LINE__:;                                                  \
        }                                                                    \
        if ((call) == CO_WAIT)                                               \
            return CO_WAIT;                                                  \
    } while (0)

/* Wait for the host to take the outbound frame: try now, and on every tick. */
#define CO_SEND_OUTBOUND(lc)                                                 \
    do                                                                       \
    {                                                                        \
        (lc) = __LINE__;                                                     \
        if (0)                                                               \
        {                                                                    \
            case __LINE__:;                                                  \
        }                                                                    \
        if (!hdlc_send_outbound(h))                                          \
        {                                                                    \
            h->job_wait_host = true;                                         \
            return CO_WAIT;                                                  \
        }                                                                    \
    } while (0)

/* Jobs */
#define JOB_NONE     0
#define JOB_COMMAND  1
#define JOB_RECEIVE  2
#define JOB_TRANSMIT 3

/* Sender states (nd100x DMA_SENDER_*) */
#define DMA_SENDER_STOPPED             0
#define DMA_SENDER_BLOCK_READY_TO_SEND 1

/* Receive byte results (nd100x DMAReceiveStatus) */
#define RX_OK          0
#define RX_FAILED      1
#define RX_BUFFER_FULL 2
#define RX_NO_BUFFER   3

static void dma_complete(void *requester, nd_dma_request *req);
static void job_step(nd_hdlc *h);
static void pump_commands(nd_hdlc *h);
static void clear_dma_command(nd_hdlc *h);

/* ------------------------------------------------------------------------ */

static uint16_t dcb_key(const nd_hdlc_dcb *d)
{
    return (uint16_t)(d->key_value & ND_HDLC_KEY_MASK);
}

static bool dcb_rsom(const nd_hdlc_dcb *d)
{
    return (d->key_value & ND_HDLC_KEY_RSOM) != 0;
}

static bool dcb_reom(const nd_hdlc_dcb *d)
{
    return (d->key_value & ND_HDLC_KEY_REOM) != 0;
}

static void dcb_clear(nd_hdlc_dcb *d)
{
    uint8_t *p = (uint8_t *)d;
    for (size_t i = 0; i < sizeof(*d); i++)
        p[i] = 0;
    d->dma_read_data = -1;
}

/* Submit one DMA request for the running job. A request the engine refuses
 * (it is never expected to) ends the job as a fault. */
static void dma_start(nd_hdlc *h, nd_dma_dir dir, uint32_t addr, uint16_t *buf, uint32_t n)
{
    nd_dma_request *r = &h->dreq;
    r->dir = dir;
    r->mem_addr = addr;
    r->buffer = buf;
    r->word_count = n;
    r->requester = h;
    r->on_complete = dma_complete;
    h->job_wait_dma = true;
    if (!nd_dma_submit_guarded(h->dma, r, NULL, NULL, &h->job_abort))
    {
        h->job_wait_dma = false;
        h->job_fault = true;
    }
}

/* ------------------------------------------------------------------------ *
 * Buffer descriptions (nd100x dma_control_blocks.c)
 * ------------------------------------------------------------------------ */

/* Displacement for a buffer: Displacement1 for a block that starts a frame, Displacement2 for
 * the other blocks of a frame. Receive: rxNextBlockStartsFrame (the previous block ended a
 * frame, or RECEIVER START). Transmit: the block's own RSOM flag in its key.
 * Until 2026-11-16 nd100x picked Displacement1 for list offset 0 only, which shifted every
 * received frame in any other buffer by Displacement1 bytes for a driver with
 * Displacement1 != Displacement2 (the COSMOS X.25 link: 1 and 0).
 * (nd100x has a NULL-parameters case returning 0; the parameters always exist here and are
 * all zero until INITIALIZE, as nd100x's are.) */
static uint16_t pick_displacement(const nd_hdlc *h, bool starts_frame)
{
    return starts_frame ? (uint16_t)h->p_displacement1 : (uint16_t)h->p_displacement2;
}

/* nd100x dmacb_load_buffer_description + read_dcb_words. In: co.ld_lp, co.ld_offset,
 * co.ld_is_rx. Loads into h->rx_dcb or h->tx_dcb; valid = false where nd100x returns NULL. */
static int co_load_desc(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_dcb *d = c->ld_is_rx ? &h->rx_dcb : &h->tx_dcb;

    CO_BEGIN(c->lc_load_desc);

    dcb_clear(d);
    if (c->ld_lp == 0)
        CO_RETURN(c->lc_load_desc);

    c->ld_actual = c->ld_lp + (uint32_t)c->ld_offset * 4u;

    /* The key value, then for a non-zero key the byte count and the two data-address words. */
    CO_DMA(c->lc_load_desc, ND_DMA_FROM_MEMORY, c->ld_actual, &c->sw[0], 1);
    d->key_value = c->sw[0];
    if (d->key_value != 0)
    {
        CO_DMA(c->lc_load_desc, ND_DMA_FROM_MEMORY, c->ld_actual + 1u, &c->sw[1], 3);
        d->byte_count = c->sw[1];
        d->most_address = c->sw[2];
        d->least_address = c->sw[3];
    }

    {
        uint32_t data_memory_addr = ((uint32_t)(d->most_address & 0x00FFu) << 16) | d->least_address;
        bool starts_frame = c->ld_is_rx ? h->rx_next_block_starts_frame : dcb_rsom(d);

        d->list_pointer = c->ld_actual;
        d->offset_from_lp = c->ld_offset;
        d->buffer_address = c->ld_actual;
        d->displacement = pick_displacement(h, starts_frame);
        d->dma_address = data_memory_addr;
        d->dma_read_data = -1;
        d->dma_bytes_written = 0;
        d->dma_bytes_read = 0;
        d->valid = true;
    }

    CO_END(c->lc_load_desc);
}

static int co_load_rx_buffer(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_load_rx);
    c->ld_lp = h->rx_list_pointer;
    c->ld_offset = (uint16_t)h->rx_list_offset;
    c->ld_is_rx = true;
    CO_CALL(c->lc_load_rx, co_load_desc(h));
    CO_END(c->lc_load_rx);
}

static int co_load_tx_buffer(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_load_tx);
    c->ld_lp = h->tx_list_pointer;
    c->ld_offset = (uint16_t)h->tx_list_offset;
    c->ld_is_rx = false;
    CO_CALL(c->lc_load_tx, co_load_desc(h));
    CO_END(c->lc_load_tx);
}

/* nd100x dmacb_load_next_tx_buffer. Result in co.r_next_tx. */
static int co_load_next_tx(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_next_tx);
    h->tx_list_offset++;
    CO_CALL(c->lc_next_tx, co_load_tx_buffer(h));
    c->r_next_tx = h->tx_dcb.valid && dcb_key(&h->tx_dcb) == ND_HDLC_KEY_TO_TRANSMIT;
    CO_END(c->lc_next_tx);
}

/* nd100x dmacb_load_next_rx_buffer. Result in co.r_next_rx. */
static int co_load_next_rx(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_next_rx);
    h->rx_list_offset++;
    if (h->rx_list_offset > 128)
        h->rx_list_offset = 0;

    CO_CALL(c->lc_next_rx, co_load_rx_buffer(h));
    if (!h->rx_dcb.valid)
    {
        c->r_next_rx = false;
        CO_RETURN(c->lc_next_rx);
    }

    if (dcb_key(&h->rx_dcb) == ND_HDLC_KEY_NEW_LIST_PTR)
    {
        /* NewListPointer: loop back to offset 0 */
        h->rx_list_offset = 0;
        CO_CALL(c->lc_next_rx, co_load_rx_buffer(h));
        if (!h->rx_dcb.valid)
        {
            c->r_next_rx = false;
            CO_RETURN(c->lc_next_rx);
        }
        if (dcb_key(&h->rx_dcb) != ND_HDLC_KEY_EMPTY_RX)
        {
            /* Buffer after NewListPointer is not empty - list exhausted */
            c->r_next_rx = false;
            CO_RETURN(c->lc_next_rx);
        }
    }

    c->r_next_rx = dcb_key(&h->rx_dcb) == ND_HDLC_KEY_EMPTY_RX;
    CO_END(c->lc_next_rx);
}

/* nd100x dmacb_is_next_r_xbuf_valid. Result in co.r_next_valid. */
static int co_is_next_rxbuf_valid(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_next_valid);

    CO_DMA(c->lc_next_valid, ND_DMA_FROM_MEMORY,
           h->rx_list_pointer + (uint32_t)(h->rx_list_offset + 1) * 4u, &c->sw[4], 1);

    /* The last entry of SINTRAN's receive ring is a new-list-pointer (NLP) back to the start
     * (SINTRAN-HDLC.TXT 104666). Follow it the same way dmacb_load_next_rx_buffer does, to
     * offset 0 of this list. Without this, every frame that filled the ring's last block
     * reported "list empty" while block 0 was free again, and SINTRAN's receive interrupt then
     * marked the device stopped (ACTSW=0, 104473) while the card kept receiving: a frame right
     * behind was taken as a dummy interrupt and lost. Same fix as RetroCore 4b5cf02f1
     * (nd100x b880944). */
    if ((c->sw[4] & ND_HDLC_KEY_MASK) == ND_HDLC_KEY_NEW_LIST_PTR)
        CO_DMA(c->lc_next_valid, ND_DMA_FROM_MEMORY, h->rx_list_pointer, &c->sw[4], 1);

    c->r_next_valid = (c->sw[4] & ND_HDLC_KEY_MASK) == ND_HDLC_KEY_EMPTY_RX;
    CO_END(c->lc_next_valid);
}

/* nd100x dmacb_mark_buffer_received. In: co.mark_status. */
static int co_mark_buffer_received(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_dcb *d = &h->rx_dcb;
    CO_BEGIN(c->lc_mark_rx);

    if (!d->valid)
        CO_RETURN(c->lc_mark_rx);

    if (dcb_key(d) == ND_HDLC_KEY_EMPTY_RX)
    {
        h->dcb_rx_marked++;
        d->key_value = (uint16_t)((d->key_value & 0xFF00u) | c->mark_status);
        d->key_value |= ND_HDLC_KEY_DONE_BIT;
        c->sw[5] = d->key_value;
        CO_DMA(c->lc_mark_rx, ND_DMA_TO_MEMORY, d->buffer_address, &c->sw[5], 1);

        /* RSOM+REOM (frame ended) => the next block starts a frame; RSOM only => it does not */
        h->rx_next_block_starts_frame = (c->mark_status & 0x02u) != 0;
    }

    CO_END(c->lc_mark_rx);
}

/* nd100x dmacb_mark_buffer_sent. */
static int co_mark_buffer_sent(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_dcb *d = &h->tx_dcb;
    CO_BEGIN(c->lc_mark_tx);

    if (!d->valid)
        CO_RETURN(c->lc_mark_tx);

    if (dcb_key(d) == ND_HDLC_KEY_TO_TRANSMIT)
    {
        h->dcb_tx_marked++;
        d->key_value = (uint16_t)((d->key_value & ND_HDLC_KEY_COST_MASK) | ND_HDLC_KEY_TRANSMITTED);
        c->sw[5] = d->key_value;
        CO_DMA(c->lc_mark_tx, ND_DMA_TO_MEMORY, d->buffer_address, &c->sw[5], 1);
    }

    CO_END(c->lc_mark_tx);
}

/* nd100x dmacb_write_next_byte_dma (receive side). In: co.wb_data. */
static int co_write_next_byte(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_dcb *d = &h->rx_dcb;
    CO_BEGIN(c->lc_write_byte);

    if (!d->valid)
        CO_RETURN(c->lc_write_byte);

    if (d->dma_bytes_written == 0 && d->displacement > 0)
    {
        d->dma_bytes_written += d->displacement;
        d->dma_address += (uint32_t)(d->displacement / 2u);
    }

    c->wb_addr = d->dma_address;
    CO_DMA(c->lc_write_byte, ND_DMA_FROM_MEMORY, c->wb_addr, &c->sw[6], 1);
    if ((d->dma_bytes_written % 2) == 0)
    {
        /* even: high byte */
        c->sw[6] = (uint16_t)((c->sw[6] & 0x00FFu) | ((uint16_t)c->wb_data << 8));
        CO_DMA(c->lc_write_byte, ND_DMA_TO_MEMORY, c->wb_addr, &c->sw[6], 1);
    }
    else
    {
        /* odd: low byte */
        c->sw[6] = (uint16_t)((c->sw[6] & 0xFF00u) | c->wb_data);
        CO_DMA(c->lc_write_byte, ND_DMA_TO_MEMORY, c->wb_addr, &c->sw[6], 1);
        d->dma_address++;
    }

    d->dma_bytes_written++;

    /* Update the list entry's byte count with the number of bytes RECEIVED, not counting the
     * displacement. The manual: the DMA processor writes "the number of bytes received into the
     * byte count". SINTRAN's own HDLC driver proves it: MP-P2-HDLC-DRIV.NPL, 104615,
     * "A:=LIINT.LBYTC+DISP1=:T % RECEIVED MESSAGE SIZE" adds the displacement back itself.
     * bytes_written counts the skipped displacement bytes too (it is compared with the Max. Rec.
     * Block Length, which the manual says includes the displacement), so take it off.
     * Until 2026-11-16 the count included it: with the COSMOS X.25 link (Displacement1 = 1) every
     * frame looked one byte longer than it was. Same fix as RetroCore's DMAControlBlocks.cs
     * (nd100x abc107d). */
    c->sw[7] = (uint16_t)(d->dma_bytes_written - d->displacement);
    CO_DMA(c->lc_write_byte, ND_DMA_TO_MEMORY, d->list_pointer + 1u, &c->sw[7], 1);

    CO_END(c->lc_write_byte);
}

/* Last data word a transmit block's byte loop will touch, worked out from the
 * same steps nd100x's read_next_byte takes, without reading memory. */
static uint32_t tx_last_word(const nd_hdlc_dcb *d, uint16_t bytes_to_send)
{
    int32_t pos = d->dma_bytes_read;
    uint32_t addr = d->dma_address;
    uint32_t last = addr;
    if (pos == 0 && d->displacement > 0)
    {
        pos += d->displacement;
        addr += (uint32_t)(d->displacement / 2u);
    }
    while (pos < (int32_t)bytes_to_send)
    {
        last = addr;
        if ((pos % 2) != 0)
            addr++;
        pos++;
    }
    return last;
}

/* Fetch the data word at addr for the transmit block: from the words already
 * read for this block, or with one read of the rest of the block (at most
 * ND_DMA_MAX_WORDS) into h->mbuf. Each word is still read once, in the order
 * nd100x reads them. The word is stored in *out. */
static int co_tx_get_word(nd_hdlc *h, uint32_t addr, uint16_t *out)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_outbound);

    if (!(c->pf_count > 0 && addr >= c->pf_start && addr < c->pf_start + c->pf_count))
    {
        uint32_t n = (addr <= c->pf_last) ? (c->pf_last - addr + 1u) : 1u;
        if (n > ND_DMA_MAX_WORDS)
            n = ND_DMA_MAX_WORDS;
        c->pf_start = addr;
        c->pf_count = n;
        CO_DMA(c->lc_outbound, ND_DMA_FROM_MEMORY, c->pf_start, h->mbuf, c->pf_count);
    }
    *out = h->mbuf[addr - c->pf_start];

    CO_END(c->lc_outbound);
}

/* nd100x dmacb_read_next_byte_dma (transmit side). Result in co.r_tx_byte. */
static int co_read_next_byte(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_dcb *d = &h->tx_dcb;
    CO_BEGIN(c->lc_tx_byte);

    c->r_tx_byte = 0;
    if (!d->valid)
        CO_RETURN(c->lc_tx_byte);

    if (d->dma_bytes_read == 0 && d->displacement > 0)
    {
        d->dma_bytes_read += d->displacement;
        d->dma_address += (uint32_t)(d->displacement / 2u);
    }

    if ((d->dma_bytes_read % 2) == 0)
    {
        /* 0 ==> is even (High byte) */
        CO_CALL(c->lc_tx_byte, co_tx_get_word(h, d->dma_address, &c->sw[3]));
        d->dma_read_data = c->sw[3];
        c->r_tx_byte = (uint8_t)(d->dma_read_data >> 8);
    }
    else
    {
        if (d->dma_read_data == -1)
        {
            /* data not read (might happen because of displacement) */
            CO_CALL(c->lc_tx_byte, co_tx_get_word(h, d->dma_address, &c->sw[3]));
            d->dma_read_data = c->sw[3];
        }
        c->r_tx_byte = (uint8_t)(d->dma_read_data & 0xFF);
        d->dma_address++;
    }

    d->dma_bytes_read++;
    CO_END(c->lc_tx_byte);
}

/* ------------------------------------------------------------------------ *
 * Receiver (nd100x dma_receiver.c)
 * ------------------------------------------------------------------------ */

/* nd100x dma_receiver_set_rxdma_flag: set flags and raise interrupt on level 13.
 * In: co.rxflag. */
static void set_rx_status_bits(nd_hdlc *h, uint16_t rxflag);

static int co_set_rxdma_flag(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_rxflag);

    /* LIST_EMPTY: stop the DMA receiver completely.
     * No more processing until SINTRAN issues RECEIVER_CONTINUE. */
    if (c->rxflag & ND_HDLC_RRTS_LIST_EMPTY)
    {
        const uint32_t was = HDLC_LOCK(h);
        if (!h->job_abort)
            hdlc_sig_set_rxa(h, false); /* stop_receiver: receiver active 0 */
        HDLC_UNLOCK(h, was);
    }

    /* 2. Add SD/DSR flags (burst mode always active) */
    c->rxflag |= ND_HDLC_RRTS_SIGNAL_DETECTOR | ND_HDLC_RRTS_DATA_SET_READY;

    /* 3. Check if next buffer is available; if not, force LIST_EMPTY */
    CO_CALL(c->lc_rxflag, co_is_next_rxbuf_valid(h));
    if (!c->r_next_valid)
        c->rxflag |= ND_HDLC_RRTS_LIST_EMPTY;

    set_rx_status_bits(h, c->rxflag);

    CO_END(c->lc_rxflag);
}

/* The registers' part of it, in one go: a read sees all of it or nothing. */
static void set_rx_status_bits(nd_hdlc *h, uint16_t rxflag)
{
    const uint32_t was = HDLC_LOCK(h);

    if (h->job_abort)
    {
        HDLC_UNLOCK(h, was);
        return;
    }
    h->rrts |= rxflag;

    /* C# checks the INPUT flag, not the accumulated status register.
     * This prevents stale listEmpty from previous calls triggering DMAModuleRequest. */
    if (rxflag & ND_HDLC_RRTS_LIST_EMPTY)
        h->rrts |= ND_HDLC_RRTS_DMA_REQUEST; /* List empty always triggers DMA request */

    if ((h->rtc & ND_HDLC_RTC_BLOCK_END_IE) && (h->rrts & ND_HDLC_RRTS_BLOCK_END))
        h->rrts |= ND_HDLC_RRTS_DMA_REQUEST;
    if ((h->rtc & ND_HDLC_RTC_FRAME_END_IE) && (h->rrts & ND_HDLC_RRTS_FRAME_END))
        h->rrts |= ND_HDLC_RRTS_DMA_REQUEST;
    if ((h->rtc & ND_HDLC_RTC_LIST_END_IE) && (h->rrts & ND_HDLC_RRTS_LIST_END))
        h->rrts |= ND_HDLC_RRTS_DMA_REQUEST;

    if ((h->rtc & ND_HDLC_RTC_DMA_MODULE_IE) && (h->rrts & ND_HDLC_RRTS_DMA_REQUEST))
        hdlc_on_dma_interrupt(h, 13);
    HDLC_UNLOCK(h, was);
}

/* nd100x dma_receiver_find_next_receive_buffer. Result in co.r_find_next. */
static int co_find_next_receive_buffer(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_find_next);

    /* Do we already have a buffer loaded and ready to receive into? */
    if (h->rx_dcb.valid && dcb_key(&h->rx_dcb) == ND_HDLC_KEY_EMPTY_RX)
    {
        c->r_find_next = true;
        CO_RETURN(c->lc_find_next);
    }

    /* Load the next RX buffer from the list */
    CO_CALL(c->lc_find_next, co_load_next_rx(h));
    if (!c->r_next_rx)
    {
        c->rxflag = ND_HDLC_RRTS_LIST_EMPTY;
        CO_CALL(c->lc_find_next, co_set_rxdma_flag(h));
        /* No more buffers available; received data will be lost */
        c->r_find_next = false;
        CO_RETURN(c->lc_find_next);
    }
    c->r_find_next = true;

    CO_END(c->lc_find_next);
}

/* nd100x dma_receiver_receive_data_buffer_byte. In: co.rb_data. Result in co.r_rx_byte.
 * Returns BUFFER_FULL if the buffer is full BEFORE writing (the byte is NOT written):
 * the caller must find a new buffer and retry. */
static int co_receive_data_buffer_byte(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_rx_byte);

    if (!h->rx_dcb.valid)
    {
        c->r_rx_byte = RX_NO_BUFFER;
        CO_RETURN(c->lc_rx_byte);
    }

    /* Check if buffer is full BEFORE writing (matches C#: dma_bytes_written >= MaxReceiverBlockLength) */
    if (h->rx_dcb.dma_bytes_written >= h->p_max_rx_block_length)
    {
        /* Buffer is full - mark with RSOM only (frame continues to next buffer) */
        c->mark_status = 0x01;
        CO_CALL(c->lc_rx_byte, co_mark_buffer_received(h));

        /* Tell ND that Block has ended (but FRAME is not yet ended) */
        c->rxflag = ND_HDLC_RRTS_BLOCK_END | ND_HDLC_RRTS_RECEIVER_ACTIVE |
                    ND_HDLC_RRTS_SYNC_FLAG | ND_HDLC_RRTS_DATA_AVAILABLE;
        CO_CALL(c->lc_rx_byte, co_set_rxdma_flag(h));

        h->rx_dcb.valid = false; /* rxDCB = NULL */
        c->r_rx_byte = RX_BUFFER_FULL;
        CO_RETURN(c->lc_rx_byte);
    }

    /* Buffer has space - write the byte */
    if (dcb_key(&h->rx_dcb) == ND_HDLC_KEY_EMPTY_RX)
    {
        c->wb_data = c->rb_data;
        CO_CALL(c->lc_rx_byte, co_write_next_byte(h));
        h->rx_bytes_received++;
    }
    c->r_rx_byte = RX_OK;

    CO_END(c->lc_rx_byte);
}

/* nd100x dma_rx_set_receiver_state: called by RECEIVER START / RECEIVER CONTINUE.
 * Enable the HDLC receiver and ensure DMA is ready for incoming data. */
static int co_set_receiver_state(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_rx_state);

    {
        const uint32_t was = HDLC_LOCK(h);
        if (!h->job_abort)
        {
            /* Enable receiver DMA - this allows the receiver to process incoming data */
            h->rtc |= ND_HDLC_RTC_ENABLE_RECEIVER_DMA;

            /* Enable the HDLC receiver (the chip's receiver enable input) */
            h->rtc |= ND_HDLC_RTC_ENABLE_RECEIVER;
            hdlc_sig_set_rxe(h, true);

            /* Clear any previous receiver overrun or error states */
            h->rrts &= (uint16_t)~(ND_HDLC_RRTS_RECEIVER_OVERRUN | ND_HDLC_RRTS_LIST_EMPTY);

            /* Set receiver as active and ready to receive (receiver active signal) */
            hdlc_sig_set_rxa(h, true);
        }
        HDLC_UNLOCK(h, was);
    }

    /* Find the first empty receive buffer if not already loaded */
    if (!h->rx_dcb.valid)
        CO_CALL(c->lc_rx_state, co_load_rx_buffer(h));

    /* Ensure we have a valid empty buffer to start receiving into */
    CO_CALL(c->lc_rx_state, co_find_next_receive_buffer(h));

    CO_END(c->lc_rx_state);
}

/* The receive job: nd100x dma_receiver_process_buffered_data for ONE frame, with
 * dma_receiver_process_complete_frame. The frame at the head of h->rx_queue is
 * taken (h->rx_consumed) or left for a later try, exactly where nd100x leaves the
 * bytes in its TCP buffer. */
static int co_receive_frame(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_rx_slot *s = &h->rx_queue[h->rx_q_head];
    CO_BEGIN(c->lc_frame);

    h->rx_consumed = false;

    /* Check if receiver DMA is enabled */
    if (!(h->rtc & ND_HDLC_RTC_ENABLE_RECEIVER_DMA))
        CO_RETURN(c->lc_frame);

    /* Check if we have a valid RX buffer (C#: if dmaRegs.RX_DCB is null return 0) */
    if (!h->rx_dcb.valid)
        CO_RETURN(c->lc_frame);

    /* Ensure we have a valid DMA buffer. nd100x makes this check before every
     * byte it takes from its TCP buffer; the bytes of one frame go into the frame
     * machine only, so the block cannot change between them and the check gives
     * the same answer every time - it is made once, before the frame. */
    if (dcb_key(&h->rx_dcb) != ND_HDLC_KEY_EMPTY_RX)
        CO_CALL(c->lc_frame, co_load_next_rx(h));

    if (!h->rx_dcb.valid || dcb_key(&h->rx_dcb) != ND_HDLC_KEY_EMPTY_RX)
    {
        /* Buffer exhausted - fire LIST_EMPTY, data remains in the buffer */
        c->rxflag = ND_HDLC_RRTS_RECEIVER_OVERRUN | ND_HDLC_RRTS_LIST_EMPTY;
        CO_CALL(c->lc_frame, co_set_rxdma_flag(h));
        CO_RETURN(c->lc_frame);
    }

    h->rx_consumed = true;

    /* --- ProcessCompleteFrame --- */
    if (s->fcs_bad)
    {
        /* Failed CRC - count it and drop the frame. (nd100x then still loads the
         * next receive block below, so one empty block is passed over.) */
        h->frames_rx_errors++;
    }
    else
    {
        c->fr_success = true;
        for (c->fr_j = 0; c->fr_j < (int32_t)s->len; c->fr_j++)
        {
            c->rb_data = s->data[c->fr_j];
            CO_CALL(c->lc_frame, co_receive_data_buffer_byte(h));

            switch (c->r_rx_byte)
            {
            case RX_BUFFER_FULL:
                /* Buffer was full BEFORE write - byte was NOT written.
                 * Find next buffer and retry this byte. */
                c->fr_j--;
                break;
            case RX_FAILED:
            case RX_NO_BUFFER:
                c->fr_success = false;
                break;
            default: /* RX_OK */
                break;
            }

            if (c->r_rx_byte == RX_BUFFER_FULL)
            {
                CO_CALL(c->lc_frame, co_find_next_receive_buffer(h));
                if (!c->r_find_next)
                {
                    /* Unable to find new empty buffer for receive */
                    c->rxflag = ND_HDLC_RRTS_LIST_EMPTY | ND_HDLC_RRTS_RECEIVER_OVERRUN;
                    CO_CALL(c->lc_frame, co_set_rxdma_flag(h));
                    c->fr_success = false;
                }
            }

            if (!c->fr_success)
                break; /* Failed to write frame data into DMA buffers - exit processing */
        }

        if (c->fr_success)
        {
            /* Start and end of message into the chip's receive status byte, so SINTRAN can see it */
            {
                const uint32_t was = HDLC_LOCK(h);
                if (!h->job_abort)
                    hdlc_sig_set_rx_status(h, HDLC_RXS_RSOM | HDLC_RXS_REOM);
                HDLC_UNLOCK(h, was);
            }

            /* RSOM and REOM */
            c->mark_status = 0x03;
            CO_CALL(c->lc_frame, co_mark_buffer_received(h));

            /* Do NOT include RTS_DATA_AVAILABLE - it's bit 0, never auto-cleared on
             * IOX+10 read, and causes permanent IRQ 13 flood via CheckTriggerInterrupt.
             * Nothing in the card clears it.
             * SINTRAN uses DMAModuleRequest (bit 4) for DMA frame notification.
             * (The nd100x code ORs it in all the same, in spite of this comment; so
             * does this port.) */
            c->rxflag = ND_HDLC_RRTS_FRAME_END | ND_HDLC_RRTS_BLOCK_END |
                        ND_HDLC_RRTS_DATA_AVAILABLE | ND_HDLC_RRTS_RECEIVER_ACTIVE |
                        ND_HDLC_RRTS_SYNC_FLAG;
            CO_CALL(c->lc_frame, co_set_rxdma_flag(h));

            h->frames_rx++;
        }
    }

    /* Load next RX buffer for next HDLC frame */
    CO_CALL(c->lc_frame, co_load_next_rx(h));
    if (!c->r_next_rx)
    {
        c->rxflag = ND_HDLC_RRTS_LIST_EMPTY;
        CO_CALL(c->lc_frame, co_set_rxdma_flag(h));
    }

    CO_END(c->lc_frame);
}

/* ------------------------------------------------------------------------ *
 * Transmitter (nd100x dma_transmitter.c)
 * ------------------------------------------------------------------------ */

/* nd100x dma_transmitter_set_txdma_flag: set DMA flags and raise interrupt on level 12 */
static void set_txdma_flag_locked(nd_hdlc *h, uint16_t flag)
{
    h->rtts |= flag;

    if (flag & ND_HDLC_RTTS_TRANSMISSION_FINISHED)
        h->rtts |= ND_HDLC_RTTS_DMA_REQUEST;

    if ((h->ttc & ND_HDLC_TTC_BLOCK_END_IE) && (h->rtts & ND_HDLC_RTTS_BLOCK_END))
        h->rtts |= ND_HDLC_RTTS_DMA_REQUEST;
    if ((h->ttc & ND_HDLC_TTC_FRAME_END_IE) && (h->rtts & ND_HDLC_RTTS_FRAME_END))
        h->rtts |= ND_HDLC_RTTS_DMA_REQUEST;
    if ((h->ttc & ND_HDLC_TTC_LIST_END_IE) && (h->rtts & ND_HDLC_RTTS_LIST_END))
        h->rtts |= ND_HDLC_RTTS_DMA_REQUEST;

    if ((h->ttc & ND_HDLC_TTC_DMA_MODULE_IE) && (h->rtts & ND_HDLC_RTTS_DMA_REQUEST))
        hdlc_on_dma_interrupt(h, 12);
}

/* nd100x dma_transmitter_set_engine_sender_state */
static void set_engine_sender_state(nd_hdlc *h, int32_t state)
{
    h->dma_sender_state = state;

    if (state == DMA_SENDER_STOPPED)
    {
        h->ttc &= (uint16_t)~ND_HDLC_TTC_TRANSMITTER_ENABLED;
        h->tx_list_offset = 0;
        h->tx_dcb.valid = false;
    }

    if (state == DMA_SENDER_BLOCK_READY_TO_SEND)
        h->dma_wait_ticks = 10; /* matches C# RetroCore */
}

static void set_txdma_flag(nd_hdlc *h, uint16_t flag)
{
    const uint32_t was = HDLC_LOCK(h);
    if (!h->job_abort)
        set_txdma_flag_locked(h, flag);
    HDLC_UNLOCK(h, was);
}

/* The list is sent. The status and the fall of the transmitter enable go
 * together: the ND may answer the interrupt at once with a new IOX+13, and its
 * enable bit must not be taken away after that. */
static void transmit_finished(nd_hdlc *h, uint16_t flag)
{
    const uint32_t was = HDLC_LOCK(h);
    if (!h->job_abort)
    {
        set_txdma_flag_locked(h, flag);
        set_engine_sender_state(h, DMA_SENDER_STOPPED);
    }
    HDLC_UNLOCK(h, was);
}

/* The transmit job: nd100x dma_transmitter_send_all_buffers. Reads the TX
 * buffer descriptions, gathers frames, sends complete frames. */
static int co_send_all_buffers(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    nd_hdlc_dcb *d = &h->tx_dcb;
    CO_BEGIN(c->lc_send_all);

    c->tx_tmp_tsb = 0;

    if (h->tx_list_pointer == 0)
        CO_RETURN(c->lc_send_all);

    h->tx_send_calls++;

    CO_CALL(c->lc_send_all, co_load_tx_buffer(h));

    for (;;)
    {
        if (!d->valid)
            CO_RETURN(c->lc_send_all);

        /* Skip already transmitted blocks (compare KEY bits 8-10 only, not RCOST low byte) */
        while (d->valid && dcb_key(d) == ND_HDLC_KEY_TRANSMITTED)
        {
            h->tx_already_sent++;
            CO_CALL(c->lc_send_all, co_load_next_tx(h));
        }

        if (!d->valid)
            CO_RETURN(c->lc_send_all);

        if (dcb_key(d) == ND_HDLC_KEY_TO_TRANSMIT)
        {
            /* Start of new frame: clear outbound buffer */
            if (dcb_rsom(d))
                h->outbound_size = 0;

            /* Read all bytes from this block into outbound buffer */
            c->tx_bytes_to_send = (uint16_t)(d->byte_count + d->displacement);
            c->pf_count = 0;
            c->pf_last = tx_last_word(d, c->tx_bytes_to_send);
            while (d->dma_bytes_read < (int32_t)c->tx_bytes_to_send)
            {
                CO_CALL(c->lc_send_all, co_read_next_byte(h));
                if (h->outbound_size < ND_HDLC_OUTBOUND_BYTES)
                    h->outbound[h->outbound_size++] = c->r_tx_byte;
            }

            c->tx_tmp_tsb |= ND_HDLC_RTTS_BLOCK_END;

            /* End of frame: send it */
            if (dcb_reom(d))
            {
                CO_SEND_OUTBOUND(c->lc_send_all);
                h->outbound_size = 0;
                c->tx_tmp_tsb |= ND_HDLC_RTTS_FRAME_END;
            }

            CO_CALL(c->lc_send_all, co_mark_buffer_sent(h));

            CO_CALL(c->lc_send_all, co_load_next_tx(h));
            if (!c->r_next_tx)
            {
                c->tx_tmp_tsb |= ND_HDLC_RTTS_TRANSMISSION_FINISHED | ND_HDLC_RTTS_LIST_END;
                transmit_finished(h, c->tx_tmp_tsb);
                CO_RETURN(c->lc_send_all);
            }
            else
            {
                set_txdma_flag(h, c->tx_tmp_tsb);
                c->tx_tmp_tsb = 0;
            }
        }
        else
        {
            /* End of list */
            transmit_finished(h, ND_HDLC_RTTS_TRANSMISSION_FINISHED | ND_HDLC_RTTS_LIST_END);
            CO_RETURN(c->lc_send_all);
        }
    }

    CO_END(c->lc_send_all);
}

/* ------------------------------------------------------------------------ *
 * DMA commands (nd100x dma_engine.c)
 * ------------------------------------------------------------------------ */

static void clear_dma_command(nd_hdlc *h)
{
    /* nd100x hdlc_on_dma_clear_command. Not when a newer command waits: IOX+16
     * shows that one then. */
    const uint32_t was = HDLC_LOCK(h);
    if (!h->job_abort && h->cmd_q_count == 0)
        h->dma_command = 0;
    HDLC_UNLOCK(h, was);
}

static void clear_lists(nd_hdlc *h)
{
    /* dma_tx_clear */
    h->tx_active = false;
    h->tx_bytes_sent = 0;

    /* dma_rx_clear: bytes received, and the receive buffer (nd100x's TCP buffer) */
    h->rx_bytes_received = 0;
    h->rx_frames_flushed += h->rx_q_count;
    h->rx_q_head = 0;
    h->rx_q_count = 0;

    /* dmacb_clear */
    h->tx_dcb.valid = false;
    h->rx_dcb.valid = false;
    h->tx_list_pointer = 0;
    h->tx_list_offset = 0;
    h->rx_list_pointer = 0;
    h->rx_list_offset = 0;
    h->outbound_size = 0;

    h->dma_enabled = false;
}

static void command_device_clear(nd_hdlc *h)
{
    uint32_t was;

    clear_lists(h);
    was = HDLC_LOCK(h);
    if (!h->job_abort)
        hdlc_sig_reset(h); /* the chip's reset input */
    HDLC_UNLOCK(h, was);
    clear_dma_command(h);
}

static int co_command(nd_hdlc *h)
{
    nd_hdlc_co *c = &h->co;
    CO_BEGIN(c->lc_cmd);

    switch (c->cmd)
    {
    case ND_HDLC_CMD_DEVICE_CLEAR:
        command_device_clear(h);
        CO_RETURN(c->lc_cmd);
    case CMD_CLEAR_LISTS:
        clear_lists(h);
        CO_RETURN(c->lc_cmd);
    default:
        break;
    }

    if (c->cmd == ND_HDLC_CMD_INITIALIZE)
    {
        /*
         * The Initialize sequence uses 7 locations in memory. The contents of the locations are:
         *
         * 1. Parameter Control Reg.    (8 least significant bits)
         * 2. Sync/Address Register     (8 least significant bits)
         * 3. Character Length          (8 least significant bits)
         * 4. Displacement 1            (No. of bytes, first block in frame)
         * 5. Displacement 2            (No. of bytes, other blocks in frame)
         * 6. Max. Rec. Block Length    (No. of bytes, including displacement)
         * 7. Checksum (0102164 is written back from interface)
         */
        if (c->cmd_addr == 0)
        {
            clear_dma_command(h);
            CO_RETURN(c->lc_cmd);
        }

        /* Read parameter buffer from memory: 7 consecutive words, one request */
        CO_DMA(c->lc_cmd, ND_DMA_FROM_MEMORY, c->cmd_addr, h->mbuf, 7);

        h->p_control_register = h->mbuf[0];
        h->p_sync_address = h->mbuf[1];
        h->p_character_length = h->mbuf[2];
        h->p_displacement1 = h->mbuf[3];
        h->p_displacement2 = h->mbuf[4];
        h->p_max_rx_block_length = h->mbuf[5];

        /* The chip's mode, sync/address and character length, stored for
         * DUMP DATA MODULE */
        {
            const uint32_t was = HDLC_LOCK(h);
            if (!h->job_abort)
            {
                h->sig.mode = (uint8_t)(h->p_control_register & 0377);
                h->sig.sync = (uint8_t)(h->p_sync_address & 0377);
                h->sig.length = (uint8_t)(h->p_character_length & 0377);
            }
            HDLC_UNLOCK(h, was);
        }

        /* Store displacement parameters in DMA registers */
        h->dma_registers[5] = (uint16_t)h->p_displacement1;
        h->dma_registers[6] = (uint16_t)h->p_displacement2;
        h->dma_registers[7] = (uint16_t)h->p_max_rx_block_length;

        /* Write back checksum if current checksum is 0 */
        if (h->mbuf[6] == 0)
        {
            c->sw[0] = 0102164; /* 0x8474 */
            CO_DMA(c->lc_cmd, ND_DMA_TO_MEMORY, c->cmd_addr + 6u, &c->sw[0], 1);
        }

        /* DMA is now initialized */
        h->dma_enabled = true;
        clear_dma_command(h);
        CO_RETURN(c->lc_cmd);
    }

    if (c->cmd == ND_HDLC_CMD_RECEIVER_START || c->cmd == ND_HDLC_CMD_RECEIVER_CONTINUE)
    {
        /* RECEIVER START selects Displacement 1 for the first buffer, so the first block of the
         * new list is a frame start. RECEIVER CONTINUE keeps the current value. Set before
         * the rx pointer is set, which loads the first buffer and picks its displacement. */
        if (c->cmd == ND_HDLC_CMD_RECEIVER_START)
            h->rx_next_block_starts_frame = true;

        /* dmacb_set_rx_pointer(address, 0) */
        h->rx_list_pointer = c->cmd_addr;
        h->rx_list_offset = 0;
        CO_CALL(c->lc_cmd, co_load_rx_buffer(h));

        CO_CALL(c->lc_cmd, co_set_receiver_state(h));
        clear_dma_command(h);
        CO_RETURN(c->lc_cmd);
    }

    if (c->cmd == ND_HDLC_CMD_TRANSMITTER_START)
    {
        /* dmacb_set_tx_pointer(address) (nd100x's dmacb_debug_tx_frames only reads
         * memory for its log and is not ported) */
        h->tx_list_pointer = c->cmd_addr;
        h->tx_list_offset = 0;
        CO_CALL(c->lc_cmd, co_load_tx_buffer(h));

        /* dma_tx_set_sender_state(BLOCK_READY_TO_SEND) */
        set_engine_sender_state(h, DMA_SENDER_BLOCK_READY_TO_SEND);
        h->tx_active = true;
        clear_dma_command(h);
        CO_RETURN(c->lc_cmd);
    }

    if (c->cmd == ND_HDLC_CMD_DUMP_DATA_MODULE)
    {
        /*
         * This command is mainly for maintenance purpose.
         * It requires 5 locations in memory, where the contents of the following registers are stored:
         * 1. Parameter Control Register (8 least sign. bits)
         * 2. Sync/Address Register (8 least sign. bits)
         * 3. Character Length (8 least sign. bits)
         * 4. Receiver Status Register (8 least sign. bits, not accumulated)
         * 5. Transmitter Status Register (8 least sign. bits, not accumulated)
         */
        if (c->cmd_addr == 0)
        {
            clear_dma_command(h);
            CO_RETURN(c->lc_cmd);
        }

        /* The chip registers in nd100x's order (reading the receive status
         * clears some of its bits); then the 5 words in one request. */
        {
            const uint32_t was = HDLC_LOCK(h);
            h->mbuf[0] = h->sig.mode;
            h->mbuf[1] = h->sig.sync;
            h->mbuf[2] = h->sig.length;
            h->mbuf[3] = hdlc_sig_read_rx_status(h);
            h->mbuf[4] = h->sig.tx_control;
            HDLC_UNLOCK(h, was);
        }
        CO_DMA(c->lc_cmd, ND_DMA_TO_MEMORY, c->cmd_addr, h->mbuf, 5);

        /* OR the Receiver Status Register into the Receiver Dataflow Status Register to
         * prevent loss of information (nd100x hdlc_on_dma_update_receiver_status) */
        {
            const uint32_t was = HDLC_LOCK(h);
            if (!h->job_abort)
                h->rrts |= (uint16_t)(h->mbuf[3] & 0xFFu);
            HDLC_UNLOCK(h, was);
        }

        clear_dma_command(h);
        CO_RETURN(c->lc_cmd);
    }

    if (c->cmd == ND_HDLC_CMD_DUMP_REGISTERS || c->cmd == ND_HDLC_CMD_LOAD_REGISTERS)
    {
        /*
         * DUMP: this command can be used to dump the contents of any number of the 256 random
         * access memory registers in the DMA module. Required space in memory is 2 locations
         * plus one location for each register to be dumped.
         * The contents of the two locations are:
         * 1. First Register Address
         * 2. Number of Registers
         * If both values are zero, the contents of the 16 registers in the Bit Slice are
         * written into memory.
         *
         * LOAD: similar to Dump Register, except that data is moved in the opposite
         * direction. It is not possible to load the registers in the Bit Slice by this command.
         */
        if (c->cmd_addr == 0)
        {
            clear_dma_command(h);
            CO_RETURN(c->lc_cmd);
        }

        CO_DMA(c->lc_cmd, ND_DMA_FROM_MEMORY, c->cmd_addr, &c->sw[0], 2);
        c->cmd_first = (uint16_t)(c->sw[0] & 0x00FFu);
        c->cmd_num = (uint16_t)(c->sw[1] & 0x00FFu);

        if (c->cmd == ND_HDLC_CMD_DUMP_REGISTERS)
        {
            if (c->cmd_first == 0 && c->cmd_num == 0)
            {
                for (uint16_t i = 0; i < 16; i++)
                    h->mbuf[i] = i; /* Basic register index for bit slice */
                CO_DMA(c->lc_cmd, ND_DMA_TO_MEMORY, c->cmd_addr + 2u, h->mbuf, 16);
            }
            else
            {
                /* nd100x writes register first+i for each i < num with first+i < 256,
                 * to consecutive words: one request of that many words. */
                {
                    uint16_t n = c->cmd_num;
                    if ((uint32_t)c->cmd_first + n > 256u)
                        n = (uint16_t)(256u - c->cmd_first);
                    for (uint16_t i = 0; i < n; i++)
                        h->mbuf[i] = h->dma_registers[c->cmd_first + i];
                    c->cmd_num = n;
                }
                CO_DMA(c->lc_cmd, ND_DMA_TO_MEMORY, c->cmd_addr + 2u, h->mbuf, c->cmd_num);
            }
        }
        else
        {
            {
                uint16_t n = c->cmd_num;
                if ((uint32_t)c->cmd_first + n > 256u)
                    n = (uint16_t)(256u - c->cmd_first);
                c->cmd_num = n;
            }
            CO_DMA(c->lc_cmd, ND_DMA_FROM_MEMORY, c->cmd_addr + 2u, h->mbuf, c->cmd_num);
            for (uint16_t i = 0; i < c->cmd_num; i++)
                h->dma_registers[c->cmd_first + i] = h->mbuf[i];
        }

        clear_dma_command(h);
        CO_RETURN(c->lc_cmd);
    }

    CO_END(c->lc_cmd);
}

/* ------------------------------------------------------------------------ *
 * Job runner
 * ------------------------------------------------------------------------ */

static void co_reset(nd_hdlc *h)
{
    uint8_t *p = (uint8_t *)&h->co;
    for (size_t i = 0; i < sizeof(h->co); i++)
        p[i] = 0;
}

static uint32_t rx_queued_bytes(const nd_hdlc *h)
{
    uint32_t n = 0;
    for (uint8_t i = 0; i < h->rx_q_count; i++)
        n += h->rx_queue[(h->rx_q_head + i) % ND_HDLC_RX_QUEUE_FRAMES].len;
    return n;
}

static void rx_pop(nd_hdlc *h)
{
    if (h->rx_q_count == 0)
        return;
    h->rx_q_head = (uint8_t)((h->rx_q_head + 1u) % ND_HDLC_RX_QUEUE_FRAMES);
    h->rx_q_count--;
}

/* The receive job has ended (done or given up). nd100x sets the delay before
 * the next look at its buffer after every pass with data in it. */
static void rx_job_ended(nd_hdlc *h, bool consumed)
{
    if (consumed)
        rx_pop(h);
    h->rx_consumed = false;

    /* Adaptive delay: process faster when the queue has a backlog */
    uint32_t avail = rx_queued_bytes(h);
    if (avail > 32768u)
        h->rx_process_delay = 50; /* >32KB queued: minimal delay */
    else if (avail > 8192u)
        h->rx_process_delay = 200; /* >8KB queued: reduced delay */
    else
        h->rx_process_delay = 500; /* Low queue: normal delay */
}

/* End the current job. fault: it stopped on a bus error or an abort. */
static void job_end(nd_hdlc *h, bool fault)
{
    const uint8_t job = h->job;
    const bool consumed = h->rx_consumed;
    uint32_t was;

    if (job == JOB_COMMAND && fault)
        clear_dma_command(h);
    h->job_wait_dma = false;
    h->job_wait_host = false;
    h->job_fault = false;
    co_reset(h);

    if (job == JOB_RECEIVE)
        rx_job_ended(h, consumed || fault);
    if (job == JOB_TRANSMIT)
        h->dma_wait_ticks = -1; /* send_all done (or given up): disable */

    was = HDLC_LOCK(h);
    h->job = JOB_NONE;
    h->job_abort = false;       /* it was meant for this job */
    HDLC_UNLOCK(h, was);
}

static int job_run(nd_hdlc *h)
{
    switch (h->job)
    {
    case JOB_COMMAND:
        return co_command(h);
    case JOB_RECEIVE:
        return co_receive_frame(h);
    case JOB_TRANSMIT:
        return co_send_all_buffers(h);
    default:
        return CO_DONE;
    }
}

/* Run the current job until it waits or ends. No request of it is in the engine.
 * @return true if it has ended. */
static bool job_slice(nd_hdlc *h)
{
    int r;

    if (h->job_abort)
    {
        job_end(h, true);
        return true;
    }
    r = job_run(h);
    if (r == CO_WAIT && h->job_wait_dma)
        return false;           /* the completion goes on, or ends an aborted job */
    if (h->job_fault || h->job_abort)
        job_end(h, true);
    else if (r == CO_DONE)
        job_end(h, false);
    else
        return false;           /* waiting for the host */
    return true;
}

/* The current job, then queued commands. */
static void job_step(nd_hdlc *h)
{
    if (h->job != JOB_NONE && !job_slice(h))
        return;
    pump_commands(h);
}

static void pump_commands(nd_hdlc *h)
{
    while (h->job == JOB_NONE)
    {
        nd_hdlc_cmd_entry e;
        uint32_t          was;

        if (nd_look_8(&h->cmd_q_count) == 0)
            return;
        was = HDLC_LOCK(h);
        if (h->cmd_q_count == 0)        /* a clear came first */
        {
            HDLC_UNLOCK(h, was);
            return;
        }
        e = h->cmd_queue[h->cmd_q_head];
        h->cmd_q_head = (uint8_t)((h->cmd_q_head + 1u) % ND_HDLC_CMD_QUEUE);
        h->cmd_q_count--;
        h->job = JOB_COMMAND;   /* from here on a clear calls it off */
        HDLC_UNLOCK(h, was);

        co_reset(h);
        h->co.cmd = e.cmd;
        h->co.cmd_addr = e.address;
        (void)job_slice(h);
    }
}

static void dma_complete(void *requester, nd_dma_request *req)
{
    nd_hdlc *h = (nd_hdlc *)requester;
    h->job_wait_dma = false;

    if (req->error && !h->job_abort)
    {
        /* Not in nd100x (its memory never fails): stop the job, do not invent data. */
        h->bus_errors++;
        h->last_bus_error_addr = req->mem_addr + req->words_moved;
        h->dma_fault = true;
        job_end(h, true);
        pump_commands(h);
        return;
    }

    job_step(h);
}

/* Receiver or transmitter: may it start its job now? Not while a command waits:
 * the ND may have cleared the card and given a new list since the start of this
 * tick, and the job would go on with the old one. */
static bool take_turn(nd_hdlc *h, uint8_t job)
{
    const uint32_t was = HDLC_LOCK(h);
    const bool     ok  = h->job == JOB_NONE && h->cmd_q_count == 0;

    if (ok)
    {
        co_reset(h);
        h->job = job;
    }
    HDLC_UNLOCK(h, was);
    return ok;
}

/* ------------------------------------------------------------------------ *
 * Entry points
 * ------------------------------------------------------------------------ */

void hdlc_dma_init(nd_hdlc *h)
{
    /* nd100x dma_engine_init: parameters zero, sender stopped, wait disabled */
    dcb_clear(&h->tx_dcb);
    dcb_clear(&h->rx_dcb);
    h->dma_sender_state = DMA_SENDER_STOPPED;
    h->dma_wait_ticks = -1;
    h->dma_enabled = false;
    h->job = JOB_NONE;
    co_reset(h);
}

void hdlc_dma_command(nd_hdlc *h, uint8_t cmd, uint32_t address)
{
    if (cmd == ND_HDLC_CMD_DEVICE_CLEAR && h->job == JOB_NONE && h->cmd_q_count == 0)
    {
        /* What the registers show of it is done at once, as in nd100x: the
         * register writes that follow must not be undone by it a tick later. */
        hdlc_sig_reset(h);
        h->dma_command = 0;
        cmd = CMD_CLEAR_LISTS;
    }
    if (h->cmd_q_count >= ND_HDLC_CMD_QUEUE)
    {
        h->cmd_queue_overflow++;
        return;
    }
    nd_hdlc_cmd_entry *e =
        &h->cmd_queue[(h->cmd_q_head + h->cmd_q_count) % ND_HDLC_CMD_QUEUE];
    e->cmd = cmd;
    e->address = address;
    h->cmd_q_count++;           /* carried out by the next tick */
}

void hdlc_dma_abort_job(nd_hdlc *h)
{
    if (h->cmd_q_count > 0)
    {
        h->cmds_dropped += h->cmd_q_count;
        h->cmd_q_count = 0;
        h->cmd_q_head = 0;
    }

    if (h->job == JOB_NONE)
        return;

    /* From here on the job changes no register, sends no frame and moves no
     * word more (dma_start); the disc side ends it. */
    if (!h->job_abort)
        h->jobs_aborted++;
    h->job_abort = true;
}

void hdlc_dma_tick(nd_hdlc *h)
{
    const int32_t elapsed   = (int32_t)nd_hal_elapsed(h->base.hal, h->base.ctx, &h->last_tick);
    const bool    no_delay  = h->rx_process_delay <= 0;

    /* A transmit pass waiting for the host: offer the frame again. */
    if (h->job != JOB_NONE && h->job_wait_host)
    {
        h->job_wait_host = false;
        job_step(h);
    }
    pump_commands(h);

    /* RX MUST tick BEFORE TX so that incoming ACKs (RR frames) are delivered
     * to SINTRAN before SINTRAN's T1 timer fires and triggers retransmissions. */

    /* --- dma_rx_tick: one frame per pass, with a delay between passes --- */
    /* A delay that a job set in this tick has not had the time before it. */
    if (h->rx_process_delay > 0)
    {
        h->rx_process_delay -= no_delay ? 1 : elapsed;
    }
    else if (h->rx_q_count > 0 && take_turn(h, JOB_RECEIVE))
    {
        job_step(h);                    /* the job looks at the enable bit itself */
    }

    /* --- dma_tx_tick --- */
    if (h->dma_sender_state == DMA_SENDER_BLOCK_READY_TO_SEND)
    {
        const uint32_t was = HDLC_LOCK(h);
        bool           go  = false;

        if ((h->ttc & ND_HDLC_TTC_TRANSMITTER_ENABLED) && (h->ttc & ND_HDLC_TTC_ENABLE_TX_DMA))
        {
            if (h->dma_wait_ticks > 0)
                h->dma_wait_ticks = (int32_t)nd_ticks_left((uint32_t)h->dma_wait_ticks, (uint32_t)elapsed);
            /* No clear can come between the enable bits and this. */
            go = h->dma_wait_ticks == 0 && take_turn(h, JOB_TRANSMIT);
        }
        HDLC_UNLOCK(h, was);
        if (go)
            job_step(h);
    }
}

ND_UNLOCKED_LOOK bool nd_hdlc_has_work(const nd_hdlc *h)
{
    if (h == NULL || h->job != JOB_NONE)
        return false;                   /* a job waits for its DMA or for the host */
    return h->cmd_q_count != 0 ||
           (h->dma_sender_state == DMA_SENDER_BLOCK_READY_TO_SEND && h->dma_wait_ticks >= 0 &&
            (h->ttc & ND_HDLC_TTC_TRANSMITTER_ENABLED) && (h->ttc & ND_HDLC_TTC_ENABLE_TX_DMA));
}

bool nd_hdlc_idle(const nd_hdlc *h)
{
    return h != NULL && h->job == JOB_NONE && h->cmd_q_count == 0;
}
