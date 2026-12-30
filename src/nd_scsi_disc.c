/**************************************************************************
** MICROPOLIS 1375 (ND) SCSI DISC - see nd_scsi_disc.h                   **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_scsi_disc.h"

#include <stddef.h>

#include "nd_scsi_bytes.h"

/* Commands. */
#define SC_TEST_UNIT_READY    0x00u
#define SC_REQUEST_SENSE      0x03u
#define SC_FORMAT_UNIT        0x04u
#define SC_REASSIGN_BLOCKS    0x07u
#define SC_READ_6             0x08u
#define SC_WRITE_6            0x0Au
#define SC_SEEK_6             0x0Bu
#define SC_INIT_DRIVE_PARAMS  0x0Cu     /* Micropolis' own */
#define SC_INQUIRY            0x12u
#define SC_MODE_SELECT_6      0x15u
#define SC_RESERVE_6          0x16u
#define SC_MODE_SENSE_6       0x1Au
#define SC_START_STOP_UNIT    0x1Bu
#define SC_RECEIVE_DIAGNOSTIC 0x1Cu
#define SC_SEND_DIAGNOSTIC    0x1Du
#define SC_READ_CAPACITY      0x25u
#define SC_READ_10            0x28u
#define SC_WRITE_10           0x2Au
#define SC_VERIFY_10          0x2Fu
#define SC_WRITE_BUFFER       0x3Bu
#define SC_READ_BUFFER        0x3Cu

/* Sense keys and the additional sense codes that go with them. */
#define SK_NOT_READY       0x02u
#define SK_MEDIUM_ERROR    0x03u
#define SK_ILLEGAL_REQUEST 0x05u
#define SK_UNIT_ATTENTION  0x06u
#define SK_DATA_PROTECT    0x07u
#define SK_MISCOMPARE      0x0Eu
#define ASC_NOT_READY      0x04u
#define ASC_WRITE_ERROR    0x0Cu
#define ASC_READ_ERROR     0x11u
#define ASC_MISCOMPARE     0x1Du
#define ASC_BAD_COMMAND    0x20u
#define ASC_BAD_BLOCK      0x21u
#define ASC_BAD_FIELD      0x24u
#define ASC_BAD_LUN        0x25u
#define ASC_WRITE_PROTECT  0x27u
#define ASC_POWER_ON       0x29u

#define INQUIRY_BYTES        56u
#define SHORT_SENSE_BYTES    4u
#define BUFFER_HEADER_BYTES  4u
#define DEFECT_HEADER_BYTES  4u
#define LAST_LBA             (ND_SCSI_DISC_BLOCKS - 1u)

/* Page length bytes of the mode pages 1 to 4 (Appendix B, "Page Length"). */
static const uint8_t PAGE_LENGTH[ND_SCSI_DISC_PAGES] = {0x06, 0x0A, 0x16, 0x12};

/* ---- answers ------------------------------------------------------------ */

static void set_sense(nd_scsi_disc *d, uint8_t key, uint8_t code)
{
    clear_bytes(d->sense, sizeof d->sense);
    d->sense[0] = 0x70;                 /* current error, extended sense */
    d->sense[2] = key;
    d->sense[7] = 0x0A;                 /* ten more bytes follow */
    d->sense[12] = code;
}

static void finish(nd_scsi_disc *d, uint8_t status)
{
    d->work = ND_SCSI_DISC_IDLE;
    nd_scsi_target_finish(&d->target, status);
}

static void check(nd_scsi_disc *d, uint8_t key, uint8_t code)
{
    set_sense(d, key, code);
    finish(d, ND_SCSI_CHECK_CONDITION);
}

/** An error in one block: the sense data names it (byte 0 bit 7 = "valid", and
 *  the block number in bytes 3 to 6). */
static void check_block(nd_scsi_disc *d, uint8_t key, uint8_t code)
{
    set_sense(d, key, code);
    d->sense[0] |= 0x80u;
    put_32(&d->sense[3], d->lba);
    finish(d, ND_SCSI_CHECK_CONDITION);
}

/** Sends the first length bytes of list; then GOOD. */
static void reply(nd_scsi_disc *d, uint32_t length)
{
    d->work = ND_SCSI_DISC_REPLY;
    nd_scsi_target_send(&d->target, d->list, length);
}

static bool media(const nd_scsi_disc *d, bool *read_only)
{
    uint64_t size = 0;
    bool attached = false;

    *read_only = false;
    return d->storage->dev->info &&
           d->storage->dev->info(d->storage->dev->ctx, d->unit, &size, read_only,
                                 &attached) &&
           attached;
}

/** The disc is there. Without one: NOT READY. A real 1375 always has its
 *  platters; a card without an image file in this place has not. */
static bool ready(nd_scsi_disc *d)
{
    bool read_only;

    if (media(d, &read_only))
    {
        return true;
    }
    check(d, SK_NOT_READY, ASC_NOT_READY);
    return false;
}

/** The disc is there and may be written. */
static bool writable(nd_scsi_disc *d)
{
    bool read_only;

    if (!ready(d))
    {
        return false;
    }
    (void)media(d, &read_only);
    if (read_only)
    {
        check(d, SK_DATA_PROTECT, ASC_WRITE_PROTECT);
    }
    return !read_only;
}

/* ---- blocks ------------------------------------------------------------- */

static void storage_done(void *requester, nd_storage_request *req);

static void start_block(nd_scsi_disc *d, nd_storage_op op)
{
    nd_storage_request *r = &d->request;

    r->op = op;
    r->unit = d->unit;
    r->position = (uint64_t)d->lba * ND_SCSI_DISC_BLOCK_BYTES;
    r->buffer = d->sector;
    r->byte_count = ND_SCSI_DISC_BLOCK_BYTES;
    r->requester = d;
    r->on_complete = storage_done;
    d->request_runs = true;
    if (!nd_storage_submit(d->storage, r))
    {
        d->request_runs = false;
        check_block(d, SK_MEDIUM_ERROR,
                    op == ND_STORAGE_READ_BLOCK ? ASC_READ_ERROR : ASC_WRITE_ERROR);
    }
}

static void next_read(nd_scsi_disc *d)
{
    if (d->blocks_left == 0)
    {
        finish(d, ND_SCSI_GOOD);
        return;
    }
    start_block(d, ND_STORAGE_READ_BLOCK);
}

static void next_write(nd_scsi_disc *d)
{
    if (d->blocks_left == 0)
    {
        finish(d, ND_SCSI_GOOD);
        return;
    }
    nd_scsi_target_receive(&d->target, d->sector, ND_SCSI_DISC_BLOCK_BYTES);
}

static void next_verify(nd_scsi_disc *d)
{
    if (d->blocks_left == 0)
    {
        finish(d, ND_SCSI_GOOD);
    }
    else if (d->work == ND_SCSI_DISC_COMPARE)
    {
        /* Into the drive's own buffer: the sector buffer is for the disc's side
         * of the comparison. WRITE BUFFER's data is gone then, as on a drive
         * whose buffer all data passes through. */
        nd_scsi_target_receive(&d->target, d->buffer, ND_SCSI_DISC_BLOCK_BYTES);
    }
    else
    {
        start_block(d, ND_STORAGE_READ_BLOCK);
    }
}

/** A block of the disc is in for VERIFY. @return false if it is not the block
 *  the card sent; the command is over then. */
static bool block_verified(nd_scsi_disc *d)
{
    uint32_t i;

    if (d->work == ND_SCSI_DISC_COMPARE)
    {
        for (i = 0; i < ND_SCSI_DISC_BLOCK_BYTES; i++)
        {
            if (d->sector[i] != d->buffer[i])
            {
                check_block(d, SK_MISCOMPARE, ASC_MISCOMPARE);
                return false;
            }
        }
    }
    return true;
}

static void run_command(nd_scsi_disc *d);

static void storage_done(void *requester, nd_storage_request *req)
{
    nd_scsi_disc *d = (nd_scsi_disc *)requester;

    d->request_runs = false;
    if (d->request_dropped)
    {
        /* The command this block was for is gone (reset or ABORT). A new one
         * may have come meanwhile; the sector buffer is free for it now. */
        d->request_dropped = false;
        if (d->command_waits)
        {
            d->command_waits = false;
            run_command(d);
        }
        return;
    }
    if (req->error)
    {
        check_block(d, SK_MEDIUM_ERROR,
                    d->work == ND_SCSI_DISC_WRITE ? ASC_WRITE_ERROR : ASC_READ_ERROR);
        return;
    }
    if (!block_verified(d))
    {
        return;
    }
    d->lba++;
    d->blocks_left--;
    if (d->work == ND_SCSI_DISC_READ)
    {
        nd_scsi_target_send(&d->target, d->sector, ND_SCSI_DISC_BLOCK_BYTES);
    }
    else if (d->work != ND_SCSI_DISC_WRITE)
    {
        next_verify(d);
    }
    else
    {
        next_write(d);
    }
}

/** Every command that goes through blocks, one after the other. */
static void command_blocks(nd_scsi_disc *d, nd_scsi_disc_work work)
{
    const bool write = work == ND_SCSI_DISC_WRITE;
    const uint8_t *cdb = d->target.cdb;
    bool read_only;

    if (cdb[0] == SC_READ_6 || cdb[0] == SC_WRITE_6)
    {
        d->lba = get_24(&cdb[1]) & 0x1FFFFFu;
        d->blocks_left = cdb[4] ? cdb[4] : 256u;
    }
    else
    {
        d->lba = get_32(&cdb[2]);
        d->blocks_left = get_16(&cdb[7]);
    }
    if (!ready(d))
    {
        return;
    }
    if (d->lba > LAST_LBA || d->blocks_left > ND_SCSI_DISC_BLOCKS - d->lba)
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_BLOCK);
        return;
    }
    (void)media(d, &read_only);
    if (write && read_only)
    {
        check(d, SK_DATA_PROTECT, ASC_WRITE_PROTECT);
        return;
    }
    d->work = work;
    if (write)
    {
        next_write(d);
    }
    else if (work == ND_SCSI_DISC_READ)
    {
        next_read(d);
    }
    else
    {
        next_verify(d);
    }
}

/* ---- mode pages --------------------------------------------------------- */

/**
 * The default values of a page. Pages 1 and 2 are Appendix B's. Pages 3 and 4
 * describe the image - 18 sectors of 1024 bytes - and not the drive's own
 * 36 x 512 format, since a block's place in the file follows from them.
 */
static void default_page(uint32_t page, uint8_t *out)
{
    clear_bytes(out, ND_SCSI_DISC_PAGE_BYTES);
    out[0] = (uint8_t)page;
    out[1] = PAGE_LENGTH[page - 1u];
    switch (page)
    {
    case 1:                             /* error recovery */
        out[2] = 0x20;                  /* TB: send a bad block anyway */
        out[3] = 10;                    /* retries */
        out[4] = 11;                    /* correction span */
        break;
    case 2:                             /* disconnect and reconnect */
        put_16(&out[4], 5);             /* bus inactivity limit */
        break;
    case 3:                             /* format */
        put_16(&out[2], ND_SCSI_DISC_CYLINDERS * ND_SCSI_DISC_HEADS);
        put_16(&out[10], ND_SCSI_DISC_SECTORS);
        put_16(&out[12], ND_SCSI_DISC_BLOCK_BYTES);
        break;
    default:                            /* 4: geometry */
        put_24(&out[2], ND_SCSI_DISC_CYLINDERS);
        out[5] = ND_SCSI_DISC_HEADS;
        break;
    }
}

/** What MODE SELECT may change: ones in those bits (Appendix B, CHANGEABLE). */
static void changeable_page(uint32_t page, uint8_t *out)
{
    clear_bytes(out, ND_SCSI_DISC_PAGE_BYTES);
    out[0] = (uint8_t)page;
    out[1] = PAGE_LENGTH[page - 1u];
    switch (page)
    {
    case 1:
        out[2] = 0x3F;                  /* TB, RC, EER, PER, DTE, DCR */
        out[3] = 0xFF;                  /* retries */
        out[4] = 0xFF;                  /* correction span */
        break;
    case 2:
        put_16(&out[4], 0xFFFF);        /* bus inactivity limit */
        break;
    case 3:
        put_16(&out[4], 0xFFFF);        /* alternate sectors per zone */
        put_16(&out[8], 0xFFFF);        /* alternate tracks per volume */
        put_16(&out[10], 0xFFFF);       /* sectors per track */
        put_16(&out[12], 0xFFFF);       /* bytes per sector */
        put_16(&out[16], 0xFFFF);       /* track skew */
        put_16(&out[18], 0xFFFF);       /* cylinder skew */
        break;
    default:
        put_24(&out[2], 0xFFFFFF);      /* cylinders */
        out[5] = 0xFF;                  /* heads */
        break;
    }
}

/**
 * MODE SENSE: header, block descriptor, pages in rising order.
 *
 * DISK-MM's FORMAT-INITIALIZE reads page 3F and takes the sectors per track from
 * byte 42 and the heads from byte 61 of the answer, so the order and the page
 * lengths matter. The answer's first byte is the whole length, and the number
 * of blocks is the LAST block number: that is how the answer SINTRAN is known
 * to accept looks.
 */
static void command_mode_sense(nd_scsi_disc *d)
{
    const uint8_t *cdb = d->target.cdb;
    const uint32_t page = cdb[2] & 0x3Fu;
    const uint32_t control = cdb[2] >> 6;
    const uint32_t first = (page == 0x3Fu) ? 1u : page;
    const uint32_t last = (page == 0x3Fu) ? ND_SCSI_DISC_PAGES : page;
    uint32_t at = 12;
    uint32_t p;

    if (first < 1u || last > ND_SCSI_DISC_PAGES)
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_FIELD);
        return;
    }
    clear_bytes(d->list, sizeof d->list);
    d->list[3] = 8;                     /* one block descriptor */
    put_24(&d->list[5], LAST_LBA);
    put_24(&d->list[9], ND_SCSI_DISC_BLOCK_BYTES);
    for (p = first; p <= last; p++)
    {
        uint8_t *out = &d->list[at];
        switch (control)
        {
        case 1:
            changeable_page(p, out);
            break;
        case 2:
            default_page(p, out);
            break;
        case 3:
            copy_bytes(out, d->mode_saved[p - 1u], ND_SCSI_DISC_PAGE_BYTES);
            break;
        default:
            copy_bytes(out, d->mode_now[p - 1u], ND_SCSI_DISC_PAGE_BYTES);
            break;
        }
        at += 2u + PAGE_LENGTH[p - 1u];
    }
    d->list[0] = (uint8_t)at;
    reply(d, smaller(at, cdb[4]));
}

/** The whole MODE SELECT list is in: take over what may be changed. The block
 *  descriptor's block length is not taken: the image has 1024-byte blocks. */
static void apply_mode_list(nd_scsi_disc *d)
{
    const uint32_t length = d->target.cdb[4];
    uint32_t at;

    if (length < 4u)
    {
        return;
    }
    at = 4u + d->list[3];
    while (at + 2u <= length)
    {
        const uint32_t page = d->list[at] & 0x3Fu;
        const uint32_t given = d->list[at + 1u];

        if (page >= 1u && page <= ND_SCSI_DISC_PAGES)
        {
            uint8_t mask[ND_SCSI_DISC_PAGE_BYTES];
            uint8_t *now = d->mode_now[page - 1u];
            const uint32_t end = 2u + smaller(given, PAGE_LENGTH[page - 1u]);
            uint32_t k;

            changeable_page(page, mask);
            for (k = 2; k < end && at + k < length; k++)
            {
                now[k] = (uint8_t)((now[k] & ~mask[k]) | (d->list[at + k] & mask[k]));
            }
        }
        at += 2u + given;
    }
}

/* ---- the other commands ------------------------------------------------- */

static void command_inquiry(nd_scsi_disc *d)
{
    uint8_t *r = d->list;

    if (d->target.cdb[2] != 0)
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_FIELD);
        return;
    }
    clear_bytes(r, INQUIRY_BYTES);
    r[2] = 0x05;
    r[3] = 0x01;                        /* CCS answer format */
    r[4] = INQUIRY_BYTES - 4u;
    copy_text(&r[8], "NDMICROP", 8);
    copy_text(&r[16], "1375            ", 16);
    copy_text(&r[32], "B0C ", 4);
    /* INQUIRY always answers, also without a disc: SCSI-2 7.2.5. */
    reply(d, smaller(INQUIRY_BYTES, d->target.cdb[4]));
}

/** Self test results: all good. SEND DIAGNOSTIC with the self test bit has
 *  nothing to send, and is GOOD. */
static void command_diagnostic(nd_scsi_disc *d)
{
    const uint8_t *cdb = d->target.cdb;
    const bool send = cdb[0] == SC_SEND_DIAGNOSTIC;

    if (send && (cdb[1] & 0x04u))
    {
        finish(d, ND_SCSI_GOOD);
        return;
    }
    clear_bytes(d->list, 8);
    d->list[1] = 6;
    reply(d, smaller(get_16(&cdb[3]), send ? 8u : 7u));
}

/** READ BUFFER and WRITE BUFFER, mode 0: a four-byte header, then the drive's
 *  buffer memory. Never the medium. */
static void command_buffer(nd_scsi_disc *d)
{
    const uint8_t *cdb = d->target.cdb;
    uint32_t length = get_24(&cdb[6]);
    const uint32_t whole = BUFFER_HEADER_BYTES + ND_SCSI_DISC_BUFFER_BYTES;

    if ((cdb[1] & 7u) != 0 || (cdb[0] == SC_WRITE_BUFFER && length > whole))
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_FIELD);
        return;
    }
    length = smaller(length, whole);
    d->rest = length > BUFFER_HEADER_BYTES ? length - BUFFER_HEADER_BYTES : 0u;
    length = smaller(length, BUFFER_HEADER_BYTES);
    if (cdb[0] == SC_READ_BUFFER)
    {
        d->list[0] = 0;
        put_24(&d->list[1], ND_SCSI_DISC_BUFFER_BYTES);
        d->work = ND_SCSI_DISC_BUFFER_OUT;
        nd_scsi_target_send(&d->target, d->list, length);
    }
    else
    {
        d->work = ND_SCSI_DISC_BUFFER_IN;
        nd_scsi_target_receive(&d->target, d->list, length);
    }
}

/**
 * FORMAT UNIT leaves the blocks as they are: a formatted disc's contents are
 * not defined, and an image has no track marks to write.
 * The current mode pages become the saved ones; DISK-MM compares the saved
 * values after a format with what it asked for.
 */
static void format_done(nd_scsi_disc *d)
{
    /* A list of bad places after the header: the drive has none, and this
     * would lose what the program sent. Refused, not ignored. */
    if ((d->target.cdb[1] & 0x10u) && get_16(&d->list[2]) != 0)
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_FIELD);
        return;
    }
    copy_bytes(&d->mode_saved[0][0], &d->mode_now[0][0], sizeof d->mode_saved);
    finish(d, ND_SCSI_GOOD);
}

/**
 * REASSIGN BLOCKS, the header is in: two bytes of nothing, then the length of
 * the block numbers that follow, four bytes each.
 */
static void reassign_list(nd_scsi_disc *d)
{
    d->rest = get_16(&d->list[2]);
    if (d->rest % 4u != 0 || d->rest > sizeof d->list)
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_FIELD);
        return;
    }
    if (d->rest == 0)
    {
        finish(d, ND_SCSI_GOOD);
        return;
    }
    d->work = ND_SCSI_DISC_REASSIGN_LIST;
    nd_scsi_target_receive(&d->target, d->list, d->rest);
}

/**
 * REASSIGN BLOCKS, the numbers are in. The drive gives each block a new place on
 * the platters; its number stays. An image has no bad places and only one place
 * for each number, so no block moves, and each keeps its data (the standard
 * lets the drive choose what the block holds afterwards).
 */
static void reassign_done(nd_scsi_disc *d)
{
    uint32_t at;

    for (at = 0; at < d->rest; at += 4u)
    {
        d->lba = get_32(&d->list[at]);
        if (d->lba > LAST_LBA)
        {
            check_block(d, SK_ILLEGAL_REQUEST, ASC_BAD_BLOCK);
            return;
        }
    }
    finish(d, ND_SCSI_GOOD);
}

static void run_command(nd_scsi_disc *d)
{
    const uint8_t *cdb = d->target.cdb;

    /* Only unit 0 exists. These three answer for any unit, as SCSI asks. */
    if (nd_scsi_target_lun(&d->target) != 0 && cdb[0] != SC_REQUEST_SENSE &&
        cdb[0] != SC_INQUIRY && cdb[0] != SC_TEST_UNIT_READY)
    {
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_LUN);
        return;
    }

    switch (cdb[0])
    {
    case SC_TEST_UNIT_READY:
    case SC_START_STOP_UNIT:
        if (ready(d))
        {
            finish(d, ND_SCSI_GOOD);
        }
        break;
    case SC_RESERVE_6:                  /* the card is the only initiator */
        finish(d, ND_SCSI_GOOD);
        break;
    case SC_REQUEST_SENSE:
        /* All eighteen, as a real drive sent them to SINTRAN, or as many as the
         * card has room for. No room given means four bytes: the rule of the
         * first SCSI standard, X3.131-1986. */
        copy_bytes(d->list, d->sense, ND_SCSI_SENSE_BYTES);
        reply(d, cdb[4] ? smaller(ND_SCSI_SENSE_BYTES, cdb[4]) : SHORT_SENSE_BYTES);
        break;
    case SC_INQUIRY:
        command_inquiry(d);
        break;
    case SC_READ_CAPACITY:
        put_32(&d->list[0], LAST_LBA);
        put_32(&d->list[4], ND_SCSI_DISC_BLOCK_BYTES);
        reply(d, 8);
        break;
    case SC_READ_6:
    case SC_READ_10:
        command_blocks(d, ND_SCSI_DISC_READ);
        break;
    case SC_WRITE_6:
    case SC_WRITE_10:
        command_blocks(d, ND_SCSI_DISC_WRITE);
        break;
    case SC_SEEK_6:
        if (!ready(d))
        {
            break;
        }
        if ((get_24(&cdb[1]) & 0x1FFFFFu) > LAST_LBA)
        {
            check(d, SK_ILLEGAL_REQUEST, ASC_BAD_BLOCK);
            break;
        }
        finish(d, ND_SCSI_GOOD);
        break;
    case SC_VERIFY_10:
        /* Bit 1, "byte check": the card sends the data the disc should have. */
        command_blocks(d, (cdb[1] & 0x02u) ? ND_SCSI_DISC_COMPARE : ND_SCSI_DISC_VERIFY);
        break;
    case SC_INIT_DRIVE_PARAMS:          /* eight bytes, for older controllers */
        d->work = ND_SCSI_DISC_REPLY;
        nd_scsi_target_receive(&d->target, d->list, 8);
        break;
    case SC_MODE_SELECT_6:
        d->work = ND_SCSI_DISC_MODE_LIST;
        nd_scsi_target_receive(&d->target, d->list, cdb[4]);
        break;
    case SC_MODE_SENSE_6:
        command_mode_sense(d);
        break;
    case SC_FORMAT_UNIT:
        if (!ready(d))
        {
            break;
        }
        d->work = ND_SCSI_DISC_FORMAT;
        nd_scsi_target_receive(&d->target, d->list,
                               (cdb[1] & 0x10u) ? DEFECT_HEADER_BYTES : 0u);
        break;
    case SC_REASSIGN_BLOCKS:
        if (!writable(d))
        {
            break;
        }
        d->work = ND_SCSI_DISC_REASSIGN_HEAD;
        nd_scsi_target_receive(&d->target, d->list, DEFECT_HEADER_BYTES);
        break;
    case SC_RECEIVE_DIAGNOSTIC:
    case SC_SEND_DIAGNOSTIC:
        command_diagnostic(d);
        break;
    case SC_READ_BUFFER:
    case SC_WRITE_BUFFER:
        command_buffer(d);
        break;
    default:
        check(d, SK_ILLEGAL_REQUEST, ASC_BAD_COMMAND);
        break;
    }
}

/* ---- calls from the target ---------------------------------------------- */

static void on_command(void *owner)
{
    nd_scsi_disc *d = (nd_scsi_disc *)owner;

    if (d->request_runs)
    {
        d->command_waits = true;        /* storage_done() goes on */
        return;
    }
    run_command(d);
}

static void on_next(void *owner)
{
    nd_scsi_disc *d = (nd_scsi_disc *)owner;
    uint32_t rest;

    switch (d->work)
    {
    case ND_SCSI_DISC_READ:
        next_read(d);
        break;
    case ND_SCSI_DISC_WRITE:
        start_block(d, ND_STORAGE_WRITE_BLOCK);
        break;
    case ND_SCSI_DISC_COMPARE:
        start_block(d, ND_STORAGE_READ_BLOCK);
        break;
    case ND_SCSI_DISC_VERIFY:           /* has no data phase */
    case ND_SCSI_DISC_BUFFER_OUT:
    case ND_SCSI_DISC_BUFFER_IN:
        rest = d->rest;
        d->rest = 0;
        if (rest == 0)
        {
            finish(d, ND_SCSI_GOOD);
        }
        else if (d->work == ND_SCSI_DISC_BUFFER_OUT)
        {
            nd_scsi_target_send(&d->target, d->buffer, rest);
        }
        else
        {
            nd_scsi_target_receive(&d->target, d->buffer, rest);
        }
        break;
    case ND_SCSI_DISC_MODE_LIST:
        apply_mode_list(d);
        finish(d, ND_SCSI_GOOD);
        break;
    case ND_SCSI_DISC_REASSIGN_HEAD:
        reassign_list(d);
        break;
    case ND_SCSI_DISC_REASSIGN_LIST:
        reassign_done(d);
        break;
    case ND_SCSI_DISC_FORMAT:
        format_done(d);
        break;
    case ND_SCSI_DISC_REPLY:
    case ND_SCSI_DISC_IDLE:
    default:
        finish(d, ND_SCSI_GOOD);
        break;
    }
}

static void on_abort(void *owner)
{
    nd_scsi_disc *d = (nd_scsi_disc *)owner;

    d->work = ND_SCSI_DISC_IDLE;
    d->command_waits = false;
    d->request_dropped = d->request_runs;
}

static void on_reset(void *owner)
{
    nd_scsi_disc *d = (nd_scsi_disc *)owner;

    on_abort(owner);
    /* Saved mode values are loaded at power on and at a reset (SCSI-2 8.3.3). */
    copy_bytes(&d->mode_now[0][0], &d->mode_saved[0][0], sizeof d->mode_now);
    set_sense(d, SK_UNIT_ATTENTION, ASC_POWER_ON);
}

static const nd_scsi_target_ops DISC_OPS = {on_command, on_next, on_reset, on_abort};

bool nd_scsi_disc_init(nd_scsi_disc *d, nd_scsi_bus *bus, uint8_t id,
                       const nd_bus_hal *hal, void *hal_ctx,
                       nd_storage_queue *storage, uint8_t unit, uint8_t *buffer)
{
    uint32_t p;

    if (!storage || !storage->dev || !buffer)
    {
        return false;
    }
    clear_bytes((uint8_t *)d, sizeof *d);
    d->storage = storage;
    d->unit = unit;
    d->buffer = buffer;
    clear_bytes(buffer, ND_SCSI_DISC_BUFFER_BYTES);
    for (p = 1; p <= ND_SCSI_DISC_PAGES; p++)
    {
        default_page(p, d->mode_saved[p - 1u]);
    }
    nd_scsi_target_init(&d->target, bus, id, hal, hal_ctx, &DISC_OPS, d);
    on_reset(d);
    return true;
}
