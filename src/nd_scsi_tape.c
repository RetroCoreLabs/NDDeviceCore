/**************************************************************************
** TANDBERG TDC 3600 SCSI STREAMER - see nd_scsi_tape.h                  **
**                                                                       **
** A read or write goes a block at a time: tape, bus, tape, bus. So it   **
** can stop after any block - at a filemark, at the end - by simply not  **
** asking for more, and the controller sees the phase change to STATUS.  **
**                                                                       **
** Every command ends in finish(), which first puts what was written on  **
** the medium: when the ND-100 is told GOOD, it is there.                **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_scsi_tape.h"

#include <stddef.h>

#include "nd_scsi_bytes.h"

/* Commands (9.2). */
#define SC_TEST_UNIT_READY     0x00u
#define SC_REWIND              0x01u
#define SC_REQUEST_BLOCK_ADDR  0x02u
#define SC_REQUEST_SENSE       0x03u
#define SC_READ_BLOCK_LIMITS   0x05u
#define SC_READ                0x08u
#define SC_WRITE               0x0Au
#define SC_SEEK_BLOCK          0x0Cu
#define SC_WRITE_FILEMARK      0x10u
#define SC_SPACE               0x11u
#define SC_INQUIRY             0x12u
#define SC_VERIFY              0x13u
#define SC_RECOVER_BUFFERED    0x14u
#define SC_MODE_SELECT         0x15u
#define SC_RESERVE_UNIT        0x16u
#define SC_RELEASE_UNIT        0x17u
#define SC_ERASE               0x19u
#define SC_MODE_SENSE          0x1Au
#define SC_LOAD_UNLOAD         0x1Bu
#define SC_SEND_DIAGNOSTIC     0x1Du
#define SC_PREVENT_ALLOW       0x1Eu
/* The manual prints these two the other way round (9.3.10, 9.3.23). ND's
 * SCSI-TV, written for this drive, sends them with the standard's meaning, and
 * so does SCSI-2 (7.2.12, 7.2.17). */
#define SC_WRITE_BUFFER        0x3Bu
#define SC_READ_BUFFER         0x3Cu

#define SK_NO_SENSE        0x00u
#define SK_NOT_READY       0x02u
#define SK_MEDIUM_ERROR    0x03u
#define SK_ILLEGAL_REQUEST 0x05u
#define SK_UNIT_ATTENTION  0x06u
#define SK_DATA_PROTECT    0x07u
#define SK_BLANK_CHECK     0x08u
#define SK_VOLUME_OVERFLOW 0x0Du
#define SK_MISCOMPARE      0x0Eu
/* In the same byte as the sense key. */
#define SENSE_FILEMARK     0x80u
#define SENSE_END          0x40u

/* What went wrong: sense byte 14 (error code) in the high half and byte 15
 * (EXERCD) in the low. The names are the manual's (appendix A), without E$. */
#define E_OK    0x0000u
#define E_NCAR  0x0912u     /* no cartridge                     */
#define E_NLOD  0x0913u     /* not loaded                       */
#define E_WEOW  0x0A1Du     /* write: the end is near           */
#define E_WEOM  0x0A1Eu     /* write: the end                   */
#define E_16RW  0x1120u     /* write error                      */
#define E_QRND  0x1415u     /* no such record                   */
#define E_WPRO  0x171Fu     /* write protected                  */
#define E_24RE  0x1922u     /* read error                       */
#define E_FIMK  0x1C0Bu     /* filemark                         */
#define E_COMP  0x1D08u     /* compare error                    */
#define E_BADC  0x2002u     /* bad command block                */
#define E_BADP  0x2003u     /* bad parameter block              */
#define E_ILCM  0x200Du     /* no such command                  */
#define E_INAP  0x2010u     /* not now                          */
#define E_UATT  0x301Cu     /* unit attention                   */
#define E_APPN  0x3301u     /* write in the middle of a tape    */
#define E_RDWR  0x3416u     /* read after write                 */
#define E_REOL  0x3417u     /* read: end of the recorded data   */
#define E_REOP  0x3418u     /* read: end of the tape            */

#define INQUIRY_BYTES        51u
#define MODE_HEADER_BYTES    4u
#define MODE_BLOCK_BYTES     8u
#define MODE_LIST_BYTES      24u
#define SHORT_SENSE_BYTES    4u
#define BUFFER_HEADER_BYTES  4u
#define BUFFER_USABLE_BYTES  65531u     /* 64 KB less the header (9.3.10) */

/** Where the drive announces the end while writing. 9.3.22: from there on it
 *  "will normally be able to write 200 KBytes". */
#define WARNING_BYTES (200u * 1024u)

/** The vendor parameters at power on (9.3.5). Byte 3 is the buffer size in
 *  blocks, byte 8 the normal sense threshold. */
static const uint8_t VENDOR_DEFAULTS[ND_SCSI_TAPE_VENDOR_BYTES] = {
    0x00, 0x02, 0x02, 120, 0x00, 0x00, 0x08, 0x08, 0x00, 0x04, 0x00, 0x00};
#define VENDOR_SENSE_THRESHOLD 8u

/* ---- how a command ends ------------------------------------------------- */

/** Extended sense (9.3.14.2). key_and_flags is byte 2. */
static void set_sense(nd_scsi_tape *d, uint8_t key_and_flags, uint16_t error)
{
    uint8_t *s = d->sense;

    clear_bytes(s, ND_SCSI_TAPE_SENSE_BYTES);
    s[0] = 0x70;
    s[2] = key_and_flags;
    s[7] = 17;                          /* bytes after this one */
    put_16(&s[14], error);
    put_24(&s[16], d->block_counter);
    put_16(&s[19], d->filemark_counter);
}

static void finish(nd_scsi_tape *d, uint8_t status)
{
    d->status = status;
    d->work = ND_SCSI_TAPE_FINISH;
    nd_tape_start(&d->tape, ND_TAPE_FLUSH, 0, NULL);
}

static void good(nd_scsi_tape *d)
{
    finish(d, ND_SCSI_GOOD);
}

static void check(nd_scsi_tape *d, uint8_t key_and_flags, uint16_t error)
{
    set_sense(d, key_and_flags, error);
    finish(d, ND_SCSI_CHECK_CONDITION);
}

/** The same with the number of blocks that did not go (the residue). */
static void check_left(nd_scsi_tape *d, uint8_t key_and_flags, uint16_t error, uint32_t left)
{
    set_sense(d, key_and_flags, error);
    d->sense[0] |= 0x80;                /* the information bytes are valid */
    put_32(&d->sense[3], left);
    finish(d, ND_SCSI_CHECK_CONDITION);
}

static void refuse(nd_scsi_tape *d, uint16_t error)
{
    check(d, SK_ILLEGAL_REQUEST, error);
}

/** Sends the first length bytes of list; then GOOD. */
static void reply(nd_scsi_tape *d, uint32_t length)
{
    d->work = ND_SCSI_TAPE_REPLY;
    nd_scsi_target_send(&d->target, d->list, length);
}

/* ---- the cartridge ------------------------------------------------------ */

/** The counters start again when the drive changes to reading or writing. */
static void enter_mode(nd_scsi_tape *d, nd_scsi_tape_mode mode)
{
    if (mode != d->mode && mode != ND_SCSI_TAPE_POSITIONS)
    {
        d->block_counter = 0;
        d->filemark_counter = 0;
    }
    d->mode = mode;
}

static void to_start(nd_scsi_tape *d)
{
    nd_tape_rewind(&d->tape, false);
    d->written = false;
    d->warned = false;
    d->mode = ND_SCSI_TAPE_POSITIONS;
}

/** Looks what is in the drive. A cartridge that comes in is loaded by itself,
 *  and the next command gets UNIT ATTENTION (8.6.2). */
static void look_for_cartridge(nd_scsi_tape *d)
{
    uint64_t size;
    bool read_only;
    const bool there = nd_tape_media(&d->tape, &size, &read_only);
    const uint32_t was = nd_hal_lock(d->target.hal, d->target.hal_ctx);
    const bool swapped = d->swapped;

    d->swapped = false;
    nd_hal_unlock(d->target.hal, d->target.hal_ctx, was);

    if (there && d->cartridge && !swapped && size == d->tape.size &&
        read_only == d->tape.read_only)
    {
        return;
    }
    if (there)
    {
        nd_tape_load(&d->tape, size, read_only);
        to_start(d);
        d->unit_attention = true;
        d->write_error = false;
    }
    else if (d->cartridge)
    {
        nd_tape_load(&d->tape, 0, false);
    }
    d->cartridge = there;
    d->loaded = there;
}

static bool ready(nd_scsi_tape *d)
{
    if (!d->cartridge || !d->loaded)
    {
        check(d, SK_NOT_READY, d->cartridge ? E_NLOD : E_NCAR);
        return false;
    }
    return true;
}

static bool writable(nd_scsi_tape *d)
{
    if (d->tape.read_only)
    {
        check(d, SK_DATA_PROTECT, E_WPRO);
        return false;
    }
    return true;
}

/* ---- reading and comparing ---------------------------------------------- */

static uint32_t blocks_left(const nd_scsi_tape *d)
{
    return d->blocks - d->blocks_done;
}

static void read_block(nd_scsi_tape *d, nd_scsi_tape_work work)
{
    d->work = work;
    nd_tape_start(&d->tape, ND_TAPE_READ, ND_SCSI_TAPE_BLOCK_BYTES, d->block);
}

/** Why a read ended early (9.3.8.1, appendix A). */
static void read_ended(nd_scsi_tape *d, nd_tape_result result)
{
    switch (result)
    {
    case ND_TAPE_FILEMARK:
        d->filemark_counter++;
        check_left(d, SK_NO_SENSE | SENSE_FILEMARK, E_FIMK, blocks_left(d));
        break;
    case ND_TAPE_END_OF_DATA:
        check_left(d, SK_BLANK_CHECK, E_REOL, blocks_left(d));
        break;
    case ND_TAPE_END_OF_TAPE:
        check_left(d, SK_NO_SENSE | SENSE_END, E_REOP, blocks_left(d));
        break;
    default:
        check_left(d, SK_MEDIUM_ERROR, E_24RE, blocks_left(d));
        break;
    }
}

/** One block is over. @return true if that was the last */
static bool counted(nd_scsi_tape *d)
{
    d->blocks_done++;
    d->block_counter++;
    if (blocks_left(d) > 0)
    {
        return false;
    }
    good(d);
    return true;
}

/** READ, and VERIFY with (bit 1) or without data to compare (9.3.21). */
static void command_read(nd_scsi_tape *d)
{
    const uint8_t *cdb = d->target.cdb;
    const bool verify = cdb[0] == SC_VERIFY;

    if (!(cdb[1] & 0x01u))              /* blocks of fixed length only */
    {
        refuse(d, E_BADC);
        return;
    }
    if (!ready(d))
    {
        return;
    }
    if (d->written)
    {
        refuse(d, verify ? E_INAP : E_RDWR);
        return;
    }
    d->blocks = get_24(&cdb[2]);
    d->blocks_done = 0;
    if (d->blocks == 0)
    {
        good(d);
        return;
    }
    enter_mode(d, ND_SCSI_TAPE_READS);
    read_block(d, verify ? ND_SCSI_TAPE_VERIFY : ND_SCSI_TAPE_READ);
}

static void compare(nd_scsi_tape *d)
{
    uint32_t i;

    for (i = 0; i < ND_SCSI_TAPE_BLOCK_BYTES; i++)
    {
        if (d->other[i] != d->block[i])
        {
            check_left(d, SK_MISCOMPARE, E_COMP, blocks_left(d));
            return;
        }
    }
    if (!counted(d))
    {
        read_block(d, ND_SCSI_TAPE_VERIFY);
    }
}

/* ---- writing ------------------------------------------------------------ */

static void take_block(nd_scsi_tape *d)
{
    d->work = ND_SCSI_TAPE_WRITE_TAKE;
    nd_scsi_target_receive(&d->target, d->block, ND_SCSI_TAPE_BLOCK_BYTES);
}

/** WRITE and WRITE FILE MARK: d->blocks has the count. A write starts at the
 *  start of the tape or where the recorded data ends (9.3.22). */
static void command_write(nd_scsi_tape *d)
{
    const uint8_t *cdb = d->target.cdb;
    const bool marks = cdb[0] == SC_WRITE_FILEMARK;

    if (!marks && !(cdb[1] & 0x01u))
    {
        refuse(d, E_BADC);
        return;
    }
    if (!ready(d) || !writable(d))
    {
        return;
    }
    if (!marks && d->write_error)
    {
        check(d, SK_MEDIUM_ERROR, E_16RW);
        return;
    }
    d->blocks = get_24(&cdb[2]);
    d->blocks_done = 0;
    if (d->blocks == 0)
    {
        good(d);
        return;
    }
    d->work = ND_SCSI_TAPE_APPEND;
    nd_tape_start(&d->tape, ND_TAPE_LOOK, 0, NULL);
}

static void append(nd_scsi_tape *d, nd_tape_result result)
{
    if (d->tape.at != 0)
    {
        if (result == ND_TAPE_ERROR)
        {
            check(d, SK_MEDIUM_ERROR, E_24RE);
            return;
        }
        if (result == ND_TAPE_OK)
        {
            refuse(d, E_APPN);
            return;
        }
    }
    enter_mode(d, ND_SCSI_TAPE_WRITES);
    d->written = true;
    if (d->target.cdb[0] == SC_WRITE_FILEMARK)
    {
        d->work = ND_SCSI_TAPE_MARKS;
        nd_tape_start(&d->tape, ND_TAPE_WRITE_MARKS, d->blocks, NULL);
    }
    else
    {
        take_block(d);
    }
}

static void write_failed(nd_scsi_tape *d, nd_tape_result result)
{
    if (result == ND_TAPE_END_OF_TAPE)
    {
        /* The command's page; appendix A lists this error with key 0. */
        check_left(d, SK_VOLUME_OVERFLOW | SENSE_END, E_WEOM, blocks_left(d));
        return;
    }
    d->write_error = true;
    check_left(d, SK_MEDIUM_ERROR, E_16RW, blocks_left(d));
}

static void block_written(nd_scsi_tape *d)
{
    if (!d->warned && d->tape.size - d->tape.at <= WARNING_BYTES)
    {
        /* Told once; after it the program may write on to the very end. */
        d->warned = true;
        d->blocks_done++;
        d->block_counter++;
        check_left(d, SK_NO_SENSE | SENSE_END, E_WEOW, blocks_left(d));
        return;
    }
    if (!counted(d))
    {
        take_block(d);
    }
}

/* ---- moving ------------------------------------------------------------- */

/** SPACE (9.3.19): the kind in byte 1, the count signed. */
static void command_space(nd_scsi_tape *d)
{
    static const nd_tape_motion FORWARD[4] = {ND_TAPE_SPACE_BLOCKS, ND_TAPE_SPACE_MARKS,
                                              ND_TAPE_SPACE_ROW, ND_TAPE_SPACE_END};
    const uint8_t *cdb = d->target.cdb;
    const uint32_t kind = cdb[1] & 0x03u;
    const uint32_t count = get_24(&cdb[2]);
    const bool back = (count & 0x800000u) != 0 && kind != 3u;
    nd_tape_motion motion = FORWARD[kind];

    if (!ready(d))
    {
        return;
    }
    enter_mode(d, ND_SCSI_TAPE_POSITIONS);
    if (count == 0 && kind != 3u)
    {
        good(d);
        return;
    }
    if (back && kind == 2u)             /* a row of filemarks: forward only */
    {
        refuse(d, E_BADC);
        return;
    }
    if (back)
    {
        motion = kind == 0 ? ND_TAPE_BACK_BLOCKS : ND_TAPE_BACK_MARKS;
    }
    d->blocks = back ? 0x1000000u - count : count;
    d->work = ND_SCSI_TAPE_SPACE;
    nd_tape_start(&d->tape, motion, d->blocks, NULL);
}

static void space_ended(nd_scsi_tape *d, nd_tape_result result)
{
    const uint32_t kind = d->target.cdb[1] & 0x03u;
    const uint32_t left = d->blocks - d->tape.done;

    if (result == ND_TAPE_OK)
    {
        good(d);
    }
    else if (result == ND_TAPE_ERROR)
    {
        if (kind >= 2u)
        {
            check(d, SK_MEDIUM_ERROR, E_24RE);
        }
        else
        {
            check_left(d, SK_MEDIUM_ERROR, E_24RE, left);
        }
    }
    else if (kind >= 2u)
    {
        if (result == ND_TAPE_END_OF_DATA)
        {
            check(d, SK_BLANK_CHECK | SENSE_END, E_REOL);
        }
        else
        {
            check(d, SK_NO_SENSE | SENSE_END, E_REOP);
        }
    }
    else if (result == ND_TAPE_FILEMARK)
    {
        check_left(d, SK_NO_SENSE | SENSE_FILEMARK, E_FIMK, left);
    }
    else if (result == ND_TAPE_END_OF_DATA)
    {
        check_left(d, SK_BLANK_CHECK, E_REOL, left);
    }
    else if (result == ND_TAPE_START_OF_TAPE)
    {
        check_left(d, SK_NO_SENSE | SENSE_END, E_OK, left);
    }
    else
    {
        check_left(d, SK_MEDIUM_ERROR | SENSE_END, E_REOP, left);
    }
}

/** SEEK BLOCK (9.3.17). The first block is number 1. */
static void command_seek(nd_scsi_tape *d)
{
    const uint32_t address = get_24(&d->target.cdb[2]);

    if (address == 0)
    {
        refuse(d, E_ILCM);
        return;
    }
    if (!ready(d))
    {
        return;
    }
    enter_mode(d, ND_SCSI_TAPE_POSITIONS);
    d->work = ND_SCSI_TAPE_SEEK;
    nd_tape_start(&d->tape, ND_TAPE_SEEK, address - 1u, NULL);
}

static void seek_ended(nd_scsi_tape *d, nd_tape_result result)
{
    if (result == ND_TAPE_OK)
    {
        good(d);
    }
    else if (result == ND_TAPE_ERROR)
    {
        check(d, SK_MEDIUM_ERROR, E_24RE);
    }
    else
    {
        check(d, SK_BLANK_CHECK, E_QRND);
    }
}

/** LOAD/UNLOAD (9.3.4). The retension pass (byte 4 bit 1) leaves the tape as it
 *  was. */
static void command_load(nd_scsi_tape *d)
{
    const uint8_t *cdb = d->target.cdb;

    if (!d->cartridge)
    {
        check(d, SK_NOT_READY, E_NCAR);
        return;
    }
    to_start(d);
    d->loaded = (cdb[4] & 0x01u) != 0;
    if (!d->loaded && (cdb[5] & 0x80u))
    {
        nd_tape_rewind(&d->tape, true);
    }
    good(d);
}

/** ERASE (9.3.2): only the whole tape (the LONG bit). */
static void command_erase(nd_scsi_tape *d)
{
    if (!(d->target.cdb[1] & 0x01u))
    {
        refuse(d, E_BADC);
        return;
    }
    if (!ready(d) || !writable(d))
    {
        return;
    }
    to_start(d);
    d->work = ND_SCSI_TAPE_ERASE;
    nd_tape_start(&d->tape, ND_TAPE_ERASE, 0, NULL);
}

/* ---- parameters and answers --------------------------------------------- */

/** INQUIRY (9.3.3). It always answers, also without a cartridge. */
static void command_inquiry(nd_scsi_tape *d)
{
    uint8_t *r = d->list;

    clear_bytes(r, INQUIRY_BYTES);
    r[0] = 0x01;                        /* a tape */
    r[1] = 0x80;                        /* that can be taken out */
    r[2] = 0x01;                        /* SCSI-1, which the manual names */
    r[4] = INQUIRY_BYTES - 5u;
    copy_text(&r[8], "TANDBERG", 8);
    copy_text(&r[16], " TDC 3600           00CREATED      ", 35);
    reply(d, smaller(INQUIRY_BYTES, d->target.cdb[4]));
}

/** REQUEST SENSE (9.3.14): extended sense if more bytes are allowed than the
 *  threshold says, else the four-byte block. */
static void command_sense(nd_scsi_tape *d)
{
    const uint32_t allowed = d->target.cdb[4];
    uint8_t *r = d->list;
    uint32_t length;

    if (allowed > d->now.vendor[VENDOR_SENSE_THRESHOLD])
    {
        copy_bytes(r, d->sense, ND_SCSI_TAPE_SENSE_BYTES);
        length = smaller(allowed, ND_SCSI_TAPE_SENSE_BYTES);
    }
    else
    {
        r[0] = (uint8_t)((d->sense[0] & 0x80u) | (d->sense[14] & 0x7Fu));
        put_24(&r[1], get_32(&d->sense[3]) & 0x1FFFFFu);
        length = allowed == 0 ? SHORT_SENSE_BYTES : smaller(allowed, SHORT_SENSE_BYTES);
    }
    set_sense(d, SK_NO_SENSE, E_OK);
    reply(d, length);
}

/** MODE SENSE (9.3.6). */
static void command_mode_sense(nd_scsi_tape *d)
{
    uint8_t *r = d->list;

    clear_bytes(r, MODE_LIST_BYTES);
    r[0] = MODE_LIST_BYTES - 1u;
    r[2] = (uint8_t)((d->cartridge && d->tape.read_only ? 0x80u : 0u) |
                     (d->now.buffered ? 0x10u : 0u));
    r[3] = MODE_BLOCK_BYTES;
    r[4] = d->now.density;
    put_16(&r[10], ND_SCSI_TAPE_BLOCK_BYTES);
    copy_bytes(&r[MODE_HEADER_BYTES + MODE_BLOCK_BYTES], d->now.vendor,
               ND_SCSI_TAPE_VENDOR_BYTES);
    reply(d, smaller(MODE_LIST_BYTES, d->target.cdb[4]));
}

/** The MODE SELECT list is in (9.3.5): all of it is right, or nothing of it
 *  counts. The TDC 3640 writes QIC-120 only: density 0 or 0F. */
static bool mode_list_good(nd_scsi_tape *d)
{
    const uint8_t *p = d->list;
    const uint32_t length = d->target.cdb[4];
    const uint32_t vendor = MODE_HEADER_BYTES + p[3];

    if (length < MODE_HEADER_BYTES || (p[3] != 0 && p[3] != MODE_BLOCK_BYTES))
    {
        return false;
    }
    if (p[3] != 0 && (length < vendor || (p[4] != 0x00 && p[4] != 0x0F) ||
                      get_16(&p[10]) != ND_SCSI_TAPE_BLOCK_BYTES))
    {
        return false;
    }
    if (length > vendor && p[vendor] != 0)      /* the only page there is */
    {
        return false;
    }
    d->now.buffered = (p[2] & 0x10u) != 0;
    if (p[3] != 0)
    {
        d->now.density = p[4];
    }
    if (length > vendor)
    {
        copy_bytes(d->now.vendor, &p[vendor],
                   smaller(length - vendor, ND_SCSI_TAPE_VENDOR_BYTES));
    }
    if (d->target.cdb[5] & 0x40u)
    {
        d->saved = d->now;
    }
    return true;
}

/**
 * SEND DIAGNOSTIC (9.3.18). Selftest 1 looks at the drive's own electronics.
 * Selftest 2 writes and reads the cartridge, says Tandberg; ND's ND-210523G,
 * 3.5, says SCSI-TV's test 3 (which sends it) "executed on TANDBERG TDC 3600
 * will perform no operation". So does nd100x, by the author's decision: a
 * program must not lose a tape here that it would keep on the real machine.
 */
static void command_diagnostic(nd_scsi_tape *d)
{
    const uint8_t *cdb = d->target.cdb;
    const bool self_test = (cdb[1] & 0x04u) != 0;
    const bool both = (cdb[1] & 0x03u) == 0x03u;
    const uint32_t length = get_16(&cdb[3]);

    if (self_test ? length != 0 : (!both || (length != 0 && length != 8u)))
    {
        refuse(d, E_BADC);
        return;
    }
    if (length == 0)
    {
        good(d);
        return;
    }
    d->work = ND_SCSI_TAPE_REPLY;       /* Selftest 2's parameters */
    nd_scsi_target_receive(&d->target, d->list, length);
}

/** READ BUFFER and WRITE BUFFER, mode 0: a four-byte header, then the drive's
 *  buffer memory. Never the tape. */
static void command_buffer(nd_scsi_tape *d)
{
    const uint8_t *cdb = d->target.cdb;
    const uint32_t whole = BUFFER_HEADER_BYTES + BUFFER_USABLE_BYTES;
    uint32_t length = get_24(&cdb[6]);

    if ((cdb[1] & 7u) != 0 || (cdb[0] == SC_WRITE_BUFFER && length > whole))
    {
        refuse(d, E_BADC);
        return;
    }
    length = smaller(length, whole);
    d->rest = length > BUFFER_HEADER_BYTES ? length - BUFFER_HEADER_BYTES : 0u;
    length = smaller(length, BUFFER_HEADER_BYTES);
    if (cdb[0] == SC_READ_BUFFER)
    {
        put_32(d->list, BUFFER_USABLE_BYTES);
        d->work = ND_SCSI_TAPE_BUFFER_OUT;
        nd_scsi_target_send(&d->target, d->list, length);
    }
    else
    {
        d->work = ND_SCSI_TAPE_BUFFER_IN;
        nd_scsi_target_receive(&d->target, d->list, length);
    }
}

/* ---- commands ----------------------------------------------------------- */

static void known_command(nd_scsi_tape *d)
{
    const uint8_t *cdb = d->target.cdb;

    switch (cdb[0])
    {
    case SC_TEST_UNIT_READY:
        if (ready(d))
        {
            good(d);
        }
        break;
    case SC_REWIND:
        if (ready(d))
        {
            to_start(d);
            good(d);
        }
        break;
    case SC_REQUEST_BLOCK_ADDR:         /* 9.3.13 */
        if (ready(d))
        {
            put_24(d->list, d->tape.record + 1u);
            reply(d, cdb[4] == 0 ? 3u : smaller(cdb[4], 3u));
        }
        break;
    case SC_READ_BLOCK_LIMITS:          /* 9.3.9: longest, shortest */
        put_32(&d->list[0], ND_SCSI_TAPE_BLOCK_BYTES);
        put_16(&d->list[4], ND_SCSI_TAPE_BLOCK_BYTES);
        reply(d, 6);
        break;
    case SC_READ:
    case SC_VERIFY:
        command_read(d);
        break;
    case SC_WRITE:
    case SC_WRITE_FILEMARK:
        command_write(d);
        break;
    case SC_SEEK_BLOCK:
        command_seek(d);
        break;
    case SC_SPACE:
        command_space(d);
        break;
    case SC_RECOVER_BUFFERED:
        /* 9.3.11: blocks taken but not yet on the tape. There are never any:
         * finish() waits for them. */
        if (!(cdb[1] & 0x01u))
        {
            refuse(d, E_BADC);
        }
        else if (ready(d))
        {
            if (get_24(&cdb[2]) == 0)
            {
                good(d);
            }
            else
            {
                check_left(d, SK_NO_SENSE | SENSE_END, E_OK, get_24(&cdb[2]));
            }
        }
        break;
    case SC_MODE_SELECT:
        if (cdb[4] > MODE_LIST_BYTES)
        {
            refuse(d, E_BADP);
        }
        else if (cdb[4] == 0)
        {
            good(d);
        }
        else
        {
            clear_bytes(d->list, MODE_LIST_BYTES);
            d->work = ND_SCSI_TAPE_MODE_LIST;
            nd_scsi_target_receive(&d->target, d->list, cdb[4]);
        }
        break;
    case SC_MODE_SENSE:
        command_mode_sense(d);
        break;
    case SC_RESERVE_UNIT:               /* the card is the only initiator */
    case SC_RELEASE_UNIT:
    case SC_PREVENT_ALLOW:              /* only the lamp in front (9.3.7) */
        good(d);
        break;
    case SC_ERASE:
        command_erase(d);
        break;
    case SC_LOAD_UNLOAD:
        command_load(d);
        break;
    case SC_SEND_DIAGNOSTIC:
        command_diagnostic(d);
        break;
    case SC_READ_BUFFER:
    case SC_WRITE_BUFFER:
        command_buffer(d);
        break;
    default:
        refuse(d, E_ILCM);
        break;
    }
}

static void run_command(nd_scsi_tape *d)
{
    const nd_scsi_target *t = &d->target;

    look_for_cartridge(d);
    if (t->cdb[0] == SC_INQUIRY)        /* leaves UNIT ATTENTION as it is */
    {
        command_inquiry(d);
        return;
    }
    if (d->unit_attention && d->cartridge)
    {
        /* The command is not done, and the drive has forgotten where the tape
         * stood (8.6.2). */
        d->unit_attention = false;
        to_start(d);
        if (t->cdb[0] == SC_REQUEST_SENSE)
        {
            set_sense(d, SK_UNIT_ATTENTION, E_UATT);
            command_sense(d);
            return;
        }
        check(d, SK_UNIT_ATTENTION, E_UATT);
        return;
    }
    if (t->cdb[0] == SC_REQUEST_SENSE)
    {
        command_sense(d);
        return;
    }
    set_sense(d, SK_NO_SENSE, E_OK);
    /* Only unit 0 exists. The last byte's low bit asks for a linked command. */
    if (nd_scsi_target_lun(t) != 0 || (t->cdb[t->cdb_need - 1u] & 0x01u))
    {
        refuse(d, E_BADC);
        return;
    }
    known_command(d);
}

/* ---- a motion is over --------------------------------------------------- */

static void idle_again(nd_scsi_tape *d)
{
    d->dropped = false;
    if (d->command_waits)
    {
        d->command_waits = false;
        run_command(d);
    }
}

static void motion_done(void *owner, nd_tape_result result)
{
    nd_scsi_tape *d = (nd_scsi_tape *)owner;

    if (d->dropped)
    {
        idle_again(d);
        return;
    }
    switch (d->work)
    {
    case ND_SCSI_TAPE_READ:
        if (result != ND_TAPE_OK)
        {
            read_ended(d, result);
            break;
        }
        d->work = ND_SCSI_TAPE_READ_SEND;
        nd_scsi_target_send(&d->target, d->block, ND_SCSI_TAPE_BLOCK_BYTES);
        break;
    case ND_SCSI_TAPE_VERIFY:
        if (result != ND_TAPE_OK)
        {
            read_ended(d, result);
        }
        else if (d->target.cdb[1] & 0x02u)
        {
            d->work = ND_SCSI_TAPE_VERIFY_TAKE;
            nd_scsi_target_receive(&d->target, d->other, ND_SCSI_TAPE_BLOCK_BYTES);
        }
        else if (!counted(d))
        {
            read_block(d, ND_SCSI_TAPE_VERIFY);
        }
        break;
    case ND_SCSI_TAPE_APPEND:
        append(d, result);
        break;
    case ND_SCSI_TAPE_WRITE:
        if (result == ND_TAPE_OK)
        {
            block_written(d);
        }
        else
        {
            write_failed(d, result);
        }
        break;
    case ND_SCSI_TAPE_MARKS:
        if (result == ND_TAPE_OK)
        {
            d->filemark_counter = (uint16_t)(d->filemark_counter + d->blocks);
            good(d);
        }
        else
        {
            write_failed(d, result);
        }
        break;
    case ND_SCSI_TAPE_SPACE:
        space_ended(d, result);
        break;
    case ND_SCSI_TAPE_SEEK:
        seek_ended(d, result);
        break;
    case ND_SCSI_TAPE_ERASE:
        d->write_error = result != ND_TAPE_OK;
        if (result == ND_TAPE_OK)
        {
            good(d);
        }
        else
        {
            check(d, SK_MEDIUM_ERROR, E_16RW);
        }
        break;
    case ND_SCSI_TAPE_FINISH:
        if (result != ND_TAPE_OK)
        {
            /* The last blocks did not get there: that is what counts now. */
            d->write_error = true;
            set_sense(d, SK_MEDIUM_ERROR, E_16RW);
            d->status = ND_SCSI_CHECK_CONDITION;
        }
        d->work = ND_SCSI_TAPE_IDLE;
        nd_scsi_target_finish(&d->target, d->status);
        break;
    default:
        break;
    }
}

/* ---- calls from the target ---------------------------------------------- */

static void on_command(void *owner)
{
    nd_scsi_tape *d = (nd_scsi_tape *)owner;

    if (!nd_tape_idle(&d->tape))
    {
        d->command_waits = true;        /* motion_done() goes on */
        return;
    }
    run_command(d);
}

static void on_next(void *owner)
{
    nd_scsi_tape *d = (nd_scsi_tape *)owner;
    const uint32_t rest = d->rest;

    switch (d->work)
    {
    case ND_SCSI_TAPE_READ_SEND:
        if (!counted(d))
        {
            read_block(d, ND_SCSI_TAPE_READ);
        }
        break;
    case ND_SCSI_TAPE_WRITE_TAKE:
        d->work = ND_SCSI_TAPE_WRITE;
        nd_tape_start(&d->tape, ND_TAPE_WRITE, ND_SCSI_TAPE_BLOCK_BYTES, d->block);
        break;
    case ND_SCSI_TAPE_VERIFY_TAKE:
        compare(d);
        break;
    case ND_SCSI_TAPE_MODE_LIST:
        if (mode_list_good(d))
        {
            good(d);
        }
        else
        {
            refuse(d, E_BADP);
        }
        break;
    case ND_SCSI_TAPE_BUFFER_OUT:
    case ND_SCSI_TAPE_BUFFER_IN:
        d->rest = 0;
        if (rest == 0)
        {
            good(d);
        }
        else if (d->work == ND_SCSI_TAPE_BUFFER_OUT)
        {
            nd_scsi_target_send(&d->target, d->buffer, rest);
        }
        else
        {
            nd_scsi_target_receive(&d->target, d->buffer, rest);
        }
        break;
    default:
        good(d);
        break;
    }
}

/** What moves goes on to a good place: a block that is half written would make
 *  the rest of the tape unreadable. */
static void on_abort(void *owner)
{
    nd_scsi_tape *d = (nd_scsi_tape *)owner;

    d->work = ND_SCSI_TAPE_IDLE;
    d->command_waits = false;
    d->dropped = !nd_tape_idle(&d->tape);
    if (d->dropped)
    {
        nd_tape_stop(&d->tape);
    }
}

static void on_reset(void *owner)
{
    nd_scsi_tape *d = (nd_scsi_tape *)owner;

    on_abort(owner);
    d->now = d->saved;
    d->unit_attention = true;
    d->write_error = false;
    d->block_counter = 0;
    d->filemark_counter = 0;
    set_sense(d, SK_NO_SENSE, E_OK);
}

static const nd_scsi_target_ops TAPE_OPS = {on_command, on_next, on_reset, on_abort};

bool nd_scsi_tape_init(nd_scsi_tape *d, nd_scsi_bus *bus, uint8_t id,
                       const nd_bus_hal *hal, void *hal_ctx,
                       nd_storage_queue *storage, uint8_t unit, uint8_t *buffer)
{
    if (!storage || !storage->dev || !buffer)
    {
        return false;
    }
    clear_bytes((uint8_t *)d, sizeof *d);
    d->buffer = buffer;
    clear_bytes(buffer, ND_SCSI_TAPE_BUFFER_BYTES);
    d->saved.buffered = true;
    copy_bytes(d->saved.vendor, VENDOR_DEFAULTS, ND_SCSI_TAPE_VENDOR_BYTES);
    nd_scsi_target_init(&d->target, bus, id, hal, hal_ctx, &TAPE_OPS, d);
    nd_tape_init(&d->tape, storage, unit, motion_done, d);
    on_reset(d);
    return true;
}

void nd_scsi_tape_swapped(nd_scsi_tape *d)
{
    const uint32_t was = nd_hal_lock(d->target.hal, d->target.hal_ctx);

    d->swapped = true;
    nd_hal_unlock(d->target.hal, d->target.hal_ctx, was);
}
