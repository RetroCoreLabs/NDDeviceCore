/**************************************************************************
** TAPE in a SIMH .tap image - see nd_tape.h                             **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include "nd_tape.h"

#include <stddef.h>

#define WORD_BYTES    4u
#define FILEMARK      0x00000000u
#define END_OF_DATA   0xFFFFFFFFu
#define LENGTH_MASK   0x0FFFFFFFu
#define KIND_GOOD     0x0u
#define KIND_MARKER   0x7u          /* a private word, no data behind it */
#define KIND_BAD      0x8u
#define KIND_RESERVED 0xFu          /* the erased gap among others       */

/** Did it get there? */
typedef enum progress
{
    WAITS = 0,                      /* for the medium                    */
    GOES_ON,
    FAILED
} progress;

/* ---- the medium --------------------------------------------------------- */

static void run(nd_tape *t);

static void request_done(void *requester, nd_storage_request *req)
{
    nd_tape *t = (nd_tape *)requester;

    t->request_runs = false;
    if (req->op == ND_STORAGE_WRITE_BLOCK)
    {
        t->piece_changed = false;
    }
    else
    {
        t->piece_valid = !req->error;
    }
    if (req->error)
    {
        t->piece_valid = false;
        t->medium_failed = true;
    }
    run(t);
}

static progress request(nd_tape *t, nd_storage_op op, uint32_t piece_no)
{
    nd_storage_request *r = &t->request;

    r->op = op;
    r->unit = t->unit;
    r->position = (uint64_t)piece_no * ND_TAPE_PIECE_BYTES;
    r->buffer = t->piece;
    r->byte_count = ND_TAPE_PIECE_BYTES;
    r->requester = t;
    r->on_complete = request_done;
    t->request_runs = true;
    if (!nd_storage_submit(t->storage, r))
    {
        t->request_runs = false;
        return FAILED;
    }
    return WAITS;
}

/** Moves `count` bytes between buffer and the tape at `at`. Called again with
 *  the same arguments until it no longer waits. */
static progress transfer(nd_tape *t, uint64_t at, uint8_t *buffer, uint32_t count, bool write)
{
    while (t->moved < count)
    {
        const uint32_t piece_no = (uint32_t)((at + t->moved) / ND_TAPE_PIECE_BYTES);
        uint32_t i = (uint32_t)((at + t->moved) % ND_TAPE_PIECE_BYTES);

        if (!t->piece_valid || t->piece_no != piece_no)
        {
            if (t->piece_changed)
            {
                return request(t, ND_STORAGE_WRITE_BLOCK, t->piece_no);
            }
            t->piece_valid = false;
            t->piece_no = piece_no;
            return request(t, ND_STORAGE_READ_BLOCK, piece_no);
        }
        for (; i < ND_TAPE_PIECE_BYTES && t->moved < count; i++, t->moved++)
        {
            if (write)
            {
                t->piece[i] = buffer[t->moved];
            }
            else
            {
                buffer[t->moved] = t->piece[i];
            }
        }
        t->piece_changed |= write;
    }
    t->moved = 0;
    return GOES_ON;
}

static progress read_word(nd_tape *t, uint64_t at, uint32_t *value)
{
    const progress p = transfer(t, at, t->word, WORD_BYTES, false);

    if (p == GOES_ON)
    {
        *value = (uint32_t)t->word[0] | ((uint32_t)t->word[1] << 8) |
                 ((uint32_t)t->word[2] << 16) | ((uint32_t)t->word[3] << 24);
    }
    return p;
}

static progress write_word(nd_tape *t, uint64_t at, uint32_t value)
{
    t->word[0] = (uint8_t)value;
    t->word[1] = (uint8_t)(value >> 8);
    t->word[2] = (uint8_t)(value >> 16);
    t->word[3] = (uint8_t)(value >> 24);
    return transfer(t, at, t->word, WORD_BYTES, true);
}

/** The end of the recorded data, if the tape has room for the word. */
static progress write_end(nd_tape *t)
{
    return t->at + WORD_BYTES <= t->size ? write_word(t, t->at, END_OF_DATA) : GOES_ON;
}

/** A block's whole length on the image. */
static uint64_t record_bytes(uint32_t word)
{
    const uint64_t length = word & LENGTH_MASK;

    return WORD_BYTES + length + (length & 1u) + WORD_BYTES;
}

static bool is_marker(uint32_t word)
{
    return (word >> 28) == KIND_MARKER || (word >> 28) == KIND_RESERVED;
}

static bool is_block(uint32_t word)
{
    return (word >> 28) == KIND_GOOD || (word >> 28) == KIND_BAD;
}

/* ---- motions ------------------------------------------------------------
 * Each function does one step. false: it waits for the medium. true: either
 * the motion goes on, or *over is set and *result says how it ended.
 * ------------------------------------------------------------------------- */

static bool ended(bool *over)
{
    *over = true;
    return true;
}

static bool forward(nd_tape *t, bool *over, nd_tape_result *result)
{
    uint32_t word = 0;
    progress p;

    *result = ND_TAPE_OK;
    if (t->step == 1)               /* the data of the block that was found */
    {
        p = transfer(t, t->at + WORD_BYTES, t->buffer, t->length, false);
        if (p == WAITS)
        {
            return false;
        }
        if (p == GOES_ON)
        {
            t->at += record_bytes(t->length);
            t->record++;
        }
        *result = (p == FAILED || t->bad) ? ND_TAPE_ERROR : ND_TAPE_OK;
        return ended(over);
    }

    if (t->motion == ND_TAPE_SEEK && t->record == t->count)
    {
        return ended(over);
    }
    if (t->at + WORD_BYTES > t->size)
    {
        *result = ND_TAPE_END_OF_TAPE;
        return ended(over);
    }
    p = read_word(t, t->at, &word);
    if (p == WAITS)
    {
        return false;
    }
    if (p == FAILED)
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }

    if (word == END_OF_DATA)
    {
        *result = t->motion == ND_TAPE_SPACE_END ? ND_TAPE_OK : ND_TAPE_END_OF_DATA;
        return ended(over);
    }
    if (t->motion == ND_TAPE_LOOK)
    {
        return ended(over);
    }
    if (word == FILEMARK)
    {
        t->at += WORD_BYTES;
        t->record++;
        if (t->motion == ND_TAPE_READ || t->motion == ND_TAPE_SPACE_BLOCKS)
        {
            *result = ND_TAPE_FILEMARK;
            return ended(over);
        }
        if ((t->motion == ND_TAPE_SPACE_MARKS || t->motion == ND_TAPE_SPACE_ROW) &&
            ++t->done == t->count)
        {
            return ended(over);
        }
        return true;
    }
    if (is_marker(word))
    {
        t->at += WORD_BYTES;
        return true;
    }
    if (t->at + record_bytes(word) > t->size)
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }
    if (is_block(word) && t->motion == ND_TAPE_READ)
    {
        t->length = word & LENGTH_MASK;
        t->bad = (word >> 28) == KIND_BAD;
        if (t->length != t->count)
        {
            *result = ND_TAPE_ERROR;    /* not written by this drive */
            return ended(over);
        }
        t->step = 1;
        return true;
    }
    t->at += record_bytes(word);
    if (is_block(word))
    {
        t->record++;
        if (t->motion == ND_TAPE_SPACE_ROW)
        {
            t->done = 0;
        }
        if (t->motion == ND_TAPE_SPACE_BLOCKS && ++t->done == t->count)
        {
            return ended(over);
        }
    }
    return true;
}

static bool backward(nd_tape *t, bool *over, nd_tape_result *result)
{
    uint32_t word = 0;
    progress p;

    *result = ND_TAPE_OK;
    if (t->at == 0)
    {
        *result = ND_TAPE_START_OF_TAPE;
        return ended(over);
    }
    p = (t->at < WORD_BYTES) ? FAILED : read_word(t, t->at - WORD_BYTES, &word);
    if (p == WAITS)
    {
        return false;
    }
    if (p == FAILED)
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }

    if (word == END_OF_DATA)
    {
        *result = ND_TAPE_END_OF_DATA;
        return ended(over);
    }
    if (word == FILEMARK)
    {
        t->at -= WORD_BYTES;
        t->record--;
        if (t->motion == ND_TAPE_BACK_BLOCKS)
        {
            *result = ND_TAPE_FILEMARK;
            return ended(over);
        }
        return ++t->done == t->count ? ended(over) : true;
    }
    if (is_marker(word))
    {
        t->at -= WORD_BYTES;
        return true;
    }
    if (t->at < record_bytes(word))
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }
    t->at -= record_bytes(word);
    if (is_block(word))
    {
        t->record--;
        if (t->motion == ND_TAPE_BACK_BLOCKS && ++t->done == t->count)
        {
            return ended(over);
        }
    }
    return true;
}

static bool write_block(nd_tape *t, bool *over, nd_tape_result *result)
{
    const uint64_t data = t->at + WORD_BYTES;
    progress p;

    *result = ND_TAPE_OK;
    switch (t->step)
    {
    case 0:
        if (t->at + record_bytes(t->count) >= t->size)
        {
            *result = ND_TAPE_END_OF_TAPE;
            return ended(over);
        }
        p = write_word(t, t->at, t->count);
        break;
    case 1:
        p = transfer(t, data, t->buffer, t->count, true);
        break;
    case 2:
        p = write_word(t, data + t->count, t->count);
        if (p == GOES_ON)
        {
            t->at += record_bytes(t->count);
            t->record++;
        }
        break;
    default:
        p = write_end(t);
        *over = p == GOES_ON;
        break;
    }
    if (p == FAILED)
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }
    if (p == GOES_ON)
    {
        t->step++;
    }
    return p == GOES_ON;
}

static bool write_marks(nd_tape *t, bool *over, nd_tape_result *result)
{
    progress p;

    *result = ND_TAPE_OK;
    if (t->step == 0)
    {
        if (t->at + (uint64_t)t->count * WORD_BYTES >= t->size)
        {
            *result = ND_TAPE_END_OF_TAPE;
            return ended(over);
        }
        t->step = 1;
    }
    if (t->done < t->count)
    {
        p = write_word(t, t->at, FILEMARK);
        if (p == GOES_ON)
        {
            t->at += WORD_BYTES;
            t->record++;
            t->done++;
        }
    }
    else
    {
        p = write_end(t);
        *over = p == GOES_ON;
    }
    if (p == FAILED)
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }
    return p == GOES_ON;
}

/** The whole tape is written with FF bytes, piece by piece from the start: an
 *  erased tape holds nothing any more, on the image either. The first piece
 *  makes it blank for the drive; a stop (reset, abort) leaves the rest as it was.
 *  Like the real erase this takes as long as writing a whole tape. */
static bool erase(nd_tape *t, bool *over, nd_tape_result *result)
{
    uint32_t i;

    *result = ND_TAPE_OK;
    if (t->at >= t->size || (t->stop && t->at > 0))
    {
        nd_tape_rewind(t, false);
        return ended(over);
    }
    if (t->at == 0)
    {
        for (i = 0; i < ND_TAPE_PIECE_BYTES; i++)
        {
            t->piece[i] = 0xFFu;
        }
        t->piece_changed = false;       /* what was still to be written is erased too */
        t->piece_valid = false;
    }
    if (request(t, ND_STORAGE_WRITE_BLOCK, (uint32_t)(t->at / ND_TAPE_PIECE_BYTES)) == FAILED)
    {
        *result = ND_TAPE_ERROR;
        return ended(over);
    }
    t->at += ND_TAPE_PIECE_BYTES;
    return false;                       /* request_done() comes back here */
}

static bool flush(nd_tape *t, bool *over, nd_tape_result *result)
{
    *result = ND_TAPE_OK;
    if (t->piece_changed && request(t, ND_STORAGE_WRITE_BLOCK, t->piece_no) == WAITS)
    {
        return false;
    }
    if (t->piece_changed)
    {
        t->piece_changed = false;
        t->piece_valid = false;
        *result = ND_TAPE_ERROR;
    }
    return ended(over);
}

static bool one_step(nd_tape *t, bool *over, nd_tape_result *result)
{
    if (t->medium_failed)
    {
        t->medium_failed = false;
        *result = ND_TAPE_ERROR;
        return ended(over);
    }
    switch (t->motion)
    {
    case ND_TAPE_WRITE:
        return write_block(t, over, result);
    case ND_TAPE_WRITE_MARKS:
        return write_marks(t, over, result);
    case ND_TAPE_ERASE:
        return erase(t, over, result);
    case ND_TAPE_FLUSH:
        return flush(t, over, result);
    case ND_TAPE_BACK_BLOCKS:
    case ND_TAPE_BACK_MARKS:
        if (!t->stop)
        {
            return backward(t, over, result);
        }
        break;
    default:
        if (!t->stop)
        {
            return forward(t, over, result);
        }
        break;
    }
    *result = ND_TAPE_OK;           /* stopped: nobody looks at it */
    return ended(over);
}

/** On until the medium is needed or the motion is over. All steps in one piece
 *  of the image are done in one go: at most 256 filemarks. */
static void run(nd_tape *t)
{
    nd_tape_result result = ND_TAPE_OK;
    bool over = false;

    while (!over)
    {
        if (!one_step(t, &over, &result))
        {
            return;
        }
    }
    t->motion = ND_TAPE_IDLE;
    t->moved = 0;
    t->on_done(t->owner, result);
}

/* ---- calls from the drive ----------------------------------------------- */

void nd_tape_init(nd_tape *t, nd_storage_queue *storage, uint8_t unit,
                  void (*on_done)(void *owner, nd_tape_result result), void *owner)
{
    t->storage = storage;
    t->unit = unit;
    t->on_done = on_done;
    t->owner = owner;
    t->motion = ND_TAPE_IDLE;
    t->request_runs = false;
    t->request._queued = false;
    nd_tape_load(t, 0, false);
}

bool nd_tape_media(const nd_tape *t, uint64_t *size, bool *read_only)
{
    const nd_storage_dev *dev = t->storage->dev;
    bool attached = false;

    *size = 0;
    *read_only = false;
    if (!dev->info || !dev->info(dev->ctx, t->unit, size, read_only, &attached) || !attached)
    {
        return false;
    }
    *size -= *size % ND_TAPE_PIECE_BYTES;   /* the medium moves whole pieces */
    return *size != 0;
}

void nd_tape_load(nd_tape *t, uint64_t size, bool read_only)
{
    t->size = size;
    t->read_only = read_only;
    t->piece_valid = false;
    t->piece_changed = false;       /* it would belong to the old cartridge */
    t->medium_failed = false;
    nd_tape_rewind(t, false);
}

void nd_tape_rewind(nd_tape *t, bool to_the_end)
{
    t->at = to_the_end ? t->size : 0;
    t->record = 0;                  /* of no meaning at the physical end: only a
                                     * cartridge that is taken out stands there */
}

void nd_tape_start(nd_tape *t, nd_tape_motion motion, uint32_t count, uint8_t *buffer)
{
    t->motion = motion;
    t->stop = false;
    t->step = 0;
    t->buffer = buffer;
    t->count = count;
    t->done = 0;
    t->moved = 0;
    if ((motion == ND_TAPE_SEEK && count < t->record) || motion == ND_TAPE_ERASE)
    {
        nd_tape_rewind(t, false);
    }
    run(t);
}

void nd_tape_stop(nd_tape *t)
{
    t->stop = true;
}
