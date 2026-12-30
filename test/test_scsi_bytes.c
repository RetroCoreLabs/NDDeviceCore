/**************************************************************************
** SCSI BYTES - many bytes under one lock against one step at a time      **
**                                                                       **
** nd_scsi.c moves the bytes in the middle of a block in a loop of its    **
** own (data_bytes). Here the same commands are given twice: once with    **
** that loop off and one step per lock, so that every state the card, the **
** chip, the lines and the drive go through is noted, and once with it.   **
** Every state that can be seen with the loop must be one the single      **
** steps went through, in the same order, and the memory must be the same.**
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#include <stdlib.h>

static unsigned g_moves;
static unsigned g_bytes;
#define MOVES_PER_TURN g_moves
#define BYTES_PER_TURN g_bytes
/* All there is to do, before the memory and the image get their turn: they then
 * come in at the same points, however many steps go under one lock. */
#define TURNS_PER_TICK 1000000u
#include "../src/nd_scsi.c"

#include "scsi_bench.h"

/* ---- what can be seen ---------------------------------------------------- */

#define SEEN_MAX 400000u

typedef struct run
{
    uint64_t *seen;
    uint32_t  count;
    uint64_t  memory;
    result    results[8];
    uint32_t  results_count;
} run;

static run *g_run;

static uint64_t mix(uint64_t h, uint64_t v)
{
    h = (h ^ v) * 0x100000001B3u;
    return h ^ (h >> 29);
}

static uint64_t state_now(void)
{
    const nd_scsi *s = &g_card;
    const nd_ncr5386 *c = &s->chip;
    const nd_scsi_target *t = &g_disc.target;
    uint64_t h = 0xCBF29CE484222325u;

    h = mix(h, s->bus.ctrl_i | (s->bus.data_i << 8) | (s->bus.ctrl_t << 16) |
               ((uint64_t)s->bus.data_t << 24) | ((uint64_t)s->bus.rst << 32));
    h = mix(h, c->data | (c->command << 8) | (c->interrupt << 16) | ((uint64_t)c->count << 24));
    h = mix(h, c->data_full | (c->initiator << 1) | (c->hold_end << 2) | (c->end_waits << 3) |
               (c->pad_loaded << 4) | (c->message_in << 5) | (c->single_done << 6) |
               ((uint32_t)c->state << 8) | (c->phase << 16));
    h = mix(h, s->mar | ((uint64_t)s->data << 32) | ((uint64_t)s->control << 48));
    h = mix(h, s->int_enabled | (s->busy << 1) | (s->dma_error << 2) | (s->low_byte << 3) |
               (s->dma_runs << 4) | ((uint64_t)s->words_have << 8) |
               ((uint64_t)s->words_at << 32));
    h = mix(h, s->words_have > 0 ? s->words[s->words_have - 1u] : 0u);
    h = mix(h, s->base.interrupt_bits);
    h = mix(h, (uint32_t)t->state | (t->req_on << 8) | (t->ack_wait << 9) |
               ((uint64_t)t->length << 16) | ((uint64_t)t->position << 40));
    if (t->state == ND_SCSI_T_DATA_OUT && t->position > 0)
    {
        h = mix(h, t->buffer[t->position - 1u]);
    }
    return h;
}

static void note(void)
{
    const uint64_t h = state_now();

    if (g_run->count > 0 && g_run->seen[g_run->count - 1u] == h)
    {
        return;
    }
    if (g_run->count < SEEN_MAX)
    {
        g_run->seen[g_run->count] = h;
    }
    g_run->count++;
}

/* ---- the commands -------------------------------------------------------- */

typedef struct job
{
    uint8_t  opcode;        /* 0x28 read, 0x2A write */
    uint8_t  blocks;
    uint32_t bytes;         /* what the program tells the chip */
} job;

static void do_jobs(run *r, unsigned moves, unsigned bytes, const job *jobs, uint32_t n)
{
    uint32_t i;

    g_run = r;
    g_moves = moves;
    g_bytes = bytes;
    r->count = 0;
    r->results_count = 0;
    g_now = 0;
    for (i = 0; i < sizeof g_image; i++)
    {
        g_image[i] = (uint8_t)(i * 167u + (i >> 8) * 13u);
    }
    power_on();
    for (i = 0; i < 0x1000; i++)
    {
        g_mem[0x2000 + i] = (uint16_t)(i * 40503u + 7u);
    }
    (void)command(DISC_ID, (const uint8_t[6]){0}, 6, 0, 0);     /* unit attention */
    g_on_unlock = note;
    for (i = 0; i < n; i++)
    {
        const uint8_t cdb[10] = {jobs[i].opcode, 0, 0, 0, 0, (uint8_t)(3u + i), 0, 0,
                                 jobs[i].blocks, 0};
        r->results[r->results_count++] =
            command(DISC_ID, cdb, 10, jobs[i].opcode == 0x28 ? 0x8000u + 0x1000u * i : 0x2000u,
                    jobs[i].bytes);
    }
    g_on_unlock = NULL;
    r->memory = 0;
    for (i = 0; i < MEM_WORDS; i++)
    {
        r->memory = mix(r->memory, g_mem[i]);
    }
    for (i = 0; i < sizeof g_image; i++)
    {
        r->memory = mix(r->memory, g_image[i]);
    }
}

/** Every state of b is in a, in the same order. */
static uint32_t not_found(const run *a, const run *b)
{
    uint32_t at = 0;
    uint32_t i;

    for (i = 0; i < b->count; i++)
    {
        while (at < a->count && a->seen[at] != b->seen[i])
        {
            at++;
        }
        if (at == a->count)
        {
            return i + 1u;
        }
    }
    return 0;
}

int main(void)
{
    /* Whole blocks both ways, counts that end in the middle of a block, on an
     * odd byte, and behind the drive's last byte. */
    static const job SETS[][3] = {
        {{0x2A, 3, 3072}, {0x28, 3, 3072}, {0x28, 1, 1024}},
        {{0x28, 2, 1500}, {0x2A, 2, 1026}, {0x28, 1, 1024}},
        {{0x28, 1, 1023}, {0x28, 2, 2047}, {0x2A, 1, 1024}},
        {{0x28, 1, 4096}, {0x2A, 1, 4096}, {0x28, 4, 4096}},
        /* The card's buffer gets full, and empty, in the middle of a block. */
        {{0x28, 4, 1500}, {0x2A, 4, 1500}, {0x28, 4, 1501}},
        {{0x28, 1, 2}, {0x2A, 1, 2}, {0x28, 1, 1}},
    };
    static const unsigned BYTES[] = {0, 1, 2, 3, 6, 7, 8, 64, 5000};
    static uint64_t seen_a[SEEN_MAX], seen_b[SEEN_MAX];
    static run a, b;
    uint32_t i, k;

    a.seen = seen_a;
    b.seen = seen_b;
    for (i = 0; i < sizeof SETS / sizeof SETS[0]; i++)
    {
        do_jobs(&a, 1, 0, SETS[i], 3);
        CHECK(a.count > 100 && a.count <= SEEN_MAX, "set %u: %u states", (unsigned)i,
              (unsigned)a.count);
        for (k = 0; k < 2u * (sizeof BYTES / sizeof BYTES[0]); k++)
        {
            const unsigned moves = 1u + (k & 1u);
            const unsigned bytes = BYTES[k / 2u];
            uint32_t lost;

            do_jobs(&b, moves, bytes, SETS[i], 3);
            CHECK(b.count <= SEEN_MAX, "too many states");
            lost = not_found(&a, &b);
            CHECK(lost == 0, "set %u, %u bytes: state %u of %u is not one of the single steps'",
                  (unsigned)i, bytes, (unsigned)lost, (unsigned)b.count);
            CHECK(b.memory == a.memory, "set %u, %u bytes: other data", (unsigned)i, bytes);
            CHECK(memcmp(a.results, b.results, sizeof a.results) == 0, "set %u, %u bytes: other result",
                  (unsigned)i, bytes);
            /* And the loop did run: far fewer locks for whole blocks. */
            CHECK(i != 0 || bytes < 8 || b.count < a.count / 4u, "%u states against %u",
                  (unsigned)b.count, (unsigned)a.count);
        }
    }
    printf("%d checks, %d failed\n", g_checks, g_failed);
    printf("TB_RESULT: %s\n", g_failed ? "FAIL" : "PASS");
    return g_failed != 0;
}
