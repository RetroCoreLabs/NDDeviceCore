/**************************************************************************
** ND-100 BUS MEMORY CARD WITH ECC - unit tests                          **
**                                                                        **
** The same checks, with the same expected values, as the Verilog card's  **
** testbench in nd-120 (Verilog/ND-BUS-DEVICES/MEMCARD/sim/               **
** ND_BUS_MEMCARD_tb.v). Every expected value comes from the manuals,     **
** never from the code under test:                                        **
**   - the ECC test-bit table, ND-06.015 5.8.1 (8 rows, PES bits 13-8);   **
**   - the single-bit codes of ND-06.015 5.7.2.2 / 5.7.3;                 **
**   - the SINTRAN probe, PH-P2-OPPSTART.NPL 3852-3863 (ECCR 11, write    **
**     0, ECCR 4, read: the page is Local when an error is reported);     **
**   - ANY / DIS, ND-06.015 5.8.1; the all-zero pattern (syndrome 10101,  **
**     ND-06.015 5.7.3) for a word never written;                         **
**   - LL/UL in units of 16K words, ND-06.026 5.7.1.                      **
**                                                                        **
** Prints TB_RESULT: PASS/FAIL.                                           **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include <stdio.h>
#include <string.h>

#include "nd_memcard.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        g_checks++;                                                         \
        if (!(cond)) {                                                      \
            printf("  FAIL: %s  (%s:%d)\n", (msg), __FILE__, __LINE__);     \
            g_failures++;                                                   \
        }                                                                   \
    } while (0)

/* --- storage: 64K words, as the Verilog card with AW = 16 ---------------- */

#define WORDS 0200000u
static uint32_t g_mem[WORDS];

static uint32_t mem_load(void *ctx, uint32_t index)
{
    (void)ctx;
    return (index < WORDS) ? g_mem[index] : 0u;
}

static void mem_store(void *ctx, uint32_t index, uint32_t word)
{
    (void)ctx;
    if (index < WORDS)
        g_mem[index] = word;
}

static nd_memcard g_card;

/* LL = 0200 units = 2M words, just above the 4 MB CPU board (as the tb). */
#define BASE (0200u * ND_MEMCARD_UNIT_WORDS)

static void eccr(uint16_t v)
{
    g_card.base.vt->write(&g_card.base, ND_MEMCARD_ECCR_IOX, v);
}

/* A memory cycle as the bus side does it: only if the card claims it. */
static bool mem_write(uint32_t a, uint16_t d)
{
    if (!nd_memcard_claims_mem(&g_card, a))
        return false;
    nd_memcard_mem_write(&g_card, a, d);
    return true;
}

static bool mem_read(uint32_t a, nd_memcard_read_result *r)
{
    if (!nd_memcard_claims_mem(&g_card, a))
        return false;
    *r = nd_memcard_mem_read(&g_card, a);
    return true;
}

/* ND-06.015 5.8.1 test-bit table: index {TST15,TST6,TST0} -> PES bits 13-8 */
static const uint8_t k_table_code[8] =
{
    000u,   /* good                       */
    003u,   /* E0                         */
    015u,   /* E6                         */
    056u,   /* multiple                   */
    034u,   /* E15                        */
    077u,   /* multiple                   */
    061u,   /* multiple                   */
    022u,   /* E9 (the undetected triple) */
};

/* the data bit a single-error code points at (ND-06.015 5.7.2.2 trees) */
static uint16_t fix_mask(uint8_t c)
{
    switch (c)
    {
    case 003u: return 0000001u;   /* bit 0  */
    case 015u: return 0000100u;   /* bit 6  */
    case 034u: return 0100000u;   /* bit 15 */
    case 022u: return 0001000u;   /* bit 9  */
    default:   return 0u;
    }
}

int main(void)
{
    nd_memcard_read_result r;
    bool ans;
    const nd_memcard_store st = { mem_load, mem_store, NULL, WORDS };

    printf("=== nd_memcard unit tests ===\n");
    memset(g_mem, 0, sizeof g_mem);
    nd_memcard_init(&g_card, NULL, NULL, &st, 0200u, 4u);

    /* ---- range and switches ------------------------------------------- */
    CHECK(nd_memcard_cfg_ok(&g_card), "LL 200 size 4 is a valid setting");
    CHECK(nd_memcard_ul_units(&g_card) == 0204u, "UL shown = LL + size = 204");

    ans = mem_write(BASE, 0054321u);                    CHECK(ans, "write at LL answered");
    ans = mem_read(BASE, &r);
    CHECK(ans && r.data == 0054321u && !r.perr, "read at LL returns 054321, no error");

    ans = mem_write(BASE + 0177777u, 0125252u);         CHECK(ans, "write at UL-1 answered");
    ans = mem_read(BASE + 0177777u, &r);
    CHECK(ans && r.data == 0125252u && !r.perr, "read at UL-1 returns 125252");

    CHECK(!mem_read(BASE - 1u, &r), "no answer just below LL (left to the time-out)");
    CHECK(!mem_read(BASE + 0200000u, &r), "no answer at UL");
    CHECK(!mem_write(BASE + 0200000u, 1u), "no write answered at UL");

    {
        static const uint16_t pat[5] = { 0000000u, 0177777u, 0052525u, 0125252u, 0100001u };
        for (unsigned i = 0; i < 5u; i++)
        {
            mem_write(BASE + 01000u + i, pat[i]);
            ans = mem_read(BASE + 01000u + i, &r);
            CHECK(ans && r.data == pat[i] && !r.perr && r.code == 0u,
                  "pattern reads back with no error");
        }
    }

    /* ---- a word never written: all 22 bits zero -> syndrome 10101, fatal */
    {
        uint32_t d, bad = 0u;

        for (d = 0u; d < 65536u; d++)
            if (nd_memcard_ecc_gen_fast((uint16_t)d) != nd_memcard_ecc_gen((uint16_t)d))
                bad++;
        CHECK(bad == 0u, "table and parity trees give the same check bits for all words");
    }

    eccr(04u);
    CHECK(g_card.eccr == 04u, "ECCR := 4");
    ans = mem_read(BASE + 02000u, &r);
    CHECK(ans && r.perr && r.code == 065u, "never-written word: FATAL, syndrome 10101");
    CHECK(g_card.err_lamp, "error lamp lit");
    /* all 22 stored bits one -> syndrome 01010, fatal (ND-06.015 5.7.3) */
    g_mem[02002u] = 017777777u;
    ans = mem_read(BASE + 02002u, &r);
    CHECK(ans && r.perr && r.code == 052u, "all-one word: FATAL, syndrome 01010");

    /* ---- ND-06.015 5.8.1 test-bit table, read with ECCR = 4 ------------ */
    for (unsigned row = 0; row < 8u; row++)
    {
        /* DIS (bit 3) while the test word is written, as ND-06.015 5.8.1 requires */
        uint16_t tst = 010u;
        if ((row >> 1) & 1u) tst |= 020u;   /* 6TST  bit 4 */
        if ((row >> 2) & 1u) tst |= 002u;   /* 15TST bit 1 */
        if (row & 1u)        tst |= 001u;   /* 0TST  bit 0 */
        eccr(tst);
        mem_write(BASE + 03000u + row, 0003000u);   /* bits 0, 6, 15 are 0 */
        eccr(04u);
        ans = mem_read(BASE + 03000u + row, &r);

        const uint8_t  want_code = k_table_code[row];
        const uint16_t want_d    = (uint16_t)(0003000u ^ ((want_code & 040u) ? 0u : fix_mask(want_code)));
        CHECK(ans && r.code == want_code, "test-bit table: error code as ND-06.015 5.8.1");
        CHECK(r.perr == (row != 0u), "BPERR~ with every error while ANY is set");
        CHECK(r.data == want_d, "single errors corrected (the triple shows as bit 9, as the manual says)");
        if (r.code != want_code || r.data != want_d)
            printf("   row %u: code %o (want %o) data %o (want %o)\n",
                   row, r.code, want_code, r.data, want_d);
    }

    /* ---- a failing memory chip: flip one stored bit of 22 -------------- *
     * Expected codes: data bit b -> the check bits it feeds; check bit
     * 16+k -> bit k alone; bit 21 alone -> code 37, not fatal. The manual
     * states bit 1 = 00101, bit 2 = 00111 and gives bits 0, 6, 9, 15 in 5.8.1. */
    {
        static const uint8_t want[22] =
        {
            003u, 005u, 007u, 011u, 013u, 014u, 015u, 016u,
            021u, 022u, 023u, 024u, 026u, 030u, 032u, 034u,
            001u, 002u, 004u, 010u, 020u, 037u,
        };
        eccr(04u);
        for (unsigned b = 0; b < 22u; b++)
        {
            mem_write(BASE + 05000u + b, 0052525u);
            g_mem[05000u + b] ^= (1u << b);
            ans = mem_read(BASE + 05000u + b, &r);
            CHECK(ans && r.perr && r.code == want[b], "single stored-bit fault: the manual's code, not fatal");
            CHECK(r.data == 0052525u, "single stored-bit fault: data corrected");
            if (r.code != want[b] || r.data != 0052525u)
                printf("   bit %u: code %o (want %o) data %o\n", b, r.code, want[b], r.data);
        }
    }
    /* two stored bits wrong: always detected, always FATAL (PTOT even) */
    for (unsigned b = 0; b < 21u; b++)
    {
        mem_write(BASE + 06000u + b, 0125252u);
        g_mem[06000u + b] ^= (3u << b);
        ans = mem_read(BASE + 06000u + b, &r);
        CHECK(ans && r.perr && (r.code & 040u), "two stored-bit faults: FATAL");
        if (!(r.code & 040u))
            printf("   bits %u,%u: code %o\n", b, b + 1u, r.code);
    }

    /* ---- the SINTRAN probe, exactly as PH-P2-OPPSTART.NPL does it ------- */
    eccr(011u);
    mem_write(BASE + 04000u, 0u);
    eccr(04u);
    ans = mem_read(BASE + 04000u, &r);
    CHECK(ans && r.perr && r.code == 003u, "SINTRAN probe: parity error E0 reported -> page is Local");

    /* ---- ANY = 0: single errors corrected silently, fatal still reported */
    eccr(011u);
    mem_write(BASE + 04001u, 0u);
    eccr(0u);
    ans = mem_read(BASE + 04001u, &r);
    CHECK(ans && !r.perr && r.data == 0000001u, "ANY=0: single error not reported, bit 0 'corrected'");
    ans = mem_read(BASE + 02001u, &r);
    CHECK(ans && r.perr && (r.code & 040u), "ANY=0: fatal error still reported");

    /* ---- DIS: no correction, no reporting ------------------------------ */
    eccr(010u);
    ans = mem_read(BASE + 04000u, &r);
    CHECK(ans && !r.perr && r.data == 0u, "DIS: data as stored, nothing reported");

    /* ---- other IOX addresses are not claimed --------------------------- */
    CHECK(!nd_device_claims(&g_card.base, 0100114u), "IOX 100114 not claimed");
    CHECK(nd_device_claims(&g_card.base, 0100115u), "IOX 100115 claimed (ECCR)");
    CHECK(g_card.eccr == 010u, "ECCR unchanged");

    /* ---- master clear: ECCR and lamp cleared, contents kept ------------ */
    g_card.base.vt->reset(&g_card.base);
    CHECK(g_card.eccr == 0u && !g_card.err_lamp, "master clear: ECCR 0, lamp off");
    ans = mem_read(BASE, &r);
    CHECK(ans && r.data == 0054321u, "master clear keeps the stored words");

    /* ---- settings that are not valid switch the card off --------------- */
    nd_memcard_set_switches(&g_card, 0200u, 5u);
    CHECK(!nd_memcard_cfg_ok(&g_card), "size larger than the fitted storage is refused");
    CHECK(!mem_read(BASE, &r), "card off with an invalid setting");
    nd_memcard_set_switches(&g_card, 0200u, 0u);
    CHECK(!nd_memcard_cfg_ok(&g_card), "size 0 = card off");
    nd_memcard_set_switches(&g_card, 01776u, 4u);
    CHECK(!nd_memcard_cfg_ok(&g_card), "UL beyond 16M words refused");
    nd_memcard_set_switches(&g_card, 0200u, 4u);
    CHECK(nd_memcard_cfg_ok(&g_card), "valid again");

    CHECK(g_card.reads > 0u && g_card.writes > 0u, "cycle counters moved");

    printf("%d checks, %d failures\n", g_checks, g_failures);
    if (g_failures == 0)
        printf("TB_RESULT: PASS\n");
    else
        printf("TB_RESULT: FAIL (%d errors)\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
