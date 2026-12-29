/**************************************************************************
** ND-100 BUS MEMORY CARD WITH ECC - portable core                       **
**                                                                        **
** See nd_memcard.h for the contract and the manual references. The       **
** logic here follows nd-120's Verilog/ND-BUS-DEVICES/MEMCARD/circuit/    **
** ND_BUS_MEMCARD.v line for line; a change to one must be made in the    **
** other, and both unit tests (ND_BUS_MEMCARD_tb.v, test_memcard.c) use   **
** the same expected values, all taken from the manuals.                  **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#include "nd_memcard.h"

/* --- ECC ---------------------------------------------------------------- */

/* Bit b of v, as 0 or 1. */
#define BIT(v, b)   (((v) >> (b)) & 1u)

/* ND-06.015 5.7.2.2 - the six parity trees. T21 is the corrected reading of
 * the OCR text (see the plan, section 6.1, in nd-120): the manual's rule that
 * the total parity PTOT covers all 22 bits fixes it to 0^1^3^5^8^9^11^13. */
uint8_t nd_memcard_ecc_gen(uint16_t d)
{
    uint8_t g = 0;
    g |= (uint8_t)((BIT(d, 0) ^ BIT(d, 1) ^ BIT(d, 2)  ^ BIT(d, 3)  ^
                    BIT(d, 4) ^ BIT(d, 6) ^ BIT(d, 8)  ^ BIT(d, 10)) << 0);   /* T16 */
    g |= (uint8_t)((BIT(d, 0) ^ BIT(d, 2) ^ BIT(d, 4)  ^ BIT(d, 7)  ^
                    BIT(d, 9) ^ BIT(d, 10) ^ BIT(d, 12) ^ BIT(d, 14)) << 1);  /* T17 */
    g |= (uint8_t)((BIT(d, 1) ^ BIT(d, 2) ^ BIT(d, 5)  ^ BIT(d, 6)  ^
                    BIT(d, 7) ^ BIT(d, 11) ^ BIT(d, 12) ^ BIT(d, 15)) << 2);  /* T18 */
    g |= (uint8_t)((BIT(d, 3) ^ BIT(d, 4) ^ BIT(d, 5)  ^ BIT(d, 6)  ^
                    BIT(d, 7) ^ BIT(d, 13) ^ BIT(d, 14) ^ BIT(d, 15)) << 3);  /* T19 */
    g |= (uint8_t)((BIT(d, 8) ^ BIT(d, 9) ^ BIT(d, 10) ^ BIT(d, 11) ^
                    BIT(d, 12) ^ BIT(d, 13) ^ BIT(d, 14) ^ BIT(d, 15)) << 4); /* T20 */
    g |= (uint8_t)((BIT(d, 0) ^ BIT(d, 1) ^ BIT(d, 3)  ^ BIT(d, 5)  ^
                    BIT(d, 8) ^ BIT(d, 9) ^ BIT(d, 11) ^ BIT(d, 13)) << 5);   /* T21 */
    return g;
}

/* The same six trees for the memory cycles themselves. Each tree is an XOR, so
 * the check bits of a word are the XOR of the check bits of its four 4-bit
 * parts, each looked up. The trees above remain the definition: test_memcard
 * compares the two for all 65536 words. */
static const uint8_t k_ecc_part[4][16] =
{
    { 000u, 043u, 045u, 006u, 007u, 044u, 042u, 001u, 051u, 012u, 014u, 057u, 056u, 015u, 013u, 050u },
    { 000u, 013u, 054u, 047u, 015u, 006u, 041u, 052u, 016u, 005u, 042u, 051u, 003u, 010u, 057u, 044u },
    { 000u, 061u, 062u, 003u, 023u, 042u, 041u, 020u, 064u, 005u, 006u, 067u, 047u, 026u, 025u, 044u },
    { 000u, 026u, 070u, 056u, 032u, 014u, 042u, 064u, 034u, 012u, 044u, 062u, 006u, 020u, 076u, 050u }
};

uint8_t nd_memcard_ecc_gen_fast(uint16_t d)
{
    return (uint8_t)(k_ecc_part[0][d & 017u] ^ k_ecc_part[1][(d >> 4) & 017u] ^
                     k_ecc_part[2][(d >> 8) & 017u] ^ k_ecc_part[3][(d >> 12) & 017u]);
}

/* The data bit each 5-bit syndrome points at, 0 where it is none (a check bit,
 * or a code no single bit makes). A table and not a search: a word with a bad
 * bit has to be answered within the same bus cycle as a good one. */
static const uint16_t k_fix_bit[32] =
{
    0000000u, 0000000u, 0000000u, 0000001u,
    0000000u, 0000002u, 0000000u, 0000004u,
    0000000u, 0000010u, 0000000u, 0000020u,
    0000040u, 0000100u, 0000200u, 0000000u,
    0000000u, 0000400u, 0001000u, 0002000u,
    0004000u, 0000000u, 0010000u, 0000000u,
    0020000u, 0000000u, 0040000u, 0000000u,
    0100000u, 0000000u, 0000000u, 0000000u
};

/* The ten syndromes no single bit makes (ND-06.015 5.7.3): always FATAL. */
static bool is_multi_code(uint8_t s)
{
    switch (s)
    {
    case 006u: case 012u: case 017u: case 025u: case 027u:
    case 031u: case 033u: case 035u: case 036u: case 037u:
        return true;
    default:
        return false;
    }
}

/* Parity of the low 6 bits. */
static uint8_t parity6(uint8_t v)
{
    v &= 077u;
    v ^= (uint8_t)(v >> 4);
    v ^= (uint8_t)(v >> 2);
    v ^= (uint8_t)(v >> 1);
    return (uint8_t)(v & 1u);
}

/* --- range -------------------------------------------------------------- */

uint16_t nd_memcard_ul_units(const nd_memcard *m)
{
    return (uint16_t)(m->ll_units + m->size_units);
}

bool nd_memcard_cfg_ok(const nd_memcard *m)
{
    const uint32_t cap_units = m->store.words / ND_MEMCARD_UNIT_WORDS;
    const uint32_t ul        = (uint32_t)m->ll_units + (uint32_t)m->size_units;
    return (m->size_units != 0u) &&
           ((uint32_t)m->size_units <= cap_units) &&
           (ul <= ND_MEMCARD_MAX_UNITS);
}

bool nd_memcard_claims_mem(const nd_memcard *m, uint32_t address)
{
    const uint32_t unit = (address & 077777777u) / ND_MEMCARD_UNIT_WORDS;
    return nd_memcard_cfg_ok(m) &&
           (unit >= m->ll_units) &&
           (unit < (uint32_t)m->ll_units + (uint32_t)m->size_units);
}

/* Index into the storage for a claimed address. */
static uint32_t word_index(const nd_memcard *m, uint32_t address)
{
    return (address & 077777777u) - (uint32_t)m->ll_units * ND_MEMCARD_UNIT_WORDS;
}

/* --- memory cycles ------------------------------------------------------ */

void nd_memcard_mem_write(nd_memcard *m, uint32_t address, uint16_t data)
{
    /* Test bits force data bits 0 / 15 / 6 to 1 in the generator only
     * (0TST = ECCR bit 0, 15TST = bit 1, 6TST = bit 4); the data is stored
     * unchanged. */
    uint16_t gen = data;
    if (m->eccr & 001u) gen |= 0000001u;
    if (m->eccr & 002u) gen |= 0100000u;
    if (m->eccr & 020u) gen |= 0000100u;

    const uint8_t  check = (uint8_t)(nd_memcard_ecc_gen_fast(gen) ^ ND_MEMCARD_CHECK_INV);
    const uint32_t word  = ((uint32_t)check << 16) | data;

    m->store.store(m->store.ctx, word_index(m, address), word);
    m->writes++;
}

nd_memcard_read_result nd_memcard_mem_read(nd_memcard *m, uint32_t address)
{
    nd_memcard_read_result r = { 0u, 0u, false };

    const uint32_t word   = m->store.load(m->store.ctx, word_index(m, address)) & 017777777u;
    const uint16_t data   = (uint16_t)(word & 0177777u);
    const uint8_t  stored = (uint8_t)((word >> 16) & 077u);

    /* Syndrome = trees of the data XOR the stored check bits (un-inverted). */
    const uint8_t s      = (uint8_t)(nd_memcard_ecc_gen_fast(data) ^ (stored ^ ND_MEMCARD_CHECK_INV));
    const uint8_t syn    = (uint8_t)(s & 037u);
    const uint8_t ptot   = parity6(s);
    const bool    good   = (syn == 0u) && (ptot == 0u);
    const bool    b21    = (syn == 0u) && (ptot == 1u);
    const bool    fatal  = (syn != 0u) && ((ptot == 0u) || is_multi_code(syn));
    const bool    single = !good && !fatal;
    const uint8_t code   = b21 ? 037u : (uint8_t)((fatal ? 040u : 0u) | syn);

    /* Corrected data: flip the data bit whose own syndrome this is. */
    const uint16_t fix = (single && !b21) ? k_fix_bit[syn] : 0u;

    const bool dis    = (m->eccr & 010u) != 0u;
    const bool report = !dis && !good && (((m->eccr & 004u) != 0u) || fatal);

    r.data = dis ? data : (uint16_t)(data ^ fix);
    r.perr = report;
    r.code = report ? code : 0u;
    if (!good && !dis)
        m->err_lamp = true;
    m->reads++;
    return r;
}

/* --- nd_device vtable: the ECCR IOX write -------------------------------- */

static void memcard_reset(nd_device *self)
{
    nd_memcard *m = (nd_memcard *)self;
    /* Master clear: ECCR to 0 and the error lamp off (ND-06.015 D.3.3).
     * The stored words survive, as on a real card. */
    m->eccr     = 0u;
    m->err_lamp = false;
}

static uint16_t memcard_tick(nd_device *self)
{
    (void)self;
    return 0u;   /* a memory card raises no interrupt */
}

/* There is no ECCR read (see the header). The bus side never routes an IOX
 * read here, because 100115 is an odd address and odd IOX addresses are
 * writes; if it ever did, the card answers 0 and the error is the caller's. */
static uint16_t memcard_read(nd_device *self, uint32_t address)
{
    (void)self;
    (void)address;
    return 0u;
}

static void memcard_write(nd_device *self, uint32_t address, uint16_t value)
{
    nd_memcard *m = (nd_memcard *)self;
    if (address == ND_MEMCARD_ECCR_IOX)
        m->eccr = (uint8_t)(value & 037u);
}

static uint16_t memcard_ident(nd_device *self, uint16_t level)
{
    (void)self;
    (void)level;
    return 0u;   /* never on the interrupt daisy chain */
}

static const nd_device_vt memcard_vt =
{
    memcard_reset,
    memcard_tick,
    memcard_read,
    memcard_write,
    memcard_ident,
};

void nd_memcard_set_switches(nd_memcard *m, uint16_t ll_units, uint16_t size_units)
{
    m->ll_units   = ll_units;
    m->size_units = size_units;
}

void nd_memcard_init(nd_memcard *m, const nd_bus_hal *hal, void *ctx,
                     const nd_memcard_store *store,
                     uint16_t ll_units, uint16_t size_units)
{
    m->base.vt             = &memcard_vt;
    m->base.hal            = hal;
    m->base.ctx            = ctx;
    m->base.start_address  = ND_MEMCARD_ECCR_IOX;
    m->base.end_address    = ND_MEMCARD_ECCR_IOX;
    m->base.ident_code     = 0u;
    m->base.int_level      = 0u;
    m->base.interrupt_bits = 0u;

    m->store      = *store;
    m->ll_units   = ll_units;
    m->size_units = size_units;
    m->reads      = 0u;
    m->writes     = 0u;
    memcard_reset(&m->base);
}
