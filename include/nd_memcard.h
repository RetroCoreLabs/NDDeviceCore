/**************************************************************************
** ND-100 BUS MEMORY CARD WITH ECC - portable core                       **
**                                                                        **
** The behaviour of an ND memory card (3042 / 3097 family) on the ND-100  **
** bus, written once in plain C99 so the same .c runs in the ND-120       **
** Verilator simulation and in the LOKI RP2350 firmware.                  **
**                                                                        **
** The reference is the Verilog card in the nd-120 repository,            **
** Verilog/ND-BUS-DEVICES/MEMCARD/circuit/ND_BUS_MEMCARD.v, and its       **
** documentation Verilog/ND-BUS-DEVICES/MEMCARD/README.md. Every rule     **
** below is copied from there, with the same manual references:           **
**                                                                        **
** - Address range (ND-06.026 5.7.1): lower limit LL and the size are     **
**   set in units of 16K words, like the card's switches. The card        **
**   answers only memory cycles (BMEM~ low) with an address in            **
**   LL..UL-1, UL = LL + SIZE. A setting that does not fit the storage,   **
**   a size of 0, or UL beyond 16M words switches the card off.           **
** - ECC (ND-06.015 5.7.2.2, 5.7.3, 5.8.1): 22-bit words, 16 data bits +  **
**   6 check bits T16..T21; T16, T18, T20 are stored inverted so an       **
**   all-zero word reads as syndrome 10101 (fatal).                       **
** - ECCR (ND-06.015 5.8.1): written by an IOX write to 100115, which     **
**   every memory card on the bus takes. Bit 0 0TST, bit 1 15TST, bit 4   **
**   6TST force data bit 0 / 15 / 6 to 1 in the check-bit generator on    **
**   a write; bit 2 ANY reports every error; bit 3 DIS turns correction   **
**   and reporting off. There is no ECCR read: every IOX to 100115 is a   **
**   write (ND-06.016 III.2, the interface chooses the direction).        **
**                                                                        **
** What this core does NOT do: the bus handshake itself (BAPR~, BDAP~,    **
** BDRY~ timing). That belongs to the bus side - the Verilator shim or    **
** the LOKI PIO/bus loop - which calls nd_memcard_mem_read() /           **
** nd_memcard_mem_write() once per memory cycle it has decided is ours    **
** (nd_memcard_claims_mem()). The ECCR IOX write arrives through the      **
** ordinary nd_device vtable.                                             **
**                                                                        **
** Storage is supplied by the caller (two callbacks), so the core never   **
** allocates and never knows whether the words live in an array, in      **
** PSRAM or somewhere else.                                               **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_MEMCARD_H
#define ND_MEMCARD_H

#include <stdint.h>
#include <stdbool.h>

#include "nd_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The IOX address of the ECC control register, taken by every memory card. */
#define ND_MEMCARD_ECCR_IOX      0100115u

/** One unit of the LL / size switches: 16K words. */
#define ND_MEMCARD_UNIT_WORDS    040000u

/** The highest UL the bus can address: 16M words = 1024 units. */
#define ND_MEMCARD_MAX_UNITS     02000u

/** Check bits stored inverted (T16, T18, T20), as bits 0..5 of the check field. */
#define ND_MEMCARD_CHECK_INV     025u

/**
 * Where the card's words live. A word is 22 bits: data in bits 0..15, the six
 * stored check bits (already inverted where the card inverts them) in bits
 * 16..21. Bits 22..31 are 0 on store and ignored on load.
 *
 * A word that was never stored must load as 0 (all 22 bits zero), as the
 * Verilog model's memory starts; the ECC then reports it as the all-zero
 * pattern (syndrome 10101, fatal), which is what ND designed the inversion for.
 */
typedef struct nd_memcard_store
{
    uint32_t (*load)(void *ctx, uint32_t index);
    void     (*store)(void *ctx, uint32_t index, uint32_t word);
    void      *ctx;
    uint32_t   words;   /**< storage fitted, in words (a multiple of 16K) */
} nd_memcard_store;

/** What a memory read puts on the bus. */
typedef struct nd_memcard_read_result
{
    uint16_t data;   /**< the word (corrected unless DIS)                     */
    uint8_t  code;   /**< error code on BD16..BD21 when perr; 0 otherwise     */
    bool     perr;   /**< BPERR~ asserted with this read                      */
} nd_memcard_read_result;

typedef struct nd_memcard
{
    nd_device         base;        /**< must be first: the ECCR IOX write     */
    nd_memcard_store  store;

    uint16_t ll_units;             /**< lower limit switch, units of 16K      */
    uint16_t size_units;           /**< size switch, units of 16K (0 = off)   */

    uint8_t  eccr;                 /**< ECC control register, 5 bits          */
    bool     err_lamp;             /**< an error was seen since master clear  */

    uint32_t reads;                /**< memory reads answered                 */
    uint32_t writes;               /**< memory writes answered                */
} nd_memcard;

/**
 * Set up a card. hal/ctx are the usual nd_device ones (the core calls no HAL
 * function, but keeps them like every other core). The switch setting can be
 * changed later with nd_memcard_set_switches().
 */
void nd_memcard_init(nd_memcard *m, const nd_bus_hal *hal, void *ctx,
                     const nd_memcard_store *store,
                     uint16_t ll_units, uint16_t size_units);

/** Change the LL / size switches (the card checks the setting on every cycle). */
void nd_memcard_set_switches(nd_memcard *m, uint16_t ll_units, uint16_t size_units);

/** UL shown to the user: LL + SIZE (units of 16K words). */
uint16_t nd_memcard_ul_units(const nd_memcard *m);

/** True when the switch setting is valid (fits the storage and 16M words). */
bool nd_memcard_cfg_ok(const nd_memcard *m);

/** True when a memory cycle to this 24-bit word address is answered by this card. */
bool nd_memcard_claims_mem(const nd_memcard *m, uint32_t address);

/** A memory write the card has claimed: store the word with its check bits. */
void nd_memcard_mem_write(nd_memcard *m, uint32_t address, uint16_t data);

/** A memory read the card has claimed: the word, and the error report if any. */
nd_memcard_read_result nd_memcard_mem_read(nd_memcard *m, uint32_t address);

/**
 * The six ECC trees of ND-06.015 5.7.2.2 for 16 data bits, NOT inverted:
 * bit 0 = T16 ... bit 5 = T21. Exposed for the unit test.
 */
uint8_t nd_memcard_ecc_gen(uint16_t data);

/* The same answer from a small table; what the memory cycles use. */
uint8_t nd_memcard_ecc_gen_fast(uint16_t data);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_MEMCARD_H */
