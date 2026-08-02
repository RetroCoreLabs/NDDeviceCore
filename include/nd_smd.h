/**************************************************************************
** ND SMD DISC CONTROLLER, 15MHz (ND632 / PCB 3043+3044)                 **
**                                                                        **
** The second REAL block device on the portable seam, a sibling of the   **
** 3112 floppy-DMA core (nd_floppy_dma.c). Like it, it is a DMA bus       **
** master driven as a PURE PHASE MACHINE over the shared nd_dma_engine    **
** (the one arbitrated bus master) and nd_storage_queue (the async block  **
** backend): the driver never touches the DMA HAL or the media directly   **
** and NEVER blocks; it keeps exactly ONE request outstanding and submits **
** the next phase from the previous request's completion callback.        **
**                                                                        **
** Ported from the authoritative C# oracle                               **
**   RetroCore/Emulated.HW/ND/CPU/NDBUS/NDBusDiscControllerSMD.cs         **
** cross-checked against nd100x src/devices/smd/deviceSMD.c + diskSMD.c.  **
** Where the two references disagree the C# oracle wins, and the          **
** divergence is noted at the point of code (search "DIVERGENCE:").       **
**                                                                        **
** UNLIKE the floppy card there is NO command block in ND memory. The     **
** guest loads the transfer parameters directly into controller registers **
** via a sequence of IOX writes, then a GO (control-word bit 2 = active):  **
**   1. Core address (24-bit): write +1 twice - HI 8 bits then LO 16.     **
**   2. Block address: write +3 CWR=0 (Block Address I: head b8-15,       **
**      sector b0-7), write +3 CWR=1 (Block Address II: cylinder).        **
**   3. Word count (24-bit): write +7 twice - HI then LO.                 **
**   4. GO: write control word (+5) with bit 2 (active) set.             **
** ExecuteGO converts C/H/S -> LBA and moves the data.                    **
**                                                                        **
** ---------------------------------------------------------------------- **
** ALL registers are MULTIPLEXED by control-word bit 15 ("CWR", the       **
** registerMultiplexBit), which the device latches from the LAST          **
** control-word write. IOX register map (offsets from the thumbwheel base):**
**                                                                        **
**   Off | Read  (CWR=0 / CWR=1)          | Write (CWR=0 / CWR=1)         **
**   ----+-------------------------------+------------------------------- **
**   +0  | Core Address / Word Counter   | -                             **
**   +1  | -                             | Load Core Address (HI 8 then   **
**       |                               |   LO 16, "maw" flip-flop) /    **
**       |                               |   test-mode count             **
**   +2  | Read Seek Condition / ECC Cnt | -                             **
**   +3  | -                             | Load Block Address I (head     **
**       |                               |   b8-15, sector b0-7) /        **
**       |                               |   Block Address II (cylinder)  **
**   +4  | Read Status Register  (READING| -                             **
**       |   IT RESETS THE FLIP-FLOPS) / |                               **
**       |   ECC Pattern                 |                               **
**   +5  | -                             | Load Control Word (GO/opcode)  **
**   +6  | Read Block Address I / II     | -                             **
**   +7  | -                             | Load Word Counter (HI then LO, **
**       |                               |   "wcw" flip-flop) / Load ECC  **
**       |                               |   Control                     **
**                                                                        **
** Control word bits (write +5):                                          **
**   0     enable interrupt (on device NOT active)                        **
**   1     enable interrupt on errors                                     **
**   2     ACTIVE (GO)                                                    **
**   3     test mode                                                      **
**   4     device clear                                                   **
**   5     address bit 16 (OLD 10MHz controller only - ignored here)      **
**   6     address bit 17 (OLD 10MHz controller only - ignored here)      **
**   7-9   unit select (3 bits, 0..7; only 0..3 exist)                    **
**   10    marginal recovery cycle                                        **
**   11-14 device operation code (M0..M9)                                 **
**   15    register multiplex bit (CWR)                                   **
**                                                                        **
** Status register (read +4, CWR=0):                                      **
**   0  interrupt enabled          8  address mismatch                    **
**   1  error interrupt enabled    10 comparer error                      **
**   2  active                     13 disk unit NOT ready (FORCED 1 when   **
**   3  ready for transfer            no disk selected / attached)        **
**   4  hardware error = inclusive 14 on cylinder                         **
**      OR of bits 5,6,7,8,seekErr 15 register multiplex bit (CWR)        **
**   5  illegal load               6  time out    7  hardware error 2     **
**                                                                        **
** Seek condition word (read +2, CWR=0):                                  **
**   b0-7  seek complete bitmask (one bit per unit)                       **
**   b8-10 unit selected                                                  **
**   b11   seek error (cleared ONLY by M7 return-to-zero)                 **
**   b12   isSMD15Mhz = 1 (distinguishes the 15MHz card from the NORD-10) **
**   b13   ECC correctable   b14 ECC parity error   b15 address field     **
**                                                                        **
** Thumbwheels (all interrupt level 11):                                  **
**   tw0 base 01540 ident 017 | tw1 base 01550 ident 020                  **
**   tw2 base 00540 ident 023 | tw3 base 00550 ident 006  (all octal)     **
** endAddress = base + 7. Any other thumbwheel is rejected.               **
**                                                                        **
** Card docs:                                                             **
**   ND-11.020.01 15MHz SMD Controller                                    **
**   ND-11.013.01A Error Correction Control (ECC) Disk Controller         **
**   https://www.ndwiki.org/wiki/3018 , /wiki/3019                        **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_SMD_H
#define ND_SMD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "nd_device.h"
#include "nd_dma.h"
#include "nd_storage.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Number of drive units a controller addresses (control-word bits 7-9 can
 *  encode 0..7, but only 0..3 physically exist - the oracle's disks[] array
 *  is 4 entries and a unit >= 4 selects "no disk"). */
#define ND_SMD_MAX_UNITS 4u

/** Sector (block) size in bytes, constant for every SMD disk type. The DMA
 *  block buffer (ND_DMA_MAX_WORDS = 1024 words = 2048 bytes) therefore holds
 *  exactly TWO sectors; a larger transfer is chunked through it block-by-block. */
#define ND_SMD_SECTOR_BYTES 1024u

/**
 * Device operation codes (control word bits 11-14). Mirrors the oracle's
 * DeviceOperation enum M0..M9.
 *
 * IMPLEMENTED with real data movement + interrupt: M0 (read), M1 (write).
 * IMPLEMENTED as state changes only (+ completion + interrupt, no data):
 *   M4 initiate-seek, M6 seek-complete, M7 return-to-zero, M9 select-release.
 * STUBBED (complete with status + interrupt, minimal/no data): M2 read-parity,
 *   M3 compare, M5 write-format, M8 run-ECC. See nd_smd.c for the per-op
 *   divergences (notably: the oracle leaves M8/M9 with no completion, which
 *   would HANG a guest - this port completes them instead).
 */
typedef enum
{
    ND_SMD_OP_READ            = 0,  /**< M0 read transfer         (implemented) */
    ND_SMD_OP_WRITE           = 1,  /**< M1 write transfer        (implemented) */
    ND_SMD_OP_READ_PARITY     = 2,  /**< M2 read-parity transfer  (stub)       */
    ND_SMD_OP_COMPARE         = 3,  /**< M3 compare transfer      (stub)       */
    ND_SMD_OP_INITIATE_SEEK   = 4,  /**< M4 initiate seek         (state only) */
    ND_SMD_OP_WRITE_FORMAT    = 5,  /**< M5 write format          (stub)       */
    ND_SMD_OP_SEEK_COMPLETE   = 6,  /**< M6 seek-complete search  (state only) */
    ND_SMD_OP_RETURN_TO_ZERO  = 7,  /**< M7 return-to-zero seek   (state only) */
    ND_SMD_OP_RUN_ECC         = 8,  /**< M8 run ECC operation     (stub)       */
    ND_SMD_OP_SELECT_RELEASE  = 9   /**< M9 select release        (state only) */
} nd_smd_op;

/**
 * Controller model. Selects the 24-bit register loading protocol, mirroring the
 * nd100x oracle's controllerType / hasFlipFlops:
 *
 *  - The 15MHz SMD (ND632) and the 10MHz SMD load the 24-bit core address and
 *    word counter through a HI8-then-LO16 **flip-flop** (two successive writes;
 *    the first after reset loads the HI byte). Full 24-bit counts are possible.
 *  - The older ECC / BIG-DISC controllers have **no flip-flops**: each of those
 *    registers loads its full value in a SINGLE write, and core-address bits
 *    16-17 come from **control-word bits 5-6** instead of a second write.
 *
 * This is exactly what reconciles the mass-storage BOOT: the ND-120 microcode
 * writes the word counter register ONCE (value 002000 = 1024). On a flip-flop
 * controller that single write lands in the HI byte (002000 & 0xFF == 0) and the
 * count stays 0 -> a zero-length boot. On a non-flip-flop controller the single
 * write loads the full 16-bit count and the boot transfers 1024 words. So a card
 * that answers the mass-storage boot must be a single-write (non-flip-flop) type.
 *
 * NOTE (open, pending primary source): whether the real 1540 boot device is a
 * dedicated non-flip-flop ECC card, or a 15MHz card whose word-count flip-flop
 * resets "LO-first" after MASTER CLEAR (single-write only at boot), is being
 * confirmed from the ECC controller schematics (ND-11.013.01A, Appendix A). This
 * enum lets a build/runtime select the behavior either way without a #ifdef in
 * the equivalence-gated portable core.
 */
typedef enum
{
    ND_SMD_CTRL_SMD_15MHZ = 0, /**< ND632: HI/LO flip-flop, 24-bit regs           */
    ND_SMD_CTRL_SMD_10MHZ,     /**< 10MHz SMD: also flip-flops (per the oracle)   */
    ND_SMD_CTRL_ECC_DISC,      /**< ECC disk controller: single-write, no flip-flops (DEFAULT) */
    ND_SMD_CTRL_BIG_DISC       /**< BIG DISC controller: single-write, no flip-flops */
} nd_smd_controller;

/**
 * The device's phase machine. Exactly one nd_dma_request OR nd_storage_request
 * is outstanding at a time; each phase submits the next from the previous one's
 * completion callback. Non-data operations (seek / stubs) complete synchronously
 * inside ExecuteGO and never leave IDLE. tick() itself does no work beyond
 * returning the interrupt bits.
 */
typedef enum
{
    ND_SMD_PHASE_IDLE = 0,       /**< no command running                     */
    ND_SMD_PHASE_STORAGE_READ,   /**< reading one block: disk -> block_buf    */
    ND_SMD_PHASE_DMA_TO_MEM,     /**< writing one block: block_buf -> ND mem  */
    ND_SMD_PHASE_DMA_FROM_MEM,   /**< reading one block: ND mem -> block_buf  */
    ND_SMD_PHASE_STORAGE_WRITE   /**< writing one block: block_buf -> disk     */
} nd_smd_phase;

/**
 * Instance state. Allocate it yourself; this library never allocates.
 *
 * ONE statically-allocated block data buffer (block_buf, 1024 words = the DMA
 * block cap = two SMD sectors). A transfer larger than one block is chunked
 * block-by-block through this single buffer.
 */
typedef struct nd_smd
{
    nd_device base;               /**< must be first */

    /* Shared engines the driver submits to (never touched directly). */
    nd_dma_engine    *dma;        /**< the single arbitrated bus master       */
    nd_storage_queue *store;      /**< the shared async block backend         */

    /* --- controller model: register-load protocol (see nd_smd_controller) - *
     * has_flipflops is DERIVED from controller and is the single hot-path
     * predicate the register handlers test. It is a hardware property (which
     * card), so it is set at init / via nd_smd_set_controller and is NOT
     * cleared by reset (MASTER CLEAR). Default: ECC single-write
     * (has_flipflops = false) - the card that boots the SMD image. The
     * equivalent RTL knob is the ND_SMD.v HAS_WC_FLIPFLOP parameter (also
     * defaulting to 0); the two MUST agree per instance. */
    nd_smd_controller controller;    /**< selected card model (default ECC)    */
    bool              has_flipflops; /**< 15/10MHz -> true; ECC/BIG -> false    */

    /* --- status register flags (status word bits) --------------------- */
    bool     int_enabled;         /**< bit 0  - interrupt enable (not-active) */
    bool     err_int_enabled;     /**< bit 1  - interrupt enable on errors    */
    bool     active;              /**< bit 2  - controller busy (GO latched)  */
    bool     ready_for_transfer;  /**< bit 3  - ready for transfer            */
    bool     illegal_load;        /**< bit 5  - loaded a register while active*/
    bool     time_out;            /**< bit 6  - (never set in this port)      */
    bool     hw_error2;           /**< bit 7  - hardware error 2              */
    bool     address_mismatch;    /**< bit 8  - block address out of bounds   */
    bool     comparer_error;      /**< bit 10 - M3 compare mismatch           */
    bool     cwr_bit;             /**< bit 15 - register multiplex (latched)  */

    bool     test_mode;           /**< control word bit 3                     */
    bool     marginal_recovery;   /**< control word bit 10                    */

    /* --- unit selection + per-unit state ------------------------------ */
    uint8_t  selected_unit;       /**< raw unit from control word bits 7-9    */
    bool     disk_selected;       /**< a unit 0..3 is selected (oracle: disk) */
    bool     disk_unit_not_ready[ND_SMD_MAX_UNITS]; /**< per-unit bit 13      */
    bool     on_cylinder[ND_SMD_MAX_UNITS];         /**< per-unit bit 14      */

    int32_t  seek_complete_bits;  /**< seek-condition bits 0-7 (one per unit) */
    bool     seek_error;          /**< seek-condition bit 11 (M7 clears it)   */

    nd_smd_op device_operation;   /**< control word bits 11-14                */

    /* --- register values ---------------------------------------------- */
    uint16_t core_address;        /**< core address bits 0-15                 */
    uint16_t core_address_hi;     /**< core address bits 16-23                */
    uint16_t word_counter;        /**< word count bits 0-15                   */
    uint16_t word_counter_hi;     /**< word count bits 16-23                  */
    uint16_t ecc_control;         /**< ECC control (bit 0 reset, bit 1 force) */
    uint16_t ecc_control_hi;      /**< ECC control HI byte                    */
    uint16_t ecc_pattern;         /**< ECC pattern register                   */
    uint16_t ecc_count;           /**< ECC count register                     */
    int32_t  block_address_i;     /**< head b8-15, sector b0-7                */
    int32_t  block_address_ii;    /**< cylinder                               */

    /* --- flip-flops (15MHz card has them; latch HI/LO of the two-word    */
    /*     address / word-count registers). ClearFlipFlops resets them.    */
    bool     maw_ff;              /**< memory (core) address WRITE flip-flop  */
    bool     mar_ff;             /**< memory (core) address READ flip-flop   */
    bool     wcw_ff;             /**< word-counter WRITE flip-flop           */
    bool     wcr_ff;             /**< word-counter READ flip-flop            */
    bool     wc_eccw_ff;         /**< ECC-control WRITE flip-flop            */

    /* --- live command geometry (latched on GO from the selected unit) - */
    nd_smd_phase phase;           /**< current phase                          */
    uint8_t  unit;                /**< selected drive for this command        */
    uint32_t mem_addr;            /**< running ND word address                */
    uint64_t position;            /**< running BYTE position in the media     */
    uint32_t words_left;          /**< words still to move                    */
    uint32_t geo_heads;           /**< heads per cylinder (from unit size)    */
    uint32_t geo_spt;             /**< sectors per track                      */
    uint32_t geo_max_cyl;         /**< maximum cylinder count                 */
    uint32_t geo_bps;             /**< bytes per sector (always 1024)         */

    /* --- buffers ------------------------------------------------------- */
    uint16_t block_buf[ND_DMA_MAX_WORDS]; /**< the ONE block data buffer      */

    /* --- request structs borrowed by the shared engines --------------- */
    nd_dma_request     dreq;      /**< at most one DMA request in flight      */
    nd_storage_request sreq;      /**< at most one storage request in flight  */
} nd_smd;

/**
 * Initialise an SMD controller core. Defaults to the ECC / single-write model
 * (no register flip-flops) - the card that boots the SMD image. Call
 * nd_smd_set_controller(..., ND_SMD_CTRL_SMD_15MHZ) for the two-write 15MHz card.
 *
 * @param s          instance to initialise (not allocated by this call)
 * @param thumbwheel 0 -> base 01540 ident 017; 1 -> base 01550 ident 020;
 *                   2 -> base 00540 ident 023; 3 -> base 00550 ident 006.
 *                   Any other value is rejected (returns false).
 * @param hal        bus services (passed through to nd_device for irq_set).
 * @param ctx        HAL context passed back to every hal call.
 * @param dma        the shared DMA engine (REQUIRED - this is a DMA device).
 * @param store      the shared block storage queue (REQUIRED).
 * @return true on success, false on a NULL required argument or bad thumbwheel.
 */
bool nd_smd_init(nd_smd *s,
                 uint8_t thumbwheel,
                 const nd_bus_hal *hal,
                 void *ctx,
                 nd_dma_engine *dma,
                 nd_storage_queue *store);

/**
 * Select the controller model at runtime (default after nd_smd_init is
 * ND_SMD_CTRL_ECC_DISC). Sets s->controller and derives s->has_flipflops.
 * Call after nd_smd_init. Safe to call again; a NULL s is ignored.
 *
 * This is deliberately a post-init setter rather than an nd_smd_init argument:
 * nd_smd_init's signature is shared by every consumer of the portable core
 * (this firmware, the host tests, AND the ND-120 Verilator sim), so changing it
 * would break those call sites - including the equivalence-gate build we must
 * not touch. The RTL counterpart is the ND_SMD.v `has_wc_flipflop` strap input;
 * a gate run must drive the strap to match the controller set here.
 */
void nd_smd_set_controller(nd_smd *s, nd_smd_controller controller);

/** True if the selected controller uses the HI/LO register-load flip-flops. */
static inline bool nd_smd_has_flipflops(const nd_smd *s)
{
    return s->has_flipflops;
}

/** Convenience: the nd_device view of this core. */
static inline nd_device *nd_smd_device(nd_smd *s)
{
    return &s->base;
}

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_SMD_H */
