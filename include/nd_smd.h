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
** cross-checked against nd100x src/devices/smd/device_smd.c + disk_smd.c.**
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
**   1  error interrupt enabled    9  data error (test / long mode)       **
**   2  active                     10 comparer error                      **
**   3  finished with an operation 11 DMA channel error (never set)      **
**   4  hardware error = inclusive 12 abnormal completion                 **
**      OR of 5-10 and seekErr     13 disk unit NOT ready (FORCED 1 when   **
**   5  illegal load                  no disk selected / attached)        **
**   6  time out                   14 on cylinder (0 with no pack)        **
**   7  hardware error 2           15 register multiplex bit (CWR)        **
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

/** Device ticks from activation to the end of a data transfer, at the least,
 *  and the time of a seek to the cylinder the heads are on. nd100x's
 *  IODELAY_HDD_SMD. A test-mode transfer takes this too: it has no disc in it. */
#define ND_SMD_END_DELAY_TICKS 10u

/* THE DRIVE'S TIMING, as in nd100x (device_smd.c). One tick is one ND-100
 * instruction, 527.5 a ms (nd_bus_hal.ticks). The figures are the CDC SMD family's
 * (DISC-75MB is a CDC 9762), from the CDC 976x brochure of March 1977:
 *   3600 r/min: one revolution 16.7 ms
 *   accessing: one track 6 ms, average 30 ms, full stroke 55 ms
 * NOT in the brochure: the curve between those points. Two straight lines here,
 * the average at a third of the stroke, as "average seek" is commonly meant.
 *
 * Programs depend on it. DISC-TEMA PARITY-CHECK reads the status right after the
 * GO and wants "active", also when a clock interrupt came between; FUNCTION test 5
 * loads a register after a seek and wants an illegal load, the heads still moving. */
#define ND_SMD_MS_X10_TO_TICKS(ms_x10) (((ms_x10) * 5275u) / 100u)
#define ND_SMD_REVOLUTION_TICKS        ND_SMD_MS_X10_TO_TICKS(167u)
#define ND_SMD_SEEK_ONE_TRACK_TICKS    ND_SMD_MS_X10_TO_TICKS(60u)
#define ND_SMD_SEEK_AVERAGE_TICKS      ND_SMD_MS_X10_TO_TICKS(300u)
#define ND_SMD_SEEK_FULL_STROKE_TICKS  ND_SMD_MS_X10_TO_TICKS(550u)

/** Device ticks a Seek Complete Search (M6) waits for a seek-complete pulse
 *  before the controller timeout (status bit 6). nd100x's SMD_TIMEOUT_TICKS:
 *  500 ms, longer than the longest seek. */
#define ND_SMD_TIMEOUT_TICKS 263750u

/** tick() looks at one unit's pack every this many ticks. */
#define ND_SMD_PACK_TICKS 64u

/** Largest sectors per track a Write Format table entry holds (nd100x
 *  SMD_MAX_SECTORS_PER_TRACK). Every layout in nd_smd.c has fewer. */
#define ND_SMD_MAX_SECTORS_PER_TRACK 64u

/** Tracks with non-natural address fields (written by M5) the controller can
 *  keep, for all units together. nd100x grows its table without limit; this
 *  library does not allocate. See SMD-T2 in docs/limitations.md. */
#define ND_SMD_MAX_FORMATTED_TRACKS 16u

/** Words per sector in memory in long mode (ECC control bit 2, ND-11.020.01
 *  sec 2.8): 512 data words, the 56-bit ECC and the 8-bit end of record. */
#define ND_SMD_LONG_SECTOR_WORDS 516u

/**
 * Device operation codes (control word bits 11-14). Mirrors the oracle's
 * DeviceOperation enum M0..M9.
 *
 * Data transfers: M0 read, M1 write, M2 read parity (words counted, no memory
 *   cycle) and M3 compare (compare error b10 on a mismatch). Each sector's
 *   address field is checked against the Write Format table first; test mode
 *   (control bit 3) runs them against the pattern generator, without the disc; long mode
 *   (ECC control bit 2) moves 516 words per sector.
 * M4 initiate seek and M7 return to zero end at once; the drive then drops
 *   on-cylinder and raises it again when its heads arrive.
 * M5 write format keeps non-natural address fields (ND_SMD_MAX_FORMATTED_TRACKS).
 * M6 seek complete search waits for a seek-complete pulse or times out.
 * M8 run ECC ends at once with no ECC computation (not modelled).
 * M9 select release drops the unit selection.
 * See nd_smd.c for the per-op divergences (notably: the oracle leaves M8/M9
 * with no completion, which would HANG a guest - this port completes them).
 */
typedef enum
{
    ND_SMD_OP_READ            = 0,  /**< M0 read transfer                 */
    ND_SMD_OP_WRITE           = 1,  /**< M1 write transfer                */
    ND_SMD_OP_READ_PARITY     = 2,  /**< M2 read-parity transfer (no memory) */
    ND_SMD_OP_COMPARE         = 3,  /**< M3 compare transfer              */
    ND_SMD_OP_INITIATE_SEEK   = 4,  /**< M4 initiate seek                 */
    ND_SMD_OP_WRITE_FORMAT    = 5,  /**< M5 write format                  */
    ND_SMD_OP_SEEK_COMPLETE   = 6,  /**< M6 seek-complete search          */
    ND_SMD_OP_RETURN_TO_ZERO  = 7,  /**< M7 return-to-zero seek           */
    ND_SMD_OP_RUN_ECC         = 8,  /**< M8 run ECC operation (no ECC math) */
    ND_SMD_OP_SELECT_RELEASE  = 9   /**< M9 select release                */
} nd_smd_op;

/**
 * Controller model. Selects the 24-bit register loading protocol, mirroring the
 * nd100x oracle's controllerType / hasFlipFlops:
 *
 *  - The 15MHz SMD (ND632) and the 10MHz SMD load the 24-bit core address and
 *    word counter through ONE shared **flip-flop** (ma_wc_ff below, 4E on card
 *    3044). The FIRST write of a pair loads all 24 bits (bits 16-23 from A bits
 *    0-7, bits 0-15 from A); the second loads bits 0-15 only. Reads give bits
 *    0-15 first, then bits 16-23. Full 24-bit counts are possible.
 *  - The older ECC / BIG-DISC controllers have **no flip-flops**: each of those
 *    registers loads its full value in a SINGLE write, and core-address bits
 *    16-17 come from **control-word bits 5-6** instead of a second write.
 *
 * The mass-storage BOOT works on both: the ND-120 microcode writes the word
 * counter register ONCE (value 002000). On the flip-flop card that is the first
 * write of a pair, so it loads 00 002000 = 1024 words; on a single-write card it
 * loads 002000 = 1024 directly. (An earlier version of this file modelled the
 * flip-flop card as "first write = HI byte only", which made that single write
 * a zero-length boot and was the reason the ECC card was once made the default.
 * The card 3044 logic diagram, ND-11.020.01 scan page 118, shows the 24-bit
 * first load; nd100x and ND_SMD.v in nd-120 model it the same way.)
 *
 * Default: ND_SMD_CTRL_SMD_15MHZ, as in nd100x and ND_SMD.v (HAS_WC_FLIPFLOP=1).
 */
typedef enum
{
    ND_SMD_CTRL_SMD_15MHZ = 0, /**< ND632: shared 24-bit flip-flop (DEFAULT)      */
    ND_SMD_CTRL_SMD_10MHZ,     /**< 10MHz SMD: also flip-flops (per the oracle)   */
    ND_SMD_CTRL_ECC_DISC,      /**< ECC disk controller: single-write, no flip-flops */
    ND_SMD_CTRL_BIG_DISC       /**< BIG DISC controller: single-write, no flip-flops */
} nd_smd_controller;

/**
 * The device's phase machine. Exactly one nd_dma_request OR nd_storage_request
 * is outstanding at a time; each phase submits the next from the previous one's
 * completion callback. M4, M7, M8, M9 and the errors found when they or M5 are
 * activated end inside the IOX that activated them and never leave IDLE. For a
 * data transfer (M0-M3) that IOX only takes the registers over and leaves the
 * phase at START_DISC; tick() does the rest of the start, one START step a tick:
 * a real bus waits at most 8 us, and the whole start in one piece took up to
 * 6 us on the RP2350 (measured). A data transfer and M5 end LATER, through
 * tick(), in END_PENDING; M6 waits in SEARCH. tick() also runs the drives' seeks
 * (seek_delay).
 */
typedef enum
{
    ND_SMD_PHASE_IDLE = 0,       /**< no command running                     */
    ND_SMD_PHASE_STORAGE_READ,   /**< reading one block: disk -> block_buf    */
    ND_SMD_PHASE_DMA_TO_MEM,     /**< writing one block: block_buf -> ND mem  */
    ND_SMD_PHASE_DMA_FROM_MEM,   /**< reading one block: ND mem -> block_buf  */
    ND_SMD_PHASE_WRITE_FILL,     /**< M1: zero to the end of the last sector  */
    ND_SMD_PHASE_DMA_COMPARE,    /**< M3: ND mem words compared as they come  */
    ND_SMD_PHASE_STORAGE_WRITE,  /**< writing one block: block_buf -> disk     */
    ND_SMD_PHASE_TEST_TO_MEM,    /**< test mode M0: pattern -> ND mem          */
    ND_SMD_PHASE_TEST_COMPARE,   /**< test mode M3: ND mem vs pattern           */
    ND_SMD_PHASE_FORMAT_FETCH,   /**< M5: one track's address fields -> cmp_buf */
    ND_SMD_PHASE_SEARCH,         /**< M6: waiting for a seek-complete pulse    */
    ND_SMD_PHASE_END_PENDING,    /**< done; ends end_delay ticks after the GO  */
    ND_SMD_PHASE_START_DISC,     /**< GO taken: the layout for the image size  */
    ND_SMD_PHASE_START_CHECK,    /**< block address and write protect          */
    ND_SMD_PHASE_START_FIELDS,   /**< address fields, one sector a tick        */
    ND_SMD_PHASE_START_RUN,      /**< the operation itself begins              */
    ND_SMD_PHASE_START_FORMAT    /**< M5 accepted: tick() fetches the first fields */
} nd_smd_phase;

/**
 * One track whose address fields, written by Write Format (M5), are not the
 * natural ones (word 0 = cylinder, word 1 = head << 8 | sector). nd100x
 * SmdTrackFormat (disk_smd.h). The fields live in memory only: the image file
 * holds data fields (nd100x BUGS.md S4).
 */
typedef struct
{
    uint8_t  unit;                                      /**< drive unit 0-3  */
    uint8_t  head;                                      /**< surface         */
    uint16_t cylinder;                                  /**< cylinder        */
    uint16_t field[ND_SMD_MAX_SECTORS_PER_TRACK][2];   /**< per sector      */
} nd_smd_track_format;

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
     * cleared by reset (MASTER CLEAR). Default: 15 MHz flip-flop card
     * (has_flipflops = true), as in nd100x. The equivalent RTL knob is the
     * ND_SMD.v HAS_WC_FLIPFLOP parameter (also defaulting to 1); the two MUST
     * agree per instance. */
    nd_smd_controller controller;    /**< selected card model (default 15MHz)  */
    bool              has_flipflops; /**< 15/10MHz -> true; ECC/BIG -> false    */

    /* --- status register flags (status word bits) --------------------- */
    bool     int_enabled;         /**< bit 0  - interrupt enable (not-active) */
    bool     err_int_enabled;     /**< bit 1  - interrupt enable on errors    */
    bool     active;              /**< bit 2  - controller busy (GO latched)  */
    bool     ready_for_transfer;  /**< bit 3  - ready for transfer            */
    bool     illegal_load;        /**< bit 5  - loaded a register while active*/
    bool     time_out;            /**< bit 6  - M6 search / M5 count timeout  */
    bool     hw_error2;           /**< bit 7  - hardware error 2              */
    bool     address_mismatch;    /**< bit 8  - block address out of bounds   */
    bool     crc_error;           /**< bit 9  - data error (test / long mode) */
    bool     comparer_error;      /**< bit 10 - M3 compare mismatch           */
    bool     channel_error;       /**< bit 11 - buffer over/underrun, bus error */
    bool     abnormal_completion; /**< bit 12 - an error ended the command    */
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

    /* Units with a seek (M4/M7) given and not yet used by a transfer (nd100x
     * seekIssuedMask). M6 waits for a seek-complete pulse of one of these;
     * with none there is no pulse to find and M6 times out. */
    uint8_t  seek_issued_mask;

    /* The drives' own seeks: how long the heads take, from seek_from on (0 = not seeking)
     * and whether it is a return to zero, which raises on-cylinder but no
     * seek-complete pulse (nd100x smd_seek_end / smd_rtz_end). */
    uint32_t seek_delay[ND_SMD_MAX_UNITS];
    bool     seek_rtz[ND_SMD_MAX_UNITS];
    uint32_t arm[ND_SMD_MAX_UNITS];   /**< the cylinder the heads are on, or on the
                                       *   way to: where the next seek starts. A
                                       *   drive powers up at cylinder 0. Changed
                                       *   by the command under way only. */

    nd_smd_op device_operation;   /**< control word bits 11-14                */
    nd_smd_op op;                 /**< the operation latched at activation    */

    /* --- register values ---------------------------------------------- */
    uint16_t core_address;        /**< core address bits 0-15                 */
    uint16_t core_address_hi;     /**< core address bits 16-23                */
    uint16_t word_counter;        /**< word count bits 0-15                   */
    uint16_t word_counter_hi;     /**< word count bits 16-23                  */
    uint16_t ecc_control;         /**< ECC control (bit 0 reset, 1 force, 2 long) */
    uint16_t ecc_pattern;         /**< ECC pattern register                   */
    uint16_t ecc_count;           /**< ECC count register                     */
    int32_t  block_address_i;     /**< head b8-15, sector b0-7                */
    int32_t  block_address_ii;    /**< cylinder                               */

    /* --- flip-flops. ClearFlipFlops resets them.                         */
    /* ma_wc_ff is the 15 MHz card's memory address / word count flip-flop */
    /* (4E on card 3044, logic diagram ND-11.020.01 scan page 118; read    */
    /* gate by gate in the nd-120 repository, Logisim/ND-BUS-DEVICES/      */
    /* SMD-3044). ONE flip-flop for the core address (+1 write, +0 read    */
    /* with CWR=0) and the word count (+7 write with CWR=0, +0 read with   */
    /* CWR=1), writes and reads alike; not toggled by +3, +5 or the ECC    */
    /* control register. false = the next access is the FIRST of a pair.  */
    /* The first write loads all 24 bits (bits 16-23 from A bits 0-7,      */
    /* bits 0-15 from A), the second bits 0-15 only. The first read gives  */
    /* bits 0-15, the second bits 16-23. Reset by device clear, a status   */
    /* read and the end of a transfer.                                     */
    /* The ECC control register (+7, CWR=1) is loaded in ONE write and has */
    /* no flip-flop (see smd_write_ecc_control).                           */
    bool     ma_wc_ff;            /**< memory address / word count flip-flop  */

    /* --- live command geometry (latched on GO from the selected unit) - */
    nd_smd_phase phase;           /**< current phase                          */
    uint8_t  unit;                /**< selected drive for this command        */
    uint32_t mem_addr;            /**< running ND word address                */
    uint64_t position;            /**< running BYTE position in the media     */
    uint32_t words_left;          /**< words still to move                    */
    uint32_t chunk_words;         /**< words in the block now in flight       */
    uint32_t chunk_sectors;       /**< whole sectors the block covers on disk */
    uint32_t chunk_offset;        /**< words of the block passed a failed cycle */
    uint32_t mismatch_at;         /**< M3: first word that differed; none = chunk_words */
    uint32_t fill_at;             /**< WRITE_FILL: next word to zero          */
    uint64_t ecc_reg;             /**< long mode: ECC shift register          */
    uint32_t ecc_words;           /**< long mode: data words shifted into it  */
    bool     long_mode;           /**< this transfer runs in long mode        */
    uint32_t test_index;          /**< test mode: next pattern word number    */

    /* The word buffer between the disc side and the memory, in test mode: there
     * the disc side is the card's own oscillator and waits for nobody
     * (smd_buffer_run). */
    volatile uint32_t buf_mem;    /**< words the memory side has moved (bus side counts) */
    uint32_t buf_disc;            /**< words the oscillator has moved         */
    uint32_t buf_total;           /**< words of the transfer; 0 = not looked at */
    uint32_t buf_rest;            /**< ninths of a word left over             */
    uint64_t buf_from;            /**< up to when buf_disc is counted         */
    bool     buf_runs;            /**< the oscillator side has begun          */
    uint64_t calls;               /**< of tick(): the time without a clock (nd_hal_now) */
    uint64_t end_from;            /**< the GO: the drive's time counts from it */
    uint32_t end_delay;           /**< how long the drive takes for the command */
    uint64_t search_from;         /**< M6: when the search began              */
    uint64_t seek_from[ND_SMD_MAX_UNITS]; /**< when the heads began to move  */
    /** The layout of each unit's pack, looked up by tick() when a pack is
     *  mounted, so that a seek does not search for it in the register write. */
    struct
    {
        uint64_t image_bytes;
        uint16_t heads, spt, cylinders;   /**< heads 0: not looked up yet */
    } pack[ND_SMD_MAX_UNITS];
    uint64_t pack_from;           /**< when tick() last looked at a pack      */
    uint8_t  pack_unit;           /**< whose                                  */

    uint64_t geo_image_bytes;     /**< the unit size the geometry is for      */
    uint32_t geo_heads;           /**< heads per cylinder (from unit size)    */
    uint32_t geo_spt;             /**< sectors per track                      */
    uint32_t geo_max_cyl;         /**< maximum cylinder count                 */
    uint32_t geo_bps;             /**< bytes per sector (always 1024)         */

    /* --- bus side -> disc side ------------------------------------------ *
     * A register write may come in an interrupt, in the middle of the disc
     * side's work (nd_bus_hal.lock). It never touches a running command or a
     * queue: it leaves one of these. */
    bool          go_pending;     /**< a GO waits: 'go' is the command          */
    volatile bool aborted;        /**< device clear: the command under way ends *
                                   *   without showing in any register         */
    volatile bool no_dma;         /**< master clear: ... and moves no more words */
    struct
    {
        nd_smd_op op;
        uint8_t   unit;
        bool      read_only;
        bool      test_mode;
        bool      long_mode;      /**< ECC control bit 2                      */
        uint64_t  image_bytes;
        uint32_t  cylinder, head, sector;
        uint32_t  mem_addr, words;
        uint64_t  at;             /**< when it was given                      */
    } go;

    /* --- taken over at the GO, used by the START steps ----------------- */
    uint64_t start_image_bytes;   /**< the unit's image size at the GO        */
    bool     start_read_only;     /**< the unit was write protected at the GO */
    bool     cmd_test_mode;       /**< test mode when the GO was given: the control
                                   *   word may change after a device clear    */
    bool     cmd_long_mode;       /**< ECC control bit 2, likewise             */
    uint32_t start_cylinder;      /**< block address: cylinder                */
    uint32_t start_head;          /**< block address: head                    */
    uint32_t start_sector;        /**< block address: sector                  */
    uint32_t field_cylinder;      /**< START_FIELDS: the sector to look for   */
    uint32_t field_head;          /**< START_FIELDS: its head                 */
    uint32_t field_sector;        /**< START_FIELDS: its number on the track  */
    uint32_t field_count;         /**< START_FIELDS: sectors left to look for */

    /* --- Write Format (M5) -------------------------------------------- */
    uint32_t fmt_tracks_left;     /**< tracks still to fetch                  */
    uint32_t fmt_cylinder;        /**< cylinder of the track being fetched    */
    uint32_t fmt_head;            /**< head of the track being fetched        */
    nd_smd_track_format formats[ND_SMD_MAX_FORMATTED_TRACKS]; /**< all units */
    uint32_t format_count;        /**< entries in use in formats[]            */

    /* --- buffers ------------------------------------------------------- */
    uint16_t block_buf[ND_DMA_MAX_WORDS]; /**< the ONE block data buffer      */
    uint16_t cmp_buf[ND_DMA_MAX_WORDS];   /**< M5: address fields; DMA target of M3 */

    /* --- request structs borrowed by the shared engines --------------- */
    nd_dma_request     dreq;      /**< at most one DMA request in flight      */
    nd_storage_request sreq;      /**< at most one storage request in flight  */
} nd_smd;

/** tick() can go on now: it waits for no DMA, no storage, no seek-complete search
 *  and not for the drive (without a clock a wait for the drive counts as work: it
 *  is tick() that lets the time pass). For a consumer that calls tick()
 *  only when there is something to do. From either side. */
bool nd_smd_has_work(const nd_smd *s);

/** No command under way and none waiting for tick() to begin it. */
static inline bool nd_smd_idle(const nd_smd *s)
{
    return s->phase == ND_SMD_PHASE_IDLE && !s->go_pending;
}

/**
 * Initialise an SMD controller core. Defaults to the 15MHz card with the
 * memory address / word count flip-flop (ND_SMD_CTRL_SMD_15MHZ), as nd100x and
 * ND_SMD.v do. Call nd_smd_set_controller(..., ND_SMD_CTRL_ECC_DISC) for the
 * single-write ECC card.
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
 * ND_SMD_CTRL_SMD_15MHZ). Sets s->controller and derives s->has_flipflops.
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
