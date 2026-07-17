/**************************************************************************
** ND STORAGE BACKEND                                                     **
**                                                                        **
** Where a device core gets its media from. Deliberately the same         **
** request/deliver shape as the existing backend ports that already work  **
** in nd-120 (process_verilog_tape / _floppy / _smd in                    **
** simDevices/NDBus.cpp, and the byte_req/byte_valid port on              **
** ND_TAPE_400.v), so a host file and an SD card are interchangeable      **
** without the core noticing.                                             **
**                                                                        **
** Ronny Hansen                                                           **
***************************************************************************/

#ifndef ND_STORAGE_H
#define ND_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>   /* NULL only */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * A byte/block source. Members not relevant to a device are NULL
 * (TAPE-400 uses get_byte + rewind only).
 */
typedef struct nd_storage
{
    /**
     * Fetch the next byte from a sequential stream (papertape).
     *
     * @return 0..255 on success, or -1 at end of media / no media.
     *
     * NOTE the -1. Both existing implementations mask the result
     * (`getc(f) & 0377` in NDDevices.cpp:165, `w & 0xFF` in the
     * process_verilog_tape server), which turns EOF into 0377 and makes
     * their EOF branch dead code. This contract does NOT repeat that:
     * EOF is reported honestly and nd_tape400.c handles it explicitly.
     */
    int (*get_byte)(void *ctx);

    /** Rewind a sequential stream to the start. Used on device clear. */
    void (*rewind)(void *ctx);

    /** Random-access block read (floppy/SMD). Phase 3. */
    bool (*read_block)(void *ctx, uint32_t lba, uint16_t *buffer, uint32_t words);

    /** Random-access block write (floppy/SMD). Phase 3. */
    bool (*write_block)(void *ctx, uint32_t lba, const uint16_t *buffer, uint32_t words);

    /** Passed back to every call above. */
    void *ctx;
} nd_storage;

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ND_STORAGE_H */
