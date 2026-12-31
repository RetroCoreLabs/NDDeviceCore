/**************************************************************************
** SCSI BYTES - numbers and texts in commands, answers and lists         **
**                                                                       **
** SCSI sends the high byte first. For the drives' own files only.       **
**                                                                       **
** Ronny Hansen                                                          **
***************************************************************************/

#ifndef ND_SCSI_BYTES_H
#define ND_SCSI_BYTES_H

#include <stdint.h>

/* The shared code uses no C library (tools/check-layering.sh).
 * Counted with an index: gcc 11 -O3 loses the limit of a moving pointer and warns
 * of a write past the end that cannot happen. */
/** Fill with zeros. */
static inline void clear_bytes(uint8_t *to, uint32_t count)
{
    uint32_t i;

    for (i = 0; i < count; i++)
    {
        to[i] = 0;
    }
}

/** Copy bytes; the two places must not overlap. */
static inline void copy_bytes(uint8_t *to, const uint8_t *from, uint32_t count)
{
    uint32_t i;

    for (i = 0; i < count; i++)
    {
        to[i] = from[i];
    }
}

/** Copy characters, without a zero at the end. */
static inline void copy_text(uint8_t *to, const char *from, uint32_t count)
{
    uint32_t i;

    for (i = 0; i < count; i++)
    {
        to[i] = (uint8_t)from[i];
    }
}

/** Write 16 bits, high byte first. */
static inline void put_16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

/** Write 24 bits, high byte first. */
static inline void put_24(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 16);
    put_16(p + 1, v);
}

/** Write 32 bits, high byte first. */
static inline void put_32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    put_24(p + 1, v);
}

/** Read 16 bits, high byte first. */
static inline uint32_t get_16(const uint8_t *p)
{
    return ((uint32_t)p[0] << 8) | p[1];
}

/** Read 24 bits, high byte first. */
static inline uint32_t get_24(const uint8_t *p)
{
    return ((uint32_t)p[0] << 16) | get_16(p + 1);
}

/** Read 32 bits, high byte first. */
static inline uint32_t get_32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | get_24(p + 1);
}

/** The smaller of two numbers. */
static inline uint32_t smaller(uint32_t a, uint32_t b)
{
    return a < b ? a : b;
}

#endif /* ND_SCSI_BYTES_H */
