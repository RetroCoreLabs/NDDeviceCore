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

/* The shared code uses no C library (tools/check-layering.sh). */
static inline void clear_bytes(uint8_t *to, uint32_t count)
{
    while (count-- > 0u)
    {
        *to++ = 0;
    }
}

static inline void copy_bytes(uint8_t *to, const uint8_t *from, uint32_t count)
{
    while (count-- > 0u)
    {
        *to++ = *from++;
    }
}

static inline void copy_text(uint8_t *to, const char *from, uint32_t count)
{
    while (count-- > 0u)
    {
        *to++ = (uint8_t)*from++;
    }
}

static inline void put_16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

static inline void put_24(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 16);
    put_16(p + 1, v);
}

static inline void put_32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    put_24(p + 1, v);
}

static inline uint32_t get_16(const uint8_t *p)
{
    return ((uint32_t)p[0] << 8) | p[1];
}

static inline uint32_t get_24(const uint8_t *p)
{
    return ((uint32_t)p[0] << 16) | get_16(p + 1);
}

static inline uint32_t get_32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | get_24(p + 1);
}

static inline uint32_t smaller(uint32_t a, uint32_t b)
{
    return a < b ? a : b;
}

#endif /* ND_SCSI_BYTES_H */
