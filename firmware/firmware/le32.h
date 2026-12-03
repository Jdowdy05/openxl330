#ifndef FW231_LE32_H
#define FW231_LE32_H
#include <stdint.h>

/* Byte access also accepts packet fields at an unaligned address. */
inline uint32_t fw_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
#endif
