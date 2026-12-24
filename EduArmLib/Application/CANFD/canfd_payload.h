#ifndef CANFD_PAYLOAD_H
#define CANFD_PAYLOAD_H

#include <stdint.h>

static inline uint16_t Read_U16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t Read_U32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

#endif /* CANFD_PAYLOAD_H */

 
