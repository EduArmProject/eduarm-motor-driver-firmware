/** @file canfd_payload.h
 *  @brief Little-endian read/write of EduArm CAN-FD payloads.
 *  @details Explicit helpers, no packed-struct cast: the byte order is
 *           that of the protocol specification on all targets.
 */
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

/** @brief Reads a little-endian int32 (MOVE angle in mdeg). */
static inline int32_t Read_I32(const uint8_t *p)
{
    return (int32_t)Read_U32(p);
}

/** @brief Writes a little-endian uint16. */
static inline void Write_U16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

/** @brief Writes a little-endian int16. */
static inline void Write_I16(uint8_t *p, int16_t v)
{
    Write_U16(p, (uint16_t)v);
}

/** @brief Writes a little-endian uint32. */
static inline void Write_U32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

/** @brief Writes a little-endian int32 (position report angles). */
static inline void Write_I32(uint8_t *p, int32_t v)
{
    Write_U32(p, (uint32_t)v);
}

#endif /* CANFD_PAYLOAD_H */

 
