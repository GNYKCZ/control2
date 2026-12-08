#ifndef WIRE_FORMAT_H
#define WIRE_FORMAT_H

#include <stdint.h>

/* CRC-16/CCITT-FALSE，帧初值由调用者置为 0xFFFF。 */
static inline uint16_t wire_crc_byte(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (unsigned bit=0; bit<8u; ++bit) {
        crc=(uint16_t)(((uint32_t)crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

static inline char wire_hex_digit(uint32_t value, unsigned shift)
{
    return "0123456789ABCDEF"[(value>>shift)&15u];
}

#endif
