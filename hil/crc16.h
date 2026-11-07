/* CRC-16/CCITT-FALSE. Shared verbatim by host and target so a framing bug
 * cannot hide behind two different implementations. */
#ifndef PX1_CRC16_H
#define PX1_CRC16_H
#include <stdint.h>
#include <stddef.h>

static inline uint16_t px1_crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}
#endif
