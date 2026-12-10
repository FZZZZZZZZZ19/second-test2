#ifndef CORE_MATH_H
#define CORE_MATH_H
#include "app_types.h"
float app_clamp(float x, float lo, float hi);
int32_t app_count_delta(uint16_t now, uint16_t previous);
uint32_t app_crc32(const uint8_t *data, size_t size);
#define APP_CRC32_INIT (~0u)
uint32_t app_crc32_update(uint32_t crc, const uint8_t *data, size_t size);
/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), used by one picture chunk. */
uint16_t app_crc16_ccitt(const uint8_t *data, size_t size);
#endif
