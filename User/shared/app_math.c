/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "core_math.h"
#include <math.h>
float app_clamp(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
int32_t app_count_delta(uint16_t now, uint16_t previous) {
    uint16_t d = (uint16_t)(now - previous);
    return d < 32768u ? (int32_t)d : (int32_t)d - 65536;
}
/* 增量 CRC-32（zlib 同款），返回未取反的中间值；首块传 APP_CRC32_INIT。 */
uint32_t app_crc32_update(uint32_t crc, const uint8_t *data, size_t size) {
    for (size_t i = 0; i < size; i++) {
        crc ^= data[i];
        for (unsigned j = 0; j < 8; j++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc;
}

uint32_t app_crc32(const uint8_t *data, size_t size) {
    uint32_t crc = ~0u;
    for (size_t i = 0; i < size; i++) {
        crc ^= data[i];
        for (unsigned j = 0; j < 8; j++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

uint16_t app_crc16_ccitt(const uint8_t *data, size_t size) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < size; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned j = 0; j < 8; j++)
            crc = (uint16_t)((crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1));
    }
    return crc;
}
