/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "image_tx.h"
#include "core_math.h"
#include <math.h>
#include <string.h>

static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

void image_tx_init(ImageTx *t) {
    memset(t, 0, sizeof *t);
}

void image_tx_rearm(ImageTx *t) {
    if (!t->busy)
        t->started = false;
}

bool image_tx_busy(const ImageTx *t) {
    return t->busy;
}

void image_tx_abort(ImageTx *t) {
    t->busy = false;
}

bool image_tx_due(const ImageTx *t, uint32_t now_ms, float period_s) {
    if (t->busy || !isfinite(period_s) || period_s <= 0)
        return false;
    return !t->started || (uint32_t)(now_ms - t->started_ms) >= (uint32_t)(period_s * 1000.0f + .5f);
}

bool image_tx_begin(ImageTx *t, const uint8_t *pixels, unsigned w, unsigned h, unsigned stride, uint32_t now_ms) {
    if (t->busy || !pixels || w != APP_WIDTH || h != APP_HEIGHT || stride < w)
        return false;
    uint8_t *b = t->buf;
    b[0] = 0xAA; b[1] = 0x55; b[2] = 0x49; b[3] = 0x4D;
    b[4] = IMG_TX_FORMAT_GRAY4;
    put16(b + 5, IMG_TX_W);
    put16(b + 7, IMG_TX_H);
    t->seq++;
    put16(b + 9, t->seq);
    put16(b + 11, IMG_TX_PAYLOAD);
    uint8_t *out = b + IMG_TX_HEADER;
    for (unsigned y = 0; y < IMG_TX_H; y++) {
        const uint8_t *rows = pixels + (2 * y) * stride;
        for (unsigned x = 0; x < IMG_TX_W; x += 2) {
            unsigned n[2];
            for (unsigned k = 0; k < 2; k++) {
                unsigned sx = 2 * (x + k), sum = 0;
                for (unsigned dy = 0; dy < 2; dy++)
                    for (unsigned dx = 0; dx < 2; dx++)
                        sum += rows[dy * stride + sx + dx];
                n[k] = sum >> 6; /* mean of 4 pixels (128 max), then >> 4 for the nibble */
            }
            *out++ = (uint8_t)((n[0] << 4) | n[1]);
        }
    }
    uint32_t crc = app_crc32(b, IMG_TX_HEADER + IMG_TX_PAYLOAD);
    for (unsigned i = 0; i < 4; i++)
        out[i] = (uint8_t)(crc >> (8 * i));
    t->pos = 0;
    t->len = IMG_TX_FRAME;
    t->started_ms = now_ms;
    t->started = true;
    t->busy = true;
    return true;
}

unsigned image_tx_pump(ImageTx *t, bool (*ready)(void), void (*put)(uint8_t), unsigned max_bytes) {
    unsigned n = 0;
    while (t->busy && n < max_bytes && ready()) {
        put(t->buf[t->pos++]);
        n++;
        if (t->pos >= t->len)
            t->busy = false;
    }
    return n;
}
