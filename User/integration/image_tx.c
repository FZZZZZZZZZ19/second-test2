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

/* Build chunk `t->index` from the payload already in t->image. */
static void build_chunk(ImageTx *t) {
    uint8_t *b = t->chunk;
    unsigned off = (unsigned)t->index * IMG_TX_CHUNK;
    unsigned left = IMG_TX_PAYLOAD - off;
    unsigned len = left < IMG_TX_CHUNK ? left : IMG_TX_CHUNK;
    b[0] = 0xAA; b[1] = 0x55; b[2] = 0x49; b[3] = 0x4D;
    b[4] = IMG_TX_FORMAT_GRAY4;
    put16(b + 5, IMG_TX_W);
    put16(b + 7, IMG_TX_H);
    put16(b + 9, t->seq);
    b[11] = t->index;
    b[12] = t->chunks;
    b[13] = (uint8_t)len;
    memcpy(b + IMG_TX_HDR, t->image + off, len);
    uint16_t crc = app_crc16_ccitt(b + 4, IMG_TX_HDR - 4u + len);
    put16(b + IMG_TX_HDR + len, crc);
    t->chunk_len = (uint16_t)(IMG_TX_HDR + len + 2u);
    t->pos = 0;
}

bool image_tx_begin(ImageTx *t, const uint8_t *pixels, unsigned w, unsigned h, unsigned stride, uint32_t now_ms) {
    if (t->busy || !pixels || w != APP_WIDTH || h != APP_HEIGHT || stride < w)
        return false;
    uint8_t *out = t->image;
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
    t->seq++;
    t->index = 0;
    t->chunks = (uint8_t)IMG_TX_CHUNKS;
    t->resend_only = false;
    t->started_ms = now_ms;
    t->started = true;
    t->busy = true;
    build_chunk(t);
    return true;
}

bool image_tx_resend(ImageTx *t, uint16_t seq, uint8_t index) {
    if (t->busy || t->seq != seq || index >= t->chunks)
        return false;
    t->index = index;
    build_chunk(t);
    t->gap_until_ms = 0;
    t->busy = true;
    t->resend_only = true;
    return true;
}

unsigned image_tx_pump(ImageTx *t, bool (*ready)(void), void (*put)(uint8_t), unsigned max_bytes,
                       uint32_t now_ms) {
    unsigned n = 0;
    if (!t->busy || (int32_t)(t->gap_until_ms - now_ms) > 0)
        return 0;
    while (t->busy && n < max_bytes && ready()) {
        put(t->chunk[t->pos++]);
        n++;
        if (t->pos >= t->chunk_len) {
            if (t->resend_only) {
                t->resend_only = false;
                t->busy = false;
            } else if (++t->index >= t->chunks)
                t->busy = false;
            else {
                build_chunk(t);
                /* 块之间留一点空隙，让蓝牙模块把缓冲排空，避免丢字节 */
                t->gap_until_ms = now_ms + APP_IMG_CHUNK_GAP_MS;
                break;
            }
        }
    }
    return n;
}
