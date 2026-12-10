#include "image_tx.h"
#include "core_math.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t pixels[APP_HEIGHT][APP_WIDTH + 4];
static uint8_t wire[4 * IMG_TX_CHUNK_MAX * IMG_TX_CHUNKS];
static unsigned wire_len;
static unsigned budget; /* how many bytes the fake port accepts before it reports "not ready" */
static uint32_t t_ms = 1;

static bool ready(void) { return budget > 0; }
static void put(uint8_t b) { assert(budget > 0 && wire_len < sizeof wire); budget--; wire[wire_len++] = b; }
static unsigned rd16(const uint8_t *p) { return (unsigned)p[0] | ((unsigned)p[1] << 8); }

/* Walk the wire and check every chunk; reassemble the payload into `out`. */
static void check_chunks(const uint8_t *b, unsigned len, uint8_t *out, unsigned *out_len, unsigned seq) {
    unsigned pos = 0, expect_idx = 0, total = 0;
    while (pos < len) {
        assert(len - pos >= IMG_TX_HDR);
        const uint8_t *c = b + pos;
        assert(c[0] == 0xAA && c[1] == 0x55 && c[2] == 0x49 && c[3] == 0x4D);
        assert(c[4] == IMG_TX_FORMAT_GRAY4);
        assert(rd16(c + 5) == IMG_TX_W && rd16(c + 7) == IMG_TX_H);
        assert(rd16(c + 9) == seq);
        assert(c[11] == expect_idx && c[12] == IMG_TX_CHUNKS);
        unsigned n = c[13];
        assert(n > 0 && n <= IMG_TX_CHUNK);
        unsigned chunk_len = IMG_TX_HDR + n + 2;
        assert(len - pos >= chunk_len);
        assert(rd16(c + IMG_TX_HDR + n) == app_crc16_ccitt(c + 4, IMG_TX_HDR - 4 + n));
        memcpy(out + expect_idx * IMG_TX_CHUNK, c + IMG_TX_HDR, n);
        total += n;
        expect_idx++;
        pos += chunk_len;
    }
    assert(pos == len && expect_idx == IMG_TX_CHUNKS && total == IMG_TX_PAYLOAD);
    *out_len = total;
}

int main(void) {
    static ImageTx t;
    static uint8_t payload[IMG_TX_PAYLOAD];
    image_tx_init(&t);
    for (unsigned y = 0; y < APP_HEIGHT; y++)
        for (unsigned x = 0; x < APP_WIDTH; x++)
            pixels[y][x] = (uint8_t)x;               /* gray ramp across the columns */
    assert(IMG_TX_CHUNKS == (IMG_TX_PAYLOAD + IMG_TX_CHUNK - 1) / IMG_TX_CHUNK);
    assert(IMG_TX_CHUNK_MAX == IMG_TX_HDR + IMG_TX_CHUNK + 2);

    /* Due immediately the first time, then once the period has passed. */
    assert(image_tx_due(&t, 1000, 3.0f) && !image_tx_due(&t, 1000, 0) && !image_tx_due(&t, 1000, -1));
    assert(image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 1000));
    assert(image_tx_busy(&t) && !image_tx_due(&t, 9000, 3.0f)); /* never while a picture is in flight */
    assert(!image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 1000));

    /* The port takes a few bytes at a time; the pump never sends more than it is allowed or ready for. */
    wire_len = 0;
    budget = 5;
    assert(image_tx_pump(&t, ready, put, 16, t_ms) == 5 && wire_len == 5 && image_tx_busy(&t));
    budget = 100;
    assert(image_tx_pump(&t, ready, put, 16, t_ms) == 16);
    budget = 0;
    assert(image_tx_pump(&t, ready, put, 16, t_ms) == 0);
    while (image_tx_busy(&t)) { budget = 7; image_tx_pump(&t, ready, put, 16, t_ms); t_ms += APP_IMG_CHUNK_GAP_MS; }

    /* Every chunk is self-contained: magic, geometry, sequence, index and its own CRC16. */
    unsigned got = 0;
    check_chunks(wire, wire_len, payload, &got, 1);

    /* Ramp: 输出像素取它在源图覆盖的那小块的平均值，再取高 4 位。 */
    for (unsigned x = 0; x < IMG_TX_W; x++) {
        unsigned x0 = (unsigned)((uint32_t)x * APP_WIDTH / IMG_TX_W);
        unsigned x1 = (unsigned)(((uint32_t)x + 1u) * APP_WIDTH + IMG_TX_W - 1u) / IMG_TX_W;
        if (x1 <= x0) x1 = x0 + 1u;
        if (x1 > APP_WIDTH) x1 = APP_WIDTH;
        unsigned sum = 0, cnt = 0;
        for (unsigned sx = x0; sx < x1; sx++) { sum += pixels[0][sx]; cnt++; }  /* 该行像素只与 x 有关 */
        unsigned want = (sum / cnt) >> 4;
        unsigned byte = payload[x / 2];
        unsigned value = (x & 1) ? (byte & 15) : (byte >> 4);
        assert(value == want);
    }

    /* The picture is copied: changing the source afterwards does not change what was queued. */
    memset(pixels, 255, sizeof pixels);
    assert(image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 4000));
    assert(t.image[0] == 0xFF);
    memset(pixels, 0, sizeof pixels);
    assert(t.image[0] == 0xFF);
    wire_len = 0;
    while (image_tx_busy(&t)) { budget = 64; image_tx_pump(&t, ready, put, 64, t_ms); t_ms += APP_IMG_CHUNK_GAP_MS; }
    check_chunks(wire, wire_len, payload, &got, 2);

    /* A chunk that loses a byte only fails its own CRC; the neighbouring chunks still verify. */
    wire[IMG_TX_HDR + 5] ^= 0x5A;
    assert(rd16(wire + IMG_TX_HDR + wire[13]) != app_crc16_ccitt(wire + 4, IMG_TX_HDR - 4 + wire[13]));
    unsigned first_len = IMG_TX_HDR + wire[13] + 2;
    const uint8_t *next = wire + first_len;
    assert(next[0] == 0xAA && next[1] == 0x55 && next[2] == 0x49 && next[3] == 0x4D);
    assert(rd16(next + IMG_TX_HDR + next[13]) == app_crc16_ccitt(next + 4, IMG_TX_HDR - 4 + next[13]));

    /* Period: due again only after it has passed; rearm makes the next one due at once. */
    assert(!image_tx_due(&t, 4000 + 2999, 3.0f) && image_tx_due(&t, 4000 + 3000, 3.0f));
    assert(image_tx_due(&t, 4000 + 1500, 1.5f));
    image_tx_rearm(&t);
    assert(image_tx_due(&t, 4001, 3.0f));
    assert(image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 5000));
    image_tx_rearm(&t);                                                      /* busy: a rearm must not disturb it */
    assert(image_tx_busy(&t) && !image_tx_due(&t, 5001, 3.0f));
    image_tx_abort(&t);                                                      /* abandoning is safe */
    assert(!image_tx_busy(&t) && image_tx_due(&t, 5101, 0.1f));

    /* Refusals. */
    assert(!image_tx_begin(&t, NULL, APP_WIDTH, APP_HEIGHT, APP_WIDTH, 0));
    assert(!image_tx_begin(&t, &pixels[0][0], APP_WIDTH - 2, APP_HEIGHT, APP_WIDTH, 0));
    assert(!image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, APP_WIDTH - 1, 0));
    /* 重发：缺块请求只能命中当前这一帧，且不会打断正在发的图 */
    {
        static ImageTx r;
        image_tx_init(&r);
        uint32_t t0 = 500;
        assert(image_tx_begin(&r, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], t0));
        wire_len = 0;
        budget = 1u << 20;
        while (image_tx_busy(&r)) { image_tx_pump(&r, ready, put, IMG_TX_CHUNK_MAX, t0); t0 += APP_IMG_CHUNK_GAP_MS; }
        unsigned full = wire_len;
        wire_len = 0;
        assert(image_tx_resend(&r, r.seq, 7));                 /* 帧号对得上：重发第 7 块 */
        while (image_tx_busy(&r)) { image_tx_pump(&r, ready, put, IMG_TX_CHUNK_MAX, t0); t0 += APP_IMG_CHUNK_GAP_MS; }
        assert(wire_len == IMG_TX_CHUNK_MAX && wire[11] == 7);
        assert(rd16(wire + IMG_TX_HDR + wire[13]) == app_crc16_ccitt(wire + 4, IMG_TX_HDR - 4 + wire[13]));
        assert(!image_tx_resend(&r, (uint16_t)(r.seq + 3), 1)); /* 老帧不能重发 */
        assert(!image_tx_resend(&r, r.seq, IMG_TX_CHUNKS));     /* 块号越界 */
        assert(full > wire_len);
    }

    /* 每块之间留空隙：块刚发完时立即再泵应当被拒绝，过了空隙才继续。 */
    {
        static ImageTx g;
        image_tx_init(&g);
        uint32_t t0 = 100;
        assert(image_tx_begin(&g, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], t0));
        wire_len = 0;
        budget = IMG_TX_CHUNK_MAX;
        unsigned sent = image_tx_pump(&g, ready, put, IMG_TX_CHUNK_MAX, t0);
        assert(sent == IMG_TX_CHUNK_MAX && image_tx_busy(&g));
        budget = 16;
        assert(image_tx_pump(&g, ready, put, 16, t0) == 0);                       /* 空隙未到 */
        budget = 16;
        assert(image_tx_pump(&g, ready, put, 16, t0 + APP_IMG_CHUNK_GAP_MS) > 0); /* 空隙过后继续 */
        while (image_tx_busy(&g)) {
            budget = IMG_TX_CHUNK_MAX;
            image_tx_pump(&g, ready, put, IMG_TX_CHUNK_MAX, t0);
            t0 += APP_IMG_CHUNK_GAP_MS;
        }
        unsigned got2 = 0;
        check_chunks(wire, wire_len, payload, &got2, 1);
    }

    puts("PASS: chunked picture: 24 self-checking chunks, reassembly, per-chunk CRC, copy-on-begin, pump, period");
    return 0;
}
