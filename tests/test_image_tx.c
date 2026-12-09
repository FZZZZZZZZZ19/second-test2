#include "image_tx.h"
#include "core_math.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t pixels[APP_HEIGHT][APP_WIDTH + 4];
static uint8_t wire[4 * IMG_TX_FRAME];
static unsigned wire_len;
static unsigned budget; /* how many bytes the fake port accepts before it reports "not ready" */
static bool ready(void) { return budget > 0; }
static void put(uint8_t b) { assert(budget > 0 && wire_len < sizeof wire); budget--; wire[wire_len++] = b; }
static uint32_t rd32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

int main(void) {
    static ImageTx t;
    image_tx_init(&t);
    for (unsigned y = 0; y < APP_HEIGHT; y++)
        for (unsigned x = 0; x < APP_WIDTH; x++)
            pixels[y][x] = (uint8_t)x;               /* gray ramp across the columns */
    assert(IMG_TX_FRAME == 13 + IMG_TX_W * IMG_TX_H / 2 + 4);

    /* Due immediately the first time, then once the period has passed. */
    assert(image_tx_due(&t, 1000, 3.0f) && !image_tx_due(&t, 1000, 0) && !image_tx_due(&t, 1000, -1));
    assert(image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 1000));
    assert(image_tx_busy(&t) && !image_tx_due(&t, 9000, 3.0f)); /* never while a picture is in flight */
    assert(!image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 1000));

    /* The port takes a few bytes at a time; the pump never sends more than it is allowed or ready for. */
    wire_len = 0;
    budget = 5;
    assert(image_tx_pump(&t, ready, put, 16) == 5 && wire_len == 5 && image_tx_busy(&t));
    budget = 100;
    assert(image_tx_pump(&t, ready, put, 16) == 16);
    budget = 0;
    assert(image_tx_pump(&t, ready, put, 16) == 0);
    while (image_tx_busy(&t)) { budget = 7; image_tx_pump(&t, ready, put, 16); }
    assert(wire_len == IMG_TX_FRAME);

    /* Frame layout. */
    assert(wire[0] == 0xAA && wire[1] == 0x55 && wire[2] == 0x49 && wire[3] == 0x4D);
    assert(wire[4] == IMG_TX_FORMAT_GRAY4 &&
           (unsigned)(wire[5] | (wire[6] << 8)) == IMG_TX_W &&
           (unsigned)(wire[7] | (wire[8] << 8)) == IMG_TX_H);
    assert(wire[9] == 1 && wire[10] == 0);                                  /* seq 1 */
    assert((unsigned)(wire[11] | (wire[12] << 8)) == IMG_TX_PAYLOAD);
    assert(rd32(wire + IMG_TX_FRAME - 4) == app_crc32(wire, IMG_TX_FRAME - 4));
    /* Ramp: output pixel x is the 2x2 mean of source columns 2x..2x+1, then the top 4 bit. */
    const uint8_t *row0 = wire + IMG_TX_HEADER;
    for (unsigned x = 0; x < IMG_TX_W; x++) {
        unsigned sum = 0;
        for (unsigned dy = 0; dy < 2; dy++)
            for (unsigned dx = 0; dx < 2; dx++)
                sum += pixels[dy][2 * x + dx];
        unsigned want = sum >> 6;
        unsigned got = (x & 1) ? (row0[x / 2] & 15) : (row0[x / 2] >> 4);
        assert(got == want);
    }

    /* The picture is copied: changing the source afterwards does not change what was queued. */
    memset(pixels, 255, sizeof pixels);
    assert(image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 4000));
    assert(t.buf[IMG_TX_HEADER] == 0xFF && t.buf[9] == 2);                   /* white, seq 2 */
    memset(pixels, 0, sizeof pixels);
    assert(t.buf[IMG_TX_HEADER] == 0xFF);
    wire_len = 0;
    while (image_tx_busy(&t)) { budget = 64; image_tx_pump(&t, ready, put, 64); }

    /* Period: due again only after it has passed; rearm makes the next one due at once. */
    assert(!image_tx_due(&t, 4000 + 2999, 3.0f) && image_tx_due(&t, 4000 + 3000, 3.0f));
    assert(image_tx_due(&t, 4000 + 1500, 1.5f));
    image_tx_rearm(&t);
    assert(image_tx_due(&t, 4001, 3.0f));
    assert(image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, sizeof pixels[0], 5000));
    image_tx_rearm(&t);                                                      /* busy: a rearm must not disturb it */
    assert(image_tx_busy(&t) && !image_tx_due(&t, 5001, 3.0f));
    while (image_tx_busy(&t)) { budget = 64; image_tx_pump(&t, ready, put, 64); }

    /* Refusals. */
    assert(!image_tx_begin(&t, NULL, APP_WIDTH, APP_HEIGHT, APP_WIDTH, 0));
    assert(!image_tx_begin(&t, &pixels[0][0], APP_WIDTH - 2, APP_HEIGHT, APP_WIDTH, 0));
    assert(!image_tx_begin(&t, &pixels[0][0], APP_WIDTH, APP_HEIGHT, APP_WIDTH - 1, 0));
    puts("PASS: Bluetooth picture frame layout, CRC, copy-on-begin, non-blocking pump, period and rearm");
    return 0;
}
