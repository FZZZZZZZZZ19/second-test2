#ifndef IMAGE_TX_H
#define IMAGE_TX_H
#include "app_config.h"
#include <stdbool.h>
#include <stdint.h>

/* Bluetooth (HC-06 on UART3) picture transfer. The camera frame is reduced 4x in both directions
 * (2x2 average) and packed to 4 bit gray: 2837 bytes per picture (~3 s at the fixed 9600 link).
 * Raise the baud (HC-06 AT+BAUD8) if you want full 188x120 frames later.
 *
 * Frame, little endian:
 *   AA 55 49 4D | fmt u8 (1 = gray4) | w u16 | h u16 | seq u16 | len u16 | payload | crc32 u32
 * payload: row by row, two pixels per byte, first pixel in the high nibble, 0 = black .. 15 = white.
 * crc32 (the standard CRC-32, as zlib) covers everything before it, magic included. */
#define IMG_TX_W (APP_WIDTH / 2u)   /* even: two pixels are packed per byte */
#define IMG_TX_H (APP_HEIGHT / 2u)
#define IMG_TX_PAYLOAD (IMG_TX_W * IMG_TX_H / 2u)
#define IMG_TX_HEADER 13u
#define IMG_TX_FRAME (IMG_TX_HEADER + IMG_TX_PAYLOAD + 4u)
#define IMG_TX_FORMAT_GRAY4 1u
_Static_assert(IMG_TX_W % 2u == 0, "nibble packing needs an even width");

typedef struct {
    uint8_t buf[IMG_TX_FRAME];
    uint16_t pos, len, seq;
    uint32_t started_ms;
    bool busy, started; /* started: a picture has been sent since the last rearm */
} ImageTx;

void image_tx_init(ImageTx *t);
/* Forget the last send time, so the next picture is due at once (call while no run is active). */
void image_tx_rearm(ImageTx *t);
bool image_tx_busy(const ImageTx *t);
/* 放弃正在发送的图（状态消息要抢链路时用）；接收端会因 CRC 失败丢弃这半帧。 */
void image_tx_abort(ImageTx *t);
/* True when no picture is in flight and `period_s` has passed since the last one started. */
bool image_tx_due(const ImageTx *t, uint32_t now_ms, float period_s);
/* Pack one frame (APP_WIDTH x APP_HEIGHT, 8 bit gray, row pitch `stride`) into the send buffer. The pixels
 * are copied here, so the caller may release the frame at once. False if busy or the frame does not fit. */
bool image_tx_begin(ImageTx *t, const uint8_t *pixels, unsigned w, unsigned h, unsigned stride, uint32_t now_ms);
/* Send at most max_bytes without ever waiting: a byte goes out only while ready() says the port can take it. */
unsigned image_tx_pump(ImageTx *t, bool (*ready)(void), void (*put)(uint8_t), unsigned max_bytes);
#endif
