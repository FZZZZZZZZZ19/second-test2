#ifndef IMAGE_TX_H
#define IMAGE_TX_H
#include "app_config.h"
#include <stdbool.h>
#include <stdint.h>

/* Bluetooth (HC-06 on UART3) picture transfer, chunked so a lost byte never kills a whole picture.
 *
 * The camera frame is reduced 4x in both directions (2x2 average) and packed to 4 bit gray
 * (94x60, 2820 bytes). That payload is cut into fixed chunks of IMG_TX_CHUNK bytes and every chunk
 * carries the magic word and its own CRC16, so the receiver can resynchronise on any chunk and a
 * corrupt chunk only costs its own 120 bytes (about 4% of the picture).
 *
 * Chunk, little endian:
 *   AA 55 49 4D | fmt u8 (1 = gray4) | w u16 | h u16 | seq u16 | idx u8 | n u8 | len u8
 *               | data[len] | crc16 u16
 * crc16 is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over fmt..data.
 * data: payload byte range [idx * IMG_TX_CHUNK, +len); two pixels per byte, high nibble first. */
/* 输出 124x80：像素是 94x60 的 1.76 倍，宽高比仍是 188:120，不变形。
 * 全尺寸 188x120 的 4 位数据要 11.3 KB，RAM 放不下（只剩 1 KB）。 */
#define IMG_TX_W 124u
#define IMG_TX_H 80u
#define IMG_TX_PAYLOAD (IMG_TX_W * IMG_TX_H / 2u)
#define IMG_TX_CHUNK 120u                       /* payload bytes per chunk */
#define IMG_TX_CHUNKS ((IMG_TX_PAYLOAD + IMG_TX_CHUNK - 1u) / IMG_TX_CHUNK)
#define IMG_TX_HDR 14u                          /* magic + fmt + w + h + seq + idx + n + len */
#define IMG_TX_CHUNK_MAX (IMG_TX_HDR + IMG_TX_CHUNK + 2u)
#define IMG_TX_FORMAT_GRAY4 1u
_Static_assert(IMG_TX_W % 2u == 0, "nibble packing needs an even width");
_Static_assert(IMG_TX_CHUNKS <= 255u, "chunk count travels in one byte");

typedef struct {
    uint8_t image[IMG_TX_PAYLOAD];              /* decimated payload of the picture in flight */
    uint8_t chunk[IMG_TX_CHUNK_MAX];            /* the chunk currently on the wire */
    uint16_t seq, pos, chunk_len;
    uint8_t index, chunks;
    uint32_t started_ms, gap_until_ms;
    bool busy, started; /* started: a picture has been sent since the last rearm */
    bool resend_only;   /* 这次只是补发一块，发完就停 */
} ImageTx;

void image_tx_init(ImageTx *t);
/* Forget the last send time, so the next picture is due at once (call while no run is active). */
void image_tx_rearm(ImageTx *t);
bool image_tx_busy(const ImageTx *t);
/* Drop the picture in flight; the receiver simply keeps whatever chunks it already had. */
void image_tx_abort(ImageTx *t);
/* True when no picture is in flight and `period_s` has passed since the last one started. */
bool image_tx_due(const ImageTx *t, uint32_t now_ms, float period_s);
/* 重发某一帧的第 idx 块（App 报告缺块时用）；帧号和块号对不上就返回 false。 */
bool image_tx_resend(ImageTx *t, uint16_t seq, uint8_t index);
/* Pack one frame (APP_WIDTH x APP_HEIGHT, 8 bit gray, row pitch `stride`) and prepare chunk 0. The pixels
 * are copied here, so the caller may release the frame at once. False if busy or the frame does not fit. */
bool image_tx_begin(ImageTx *t, const uint8_t *pixels, unsigned w, unsigned h, unsigned stride, uint32_t now_ms);
/* Send at most max_bytes without ever waiting: a byte goes out only while ready() says the port can take it. */
unsigned image_tx_pump(ImageTx *t, bool (*ready)(void), void (*put)(uint8_t), unsigned max_bytes, uint32_t now_ms);
#endif
