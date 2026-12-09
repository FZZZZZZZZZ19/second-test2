"""Receive the pictures the car sends over Bluetooth (HC-06 on UART3) and save them as PNG files.

    python tools/image_rx.py COM5 --baud 115200 --out pics      # live, needs: pip install pyserial
    python tools/image_rx.py --file capture.bin --out pics      # a raw capture of the serial stream

Frame (little endian): AA 55 49 4D | fmt u8 (1 = gray4) | w u16 | h u16 | seq u16 | len u16 | payload | crc32 u32
The payload packs two 4 bit pixels per byte, first pixel in the high nibble. Bytes that do not belong to a valid
frame (for example VOFA packets) are skipped; a frame with a bad CRC is dropped and the search resumes.
"""
import argparse
from pathlib import Path
import struct
import sys
import zlib

MAGIC = b'\xaa\x55\x49\x4d'
HEADER = 13
GRAY4 = 1


def find_frames(buf):
    """Yield (frame_or_None, bytes_consumed) from the front of buf until more data is needed."""
    pos = 0
    while True:
        i = buf.find(MAGIC, pos)
        if i < 0:
            keep = max(len(buf) - 3, pos)         # a magic may be split across reads
            return keep
        if len(buf) < i + HEADER:
            return i
        fmt, w, h, seq, length = struct.unpack_from('<BHHHH', buf, i + 4)
        total = HEADER + length + 4
        if fmt != GRAY4 or w * h != length * 2 or w == 0 or h == 0 or w > 1024 or h > 1024:
            pos = i + 1
            continue
        if len(buf) < i + total:
            return i
        body = bytes(buf[i:i + total - 4])
        (crc,) = struct.unpack_from('<I', buf, i + total - 4)
        if zlib.crc32(body) & 0xffffffff == crc:
            yield (seq, w, h, bytes(buf[i + HEADER:i + HEADER + length]))
            pos = i + total
        else:
            print('bad CRC, frame dropped', file=sys.stderr)
            pos = i + 1


def split(buf):
    """Return (frames, rest): all complete valid frames in buf and the bytes still worth keeping."""
    frames, pos = [], 0
    gen = find_frames(buf)
    while True:
        try:
            frames.append(next(gen))
        except StopIteration as stop:
            keep = stop.value if stop.value is not None else len(buf)
            return frames, buf[keep:]


def gray4_pixels(w, h, payload):
    out = bytearray(w * h)
    for k, b in enumerate(payload):
        out[2 * k] = (b >> 4) * 17
        out[2 * k + 1] = (b & 15) * 17
    return bytes(out)


def write_png(path, w, h, gray, scale=4):
    rows = []
    for y in range(h):
        line = bytearray()
        for x in range(w):
            line += bytes([gray[y * w + x]]) * scale
        rows += [b'\x00' + bytes(line)] * scale

    def chunk(tag, data):
        c = struct.pack('>I', len(data)) + tag + data
        return c + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)

    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w * scale, h * scale, 8, 0, 0, 0, 0))
    png += chunk(b'IDAT', zlib.compress(b''.join(rows))) + chunk(b'IEND', b'')
    Path(path).write_bytes(png)


def save(frames, out):
    for seq, w, h, payload in frames:
        path = out / f'pic_{seq:05d}.png'
        write_png(path, w, h, gray4_pixels(w, h, payload))
        print(f'saved {path} ({w}x{h})')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', nargs='?', help='serial port of the Bluetooth link, e.g. COM5')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--file', help='decode a raw capture instead of a serial port')
    ap.add_argument('--out', default='pics')
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if args.file:
        frames, _ = split(Path(args.file).read_bytes())
        save(frames, out)
        print(f'{len(frames)} picture(s)')
        return
    if not args.port:
        ap.error('give a serial port or --file')
    import serial  # pyserial
    buf = b''
    with serial.Serial(args.port, args.baud, timeout=0.5) as port:
        while True:
            buf += port.read(4096)
            frames, buf = split(buf)
            save(frames, out)


if __name__ == '__main__':
    main()
