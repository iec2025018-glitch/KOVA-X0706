"""Minimal PNG read/write for greyscale heightmaps (stdlib zlib + numpy only; no Pillow needed).

read_png(path)  -> float array in [0, 1], shape (rows, cols); row 0 = top of the image.
                   8/16-bit greyscale, grey+alpha, RGB, RGBA (colour is averaged), non-interlaced.
write_png(path, a, bits=16) writes a [0, 1] float array as 8- or 16-bit greyscale.
"""
import struct
import zlib

import numpy as np


def _paeth(a, b, c):
    p = a + b - c; pa = abs(p - a); pb = abs(p - b); pc = abs(p - c)
    return a if pa <= pb and pa <= pc else (b if pb <= pc else c)


def read_png(path):
    data = open(path, 'rb').read()
    assert data[:8] == b'\x89PNG\r\n\x1a\n', 'not a PNG'
    pos = 8; idat = b''; w = h = None
    while pos < len(data):
        ln, = struct.unpack('>I', data[pos:pos + 4]); typ = data[pos + 4:pos + 8]; body = data[pos + 8:pos + 8 + ln]
        pos += 12 + ln
        if typ == b'IHDR':
            w, h, bit, ctype, _, _, inter = struct.unpack('>IIBBBBB', body)
            assert inter == 0, 'interlaced PNG not supported'
            assert ctype in (0, 2, 4, 6), 'palette PNG not supported'
        elif typ == b'IDAT':
            idat += body
        elif typ == b'IEND':
            break
    ch = {0: 1, 2: 3, 4: 2, 6: 4}[ctype]; bpp = ch * bit // 8; stride = w * bpp
    raw = zlib.decompress(idat); out = bytearray(h * stride); prev = bytearray(stride)
    for r in range(h):
        f = raw[r * (stride + 1)]; line = bytearray(raw[r * (stride + 1) + 1:(r + 1) * (stride + 1)])
        if f == 1:
            for i in range(bpp, stride): line[i] = (line[i] + line[i - bpp]) & 255
        elif f == 2:
            arr = (np.frombuffer(bytes(line), np.uint8).astype(np.int32) + np.frombuffer(bytes(prev), np.uint8)) & 255
            line = bytearray(arr.astype(np.uint8).tobytes())
        elif f == 3:
            for i in range(stride): line[i] = (line[i] + ((line[i - bpp] if i >= bpp else 0) + prev[i]) // 2) & 255
        elif f == 4:
            for i in range(stride):
                line[i] = (line[i] + _paeth(line[i - bpp] if i >= bpp else 0, prev[i], prev[i - bpp] if i >= bpp else 0)) & 255
        out[r * stride:(r + 1) * stride] = line; prev = line
    a = np.frombuffer(bytes(out), np.uint8 if bit == 8 else '>u2').reshape(h, w, ch).astype(float)
    a /= (255.0 if bit == 8 else 65535.0)
    if ch in (3, 4): a = a[..., :3].mean(axis=2)
    else: a = a[..., 0]
    return a


def write_png(path, a, bits=16):
    a = np.clip(np.asarray(a, float), 0, 1); h, w = a.shape
    if bits == 16: px = (a * 65535 + 0.5).astype('>u2')
    else: px = (a * 255 + 0.5).astype(np.uint8)
    raw = b''.join(b'\x00' + px[r].tobytes() for r in range(h))
    def chunk(t, b): return struct.pack('>I', len(b)) + t + b + struct.pack('>I', zlib.crc32(t + b) & 0xffffffff)
    open(path, 'wb').write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, bits, 0, 0, 0, 0))
                           + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))
