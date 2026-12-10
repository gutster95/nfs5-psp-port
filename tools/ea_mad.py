"""EA MAD ("Madcow") movies of NFS5 (FEData/Movies/*.mad): reference decoder in Python.

File = chunks <tag u32, size u32 incl. the 8-byte header>: MADk (intra frame), MADm (predicted frame), MADe (predicted,
not kept as reference), interleaved with an EA SCx audio stream (SCHl header, SCCl, SCDl blocks, SCEl; the same
EA-XA blocks as the music, see ea_audio.py).

Video chunk: +14 u16 frame duration in ms, +16 u16 width, +18 u16 height, +21 u8 quantiser scale, bitstream from +24,
read MSB first from byte-swapped 16-bit words. Macroblocks of 16x16 (4 luma + 2 chroma 8x8 blocks, YUV 4:2:0) in rows.
P frames: per macroblock a 1/2/0-coded mode (1 bit 1 -> mode 0, else 2 - next bit): mode 0 = all six blocks copied
from the previous frame with one motion vector, mode 1 = 6-bit block mask copied, mode 2 = all intra. Copied blocks
carry an added constant (2 x motion-code value). Intra blocks: DC = 128 + s8, AC by the MPEG-1 DCT coefficient VLC
(table B.14) with an own escape (s10 level, u6 run - 1), dequantised by the MPEG-1 default intra matrix with AAN
scales, inverse transform = the EA TGQ/TQI/MAD integer IDCT. Format description: multimedia.cx wiki "Electronic Arts
MAD" and FFmpeg's eamad decoder (this is an independent implementation of the same format).

Usage: python -I tools/ea_mad.py <file.mad> <out_dir> [frames]   (writes PNG frames and prints the chunk layout)
"""
import os
import struct
import sys

import numpy as np

# MPEG-1 DCT coefficients, table zero: (code, length), run, level; then escape and end of block
VLC = [(0x3, 2), (0x4, 4), (0x5, 5), (0x6, 7), (0x26, 8), (0x21, 8), (0xa, 10), (0x1d, 12), (0x18, 12), (0x13, 12),
       (0x10, 12), (0x1a, 13), (0x19, 13), (0x18, 13), (0x17, 13), (0x1f, 14), (0x1e, 14), (0x1d, 14), (0x1c, 14),
       (0x1b, 14), (0x1a, 14), (0x19, 14), (0x18, 14), (0x17, 14), (0x16, 14), (0x15, 14), (0x14, 14), (0x13, 14),
       (0x12, 14), (0x11, 14), (0x10, 14), (0x18, 15), (0x17, 15), (0x16, 15), (0x15, 15), (0x14, 15), (0x13, 15),
       (0x12, 15), (0x11, 15), (0x10, 15), (0x3, 3), (0x6, 6), (0x25, 8), (0xc, 10), (0x1b, 12), (0x16, 13),
       (0x15, 13), (0x1f, 15), (0x1e, 15), (0x1d, 15), (0x1c, 15), (0x1b, 15), (0x1a, 15), (0x19, 15), (0x13, 16),
       (0x12, 16), (0x11, 16), (0x10, 16), (0x5, 4), (0x4, 7), (0xb, 10), (0x14, 12), (0x14, 13), (0x7, 5),
       (0x24, 8), (0x1c, 12), (0x13, 13), (0x6, 5), (0xf, 10), (0x12, 12), (0x7, 6), (0x9, 10), (0x12, 13), (0x5, 6),
       (0x1e, 12), (0x14, 16), (0x4, 6), (0x15, 12), (0x7, 7), (0x11, 12), (0x5, 7), (0x11, 13), (0x27, 8),
       (0x10, 13), (0x23, 8), (0x1a, 16), (0x22, 8), (0x19, 16), (0x20, 8), (0x18, 16), (0xe, 10), (0x17, 16),
       (0xd, 10), (0x16, 16), (0x8, 10), (0x15, 16), (0x1f, 12), (0x1a, 12), (0x19, 12), (0x17, 12), (0x16, 12),
       (0x1f, 13), (0x1e, 13), (0x1d, 13), (0x1c, 13), (0x1b, 13), (0x1f, 16), (0x1e, 16), (0x1d, 16), (0x1c, 16),
       (0x1b, 16), (0x1, 6), (0x2, 2)]
LEVEL = list(range(1, 41)) + list(range(1, 19)) + [1, 2, 3, 4, 5] + [1, 2, 3, 4] + [1, 2, 3] * 3 + [1, 2] * 10 + [1] * 15
RUN = [0] * 40 + [1] * 18 + [2] * 5 + [3] * 4 + [4] * 3 + [5] * 3 + [6] * 3 + [7] * 2 + [8] * 2 + [9] * 2 + \
      [10] * 2 + [11] * 2 + [12] * 2 + [13] * 2 + [14] * 2 + [15] * 2 + [16] * 2 + list(range(17, 32))
assert len(VLC) == 113 and len(LEVEL) == 111 and len(RUN) == 111
ESC, EOB = 111, 112
CODES = {(ln, code): i for i, (code, ln) in enumerate(VLC)}

INTRA = [8, 16, 19, 22, 26, 27, 29, 34, 16, 16, 22, 24, 27, 29, 34, 37, 19, 22, 26, 27, 29, 34, 34, 38,
         22, 22, 26, 27, 29, 34, 37, 40, 22, 26, 27, 29, 32, 35, 40, 48, 26, 27, 29, 32, 35, 40, 48, 58,
         26, 27, 29, 34, 38, 46, 56, 69, 27, 29, 35, 38, 46, 56, 69, 83]
AAN = [4096, 2953, 3135, 3483, 4096, 5213, 7568, 14846, 2953, 2129, 2260, 2511, 2953, 3759, 5457, 10703,
       3135, 2260, 2399, 2666, 3135, 3990, 5793, 11363, 3483, 2511, 2666, 2962, 3483, 4433, 6436, 12625,
       4096, 2953, 3135, 3483, 4096, 5213, 7568, 14846, 5213, 3759, 3990, 4433, 5213, 6635, 9633, 18895,
       7568, 5457, 5793, 6436, 7568, 9633, 13985, 27432, 14846, 10703, 11363, 12625, 14846, 18895, 27432, 53809]
ZIGZAG = [0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6, 7,
          14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39,
          46, 53, 60, 61, 54, 47, 55, 62, 63]


def quant_matrix(q):
    return [(AAN[0] * INTRA[0]) >> 11] + [(AAN[i] * INTRA[i] * q + 32) >> 10 for i in range(1, 64)]


class Bits:
    def __init__(self, data):
        n = len(data) // 2 * 2
        self.b = np.frombuffer(data[:n], '<u2').astype('>u2').tobytes() + b'\0' * 8
        self.pos = 0

    def get(self, n):
        v = 0
        for _ in range(n):
            v = v << 1 | (self.b[self.pos >> 3] >> (7 - (self.pos & 7)) & 1)
            self.pos += 1
        return v

    def sget(self, n):
        v = self.get(n)
        return v - (1 << n) if v >> (n - 1) else v


def idct_1d(s):
    a1, a7 = s[1] + s[7], s[1] - s[7]
    a5, a3 = s[5] + s[3], s[5] - s[3]
    a2, a6 = s[2] + s[6], (181 * (s[2] - s[6])) >> 8
    a0, a4 = s[0] + s[4], s[0] - s[4]
    t = ((669 - 196) * a7 - 196 * a3) >> 9
    u = ((277 + 196) * a3 + 196 * a7) >> 9
    r = (181 * (a1 - a5)) >> 8
    b0, b1, b2, b3 = t + a1 + a5, t + r, u + r, u
    return [a0 + a2 + a6 + b0, a4 + a6 + b1, a4 - a6 + b2, a0 - a2 - a6 + b3,
            a0 - a2 - a6 - b3, a4 - a6 - b2, a4 + a6 - b1, a0 + a2 + a6 - b0]


def idct(block):
    block = list(block)
    block[0] += 4
    tmp = [0] * 64
    for i in range(8):
        col = block[i::8]
        out = [col[0]] * 8 if not any(col[1:]) else idct_1d(col)
        for k in range(8):
            tmp[k * 8 + i] = out[k]
    res = np.zeros((8, 8), np.uint8)
    for k in range(8):
        res[k] = np.clip(np.array(idct_1d(tmp[k * 8:k * 8 + 8])) >> 4, 0, 255)
    return res


def read_vlc(bits):
    code, ln = 0, 0
    while ln < 16:
        code = code << 1 | bits.get(1)
        ln += 1
        i = CODES.get((ln, code))
        if i is not None:
            return i
    raise ValueError('bad vlc')


def intra_block(bits, qm):
    blk = [0] * 64
    blk[0] = (128 + bits.sget(8)) * qm[0]
    i = 0
    while True:
        s = read_vlc(bits)
        if s == EOB:
            break
        if s == ESC:
            level = bits.sget(10)
            i += bits.get(6) + 1
            if i > 63:
                raise ValueError('run')
            j = ZIGZAG[i]
            mag = ((abs(level) * qm[j]) >> 4) - 1 | 1
            level = -mag if level < 0 else mag
        else:
            i += RUN[s] + 1
            if i > 63:
                raise ValueError('run')
            j = ZIGZAG[i]
            level = ((LEVEL[s] * qm[j]) >> 4) - 1 | 1
            if bits.get(1):
                level = -level
        blk[j] = level
    return blk


def motion(bits):
    v = 0
    if bits.get(1):
        if bits.get(1):
            v = -17
        v += bits.get(4) + 1
    return v


def decode_frame(chunk, prev):
    tag = chunk[:4]
    inter = tag in (b'MADm', b'MADe')
    ms, w, h = struct.unpack_from('<HHH', chunk, 14)
    qm = quant_matrix(chunk[21])
    bits = Bits(chunk[24:])
    planes = [np.zeros((h, w), np.uint8), np.full((h // 2, w // 2), 128, np.uint8),
              np.full((h // 2, w // 2), 128, np.uint8)]
    if prev is None:
        prev = [p.copy() for p in planes]
    for my in range((h + 15) // 16):
        for mx in range((w + 15) // 16):
            mask, mvx, mvy = 0, 0, 0
            if inter:
                v = 0 if bits.get(1) else 2 - bits.get(1)
                if v < 2:
                    mask = bits.get(6) if v else 63
                    mvx, mvy = motion(bits), motion(bits)
            for j in range(6):
                if j < 4:
                    pl, x, y, dx, dy = 0, mx * 16 + (j & 1) * 8, my * 16 + (j & 2) * 4, mvx, mvy
                else:
                    pl, x, y, dx, dy = j - 3, mx * 8, my * 8, int(mvx / 2), int(mvy / 2)
                if mask >> j & 1:
                    add = 2 * motion(bits)
                    sx, sy = x + dx, y + dy
                    ph, pw = prev[pl].shape
                    if 0 <= sx and 0 <= sy and sx + 8 <= pw and sy + 8 <= ph:
                        src = prev[pl][sy:sy + 8, sx:sx + 8].astype(int) + add
                        planes[pl][y:y + 8, x:x + 8] = np.clip(src, 0, 255)
                else:
                    planes[pl][y:y + 8, x:x + 8] = idct(intra_block(bits, qm))
    return planes, ms, tag != b'MADe'


def to_rgb(planes):
    y = planes[0].astype(np.float32)
    u = planes[1].repeat(2, 0).repeat(2, 1).astype(np.float32) - 128
    v = planes[2].repeat(2, 0).repeat(2, 1).astype(np.float32) - 128
    rgb = np.stack([y + 1.402 * v, y - 0.344 * u - 0.714 * v, y + 1.772 * u], -1)
    return np.clip(rgb, 0, 255).astype(np.uint8)


def chunks(d):
    o = 0
    while o + 8 <= len(d):
        tag = d[o:o + 4]
        size = struct.unpack_from('<I', d, o + 4)[0]
        if size < 8:
            break
        yield tag, d[o:o + size]
        o += size


def main():
    from PIL import Image
    path, out = sys.argv[1], sys.argv[2]
    nmax = int(sys.argv[3]) if len(sys.argv) > 3 else 30
    os.makedirs(out, exist_ok=True)
    d = open(path, 'rb').read()
    prev, n = None, 0
    for tag, c in chunks(d):
        if tag[:3] != b'MAD':
            continue
        planes, ms, keep = decode_frame(c, prev)
        if keep:
            prev = planes
        Image.fromarray(to_rgb(planes)).save(os.path.join(out, 'f%04d.png' % n))
        n += 1
        if n >= nmax:
            break
    print(n, 'frames')


if __name__ == '__main__':
    main()
