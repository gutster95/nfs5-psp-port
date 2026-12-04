"""EA audio containers of NFS5 (PC): BIGF (.viv) archives, BNKl sound banks with PT headers, EA-XA ADPCM.

viv:  'BIGF', u32 size, u32be count, u32be header size; entries u32be offset, u32be size, name (0-terminated).
BNKl: 'BNKl', u16 version (4), u16 slot count, u32 header size, u32 data size, u32 ?, then u32 per slot: offset of
      the PT header relative to the slot's own position (0 = empty slot).
PT:   'PT\\0\\0', then tag bytes: 0xFD/0xFE/0xFC = section marks, 0xFF = end, else tag, size, big-endian value.
      0x80 version, 0x82 channels, 0x83/0xA0 codec, 0x84 sample rate (default 22050), 0x85 sample count,
      0x86 loop start, 0x87 loop end, 0x88 data offset in the bank.
Codec: none given (PC, version 1) = EA-XA v2: 15-byte frames (info byte: coefficient index << 4 | shift,
       14 bytes = 28 nibbles, high nibble first) or 61-byte raw frames (info 0xEE, two history samples and 28
       big-endian PCM samples). 9 = signed 8-bit PCM. 8 = s16le.
"""
import struct

import numpy as np

EA_XA_TABLE = [0, 240, 460, 392, 0, 0, -208, -220, 0, 1, 3, 4, 7, 8, 10, 11, 0, -1, -3, -4]


def viv_files(data):
    assert data[:4] in (b'BIGF', b'BIG4'), data[:4]
    n, = struct.unpack_from('>I', data, 8)
    out, o = {}, 16
    for _ in range(n):
        off, size = struct.unpack_from('>II', data, o)
        e = data.index(b'\0', o + 8)
        out[data[o + 8:e].decode('latin1')] = data[off:off + size]
        o = e + 1
    return out


def parse_pt(d, o):
    assert d[o:o + 4] == b'PT\0\0', d[o:o + 4]
    o += 4
    t = {}
    while True:
        tag = d[o]
        o += 1
        if tag == 0xFF:
            break
        if tag in (0xFC, 0xFD, 0xFE):
            continue
        n = d[o]
        o += 1
        t[tag] = int.from_bytes(d[o:o + n], 'big')
        o += n
    return t


def bank_entries(d):
    """slot -> PT tag dict (with 'slot')."""
    assert d[:4] == b'BNKl', d[:4]
    ver, n = struct.unpack_from('<HH', d, 4)
    out = {}
    for i in range(n):
        off, = struct.unpack_from('<I', d, 20 + 4 * i)
        if off:
            t = parse_pt(d, 20 + 4 * i + off)
            t['slot'] = i
            out[i] = t
    return out


def decode_eaxa_v2(d, o, nsamples):
    out = np.zeros(nsamples, np.int16)
    h1 = h2 = 0
    i = 0
    while i < nsamples:
        info = d[o]
        if info == 0xEE:
            h1, h2 = struct.unpack_from('>hh', d, o + 1)
            pcm = np.frombuffer(d, '>i2', 28, o + 5)
            k = min(28, nsamples - i)
            out[i:i + k] = pcm[:k]
            i += k
            o += 61
            continue
        c1 = EA_XA_TABLE[(info >> 4) + 0]
        c2 = EA_XA_TABLE[(info >> 4) + 4]
        shift = (info & 0x0F) + 8
        for j in range(28):
            if i >= nsamples:
                break
            b = d[o + 1 + j // 2]
            nib = (b >> 4) if not (j & 1) else (b & 15)
            s = ((nib << 28) & 0xFFFFFFFF)
            if s & 0x80000000:
                s -= 1 << 32
            s >>= shift
            s = (s + c1 * h1 + c2 * h2 + 128) >> 8
            s = -32768 if s < -32768 else 32767 if s > 32767 else s
            out[i] = s
            h2, h1 = h1, s
            i += 1
        o += 15
    return out


def decode(d, t):
    """PCM int16 mono samples of a bank entry."""
    n, o = t[0x85], t[0x88]
    codec = t.get(0xA0, t.get(0x83, -1))
    if codec == 9:
        return (np.frombuffer(d, np.int8, n, o).astype(np.int16) << 8)
    if codec == 8:
        return np.frombuffer(d, '<i2', n, o).copy()
    return decode_eaxa_v2(d, o, n)


def rate(t):
    return t.get(0x84, 22050)
