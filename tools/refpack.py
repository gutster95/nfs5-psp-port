"""EA RefPack (QFS, magic 0x10FB) decompressor."""
import sys


def is_refpack(data: bytes) -> bool:
    return len(data) >= 5 and data[1] == 0xFB and (data[0] & 0x3E) == 0x10


def decompress(data: bytes) -> bytes:
    flags = data[0]
    pos = 2
    size_len = 4 if flags & 0x80 else 3
    if flags & 0x01:  # compressed size present, skip it
        pos += size_len
    out_size = int.from_bytes(data[pos:pos + size_len], "big")
    pos += size_len
    out = bytearray(out_size)
    o = 0
    n = len(data)
    while pos < n:
        b0 = data[pos]
        if b0 < 0x80:
            b1 = data[pos + 1]
            plain = b0 & 3
            length = ((b0 & 0x1C) >> 2) + 3
            offset = ((b0 & 0x60) << 3) + b1 + 1
            pos += 2
        elif b0 < 0xC0:
            b1, b2 = data[pos + 1], data[pos + 2]
            plain = b1 >> 6
            length = (b0 & 0x3F) + 4
            offset = ((b1 & 0x3F) << 8) + b2 + 1
            pos += 3
        elif b0 < 0xE0:
            b1, b2, b3 = data[pos + 1], data[pos + 2], data[pos + 3]
            plain = b0 & 3
            length = ((b0 & 0x0C) << 6) + b3 + 5
            offset = ((b0 & 0x10) << 12) + (b1 << 8) + b2 + 1
            pos += 4
        elif b0 < 0xFC:
            plain = ((b0 & 0x1F) << 2) + 4
            length = 0
            pos += 1
        else:
            plain = b0 & 3
            length = 0
            pos += 1
        if plain:
            out[o:o + plain] = data[pos:pos + plain]
            o += plain
            pos += plain
        if length:
            src = o - offset
            if offset >= length:
                out[o:o + length] = out[src:src + length]
                o += length
            else:  # overlapping copy: repeat the period-sized pattern
                pattern = bytes(out[src:o])
                reps = -(-length // offset)
                out[o:o + length] = (pattern * reps)[:length]
                o += length
        if b0 >= 0xFC:
            break
    if o != out_size:
        raise ValueError(f"RefPack: produced {o} of {out_size} bytes")
    return bytes(out)


def load(path: str) -> bytes:
    with open(path, "rb") as f:
        data = f.read()
    return decompress(data) if is_refpack(data) else data


if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    with open(dst, "wb") as f:
        f.write(load(src))
