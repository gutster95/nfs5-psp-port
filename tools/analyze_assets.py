"""Asset statistics for NFS Porsche Unleashed (PC) with PSP budget estimates.

Usage: python -I analyze_assets.py <NFS5 dir> <output.json>

Format notes (reverse engineered from the files, 2026-12-03):
- .crp/.fsh are usually RefPack-compressed (0x10FB).
- CRP: magic ('Car ' / 'Trak'), u32, u32 n, u32; then a table of 16-byte
  'Arti' entries: magic, u32 0x1A, u32 entry count, u32 offset/16 (absolute).
  Article entries (16 bytes): u16 level, char[2] id, u32 (len<<8 | flags),
  u32 count, u32 offset relative to the entry itself.
    'vt' vertices (float4), level low nibble = LOD, high nibble = damage morph
    'mn' normals, 'vu' uv (float2)
    'rp' primitive group, level >> 12 = LOD; entry count = index count
         (triangle list, so tris = count / 3; checked against the u32 after 'uI')
    'fs' embedded SHPI texture pack
- FSH (SHPI): u32 size, u32 n, 'GIMX', n x (name[4], u32 offset);
  entry: u8 type, u24 next, u16 w, u16 h, u16 misc[4] (mipmaps in misc[3]>>12).
"""
import json
import os
import struct
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from refpack import load  # noqa: E402

FSH_BPP = {0x7B: 8, 0x78: 16, 0x7E: 16, 0x6D: 16, 0x7F: 24, 0x7D: 32,
           0x60: 4, 0x61: 8, 0x62: 8, 0x79: 4}


def parse_fsh(data, base=0):
    """Return list of (name, type, w, h, mips, bytes)."""
    if data[base:base + 4] != b"SHPI":
        return []
    n = struct.unpack_from("<I", data, base + 8)[0]
    out = []
    for i in range(n):
        name, off = struct.unpack_from("<4sI", data, base + 16 + i * 8)
        p = base + off
        if p + 16 > len(data):
            continue
        t = data[p]
        w, h = struct.unpack_from("<HH", data, p + 4)
        misc3 = struct.unpack_from("<H", data, p + 14)[0]
        mips = misc3 >> 12
        bpp = FSH_BPP.get(t)
        if bpp is None or w == 0 or h == 0:
            continue
        size = 0
        ww, hh = w, h
        for _ in range(mips + 1):
            size += ww * hh * bpp // 8
            ww, hh = max(1, ww // 2), max(1, hh // 2)
        out.append((name.decode("latin1", "replace"), t, w, h, mips, size))
    return out


def psp_tex_bytes(w, h, max_dim):
    """4bpp (CLUT4/DXT1) with mip chain, clamped to max_dim."""
    while w > max_dim or h > max_dim:
        w, h = max(1, w // 2), max(1, h // 2)
    total = 0
    ww, hh = w, h
    while True:
        total += max(16, ww * hh // 2)
        if ww <= 8 or hh <= 8:
            break
        ww, hh = ww // 2, hh // 2
    return total


def parse_crp(data):
    magic = data[0:4][::-1].decode("latin1")
    res = {"magic": magic, "parts": 0,
           "tris_by_lod": defaultdict(int), "verts_by_lod": defaultdict(int),
           "morph_sets": 0, "textures": []}
    # 'Arti' ranges overlap: count every entry once (by address)
    addrs = set()
    p = 16
    while p + 16 <= len(data) and data[p:p + 4] == b"itrA":
        _, _, n, off16 = struct.unpack_from("<4sIII", data, p)
        p += 16
        addrs.update(off16 * 16 + i * 16 for i in range(n)
                     if off16 * 16 + i * 16 + 16 <= len(data))
    morphs = set()
    if True:
        for e in sorted(addrs):
            level, cid, _lf, cnt, rel = struct.unpack_from("<H2sIII", data, e)
            if cid == b"aN":  # 'Name' entry = one part
                res["parts"] += 1
            cid = cid[::-1]
            tgt = e + rel
            if cid == b"pr":  # stored as 'rp'; cnt = index count (== u32 after 'uI')
                res["tris_by_lod"][level >> 12] += cnt // 3
            elif cid == b"vt":  # stored as 'tv'
                lod, morph = level & 0xF, (level >> 4) & 0xF
                morphs.add(morph)
                if morph == 0:
                    res["verts_by_lod"][lod] += cnt
            elif cid == b"sf":  # stored as 'fs'
                res["textures"] += parse_fsh(data, tgt)
    res["morph_sets"] = len(morphs)
    res["tris_by_lod"] = dict(res["tris_by_lod"])
    res["verts_by_lod"] = dict(res["verts_by_lod"])
    return res


def tex_summary(texs):
    return {
        "count": len(texs),
        "pc_bytes": sum(t[5] for t in texs),
        "max_dim": max([max(t[2], t[3]) for t in texs] or [0]),
        "formats": sorted({hex(t[1]) for t in texs}),
        "psp_4bpp_256": sum(psp_tex_bytes(t[2], t[3], 256) for t in texs),
        "psp_4bpp_128": sum(psp_tex_bytes(t[2], t[3], 128) for t in texs),
    }


def main():
    root, out_path = sys.argv[1], sys.argv[2]
    gd = os.path.join(root, "GameData")
    result = {"cars": {}, "tracks": {}}
    for kind, sub in (("cars", "CarModel"), ("tracks", "Track")):
        d = os.path.join(gd, sub)
        for fn in sorted(os.listdir(d)):
            path = os.path.join(d, fn)
            stem, ext = os.path.splitext(fn)
            ext = ext.lower()
            if ext not in (".crp", ".fsh"):
                continue
            entry = result[kind].setdefault(stem, {})
            try:
                data = load(path)
            except Exception as ex:  # noqa: BLE001
                entry[ext + "_error"] = str(ex)
                continue
            entry[ext + "_raw_bytes"] = len(data)
            if ext == ".crp":
                c = parse_crp(data)
                c["embedded_tex"] = tex_summary(c.pop("textures"))
                entry["crp"] = c
            else:
                entry["fsh"] = tex_summary(parse_fsh(data))
            print(kind, fn, "ok", flush=True)
    with open(out_path, "w") as f:
        json.dump(result, f, indent=1)


if __name__ == "__main__":
    main()
