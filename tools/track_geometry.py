"""Track geometry statistics: triangle sizes (near-plane risk) and triangles
within a view radius (per-frame load estimate).

Usage: python -I track_geometry.py <NFS5 dir> <output.json>

CRP entries are de-duplicated by address: 'Arti' ranges overlap.
Index arrays: the last 2*cnt bytes of an 'rp' block are cnt 8-bit vertex
indices followed by cnt 8-bit uv indices (triangle list). Vertices: 'vt'
of the same part (level 0 = morph 0 / LOD 0), float4 xyz1.
Bounding sphere of an 'rp': floats at +8 (cx, cy, cz, r).
"""
import json
import math
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from refpack import load  # noqa: E402

EDGE_BINS = [2, 5, 10, 20, 50, 100]
RADII = [100, 200, 400, 800]


def iter_parts(data):
    """Collect every entry the 'Arti' table covers (once, by address), sort by
    address and split into parts at each 'Name' entry. The article ranges
    themselves overlap and do not line up with part boundaries."""
    addrs = set()
    p = 16
    while p + 16 <= len(data) and data[p:p + 4] == b"itrA":
        _, _, n, off16 = struct.unpack_from("<4sIII", data, p)
        p += 16
        for i in range(n):
            e = off16 * 16 + i * 16
            if e + 16 <= len(data):
                addrs.add(e)
    part = []
    for e in sorted(addrs):
        lv, cid, lf, cnt, rel = struct.unpack_from("<H2sIII", data, e)
        cid = cid[::-1]
        if cid == b"Na" and part:  # raw 'emaN' = 'Name'
            yield part
            part = []
        part.append((lv, cid, lf, cnt, e + rel))
    if part:
        yield part


def analyze_track(data):
    tris_all = []      # (longest_edge, cx, cz) for LOD0 groups
    lod_tris = {}
    bad_idx = 0
    centers = []
    for part in iter_parts(data):
        verts = None
        for lv, cid, lf, cnt, tgt in part:
            if cid == b"vt" and (lv & 0xFF) == 0 and verts is None:
                verts = [struct.unpack_from("<3f", data, tgt + 16 * k)
                         for k in range(cnt)]
        for lv, cid, lf, cnt, tgt in part:
            if cid != b"pr":
                continue
            lod = lv >> 12
            lod_tris[lod] = lod_tris.get(lod, 0) + cnt // 3
            if lod != 0 or verts is None:
                continue
            blen = lf >> 8
            cx, cy, cz, r = struct.unpack_from("<4f", data, tgt + 8)
            centers.append((cx, cz))
            idx = data[tgt + blen - 2 * cnt: tgt + blen - cnt]
            for t in range(0, cnt - 2, 3):
                i0, i1, i2 = idx[t], idx[t + 1], idx[t + 2]
                if max(i0, i1, i2) >= len(verts):
                    bad_idx += 1
                    continue
                a, b, c = verts[i0], verts[i1], verts[i2]
                e = max(math.dist(a, b), math.dist(b, c), math.dist(c, a))
                tris_all.append((e, (a[0] + b[0] + c[0]) / 3,
                                 (a[2] + b[2] + c[2]) / 3))
    n = len(tris_all)
    edges = sorted(t[0] for t in tris_all)
    res = {
        "tris_lod0_indexed": n,
        "bad_index_tris": bad_idx,
        "tris_by_lod": lod_tris,
        "edge_median_m": edges[n // 2] if n else 0,
        "edge_p95_m": edges[int(n * 0.95)] if n else 0,
        "edge_max_m": edges[-1] if n else 0,
        "share_longer_than_m": {str(b): sum(1 for e in edges if e > b) / n
                                for b in EDGE_BINS} if n else {},
    }
    # per-frame load: triangles within radius R around sample camera points
    # (every 8th group centre), bucketed on a 50 m grid for speed
    grid = {}
    for e, x, z in tris_all:
        k = (int(x // 50), int(z // 50))
        grid[k] = grid.get(k, 0) + 1
    samples = centers[::8] or centers
    within = {}
    for R in RADII:
        cells = int(R // 50) + 1
        counts = []
        for (x, z) in samples:
            gx, gz = int(x // 50), int(z // 50)
            s = 0
            for dx in range(-cells, cells + 1):
                for dz in range(-cells, cells + 1):
                    if (dx * 50) ** 2 + (dz * 50) ** 2 <= (R + 50) ** 2:
                        s += grid.get((gx + dx, gz + dz), 0)
            counts.append(s)
        counts.sort()
        within[str(R)] = {"median": counts[len(counts) // 2],
                          "p95": counts[int(len(counts) * 0.95)],
                          "max": counts[-1]}
    res["tris_within_radius"] = within
    return res


def main():
    root, out_path = sys.argv[1], sys.argv[2]
    d = os.path.join(root, "GameData", "Track")
    out = {}
    for fn in sorted(os.listdir(d)):
        if fn.lower().endswith(".crp"):
            out[fn[:-4]] = analyze_track(load(os.path.join(d, fn)))
            print(fn, "ok", flush=True)
    with open(out_path, "w") as f:
        json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
