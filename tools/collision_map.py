"""Collision analysis of a converted track (.trk): classifies the triangles near the centre line the way the
engine's collision builder does (road / off-road ground / wall / ignored) and draws a top-down map.

    python -I tools/collision_map.py proto/data/tracks/alps.trk analysis/collision/alps.png [slice] [size_m]

Output images are derived from game data and stay local (*.png is gitignored).
"""
import struct
import sys

import numpy as np
from PIL import Image, ImageDraw

CORRIDOR = 30.0      # m from the nearest centre-line slice
GROUND_NY = 0.50     # |normal y| above this: drivable ground (no gap to WALL_NY)
WALL_NY = 0.50       # |normal y| below this: wall
WALL_MIN_H = 0.25    # m of height a wall triangle must span
TEX_CUTOUT, TEX_BLEND, TEX_VEG = 1, 2, 8


def load_trk(path):
    b = open(path, 'rb').read()
    h = struct.unpack_from('<16I', b, 0)
    assert b[:4] == b'NF5T' and h[1] == 2
    ntex, ngroups, nverts, npath = h[2], h[3], h[4], h[5]
    texflags, p = [], h[6]
    for _ in range(ntex):
        w, hh, fl, _np = struct.unpack_from('<HHHH', b, p)
        texflags.append(fl)
        p += (16 + 1024 + w * hh + 15) & ~15
    groups = [struct.unpack_from('<4fIIhHI', b, h[7] + i * 32) for i in range(ngroups)]
    v = np.frombuffer(b, np.dtype([('u', '<f4'), ('v', '<f4'), ('c', '<u4'), ('x', '<f4'), ('y', '<f4'),
                                   ('z', '<f4')]), nverts, h[8])
    path = np.frombuffer(b, '<f4', npath * 6, h[9]).reshape(-1, 6)
    return texflags, groups, np.stack([v['x'], v['y'], v['z']], 1).astype(np.float64), path


def classify(texflags, groups, xyz, path):
    """Returns per triangle: 0 ignored, 1 road, 2 ground, 3 wall; and distance to the path."""
    ntri = len(xyz) // 3
    cls = np.zeros(ntri, np.int8)
    tri = xyz[:ntri * 3].reshape(-1, 3, 3)
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    n = np.cross(e1, e2)
    ln = np.linalg.norm(n, axis=1)
    ny = np.abs(n[:, 1]) / np.maximum(ln, 1e-9)
    cen = tri.mean(1)
    # distance of the centroid to the nearest slice (xz)
    pts = path[:, [0, 2]]
    dist = np.full(ntri, 1e9)
    for s in range(0, len(pts), 512):
        d = np.linalg.norm(cen[:, None, [0, 2]] - pts[None, s:s + 512], axis=2).min(1)
        dist = np.minimum(dist, d)
    hspan = tri[:, :, 1].max(1) - tri[:, :, 1].min(1)
    for g in groups:
        first, count, tex, flags = g[4], g[5], g[6], g[7]
        t0, t1 = first // 3, (first + count) // 3
        if flags & 1:
            cls[t0:t1] = 1
            continue
        if tex >= 0 and texflags[tex] & (TEX_BLEND | TEX_VEG):
            continue   # glass, plants: no collision
        cutout = tex >= 0 and texflags[tex] & TEX_CUTOUT   # guardrails, fences, tree walls: walls only
        sl = slice(t0, t1)
        near = dist[sl] < CORRIDOR
        c = cls[sl]
        if not cutout:
            c[near & (ny[sl] > GROUND_NY) & (ln[sl] > 1e-6)] = 2
        c[near & (ny[sl] < WALL_NY) & (hspan[sl] > WALL_MIN_H)] = 3
        cls[sl] = c
    return cls, tri, dist


def main():
    trk, out = sys.argv[1], sys.argv[2]
    slice_i = int(sys.argv[3]) if len(sys.argv) > 3 else 24
    size = float(sys.argv[4]) if len(sys.argv) > 4 else 300.0
    texflags, groups, xyz, path = load_trk(trk)
    cls, tri, dist = classify(texflags, groups, xyz, path)
    for k, name in enumerate(['ignored', 'road', 'ground', 'wall']):
        print('%-8s %7d' % (name, (cls == k).sum()))
    cut = sum(1 for g in groups if g[6] >= 0 and texflags[g[6]] & TEX_BLEND and not g[7] & 1)
    print('blended groups skipped:', cut, 'of', len(groups))
    # image: top-down around a slice
    cx, cz = path[slice_i, 0], path[slice_i, 2]
    px = 1000
    sc = px / size
    img = Image.new('RGB', (px, px), (20, 20, 20))
    dr = ImageDraw.Draw(img)

    def P(x, z):
        return ((x - cx) * sc + px / 2, px / 2 - (z - cz) * sc)

    col = {1: (110, 110, 110), 2: (40, 110, 40), 3: (230, 60, 40)}
    for k in (2, 1, 3):
        for t in tri[cls == k]:
            if abs(t[0, 0] - cx) > size or abs(t[0, 2] - cz) > size:
                continue
            dr.polygon([P(t[i, 0], t[i, 2]) for i in range(3)], fill=col[k] if k != 3 else None,
                       outline=col[k] if k == 3 else None)
    dr.line([P(p[0], p[2]) for p in path], fill=(255, 255, 0), width=1)
    img.save(out)
    print('->', out)


if __name__ == '__main__':
    main()
