"""Render a converted .car file the way the engine sees it (unswizzled 8-bit pages, palette, paint CLUT, UV wrap),
to tell converter errors from engine errors.
Usage: python -I check_car_file.py <file.car> <out.png> [lod 0..3] [paint index] [damage 0..1] [up|down]
up/down: convertible top (batch flags 64 = only with the top up, 128 = only with it down); default up
damage (v3 files): every vertex moved by damage x its displacement of the fully dented car."""
import os
import struct
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from preview_car import raster  # noqa: E402

DAMAGE = 0.0
VERT = np.dtype([('u', '<f4'), ('v', '<f4'), ('c', 'u1', 4), ('x', '<f4'), ('y', '<f4'), ('z', '<f4')])


def unswizzle(b, w, h):
    return np.frombuffer(b, np.uint8, w * h).reshape(h // 8, w // 16, 8, 16).transpose(0, 2, 1, 3).reshape(h, w)


def make_clut(pal, npaint, paint):
    clut = pal.copy()
    pr, pg, pb = paint & 255, (paint >> 8) & 255, (paint >> 16) & 255
    for i in range(npaint):   # same formula as assets.c car_make_clut
        lv = int(pal[i, 0])
        hl = lv - 200 if lv > 200 else 0
        clut[i, :3] = [min(255, (c * lv + (255 - c) * lv * 12 // 100) // 255 + hl) for c in (pr, pg, pb)]
        clut[i, 3] = 255
    return clut


def load(path, paint_idx=0):
    d = open(path, 'rb').read()
    assert d[:4] == b'NF5C'
    ver, npages, nb, nv, op, ob, ov = struct.unpack_from('<7I', d, 4)
    lod_first = struct.unpack_from('<4I', d, 32)
    lod_count = struct.unpack_from('<4I', d, 48)
    npaints = struct.unpack_from('<I', d, 64)[0]
    paints = struct.unpack_from('<8I', d, 68)
    pages, o = [], op
    for _ in range(npages):
        w, h, flags, npaint = struct.unpack_from('<HHHH', d, o)
        pal = np.frombuffer(d, np.uint8, 1024, o + 16).reshape(256, 4).copy()
        idx = unswizzle(d[o + 1040:o + 1040 + w * h], w, h)
        plain = pal.copy()
        if npaint:
            pal = make_clut(pal, npaint, paints[paint_idx % max(npaints, 1)])
        pages.append(dict(w=w, h=h, flags=flags, npaint=npaint, rgba=pal[idx], plain=plain[idx]))
        o += 1040 + w * h
        o += -o % 16
    batches = [struct.unpack_from('<IIhHB3x3fI', d, ob + i * 32) for i in range(nb)]
    verts = np.frombuffer(d, VERT, nv, ov).copy()
    off_dmg = struct.unpack_from('<I', d, 104)[0] if ver >= 3 else 0
    if off_dmg and DAMAGE:
        dm = np.frombuffer(d, np.int8, nv * 4, off_dmg).reshape(nv, 4).astype(np.float32) / 256.0 * DAMAGE
        for k, c in enumerate('xyz'):
            verts[c] += dm[:, k]
    return pages, batches, verts, lod_first, lod_count, paints[:npaints]


def render(pages, batches, verts, sel, yaw, pitch, W=360, H=240, scale=70):
    img = np.full((H, W, 3), 235, np.float32)
    zbuf = np.full((H, W), np.inf)
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    R = np.array([[cy, 0, -sy], [0, 1, 0], [sy, 0, cy]])
    P = np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]])
    M = R.T @ P.T
    for bi in sel:
        first, n, page, flags, part = batches[bi][:5]
        v = verts[first:first + n]
        pos = np.stack([-v['x'], v['y'], v['z']], 1)   # back to the preview's handedness (front = +z here)
        p = (pos - [0, 0.6, 0]) @ M
        tri = p.reshape(-1, 3, 3)
        px = np.stack([W / 2 + tri[..., 0] * scale, H / 2 - tri[..., 1] * scale], -1)
        shade = v['c'][:, 0].reshape(-1, 3).mean(1) / 255.0
        tex = (pages[page]['rgba'] if flags & 4 else pages[page]['plain']) if page >= 0 else None
        if tex is not None and not flags & (2 | 8):   # as the engine: alpha test only for cut-out batches (rims)
            tex = tex.copy()
            tex[..., 3] = 255
        uv = np.stack([v['u'], v['v']], 1).reshape(-1, 3, 2)
        raster(px, tri[..., 2], uv, [tex] * len(tri), shade, W, H, img, zbuf)
    return img.astype(np.uint8)


def main():
    path, out = sys.argv[1], sys.argv[2]
    lod = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    pi = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    global DAMAGE
    DAMAGE = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
    pages, batches, verts, lf, lc, paints = load(path, pi)
    roof = sys.argv[6] if len(sys.argv) > 6 else 'up'
    skip = 128 if roof == 'up' else 64
    sel = [i for i in range(lf[lod], lf[lod] + lc[lod]) if not batches[i][3] & skip]
    views = [render(pages, batches, verts, sel, a, b) for a, b in
             ((0.6 + np.pi, 0.35), (np.pi / 2, 0.05), (2.5 + np.pi, 0.35), (0.0, 1.45))]
    sheet = np.concatenate([np.concatenate(views[:2], 1), np.concatenate(views[2:], 1)], 0)
    Image.fromarray(sheet).save(out)
    for i, pg in enumerate(pages):
        Image.fromarray(pg['rgba']).save(out.replace('.png', f'_page{i}.png'))
    print('pages', [(p['w'], p['h'], p['flags'], p['npaint']) for p in pages], 'paints',
          [hex(x) for x in paints], 'batches', len(sel))


if __name__ == '__main__':
    main()
