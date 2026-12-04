"""Offline preview of a converted car (textured software rasterizer, numpy).
Usage: python -I preview_car.py <NFS5 dir> <car> <out.png> [lod] [style]
Renders front-3/4, side, rear-3/4 and top views into one image."""
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car_model as cm  # noqa: E402

PAINT = np.array([200, 30, 30], np.float32)


def paint(img, color=PAINT):
    """Tint the unsaturated light pixels of an exterior page with the paint colour."""
    a = img.astype(np.float32)
    mx, mn = a[..., :3].max(-1), a[..., :3].min(-1)
    grey = (mx - mn) < 24
    out = a.copy()
    out[..., :3] = np.where(grey[..., None], a[..., :3] * color / 255.0, a[..., :3])
    return out.astype(np.uint8)


def raster(tris_px, tris_z, tris_uv, tex, shade, W, H, img, zbuf):
    for k in range(len(tris_px)):
        p = tris_px[k]
        x0, y0 = np.floor(p.min(0)).astype(int)
        x1, y1 = np.ceil(p.max(0)).astype(int)
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, W - 1), min(y1, H - 1)
        if x0 > x1 or y0 > y1:
            continue
        ys, xs = np.mgrid[y0:y1 + 1, x0:x1 + 1]
        xs = xs + 0.5
        ys = ys + 0.5
        (ax, ay), (bx, by), (cx, cy) = p
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-9:
            continue
        w0 = ((by - cy) * (xs - cx) + (cx - bx) * (ys - cy)) / den
        w1 = ((cy - ay) * (xs - cx) + (ax - cx) * (ys - cy)) / den
        w2 = 1 - w0 - w1
        m = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
        if not m.any():
            continue
        z = w0 * tris_z[k, 0] + w1 * tris_z[k, 1] + w2 * tris_z[k, 2]
        yy, xx = (ys[m] - 0.5).astype(int), (xs[m] - 0.5).astype(int)
        zz = z[m]
        closer = zz < zbuf[yy, xx]
        if not closer.any():
            continue
        yy, xx, zz = yy[closer], xx[closer], zz[closer]
        t = tex[k]
        if t is None:
            col = np.tile(np.array([150, 150, 150, 255], np.float32), (len(yy), 1))
        else:
            ww = np.stack([w0[m][closer], w1[m][closer], w2[m][closer]], 1)
            uv = ww @ tris_uv[k]
            th, tw = t.shape[:2]
            u = (np.mod(uv[:, 0], 1.0) * tw).astype(int).clip(0, tw - 1)
            v = (np.mod(uv[:, 1], 1.0) * th).astype(int).clip(0, th - 1)
            col = t[v, u].astype(np.float32)
        keep = col[:, 3] > 20
        yy, xx, zz, col = yy[keep], xx[keep], zz[keep], col[keep]
        zbuf[yy, xx] = zz
        img[yy, xx] = (col[:, :3] * shade[k]).clip(0, 255)


def render(pieces, pages, mats, yaw, pitch, W=360, H=240, scale=70):
    img = np.full((H, W, 3), 235, np.float32)
    zbuf = np.full((H, W), np.inf)
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    R = np.array([[cy, 0, -sy], [0, 1, 0], [sy, 0, cy]]) @ np.eye(3)
    P = np.array([[1, 0, 0], [0, cp, sp], [0, -sp, cp]])
    M = R.T @ P.T
    light = np.array([0.3, 0.8, -0.5])
    light /= np.linalg.norm(light)
    for p in pieces:
        pos = (p['pos'] - [0, 0.6, 0]) @ M
        tri = pos.reshape(-1, 3, 3)
        px = np.stack([W / 2 + tri[..., 0] * scale, H / 2 - tri[..., 1] * scale], -1)
        n = np.cross(p['pos'].reshape(-1, 3, 3)[:, 1] - p['pos'].reshape(-1, 3, 3)[:, 0],
                     p['pos'].reshape(-1, 3, 3)[:, 2] - p['pos'].reshape(-1, 3, 3)[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
        shade = 0.55 + 0.45 * np.abs(n @ light)
        page = mats.get(p['mat'], (-1, ''))[0]
        tex = pages.get(page)
        raster(px, tri[..., 2], p['uv'].reshape(-1, 3, 2), [tex] * len(tri), shade, W, H, img, zbuf)
    return img.astype(np.uint8)


def main():
    root, car, out = sys.argv[1], sys.argv[2], sys.argv[3]
    lod = int(sys.argv[4]) if len(sys.argv) > 4 else 1
    sidx = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    d, tpg, st = cm.load_car(root, car, sidx)
    pages = cm.texture_pages(d, tpg, st, root)
    for k in (0, 1):
        if k in pages:
            pages[k] = paint(pages[k])
    mats = cm.materials(d)
    pieces = cm.car_mesh(d, cm.select_articles(d, st), lod)
    views = [render(pieces, pages, mats, a, b) for a, b in
             ((0.6, 0.35), (np.pi / 2, 0.05), (2.5, 0.35), (0.0, 1.45))]
    sheet = np.concatenate([np.concatenate(views[:2], 1), np.concatenate(views[2:], 1)], 0)
    Image.fromarray(sheet).save(out)
    print(car, st['name'], 'lod', lod, 'tris', sum(len(p['pos']) // 3 for p in pieces), '->', out)


if __name__ == '__main__':
    main()
