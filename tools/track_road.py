"""Road-aware track statistics for the PSP budget.

Usage: python -I track_road.py <NFS5 dir> <output.json>

- Road = parts named 'RD####C ...' (one per 8 slices), the rest is scenery
  ('CNK####L/R' chunks, objects).
- Tessellation cost: a triangle with longest edge L becomes ~ceil(L/T)^2
  triangles at a target edge length T.
- Near-road: scenery triangles whose centroid lies within ~NEAR m (2D grid)
  of a road vertex. These can also cut the near plane.
- Per-frame load: the camera stands at every road part centre, looking along
  the road (main axis of the part, both directions). Counted: LOD0 triangles
  with centroid within distance D and inside a 90 deg horizontal field of
  view, plus everything within 15 m. No occlusion: an upper bound.
"""
import json
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from refpack import load  # noqa: E402
from track_geometry import iter_parts  # noqa: E402

TARGETS = [4.0, 6.0, 8.0]
NEAR = 10.0
DISTS = [200, 400, 800]
HALF_FOV = math.radians(45)


def collect(data):
    tris, kinds, road_parts = [], [], []
    for part in iter_parts(data):
        name, verts = "", None
        for lv, cid, lf, cnt, tgt in part:
            if cid == b"Na":
                name = data[tgt:tgt + (lf >> 8)].split(b"\0")[0].decode("latin1")
            elif cid == b"vt" and (lv & 0xFF) == 0 and verts is None:
                verts = np.frombuffer(data, "<f4", cnt * 4, tgt).reshape(cnt, 4)[:, :3]
        if verts is None:
            continue
        is_road = name.startswith("RD")
        part_tris = []
        for lv, cid, lf, cnt, tgt in part:
            if cid != b"pr" or lv >> 12 != 0:
                continue
            blen = lf >> 8
            idx = np.frombuffer(data, np.uint8, cnt, tgt + blen - 2 * cnt)
            idx = idx[: (cnt // 3) * 3].reshape(-1, 3)
            idx = idx[(idx < len(verts)).all(axis=1)]
            part_tris.append(verts[idx])
        if not part_tris:
            continue
        pt = np.concatenate(part_tris)
        tris.append(pt)
        kinds.append(np.full(len(pt), is_road))
        if is_road:
            road_parts.append(verts)
    return np.concatenate(tris), np.concatenate(kinds), road_parts


def longest_edge(t):
    e0 = np.linalg.norm(t[:, 0] - t[:, 1], axis=1)
    e1 = np.linalg.norm(t[:, 1] - t[:, 2], axis=1)
    e2 = np.linalg.norm(t[:, 2] - t[:, 0], axis=1)
    return np.maximum(np.maximum(e0, e1), e2)


def tess_count(L, T):
    return np.ceil(np.maximum(L, 1e-6) / T) ** 2


def analyze(data):
    tris, is_road, road_parts = collect(data)
    L = longest_edge(tris)
    cen = tris.mean(axis=1)
    road_L = L[is_road]
    # near-road scenery via a 2D grid of road vertices
    cell = NEAR
    road_cells = set()
    for v in road_parts:
        for x, z in zip((v[:, 0] // cell).astype(int), (v[:, 2] // cell).astype(int)):
            road_cells.add((x, z))
    cx = (cen[:, 0] // cell).astype(int)
    cz = (cen[:, 2] // cell).astype(int)
    near = np.array([any((x + dx, z + dz) in road_cells
                         for dx in (-1, 0, 1) for dz in (-1, 0, 1))
                     for x, z in zip(cx, cz)]) & ~is_road
    res = {
        "tris_total": int(len(tris)),
        "road_tris": int(is_road.sum()),
        "near_road_scenery_tris": int(near.sum()),
        "road_edge_median_m": float(np.median(road_L)) if len(road_L) else 0,
        "road_edge_p95_m": float(np.percentile(road_L, 95)) if len(road_L) else 0,
        "road_share_gt_8m": float((road_L > 8).mean()) if len(road_L) else 0,
        "tessellated": {},
        "per_frame": {},
    }
    for T in TARGETS:
        r = float(tess_count(road_L, T).sum())
        n = float(tess_count(L[near], T).sum())
        res["tessellated"][str(T)] = {
            "road_tris": r, "near_tris": n,
            "track_total": float(len(tris)) - int(is_road.sum()) - int(near.sum()) + r + n,
        }
    # per-frame load, weights: original vs. tessellated at 6 m (road+near)
    w_orig = np.ones(len(tris))
    w_tess = w_orig.copy()
    sel = is_road | near
    w_tess[sel] = tess_count(L[sel], 6.0)
    cams = []
    for v in road_parts:
        c = v.mean(axis=0)
        xz = v[:, [0, 2]] - c[[0, 2]]
        if len(xz) < 3:
            continue
        _, _, vt = np.linalg.svd(xz, full_matrices=False)
        d = vt[0] / np.linalg.norm(vt[0])
        cams.append((c, d))
        cams.append((c, -d))
    dxz = None
    for D in DISTS:
        counts_o, counts_t = [], []
        for c, d in cams:
            dxz = cen[:, [0, 2]] - c[[0, 2]]
            dist = np.linalg.norm(dxz, axis=1)
            cosang = (dxz @ d) / np.maximum(dist, 1e-6)
            vis = (dist <= 15) | ((dist <= D) & (cosang >= math.cos(HALF_FOV)))
            counts_o.append(float(w_orig[vis].sum()))
            counts_t.append(float(w_tess[vis].sum()))
        res["per_frame"][str(D)] = {
            "median": float(np.median(counts_o)), "p95": float(np.percentile(counts_o, 95)),
            "tess6_median": float(np.median(counts_t)),
            "tess6_p95": float(np.percentile(counts_t, 95)),
        }
    res["cameras"] = len(cams)
    return res


def main():
    root, out_path = sys.argv[1], sys.argv[2]
    d = os.path.join(root, "GameData", "Track")
    out = {}
    for fn in sorted(os.listdir(d)):
        if fn.lower().endswith(".crp"):
            out[fn[:-4]] = analyze(load(os.path.join(d, fn)))
            print(fn, "ok", flush=True)
    with open(out_path, "w") as f:
        json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
