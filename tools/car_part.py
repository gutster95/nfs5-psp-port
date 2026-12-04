"""Car model extraction for the prototype: default exterior variant, parts
placed at approximate hinge positions (the real hinge data is not decoded yet).

Model space of NFS5 cars (from the 993): left-handed, y up, FRONT = -z,
ground at y ~ 0. Hinged parts (doors, hood, engine lid, mirrors, wheels) are
stored in their own local space.
"""
import struct

import numpy as np

from track_geometry import iter_parts

# name -> list of (dx, dy, dz, mirror_x) placements, all approximate (993)
PLACE = {
    "Body": [(0, 0, 0, False)], "Roof": [(0, 0, 0, False)], "Bottom": [(0, 0, 0, False)],
    "WheelWell": [(0, 0, 0, False)], "SkirtF": [(0, 0, 0, False)],
    "Light1": [(0, 0, 0, False)], "Light2": [(0, 0, 0, False)], "Light3": [(0, 0, 0, False)],
    "Exhaust": [(0, 0, 0, False)], "License": [(0, 0, 0, False)], "Decal": [(0, 0, 0, False)],
    "HoodOut": [(0, 0.75, -0.72, False)],
    "TrunkOut": [(0, 0.95, 1.35, False)], "SpoilerDown": [(0, 0.95, 1.35, False)],
    "DoorOut": [(0.86, 0.6, -0.6, False), (-0.86, 0.6, -0.6, True)],
    "DoorWindow": [(0.86, 0.6, -0.6, False), (-0.86, 0.6, -0.6, True)],
    "SideMirror": [(0.80, 0.70, -0.45, False), (-0.80, 0.70, -0.45, True)],
    "WheelFront": [(0.74, 0.31, -1.25, False), (-0.74, 0.31, -1.25, True)],
    "WheelRear": [(0.74, 0.31, 1.13, False), (-0.74, 0.31, 1.13, True)],
}


def car_lod_tris(data, L):
    """Return (tris[N,3,3], per-part triangle counts) for LOD L, already placed,
    still in the original left-handed model space."""
    out, counts = [], {}
    for part in iter_parts(data):
        name, vtx = "", None
        for lv, cid, lf, cnt, tgt in part:
            if cid == b"Na":
                name = data[tgt:tgt + (lf >> 8)].split(b"\0")[0].decode("latin1")
            elif cid == b"vt" and lv == L:
                vtx = np.frombuffer(data, "<f4", cnt * 4, tgt).reshape(cnt, 4)[:, :3]
        if vtx is None or name not in PLACE:
            continue
        tris = []
        for lv, cid, lf, cnt, tgt in part:
            if cid != b"pr" or lv >> 12 != L:
                continue
            blen = lf >> 8
            t = np.frombuffer(data, np.uint8, cnt, tgt + blen - 2 * cnt)[: (cnt // 3) * 3].reshape(-1, 3)
            t = t[(t < len(vtx)).all(axis=1)]
            tris.append(vtx[t])
        if not tris:
            continue
        tr = np.concatenate(tris)
        for dx, dy, dz, mirror in PLACE[name]:
            p = tr.copy()
            if mirror:
                p[..., 0] = -p[..., 0]
            p += (dx, dy, dz)
            out.append(p)
            counts[name] = counts.get(name, 0) + len(p)
    return (np.concatenate(out) if out else np.zeros((0, 3, 3), np.float32)), counts
