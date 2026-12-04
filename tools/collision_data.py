"""Original collision data for the PSP port: the track's support polygons and barrier edges, and the car's
collision box and body points, built the way Porsche.exe builds them.

Sources (behaviour recovered by the prsche-disasm project, MIT, https://github.com/xfynx/prsche-disasm):
  - Support polygons: the flag-1 support assembly of the track CRP (`0x4750b0`, `0x47533a..0x47591e`): every
    non-library article (Base word 0 bit 0x8000 clear) whose current Base mask is enabled, minus the articles whose
    animdefs.txt tag has collideType kCylinder/kBox; its `pr` primitives inside the mask's primitive range; the
    material word is the first word of the primitive's `mt` payload. Primitives whose material word has no bits
    outside 0xf0 are skipped. Quads are split into two triangles when the fourth vertex is more than 0.04 m off
    the plane of the first three (and the material word is non-zero).
  - Barrier edges: `<track>.edg` (u32 header, 28-byte records: u8 flags, 3 pad, two xyz endpoints). Edges longer
    than 100 m in x or z become a 1 m stub (`0x485100`).
  - Car box: half the bounds of the CRP level-5 geometry (`CarModel_SetCollisionExtents` 0x445090).
  - Body points: the CRP `BndP` entries of part 0 or value 0 (`Car_ReadTpgCameraKeys` 0x441a10).

All coordinates stay in the original (left-handed, unmirrored) world: the PSP runs the original physics in it.

Track file `tracks/<name>.col` (little endian):
  'NF5L', u32 version 1, u32 polygon count, u32 edge count,
  polygons: u16 flags word, u8 vertex count (3 or 4), u8 pad, 4 x xyz float (unused vertex zero),
  edges: u16 flags word, u16 pad, 2 x xyz float.
Car file `cars/<name>.phy`:
  'NF5P', u32 version 1, u32 point count, char[12] model name (tyre type / 959 weight in Sim_DeriveFields),
  half extents xyz, box centre xyz (car frame), then points xyz in the car frame.
  Car frame = the original body frame: x right, y up (raw y minus the half height), z forward. The raw CRP car
  faces -z with its right side at -x, so the body frame is the raw model turned 180 degrees about y.
"""
import re
import struct

import numpy as np

import track_geometry

VERTEX_COUNTS = [0, 3, 2, 3, 4]
STEPS = [0, 1, 2, 3, 4]
SHIFTS = [0, 0, 1, -1, 2]
DESC_TAGS = [b'vt  ', b'mn  ', b'vu  ', b'fd  ', b'esaB', b'rp  ', b'ef  ']   # kinds 0..6 (vt, nm, uv, df, ...)


# ------------------------------------------------------------------ animdefs ---
def load_animdefs(path):
    """tag (u32, as Base+0x44 stores it) -> collideType (0 none, 1 cylinder, 2 box, 3 smackable), in file order."""
    txt = open(path, 'r', encoding='latin1').read()
    txt = re.sub(r'//[^\n]*', '', txt)
    toks = re.findall(r'[{}=;:]|[^\s{}=;:]+', txt)
    defs, i = [], 0
    while i < len(toks):
        if toks[i].upper() == 'SECTION' and i + 3 < len(toks) and toks[i + 1] == ':':
            name = toks[i + 2].upper()
            i += 3
            if i >= len(toks) or toks[i] != '{':
                continue
            depth, i = 1, i + 1
            tag, ctype = 0, 0
            while i < len(toks) and depth:
                t = toks[i]
                if t == '{':
                    depth += 1
                elif t == '}':
                    depth -= 1
                elif depth == 1 and name == 'ANIM' and i + 2 < len(toks) and toks[i + 1] == '=':
                    v = toks[i + 2]
                    if t.lower() == 'tag':
                        b = v.upper().encode('latin1')[:4].ljust(4, b'\0')
                        tag = struct.unpack('<I', b)[0]
                    elif t.lower() == 'collidetype':
                        ctype = {'kcylinder': 1, 'kbox': 2, 'ksmackable': 3}.get(v.lower(), ctype)
                    i += 2
                i += 1
            if name == 'ANIM':
                defs.append((tag, ctype))
        else:
            i += 1
    return defs


def anim_collide_type(defs, tag):
    if tag == 0 or not defs:
        return None
    for t, c in defs:
        if t == tag:
            return c
    return defs[0][1]   # 0x47ed90: an unknown non-zero tag falls back to the first ANIM


# ---------------------------------------------------------------- primitives ---
def _descriptor(d, t, want):
    n = struct.unpack_from('<I', d, t + 0x28)[0]
    for o in range(0x30, 0x30 + n * 16, 16):
        kind = struct.unpack_from('<H', d, t + o + 0xa)[0]
        tag = DESC_TAGS[kind] if kind < len(DESC_TAGS) else None
        if tag == want:
            return struct.unpack_from('<I', d, t + o + 4)[0], struct.unpack_from('<H', d, t + o + 0xe)[0]
    return None


def _indices(d, t, kind, poly, base, row):
    step = STEPS[kind] * poly
    cnt = VERTEX_COUNTS[kind]
    if row == 0xFFFF:
        return [base + step + i for i in range(cnt)]
    ndesc, nrows = struct.unpack_from('<II', d, t + 0x28)
    table = ((row + ndesc * 2) * 8 + 0x34) & 0xffffffff
    data = ((nrows + ndesc * 2 + 6) * 8) & 0xffffffff
    off = (struct.unpack_from('<I', d, t + table)[0] + data + step) & 0xffffffff
    return [base + d[t + off + i] for i in range(cnt)]


def _polygon_count(kind, total):
    rem = (total - VERTEX_COUNTS[kind]) & 0xffffffff
    sh = SHIFTS[kind]
    n = (rem // 3 + 1) if sh < 0 else ((rem >> sh) + 1)
    n &= 0xffffffff
    return n - (1 << 32) if n & 0x80000000 else n


def _quad_gap(v):
    a, b, c = (np.array(p, np.float64) for p in v[:3])
    n = np.cross(b - a, c - a)
    ln = np.linalg.norm(n)
    if ln == 0 or n[1] == 0:
        return 1e9
    n = n / ln
    d = v[3]
    plane_y = a[1] - ((d[0] - a[0]) * n[0] + (d[2] - a[2]) * n[2]) / n[1]
    return abs(d[1] - plane_y)


def _degenerate(pts):
    if all(p[0] == pts[0][0] and p[2] == pts[0][2] for p in pts[:3]):
        return True
    return len(pts) == 3 and (pts[0] == pts[1] or pts[0] == pts[2] or pts[1] == pts[2])


def track_support(d, animdefs):
    """Support polygons of a decompressed track CRP: list of (flags word, [3 or 4 xyz])."""
    # materials: misc 'mt' entries by index -> first payload word
    mats = {}
    p = 16
    while d[p:p + 4] == b'itrA':
        p += 16
    for i in range(struct.unpack_from('<I', d, 8)[0]):
        e = p + i * 16
        if d[e + 2:e + 4] == b'tm':
            idx = struct.unpack_from('<H', d, e)[0]
            rel = struct.unpack_from('<I', d, e + 12)[0]
            mats[idx] = struct.unpack_from('<I', d, e + rel)[0]
    out, stats = [], dict(library=0, special=0, disabled=0, degenerate=0, alt=0, parts=0, nobase=0)
    for part in track_geometry.iter_parts(d):
        base = next((t for lv, cid, lf, cnt, t in part if cid == b'Ba'), None)
        if base is None:
            stats['nobase'] += 1
            continue
        stats['parts'] += 1
        if struct.unpack_from('<I', d, base)[0] & 0x8000:
            stats['library'] += 1
            continue
        if d[base] & 0x40:
            stats['disabled'] += 1
            continue
        ordinal = struct.unpack_from('<I', d, base + 4)[0]
        m = base + 0x64 + ordinal * 12
        static_enabled = d[m] != 0
        first, last, res = struct.unpack_from('<HHH', d, m + 4)
        if anim_collide_type(animdefs, struct.unpack_from('<I', d, base + 0x44)[0]) in (1, 2):
            stats['special'] += 1
            continue
        if not static_enabled:
            stats['disabled'] += 1
            continue

        def channel(tag):
            want = 0 if res == 0xFFFF else res
            return next(((cnt, t) for lv, cid, lf, cnt, t in part if cid == tag and lv == want), None)
        vt = channel(b'vt')
        if vt is None:
            continue
        nvt, vt_t = vt
        prs = [(lv, cnt, t) for lv, cid, lf, cnt, t in part if cid == b'pr']
        k = next((j for j, (lv, _, _) in enumerate(prs) if first <= lv <= last), None)
        while k is not None:
            lv, total, t = prs[k]
            kind = struct.unpack_from('<h', d, t)[0]
            nxt = k + 1 if k + 1 < len(prs) and prs[k + 1][0] < last else None
            if not 0 <= kind <= 4 or VERTEX_COUNTS[kind] not in (3, 4):
                k = nxt
                continue
            mat = mats.get(struct.unpack_from('<H', d, t + 4)[0], 0)
            if mat & 0xffffff0f == 0:
                stats['alt'] += 1
                k = nxt
                continue
            dv = _descriptor(d, t, b'vt  ')
            if dv is None:
                k = nxt
                continue
            vbase = dv[0] >> 4
            npoly = _polygon_count(kind, total)
            for poly in range(max(npoly, 0)):
                idx = _indices(d, t, kind, poly, vbase, dv[1])
                if max(idx) >= nvt:
                    continue
                pts = [struct.unpack_from('<3f', d, vt_t + 16 * j) for j in idx]
                if _degenerate(pts):
                    stats['degenerate'] += 1
                    continue
                if len(pts) == 4 and mat != 0 and _quad_gap(pts) > 0.04:
                    out.append((mat & 0xffff, pts[:3]))
                    out.append((mat & 0xffff, [pts[0], pts[2], pts[3]]))
                else:
                    out.append((mat & 0xffff, pts))
            k = nxt
    return out, stats


def track_edges(edg_bytes):
    n = (len(edg_bytes) - 4) // 28
    out = []
    for i in range(n):
        o = 4 + i * 28
        fl = edg_bytes[o]
        a = list(struct.unpack_from('<3f', edg_bytes, o + 4))
        b = list(struct.unpack_from('<3f', edg_bytes, o + 16))
        if abs(a[0] - b[0]) > 100 or abs(a[2] - b[2]) > 100:
            a = list(b)
            b[0] += 1.0
        out.append((fl, a, b))
    return out


def write_track_col(path, polys, edges):
    keep = [(f, p) for f, p in polys if f & 0xf]   # every query skips polygons without a surface nibble
    blob = bytearray(struct.pack('<4sIII', b'NF5L', 1, len(keep), len(edges)))
    for f, pts in keep:
        blob += struct.pack('<HBB', f, len(pts), 0)
        for j in range(4):
            blob += struct.pack('<3f', *(pts[j] if j < len(pts) else (0, 0, 0)))
    for f, a, b in edges:
        blob += struct.pack('<HH6f', f, 0, *a, *b)
    open(path, 'wb').write(blob)
    return len(keep)


# ----------------------------------------------------------------------- cars ---
def car_box(d, level=5):
    """Half extents and centre (raw CRP coordinates) of the level-5 geometry (CarModel_SetCollisionExtents
    0x445090). Traffic models have only levels 1..3: their coarsest level stands in (not verified)."""
    import nfs5model
    levels = {lv for name, ents in nfs5model.articles(d) for lv, cid, lf, cnt, t in ents
              if cid == b'vt' and 1 <= lv <= 7}
    if level not in levels and levels:
        level = max(levels)
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for name, ents in nfs5model.articles(d):
        for lv, cid, lf, cnt, t in ents:
            if cid != b'vt' or lv != level:
                continue
            tr = nfs5model._entry(ents, b'tr', level)
            off = np.array(struct.unpack_from('<3f', d, tr[1] + 48)) if tr else np.zeros(3)
            used = set()
            for lv2, cid2, lf2, cnt2, t2 in ents:
                if cid2 != b'pr' or lv2 >> 12 != level:
                    continue
                ni, nd = struct.unpack_from('<II', d, t2 + 40)
                if ni > 64 or nd > 16:
                    continue
                ib = 48 + ni * 16
                data = ib + nd * 8
                for r in range(ni):
                    o = t2 + 48 + r * 16
                    if struct.unpack_from('<H', d, o + 10)[0] != 0:
                        continue
                    adjust = struct.unpack_from('<I', d, o + 4)[0] // 16
                    row = struct.unpack_from('<H', d, o + 14)[0]
                    roff = None if row == 0xFFFF else struct.unpack_from('<I', d, t2 + ib + row * 8 + 4)[0]
                    for n in range(cnt2):
                        used.add((n if roff is None else d[t2 + data + roff + n]) + adjust)
            for ix in used:
                if ix < cnt:
                    p = np.array(struct.unpack_from('<3f', d, t + ix * 16)) + off
                    lo, hi = np.minimum(lo, p), np.maximum(hi, p)
    if not np.isfinite(lo).all():
        return None
    return (hi - lo) * 0.5, (hi + lo) * 0.5


def car_body_points(d):
    import nfs5model
    pts = []
    for raw, ln, cnt, t in nfs5model.misc(d):
        if raw != b'PdnB':
            continue
        part, val = struct.unpack_from('<II', d, t)
        if part != 0 and val != 0:
            continue
        for k in range(cnt):
            pts.append(struct.unpack_from('<3f', d, t + 8 + 16 * k))
    return pts


def write_car_phy(path, d, model):
    box = car_box(d)
    if box is None:
        half, cen = np.array([0.85, 0.65, 2.1]), np.array([0, 0.65, 0])
    else:
        half, cen = box
    raw = car_body_points(d)
    # raw -> body frame: turn 180 degrees about y, y relative to the box centre height
    pts = [(-x, y - half[1], -z) for x, y, z in raw]
    if len(pts) < 4:   # no BndP: four wheel points under the box
        pts = [(sx * half[0] * 0.8, -half[1], sz * half[2] * 0.6) for sz in (1, -1) for sx in (-1, 1)]
    pts = sort_body_points(pts)
    blob = struct.pack('<4sII12s', b'NF5P', 1, len(pts), model.encode('latin1')[:11])
    blob += struct.pack('<3f', *half) + struct.pack('<3f', -cen[0], cen[1] - half[1], -cen[2])
    for p in pts:
        blob += struct.pack('<3f', *p)
    open(path, 'wb').write(blob)
    return len(pts), tuple(float(v) for v in half)


def sort_body_points(p):
    """Car_SetupBodyPoints 0x49abc0: bubble sort by y, the four lowest in quadrant order FL, FR, RL, RR
    ((-x,+z), (+x,+z), (-x,-z), (+x,-z) in the body frame)."""
    p = [tuple(v) for v in p]
    n = len(p)
    if n < 4:
        return p
    for _ in range(n):
        for i in range(n - 1):
            if p[i + 1][1] < p[i][1]:
                p[i], p[i + 1] = p[i + 1], p[i]
    q = [(0.0, 0.0, 0.0)] * 4
    for v in p[:4]:
        x, z = v[0], v[2]
        if not (0.0 <= x) and not (z <= 0.0):
            q[0] = v
        elif not (x <= 0.0) and not (z <= 0.0):
            q[1] = v
        elif not (0.0 <= x) and not (0.0 <= z):
            q[2] = v
        elif 0.0 < x and z < 0.0:
            q[3] = v
    return q + p[4:]
