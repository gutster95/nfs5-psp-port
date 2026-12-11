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
# AudioTypes of animdefs.txt (kAudSign=0 ..); unknown names (kMetal, kAudMetal) count as 0
AUDIO_TYPES = {n.lower(): i for i, n in enumerate(
    ['kAudSign', 'kAudMetalSign', 'kAudGlass', 'kAudWoodBox', 'kAudPylon', 'kAudTree', 'kAudBush', 'kAudCarBody',
     'kAudWood', 'kAudSnow', 'kAudIce', 'kAudEarth', 'kAudRock'])}
def load_animdefs(path):
    """ANIM definitions in file order: (tag u32 as Base+0x44 stores it, collideType 0 none / 1 cylinder / 2 box /
    3 smackable, radius, drivethru, has PIECE sections = smashes on contact, mass, audioType index)."""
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
            tag, ctype, radius, drive, pieces, mass, audio = 0, 0, 0.0, False, False, 0.0, 0
            while i < len(toks) and depth:
                t = toks[i]
                if t == '{':
                    depth += 1
                    if depth == 2 and toks[i - 1].upper() == 'PIECE':
                        pieces = True
                elif t == '}':
                    depth -= 1
                elif depth == 1 and name == 'ANIM' and i + 2 < len(toks) and toks[i + 1] == '=':
                    v = toks[i + 2]
                    if t.lower() == 'tag':
                        b = v.upper().encode('latin1')[:4].ljust(4, b'\0')
                        tag = struct.unpack('<I', b)[0]
                    elif t.lower() == 'collidetype':
                        ctype = {'kcylinder': 1, 'kbox': 2, 'ksmackable': 3}.get(v.lower(), ctype)
                    elif t.lower() == 'radius':
                        try:
                            radius = float(v)
                        except ValueError:
                            pass
                    elif t.lower() == 'mass':
                        try:
                            mass = float(v)
                        except ValueError:
                            pass
                    elif t.lower() == 'audiotype':
                        audio = AUDIO_TYPES.get(v.lower(), 0)
                    elif t.lower() in ('drivethru', 'drivethrough'):
                        try:
                            drive = int(v) != 0
                        except ValueError:
                            pass
                    i += 2
                i += 1
            if name == 'ANIM':
                defs.append((tag, ctype, radius, drive, pieces, mass, audio))
        else:
            i += 1
    return defs


def anim_def(defs, tag):
    if tag == 0 or not defs:
        return None
    for d in defs:
        if d[0] == tag:
            return d
    return defs[0]   # 0x47ed90: an unknown non-zero tag falls back to the first ANIM


def anim_collide_type(defs, tag):
    d = anim_def(defs, tag)
    return d[1] if d else None


def iter_articles(d):
    """Articles of a CRP: track_geometry.iter_parts splits at the Name entries, but an article's Base entry lies
    just before its Name (the last entry of the previous part), so the Base is moved to the following part
    (pairing them in place gave bounds, masks and animdefs tags of the neighbouring article)."""
    prev = None
    for part in track_geometry.iter_parts(d):
        body = [e for e in part if e[1] != b'Ba']
        ba = [e for e in part if e[1] == b'Ba']
        yield ([prev] if prev else []) + body
        prev = ba[-1] if ba else None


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
    for part in iter_articles(d):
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


FENCE_FLAG = 0x100   # edges added by fence_open_boundary (not in the .edg file)


def fence_open_boundary(polys, edges, nodes=(), grid=2.0):
    """Port addition (user report: autobahn exits run into nothing): the outline of the support surface where the .edg
    file has no barrier nearby (the crossing road at autobahn slices 130..180, branch ends, track ends) gets edges, as
    the original builds a boundary from the support outline when a track has no .edg file (0x488590). Barrier edges
    only act when a body point leaves the support surface (Car_CollideTrackEdges 0x495020), so outlines between two
    support pieces that are not welded block nothing. `nodes` = SimD node positions (original xyz): no fence crosses
    the node line, and none lies within 20 m of a node without support (gaps in the driven route, e.g. the castle
    bridge at slice ~1090). Returns the added edges (flags FENCE_FLAG)."""
    from collections import Counter
    key = lambda p: (round(p[0], 1), round(p[2], 1))
    cnt, seg = Counter(), {}
    for f, pts in polys:
        if not f & 0xf:
            continue
        for i in range(len(pts)):
            a, c = pts[i], pts[(i + 1) % len(pts)]
            k = tuple(sorted((key(a), key(c))))
            if k[0] != k[1]:
                cnt[k] += 1
                seg[k] = (a, c)
    near = set()
    for f, a, c in edges:
        dx, dz = c[0] - a[0], c[2] - a[2]
        n = max(1, int((dx * dx + dz * dz) ** 0.5 / 0.5))
        for s in range(n + 1):
            near.add((int((a[0] + dx * s / n) // grid), int((a[2] + dz * s / n) // grid)))
    # support lookup (xz) to drop seams: outline pieces with support on both sides (pieces not welded)
    cell = 8.0
    cells = {}
    sup = [pts for f, pts in polys if f & 0xf]
    for idx, pts in enumerate(sup):
        xs, zs = [p[0] for p in pts], [p[2] for p in pts]
        for ci in range(int(min(xs) // cell), int(max(xs) // cell) + 1):
            for cj in range(int(min(zs) // cell), int(max(zs) // cell) + 1):
                cells.setdefault((ci, cj), []).append(idx)

    def supported(x, z, y):
        for idx in cells.get((int(x // cell), int(z // cell)), ()):
            pts = sup[idx]
            if abs(sum(p[1] for p in pts) / len(pts) - y) > 4.0:
                continue
            s = 0
            ok = True
            for i in range(len(pts)):
                a, c = pts[i], pts[(i + 1) % len(pts)]
                cr = (c[0] - a[0]) * (z - a[2]) - (c[2] - a[2]) * (x - a[0])
                if cr != 0:
                    if s == 0:
                        s = 1 if cr > 0 else -1
                    elif (cr > 0) != (s > 0):
                        ok = False
                        break
            if ok:
                return True
        return False

    out = []
    for k, n in cnt.items():
        if n != 1:
            continue
        a, c = seg[k]
        mx, mz = (a[0] + c[0]) / 2, (a[2] + c[2]) / 2
        i, j = int(mx // grid), int(mz // grid)
        if any((i + di, j + dj) in near for di in (-1, 0, 1) for dj in (-1, 0, 1)):
            continue
        dx, dz = c[0] - a[0], c[2] - a[2]
        ln = (dx * dx + dz * dz) ** 0.5
        nx, nz = -dz / ln * 0.5, dx / ln * 0.5
        my = (a[1] + c[1]) / 2
        if supported(mx + nx, mz + nz, my) and supported(mx - nx, mz - nz, my):
            continue   # a seam between two support pieces
        out.append((FENCE_FLAG, list(a), list(c)))
    if not nodes:
        return out
    # node chains (consecutive nodes less than 15 m apart); a run of nodes without support that has supported nodes
    # on both sides is a gap in the driven road (bridge object): protected. A run reaching the end of its chain is a
    # dead end (a branch whose road stops): it gets fenced, and its links do not protect anything.
    ok = [supported(p[0], p[2], p[1]) for p in nodes]
    linked = [(nodes[i][0] - nodes[i + 1][0]) ** 2 + (nodes[i][2] - nodes[i + 1][2]) ** 2 < 15.0 ** 2
              for i in range(len(nodes) - 1)]
    dead = [False] * len(nodes)
    i = 0
    while i < len(nodes):
        if ok[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(nodes) and not ok[j + 1] and linked[j]:
            j += 1
        before = i > 0 and linked[i - 1] and ok[i - 1]
        after = j + 1 < len(nodes) and linked[j] and ok[j + 1]
        if not (before and after):
            for k in range(i, j + 1):
                dead[k] = True
        i = j + 1
    gaps = [p for k, p in enumerate(nodes) if not ok[k] and not dead[k]]
    gcell = {}
    for p in gaps:
        gcell.setdefault((int(p[0] // 20), int(p[2] // 20)), []).append(p)
    links = [(nodes[i], nodes[i + 1]) for i in range(len(nodes) - 1)
             if linked[i] and not dead[i] and not dead[i + 1]]
    lcell = {}
    for p, q in links:
        lcell.setdefault((int(p[0] // 20), int(p[2] // 20)), []).append((p, q))

    def cross(p1, p2, q1, q2):
        d = lambda a, b, c: (b[0] - a[0]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[0] - a[0])
        return d(p1, p2, q1) * d(p1, p2, q2) < 0 and d(q1, q2, p1) * d(q1, q2, p2) < 0

    keep = []
    for e in out:
        a, c = e[1], e[2]
        mx, mz = (a[0] + c[0]) / 2, (a[2] + c[2]) / 2
        ci, cj = int(mx // 20), int(mz // 20)
        near_gap = any((p[0] - mx) ** 2 + (p[2] - mz) ** 2 < 400 for di in (-1, 0, 1) for dj in (-1, 0, 1)
                       for p in gcell.get((ci + di, cj + dj), ()))
        crosses = any(cross(p, q, a, c) for di in (-1, 0, 1) for dj in (-1, 0, 1)
                      for p, q in lcell.get((ci + di, cj + dj), ()))
        if not near_gap and not crosses:
            keep.append(e)
    return keep


def footprint_rectangle(pts):
    """0x474cb0: the smallest rectangle (by area) around the xz points over rotations 0, 0.1 .. < 90 degrees, as
    four corners (min,min), (min,max), (max,max), (max,min) of the best frame, y = 0."""
    import numpy as np
    p = np.asarray([(q[0], q[2]) for q in pts], np.float64)
    dd = ((p[:, None, :] - p[None, :, :]) ** 2).sum(-1)
    pivot = int(np.argmax(dd.max(1)))
    loc = p - p[pivot]
    best = None
    for k in range(900):
        a = np.radians(k * 0.1)
        c, s = np.cos(a), np.sin(a)
        x = loc[:, 0] * c + loc[:, 1] * s
        z = -loc[:, 0] * s + loc[:, 1] * c
        e = (x.min(), z.min(), x.max(), z.max())
        area = (e[2] - e[0]) * (e[3] - e[1])
        if best is None or area < best[0]:
            best = (area, a, e)
    _, a, e = best
    c, s = np.cos(-a), np.sin(-a)
    out = []
    for x, z in ((e[0], e[1]), (e[0], e[3]), (e[2], e[3]), (e[2], e[1])):
        out.append((x * c + z * s + p[pivot][0], 0.0, -x * s + z * c + p[pivot][1]))
    return out


def track_objects(d, animdefs):
    """Collision objects as the loader 0x4750b0 builds them (prsche-disasm original_track_object_build.rs):
    non-library articles whose animdefs collideType is kCylinder (r 0.25 at the bounds centre) or kBox (footprint
    rectangle of the selected vt). Bounds = the Base+0x14 box moved by the article's tr matrix. Returns dicts."""
    out = []
    for part in iter_articles(d):
        base = next((t for lv, cid, lf, cnt, t in part if cid == b'Ba'), None)
        if base is None or struct.unpack_from('<I', d, base)[0] & 0x8000 or d[base] & 0x40:
            continue
        tag = struct.unpack_from('<I', d, base + 0x44)[0]
        ad = anim_def(animdefs, tag)
        if not ad or ad[1] not in (1, 2):
            continue
        ordinal = struct.unpack_from('<I', d, base + 4)[0]
        res = struct.unpack_from('<H', d, base + 0x64 + ordinal * 12 + 8)[0]
        want = 0 if res == 0xFFFF else res
        vt = next(((cnt, t) for lv, cid, lf, cnt, t in part if cid == b'vt' and lv == want), None)
        if vt is None or vt[0] < 1:
            continue
        pts = [struct.unpack_from('<3f', d, vt[1] + 16 * j) for j in range(vt[0])]
        if any(v != v or abs(v) > 1e8 for q in pts for v in q):
            continue
        tr = next((t for lv, cid, lf, cnt, t in part if cid == b'tr' and lv == 0), None)
        m = struct.unpack_from('<16f', d, tr) if tr is not None else (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)

        def xf(q):
            return tuple(q[0] * m[c] + q[1] * m[4 + c] + q[2] * m[8 + c] + m[12 + c] for c in range(3))
        lo = struct.unpack_from('<3f', d, base + 0x14)
        hi = struct.unpack_from('<3f', d, base + 0x20)
        cs = [xf(((hi if k & 1 else lo)[0], (hi if k & 2 else lo)[1], (hi if k & 4 else lo)[2])) for k in range(8)]
        bmin = [min(c[i] for c in cs) for i in range(3)]
        bmax = [max(c[i] for c in cs) for i in range(3)]
        o = dict(tag=tag, shape=ad[1], id=int(ad[2]) & 0xffff, drive=ad[3], smash=ad[4], bmin=bmin, bmax=bmax,
                 corners=[(0, 0)] * 4, radius=0.25)
        if ad[1] == 2:
            o['corners'] = [(w[0], w[2]) for w in (xf(c) for c in footprint_rectangle(pts))]
            cz = (bmin[2] + bmax[2]) * 0.5
            dx = bmax[0] - (bmin[0] + bmax[0]) * 0.5
            o['radius'] = ((dx * dx + (bmax[2] - cz) ** 2) ** 0.5) * 1.05
        out.append(o)
    return out


def smack_type_code(audio):
    """Car_InitObjectShape 0x4a1280: contact code +0x44c of an AudioTypes index."""
    return {1: 0x12, 2: 0x11, 3: 0x14, 4: 0x10, 5: 0xe, 6: 0xf, 7: 3, 8: 9, 9: 10, 10: 0xb, 11: 0xc,
            12: 0xd}.get(audio, 0x13)


def track_smackables(d, animdefs):
    """Smackable objects (animdefs collideType kSmackable: signs, cones, posts, parked trucks), which the original
    runs as flag-0x80 object cars (prsche-disasm original_smackable.rs build_smack_records, approximations A174 and
    A177): box centre, axes (rows of the article's tr matrix), half extents of the selected vt in those axes (a tall
    flat sign cut to its lowest 0.9 m), mass = animdefs mass / 128, contact code. Original (unmirrored) space."""
    out = []
    for part in iter_articles(d):
        base = next((t for lv, cid, lf, cnt, t in part if cid == b'Ba'), None)
        if base is None or struct.unpack_from('<I', d, base)[0] & 0x8000:
            continue
        tag = struct.unpack_from('<I', d, base + 0x44)[0]
        ad = anim_def(animdefs, tag)
        if not ad or ad[1] != 3:
            continue
        ordinal = struct.unpack_from('<I', d, base + 4)[0]
        res = struct.unpack_from('<H', d, base + 0x64 + ordinal * 12 + 8)[0]
        want = 0 if res == 0xFFFF else res
        vt = next(((cnt, t) for lv, cid, lf, cnt, t in part if cid == b'vt' and lv == want), None)
        if vt is None or vt[0] < 1:
            continue
        tr = next((t for lv, cid, lf, cnt, t in part if cid == b'tr' and lv == 0), None)
        m = struct.unpack_from('<16f', d, tr) if tr is not None else (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
        pts = [struct.unpack_from('<3f', d, vt[1] + 16 * j) for j in range(vt[0])]
        if any(v != v or abs(v) > 1e8 for q in pts for v in q):
            continue
        w = [tuple(q[0] * m[c] + q[1] * m[4 + c] + q[2] * m[8 + c] + m[12 + c] for c in range(3)) for q in pts]
        axes = []
        for r in range(3):
            a = m[4 * r:4 * r + 3]
            ln = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) ** 0.5
            axes.append(tuple(c / ln for c in a) if ln > 1e-9 else tuple(1.0 if c == r else 0.0 for c in range(3)))
        loc = [tuple(sum(p[c] * ax[c] for c in range(3)) for ax in axes) for p in w]
        lo = [min(p[i] for p in loc) for i in range(3)]
        hi = [max(p[i] for p in loc) for i in range(3)]
        half = [(hi[i] - lo[i]) * 0.5 for i in range(3)]
        if min(half) < 0.1 and hi[1] - lo[1] > 1.2:   # tall flat sign: keep the lowest 0.9 m (A177)
            hi[1] = lo[1] + 0.9
            half[1] = 0.45
        mid = [(lo[i] + hi[i]) * 0.5 for i in range(3)]
        pos = [sum(mid[r] * axes[r][c] for r in range(3)) for c in range(3)]
        out.append(dict(tag=tag, pos=pos, axes=axes, half=[max(h, 0.02) for h in half],
                        mass=max(ad[5] / 128.0, 1e-4), type=smack_type_code(ad[6])))
    return out


def write_track_col(path, polys, edges, objects=(), smack=()):
    keep = [(f, p) for f, p in polys if f & 0xf]   # every query skips polygons without a surface nibble
    blob = bytearray(struct.pack('<4sIII', b'NF5L', 3, len(keep), len(edges)))
    for f, pts in keep:
        blob += struct.pack('<HBB', f, len(pts), 0)
        for j in range(4):
            blob += struct.pack('<3f', *(pts[j] if j < len(pts) else (0, 0, 0)))
    for f, a, b in edges:
        blob += struct.pack('<HH6f', f, 0, *a, *b)
    # v2: track objects (u8 shape 1 cylinder / 2 box, u8 flags 1 drive-through / 2 smashes, u16 id, u32 tag,
    # f32 bounds min[3], max[3], corners 4 x (x, z), radius) = 68 bytes
    blob += struct.pack('<I', len(objects))
    for o in objects:
        blob += struct.pack('<BBHI', o['shape'], (1 if o['drive'] else 0) | (2 if o['smash'] else 0), o['id'], o['tag'])
        blob += struct.pack('<6f', *o['bmin'], *o['bmax'])
        blob += struct.pack('<8f', *[v for c in o['corners'] for v in c])
        blob += struct.pack('<f', o['radius'])
    # v3: smackables (f32 pos[3], axes[3][3] rows R/U/F, half[3], mass, u32 tag, u16 contact code, u16 0) = 72 bytes
    blob += struct.pack('<I', len(smack))
    for o in smack:
        blob += struct.pack('<3f9f3ff', *o['pos'], *[v for a in o['axes'] for v in a], *o['half'], o['mass'])
        blob += struct.pack('<IHH', o['tag'], o['type'], 0)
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
