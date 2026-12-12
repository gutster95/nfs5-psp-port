"""NFS5 CRP geometry reader shared by the converters.

CRP (after RefPack): header 'Car '/'Trak' | u32 | u32 nmisc | u32, then one 16-byte 'Arti'
entry per article (part): +8 number of part-table entries, +12 offset of the part table in
16-byte units relative to the article entry. Part tables of different articles overlap.

Part-table entry: u16 level, char[2] id (stored reversed), u32 len<<8|flags, u32 count,
u32 offset relative to the entry.
  level of vt/uv/df/nm/$n/tr = LOD (cars 1..7, tracks 0..2); higher bits = animation frame
  (tracks, 0x10 steps), 0x8000|LOD = damage of car vertices: per-vertex displacement (x, y, z, 0) of the fully
  dented part, same count and order as the vertices of that LOD.
  level of pr = LOD<<12 | piece.

'pr' block: +0 flags, +4 u16 material, +8 bounding sphere, +0x28 n info rows,
+0x2C n index rows; info rows (16 bytes) at +0x30: u32 id, u32 byte offset into the data
entry, u32 (type<<16 | byte length), u32 ?; type 0 = vertices (16 B), 1 = normals (16 B),
2 = uv (8 B), 3 = colours (4 B, BGRA, one per index), other = culling. The block ends with
count u8 vertex indices followed by count u8 uv indices, relative to the row offsets.
"""
import struct

import numpy as np

ROW_SIZE = {0: 16, 1: 16, 2: 8, 3: 4}


def articles(d):
    """Yield (name, entries); entries = list of (level, id, lenflags, count, target)."""
    a = 0
    while d[16 + a * 16:20 + a * 16] == b'itrA':
        ap = 16 + a * 16
        n, off = struct.unpack_from('<II', d, ap + 8)
        ents, name = [], ''
        for k in range(n):
            e = ap + off * 16 + k * 16
            raw = d[e:e + 4]
            lv = struct.unpack_from('<H', d, e)[0]
            lf, cnt, rel = struct.unpack_from('<III', d, e + 4)
            t = e + rel
            if raw == b'emaN':
                cid = b'Na'
                name = d[t:t + (lf >> 8)].split(b'\0')[0].decode('latin1').strip()
            elif raw == b'esaB':
                cid = b'Ba'
            else:
                cid = raw[2:4][::-1]
            ents.append((lv, cid, lf, cnt, t))
        yield name, ents
        a += 1


def misc(d):
    """Yield (raw id, length, count, target) of the misc table after the articles."""
    p = 16
    while d[p:p + 4] == b'itrA':
        p += 16
    for i in range(struct.unpack_from('<I', d, 8)[0]):
        e = p + i * 16
        lf, cnt, rel = struct.unpack_from('<III', d, e + 4)
        yield d[e:e + 4], lf >> 8, cnt, e + rel


def _entry(ents, cid, lod):
    for lv, c, lf, cnt, t in ents:
        if c == cid and lv == lod:
            return cnt, t
    return None


def lods(ents):
    return sorted({lv >> 12 for lv, c, *_ in ents if c == b'pr'})


def mesh(d, ents, lod, frame=0):
    """Triangle pieces of one article at one LOD: list of dicts with
    mat, pos[N,3] (original left-handed space), uv[N,2], col[N,4] RGBA or None, n[N,3] or None,
    dmg[N,3] damage displacement or None.
    N is a multiple of 3 (triangle list)."""
    out = []
    # animation frame k: vertices/normals at level LOD | k << 4 (driver's hands: steering sweep, gear shift)
    # (articles without that frame use frame 0)
    if frame and _entry(ents, b'vt', lod | frame << 4) is None:
        frame = 0
    data = {c: _entry(ents, c, (lod | frame << 4) if c in (b'vt', b'nm') else lod) for c in (b'vt', b'nm', b'uv', b'df')}
    if data[b'vt'] is None:
        return out
    for lv, cid, lf, cnt, t in ents:
        if cid != b'pr' or lv >> 12 != lod:
            continue
        blen = lf >> 8
        mat = struct.unpack_from('<H', d, t + 4)[0]
        nif = struct.unpack_from('<I', d, t + 0x28)[0]
        base = {}
        for r in range(nif):
            off, tl = struct.unpack_from('<II', d, t + 0x34 + 16 * r)
            typ = tl >> 16
            if typ in ROW_SIZE:
                base[typ] = off // ROW_SIZE[typ]
        # primitive type (word 0, low half): 3 triangle list (73,359 track blocks), 1 triangle strip (506: road
        # shoulders, traffic props; read as a list until 2026-12-12, which dropped every other shoulder triangle:
        # zigzag gaps beside the road), 4 quad list (435: signs, crate pieces, the rescue helicopter; count % 4 == 0)
        ptype = struct.unpack_from('<H', d, t)[0]
        if ptype == 1 and cnt >= 3:
            k = np.arange(cnt - 2)
            tri = np.stack([k, k + 1, k + 2], 1)
            odd = (k & 1) == 1
            tri[odd] = tri[odd][:, [1, 0, 2]]
        elif ptype == 4 and cnt >= 4:
            q = np.arange(cnt // 4) * 4
            tri = np.stack([np.stack([q, q + 1, q + 2], 1), np.stack([q, q + 2, q + 3], 1)], 1).reshape(-1, 3)
        else:
            tri = np.arange((cnt // 3) * 3).reshape(-1, 3)
        tri = tri.reshape(-1).astype(np.int64)
        n3 = len(tri)
        # index lists: +0x2c nid headers of 8 bytes after the info rows (u8, u8, 'v'/'u', 'I', u32 offset from the
        # end of the headers); usually both ('Iv' at 0, 'Iu' at cnt). A list that is missing means the rows are
        # used in order (non-indexed): 1,279 blocks have none, 224 only 'Iv', 132 only 'Iu' (e.g. the 935's
        # Bottom: reading the last 2*cnt bytes as both lists there gave garbage triangles)
        nid = struct.unpack_from('<I', d, t + 0x2c)[0]
        hdr = t + 0x30 + 16 * nif
        lists = {}
        for k in range(nid if nid <= 4 else 0):
            kind, off = struct.unpack_from('<2xcxI', d, hdr + 8 * k)
            lists[kind] = hdr + 8 * nid + off
        seq = np.arange(cnt, dtype=np.int32)
        if nid > 4 or (nid and not lists):   # unknown layout: the old reading (both lists at the end)
            lists = {b'v': t + blen - 2 * cnt, b'u': t + blen - cnt}
        vi = ((np.frombuffer(d, np.uint8, cnt, lists[b'v']).astype(np.int32) if b'v' in lists else seq) + base.get(0, 0))[tri]
        ui = ((np.frombuffer(d, np.uint8, cnt, lists[b'u']).astype(np.int32) if b'u' in lists else seq) + base.get(2, 0))[tri]
        vcnt, vt = data[b'vt']
        vtx = np.frombuffer(d, '<f4', vcnt * 4, vt).reshape(vcnt, 4)[:, :3]
        dmg_all = None
        de = _entry(ents, b'vt', 0x8000 | lod)
        if de is not None and de[0] == vcnt:
            dmg_all = np.frombuffer(d, '<f4', vcnt * 4, de[1]).reshape(vcnt, 4)[:, :3]
        ok = (vi < vcnt).reshape(-1, 3).all(axis=1)
        ok &= (vi[0::3] != vi[1::3]) & (vi[1::3] != vi[2::3]) & (vi[0::3] != vi[2::3])   # strip joins (degenerate)
        uv = None
        if data[b'uv']:
            ucnt, ut = data[b'uv']
            uvs = np.frombuffer(d, '<f4', ucnt * 2, ut).reshape(ucnt, 2)
            ok &= (ui < ucnt).reshape(-1, 3).all(axis=1)
        nrm = None
        if data[b'nm'] and data[b'nm'][0] == vcnt:
            ncnt, nt = data[b'nm']
            nrm_all = np.frombuffer(d, '<f4', ncnt * 4, nt).reshape(ncnt, 4)[:, :3]
        sel = np.repeat(ok, 3)
        if not sel.any():
            continue
        vi, ui = vi[sel], ui[sel]
        pos = vtx[vi]
        if data[b'uv']:
            uv = uvs[ui]
        if data[b'nm'] and data[b'nm'][0] == vcnt:
            nrm = nrm_all[vi]
        col = None
        if data[b'df'] and 3 in base:
            dcnt, dt = data[b'df']
            c0 = base[3]
            if c0 + cnt <= dcnt:
                col = np.frombuffer(d, np.uint8, cnt * 4, dt + c0 * 4).reshape(cnt, 4)[tri][sel][:, [2, 1, 0, 3]]
        out.append(dict(mat=mat, pos=pos, uv=uv if uv is not None else np.zeros((len(pos), 2), np.float32),
                        col=col, n=nrm, dmg=dmg_all[vi] if dmg_all is not None else None,
                        dropped=int((~ok).sum())))
    return out


def transform(d, ents, lod):
    """4x4 row-vector matrix of the article at this LOD (translation in row 3), or None."""
    e = _entry(ents, b'tr', lod)
    if e is None:
        return None
    return np.array(struct.unpack_from('<16f', d, e[1]), np.float32).reshape(4, 4)


def base_info(d, ents):
    """(geometry index, type index, level-index flags) from the Base entry."""
    for lv, c, lf, cnt, t in ents:
        if c == b'Ba':
            return d[t + 0x44], d[t + 0x45], d[t + 0x4E]
    return None
