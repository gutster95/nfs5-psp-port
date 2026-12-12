"""NFS5 car model: variant (style) selection, texture pages and placed exterior geometry.

<car>.tpg (INI text):
  [header] numfiles, numtpages, fileN=<name>.fsh  -> FSH N is embedded in the CRP as misc 'fs' N-1
  [tpageN.details] width/height (mirrortpage / sourcetpage = horizontally mirrored copy)
  [fileN.details] tpage=, offsetx/y; images are placed at the x/y of their FSH header
  [fileN.<img>] count, geometryK/textureK + typeK: the image is used only if one condition holds
  [styleN] name, count, geometryK/textureK + typeK: variant of each geometry slot / texture slot
Material ('mt' misc entry): +0x10 shader name, +0x28 u32 texture page (0-based).
Base entry: +0x44 geometry slot, +0x45 type (variant), +0x4E level-index flags
  (0x80 driver, 0x1a body, 0x18 decal, 0x22 wheel, 0x12 tread/wing, 0x19/0x1b/0x1d/0x1e interior).
Articles carry a 'tr' matrix per LOD (translation only); left/right parts are separate articles.
"""
import configparser
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np
from PIL import Image

import nfs5model as m
from refpack import load

EXTERIOR_FLAGS = {0x1a, 0x18, 0x22, 0x12, 0x1c, 0x10}


def read_tpg(path):
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    with open(path, encoding='latin1') as f:
        cp.read_string(f.read())
    return cp


def styles(tpg):
    out = []
    i = 1
    while tpg.has_section(f'style{i}'):
        s = tpg[f'style{i}']
        geo, tex = {}, {}
        for k in range(1, int(s.get('count', 0)) + 1):
            t = int(s.get(f'type{k}', 0))
            if f'geometry{k}' in s:
                geo[int(s[f'geometry{k}'])] = t
            elif f'texture{k}' in s:
                tex[int(s[f'texture{k}'])] = t
        out.append(dict(name=s.get('name', f'style{i}'), geo=geo, tex=tex))
        i += 1
    return out or [dict(name='default', geo={}, tex={})]


def _fsh_entries(d):
    """misc 'fs' entries: index -> offset of the embedded FSH."""
    out = {}
    for raw, ln, cnt, t in m.misc(d):
        if raw[2:4] == b'fs':
            out[raw[0] | raw[1] << 8] = t
    return out


def _fsh_images(blob):
    """Yield (name, x, y, RGBA array) of an FSH blob (placement = x/y of the image header)."""
    from build_proto_data import fsh_images
    n = struct.unpack_from('<I', blob, 8)[0]
    imgs = fsh_images(blob)
    for i in range(n):
        name, off = struct.unpack_from('<4sI', blob, 16 + i * 8)
        px, py = struct.unpack_from('<HH', blob, off + 12)
        nm = name.decode('latin1')
        if nm in imgs:
            yield nm, px, py, np.asarray(imgs[nm].convert('RGBA'))


def _fsh_blob(d, fsh, root, tpg, f):
    """FSH of tpg file f: embedded in the CRP, else the shared file in CarModel/."""
    if f - 1 in fsh:
        t = fsh[f - 1]
        return d[t:t + struct.unpack_from('<I', d, t + 4)[0]]
    name = tpg['header'].get(f'file{f}', '')
    if root and name:
        cm_dir = os.path.join(root, 'GameData', 'CarModel')
        for fn in os.listdir(cm_dir):
            if fn.lower() == name.lower():
                return load(os.path.join(cm_dir, fn))
    return None


def _geo_type(style, geo):
    """The type a geometry slot takes in this style, as the article selection chooses it: the named type if the car
    has it, else 0, else 1, else the lowest (select_interior). Without the fallback the images conditioned on the
    driver slot 9 (suit.fsh: type 1 or 6) were dropped for styles that do not name it, and the arms came out black
    (964 Cabrio/Targa, user 2026-12-09)."""
    want = style['geo'].get(geo, 0)
    avail = style.get('avail', {}).get(geo)
    if not avail or want in avail:
        return want
    return 0 if 0 in avail else 1 if 1 in avail else min(avail)


def _image_wanted(tpg, fileno, img, style):
    sec = f'file{fileno}.{img.strip()}'
    if not tpg.has_section(sec):
        return True
    s = tpg[sec]
    # in-race textures only (not front end / test drive), no race decals
    if s.get('frontend', '0') != '0' or s.get('testdrive', '0') != '0' or s.get('racedecal', '0') != '0':
        return False
    if 'count' not in s:
        return True
    for k in range(1, int(s.get('count', 0)) + 1):
        t = int(s.get(f'type{k}', 0))
        if f'geometry{k}' in s and _geo_type(style, int(s[f'geometry{k}'])) == t:
            return True
        if f'texture{k}' in s and style['tex'].get(int(s[f'texture{k}']), 0) == t:
            return True
    return False


def race_decal(d, tpg, root=None):
    """The race number field: (x, y, w, h) on its page of the image a `.tpg` marks racedecal=1 (decr, 72 x 48, light
    grey), or None. The original draws the number into it with CarModel/RaceDecal.ffn (0x444c80); the field is shown
    by the slot 10 type 1 articles (DecalDoorL/R, DecalHoodR) whose UVs cover it."""
    fsh = _fsh_entries(d)
    for f in range(1, int(tpg['header'].get('numfiles', 0)) + 1):
        blob = _fsh_blob(d, fsh, root, tpg, f)
        if blob is None:
            continue
        det = tpg[f'file{f}.details'] if tpg.has_section(f'file{f}.details') else {}
        for name, x, y, arr in _fsh_images(blob):
            sec = f'file{f}.{name.strip()}'
            if tpg.has_section(sec) and tpg[sec].get('racedecal', '0') != '0':
                return (x + int(det.get('offsetx', 0)), y + int(det.get('offsety', 0)), arr.shape[1], arr.shape[0])
    return None


def decal_articles(d):
    """slot 10 type 1 articles (the race number plates)"""
    out = []
    for name, ents in m.articles(d):
        bi = m.base_info(d, ents)
        if bi is not None and bi[0] == 10 and bi[1] == 1 and bi[2] in EXTERIOR_FLAGS:
            out.append((name, ents))
    return out


def alpha_bands(alpha):
    """colour band per pixel from the image alpha, as the original's page compositor 0x444130 reads it:
    q = (a + 1) * 20 >> 8; q 0 / 10 / 20 (a < 12, 127..139, >= 243) keep the pixel, else band 18 - q (q < 10) or
    19 - q. 255 = not painted."""
    q = ((alpha.astype(np.int32) + 1) * 20) >> 8
    b = np.where(q < 10, 18 - q, 19 - q)
    return np.where(np.isin(q, (0, 10, 20)), 255, b).astype(np.uint8)


def texture_pages(d, tpg, style, root=None, bands=None):
    """page index (0-based) -> RGBA array; pages without an embedded FSH are missing.
    Several files may share a page (they are composited). A "mirror" page (tpg sourcetpage; fileN.details mirror=1,
    mirroroffsetx/y = 0) is an unflipped copy of its source page for the other side of the car (presumably so each
    side can carry its own damage). Verified on the 993: with the copy, 0 % of the mirror-page triangles sample
    empty atlas space; with a horizontal flip 5 % do and the roof shows the windscreen-frame strip.
    bands: a dict that receives page -> colour band map (uint8, 255 = unpainted) of the images the .tpg does not
    exclude with tint=0 (the original recolours those pixels: band colour x the pixel's red channel / 256)."""
    fsh = _fsh_entries(d)
    hdr = tpg['header']
    avail = {}
    for name, ents in m.articles(d):
        bi = m.base_info(d, ents)
        if bi is not None:
            avail.setdefault(bi[0], set()).add(bi[1])
    style = dict(style, avail=avail)
    pages = {}
    for p in range(1, int(hdr.get('numtpages', 0)) + 1):
        s = tpg[f'tpage{p}.details'] if tpg.has_section(f'tpage{p}.details') else {}
        pages[p] = dict(w=int(s.get('width', 256)), h=int(s.get('height', 256)),
                        src=int(s.get('sourcetpage', 0)), img=None, rects=[])
    for f in range(1, int(hdr.get('numfiles', 0)) + 1):
        blob = _fsh_blob(d, fsh, root, tpg, f)
        if blob is None:
            continue
        det = tpg[f'file{f}.details'] if tpg.has_section(f'file{f}.details') else {}
        p = int(det.get('tpage', f))
        pg = pages[p]
        if pg['img'] is None:
            pg['img'] = np.zeros((pg['h'], pg['w'], 4), np.uint8)
            pg['bands'] = np.full((pg['h'], pg['w']), 255, np.uint8)
        canvas = pg['img']
        ox, oy = int(det.get('offsetx', 0)), int(det.get('offsety', 0))
        for name, x, y, arr in _fsh_images(blob):
            if not _image_wanted(tpg, f, name, style):
                continue
            x += ox
            y += oy
            h, w = arr.shape[:2]
            w = min(w, pg['w'] - x)
            h = min(h, pg['h'] - y)
            if w > 0 and h > 0:
                canvas[y:y + h, x:x + w] = arr[:h, :w]
                sec = f'file{f}.{name.strip()}'
                tinted = not (tpg.has_section(sec) and tpg[sec].get('tint', '1') == '0')
                pg['bands'][y:y + h, x:x + w] = alpha_bands(arr[:h, :w, 3]) if tinted else 255
                pg['rects'].append((x, y, w, h))
    for p, pg in pages.items():
        if pg['img'] is None and pg['src'] and pages[pg['src']]['img'] is not None:
            pg['img'] = pages[pg['src']]['img'].copy()
            pg['bands'] = pages[pg['src']]['bands'].copy()
            pg['copy_of'] = pg['src']
    if bands is not None:
        for p, pg in pages.items():
            if pg['img'] is not None:
                bands[p - 1] = pg['bands']
    return {p - 1: pg['img'] for p, pg in pages.items() if pg['img'] is not None}


def copy_pages(tpg):
    """0-based page -> 0-based source page for pages that are copies (tpg sourcetpage)."""
    out = {}
    for p in range(1, int(tpg['header'].get('numtpages', 0)) + 1):
        sec = f'tpage{p}.details'
        if tpg.has_section(sec) and 'sourcetpage' in tpg[sec]:
            out[p - 1] = int(tpg[sec]['sourcetpage']) - 1
    return out


def materials(d):
    """material index -> (page, shader name)."""
    out = {}
    for raw, ln, cnt, t in m.misc(d):
        if raw[2:4] == b'tm':
            out[raw[0] | raw[1] << 8] = (struct.unpack_from('<I', d, t + 0x28)[0],
                                         d[t + 0x10:t + 0x20].split(b'\0')[0].decode('latin1'))
    return out


def env_slots(d):
    """material index -> sphere-map reflection slot 0..2 (carcmn.fsh SPC1..SPC3) of CarExtEnv/CarWindow materials
    (R3DSpecularTextureLayer 0x445520: the float of the mt record's type-7 layer, < 0.05 slot 0, < 0.95 slot 1, else 2;
    record: +8 u16 texture count, +10 u16 layer count, textures of 0x2c bytes from +0x20, then 16-byte layer headers
    {type, offset, size, 0} and the parameter blob; prsche-disasm loader.rs material_env_slot)."""
    out = {}
    for raw, ln, cnt, t in m.misc(d):
        if raw[2:4] != b'tm':
            continue
        ntex, nlay = struct.unpack_from('<HH', d, t + 8)
        table = t + 0x20 + ntex * 0x2c
        blob = table + nlay * 16
        for k in range(nlay):
            typ, off, size = struct.unpack_from('<III', d, table + k * 16)
            if typ == 7 and size == 4:
                v = struct.unpack_from('<f', d, blob + off)[0]
                out[raw[0] | raw[1] << 8] = 0 if v < 0.05 else 1 if v < 0.95 else 2
                break
    return out


def select_articles(d, style, flags=EXTERIOR_FLAGS):
    """Articles of the exterior for this style: list of (name, entries)."""
    arts = []
    avail = {}
    for name, ents in m.articles(d):
        bi = m.base_info(d, ents)
        if bi is None:
            continue
        geo, typ, lev = bi
        avail.setdefault(geo, set()).add(typ)
        arts.append((name, ents, geo, typ, lev))
    out = []
    for name, ents, geo, typ, lev in arts:
        if lev not in flags or name.startswith('Glare'):
            continue
        if geo == 0:
            want = 0
        else:
            want = style['geo'].get(geo, 0)
            if want not in avail[geo]:
                want = 0
        if typ == want:
            out.append((name, ents))
    return out


GLARE_DIRECTIONAL = {4, 5, 11}   # glare kinds whose type entry (0x5cd73c + 24 k) byte 0 is set: only seen head-on


def glares(d, style):
    """Light glares of a style: `Glare*` articles with an `ef` record of type 5 (R3DCar_DrawGlares 0x43d800), mirrored
    copies (ef+0x50 & 8) expanded. Original left-handed space; dicts with pos, normal (unit B x A, facing out), size
    (|A|), stretch (|B|), col0/col1 (ARGB of the two sprite passes), kind (ef+0x54), group (Base+0x50 / ef+0x56)."""
    avail, arts = {}, []
    for name, ents in m.articles(d):
        bi = m.base_info(d, ents)
        if bi is None:
            continue
        avail.setdefault(bi[0], set()).add(bi[1])
        arts.append((name, ents, bi[0], bi[1]))
    out, seen = [], set()
    for name, ents, geo, typ in arts:
        if not name.startswith('Glare'):
            continue
        ef = next((t for lv, c, lf, cnt, t in ents if c == b'ef'), None)
        ba = next((t for lv, c, lf, cnt, t in ents if c == b'Ba'), None)
        if ef is None or ba is None or struct.unpack_from('<I', d, ef)[0] != 5:
            continue
        want = 0 if geo == 0 else style['geo'].get(geo, 0)
        if geo and want not in avail[geo]:
            want = 0
        if typ != want:
            continue
        pos = np.array(struct.unpack_from('<3f', d, ef + 0x08))
        tr = next((t for lv, c, lf, cnt, t in ents if c == b'tr'), None)
        if tr is not None:
            pos = pos + np.array(struct.unpack_from('<3f', d, tr + 48))
        a = np.array(struct.unpack_from('<3f', d, ef + 0x18))
        b = np.array(struct.unpack_from('<3f', d, ef + 0x28))
        key = (name, tuple(np.round(pos, 4)))
        if key in seen:
            continue
        seen.add(key)
        col0, col1, flags = struct.unpack_from('<III', d, ef + 0x48)
        kind, mgroup = d[ef + 0x54], d[ef + 0x56]

        def rec(p, a, b, group):
            n = np.cross(b, a)
            n = n / max(np.linalg.norm(n), 1e-9)
            return dict(name=name, pos=p, normal=n, size=float(np.linalg.norm(a)), stretch=float(np.linalg.norm(b)),
                        col0=col0, col1=col1, kind=kind, group=group)
        out.append(rec(pos, a, b, d[ba + 0x50]))
        if flags & 8:                   # 0x43dae8..: pos.x, A (all) and B.x negated
            out.append(rec(pos * [-1, 1, 1], -a, b * [-1, 1, 1], mgroup))
    return out


ROOF_UP, ROOF_DOWN = 64, 128            # .car batch flags: drawn only with the top up / down (CABRIODOWN)


def roof_articles(d, style):
    """Convertible tops of a style with a soft top (geometry slot 37 named): returns ({article name: ROOF_UP or
    ROOF_DOWN}, articles to add, article names to drop). Slot 37 'Cabrio' = the top up (level 0x1a on some cars,
    0x1e on others; slot 41 type 1 'CabrioUp' is the same shape), slot 41 type 2 'CabrioDown' = the folded top.
    Slot 7 is the coupe's fixed roof: these styles name a type it does not have (none), so it is dropped (the
    exterior selection would fall back to type 0 and put the hard roof under the soft top)."""
    flags, extra, drop = {}, [], set()
    if style['geo'].get(37, 0) < 1:
        return flags, extra, drop
    arts = []
    for name, ents in m.articles(d):
        bi = m.base_info(d, ents)
        if bi is None or not m.lods(ents):
            continue
        arts.append((name, ents) + bi)
    types7 = {typ for name, ents, geo, typ, lev in arts if geo == 7}
    up = [a for a in arts if a[2] == 37 and a[3] == style['geo'][37]] or          [a for a in arts if a[2] == 41 and a[3] == 1]
    for name, ents, geo, typ, lev in up[:1]:
        flags[name] = ROOF_UP
        extra.append((name, ents))
    for name, ents, geo, typ, lev in arts:
        if geo == 41 and typ == 2:
            flags[name] = ROOF_DOWN
            extra.append((name, ents))
        elif geo == 7 and style['geo'].get(7, 0) not in types7:
            drop.add(name)
    return flags, extra, drop


INTERIOR_FLAGS = {0x19, 0x1b, 0x49}     # dash/gauges/roof lining, seats/doors/visor/inner glass, steering wheel
DRIVER_GEOS = (43, 56, 9)                # driver arms + legs (43), hands (56), body/head (9)
# The hands (slot 56: the whole arm with a detailed hand) are the cockpit's; their vertex frames 0..9 sweep the
# steering from full left to full right (the right hand's frames 10..19 are the gear shift). The arms (slot 43,
# low detail) and the body are seen from outside. Styles name these slots only now and then: unnamed -> type 1.
HAND_FRAMES = (0, 2, 4.5, 7, 9)          # the five steering frames kept (4.5 = mean of 4 and 5: straight ahead)


def hand_mesh(d, arts, lod, k):
    """Pieces of the hand articles at steering frame HAND_FRAMES[k] (fractional frames blend two)."""
    f = HAND_FRAMES[k]
    a = car_mesh(d, arts, lod, int(f))
    if f != int(f):
        b = car_mesh(d, arts, lod, int(f) + 1)
        for p, q in zip(a, b):
            p['pos'] = (p['pos'] + q['pos']) * 0.5
            if p.get('n') is not None and q.get('n') is not None:
                p['n'] = (p['n'] + q['n']) * 0.5
    return a


def select_interior(d, style):
    """Articles of the cockpit for this style: interior (flags INTERIOR_FLAGS) and the driver's arms/legs/hands.
    A geometry slot the style does not name takes type 0, else its lowest type (the hands have only 1 and 2)."""
    arts, avail = [], {}
    for name, ents in m.articles(d):
        bi = m.base_info(d, ents)
        if bi is None or name.startswith('Glare') or not m.lods(ents):
            continue
        geo, typ, lev = bi
        if lev in INTERIOR_FLAGS or (lev == 0x81 and geo in DRIVER_GEOS):
            avail.setdefault(geo, set()).add(typ)
            arts.append((name, ents, geo, typ))
    out = []
    for name, ents, geo, typ in arts:
        want = style['geo'].get(geo, 0) if geo else 0
        if want not in avail[geo]:
            want = 0 if 0 in avail[geo] else 1 if 1 in avail[geo] else min(avail[geo])
        if typ == want:
            out.append((name, ents))
    return out


def car_mesh(d, arts, lod, frame=0):
    """Placed pieces (original left-handed space) of the given articles at a LOD (animation frame `frame`).
    Falls back to the nearest lower-detail LOD the article has."""
    pieces = []
    for name, ents in arts:
        have = m.lods(ents)
        if not have:
            continue
        L = lod if lod in have else min(have, key=lambda x: (abs(x - lod), x))
        tr = m.transform(d, ents, L)
        for p in m.mesh(d, ents, L, frame):
            if tr is not None:
                p['pos'] = p['pos'] @ tr[:3, :3] + tr[3, :3]
            p['part'] = name
            pieces.append(p)
    return pieces


def load_car(root, car, style_idx=0):
    base = os.path.join(root, 'GameData', 'CarModel', car)
    d = load(base + '.crp')
    tpg = read_tpg(base + '.tpg')
    st = styles(tpg)[style_idx]
    return d, tpg, st


if __name__ == '__main__':
    root, car = sys.argv[1], sys.argv[2]
    out = sys.argv[3]
    d, tpg, st = load_car(root, car)
    print('style', st['name'])
    pages = texture_pages(d, tpg, st, root)
    for p, img in pages.items():
        Image.fromarray(img).save(os.path.join(out, f'{car}_page{p}.png'))
    arts = select_articles(d, st)
    print('parts', [a[0] for a in arts])
    mats = materials(d)
    for L in (1, 2, 3, 4):
        pcs = car_mesh(d, arts, L)
        print('LOD', L, 'tris', sum(len(p['pos']) // 3 for p in pcs),
              'pages', sorted({mats.get(p['mat'], (-1,))[0] for p in pcs}))
