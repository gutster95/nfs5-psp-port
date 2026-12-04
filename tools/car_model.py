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
        if f'geometry{k}' in s and style['geo'].get(int(s[f'geometry{k}']), 0) == t:
            return True
        if f'texture{k}' in s and style['tex'].get(int(s[f'texture{k}']), 0) == t:
            return True
    return False


def texture_pages(d, tpg, style, root=None):
    """page index (0-based) -> RGBA array; pages without an embedded FSH are missing.
    Several files may share a page (they are composited). A "mirror" page (tpg sourcetpage; fileN.details mirror=1,
    mirroroffsetx/y = 0) is an unflipped copy of its source page for the other side of the car (presumably so each
    side can carry its own damage). Verified on the 993: with the copy, 0 % of the mirror-page triangles sample
    empty atlas space; with a horizontal flip 5 % do and the roof shows the windscreen-frame strip."""
    fsh = _fsh_entries(d)
    hdr = tpg['header']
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
                pg['rects'].append((x, y, w, h))
    for p, pg in pages.items():
        if pg['img'] is None and pg['src'] and pages[pg['src']]['img'] is not None:
            pg['img'] = pages[pg['src']]['img'].copy()
            pg['copy_of'] = pg['src']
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


def car_mesh(d, arts, lod):
    """Placed pieces (original left-handed space) of the given articles at a LOD.
    Falls back to the nearest lower-detail LOD the article has."""
    pieces = []
    for name, ents in arts:
        have = m.lods(ents)
        if not have:
            continue
        L = lod if lod in have else min(have, key=lambda x: (abs(x - lod), x))
        tr = m.transform(d, ents, L)
        for p in m.mesh(d, ents, L):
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
