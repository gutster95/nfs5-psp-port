"""Converter: the user's NFS5 PC files -> PSP engine data (all tracks and cars).

Usage: python -I convert.py <NFS5 dir> <out dir> [--tracks a,b] [--cars x,y]
Writes <out>/tracks/<name>.trk, <out>/cars/<name>.car, <out>/index.txt.
Data is derived from EA files: for the user's own use only, never distribute.

Common texture record (16-byte aligned):
  u16 w, u16 h, u16 flags, u16 npaint, u32 pad[2], u32 palette[256] RGBA, u8 pixels[w*h] (swizzled 16x8)
  flags: 1 = has cut-out alpha, 2 = blended (keep alpha), 8 = vegetation (tracks, no collision), 4 = paintable (palette entries 0..npaint-1 are a grey
  ramp that the engine multiplies with the paint colour)

track.trk (version 2)
  header: 'NF5T', u32 version, u32 ntex, u32 ngroups, u32 nverts, u32 npath,
          u32 off_tex, u32 off_groups, u32 off_verts, u32 off_path, u32 sky_tex (index or -1),
          u32 sky_top (RGBA), u32 sky_horizon (RGBA), u32 fog (RGBA), u32 pad[2]   (64 bytes)
  groups (32 bytes): f32 cx,cy,cz,r; u32 first_vert; u32 nverts; i16 tex; u16 flags; u32 pad
          flags: 1 = road, 2 = blended
  verts (24 bytes): f32 u,v; u32 colour RGBA; f32 x,y,z   (right-handed: x mirrored)
  path: f32 x,y,z, fx,fy,fz per centre-line slice (6 m)
sound/<bank>.snd: engine sound bank (see build_sound); sound/cars.txt: "<car> <bank>" per line
sound/sfx.snd: effect sounds (see build_sfx), slot choice in sound/sfx.txt
music/<id>.sch: the game's music streams, copied unchanged from GameData/Music/zzzymus.viv (EA SCHl: 'SCHl' PT
  header, 'SCCl' block count, 'SCDl' blocks, 'SCEl' end; 32 kHz stereo EA-XA, see proto/src/music.c);
  music/list.txt: "<id> <title>" per line, id = game01.., menu01.., win01.., lose01.., vic01

car.car (version 3)
  header: 'NF5C', u32 version, u32 npages, u32 nbatches, u32 nverts, u32 off_pages, u32 off_batches,
          u32 off_verts, u32 lod_first[4], u32 lod_count[4], u32 npaints, u32 paints[8] RGBA, f32 radius,
          u32 off_damage (v3), pad (to 112 bytes)
  damage (v3): per vertex i8 dx, dy, dz, pad: displacement of the fully dented car in 1/256 m (game data)
  batches (32 bytes): u32 first_vert, u32 nverts, i16 page, u16 flags, u8 part, u8 pad[3], f32 pivot x,y,z, u32 pad
          flags: 2 = blended, 4 = paint, 8 = cut-out (rims: alpha test), 1024 = interior colour (CarInt); part: 0 body, 1..4 wheels FL FR RL RR (for spinning/steering)
  verts (24 bytes): f32 u,v; u32 colour (baked light); f32 x,y,z  (right-handed, front = +z, ground y = 0)
"""
import configparser
import os
import re
import shutil
import struct
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car_model as cm  # noqa: E402
import collision_data as coll
import ai_data  # noqa: E402
import ea_audio as ea  # noqa: E402
import nfs5model as m  # noqa: E402
from build_proto_data import fsh_images  # noqa: E402
from refpack import load  # noqa: E402

TRACK_TEX_MAX = 128
CAR_TEX_MAX = 256
CAR_LODS = (1, 2, 3, 4)
VERT = np.dtype([('u', '<f4'), ('v', '<f4'), ('c', 'u1', 4), ('x', '<f4'), ('y', '<f4'), ('z', '<f4')])


# ------------------------------------------------------------ textures -------
def swizzle(pix, w, h):
    a = pix.reshape(h // 8, 8, w // 16, 16)
    return a.transpose(0, 2, 1, 3).reshape(-1).tobytes()


def _pow2(n, lo, hi):
    n = max(lo, min(hi, n))
    return 1 << (n - 1).bit_length()


def _prep(arr, maxsize, paint_mask=None, force_opaque=False, cutout=False):
    """resize to power-of-two <= maxsize; returns (RGBA array, paint mask). cutout: alpha becomes 0/255"""
    img = Image.fromarray(arr, 'RGBA')
    w, h = img.size
    while w > maxsize or h > maxsize:
        w, h = max(16, w // 2), max(8, h // 2)
    w, h = _pow2(w, 16, maxsize), _pow2(h, 8, maxsize)
    a = np.asarray(img.resize((w, h), Image.LANCZOS)).copy()
    if force_opaque:
        a[..., 3] = 255
    elif cutout:
        a[..., 3] = np.where(a[..., 3] >= 64, 255, 0)
    if paint_mask is not None:
        pm = np.asarray(Image.fromarray(paint_mask.astype(np.uint8) * 255).resize((w, h), Image.NEAREST)) > 127
    else:
        pm = np.zeros((h, w), bool)
    return a, pm


def _palette(items, npaint):
    """one palette for all (array, paint mask) items: entries 0..npaint-1 grey ramp, the rest quantized"""
    pal = np.zeros((256, 4), np.uint8)
    if npaint:
        pal[:npaint, :3] = (np.arange(npaint) * 255 // (npaint - 1))[:, None]
        pal[:npaint, 3] = 255
    rest = [np.where(pm[..., None], 0, a).astype(np.uint8).reshape(-1, 4) for a, pm in items]
    rest = np.concatenate(rest)[None]
    q = Image.fromarray(rest, 'RGBA').quantize(256 - npaint, method=Image.Quantize.FASTOCTREE)
    p = np.frombuffer(bytes(q.getpalette('RGBA')), np.uint8).reshape(-1, 4)[:256 - npaint]
    pal[npaint:npaint + len(p)] = p
    return pal


def _encode(a, pm, pal, npaint, blended):
    """index the pixels with the given palette (nearest colour, paint pixels -> grey ramp)"""
    h, w = a.shape[:2]
    cand = pal[npaint:].astype(np.int32)
    px = a.reshape(-1, 4).astype(np.int32)
    idx = np.empty(len(px), np.int32)
    for i in range(0, len(px), 4096):            # nearest palette entry in RGBA space
        dd = ((px[i:i + 4096, None, :] - cand[None]) ** 2).sum(-1)
        idx[i:i + 4096] = dd.argmin(1) + npaint
    idx = idx.reshape(h, w)
    if npaint:
        lum = a[..., :3].astype(np.float32).mean(-1)
        idx = np.where(pm, np.clip(lum * (npaint - 1) / 255 + 0.5, 0, npaint - 1).astype(np.int32), idx)
    idx = idx.astype(np.uint8)
    flags = 4 if pm.any() else 0
    if blended:
        flags |= 2
    elif (pal[np.unique(idx)][:, 3] < 128).any():
        flags |= 1
    rec = struct.pack('<HHHHII', w, h, flags, npaint if pm.any() else 0, 0, 0) + pal.tobytes() + swizzle(idx, w, h)
    return rec + b'\0' * (-len(rec) % 16)


def tex_record(arr, maxsize, blended=False, paint_mask=None, force_opaque=False):
    """arr: HxWx4 uint8 RGBA. Returns the packed record (own palette)."""
    a, pm = _prep(arr, maxsize, paint_mask, force_opaque)
    npaint = 64 if pm.any() else 0
    return _encode(a, pm, _palette([(a, pm)], npaint), npaint, blended)


def rgba(c):
    return struct.unpack('<I', bytes(int(x) & 255 for x in c))[0]


# ------------------------------------------------------------ tracks ---------
def _find(dirpath, name):
    for fn in os.listdir(dirpath):
        if fn.lower() == name.lower():
            return os.path.join(dirpath, fn)
    return None


def track_sky(root, track):
    sky_dir = os.path.join(root, 'GameData', 'Track', 'Sky')
    f = _find(sky_dir, track + '.fsh') or _find(sky_dir, track.rstrip('0123456789') + '.fsh') \
        or _find(sky_dir, 'default.fsh')
    imgs = fsh_images(load(f))
    horz = np.asarray(imgs['horz'].convert('RGBA')) if 'horz' in imgs else None
    top, hor = (110, 150, 210, 255), (200, 215, 230, 255)
    if 'hzcl' in imgs:
        hz = np.asarray(imgs['hzcl'].convert('RGBA')).reshape(-1, 4)
        top, hor = tuple(hz[0]), tuple(hz[-1])
    return horz, top, hor


VEG_NAME = re.compile(r'TREE|SHRUB|BUSH(?!CLIF)|FOREST|OAK|PALM|PINE|FIR|VINE|HEDGE|PLANT|FOLIAGE')


def build_track(root, track, out_path):
    d = load(os.path.join(root, 'GameData', 'Track', track + '.crp'))
    imgs = fsh_images(load(os.path.join(root, 'GameData', 'Track', track + '.fsh')))
    mat_tex, mat_shader, path = {}, {}, []
    for raw, ln, cnt, t in m.misc(d):
        if raw[2:4] == b'tm':
            k = raw[0] | raw[1] << 8
            mat_tex[k] = d[t + 0x28:t + 0x2C].decode('latin1')
            mat_shader[k] = d[t + 0x10:t + 0x20].split(b'\0')[0].decode('latin1')
        elif raw == b'DmiS':
            for i in range(cnt):
                pos = struct.unpack_from('<3f', d, t + i * 80 + 4)
                fwd = struct.unpack_from('<3f', d, t + i * 80 + 28)
                path.append((-pos[0], pos[1], pos[2], -fwd[0], fwd[1], fwd[2]))
    # SimD holds the main line followed by branches: keep the longest run without a jump > 50 m
    runs, cur = [], []
    for q in path:
        if cur and np.linalg.norm(np.subtract(q[:3], cur[-1][:3])) > 50:
            runs.append(cur)
            cur = []
        cur.append(q)
    runs.append(cur)
    # the runs form a graph (junctions): chain from run 0, always continuing with the unused run whose
    # start is nearest to the current end (< 30 m)
    main = list(runs[0])
    used = {0}
    while True:
        end = np.array(main[-1][:3])
        best, bd = None, 30.0
        for i, r in enumerate(runs):
            if i in used:
                continue
            dist = np.linalg.norm(np.array(r[0][:3]) - end)
            if dist < bd:
                best, bd = i, dist
        if best is None:
            break
        used.add(best)
        main.extend(runs[best])
    tex_names = sorted({n for n in mat_tex.values() if n in imgs})
    tex_index = {n: i for i, n in enumerate(tex_names)}
    # vegetation textures (no collision in the game): a texture counts as vegetation when most of its
    # triangles belong to parts named like plants (TREE, XTREE, SHRUB, BUSH but not BUSHCLIFF, FOREST, OAK ...).
    # Voting per texture keeps fences/guardrails inside mixed chunks ("TREENFEN") solid.
    veg_votes = {}
    for name, ents in m.articles(d):
        veg = bool(VEG_NAME.search(name.upper()))
        for p in m.mesh(d, ents, 0):
            tn = mat_tex.get(p['mat'])
            if tn in tex_index:
                a, b = veg_votes.get(tn, (0, 0))
                veg_votes[tn] = (a + (len(p['pos']) // 3 if veg else 0), b + len(p['pos']) // 3)
    veg_tex = {n for n, (a, b) in veg_votes.items() if b and a * 2 > b}
    # translucent textures (tree shadows sh80 on the road, water, waterfalls, neon, light beams, arrows, finish
    # banner): hardly any fully opaque pixel and much partial alpha. They are drawn blended after the opaque
    # track (group flag 2); foliage keeps its cut-out (antialiased edges, but a third or more of it is opaque).
    blend_tex = set()
    for n in tex_names:
        al = np.asarray(imgs[n].convert('RGBA'))[..., 3]
        if (al >= 247).mean() < 0.1 and ((al > 8) & (al < 247)).mean() > 0.3:
            blend_tex.add(n)
    groups, verts = [], []
    nvert = 0
    st = dict(groups=0, tris=0, dropped=0, nocolour=0)
    for name, ents in m.articles(d):
        is_road = name.startswith('RD')
        # library articles (Base word bit 0x8000: cones, arrows, vehicles ... placed by the scenario .scn
        # files) are templates in their own coordinates: group flag 0x10, FourCC (Base +0x44) in the pad word
        prop = 0
        for lv, cid, lf, cnt, t in ents:
            if cid == b'Ba':
                if struct.unpack_from('<I', d, t)[0] & 0x8000:
                    prop = struct.unpack_from('<I', d, t + 0x44)[0] or 0xFFFFFFFF
                break
        for p in m.mesh(d, ents, 0):
            pos = p['pos'] * np.array([-1.0, 1.0, 1.0], np.float32)
            n = len(pos)
            if not n:
                continue
            col = p['col']
            if col is None:
                col = np.full((n, 4), 255, np.uint8)
                st['nocolour'] += 1
            # mirroring x flips the winding: swap the 2nd and 3rd corner
            order = np.arange(n).reshape(-1, 3)[:, [0, 2, 1]].reshape(-1)
            pos, uv, col = pos[order], p['uv'][order], col[order]
            tex = tex_index.get(mat_tex.get(p['mat']), -1)
            c = pos.mean(axis=0)
            r = float(np.linalg.norm(pos - c, axis=1).max())
            flags = 0x10 if prop else 1 if is_road else 0
            if mat_tex.get(p['mat']) in blend_tex:
                flags |= 2
            groups.append(struct.pack('<4fIIhHI', *c, r, nvert, n, tex, flags, prop))
            rec = np.zeros(n, VERT)
            rec['u'], rec['v'], rec['c'] = uv[:, 0], uv[:, 1], col
            rec['x'], rec['y'], rec['z'] = pos[:, 0], pos[:, 1], pos[:, 2]
            verts.append(rec.tobytes())
            nvert += n
            st['groups'] += 1
            st['tris'] += n // 3
            st['dropped'] += p['dropped']
    texrecs = [tex_record(np.asarray(imgs[n].convert('RGBA')), TRACK_TEX_MAX, blended=n in blend_tex) for n in tex_names]
    # flag 8: vegetation (only meaningful together with a cut-out: the collision skips it)
    texrecs = [r[:4] + struct.pack('<H', struct.unpack_from('<H', r, 4)[0] | (8 if n in veg_tex else 0)) + r[6:]
               for r, n in zip(texrecs, tex_names)]
    st['veg_tex'] = len(veg_tex)
    st['blend_tex'] = len(blend_tex)
    horz, top, hor = track_sky(root, track)
    sky_tex = -1
    if horz is not None:
        sky_tex = len(texrecs)
        texrecs.append(tex_record(horz, 256))
    texblob = b''.join(texrecs)
    gblob, vblob = b''.join(groups), b''.join(verts)
    pblob = b''.join(struct.pack('<6f', *q) for q in main)
    off_tex = 64
    off_groups = off_tex + len(texblob)
    off_verts = off_groups + len(gblob)
    off_verts += -off_verts % 16
    off_path = off_verts + len(vblob)
    hdr = b'NF5T' + struct.pack('<10I', 2, len(texrecs), len(groups), nvert, len(main), off_tex, off_groups,
                                off_verts, off_path, sky_tex & 0xFFFFFFFF)
    hdr += struct.pack('<3I', rgba(top), rgba(hor), rgba(hor))
    hdr += bytes(64 - len(hdr))
    blob = bytearray(off_path + len(pblob))
    blob[:64] = hdr
    blob[off_tex:off_tex + len(texblob)] = texblob
    blob[off_groups:off_groups + len(gblob)] = gblob
    blob[off_verts:off_verts + len(vblob)] = vblob
    blob[off_path:] = pblob
    with open(out_path, 'wb') as f:
        f.write(blob)
    st.update(textures=len(texrecs), path=len(main), mb=round(len(blob) / 1e6, 2))
    return st


# ------------------------------------------------------------ cars -----------
WHEEL_PARTS = {'WheelFront': (1, 2), 'WheelRear': (3, 4), 'TreadFront': (1, 2), 'TreadRear': (3, 4)}


def car_paints(root, car):
    f = os.path.join(root, 'GameData', 'CarModel', car + '.clr')
    out = []
    if os.path.exists(f):
        cp = configparser.ConfigParser(strict=False, interpolation=None)
        with open(f, encoding='latin1') as fh:
            cp.read_string(fh.read())
        for s in cp.sections():
            try:
                out.append((int(cp[s]['color1.r']), int(cp[s]['color1.g']), int(cp[s]['color1.b']), 255))
            except KeyError:
                pass
    return out[:8] or [(200, 30, 30, 255)]


def driver_cams(root, out_path):
    """cars/drivercam.txt: the in-car camera (camera mode 0, BumperCam) per model from the .tpg [header]:
    drivercampos / drivercamrot, overridden per body style k by drivercamposstyle<k> / drivercamrotstyle<k>.
    Lines "<model> <k|-1> px py pz rx ry rz" (-1 = default). Position in the original car frame (right, up,
    forward) from the car's centre; rotation in degrees (x = pitch down)."""
    cdir = os.path.join(root, 'GameData', 'CarModel')
    lines = []
    for fn in sorted(os.listdir(cdir)):
        if not fn.lower().endswith('.tpg'):
            continue
        kv = {}
        sec = ''
        for ln in open(os.path.join(cdir, fn), encoding='latin1'):
            ln = ln.strip()
            if ln.startswith('['):
                sec = ln.lower()
            elif sec == '[header]' and '=' in ln:
                k, v = ln.split('=', 1)
                kv[k.strip().lower()] = v.strip()
        model = fn[:-4].lower()
        def vec(key):
            try:
                return [float(x) for x in kv[key].split(',')[:3]]
            except (KeyError, ValueError):
                return None
        styles = sorted({int(k[len('drivercamposstyle'):]) for k in kv if k.startswith('drivercamposstyle')} |
                        {int(k[len('drivercamrotstyle'):]) for k in kv if k.startswith('drivercamrotstyle')})
        base_p, base_r = vec('drivercampos'), vec('drivercamrot') or [0.0, 0.0, 0.0]
        if base_p:
            lines.append('%s -1 %s' % (model, ' '.join('%.6f' % x for x in base_p + base_r)))
        for k in styles:
            p = vec('drivercamposstyle%d' % k) or base_p
            r = vec('drivercamrotstyle%d' % k) or base_r
            if p:
                lines.append('%s %d %s' % (model, k, ' '.join('%.6f' % x for x in p + r)))
    with open(out_path, 'w') as f:
        f.write(chr(10).join(lines) + chr(10))
    return len(lines)


def body_styles(root):
    """Body style per catalogue variant: FEData/Data/nfs5.car records (0x670 bytes), model name at +0x7f,
    style index at +0x1c0 (u16; .tpg section style<k+1>, sent to the game as .BODYSTYLE). {model: {k, ...}}"""
    p = _find(os.path.join(root, 'FEData'), 'Data')
    p = _find(p, 'nfs5.car') if p else None
    out = {}
    if not p:
        return out
    x = open(p, 'rb').read()
    for i in range(len(x) // 0x670):
        r = x[i * 0x670:(i + 1) * 0x670]
        m = r[0x7f:0x7f + 16].split(b'\0')[0].decode('latin-1').lower()
        out.setdefault(m, set()).add(struct.unpack_from('<H', r, 0x1c0)[0])
    return out


DRIVER_PARTS = ('Driver', 'LODDriver', 'LeftArm', 'RightArm', 'LeftHand', 'RightHand', 'Legs', 'Head')


def build_car(root, car, out_path, style_idx=0):
    d, tpg, st = cm.load_car(root, car, style_idx)
    pages = cm.texture_pages(d, tpg, st, root)
    mats = cm.materials(d)
    arts = cm.select_articles(d, st)
    # which pages are blended (windows, shadows) / paintable (exterior)
    blended_pages, paint_pages = set(), set()
    for k, (page, shader) in mats.items():
        # CarWindow pages are drawn opaque (tinted): the interior is not rendered, so see-through glass would show
        # an empty shell; it also saves blending work on the GE
        if shader.startswith('CarExt'):
            paint_pages.add(page)
    # interior (CarInt): its light grey pixels take the car's interior colour (nfs5.car +0x528 list), e.g. the
    # flat grey trim page and the steering wheel; same grey ramp as the paint, a second CLUT per car instance
    int_pages = {page for page, shader in mats.values() if shader.startswith('CarInt')}
    # rims: their image's alpha marks the wheel disc (0 around it); kept as a cut-out on the pages CarWheel
    # materials use (the page alpha elsewhere is a reflectivity mask, so the cut-out is enabled per batch)
    cutout_pages = {page for page, shader in mats.values() if shader.startswith('CarWheel')}
    for name, ents in arts:
        if name.startswith('WheelShadow'):
            for p in m.mesh(d, ents, m.lods(ents)[0] if m.lods(ents) else 1):
                blended_pages.add(mats.get(p['mat'], (-1,))[0])
    roof_flags, roof_extra, roof_drop = cm.roof_articles(d, st)
    arts = [a for a in arts if a[0] not in roof_drop]
    arts = arts + [a for a in roof_extra if a[0] not in {n for n, _ in arts}]
    lod_pieces = {L: cm.car_mesh(d, arts, L) for L in CAR_LODS}
    int_arts = cm.select_interior(d, st)
    hand_arts = [a for a in int_arts if cm.m.base_info(d, a[1])[0] == 56]
    # cockpit (driver's view), batches after LOD 4: interior, driver body/arms (frame 4.5 = straight ahead) and the
    # hands at the five steering frames (batch byte `frame` = k + 1)
    int_pieces = cm.hand_mesh(d, [a for a in int_arts if a not in hand_arts], 1, 2)
    for k in range(len(cm.HAND_FRAMES)):
        for p in cm.hand_mesh(d, hand_arts, 1, k):
            p['frame'] = k + 1
            int_pieces.append(p)
    copy_of = cm.copy_pages(tpg)            # the second exterior page is an identical copy: reuse the source page
    mats = {k: (copy_of.get(pg, pg), sh) for k, (pg, sh) in mats.items()}
    blended_pages = {copy_of.get(pg, pg) for pg in blended_pages}
    paint_pages = {copy_of.get(pg, pg) for pg in paint_pages}
    int_pages = {copy_of.get(pg, pg) for pg in int_pages}
    cutout_pages = {copy_of.get(pg, pg) for pg in cutout_pages} - blended_pages
    used = {mats.get(p['mat'], (-1,))[0] for pcs in list(lod_pieces.values()) + [int_pieces] for p in pcs}
    # steering wheel: turns with the steering about its column (the wheel's normal), pivot = its centre
    steer = [p for p in int_pieces if p['part'].startswith('Steer')]
    steer_pivot, steer_tilt = np.zeros(3), 0.0
    if steer:
        sp = np.concatenate([p['pos'] for p in steer]) * np.array([1, 1, -1])
        steer_pivot = sp.mean(0)
        ev = np.linalg.eigh(np.cov((sp - steer_pivot).T))[1][:, 0]     # smallest spread = column direction
        if ev[2] < 0:
            ev = -ev
        steer_tilt = float(np.arctan2(ev[1], ev[2]))                    # column pitch in the y/z plane
    page_ids = sorted(k for k in pages if k in used)
    page_index = {k: i for i, k in enumerate(page_ids)}
    # all paintable pages share one palette, so a single paint CLUT per car instance colours all of them
    prepped = {}
    for k in page_ids:
        arr = pages[k]
        pm = None
        if k in paint_pages or k in int_pages:
            # light grey pixels take the paint colour; whether they are painted is decided per batch by the
            # material's shader (CarExt* paint, CarInt interior colour), so rims on a shared page keep their colours
            a = arr.astype(np.int32)
            pm = ((a[..., :3].max(-1) - a[..., :3].min(-1)) < 24) & (a[..., :3].min(-1) > 60)
        prepped[k] = _prep(arr, CAR_TEX_MAX if k in paint_pages else 128, pm,
                           force_opaque=k not in blended_pages and k not in cutout_pages, cutout=k in cutout_pages)
    paint_ids = [k for k in page_ids if prepped[k][1].any()]
    shared = _palette([prepped[k] for k in paint_ids], 64) if paint_ids else None
    recs = []
    for k in page_ids:
        a, pm = prepped[k]
        if k in paint_ids:
            recs.append(_encode(a, pm, shared, 64, k in blended_pages))
        else:
            recs.append(_encode(a, pm, _palette([(a, pm)], 0), 0, k in blended_pages))
    light = np.array([0.35, 0.85, -0.4])
    light /= np.linalg.norm(light)
    batches, verts, dmgs = [], [], []
    lod_first, lod_count = [], []
    nvert = 0
    radius = 0.0
    tris = {}
    for L in CAR_LODS + ('int',):
        lod_first.append(len(batches))
        pcs = lod_pieces[L] if L != 'int' else int_pieces
        tris[L] = 0
        for p in pcs:
            pos = p['pos'].copy()
            pos[:, 2] = -pos[:, 2]          # left-handed, front -z  ->  right-handed, front +z (x unchanged)
            n = len(pos)
            order = np.arange(n).reshape(-1, 3)[:, [0, 2, 1]].reshape(-1)
            pos, uv = pos[order], p['uv'][order].copy()
            page, shader = mats.get(p['mat'], (-1, ''))
            tri = pos.reshape(-1, 3, 3)
            nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
            shade = 0.55 + 0.45 * np.clip(np.abs(nrm @ light), 0, 1)
            if p.get('n') is not None:
                vn = p['n'][order].copy()
                vn[:, 2] = -vn[:, 2]
                shade = np.repeat(shade, 3) * 0 + 0.5 + 0.5 * np.clip(vn @ light, 0, 1)
            else:
                shade = np.repeat(shade, 3)
            col = np.stack([shade * 255] * 3 + [np.full(n, 255.0)], 1).clip(0, 255).astype(np.uint8)
            rec = np.zeros(n, VERT)
            rec['u'], rec['v'], rec['c'] = uv[:, 0], uv[:, 1], col
            rec['x'], rec['y'], rec['z'] = pos[:, 0], pos[:, 1], pos[:, 2]
            verts.append(rec.tobytes())
            dm = np.zeros((n, 4), np.float32)
            if p.get('dmg') is not None:
                dm[:, :3] = p['dmg'][order]
                dm[:, 2] = -dm[:, 2]
            dmgs.append(np.clip(np.round(dm * 256), -127, 127).astype(np.int8).tobytes())
            part = 0
            for key, (left, right) in WHEEL_PARTS.items():
                if p['part'].startswith(key):
                    part = left if pos[:, 0].mean() > 0 else right
            pivot = pos.mean(0) if part else np.zeros(3)
            extra = 0
            if L == 'int' and p['part'].startswith('Steer'):
                part, pivot = 5, steer_pivot          # part 5: steering wheel
                extra = struct.unpack('<I', struct.pack('<f', steer_tilt))[0]
            flags = (2 if page in blended_pages else 0) | (4 if shader.startswith('CarExt') else 0) |                     (8 if shader.startswith('CarWheel') and page in cutout_pages else 0) |                 (32 if shader.startswith('CarWindow') or 'Glass' in p['part'] else 0) | roof_flags.get(p['part'], 0) |                 (256 if L == 'int' and (p['part'].startswith(('DriverBody', 'LODDriver', 'Head')) or 'Arm' in p['part'] or
                                        p['part'].startswith('Legs')) else 0) |                 (512 if L == 'int' and 'Hand' in p['part'] else 0) |                 (1024 if shader.startswith('CarInt') and not p['part'].startswith(DRIVER_PARTS) else 0)
            batches.append(struct.pack('<IIhHBB2x3fI', nvert, n, page_index.get(page, -1), flags, part, p.get('frame', 0),
                                       *pivot, extra))
            nvert += n
            tris[L] += n // 3
            if L != 'int':
                radius = max(radius, float(np.linalg.norm(pos, axis=1).max()))
        lod_count.append(len(batches) - lod_first[-1])
    paints = car_paints(root, car)
    texblob, bblob, vblob, dblob = b''.join(recs), b''.join(batches), b''.join(verts), b''.join(dmgs)
    off_pages = 112
    off_batches = off_pages + len(texblob)
    off_verts = off_batches + len(bblob)
    off_verts += -off_verts % 16
    off_dmg = off_verts + len(vblob)
    hdr = b'NF5C' + struct.pack('<7I', 3, len(recs), len(batches), nvert, off_pages, off_batches, off_verts)
    int_first, int_count = lod_first[4], lod_count[4]
    hdr += struct.pack('<4I', *lod_first[:4]) + struct.pack('<4I', *lod_count[:4])
    hdr += struct.pack('<I', len(paints)) + struct.pack('<8I', *([rgba(c) for c in paints] + [0] * (8 - len(paints))))
    hdr += struct.pack('<f', radius) + struct.pack('<I', off_dmg)
    hdr += struct.pack('<HH', int_first, int_count)     # cockpit batches (0 count: none)
    hdr += bytes(112 - len(hdr))
    blob = bytearray(off_dmg + len(dblob))
    blob[:112] = hdr
    blob[off_pages:off_pages + len(texblob)] = texblob
    blob[off_batches:off_batches + len(bblob)] = bblob
    blob[off_verts:off_dmg] = vblob
    blob[off_dmg:] = dblob
    with open(out_path, 'wb') as f:
        f.write(blob)
    return dict(style=st['name'], tris=tris, pages=len(recs), kb=len(blob) // 1024)


# ------------------------------------------------------------ physics data ---
# car model -> simulation file in GameData/Simulation/CarData (one representative variant per model;
# traffic and other non-player cars use default.sim)
SIM_FILES = {
    '356_1': '356coupe13', '356a': '356Acoupe16', '356b': '356Bcoupe16', '550': '550Arace', '901': '901coupe20',
    '914': '914coupe20', '928': '928coupeGTS54', '930': '930Tcoupe33', '935': '935race', '944': '944Tcoupe25',
    '959': '959coupe29', '964': '964coupe36', '993': '993coupe36', '996': '996coupe34', 'boxster': 'boxster25',
    'gt1': 'GT1race', 'gt2': 'GT2race', 'gt3': 'GT3race', 'f901': '901coupe20', 'f996': '996coupe34',
    'fboxster': 'boxster25', 'cop356': '356coupe13', 'cop356_german': '356coupe13', 'cop930': '930Tcoupe33',
    'cop930_german': '930Tcoupe33', 'cop993': '993coupe36', 'cop993_german': '993coupe36',
}


def copy_sim(root, car, out_path):
    """Copies the car's 328-byte .sim record (read by the PSP physics: mass, wheelbase, gears, torque curve)."""
    sdir = os.path.join(root, 'GameData', 'Simulation', 'CarData')
    f = _find(sdir, SIM_FILES.get(car, 'default') + '.sim') or _find(sdir, 'default.sim')
    data = load_raw(f)
    if len(data) != 328:
        raise ValueError('unexpected .sim size %d' % len(data))
    with open(out_path, 'wb') as fh:
        fh.write(data)
    return os.path.basename(f)


# model name (AICarData stem, res+0x2a8) for a .sim stem; Sim_DeriveFields picks the tyre type (GT1/GT2/GT3/935)
# and the 959's front weight from it
SIM_MODELS = [('356A', '356A'), ('356B', '356B'), ('356', '356'), ('550', '550a'), ('901', '901'), ('914', '914'),
              ('928', '928'), ('930T', '930t'), ('935', '935'), ('944', '944'), ('959', '959'), ('964', '964'),
              ('965T', '965t'), ('9936', '993'), ('993T', '993t'), ('993', '993'), ('996T', '996t'), ('996', '996'),
              ('GT1', 'Gt1'), ('GT2', 'Gt2'), ('GT3', 'Gt3'), ('boxster', 'boxster'), ('default', 'default')]


def sim_model(stem):
    low = stem.lower()
    return next((m for p, m in SIM_MODELS if low.startswith(p.lower())), 'default')


def build_collision(root, track, animdefs, out_path):
    """tracks/<name>.col: the original support polygons and barrier edges (tools/collision_data.py)."""
    d = load(os.path.join(root, 'GameData', 'Track', track + '.crp'))
    polys, st = coll.track_support(d, animdefs)
    edges = coll.track_edges(load_raw(os.path.join(root, 'GameData', 'Track', track + '.edg')))
    n = coll.write_track_col(out_path, polys, edges)
    ai = ai_data.write_track_ai(root, track, d, out_path[:-4] + '.ai')
    ai_data.write_track_ai(root, track, d, out_path[:-4] + '_b.ai', reverse=True)
    return dict(support=n, edges=len(edges), skipped_special=st['special'], ai=ai)


def load_raw(path):
    with open(path, 'rb') as fh:
        return fh.read()


# ------------------------------------------------------------ engine sounds --
TRAFFIC_BANK = 'sd8c'


def sim_sound_banks(root):
    """simulation variant (lower case) -> engine sound bank (sdXX), from FEData/Data/nfs5.car."""
    d = load_raw(os.path.join(root, 'FEData', 'Data', 'nfs5.car'))
    sims = {f[:-4].lower() for f in os.listdir(os.path.join(root, 'GameData', 'Simulation', 'CarData'))
            if f.lower().endswith('.sim')}
    out = {}
    for m in re.finditer(rb'finallogos', d):
        strs = [s.decode('latin1') for s in re.findall(rb'[ -~]{3,}', d[max(0, m.start() - 400):m.start() + 120])]
        fl = next((i for i, x in enumerate(strs) if 'finallogos' in x), None)
        if fl is None:
            continue
        sd = next((s for s in strs[fl:] if re.fullmatch(r'sd[0-9x][a-c]?', s)), None)
        sim = next((s.lower() for s in reversed(strs[:fl]) if s.lower() in sims), None)
        if sd and sim:
            out.setdefault(sim, sd)
    return out


def car_sound_bank(root, car, table):
    return table.get(SIM_FILES.get(car, '').lower(), TRAFFIC_BANK)


def build_sound(root, bank, redline, out_path):
    """Engine sound bank -> .snd: the samples of the four crossfade tables (exterior load/coast, cockpit
    load/coast) decoded to 16-bit PCM, their recording rpm, loop points and the tables' volume curves.

    Format (little endian): 'NF5S', u32 version 1, u32 sample count, u32 0; 4 tables (ELT, ECT, CLT, CCT) of
    8 x i32 sample index (-1 = unused) + 8 x 512 volume bytes (0..127 over the rpm axis, index = rpm * 447 /
    redline: the curves are the same in every bank and were calibrated on the 993); then per sample
    u32 data offset, u32 length, u32 loop start, u32 loop end, u32 rate, f32 recording rpm; then int16 data.
    Recording rpm: the PT root note (0x07) + fine tune (0x10, 1/256 semitone) is the firing frequency of a six
    (rpm / 20); octave errors are corrected toward the slot's expected share of the redline."""
    v = ea.viv_files(load_raw(_find(os.path.join(root, 'GameData', 'Sounds'), bank + '.viv')))
    bnk = v[bank + '.bnk']
    ents = ea.bank_entries(bnk)
    expected = {0: 0.35, 1: 0.55, 2: 0.75, 3: 0.92}
    used, tables = [], []
    for ext in ('elt', 'ect', 'clt', 'cct'):
        t = v.get(bank + '.' + ext)
        idx, vols = [], []
        for k in range(8):
            s = t[0x20 + k] if t else 255
            off = struct.unpack_from('<I', t, 0x128 + 4 * k)[0] if t else 0
            if s == 255 or not off or s not in ents:
                idx.append(-1)
                vols.append(bytes(512))
                continue
            vol = t[0x128 + off:0x128 + off + 510]
            key = (s, k % 4, ext[1] == 'c' and k % 4 == 0)
            if key not in used:
                used.append(key)
            idx.append(used.index(key))
            vols.append(bytes(vol) + bytes(512 - len(vol)))
        tables.append((idx, vols))
    recs, blobs, pos = [], [], 0
    for slot, k, idle in used:
        t = ents[slot]
        pcm = ea.decode(bnk, t)
        note = t.get(0x07)
        fine = t.get(0x10, 0)
        if fine > 127:
            fine -= 256
        exp = (0.13 if idle else expected[k]) * redline
        rpm = 440.0 * 2 ** ((note + fine / 256.0 - 69) / 12) * 20 if note else exp
        while rpm > exp * 1.42:
            rpm /= 2
        while rpm < exp / 1.42:
            rpm *= 2
        ls, le = t.get(0x86, 0), t.get(0x87, 0)
        if le <= ls + 64 or le >= len(pcm):
            ls, le = 0, len(pcm) - 1
        recs.append(struct.pack('<5If', pos, len(pcm), ls, le, ea.rate(t), rpm))
        blobs.append(pcm.astype('<i2').tobytes())
        pos += len(pcm) * 2
    hdr = b'NF5S' + struct.pack('<3I', 1, len(used), 0)
    tb = b''.join(struct.pack('<8i', *idx) + b''.join(vols) for idx, vols in tables)
    base = len(hdr) + len(tb) + 24 * len(recs)
    recs = [struct.pack('<5If', *((struct.unpack('<5If', r)[0] + base,) + struct.unpack('<5If', r)[1:]))
            for r in recs]
    with open(out_path, 'wb') as fh:
        fh.write(hdr + tb + b''.join(recs) + b''.join(blobs))
    return dict(samples=len(used), kb=(base + pos) // 1024)


SFX_EVENTS = ('skid', 'scrape', 'impact')
SFX_DEFAULT = (
    '# effect  slot[,slot...] of GameData/Sounds/SND_coll.bnk. skid/scrape as the original Sfx_PlayEvent 0x4a93c0',
    '# on the road (surface 1, patch 5): standard tyres 0x2a, body scrape 0x28 (slot 8 was a siren). The impact',
    '# slots are still guessed from the spectra. Edit and run convert.py again (--tracks none --cars none).',
    'skid 42',
    'scrape 40',
    'impact 48,49,53,57,61',
)


def build_sfx(root, out_dir):
    """Effect sounds -> sound/sfx.snd: 'NF5X', u32 version 1, u32 nevents, u32 nsamples; per event u32 first
    sample, u32 count (order: skid, scrape, impact); per sample <5I> data offset, length, loop start, loop end
    (le <= ls: one-shot), rate; then int16 PCM. The slot choice comes from sound/sfx.txt (written once)."""
    cfg = os.path.join(out_dir, 'sfx.txt')
    if not os.path.exists(cfg):
        with open(cfg, 'w') as fh:
            fh.write(chr(10).join(SFX_DEFAULT) + chr(10))
    want = {}
    for line in open(cfg):
        line = line.split('#')[0].split()
        if len(line) == 2 and line[0] in SFX_EVENTS:
            want[line[0]] = [int(x) for x in line[1].split(',') if x.strip()]
    d = load_raw(os.path.join(root, 'GameData', 'Sounds', 'SND_coll.bnk'))
    ents = ea.bank_entries(d)
    events, recs, blobs, pos = [], [], [], 0
    for ev in SFX_EVENTS:
        slots = [k for k in want.get(ev, []) if k in ents]
        events.append(struct.pack('<2I', len(recs), len(slots)))
        for k in slots:
            t = ents[k]
            pcm = ea.decode(d, t)
            ls, le = t.get(0x86, 0), t.get(0x87, 0)
            if ev == 'impact' or le <= ls + 64 or le >= len(pcm):
                ls, le = (0, 0) if ev == 'impact' else (0, len(pcm) - 1)
            recs.append([pos, len(pcm), ls, le, ea.rate(t)])
            blobs.append(pcm.astype('<i2').tobytes())
            pos += len(pcm) * 2
    base = 16 + 8 * len(events) + 20 * len(recs)
    out = b'NF5X' + struct.pack('<3I', 1, len(events), len(recs)) + b''.join(events)
    out += b''.join(struct.pack('<5I', r[0] + base, *r[1:]) for r in recs) + b''.join(blobs)
    with open(os.path.join(out_dir, 'sfx.snd'), 'wb') as fh:
        fh.write(out)
    return dict(samples=len(recs), kb=len(out) // 1024)


# ------------------------------------------------------------ main -----------
def main():
    root, out = sys.argv[1], sys.argv[2]
    args = sys.argv[3:]
    tracks = cars = None
    coll_only = '--collision-only' in args   # .col / .phy / .sim only (fast)
    for i, a in enumerate(args):
        if a == '--tracks':
            tracks = [t for t in args[i + 1].split(',') if t and t != 'none']
        if a == '--cars':
            cars = [c for c in args[i + 1].split(',') if c and c != 'none']
    tdir = os.path.join(root, 'GameData', 'Track')
    cdir = os.path.join(root, 'GameData', 'CarModel')
    if tracks is None:
        tracks = sorted(f[:-4] for f in os.listdir(tdir) if f.lower().endswith('.crp'))
    if cars is None:
        cars = sorted(f[:-4] for f in os.listdir(cdir) if f.lower().endswith('.crp'))
    os.makedirs(os.path.join(out, 'tracks'), exist_ok=True)
    os.makedirs(os.path.join(out, 'cars'), exist_ok=True)
    animdefs = coll.load_animdefs(os.path.join(tdir, 'animdefs.txt'))
    for t in tracks:
        if not coll_only:
            print('track', t, build_track(root, t, os.path.join(out, 'tracks', t + '.trk')), flush=True)
        print('  collision', build_collision(root, t, animdefs, os.path.join(out, 'tracks', t + '.col')), flush=True)
        # Factory Driver scenarios (<track>_st<n>.scn, text): read at run time by mission.c,
        for f in os.listdir(tdir):
            # and the replay TV cameras (<track>_cameras.scn): replay.c
            if (f.lower().startswith(t.lower() + '_st') or f.lower() == t.lower() + '_cameras.scn') and f.lower().endswith('.scn'):
                shutil.copyfile(os.path.join(tdir, f), os.path.join(out, 'tracks', f.lower()))
    print('driver cameras', driver_cams(root, os.path.join(out, 'cars', 'drivercam.txt')), flush=True)
    used = body_styles(root)
    for c in cars if not coll_only else []:
        print('car', c, build_car(root, c, os.path.join(out, 'cars', c + '.car')), flush=True)
        # the other body styles the catalogue's variants use (Cabrio, Targa, Speedster ...): <car>_s<k>.car
        for k in sorted(used.get(c.lower(), ())):
            if k:
                print('  style', k, build_car(root, c, os.path.join(out, 'cars', '%s_s%d.car' % (c, k)), k), flush=True)
    for c in cars:
        sim = copy_sim(root, c, os.path.join(out, 'cars', c + '.sim'))
        d = load(os.path.join(cdir, c + '.crp'))
        print('  physics', c, sim, coll.write_car_phy(os.path.join(out, 'cars', c + '.phy'), d,
                                                     sim_model(sim[:-4])), flush=True)
    # every car variant's simulation record (the front end picks the catalogue variant's .sim)
    sdir = _find(os.path.join(root, 'GameData'), 'Simulation')
    sdir = _find(sdir, 'CarData') if sdir else None
    if sdir:
        os.makedirs(os.path.join(out, 'sims'), exist_ok=True)
        for fn in os.listdir(sdir):
            if fn.lower().endswith('.sim'):
                with open(os.path.join(out, 'sims', fn.lower()), 'wb') as fh:
                    fh.write(load_raw(os.path.join(sdir, fn)))
    # AI driver personalities (Quick Race opponents)
    os.makedirs(os.path.join(out, 'ai'), exist_ok=True)
    with open(os.path.join(out, 'ai', 'drivers.per'), 'wb') as fh:
        fh.write(load_raw(os.path.join(root, 'FEData', 'Data', 'nfs5.per')))
    if coll_only:
        return
    # engine sounds: one .snd per bank, data/sound/cars.txt maps every converted car to its bank
    os.makedirs(os.path.join(out, 'sound'), exist_ok=True)
    banks = sim_sound_banks(root)
    allcars = sorted(f[:-4] for f in os.listdir(os.path.join(out, 'cars')) if f.endswith('.car'))
    done = set()
    with open(os.path.join(out, 'sound', 'cars.txt'), 'w') as fh:
        for c in allcars:
            b = car_sound_bank(root, c, banks)
            fh.write(c + ' ' + b + chr(10))
            if b in done or (c not in cars and os.path.exists(os.path.join(out, 'sound', b + '.snd'))):
                continue
            done.add(b)
            sim = load_raw(os.path.join(out, 'cars', c + '.sim'))
            redline = struct.unpack_from('<f', sim, 148)[0] or 6500.0
            print('sound', b, 'for', c, build_sound(root, b, redline, os.path.join(out, 'sound', b + '.snd')),
                  flush=True)
    print('sfx', build_sfx(root, os.path.join(out, 'sound')), flush=True)
    # music: the streams stay in the game's format (decoded on the PSP)
    mdir = os.path.join(out, 'music')
    os.makedirs(mdir, exist_ok=True)
    mus = ea.viv_files(load_raw(os.path.join(root, 'GameData', 'Music', 'zzzymus.viv')))
    with open(os.path.join(mdir, 'list.txt'), 'w') as fh:
        for name in sorted(mus):
            mid = name.split('-')[0].lower()
            dst = os.path.join(mdir, mid + '.sch')
            if not os.path.exists(dst) or os.path.getsize(dst) != len(mus[name]):
                with open(dst, 'wb') as f:
                    f.write(mus[name])
            fh.write(mid + ' ' + name.split('-', 1)[1].replace('-', ' / ') + chr(10))
    print('music', len(mus), 'streams', flush=True)
    alltr = sorted(f[:-4] for f in os.listdir(os.path.join(out, 'tracks')) if f.endswith('.trk'))
    allcar = sorted(f[:-4] for f in os.listdir(os.path.join(out, 'cars'))
                    if f.endswith('.car') and not re.search(r'_s\d+\.car$', f))   # body styles: by name
    with open(os.path.join(out, 'index.txt'), 'w') as f:
        f.write('tracks\n' + ''.join(t + '\n' for t in alltr) + 'cars\n' + ''.join(c + '\n' for c in allcar))


if __name__ == '__main__':
    main()
