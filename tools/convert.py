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
sound/<bank>.snd: engine sound bank (see build_sound); sound/cars.txt: "<car> <bank> <spl variant>" per line;
  sound/spl/<variant>.spl: per-variant engine mix parameters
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


# car paint (the original's colour bands, page compositor 0x444130): pixel colour = band colour x red channel / 256.
# Bands are grouped by what the stripe packages (CarModel/packages.ini) and the stripe style can change: group 0 =
# bands that always take colour 1 (the body, band 3), groups 1..5 = bands 1, 5, 6, 7, 12, group 6 = bands 14/15
# (colour 4 = the interior colour). Each group is a grey ramp in the shared paint palette; the engine tints them.
BAND_GROUP = np.zeros(256, np.uint8)
for _b, _g in {1: 1, 5: 2, 6: 3, 7: 4, 12: 5, 14: 6, 15: 6}.items():
    BAND_GROUP[_b] = _g
BAND_GROUP[255] = 255
RAMP_LEVELS = (40, 12, 12, 12, 12, 12, 12)
RAMP_OFS = tuple(int(x) for x in np.cumsum((0,) + RAMP_LEVELS[:-1]))
NPAINT_BANDS = sum(RAMP_LEVELS)          # 112
PAINT_LAYOUT = 0x80000000 | RAMP_LEVELS[0] | RAMP_LEVELS[1] << 8   # TexRec pad[1]: banded paint layout (+ stripe << 16)


def _painted(pm):
    return pm != 255 if pm.dtype == np.uint8 else pm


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
    if paint_mask is not None and paint_mask.dtype == np.uint8:     # paint group map (255 = unpainted)
        pm = np.asarray(Image.fromarray(paint_mask).resize((w, h), Image.NEAREST)).copy()
    elif paint_mask is not None:
        pm = np.asarray(Image.fromarray(paint_mask.astype(np.uint8) * 255).resize((w, h), Image.NEAREST)) > 127
    else:
        pm = np.zeros((h, w), bool)
    return a, pm


def _palette(items, npaint):
    """one palette for all (array, paint mask) items: entries 0..npaint-1 grey ramp, the rest quantized"""
    pal = np.zeros((256, 4), np.uint8)
    if npaint == NPAINT_BANDS:
        for o, n in zip(RAMP_OFS, RAMP_LEVELS):
            pal[o:o + n, :3] = (np.arange(n) * 255 // (n - 1))[:, None]
        pal[:npaint, 3] = 255
    elif npaint:
        pal[:npaint, :3] = (np.arange(npaint) * 255 // (npaint - 1))[:, None]
        pal[:npaint, 3] = 255
    rest = [np.where(_painted(pm)[..., None], 0, a).astype(np.uint8).reshape(-1, 4) for a, pm in items]
    rest = np.concatenate(rest)[None]
    q = Image.fromarray(rest, 'RGBA').quantize(256 - npaint, method=Image.Quantize.FASTOCTREE)
    p = np.frombuffer(bytes(q.getpalette('RGBA')), np.uint8).reshape(-1, 4)[:256 - npaint]
    pal[npaint:npaint + len(p)] = p
    return pal


MIP_LEVELS = 3   # smaller copies after the base image (tracks): the GE's texture cache misses less on far surfaces


def _nearest(a, pal, npaint):
    """palette indices (nearest RGBA colour among the entries from npaint on)"""
    h, w = a.shape[:2]
    cand = pal[npaint:].astype(np.int32)
    px = a.reshape(-1, 4).astype(np.int32)
    idx = np.empty(len(px), np.int32)
    for i in range(0, len(px), 4096):
        dd = ((px[i:i + 4096, None, :] - cand[None]) ** 2).sum(-1)
        idx[i:i + 4096] = dd.argmin(1) + npaint
    return idx.reshape(h, w).astype(np.uint8)


def _mips(a, pal, npaint, cutout):
    """swizzled mip levels of the RGBA image a (box filter, same palette); levels stay >= 16x8"""
    out = []
    img = Image.fromarray(a, 'RGBA')
    h, w = a.shape[:2]
    for k in range(1, MIP_LEVELS + 1):
        lw, lh = w >> k, h >> k
        if lw < 16 or lh < 8:
            break
        m = np.asarray(img.resize((lw, lh), Image.BOX)).copy()
        if cutout:
            m[..., 3] = np.where(m[..., 3] >= 128, 255, 0)
        out.append(swizzle(_nearest(m, pal, npaint), lw, lh))
    return out


def _encode(a, pm, pal, npaint, blended, mips=False):
    """index the pixels with the given palette (nearest colour, paint pixels -> grey ramp). mips: append up to
    MIP_LEVELS smaller swizzled levels (count in the record's first pad word)"""
    h, w = a.shape[:2]
    cand = pal[npaint:].astype(np.int32)
    px = a.reshape(-1, 4).astype(np.int32)
    idx = np.empty(len(px), np.int32)
    for i in range(0, len(px), 4096):            # nearest palette entry in RGBA space
        dd = ((px[i:i + 4096, None, :] - cand[None]) ** 2).sum(-1)
        idx[i:i + 4096] = dd.argmin(1) + npaint
    idx = idx.reshape(h, w)
    layout = 0
    if npaint == NPAINT_BANDS and pm.dtype == np.uint8:
        red = a[..., 0].astype(np.float32)          # the original scales the band colour by the red channel
        g = np.where(pm == 255, 0, pm).astype(np.int32)
        lv = np.array(RAMP_LEVELS)[g]
        idx = np.where(pm != 255, np.array(RAMP_OFS)[g] + np.clip(red * (lv - 1) / 255 + 0.5, 0, lv - 1).astype(np.int32),
                       idx)
        layout = PAINT_LAYOUT
    elif npaint:
        lum = a[..., :3].astype(np.float32).mean(-1)
        idx = np.where(pm, np.clip(lum * (npaint - 1) / 255 + 0.5, 0, npaint - 1).astype(np.int32), idx)
    idx = idx.astype(np.uint8)
    pm = _painted(pm)
    flags = 4 if pm.any() else 0
    if blended:
        flags |= 2
    elif (pal[np.unique(idx)][:, 3] < 128).any():
        flags |= 1
    levels = _mips(a, pal, npaint, bool(flags & 1)) if mips and not npaint else []
    rec = struct.pack('<HHHHII', w, h, flags, npaint if pm.any() else 0, len(levels), layout if pm.any() else 0) + pal.tobytes() + \
        swizzle(idx, w, h) + b''.join(levels)
    return rec + b'\0' * (-len(rec) % 16)


def tex_record(arr, maxsize, blended=False, paint_mask=None, force_opaque=False, mips=False):
    """arr: HxWx4 uint8 RGBA. Returns the packed record (own palette)."""
    a, pm = _prep(arr, maxsize, paint_mask, force_opaque)
    npaint = 64 if pm.any() else 0
    return _encode(a, pm, _palette([(a, pm)], npaint), npaint, blended, mips)


def rgba(c):
    return struct.unpack('<I', bytes(int(x) & 255 for x in c))[0]


# ------------------------------------------------------------ tracks ---------
def _find(dirpath, name):
    for fn in os.listdir(dirpath):
        if fn.lower() == name.lower():
            return os.path.join(dirpath, fn)
    return None


def _sky_layers(txt):
    """Weather region A of Sky/<track>.txt: the three sky map names (`none` = no layer), X/Y scale factors, wind speeds
    and directions (degrees)"""
    lines = [ln.strip() for ln in open(txt, encoding='latin1')]
    def block(tag):
        for i, ln in enumerate(lines):
            if ln.lower().startswith(tag):
                return lines[i + 1:i + 4]
        return []
    def nums(tag):
        out = []
        for v in block(tag):
            try:
                out.append(float(v))
            except ValueError:
                out.append(0.0)
        return out + [0.0] * (3 - len(out))
    return block('# sky map'), nums('#x scale'), nums('#y scale'), nums('#wind speed'), nums('#wind direction')


def track_sky(root, track):
    """Sky of a track: `horz` mountain panorama, zenith/horizon colours, and the sky layers of Sky/<track>.txt.
    Layer 0 (st1a, sm1b, sky1) is a 16x16 dome map: zenith in the middle, horizon at the rim (canyon deep blue to
    white, monaco a dark night sky, coastal a sunset). Layer 1 (sc1a) is tiled cloud noise with alpha.
    `hzcl` is plain white on 12 of the 18 skies (industrial, canyon, coastal, forest, monaco ...): the colours were
    taken from it as they were until 2026-12-12, which made the sky, the clear colour and the distance fog white;
    then the dome map's middle / rim give them."""
    sky_dir = os.path.join(root, 'GameData', 'Track', 'Sky')
    f = _find(sky_dir, track + '.fsh') or _find(sky_dir, track.rstrip('0123456789') + '.fsh') \
        or _find(sky_dir, 'default.fsh')
    imgs = fsh_images(load(f))
    horz = np.asarray(imgs['horz'].convert('RGBA')) if 'horz' in imgs else None
    top, hor = (110, 150, 210, 255), (200, 215, 230, 255)
    white = True
    layers = dict(dome=None, cloud=None, csx=0, csy=0, wind=0, wdir=0, hzcl=None,
                  ring=(0.0, 0, 2, 2, -100.0, 250.0, [(0, 0)] * 16))
    if 'hzcl' in imgs:
        hz = np.asarray(imgs['hzcl'].convert('RGBA'))
        layers['hzcl'] = hz
        flat = hz.reshape(-1, 4)
        top, hor = tuple(flat[0]), tuple(flat[-1])
    # horizon ring of Sky/<track>.bin (SkyHorizon_Build 0x459d30, prsche-disasm nfs-formats sky.rs): 16 flat quads at
    # radius 400 from `base` up to `base + height`; `horz` is a grid of columns x rows tiles, per segment (tile,
    # mirrored); `hzcl` (16 x 2) tints the ring per segment from column `start`, row 0 the upper, row 1 the lower edge
    fb = _find(sky_dir, track + '.bin') or _find(sky_dir, track.rstrip('0123456789') + '.bin')
    if fb:
        b = open(fb, 'rb').read()
        if len(b) >= 0x3c and 1 <= struct.unpack_from('<I', b, 0)[0] <= 9:
            rot, start, cols, rows, base, height = struct.unpack_from('<fIIIff', b, 4)
            if cols and rows:
                layers['ring'] = (rot, start, cols, rows, base, height,
                                  [(b[0x1c + 2 * i], b[0x1d + 2 * i]) for i in range(16)])
        # clear colour (what the original shows behind the geometry; 0x459950/0x459a70, prsche-disasm weather.rs
        # SkyClear): record +0xce8 of the highest detail level: +4 = clear with the sky fog colour of the weather
        # keys (+0x1a5c: key 0 +0x10, ARGB), else region A RGB (0..255 floats; region B equals A except on alps)
        if len(b) >= 0x1a5c + 0x30:
            present, use_fog = struct.unpack_from('<II', b, 0xce8)
            if present:
                if use_fog:
                    c = struct.unpack_from('<I', b, 0x1a5c + 0x10)[0]
                    layers['clear'] = ((c >> 16) & 255, (c >> 8) & 255, c & 255, 255)
                else:
                    r, g, bb = struct.unpack_from('<3f', b, 0xce8 + 8)
                    layers['clear'] = tuple(int(min(max(v, 0), 255)) for v in (r, g, bb)) + (255,)
    white = True   # hzcl is the panorama tint, not the sky: the colours come from the dome map when there is one
    txt = f[:-4] + '.txt'
    if os.path.exists(txt):
        maps, sx, sy, ws, wd = _sky_layers(txt)
        maps = [m if m in imgs else None for m in maps + [None] * (3 - len(maps))]
        if maps[0]:
            dome = np.asarray(imgs[maps[0]].convert('RGBA')).copy()
            dome[..., 3] = 255
            layers['dome'] = dome
            if white:
                h, w = dome.shape[:2]
                yy, xx = np.mgrid[0:h, 0:w]
                r = np.hypot((xx + 0.5) / w - 0.5, (yy + 0.5) / h - 0.5)
                rgb = dome[..., :3].astype(float)
                top = tuple(rgb[r < 0.12].mean(0).astype(int)) + (255,)
                hor = tuple(rgb[(r > 0.38) & (r < 0.5)].mean(0).astype(int)) + (255,)
        if maps[1]:
            layers.update(cloud=np.asarray(imgs[maps[1]].convert('RGBA')), csx=int(sx[1]), csy=int(sy[1]),
                          wind=int(ws[1]), wdir=int(wd[1]))
    return horz, top, hor, layers


VEG_NAME = re.compile(r'TREE|SHRUB|BUSH(?!CLIF)|FOREST|OAK|PALM|PINE|FIR|VINE|HEDGE|PLANT|FOLIAGE')


def uv_scroll_speed(mt):
    """Scroll speed of a UVAnimate material (LayerUVAnimate::Apply 0x448cc0): the first layer of type 4..6 whose
    parameters have mode 0. Record: 0x20 header (+8: u16 textures, u16 layers), 0x2c per texture, 16-byte layer
    headers {type, offset, size, -}, then the parameter blob. The V coordinate scrolls by frac(t x speed x 0.0001),
    t in 128 Hz ticks (water, waterfalls, rivers, the industrial conveyor)."""
    if len(mt) < 12:
        return 0
    c = struct.unpack_from('<I', mt, 8)[0]
    ntex, nl = c & 0xFFFF, c >> 16
    h0 = 0x20 + ntex * 0x2C
    blob = h0 + nl * 16
    for i in range(nl):
        h = h0 + i * 16
        if h + 12 > len(mt):
            return 0
        ty, off, sz = struct.unpack_from('<3I', mt, h)
        if not 4 <= ty <= 6 or sz < 8 or blob + off + 8 > len(mt):
            continue
        if struct.unpack_from('<I', mt, blob + off)[0] == 0:
            return struct.unpack_from('<i', mt, blob + off + 4)[0]
    return 0


ANIM_FRAME_TIME = 0.1   # ambient article animations: not in the data; the CmAn intro moves of the same export use 0.1 s


def quat_rows(q):
    """Row-vector rotation of an 'An tq' quaternion (x, y, z, w): world = v @ quat_rows(q) + pos (as the `tr` matrix)."""
    x, y, z, w = (float(a) for a in q)
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], np.float32)
    return r.T


def article_anim(d, ents):
    """Frames (quaternion, position) of an animated track article ('An' level 'tq': 52-byte world poses; vans,
    church bell, rescue helicopter and blades, cranes, workers ...), None if it has none."""
    an = next(((cnt, t) for lv, c, lf, cnt, t in ents if c == b'An' and lv == 0x7174), None)
    if an is None or an[0] < 2:
        return None
    return np.array([struct.unpack_from('<7f', d, an[1] + k * 52) for k in range(an[0])], np.float32)


def anim_deltas(anim, mtr, g_first, ng, groups):
    """Per frame the motion from the placed vertices (row-vector placement mtr) to the frame's pose, in the .trk
    space (x mirrored): p' = A p + b, 12 floats (A row-major, b). The groups' bounding spheres grow to cover the path."""
    S = np.diag([-1.0, 1.0, 1.0])
    At = mtr[:3, :3].T.astype(np.float64)
    bt = mtr[3, :3].astype(np.float64)
    Ati = np.linalg.inv(At)
    out = []
    for f in anim:
        Ak = quat_rows(f[:4]).T.astype(np.float64)
        D = S @ Ak @ Ati @ S
        e = S @ f[4:7].astype(np.float64) - D @ (S @ bt)
        out.append((D, e))
    for g in range(g_first, g_first + ng):
        c = np.array(struct.unpack_from('<3f', groups[g], 0))
        r = struct.unpack_from('<f', groups[g], 12)[0]
        cs = np.array([D @ c + e for D, e in out])
        cm = cs.mean(axis=0)
        r2 = float(np.linalg.norm(cs - cm, axis=1).max()) + r
        fl = struct.unpack_from('<H', groups[g], 26)[0] | 0x100   # 0x100: animated (objects.c moves it)
        groups[g] = struct.pack('<4f', *cm, r2) + groups[g][16:26] + struct.pack('<H', fl) + groups[g][28:]
    return struct.pack('<IIIf', g_first, ng, len(out), ANIM_FRAME_TIME) + b''.join(
        struct.pack('<12f', *D.reshape(-1), *e) for D, e in out)


def build_track(root, track, out_path):
    d = load(os.path.join(root, 'GameData', 'Track', track + '.crp'))
    imgs = fsh_images(load(os.path.join(root, 'GameData', 'Track', track + '.fsh')))
    mat_tex, mat_shader, mat_scroll, path = {}, {}, {}, []
    for raw, ln, cnt, t in m.misc(d):
        if raw[2:4] == b'tm':
            k = raw[0] | raw[1] << 8
            mat_tex[k] = d[t + 0x28:t + 0x2C].decode('latin1')
            mat_shader[k] = d[t + 0x10:t + 0x20].split(b'\0')[0].decode('latin1')
            sp = uv_scroll_speed(d[t:t + ln])
            if sp:
                mat_scroll[k] = sp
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
    grp_pos = []
    nvert = 0
    anims = []
    st = dict(groups=0, tris=0, dropped=0, nocolour=0)
    animdefs = coll.load_animdefs(os.path.join(root, 'GameData', 'Track', 'animdefs.txt'))
    for name, ents in m.articles(d):
        is_road = name.startswith('RD')
        # library articles (Base word bit 0x8000: cones, arrows, vehicles ... placed by the scenario .scn
        # files) are templates in their own coordinates: group flag 0x10, FourCC (Base +0x44) in the pad word
        prop, dyn = 0, 0
        for lv, cid, lf, cnt, t in ents:
            if cid == b'Ba':
                if struct.unpack_from('<I', d, t)[0] & 0x8000:
                    prop = struct.unpack_from('<I', d, t + 0x44)[0] or 0xFFFFFFFF
                else:
                    # smackables (signs, cones, parked trucks) and boxes that smash: group flag 0x40, the runtime
                    # moves or hides them (matched to the .col objects by position)
                    ad = coll.anim_def(animdefs, struct.unpack_from('<I', d, t + 0x44)[0])
                    dyn = 0x40 if ad and (ad[1] == 3 or (ad[1] == 2 and ad[4] and not ad[3])) else 0
                break
        # placed articles (signs, crates, hydrants, alps OBJ0/1 ...) are modelled about their own origin and put in place by
        # their `tr` matrix (row vectors, translation in row 3), as the collision data does; library props stay
        # templates. Until 2026-12-11 the matrix was not applied: all of them stood at the world origin.
        mtr = None if prop else m.transform(d, ents, 0)
        if mtr is not None and np.allclose(mtr, np.eye(4, dtype=np.float32)):
            mtr = None
        anim = None if prop else article_anim(d, ents)
        if anim is not None and mtr is None:   # animated without `tr`: modelled about its origin, placed by frame 0
            mtr = np.eye(4, dtype=np.float32)
            mtr[:3, :3] = quat_rows(anim[0, :4])
            mtr[3, :3] = anim[0, 4:7]
        g_first = len(groups)
        for p in m.mesh(d, ents, 0):
            raw = p['pos'] if mtr is None else (p['pos'] @ mtr[:3, :3] + mtr[3, :3]).astype(np.float32)
            pos = raw * np.array([-1.0, 1.0, 1.0], np.float32)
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
            flags = 0x10 if prop else 1 if is_road else dyn
            if mat_tex.get(p['mat']) in blend_tex:
                flags |= 2
            if not prop and p['mat'] in mat_scroll:     # UV animation: flag 0x20, signed speed in the pad word
                flags |= 0x20
                prop = mat_scroll[p['mat']] & 0xFFFFFFFF
            groups.append(struct.pack('<4fIIhHI', *c, r, nvert, n, tex, flags, prop))
            grp_pos.append(pos)
            rec = np.zeros(n, VERT)
            rec['u'], rec['v'], rec['c'] = uv[:, 0], uv[:, 1], col
            rec['x'], rec['y'], rec['z'] = pos[:, 0], pos[:, 1], pos[:, 2]
            verts.append(rec.tobytes())
            nvert += n
            st['groups'] += 1
            st['tris'] += n // 3
            st['dropped'] += p['dropped']
        if anim is not None and len(groups) > g_first:
            anims.append(anim_deltas(anim, mtr, g_first, len(groups) - g_first, groups))
    # flag 0x200: back faces culled. Signs are a front and a back plate in one plane (autobahn 374 pairs) that
    # z-fight; culling every track group (2026-12-12) also removed faces the data winds the other way (gaps at
    # wall bases, industrial), so only groups holding such a back-to-back pair are culled.
    tri_keys = {}
    for gi, pos in enumerate(grp_pos):
        t = pos.reshape(-1, 3, 3)
        nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        q = np.round(t * 50).astype(np.int64)
        for k in range(len(t)):
            key = tuple(sorted(map(tuple, q[k])))
            tri_keys.setdefault(key, []).append((gi, nrm[k]))
    cull = set()
    for lst in tri_keys.values():
        if len(lst) < 2:
            continue
        for a in range(len(lst)):
            for b in range(a + 1, len(lst)):
                if float(np.dot(lst[a][1], lst[b][1])) < 0:
                    cull.add(lst[a][0])
                    cull.add(lst[b][0])
    for gi in cull:
        f = list(struct.unpack('<4fIIhHI', groups[gi]))
        f[7] |= 0x200
        groups[gi] = struct.pack('<4fIIhHI', *f)
    st['cull_groups'] = len(cull)
    texrecs = [tex_record(np.asarray(imgs[n].convert('RGBA')), TRACK_TEX_MAX, blended=n in blend_tex, mips=True)
               for n in tex_names]
    # flag 8: vegetation (only meaningful together with a cut-out: the collision skips it)
    texrecs = [r[:4] + struct.pack('<H', struct.unpack_from('<H', r, 4)[0] | (8 if n in veg_tex else 0)) + r[6:]
               for r, n in zip(texrecs, tex_names)]
    st['veg_tex'] = len(veg_tex)
    st['blend_tex'] = len(blend_tex)
    horz, top, hor, sky = track_sky(root, track)
    sky_tex = -1
    if horz is not None:
        sky_tex = len(texrecs)
        texrecs.append(tex_record(horz, 256))
    dome_tex = cloud_tex = 0           # header words 14/15: texture index + 1, 0 = none
    if sky['dome'] is not None:
        dome_tex = len(texrecs) + 1
        texrecs.append(tex_record(sky['dome'], 64))
    if sky['cloud'] is not None:
        cloud_tex = len(texrecs) + 1
        texrecs.append(tex_record(sky['cloud'], 64, blended=True))
    texblob = b''.join(texrecs)
    gblob, vblob = b''.join(groups), b''.join(verts)
    pblob = b''.join(struct.pack('<6f', *q) for q in main)
    off_tex = 256
    off_groups = off_tex + len(texblob)
    off_verts = off_groups + len(gblob)
    off_verts += -off_verts % 16
    off_path = off_verts + len(vblob)
    hdr = b'NF5T' + struct.pack('<10I', 2, len(texrecs), len(groups), nvert, len(main), off_tex, off_groups,
                                off_verts, off_path, sky_tex & 0xFFFFFFFF)
    hdr += struct.pack('<3I', rgba(top), rgba(hor), rgba(sky.get('clear') or hor))   # fog/clear: the original's clear colour
    # word 14: dome map | cloud layer << 16 (texture index + 1); word 15: cloud X/Y tiling, wind speed, direction / 2
    hdr += struct.pack('<HH4B', dome_tex, cloud_tex, min(sky['csx'], 255), min(sky['csy'], 255),
                       min(sky['wind'], 255), (sky['wdir'] // 2) & 255)
    # words 16..: horizon ring (rotation in turns, hzcl start column, tile columns, rows, base, height at radius 400,
    # 16 x (tile, mirrored)), then hzcl 16 x 2 colours (upper row, lower row; white when missing)
    rot, start, cols, rows, base, height, tiles = sky['ring']
    hdr += struct.pack('<fIIIff', rot, start, cols, rows, base, height)
    hdr += bytes(v for t in tiles for v in (t[0] & 255, 1 if t[1] else 0))
    hz = sky['hzcl']
    cols16 = [[255, 255, 255, 255]] * 32
    if hz is not None and hz.shape[0] >= 2:
        cols16 = [hz[r, min(c, hz.shape[1] - 1)] for r in (0, hz.shape[0] - 1) for c in range(16)]
    hdr += b''.join(struct.pack('<I', rgba(c)) for c in cols16)
    assert len(hdr) <= 256, len(hdr)
    hdr += bytes(256 - len(hdr))
    blob = bytearray(off_path + len(pblob))
    blob[:256] = hdr
    blob[off_tex:off_tex + len(texblob)] = texblob
    blob[off_groups:off_groups + len(gblob)] = gblob
    blob[off_verts:off_verts + len(vblob)] = vblob
    blob[off_path:] = pblob
    with open(out_path, 'wb') as f:
        f.write(blob)
    anm_path = out_path[:-4] + '.anm'
    if anims:   # 'NF5M', u32 count, per article: u32 first group, u32 groups, u32 frames, f32 frame time, frames x 12 f
        with open(anm_path, 'wb') as f:
            f.write(b'NF5M' + struct.pack('<I', len(anims)) + b''.join(anims))
    elif os.path.exists(anm_path):
        os.remove(anm_path)
    st.update(textures=len(texrecs), path=len(main), mb=round(len(blob) / 1e6, 2), anims=len(anims))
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
            # the rgb fields are often left 0 (901 section 2: black rgb, hsv white); hsv (0..255 each) is reliable
            try:
                import colorsys
                h, sat, v = (int(cp[s][f'color1.{k}']) / 255.0 for k in 'hsv')
                out.append(tuple(int(round(x * 255)) for x in colorsys.hsv_to_rgb(h, sat, v)) + (255,))
            except (KeyError, ValueError):
                pass
    return out[:8] or [(200, 30, 30, 255)]


def race_decal_font(root, out_path):
    """CarModel/RaceDecal.ffn -> cars/decal.fnt: 'NF5D', u16 line height, u16 pad, then per digit 0..9 <BBbbB3x>
    (w, h, x offset, y offset, advance) and w*h bytes of 4-bit levels (0 empty, 1..3 the shadow/outline colour,
    9+ the number colour)."""
    from fe_data import Font
    f = Font(_find(os.path.join(root, 'GameData', 'CarModel'), 'RaceDecal.ffn'))
    out = struct.pack('<4sHH', b'NF5D', f.line, 0)
    body = b''
    for c in '0123456789':
        w, h, gx, gy, adv, xo, yo = f.glyphs[ord(c)]
        out += struct.pack('<BBbbB3x', w, h, xo, yo, adv)
        body += f.alpha4[gy:gy + h, gx:gx + w].astype(np.uint8).tobytes()
    with open(out_path, 'wb') as fh:
        fh.write(out + body)


def stripe_packages(root, out_path):
    """cars/packages.bin: CarModel/packages.ini (loaded by 0x443760): per package 18 bytes = the colour (0..3 =
    colour 1..4) of bands 0..17 (keys band0..band17, default 0, bands 14/15 default 3). OwnedCar.PackageNum
    selects one (0 = package1 = no stripes); 0x443db0 fills the car's 18 band colours from it."""
    p = os.path.join(root, 'GameData', 'CarModel', 'packages.ini')
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    with open(p, encoding='latin1') as fh:
        cp.read_string(fh.read())
    n = int(cp['header'].get('count', 0))
    out = bytearray()
    for k in range(1, n + 1):
        sec = cp[f'package{k}'] if cp.has_section(f'package{k}') else {}
        out += bytes(int(sec.get(f'band{b}', 3 if b in (14, 15) else 0)) & 3 for b in range(18))
    with open(out_path, 'wb') as f:
        f.write(out)
    return n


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
    bandmaps = {}
    pages = cm.texture_pages(d, tpg, st, root, bands=bandmaps)
    page_size = {k: (a.shape[1], a.shape[0]) for k, a in pages.items()}
    stripe = tpg.has_section(f'style{style_idx + 1}') and tpg[f'style{style_idx + 1}'].get('stripe', '0') == '1'
    mats = cm.materials(d)
    env_slot = cm.env_slots(d)   # CarExtEnv / CarWindow: sphere-map reflection slot
    env_verts = []               # reflection pass vertices (LOD 1/2 = our LOD 0/1): s8 normal, pad, f32 xyz
    nenv = 0
    arts = cm.select_articles(d, st)
    # which pages are blended (windows, shadows); painted pages follow from the colour bands (below)
    blended_pages = set()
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
    # race number plates (slot 10 type 1): batch flag 0x4000, drawn only with a number, UVs moved into the 128 x 64
    # number texture made at run time (field at its top left); pad2 = field width | height << 16
    decal_rect = cm.race_decal(d, tpg, root)
    decal_names = set()
    if decal_rect:
        dec = [a for a in cm.decal_articles(d) if a[0] not in {n for n, _ in arts}]
        decal_names = {n for n, _ in dec}
        arts = arts + dec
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
    # gauge needles: Needle1* = speedometer (part 6), Needle2* = tachometer (part 7, the dial behind the steering
    # wheel in every car); modelled about their own origin and placed by a 'tr' translation = pivot. Batch: pivot,
    # pad2 = tilt of the dial face (axis (0, sin, cos)), short after the frame byte = rest angle in degrees
    # (atan2(y, x) of the tip in model space, the HUD's dial angle convention: direction -(cos a, sin a) on screen)
    needle_info = {}
    for name, ents in int_arts:
        if not name.startswith(('Needle1', 'Needle2')):
            continue
        have = m.lods(ents)
        L = 1 if 1 in have else (min(have) if have else None)
        tr = m.transform(d, ents, L) if L is not None else None
        ms = m.mesh(d, ents, L) if L is not None else []
        if tr is None or not ms:
            continue
        loc = np.concatenate([q['pos'] for q in ms]) * np.array([1, 1, -1])
        tip = loc[np.argmax(np.linalg.norm(loc[:, :2], axis=1))]
        tri = loc[:3]
        nrm = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        nrm = nrm / (np.linalg.norm(nrm) + 1e-9)
        if nrm[2] < 0:
            nrm = -nrm
        pv = np.asarray(tr)[3, :3] * np.array([1, 1, -1])
        needle_info[name] = (6 if name.startswith('Needle1') else 7, pv, float(np.arctan2(nrm[1], nrm[2])),
                             int(round(np.degrees(np.arctan2(tip[1], tip[0])))))
    page_ids = sorted(k for k in pages if k in used)
    page_index = {k: i for i, k in enumerate(page_ids)}
    # colour bands (the original recolours every tinted image, whatever the material: body, trim stripes, the
    # interior in colour 4); pages with only a few band pixels (antialiased cut-out rims) stay unpainted. All painted
    # pages share one palette, so a single paint CLUT per car instance colours all of them.
    paint_pages = set()
    prepped = {}
    for k in page_ids:
        arr = pages[k]
        gm = None
        bm = bandmaps.get(k)
        # blended pages (WheelShadow's Shadow.fsh, glass) keep their alpha as transparency: reading it as colour
        # bands made the soft wheel-arch shadow an opaque black / paint-coloured half disc over the wheels
        if bm is not None and k not in blended_pages and (bm != 255).sum() >= max(200, bm.size // 100):
            gm = BAND_GROUP[bm]
            arr = arr.copy()
            arr[..., 3] = np.where(gm != 255, 255, arr[..., 3])     # painted pixels come out opaque (0x444130)
            paint_pages.add(k)
        prepped[k] = _prep(arr, CAR_TEX_MAX if k in paint_pages else 128, gm,
                           force_opaque=k not in blended_pages and k not in cutout_pages, cutout=k in cutout_pages)
    paint_ids = [k for k in page_ids if k in paint_pages and _painted(prepped[k][1]).any()]
    shared = _palette([prepped[k] for k in paint_ids], NPAINT_BANDS) if paint_ids else None
    recs = []
    for k in page_ids:
        a, pm = prepped[k]
        if k in paint_ids:
            rec = bytearray(_encode(a, pm, shared, NPAINT_BANDS, k in blended_pages))
            if stripe:                     # .tpg style stripe=1: band 6 takes colour 2 (0x437b00, 0x443db0)
                struct.pack_into('<I', rec, 12, struct.unpack_from('<I', rec, 12)[0] | 1 << 16)
            recs.append(bytes(rec))
        else:
            recs.append(_encode(a, np.zeros(a.shape[:2], bool), _palette([(a, np.zeros(a.shape[:2], bool))], 0), 0,
                                k in blended_pages))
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
            rest = 0
            if L == 'int' and p['part'].startswith('Steer'):
                part, pivot = 5, steer_pivot          # part 5: steering wheel
                extra = struct.unpack('<I', struct.pack('<f', steer_tilt))[0]
            if L == 'int' and p['part'] in needle_info:
                part, pivot, tilt, rest = needle_info[p['part']]
                extra = struct.unpack('<I', struct.pack('<f', tilt))[0]
            env = 0
            if L in CAR_LODS[:2] and p['mat'] in env_slot and part == 0:
                # reflection pass (R3DSpecularTextureLayer 0x445520): own vertex stream with normals, the batch's
                # `extra` = its first vertex; flag 2048, slot in bits 12..13
                if p.get('n') is not None:
                    en = vn.astype(np.float64)
                else:
                    en = np.repeat(nrm, 3, axis=0)
                    out_ = np.sign(((pos - [0, 0.6, 0]) * en).sum(1, keepdims=True))
                    en = en * np.where(out_ == 0, 1, out_)
                en = en / np.maximum(np.linalg.norm(en, axis=1, keepdims=True), 1e-9)
                ev = np.zeros(n, np.dtype([('n', 'i1', 3), ('pad', 'u1'), ('p', '<f4', 3)]))
                ev['n'] = np.clip(np.round(en * 127), -127, 127)
                ev['p'] = pos
                env_verts.append(ev.tobytes())
                extra = nenv
                nenv += n
                env = 2048 | env_slot[p['mat']] << 12
            if p['part'] in decal_names:
                pw, ph = page_size.get(page, (256, 256))
                uv[:, 0] = (uv[:, 0] * pw - decal_rect[0]) / 128.0
                uv[:, 1] = (uv[:, 1] * ph - decal_rect[1]) / 64.0
                rec['u'], rec['v'] = uv[:, 0], uv[:, 1]
                verts[-1] = rec.tobytes()
                env, extra = 0x4000, decal_rect[2] | decal_rect[3] << 16
            flags = env | (2 if page in blended_pages else 0) | (4 if page in paint_ids else 0) |                     (8 if shader.startswith('CarWheel') and page in cutout_pages else 0) |                 (32 if shader.startswith('CarWindow') or 'Glass' in p['part'] else 0) | roof_flags.get(p['part'], 0) |                 (256 if L == 'int' and (p['part'].startswith(('DriverBody', 'LODDriver', 'Head')) or 'Arm' in p['part'] or
                                        p['part'].startswith('Legs')) else 0) |                 (512 if L == 'int' and 'Hand' in p['part'] else 0)
            if env == 0x4000:
                flags = 0x4000
            batches.append(struct.pack('<IIhHBBh3fI', nvert, n, page_index.get(page, -1), flags, part, p.get('frame', 0),
                                       rest, *pivot, extra))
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
    eblob = b''.join(env_verts)
    off_env = off_dmg + len(dblob)
    off_env += -off_env % 16
    blob = bytearray(off_env + (16 + len(eblob) if eblob else 0))
    if eblob:   # reflection vertices: 'ENV0', u32 count, 8 bytes pad, 16-byte vertices
        blob[off_env:off_env + 16] = struct.pack('<4sI8x', b'ENV0', nenv)
        blob[off_env + 16:] = eblob
    blob[:112] = hdr
    blob[off_pages:off_pages + len(texblob)] = texblob
    blob[off_batches:off_batches + len(bblob)] = bblob
    blob[off_verts:off_dmg] = vblob
    blob[off_dmg:off_dmg + len(dblob)] = dblob
    with open(out_path, 'wb') as f:
        f.write(blob)
    ng = write_glares(d, st, out_path[:-4] + '.glr')
    return dict(style=st['name'], tris=tris, pages=len(recs), kb=len(blob) // 1024, glares=ng)


def write_glares(d, st, path):
    """<car>.glr: 'NF5G', u32 count, records <3f3f2fIIBBBB> (position, facing normal in the .car space = z negated,
    size |A|, stretch |B|, ARGB colours of the CARG / second pass, kind, light group, 1 = directional, pad)."""
    gl = cm.glares(d, st)
    out = struct.pack('<4sI', b'NF5G', len(gl))
    for g in gl:
        p, n = g['pos'] * [1, 1, -1], g['normal'] * [1, 1, -1]
        out += struct.pack('<3f3f2fIIBBBB', *p, *n, g['size'], g['stretch'], g['col0'], g['col1'], g['kind'], g['group'],
                           1 if g['kind'] in cm.GLARE_DIRECTIONAL else 0, 0)
    with open(path, 'wb') as f:
        f.write(out)
    return len(gl)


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


def build_smash_pieces(root, track, out_path):
    """Pieces of a smashing crate (animdefs BBOX: PIECE sections with QuatGroup=BX01..BX15): library articles
    (Base bit 0x8000, template groups with the same FourCC in the .trk) with an 'An' entry of level 'tq' = 31
    52-byte frames (quaternion x, y, z, w, position, scale, ...) relative to the crate's origin (bottom centre; the
    first frame is the assembled crate). The frame time is not in the data: it is fitted to gravity from the
    pieces' fall (about 0.026 s). -> tracks/<t>.smp: 'NF5Q', u32 pieces, u32 frames, f32 frame time, then per piece
    u32 FourCC and frames x 7 floats (quaternion, position) in the original space. Returns the piece count."""
    d = load(os.path.join(root, 'GameData', 'Track', track + '.crp'))
    txt = open(os.path.join(root, 'GameData', 'Track', 'animdefs.txt'), 'r', encoding='latin1').read()
    txt = re.sub(r'//[^\n]*', '', txt)
    sec = re.search(r'tag\s*=\s*BBOX\s*;(.*?)SECTION\s*:\s*ANIM', txt, re.S | re.I)
    want = {struct.unpack('<I', g.upper().encode('latin1')[:4].ljust(4, b'\0'))[0]
            for g in re.findall(r'QuatGroup\s*=\s*(\w+)', sec.group(1) if sec else '')}
    pieces = []
    for name, ents in m.articles(d):
        base = next((t for lv, c, lf, cnt, t in ents if c == b'Ba'), None)
        an = next(((cnt, t) for lv, c, lf, cnt, t in ents if c == b'An' and lv == 0x7174), None)
        if base is None or an is None or not struct.unpack_from('<I', d, base)[0] & 0x8000:
            continue
        tag = struct.unpack_from('<I', d, base + 0x44)[0]
        if tag not in want:
            continue
        fr = np.array([struct.unpack_from('<7f', d, an[1] + k * 52) for k in range(an[0])], np.float32)
        pieces.append((tag, fr))
    if not pieces:
        if os.path.exists(out_path):
            os.remove(out_path)
        return 0
    nf = min(len(f) for _, f in pieces)
    d2 = np.median(np.concatenate([np.diff(f[:nf, 5], 2)[:nf - 6] for _, f in pieces]))
    dt = float(np.sqrt(-d2 / 9.81)) if d2 < 0 else 1.0 / 30
    with open(out_path, 'wb') as fh:
        fh.write(b'NF5Q' + struct.pack('<IIf', len(pieces), nf, dt))
        for tag, f in pieces:
            fh.write(struct.pack('<I', tag) + f[:nf].astype('<f4').tobytes())
    return len(pieces)


def build_intro_cams(root, track, out_path):
    """Race intro camera moves (AnimCam, camera id 14; CRP misc 'CmAn', loader 0x471850): per track camera00..04,
    each a name[8], 6 floats, f frame time (0.1), u32 frame count (121), then 52-byte frames: quaternion (x, y, z,
    w), position, 6 more floats. The poses are relative to the player's car: the camera looks along its local -y,
    local +z is up. -> tracks/<t>.cam: 'NF5A', u32 count, per move u32 frames, f frame time, then per frame eye,
    forward, up (9 floats) in the .car model space (z negated: front +z)."""
    d = load(os.path.join(root, 'GameData', 'Track', track + '.crp'))
    moves = []
    for raw, ln, cnt, t in m.misc(d):
        if raw != b'nAmC' or ln < 0x2c:
            continue
        dt = struct.unpack_from('<f', d, t + 0x24)[0]
        n = struct.unpack_from('<I', d, t + 0x28)[0]
        n = min(n, (ln - 0x2c) // 52)
        fr = []
        for k in range(n):
            f = struct.unpack_from('<7f', d, t + 0x2c + 52 * k)
            x, y, z, w = f[:4]
            col1 = (2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w))
            col2 = (2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y))
            fr.append((f[4], f[5], -f[6], -col1[0], -col1[1], col1[2], col2[0], col2[1], -col2[2]))
        moves.append((dt, fr))
    out = struct.pack('<4sI', b'NF5A', len(moves))
    for dt, fr in moves:
        out += struct.pack('<If', len(fr), dt) + b''.join(struct.pack('<9f', *q) for q in fr)
    with open(out_path, 'wb') as fh:
        fh.write(out)
    return len(moves)


def build_collision(root, track, animdefs, out_path):
    """tracks/<name>.col: the original support polygons and barrier edges (tools/collision_data.py)."""
    d = load(os.path.join(root, 'GameData', 'Track', track + '.crp'))
    polys, st = coll.track_support(d, animdefs)
    edges = coll.track_edges(load_raw(os.path.join(root, 'GameData', 'Track', track + '.edg')))
    sim = ai_data.sim_chunks(d)
    nodes = [ai_data.Node(sim[0][i:i + ai_data.NODE_SIZE]).pos for i in range(0, len(sim[0]), ai_data.NODE_SIZE)] if sim else []
    fence = coll.fence_open_boundary(polys, edges, nodes)
    objs = coll.track_objects(d, animdefs)
    smack = coll.track_smackables(d, animdefs)
    n = coll.write_track_col(out_path, polys, edges + fence, objs, smack)
    ai = ai_data.write_track_ai(root, track, d, out_path[:-4] + '.ai')
    ai_data.write_track_ai(root, track, d, out_path[:-4] + '_b.ai', reverse=True)
    return dict(support=n, edges=len(edges), fence=len(fence), skipped_special=st['special'], objects=len(objs),
                smack=len(smack), ai=ai)


def load_raw(path):
    with open(path, 'rb') as fh:
        return fh.read()


# ------------------------------------------------------------ engine sounds --
TRAFFIC_BANK = 'sd8c'
TRAFFIC_SPL = '944coupe25'   # traffic has no bank in the original; sd8c is the 944's, so its mix parameters
SND_VERSION = 3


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


def car_sim_variant(car):
    """converted car file name (body styles <model>_s<k> included) -> its representative .sim variant"""
    return SIM_FILES.get(re.sub(r'_s[0-9]+$', '', car), '')


def car_sound_bank(root, car, table):
    return table.get(car_sim_variant(car).lower(), TRAFFIC_BANK)


def patch_base_rate(t):
    """Playback rate of a bank patch at pitch 1.0 (0x1000): the engine plays every patch at note 60, so the rate
    is detuned by (60 - root note) semitones + fine tune (PT 0x07, default 60; PT 0x10 signed cents), as
    0x590420 does: (note - root) * 100 + fine cents."""
    root_note = t.get(0x07, 60)
    fine = t.get(0x10, 0)
    if fine > 127:
        fine -= 256
    return ea.rate(t) * 2.0 ** (((60 - root_note) * 100 + fine) / 1200.0)


def patch_gain(t):
    """Patch volume PT 0x0e (default 127; 0x599100 stores it at patch +0x14, 0x5905a5 scales the voice by it /127).
    PT 0x06 and 0x13 are not volumes."""
    return t.get(0x0e, 127) / 127.0


def build_sound(root, bank, out_path):
    """Engine sound bank -> .snd, laid out as EngineAudio_Load 0x4acc10 builds its 32 voices.

    Format (little endian): 'NF5S', u32 version 3, u32 sample count, u32 lite size; i32 extra[8] = sample index
    (-1 none) of: gear shift (slot 2), horn (3), engine start for view modes 0/1/2+ (slots 6..8), engine stop
    (9..11, left empty: the port has no engine-off state);
    32 voices (.ect 0..7 = exterior off-load, .elt 8..15 = exterior load, .cct 16..23, .clt 24..31 = cockpit),
    524 bytes each: i32 sample index (-1 unused), u16 first bin, u16 end bin (the curve's active part: from the
    first nonzero entry up to the next zero), u8 bank slot, 3 pad, u8 volume[512] (0..127 per rpm bin, zero
    outside the active part);
    then per sample u32 data offset, u32 length, u32 loop start, u32 loop end (0/0 = one-shot),
    f32 rate at pitch 1.0 (detune applied), f32 patch gain; then int16 data.
    Data order: exterior voice samples, gear shift, then cockpit-only samples, horn, start sounds. The first
    'lite size' bytes of the file hold everything an opponent needs (exterior voices + shift): the runtime loads
    only that for cars other than the player."""
    v = ea.viv_files(load_raw(_find(os.path.join(root, 'GameData', 'Sounds'), bank + '.viv')))
    bnk = v[bank + '.bnk']
    ents = ea.bank_entries(bnk)
    layers = []   # per voice: (slot, a, b, curve) or None
    for ext in ('ect', 'elt', 'cct', 'clt'):
        t = v.get(bank + '.' + ext)
        for k in range(8):
            s = t[0x20 + k] if t else 255
            if s >= 0x80 or s not in ents:
                layers.append(None)
                continue
            at = 0x128 + 4 * k
            curve = bytes(t[at + struct.unpack_from('<I', t, at)[0]:][:512])
            curve += bytes(512 - len(curve))
            a = next((i for i, x in enumerate(curve) if x), 512)
            b = next((i for i in range(a, 512) if not curve[i]), 512)
            layers.append((s, a, b, bytes(a) + curve[a:b] + bytes(512 - b)))
    recs, blobs, pos = [], [], 0
    seen = {}   # (PT data offset, looped) -> record index: slots sharing one sample share the data
    index = {}  # (slot, looped) -> record index

    def add(slot, looped):
        nonlocal pos
        if (slot, looped) in index:
            return index[(slot, looped)]
        t = ents.get(slot)
        if t is None:
            return -1
        key = (t.get(0x88), looped)
        if key in seen:
            index[(slot, looped)] = seen[key]
            return seen[key]
        pcm = ea.decode(bnk, t)
        ls, le = t.get(0x86, 0), t.get(0x87, 0)
        if not looped or le <= ls:
            ls, le = 0, 0
        elif le >= len(pcm) - 1:
            le = len(pcm) - 2
        recs.append([pos, len(pcm), ls, le, patch_base_rate(t), patch_gain(t)])
        blobs.append(pcm.astype('<i2').tobytes())
        pos += len(pcm) * 2
        seen[key] = index[(slot, looped)] = len(recs) - 1
        return len(recs) - 1

    for ly in layers[:16]:
        if ly:
            add(ly[0], True)
    extra = [add(2, False)] + [-1] * 7
    lite_data = pos
    for ly in layers[16:]:
        if ly:
            add(ly[0], True)
    extra[1] = add(3, True)
    extra[2:5] = [add(6, False), add(7, False), add(8, False)]
    voices = [struct.pack('<ihhB3x', -1, 512, 512, 255) + bytes(512) if ly is None else
              struct.pack('<ihhB3x', index[(ly[0], True)], ly[1], ly[2], ly[0]) + ly[3] for ly in layers]
    base = 16 + 32 + len(b''.join(voices)) + 24 * len(recs)
    hdr = b'NF5S' + struct.pack('<3I', SND_VERSION, len(recs), base + lite_data) + struct.pack('<8i', *extra)
    rb = b''.join(struct.pack('<4I2f', r[0] + base, *r[1:]) for r in recs)
    with open(out_path, 'wb') as fh:
        fh.write(hdr + b''.join(voices) + rb + b''.join(blobs))
    return dict(samples=len(recs), kb=(base + pos) // 1024, lite_kb=(base + lite_data) // 1024)


def copy_spl(root, out_dir):
    """Per-variant engine mix parameters GameData/Sounds/<sim variant>.spl (13 x i32, EngineAudio_Load 0x4acc10
    copies them over its defaults) -> sound/spl/<variant lower case>.spl"""
    sdir = os.path.join(root, 'GameData', 'Sounds')
    os.makedirs(os.path.join(out_dir, 'spl'), exist_ok=True)
    n = 0
    for f in os.listdir(sdir):
        if f.lower().endswith('.spl'):
            d = load_raw(os.path.join(sdir, f))
            if len(d) == 52:
                with open(os.path.join(out_dir, 'spl', f.lower()), 'wb') as fh:
                    fh.write(d)
                n += 1
    return n

SFX_EVENTS = ('skid', 'scrape', 'impact', 'squeal', 'rumble', 'oneshot', 'thunder')
# fixed slot lists (index = position): squeal 0x28..0x2f picked by surface patch and tyre type (Sfx_PlayEvent
# 0x4a93c0), surface rumble 0x11 + surface class (CarSound_Update 0x4aa050); missing slots stay as empty records
# contact sounds 0x30..0x7f (index = slot - 0x30), picked as the original's 0x4a8e60 (orig.c orig_contact_slot)
SFX_FIXED = {'squeal': list(range(0x28, 0x30)), 'rumble': list(range(0x11, 0x21)), 'oneshot': list(range(0x30, 0x80))}
SFX_DEFAULT = (
    '# effect  slot[,slot...] of GameData/Sounds/SND_coll.bnk. skid/scrape as the original Sfx_PlayEvent 0x4a93c0',
    '# on the road (surface 1, patch 5): standard tyres 0x2a, body scrape 0x28 (slot 8 was a siren). Contact',
    '# sounds use the original selection (event oneshot); impact is unused. Edit and run convert.py again.',
    'skid 42',
    'scrape 40',
    'impact',
)


def build_speech(root, out_dir):
    """Announcer clips of GameData/Speech/zzzxeng.viv -> sound/speech.snd: 'NF5V', u32 count, then per clip
    name[32] (lower case, without .bnk), u32 data offset, u32 samples, u32 rate; then int16 PCM (mono). The phrase
    classes (oneshots.txt: #Phrase_kCountdown ... with the clip names in order) -> sound/speech.txt."""
    vf = _find(os.path.join(root, 'GameData', 'Speech'), 'zzzxeng.viv')
    if not vf:
        return None
    files = dict(ea.viv_files(load_raw(vf)))
    clips, blobs, pos = [], [], 0
    for name in sorted(files):
        if not name.lower().endswith('.bnk'):
            continue
        d = files[name]
        ents = ea.bank_entries(d)
        if not ents:
            continue
        t = ents[min(ents)]
        pcm = ea.decode(d, t).astype(np.float32) * (t.get(0x06, 100) / 100.0)
        pcm = np.clip(pcm, -32768, 32767).astype('<i2')
        clips.append((name[:-4].lower().encode('latin1')[:31], pos, len(pcm), ea.rate(t)))
        blobs.append(pcm.tobytes())
        pos += len(pcm) * 2
    base = 8 + 44 * len(clips)
    out = struct.pack('<4sI', b'NF5V', len(clips))
    out += b''.join(struct.pack('<32s3I', n, o + base, k, r) for n, o, k, r in clips) + b''.join(blobs)
    with open(os.path.join(out_dir, 'speech.snd'), 'wb') as fh:
        fh.write(out)
    txt = files.get('oneshots.txt', b'').decode('latin1').lower().replace('"', '').replace(chr(13), '')
    with open(os.path.join(out_dir, 'speech.txt'), 'w') as fh:
        fh.write(txt)
    return dict(clips=len(clips), kb=len(out) // 1024)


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
    d0 = load_raw(os.path.join(root, 'GameData', 'Sounds', 'SND_coll.bnk'))
    ents = ea.bank_entries(d0)
    # thunder: track.viv thunder_991..999.bnk (ids 0x3df + rand % 9, 0x4a8340), one sample each
    tv = ea.viv_files(open(os.path.join(root, 'GameData', 'Sounds', 'track.viv'), 'rb').read())
    thunder = [(tv['thunder_%d.bnk' % i], ea.bank_entries(tv['thunder_%d.bnk' % i])[0]) for i in range(991, 1000)]
    events, recs, blobs, pos = [], [], [], 0
    for ev in SFX_EVENTS:
        if ev == 'thunder':
            src = thunder
        else:
            slots = SFX_FIXED[ev] if ev in SFX_FIXED else [k for k in want.get(ev, []) if k in ents]
            src = [(d0, ents[k]) if k in ents else None for k in slots]
        events.append(struct.pack('<2I', len(recs), len(src)))
        for it in src:
            if it is None:
                recs.append([pos, 0, 0, 0, 0])   # empty record (slot missing in the bank)
                continue
            d, t = it
            pcm = ea.decode(d, t)
            # patch volume PT 0x0e /127 (0x5905a5; squeal 0x2a 115, scrape/impacts 127), the same scale as the engine
            # samples' (build_sound), so the mix keeps the original's balance
            gain = patch_gain(t)
            pcm = np.clip(pcm.astype(np.float32) * gain, -32768, 32767).astype(np.int16)
            ls, le = t.get(0x86, 0), t.get(0x87, 0)
            one = ev in ('impact', 'oneshot', 'thunder')
            if one or le <= ls + 64 or le >= len(pcm):
                ls, le = (0, 0) if one else (0, len(pcm) - 1)
            # rate at pitch 1.0 (detune applied) | pitch range (PT tag 0x0a, semitones of the voice controller, Voice_UpdatePitch 0x589f40) << 24
            recs.append([pos, len(pcm), ls, le, int(round(patch_base_rate(t))) | (min(t.get(0x0a, 0), 255) << 24)])
            blobs.append(pcm.astype('<i2').tobytes())
            pos += len(pcm) * 2
    base = 16 + 8 * len(events) + 20 * len(recs)
    out = b'NF5X' + struct.pack('<3I', 1, len(events), len(recs)) + b''.join(events)
    out += b''.join(struct.pack('<5I', r[0] + base, *r[1:]) for r in recs) + b''.join(blobs)
    with open(os.path.join(out_dir, 'sfx.snd'), 'wb') as fh:
        fh.write(out)
    return dict(samples=len(recs), kb=len(out) // 1024)


# ------------------------------------------------------------ main -----------
FX_SHAPES = ('SHAD', 'SKDP', 'CARG', 'SPIK', 'GLNT')   # order = index at run time (main.c FX_*)
FX_PARTICLES = ('rain', 'snow')   # Render/particle.fsh, appended after FX_SHAPES (TFX_RAIN, TFX_SNOW)
FX_ENV = ('SPC1', 'SPC2', 'SPC3', 'FE  ')   # CarModel/carcmn.fsh car reflection sphere maps (TFX_SPC1..3);
# 'FE  ' = the front end's (showroom interior; FEDU = SPC1) -> TFX_FE


def build_weather(root, track, out_path):
    """Weather keys of the sky config Sky/<track>.bin (version 9; SkyManager_Ctor 0x45d800, prsche-disasm
    nfs-formats weather.rs) -> tracks/<t>.wx ('NF5W', u32 count, then per key: i32 track node, f32 world fog
    (density = value^3), u32 world fog colour ARGB, f32 rain, f32 snow, f32 lightning). Returns the key count,
    0 when the track has no version-9 sky config."""
    sky = os.path.join(root, 'GameData', 'Track', 'Sky')
    names = {f.lower(): f for f in os.listdir(sky)}
    f = names.get(track.lower() + '.bin')
    if f is None:
        return 0
    d = open(os.path.join(sky, f), 'rb').read()
    if len(d) < 0x1a5c + 0x30 or struct.unpack_from('<I', d, 0)[0] != 9:
        return 0
    keys = []
    for i in range(400):
        o = 0x1a5c + i * 0x30
        node = struct.unpack_from('<i', d, o)[0]
        if node < 0:
            break
        wf, = struct.unpack_from('<f', d, o + 8)
        wc, = struct.unpack_from('<I', d, o + 0x14)
        rain, light, snow = struct.unpack_from('<fff', d, o + 0x18)
        keys.append(struct.pack('<ifIfff', node, wf, wc, rain, snow, light))
    with open(out_path, 'wb') as fo:
        fo.write(struct.pack('<4sI', b'NF5W', len(keys)) + b''.join(keys))
    return len(keys)


def build_fx(root, out_path):
    """Race effect textures of Render/common.fsh -> fx/common.tex ('NF5P', u32 count, 16-aligned records):
    SHAD = car shadow (R3DCar_DrawShadow 0x43b820), SKDP = skid marks."""
    imgs = fsh_images(load(os.path.join(root, 'GameData', 'Render', 'common.fsh')))
    recs = [tex_record(np.asarray(imgs[n].convert('RGBA')), 64, blended=True) for n in FX_SHAPES]
    pimgs = fsh_images(load(os.path.join(root, 'GameData', 'Render', 'particle.fsh')))
    for n in FX_PARTICLES:
        a = np.asarray(pimgs[n].convert('RGBA')).copy()
        if n == 'rain':   # the drop is a 1-texel streak at the texture's left/right edge: at 480x272 it vanishes,
            col = np.maximum(a[:, 0], a[:, -1])   # so the streak goes to the middle, 4 texels wide (PSP readability)
            a[:] = 0
            for x in range(6, 10):
                a[:, x] = col
        recs.append(tex_record(a, 64, blended=True))
    eimgs = fsh_images(load(os.path.join(root, 'GameData', 'CarModel', 'carcmn.fsh')))
    for n in FX_ENV:
        recs.append(tex_record(np.asarray(eimgs[n].convert('RGBA')), 64, blended=True))
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, 'wb') as f:
        f.write(struct.pack('<4sI', b'NF5P', len(recs)) + b'\0' * 8 + b''.join(recs))
    return len(recs)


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
    print('fx', build_fx(root, os.path.join(out, 'fx', 'common.tex')), flush=True)
    # films (EA MAD, played as they are by movie.c): intro, chronicle, era films
    mdir = os.path.join(root, 'FEData', 'Movies')
    if os.path.isdir(mdir):
        os.makedirs(os.path.join(out, 'movies'), exist_ok=True)
        nm = 0
        for f in sorted(os.listdir(mdir)):
            if f.lower().endswith('.mad'):
                dst = os.path.join(out, 'movies', f)
                if not os.path.exists(dst) or os.path.getsize(dst) != os.path.getsize(os.path.join(mdir, f)):
                    shutil.copyfile(os.path.join(mdir, f), dst)
                nm += 1
        print('movies', nm, flush=True)
    animdefs = coll.load_animdefs(os.path.join(tdir, 'animdefs.txt'))
    for t in tracks:
        if not coll_only:
            print('track', t, build_track(root, t, os.path.join(out, 'tracks', t + '.trk')), flush=True)
        print('  collision', build_collision(root, t, animdefs, os.path.join(out, 'tracks', t + '.col')), flush=True)
        print('  intro cameras', build_intro_cams(root, t, os.path.join(out, 'tracks', t + '.cam')), flush=True)
        print('  smash pieces', build_smash_pieces(root, t, os.path.join(out, 'tracks', t + '.smp')), flush=True)
        print('  weather keys', build_weather(root, t, os.path.join(out, 'tracks', t + '.wx')), flush=True)
        cop = os.path.join(tdir, 'Cops', t + '.cop')   # police start points (count, then 5 x i32: 1, node, 0, dir, 1)
        if os.path.exists(cop):
            shutil.copyfile(cop, os.path.join(out, 'tracks', t + '.cop'))
        # Factory Driver scenarios (<track>_st<n>.scn, text): read at run time by mission.c,
        for f in os.listdir(tdir):
            # and the replay TV cameras (<track>_cameras.scn): replay.c
            if (f.lower().startswith(t.lower() + '_st') or f.lower() == t.lower() + '_cameras.scn') and f.lower().endswith('.scn'):
                shutil.copyfile(os.path.join(tdir, f), os.path.join(out, 'tracks', f.lower()))
    print('driver cameras', driver_cams(root, os.path.join(out, 'cars', 'drivercam.txt')), flush=True)
    print('stripe packages', stripe_packages(root, os.path.join(out, 'cars', 'packages.bin')), flush=True)
    race_decal_font(root, os.path.join(out, 'cars', 'decal.fnt'))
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
    # engine sounds: one .snd per bank that any catalogue variant uses (the runtime picks the variant's bank,
    # nfs5.car +0x179, and its .spl); data/sound/cars.txt maps every converted car file to a bank and .spl for
    # races without a catalogue record (benchmarks, traffic)
    sdir = os.path.join(out, 'sound')
    os.makedirs(sdir, exist_ok=True)
    banks = sim_sound_banks(root)
    print('spl', copy_spl(root, sdir), flush=True)
    allcars = sorted(f[:-4] for f in os.listdir(os.path.join(out, 'cars')) if f.endswith('.car'))
    with open(os.path.join(sdir, 'cars.txt'), 'w') as fh:
        for c in allcars:
            sim = car_sim_variant(c).lower()
            fh.write('%s %s %s%s' % (c, car_sound_bank(root, c, banks), sim if sim in banks else TRAFFIC_SPL, chr(10)))
    for b in sorted(set(banks.values()) | {TRAFFIC_BANK}):
        dst = os.path.join(sdir, b + '.snd')
        if os.path.exists(dst) and load_raw(dst)[4:8] == struct.pack('<I', SND_VERSION) and not cars:
            continue
        print('sound', b, build_sound(root, b, dst), flush=True)
    print('sfx', build_sfx(root, os.path.join(out, 'sound')), flush=True)
    print('speech', build_speech(root, os.path.join(out, 'sound')), flush=True)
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
