"""Front end 3D rooms (FEData/Models) -> data/fe/room/<room>.car (NF5C v3, the race car format, one LOD).

The original front end draws a 3D room behind the layouts whose header names a room (room=ID_GARAGE,
ID_DEALER, ID_FACTORY, ID_TRACK, ID_VICTORY) and the selected car in its centre. The rooms are car-format CRPs
with a .tpg (Porsche.exe room classes 0x4e76c0 base, 0x4e89f0 dealer -> dealer2a/b/c, 0x4e9880 factory,
0x4e9b30 garage, 0x4ea390 track -> track + trackwall, 0x4eb1c0 victory). Every article is drawn (level flag
0x11/0x10); pages with bpp=4444 in the .tpg are the translucent light casts, spot lights and glass.

Room parameters (constructor values; debug names from 0x4e7960): camera X/Y/Z = translation of the world in
front of the camera, i.e. the camera stands at (-X, -Y, -Z) and looks along +z at the room centre; V_A field of
view (degrees, vertical); Spin = seconds per turn of the view about the car (garage, factory, victory: the class
0x4e9ed0 turns the view, 0x4e9ff0); here a negative Spin turns the car on its platform instead (dealer) and 0 is a
fixed view (track room: the wall of flip panels with the selected track's pictures); AR/AG/AB ambient and SR/SG/SB sun
colour (0..255); SDir sun direction. They are written to data/fe/room/rooms.txt.

Usage: python -I tools/room_data.py NFS5 proto/data
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np

import car_model as cm
import nfs5model as m
from convert import VERT, _encode, _palette, _prep
from refpack import load

# room id -> (CRP files, camera xyz, xrot, fov, spin s, ambient rgb, sun rgb, sun dir)
ROOMS = {
    'garage': (['garage'], (0, -1.1, 4.8), 0.0, 37.5, 30, (55, 65, 55), (120, 120, 120), (-0.14, -0.98, 0.114)),
    'dealer': (['dealer2a'], (0, -1.1, 4.8), 0.0, 37.5, -30, (110, 110, 110), (110, 110, 110), (0, -0.99, 0.15)),
    'factory': (['factory'], (0, -1.1, 4.8), 0.0, 37.5, 30, (110, 120, 110), (50, 50, 50), (0, -0.99, 0.1)),
    'track': (['track', 'trackwall'], (0, -2.15, 6.2), -0.04, 25.0, 0, (55, 65, 76), (115, 115, 115),
              (-0.29, -1.5, 0.29)),   # fixed view of the flip-panel wall (hand-tuned; see CLAUDE.md, track room)
    'victory': (['victory'], (0, -1.1, 5.2), 0.0, 32.0, 30, (75, 75, 75), (110, 110, 110), (0, -0.98, 0.2)),
}
TEX_MAX = 256


def build_room(root, name, files, sun, sundir, amb, out_path):
    batches, verts, recs = [], [], []
    nvert = 0
    radius = 0.0
    tris = 0
    L = np.array(sundir, np.float32)
    L = -L / np.linalg.norm(L)
    for f in files:
        base = os.path.join(root, 'FEData', 'Models', f)
        d = load(base + '.crp')
        tpg = cm.read_tpg(base + '.tpg')
        st = cm.styles(tpg)[0]
        pages = cm.texture_pages(d, tpg, st, None)
        mats = cm.materials(d)
        blended = set()
        for p in range(1, int(tpg['header'].get('numtpages', 0)) + 1):
            sec = f'tpage{p}.details'
            if tpg.has_section(sec) and tpg[sec].get('bpp', '') == '4444':
                blended.add(p - 1)
        page_ids = sorted(pages)
        first = len(recs)
        page_index = {k: first + i for i, k in enumerate(page_ids)}
        for k in page_ids:
            a, pm = _prep(pages[k], TEX_MAX, None, force_opaque=k not in blended)
            recs.append(_encode(a, pm, _palette([(a, pm)], 0), 0, k in blended))
        for art, ents in m.articles(d):
            lv = m.lods(ents)
            if not lv or art.startswith('Glare'):
                continue
            tr = m.transform(d, ents, lv[0])
            meshes = m.mesh(d, ents, lv[0])
            pmats = sorted({p['mat'] for p in meshes})
            for p in meshes:
                pos = p['pos']
                if tr is not None:
                    pos = pos @ tr[:3, :3] + tr[3, :3]
                pos = pos.copy()
                pos[:, 2] = -pos[:, 2]          # same handedness change as the cars (front -z -> +z)
                n = len(pos)
                order = np.arange(n).reshape(-1, 3)[:, [0, 2, 1]].reshape(-1)
                pos, uv = pos[order], p['uv'][order]
                page, shader = mats.get(p['mat'], (-1, ''))
                tri = pos.reshape(-1, 3, 3)
                nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
                Lz = L * np.array([1, 1, -1], np.float32)
                ndl = np.repeat(np.abs(nrm @ Lz), 3)
                # the room textures carry their own lighting: ambient + sun only modulate them gently
                lum = np.repeat(np.clip(0.70 + 0.30 * ndl[:, None], 0, 1), 3, axis=1)
                bl = page in blended
                col = np.concatenate([(lum * 255 if not bl else np.full((n, 3), 255.0)), np.full((n, 1), 255.0)], 1)
                rec = np.zeros(n, VERT)
                rec['u'], rec['v'], rec['c'] = uv[:, 0], uv[:, 1], col.clip(0, 255).astype(np.uint8)
                rec['x'], rec['y'], rec['z'] = pos[:, 0], pos[:, 1], pos[:, 2]
                verts.append(rec.tobytes())
                flags = 2 if bl else 0
                part, piv = 0, (0.0, 0.0, 0.0)   # part 1..3 track room slat faces, 4 track room wall, 5 fan
                if f == 'trackwall':
                    # the track room (0x4ea9b0): the wall is drawn on four sides (part 4); a panel is a triangular
                    # slat (part = face 1..3, pivot = its tr translation) turning a third about x to the next picture
                    part = 4
                    if art.startswith('Panel'):
                        flags |= 16      # flip panel: shows the selected track's pictures (trackpic_<track>.tex)
                        part = 1 + pmats.index(p['mat'])
                        if tr is not None:
                            piv = (float(tr[3, 0]), float(tr[3, 1]), -float(tr[3, 2]))
                spin = 0.0
                if f == 'garage' and art in ('Fan01', 'Fan02'):
                    # garage fans (0x4e9c40): objects 1 / 2 turn by time / 128 and time x 0.0052083 per tick of
                    # the 128 Hz timer, in turns: 1 and 2/3 turns per second, about their own axis (z)
                    part, spin = 5, (1.0 if art == 'Fan01' else 2.0 / 3.0)
                    if tr is not None:
                        piv = (float(tr[3, 0]), float(tr[3, 1]), -float(tr[3, 2]))
                if name == 'victory' and page == 5:
                    flags |= 32          # DoorLit on image.fsh (persistent page): the era film (0x4fec40), UVs 192x144 of 256
                batches.append(struct.pack('<IIhHB3x3ff', nvert, n, page_index.get(page, -1), flags, part, *piv, spin))
                nvert += n
                tris += n // 3
                radius = max(radius, float(np.linalg.norm(pos, axis=1).max()))
    # opaque batches first, then the translucent ones (drawn in order by the runtime)
    order = sorted(range(len(batches)), key=lambda i: struct.unpack_from('<H', batches[i], 10)[0] & 2)
    batches = [batches[i] for i in order]
    texblob, bblob, vblob = b''.join(recs), b''.join(batches), b''.join(verts)
    off_pages = 112
    off_batches = off_pages + len(texblob)
    off_verts = off_batches + len(bblob)
    off_verts += -off_verts % 16
    off_dmg = off_verts + len(vblob)
    nb = len(batches)
    hdr = b'NF5C' + struct.pack('<7I', 3, len(recs), nb, nvert, off_pages, off_batches, off_verts)
    hdr += struct.pack('<4I', 0, 0, 0, 0) + struct.pack('<4I', nb, nb, nb, nb)
    hdr += struct.pack('<I', 0) + bytes(32) + struct.pack('<f', radius) + struct.pack('<I', off_dmg)
    hdr += bytes(112 - len(hdr))
    blob = bytearray(off_dmg + nvert * 4)
    blob[:112] = hdr
    blob[off_pages:off_pages + len(texblob)] = texblob
    blob[off_batches:off_batches + len(bblob)] = bblob
    blob[off_verts:off_dmg] = vblob
    with open(out_path, 'wb') as fo:
        fo.write(blob)
    return tris, len(recs), len(blob) // 1024


def track_pictures(root, od):
    """FEData/TrackArt/<track>Sp.fsh (5 pictures 256x192) -> trackpic_<name>.tex: n x 8-bit texture records
    (256x256, picture at the top: the track room's flip panels sample v 0..0.75). <name> = the file name without
    'Sp' in lower case; the runtime matches it against the start of the nfs5.trk track name."""
    from build_proto_data import fsh_shapes
    ta = os.path.join(root, 'FEData', 'TrackArt')
    names = []
    for fn in sorted(os.listdir(ta)):
        low = fn.lower()
        if not low.endswith('sp.fsh'):
            continue
        imgs = [i for n, i in fsh_shapes(load(os.path.join(ta, fn))) if i is not None and i.size == (256, 192)]
        if not imgs:
            continue
        recs = []
        for im in imgs:
            a = np.zeros((256, 256, 4), np.uint8)
            a[:192] = np.asarray(im.convert('RGBA'))
            a[..., 3] = 255
            recs.append(_encode(a, np.zeros((256, 256), bool), _palette([(a, np.zeros((256, 256), bool))], 0), 0, False))
        nm = low[:-6]
        with open(os.path.join(od, f'trackpic_{nm}.tex'), 'wb') as f:
            f.write(struct.pack('<4sI', b'NF5P', len(recs)) + b''.join(recs))
        names.append(f'{nm}({len(recs)})')
    print('track pictures:', ' '.join(names))


def main():
    root, out = sys.argv[1], sys.argv[2]
    od = os.path.join(out, 'fe', 'room')
    os.makedirs(od, exist_ok=True)
    lines = ['# room  cam_x cam_y cam_z  xrot  fov  spin  amb_r g b  sun_r g b  sundir_x y z']
    for name, (files, cam, xrot, fov, spin, amb, sun, sdir) in ROOMS.items():
        tris, pages, kb = build_room(root, name, files, sun, sdir, amb, os.path.join(od, name + '.car'))
        print(f'{name}: {tris} triangles, {pages} pages, {kb} KB')
        lines.append(' '.join(str(v) for v in (name, *cam, xrot, fov, spin, *amb, *sun, *sdir)))
    # the dealer is a row of showroom segments (0x4e8c70): dealer2a at the first car, dealer2c at the last, dealer2b
    # between, one per car at XOff/ZOff steps; the row slides when the car changes -> dealer_b.car, dealer_c.car
    for k, f in (('b', 'dealer2b'), ('c', 'dealer2c')):
        _, cam, xrot, fov, spin, amb, sun, sdir = ROOMS['dealer']
        tris, pages, kb = build_room(root, 'dealer_' + k, [f], sun, sdir, amb, os.path.join(od, f'dealer_{k}.car'))
        print(f'dealer_{k}: {tris} triangles, {pages} pages, {kb} KB')
    with open(os.path.join(od, 'rooms.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    track_pictures(root, od)


if __name__ == '__main__':
    main()
