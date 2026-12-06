"""Build the data for the PSP render prototype from the user's own game files.

Usage: python -I build_proto_data.py <NFS5 dir> <out dir> [track] [car]
Defaults: track=alps, car=993. Output: track.bin, car.bin (little endian).

track.bin
  header: 'NF5T', u32 version=1, u32 ntex, u32 ngroups, u32 nverts,
          u32 npath, u32 off_tex, u32 off_groups, u32 off_verts, u32 off_path
  textures (16-byte aligned each): u16 w, u16 h, u32 flags, u32 pad[2],
          u32 palette[256] (RGBA bytes), u8 pixels[w*h] (swizzled, 16x8 blocks)
  groups: f32 cx,cy,cz,r; u32 first_vert; u32 nverts; i16 tex; u16 flags; u32 pad
          flags: 1 = road
  verts: f32 u,v; u32 color(RGBA bytes); f32 x,y,z           (24 bytes)
  path: f32 x,y,z, fx,fy,fz (centre line slices, forward vector)
car.bin
  header: 'NF5C', u32 version=1, u32 nlod, then per LOD: u32 lod, u32 first, u32 count
  verts: u32 color; f32 x,y,z (16 bytes)  -- no texture in the prototype
"""
import os
import struct
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from refpack import load  # noqa: E402
from track_geometry import iter_parts  # noqa: E402

MAX_TEX = 128


# ---------------------------------------------------------------- FSH -------
def fsh_images(data):
    """name -> PIL RGBA image (top mip level); a repeated name keeps the last image."""
    return {name: img for name, img in fsh_shapes(data) if img is not None}


def fsh_shapes(data):
    """[(name, PIL RGBA image or None)] in directory order (top mip level)."""
    out = []
    n = struct.unpack_from("<I", data, 8)[0]
    for i in range(n):
        name, off = struct.unpack_from("<4sI", data, 16 + i * 8)
        t = data[off]
        nxt = int.from_bytes(data[off + 1:off + 4], "little")
        w, h = struct.unpack_from("<HH", data, off + 4)
        px = off + 16
        img = None
        if t == 0x7D:
            img = Image.frombytes("RGBA", (w, h), data[px:px + w * h * 4], "raw", "BGRA")
        elif t == 0x7F:   # 24-bit BGR (front end room models)
            img = Image.frombytes("RGB", (w, h), data[px:px + w * h * 3], "raw", "BGR").convert("RGBA")
        elif t in (0x7E, 0x78, 0x6D):
            a = np.frombuffer(data, "<u2", w * h, px).astype(np.uint32)
            if t == 0x7E:
                r, g, b = (a >> 10) & 31, (a >> 5) & 31, a & 31
                al = np.where(a & 0x8000, 255, 0)
                rgb = [c * 255 // 31 for c in (r, g, b)]
            elif t == 0x78:
                r, g, b = (a >> 11) & 31, (a >> 5) & 63, a & 31
                rgb = [r * 255 // 31, g * 255 // 63, b * 255 // 31]
                al = np.full_like(a, 255)
            else:
                rgb = [((a >> s) & 15) * 17 for s in (8, 4, 0)]
                al = ((a >> 12) & 15) * 17
            arr = np.stack(rgb + [al], axis=1).astype(np.uint8).reshape(h, w, 4)
            img = Image.fromarray(arr, "RGBA")
        elif t == 0x7B and nxt:
            idx = np.frombuffer(data, np.uint8, w * h, px)
            p = off + nxt
            pt = data[p]
            pw = struct.unpack_from("<H", data, p + 4)[0]
            if pt == 0x2A:
                pal = np.frombuffer(data, np.uint8, pw * 4, p + 16).reshape(pw, 4)[:, [2, 1, 0, 3]]
            elif pt == 0x24:
                pal3 = np.frombuffer(data, np.uint8, pw * 3, p + 16).reshape(pw, 3)[:, [2, 1, 0]]
                pal = np.concatenate([pal3, np.full((pw, 1), 255, np.uint8)], axis=1)
            elif pt in (0x2D, 0x29):
                a = np.frombuffer(data, "<u2", pw, p + 16).astype(np.uint32)
                if pt == 0x2D:
                    cols = [((a >> s) & 31) * 255 // 31 for s in (10, 5, 0)]
                    al = np.where(a & 0x8000, 255, 0)
                else:
                    cols = [((a >> 11) & 31) * 255 // 31, ((a >> 5) & 63) * 255 // 63, (a & 31) * 255 // 31]
                    al = np.full_like(a, 255)
                pal = np.stack(cols + [al], axis=1).astype(np.uint8)
            else:
                out.append((name.decode("latin1"), None))
                continue
            pal = np.concatenate([pal, np.zeros((max(0, 256 - len(pal)), 4), np.uint8)])
            img = Image.fromarray(pal[idx].reshape(h, w, 4), "RGBA")
        out.append((name.decode("latin1"), img))
    return out


def swizzle(pix, w, h):
    """PSP texture swizzle for 8-bit textures: 16-byte x 8-row blocks."""
    a = pix.reshape(h // 8, 8, w // 16, 16)
    return a.transpose(0, 2, 1, 3).reshape(-1).tobytes()


def tex_record(img):
    w, h = img.size
    while w > MAX_TEX or h > MAX_TEX:
        w, h = max(16, w // 2), max(8, h // 2)
    w, h = max(16, w), max(8, h)
    # PSP needs power-of-two sizes
    w = 1 << (w - 1).bit_length()
    h = 1 << (h - 1).bit_length()
    img = img.resize((w, h), Image.LANCZOS)
    q = img.quantize(256, method=Image.Quantize.FASTOCTREE)
    pal = np.zeros((256, 4), np.uint8)
    p = np.frombuffer(bytes(q.getpalette("RGBA")), np.uint8).reshape(-1, 4)
    pal[:len(p)] = p[:256]
    pix = np.asarray(q, np.uint8)
    has_alpha = int((pal[:len(p), 3] < 128).any())
    rec = struct.pack("<HHIII", w, h, has_alpha, 0, 0) + pal.tobytes() + swizzle(pix, w, h)
    return rec + b"\0" * (-len(rec) % 16)


# ---------------------------------------------------------------- track -----
def misc_entries(data):
    p = 16
    while data[p:p + 4] == b"itrA":
        p += 16
    nmisc = struct.unpack_from("<I", data, 8)[0]
    for i in range(nmisc):
        e = p + i * 16
        lf, cnt, rel = struct.unpack_from("<III", data, e + 4)
        yield data[e:e + 4], lf >> 8, cnt, e + rel


def build_track(root, track, out_dir):
    data = load(os.path.join(root, "GameData", "Track", track + ".crp"))
    imgs = fsh_images(load(os.path.join(root, "GameData", "Track", track + ".fsh")))
    # materials: raw id '<n>\0tm' -> texture name at +0x28
    mat_tex = {}
    path = []
    for raw, ln, cnt, tgt in misc_entries(data):
        if raw[2:4] == b"tm":
            mat_tex[raw[0] | (raw[1] << 8)] = data[tgt + 0x28:tgt + 0x2C].decode("latin1")
        elif raw == b"DmiS":
            for i in range(cnt):
                pos = struct.unpack_from("<3f", data, tgt + i * 80 + 4)
                fwd = struct.unpack_from("<3f", data, tgt + i * 80 + 28)
                path.append((-pos[0], pos[1], pos[2], -fwd[0], fwd[1], fwd[2]))
    # keep the main line: stop at the first jump > 50 m
    main = [path[0]]
    for q in path[1:]:
        if np.linalg.norm(np.subtract(q[:3], main[-1][:3])) > 50:
            break
        main.append(q)
    tex_names = sorted({n for n in mat_tex.values() if n in imgs})
    tex_index = {n: i for i, n in enumerate(tex_names)}
    groups, verts = [], []
    nvert = 0
    stats = {"groups": 0, "tris": 0, "untextured": 0, "df_missing": 0}
    for part in iter_parts(data):
        name, vtx, uvs, df = "", None, None, None
        for lv, cid, lf, cnt, tgt in part:
            if cid == b"Na":
                name = data[tgt:tgt + (lf >> 8)].split(b"\0")[0].decode("latin1")
            elif cid == b"vt" and (lv & 0xFF) == 0 and vtx is None:
                vtx = np.frombuffer(data, "<f4", cnt * 4, tgt).reshape(cnt, 4)[:, :3]
            elif cid == b"uv" and uvs is None:
                uvs = np.frombuffer(data, "<f4", cnt * 2, tgt).reshape(cnt, 2)
            elif cid == b"df" and df is None:
                df = np.frombuffer(data, np.uint8, cnt * 4, tgt).reshape(cnt, 4)
        if vtx is None:
            continue
        prs = [e for e in part if e[1] == b"pr"]
        tot_all = sum(e[3] for e in prs)
        tot0 = sum(e[3] for e in prs if e[0] >> 12 == 0)
        df_mode = None
        if df is not None:
            df_mode = "all" if len(df) == tot_all else "lod0" if len(df) == tot0 else None
        run = 0
        is_road = name.startswith("RD")
        for lv, cid, lf, cnt, tgt in prs:
            lod0 = lv >> 12 == 0
            base = run
            if df_mode == "all" or (df_mode == "lod0" and lod0):
                run += cnt
            if not lod0:
                continue
            blen = lf >> 8
            mat = struct.unpack_from("<I", data, tgt + 4)[0] & 0xFFFF
            vi = np.frombuffer(data, np.uint8, cnt, tgt + blen - 2 * cnt)
            ui = np.frombuffer(data, np.uint8, cnt, tgt + blen - cnt)
            n3 = (cnt // 3) * 3
            vi, ui = vi[:n3], ui[:n3]
            ok = (vi < len(vtx)).reshape(-1, 3).all(axis=1)
            if uvs is not None:
                ok &= (ui < len(uvs)).reshape(-1, 3).all(axis=1)
            sel = np.repeat(ok, 3)
            if not sel.any():
                continue
            pos = vtx[vi[sel]] * np.array([-1.0, 1.0, 1.0], np.float32)  # left- -> right-handed
            uv = uvs[ui[sel]] if uvs is not None else np.zeros((sel.sum(), 2), np.float32)
            if df_mode and base + n3 <= len(df):
                col = df[base:base + n3][sel][:, [2, 1, 0, 3]]  # BGRA -> RGBA
            else:
                col = np.full((sel.sum(), 4), 255, np.uint8)
                stats["df_missing"] += 1
            tname = mat_tex.get(mat)
            tex = tex_index.get(tname, -1)
            if tex < 0:
                stats["untextured"] += 1
            c = pos.mean(axis=0)
            r = float(np.linalg.norm(pos - c, axis=1).max())
            groups.append(struct.pack("<4fIIhHI", *c, r, nvert, len(pos), tex, 1 if is_road else 0, 0))
            rec = np.zeros(len(pos), dtype=[("u", "<f4"), ("v", "<f4"), ("c", "u1", 4),
                                            ("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
            rec["u"], rec["v"], rec["c"] = uv[:, 0], uv[:, 1], col
            rec["x"], rec["y"], rec["z"] = pos[:, 0], pos[:, 1], pos[:, 2]
            verts.append(rec.tobytes())
            nvert += len(pos)
            stats["groups"] += 1
            stats["tris"] += len(pos) // 3
    texblob = b"".join(tex_record(imgs[n]) for n in tex_names)
    gblob = b"".join(groups)
    vblob = b"".join(verts)
    pblob = b"".join(struct.pack("<6f", *p) for p in main)
    hdr_len = 40
    off_tex = hdr_len + (-hdr_len % 16)
    off_groups = off_tex + len(texblob)
    off_verts = off_groups + len(gblob)
    off_verts += -off_verts % 16
    off_path = off_verts + len(vblob)
    hdr = b"NF5T" + struct.pack("<9I", 1, len(tex_names), len(groups), nvert, len(main),
                                off_tex, off_groups, off_verts, off_path)
    blob = bytearray(off_path + len(pblob))
    blob[:len(hdr)] = hdr
    blob[off_tex:off_tex + len(texblob)] = texblob
    blob[off_groups:off_groups + len(gblob)] = gblob
    blob[off_verts:off_verts + len(vblob)] = vblob
    blob[off_path:] = pblob
    with open(os.path.join(out_dir, "track.bin"), "wb") as f:
        f.write(blob)
    stats.update(textures=len(tex_names), path=len(main), bytes=len(blob),
                 tex_bytes=len(texblob), vert_bytes=len(vblob))
    return stats


# ---------------------------------------------------------------- car -------
def build_car(root, car, out_dir, lods=(1, 2, 3, 4)):
    from car_part import car_lod_tris
    data = load(os.path.join(root, "GameData", "CarModel", car + ".crp"))
    light = np.array([0.4, 0.8, 0.3])
    light /= np.linalg.norm(light)
    dt = [("c", "u1", 4), ("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    out, table, per_lod = [], [], {}
    first = 0
    for L in lods:
        tr, counts = car_lod_tris(data, L)
        if not len(tr):
            continue
        tr = tr.copy()
        # mirror x (left-handed -> right-handed) and turn 180 deg about y
        # (front -z -> +z): together only z flips
        tr[..., 2] = -tr[..., 2]
        n = np.cross(tr[:, 1] - tr[:, 0], tr[:, 2] - tr[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
        shade = 0.35 + 0.65 * np.abs(n @ light)
        col = np.stack([shade * 210, shade * 25, shade * 25, np.full_like(shade, 255)], axis=1)
        col = np.repeat(col.astype(np.uint8), 3, axis=0)
        pos = tr.reshape(-1, 3)
        rec = np.zeros(len(pos), dtype=dt)
        rec["c"], rec["x"], rec["y"], rec["z"] = col, pos[:, 0], pos[:, 1], pos[:, 2]
        out.append(rec.tobytes())
        table.append((L, first, len(pos)))
        first += len(pos)
        per_lod[L] = len(tr)
    hdr = b"NF5C" + struct.pack("<II", 1, len(table)) + b"".join(struct.pack("<III", *t) for t in table)
    hdr += bytes(-len(hdr) % 16)
    with open(os.path.join(out_dir, "car.bin"), "wb") as f:
        f.write(hdr + b"".join(out))
    return {"exterior_tris_per_lod": per_lod}


def main():
    root, out_dir = sys.argv[1], sys.argv[2]
    track = sys.argv[3] if len(sys.argv) > 3 else "alps"
    car = sys.argv[4] if len(sys.argv) > 4 else "993"
    os.makedirs(out_dir, exist_ok=True)
    print("track", build_track(root, track, out_dir))
    print("car", build_car(root, car, out_dir))


if __name__ == "__main__":
    main()
