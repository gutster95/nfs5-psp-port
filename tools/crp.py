"""CRP article parser (per 'Arti' entry = one part). Ids are returned un-reversed (b'vt', b'pr', ...)."""
import struct


def articles(d):
    """Yield (name, entries) per article; entries = list of (level, id, lenflags, count, target)."""
    narts = struct.unpack_from('<I', d, 4)[0] & 0x7FFFFFF
    for a in range(narts):
        ap = 16 + a * 16
        if d[ap:ap + 4] != b'itrA':
            break
        n, off = struct.unpack_from('<II', d, ap + 8)
        ents, name = [], ''
        for k in range(n):
            e = ap + off * 16 + k * 16
            lv = struct.unpack_from('<H', d, e)[0]
            cid = d[e + 2:e + 4][::-1]
            lf, cnt, rel = struct.unpack_from('<III', d, e + 4)
            t = e + rel
            if cid == b'Na' or d[e:e + 4] == b'emaN':
                name = d[t:t + (lf >> 8)].split(b'\0')[0].decode('latin1')
                cid = b'Na'
            elif d[e:e + 4] == b'esaB':
                cid = b'Ba'
            ents.append((lv, cid, lf, cnt, t))
        yield name, ents
