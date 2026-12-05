"""AI data of the original game for the PSP engine (tracks/<name>.ai).

Ported from the prsche-disasm recovery of Porsche.exe (MIT, iteration 012 `race/original_ai`):
  - the track node graph `[0x628bc0]` (TrackNodes_Build 0x480140): SimD nodes, SimT sections, sections split
    at side roads, junctions with branch weights (.jnc), per-node junction tables and per-junction near lists;
  - the racing line `racer/work/<track>0.lsp` (one (x, z) per node);
  - the start and finish nodes from `<track>_fstart.scn` (triggers of type 2 / 1);
  - per AI model (AICarData/<model>.ais, Ais_Load 0x49ca30): corner speeds scaled by the track corner factor,
    the look factor for carSpecs +0x140 and the per-track node-range tables (ai_corner.py).

Floating point: the original computes on the x87 at 53-bit precision and stores f32; this port does the same
(Python float, f32() where the original stores).

File format (little endian):
  'NF5A', u32 version 1, u32 nnodes, nsections, njunctions, nmodels, start node (i32), finish node (i32),
  lap_nodes, lap_end, u32 flags (1 = start scene present, 2 = backward direction), 5 reserved (64 bytes)
  nodes:     pos[3] up[3] fwd[3] lat[3] f32, u32 flags, i32 lanes[2], f32 half_width[2], f32 lane_width[2]
  near_j:    u8 per node, end_j: u8 per node, padded to 4
  sections:  2 x (i32 node, i32 section, f32 weight, i32 end), i32 junction_start, i32 junction_end
  junctions: u32 nends, 8 x (i16 section, i16 end) slots (-1 = none), f32 centre[3], f32 progress,
             u32 nnear, then nnear x (i32 node, f32 d2)
  line:      nnodes x f32 (x, z)
  models:    char name[12], f32 look_factor, f32 width_ref, 10 x (i32 first, i32 last), 10 f32 factors,
             0x130 bytes processed .ais
"""
import os
import struct

import ai_corner

NODE_SIZE = 0x50
BRANCH_RADIUS2 = 256.0
NEAR_RADIUS2 = 90.0 * 90.0
NEAR_RADIUS2_SMALL = 18.0 * 18.0
NO_J = 0xff
MAX_ENDS = 8
AIS_SIZE = 0x130


def f32(v):
    return struct.unpack('<f', struct.pack('<f', v))[0]


def sim_chunks(crp):
    """SimD node bytes and SimT section lengths (TrackNodes_LoadSim 0x480080)."""
    def entry(tag):
        cc = tag[::-1]
        i = 0
        while i + 16 <= len(crp):
            if crp[i:i + 4] == cc:
                flags, count, off = struct.unpack_from('<III', crp, i + 4)
                if flags & 2:
                    off += i
                return count, off
            i += 4
        return None
    e = entry(b'SimD')
    if not e:
        return None
    n, off = e
    nodes = crp[off:off + n * NODE_SIZE]
    t = entry(b'SimT')
    secs = list(struct.unpack_from('<%di' % t[0], crp, t[1])) if t else []
    return nodes, secs


class Node:
    __slots__ = ('field_00', 'pos', 'up', 'fwd', 'lat', 'flags', 'lanes', 'half_width', 'lane_width')

    def __init__(self, b):
        f = struct.unpack_from('<i3f3f3f3fI2i2f2f', b, 0)
        self.field_00 = f[0]
        self.pos, self.up, self.fwd, self.lat = list(f[1:4]), list(f[4:7]), list(f[7:10]), list(f[10:13])
        self.flags = f[13]
        self.lanes = list(f[14:16])
        self.half_width = list(f[16:18])
        self.lane_width = list(f[18:20])


class Graph:
    def __init__(self, node_bytes, section_lengths, jnc=None):
        self.nodes = [Node(node_bytes[i:i + NODE_SIZE]) for i in range(0, len(node_bytes) - NODE_SIZE + 1, NODE_SIZE)]
        n = len(self.nodes)
        self.near_j = [NO_J] * n
        self.end_j = [NO_J] * n
        # section: [[node, section, weight, end] x2, jstart, jend]
        self.sections = []
        self.junctions = []   # dict(ends=[(s, e)], slots=[8], dist=0, progress=0, centre)
        self.near = []
        self.lap_nodes = 0
        self.lap_end = 0

        def section(first, last):
            return [[first, -1, 0.0, 0], [last, -1, 0.0, 1], None, None]
        if len(section_lengths) < 2:
            self.sections.append(section(0, n - 1))
        else:
            start = 0
            for ln in section_lengths:
                last = ln - 1 + start
                self.sections.append(section(start, last))
                start = last - start + 1 + start
        self.split_sections()
        self.build_junctions()
        self.link_sections()
        self.build_near_lists()
        self.lap_distances()
        for s in range(len(self.sections)):
            _, end, ln, first = self.progress_terms(self.sections[s][1][0])
            if end >= 0.999:
                self.lap_end = ln - 1 + first
        if jnc is not None:
            self.load_junction_weights(jnc)

    def pos(self, node):
        return self.nodes[node].pos

    def split_sections(self):   # 0x480900
        count = len(self.sections)
        best_node = 0
        for a in range(count):
            for e in range(2):
                p = self.pos(self.sections[a][e][0])
                b = 0
                while b < len(self.sections):
                    if b != a:
                        first, last = self.sections[b][0][0], self.sections[b][1][0]
                        best = 1e9
                        for k in range(first, last):
                            q = self.pos(k)
                            dz = p[2] - q[2]
                            dx = p[0] - q[0]
                            d = dx * dx + dz * dz
                            if d < best:
                                best = f32(d)
                                best_node = k
                        if (best < BRANCH_RADIUS2 and best_node - self.sections[b][0][0] > 5
                                and self.sections[b][1][0] - best_node > 5):
                            copy = [list(self.sections[b][0]), list(self.sections[b][1]), None, None]
                            self.sections[b][1][0] = best_node
                            copy[0][0] = best_node + 1
                            self.sections.append(copy)
                    b += 1
        for i, s in enumerate(self.sections):
            s[0][1] = i
            s[1][1] = i

    def junction_of_end(self, r):
        for i, j in enumerate(self.junctions):
            if r in j['ends']:
                return i
        return None

    def end(self, r):
        return self.sections[r[0]][r[1]]

    def build_junctions(self):   # 0x480b40
        slots = [None] * MAX_ENDS
        for a in range(len(self.sections)):
            for e in range(2):
                if self.junction_of_end((a, e)) is not None:
                    continue
                ends = [(a, e)]
                p = self.pos(self.end((a, e))[0])
                for b in range(len(self.sections)):
                    for f in range(2):
                        q = self.pos(self.end((b, f))[0])
                        dz = p[2] - q[2]
                        dx = p[0] - q[0]
                        if dz * dz + dx * dx < BRANCH_RADIUS2:
                            if self.junction_of_end((b, f)) is not None:
                                continue
                            if (b != a or f != e) and len(ends) < MAX_ENDS:
                                ends.append((b, f))
                s = [0.0, 0.0, 0.0]
                for r in ends:
                    q = self.pos(self.end(r)[0])
                    for k in range(3):
                        s[k] += q[k]
                cnt = float(len(ends))
                centre = [f32(v / cnt) for v in s]
                at_end = sum(1 for r in ends if self.end(r)[3] == 1)
                for (si, f) in ends:
                    m = at_end if self.sections[si][f][3] == 1 else len(ends) - at_end
                    self.sections[si][f][2] = f32(1.0 / m)
                for k, r in enumerate(ends):
                    slots[k] = r
                self.junctions.append(dict(ends=ends, slots=list(slots), dist=0, progress=0.0, centre=centre))

    def junction_at_node(self, node):
        for i, j in enumerate(self.junctions):
            if any(self.end(r)[0] == node for r in j['ends']):
                return i
        return None

    def link_sections(self):
        for s in self.sections:
            s[2] = self.junction_at_node(s[0][0])
            s[3] = self.junction_at_node(s[1][0])
        for ji, j in enumerate(self.junctions):
            for r in j['ends']:
                self.end_j[self.end(r)[0]] = ji

    def build_near_lists(self):
        for ji, j in enumerate(self.junctions):
            c = j['centre']
            r2 = NEAR_RADIUS2_SMALL if len(j['ends']) < 3 else NEAR_RADIUS2
            lst = []
            for r in j['ends']:
                sec = self.sections[self.end(r)[1]]
                for node in range(sec[0][0], sec[1][0] + 1):
                    p = self.pos(node)
                    dz = c[2] - p[2]
                    dx = c[0] - p[0]
                    d = f32(dz * dz + dx * dx)
                    if d < r2:
                        lst.append((node, d))
                        cur = self.near_j[node]
                        if cur == NO_J:
                            self.near_j[node] = ji
                        else:
                            o = self.junctions[cur]['centre']
                            dz = o[2] - p[2]
                            dx = o[0] - p[0]
                            if d < dz * dz + dx * dx:
                                self.near_j[node] = ji
            # stable insertion sort by distance (0x482290 order on the shipped tracks)
            lst.sort(key=lambda e: e[1])
            self.near.append(lst)

    def lap_distances(self):   # 0x481910 / 0x4819e0
        mx = [0]
        if self.junctions:
            self.walk(0, mx)
        self.lap_nodes = mx[0]
        if len(self.junctions) == 1:
            self.lap_nodes = len(self.nodes)
        for j in self.junctions:
            j['progress'] = 0.0 if mx[0] == 0 else f32(float(f32(j['dist'])) / f32(float(mx[0])))

    def walk(self, j, mx):
        for k in range(MAX_ENDS):
            if k >= len(self.junctions[j]['ends']):
                continue
            r = self.junctions[j]['ends'][k]
            if self.end(r)[3] != 0:
                continue
            node = self.end(r)[0]
            sec = self.section_of(node)
            if sec is None:
                continue
            last = self.sections[sec][1][0]
            j2 = self.junction_at_node(last)
            if j2 is None or j2 == j:
                continue
            d = self.junctions[j]['dist'] + (last - node) + 1
            if self.junctions[j2]['dist'] < d:
                if mx[0] < d:
                    mx[0] = d
                if j2 != 0:
                    self.junctions[j2]['dist'] = d
                    self.walk(j2, mx)

    def load_junction_weights(self, jnc):   # 0x481080
        if len(jnc) // 36 != len(self.junctions):
            return
        for ji, j in enumerate(self.junctions):
            for k, (s, e) in enumerate(j['ends']):
                self.sections[s][e][2] = struct.unpack_from('<f', jnc, ji * 36 + 4 + 4 * k)[0]

    def section_of(self, node):
        for i, s in enumerate(self.sections):
            if s[0][0] <= node <= s[1][0]:
                return i
        return None

    def progress_terms(self, node):   # 0x481b70
        s = self.section_of(node)
        if s is None:
            return 0.0, 0.0, 1, 0
        sec = self.sections[s]
        p = lambda j: 0.0 if j is None else self.junctions[j]['progress']
        start = p(sec[2])
        end = p(sec[3])
        if end <= 0.01:
            end = 1.0
        return start, end, sec[1][0] - sec[0][0] + 1, sec[0][0]

    # ---- queries needed for the start node (TrackNodes_Locate 0x481400 and helpers) ----
    def dist2(self, node, pos):
        p = self.nodes[node].pos
        dz = p[2] - pos[2]
        dx = p[0] - pos[0]
        return dz * dz + dx * dx

    def near_junction_node(self, pos, j):   # 0x481190
        lst = self.near[j]
        c = self.junctions[j]['centre']
        dz = c[2] - pos[2]
        dx = c[0] - pos[0]
        d = dz * dz + dx * dx
        k = NEAR_RADIUS2 - 7056.0
        hi = f32(k + d)
        lo = f32(d - k)
        if lo < 0:
            lo = 0.0
        i = 0
        if lst[0][1] < lo:
            while i < len(lst):
                nxt = lst[i + 1][1] if i + 1 < len(lst) else float('inf')
                i += 1
                if not nxt < lo:
                    break
        if i == len(lst):
            return lst[i - 1][0]
        best = 1e38
        res = 0
        while i < len(lst):
            if not lst[i][1] < hi:
                return res
            d2 = self.dist2(lst[i][0], pos)
            if d2 < best:
                best = f32(d2)
                res = lst[i][0]
            i += 1
        return res

    def locate(self, pos, hint):   # 0x481400
        n = len(self.nodes)
        h = hint
        if 16384.0 < self.dist2(h, pos):
            best = 1.9e38
            h = -1
            for i in range(0, n, 8):
                d = self.dist2(i, pos)
                if d < best:
                    best = f32(d)
                    h = i
        j = self.near_j[h]
        if j != NO_J:
            h = self.near_junction_node(pos, j)
        f = lambda node: f32(self.dist2(node, pos))
        prev, cur, it = -1, h, 0
        while True:
            if prev == cur:
                return cur
            it += 1
            d = f(cur) if cur < n - 1 else f(cur % n)
            if cur < n - 2:
                nxt = cur + 1
                fwd = f(cur + 1) < d
            else:
                nxt = (cur + 1) % n
                fwd = f(nxt) < d
            if not fwd:
                if cur < 1:
                    c2 = cur + n - 1
                    v = c2 if f(c2 % n) < d else cur + n
                    nxt = (n + v) % n
                else:
                    nxt = cur - 1 if f(cur - 1) < d else cur
            if 999 < it:
                return nxt
            prev, cur = cur, nxt


def scn_trigger(text, kind):
    """Position of the first TRIGGER_ELEMENT of the given type in a .scn file."""
    lines = text.splitlines()
    for i, l in enumerate(lines):
        if l.startswith('TRIGGER_ELEMENT') and i + 3 < len(lines):
            try:
                pos = [float(v) for v in lines[i + 1].split()[:3]]
                typ = int(lines[i + 3].split()[0])
            except (ValueError, IndexError):
                continue
            if typ == kind:
                return pos
    return None


def load_ais(raw, model, track, reverse=False, grip_ratio=1.0):
    """Ais_Load 0x49ca30: corner speeds toward their minimum by the grip ratio, times the track corner factor.
    Returns (bytes, look factor, Tables)."""
    d = bytearray(raw[:AIS_SIZE].ljust(AIS_SIZE, b'\0'))
    cs = list(struct.unpack_from('<40f', d, 0x80))
    m = 100.0
    for v in reversed(cs):
        if v < m:
            m = v
    tables = None
    for i in range(40):
        s = f32((cs[i] - m) * grip_ratio + m)
        fac, tables = ai_corner.corner_factor(model, track, reverse)
        struct.pack_into('<f', d, 0x80 + 4 * i, f32(f32(fac) * s))
    return bytes(d), f32(ai_corner.look_factor(model, track, reverse)), tables


AI_MODELS = ['356', '356A', '356B', '550A', '901', '914', '928', '930T', '935', '944', '959', '964', '965T', '993',
             '993T', '996', '996T', 'BOXSTER', 'GT1', 'GT2', 'GT3', 'default']


def write_track_ai(root, track, crp, out_path, reverse=False):
    """crp: decompressed track CRP bytes. reverse: the backward direction (racing line <track>1.lsp, start
    and finish from <track>_bstart.scn, the reverse AI corner/look factors); header flag 2."""
    tdir = os.path.join(root, 'GameData', 'Track')
    sc = sim_chunks(crp)
    if not sc:
        return None
    jp = os.path.join(tdir, track + '.jnc')
    jnc = open(jp, 'rb').read() if os.path.exists(jp) else None
    g = Graph(sc[0], sc[1], jnc)
    n = len(g.nodes)
    lp = os.path.join(tdir, 'racer', 'work', track + ('1' if reverse else '0') + '.lsp')
    lsp = open(lp, 'rb').read() if os.path.exists(lp) else b''
    line = [struct.unpack_from('<2f', lsp, 4 + 8 * i) if 4 + 8 * i + 8 <= len(lsp) else (0.0, 0.0)
            for i in range(n)]
    start = finish = -1
    flags = 2 if reverse else 0
    sp = os.path.join(tdir, track + ('_bstart' if reverse else '_fstart') + '.scn')
    if os.path.exists(sp):
        text = open(sp, encoding='latin1').read()
        s, f = scn_trigger(text, 2), scn_trigger(text, 1)
        if s:
            start = g.locate(s, 1)
            flags |= 1
        if f:
            finish = g.locate(f, 1)
    if start < 0:
        start = 1   # FUN_00410730: circuits start at node 1 (reverse: the runtime steps back from node 0)
    adir = os.path.join(root, 'GameData', 'Simulation', 'AICarData')
    files = {fn.lower(): fn for fn in os.listdir(adir)}
    models = []
    for m in AI_MODELS:
        fn = files.get(m.lower() + '.ais')
        if not fn:
            continue
        raw, look, t = load_ais(open(os.path.join(adir, fn), 'rb').read(), m, track, reverse)
        models.append((m, raw, look, t))
    b = bytearray()
    b += struct.pack('<4sIIIIIiiiiI20x', b'NF5A', 1, n, len(g.sections), len(g.junctions), len(models), start,
                     finish, g.lap_nodes, g.lap_end, flags)
    for nd in g.nodes:
        b += struct.pack('<12fI2i2f2f', *nd.pos, *nd.up, *nd.fwd, *nd.lat, nd.flags, *nd.lanes, *nd.half_width,
                         *nd.lane_width)
    tab = bytes(g.near_j) + bytes(g.end_j)
    b += tab + b'\0' * (-len(tab) % 4)
    for s in g.sections:
        for e in s[:2]:
            b += struct.pack('<iifi', e[0], e[1], e[2], e[3])
        b += struct.pack('<ii', -1 if s[2] is None else s[2], -1 if s[3] is None else s[3])
    for ji, j in enumerate(g.junctions):
        b += struct.pack('<I', len(j['ends']))
        for r in j['slots']:
            b += struct.pack('<hh', *(r if r else (-1, -1)))
        b += struct.pack('<4f', *j['centre'], j['progress'])
        b += struct.pack('<I', len(g.near[ji]))
        for node, d in g.near[ji]:
            b += struct.pack('<if', node, d)
    for p in line:
        b += struct.pack('<2f', *p)
    for m, raw, look, t in models:
        b += struct.pack('<12sff', m.encode()[:11], look, t.width)
        for r in t.ranges:
            b += struct.pack('<ii', *r)
        b += struct.pack('<10f', *t.factors)
        b += raw
    open(out_path, 'wb').write(b)
    return dict(nodes=n, sections=len(g.sections), junctions=len(g.junctions), start=start, finish=finish,
                lap=g.lap_nodes, models=len(models), kb=len(b) // 1024)
