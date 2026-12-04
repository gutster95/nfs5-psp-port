"""AI_TrackCornerFactor 0x4a2dc0, AI_TrackLookFactor 0x4a2950 and AI_ModelClass 0x4a2bc0 of Porsche.exe:
per-track corner speed factors and node-range speed tables of the AI. Translated mechanically from the
prsche-disasm recovery (MIT, iteration 012 `race/original_ai/ais.rs`). Name compares are case-insensitive.
"""
import struct


def eq(a, b):
    return a.lower() == b.lower()


def anyof(m, names):
    return any(eq(m, n) for n in names)


def model_class(model, track):
    if anyof(model, ['356', '356A', '356B']):
        return 1
    if (eq(model, '935') or eq(model, 'GT2')) and eq(track, 'alps'):
        return 1
    if anyof(model, ['550A', '928', '930T', '964']):
        return 2
    if anyof(model, ['914', '944', '959', '965T']):
        return 3
    if anyof(model, ['993', '993T', '996', '996T', 'GT2', 'GT3', 'BOXSTER']):
        return 4
    return 5


def look_factor(model, track, reverse):
    """Multiplies carSpecs +0x140 (the AI look-ahead)."""
    gt = anyof(model, ['935', 'GT1', 'GT2', 'GT3'])
    if not eq(track, 'autobahn'):
        if eq(track, 'castle'):
            if gt:
                return 0.8
            if anyof(model, ['993T', '996T']):
                return 0.85
            if anyof(model, ['993', '996', 'BOXSTER']):
                return 0.9
            return 1.0
        if not eq(track, 'monaco1'):
            if eq(track, 'monaco2'):
                if gt:
                    return 0.85
                if eq(model, '928'):
                    return 0.925
            elif eq(track, 'monaco3') and reverse and anyof(model, ['930T', '965T']):
                return 1.1
            return 1.0
        if not reverse:
            return 1.0
    return 0.85 if gt else 1.0


def _f(v):
    return struct.unpack('<f', struct.pack('<I', v))[0]


class Tables:
    """0x5e6e34 road width reference, 0x5e74ac 10 (first, last) node ranges, 0x5e74fc their speed factors."""

    def __init__(self):
        self.width = 12.0
        self.ranges = [[0, 0] for _ in range(10)]
        self.factors = [1.0] * 10

    def set(self, addr, v):
        if addr == 0x5e6e34:
            self.width = _f(v)
        elif addr >= 0x5e74fc:
            self.factors[(addr - 0x5e74fc) // 4] = _f(v)
        else:
            o = (addr - 0x5e74ac) // 4
            self.ranges[o // 2][o % 2] = v - (1 << 32) if v >= 1 << 31 else v


def corner_factor(model, track, reverse):
    """Returns (factor, Tables)."""
    v = model_class(model, track)
    t = Tables()

    def tn(n):
        return eq(track, n)

    c2 = tn('monaco1')
    if c2:
        if not reverse:
            t.set(0x5e74ac, 0x1e)
            t.set(0x5e74b0, 0x46)
            t.set(0x5e74fc, 0x3f933333)
            t.set(0x5e74b8, 0x6e)
            t.set(0x5e7500, 0x3f99999a)
            t.set(0x5e74bc, 0x1a9)
            t.set(0x5e74c0, 0x20d)
            t.set(0x5e7504, 0x3f933333)
            t.set(0x5e74c4, 0x20d)
            t.set(0x5e7508, 0x3f90a3d7)
            t.set(0x5e74cc, 200)
            t.set(0x5e74d0, 300)
            t.set(0x5e750c, 0x3f333333)
        else:
            t.set(0x5e74ac, 0x14)
            t.set(0x5e74b0, 0x32)
            t.set(0x5e74fc, 0x3f8ccccd)
            t.set(0x5e74b8, 0x82)
            t.set(0x5e7500, 0x3f8ccccd)
            t.set(0x5e74c4, 0x186)
            t.set(0x5e7508, 0x3f933333)
            t.set(0x5e74cc, 0x8b)
            t.set(0x5e74d0, 0x96)
            t.set(0x5e750c, 0x41c80000)
            t.set(0x5e74d4, 0x244)
            t.set(0x5e74d8, 0x250)
            t.set(0x5e7510, 0x41f00000)
            t.set(0x5e74dc, 200)
            t.set(0x5e74e0, 300)
            t.set(0x5e7514, 0x3f333333)
        t.set(0x5e74c8, 0x22d)
        t.set(0x5e74b4, 0x5a)
        if v == 5:
            return (1.5, t)
        if v == 4:
            return (1.325, t)
        if v == 3:
            return (1.275, t)
        if v == 2:
            return (1.22, t)
        return (1.175, t)
    c2 = tn('monaco2')
    if c2:
        if v == 5:
            f5 = 1.6
        elif v == 4:
            f5 = 1.325
        elif v == 3:
            f5 = 1.275
        elif v == 2:
            f5 = 1.2
        else:
            f5 = 1.175
        if not reverse:
            t.set(0x5e74ac, 0x1e0)
            t.set(0x5e74b0, 0x261)
            t.set(0x5e74fc, 0x3f900000)
            t.set(0x5e74b4, 0xff)
            t.set(0x5e74b8, 0x113)
            t.set(0x5e7500, 0x3f900000)
            t.set(0x5e74bc, 0x50)
            t.set(0x5e74c0, 0x78)
            t.set(0x5e7504, 0x3f4ccccd)
            return (f5, t)
        t.set(0x5e74ac, 0)
        t.set(0x5e74b0, 0x46)
        t.set(0x5e74fc, 0x3dcccccd)
        t.set(0x5e74b4, 0x46)
        t.set(0x5e74b8, 0x8c)
        t.set(0x5e7500, 0x3f333333)
        t.set(0x5e74c4, 0x10b)
        t.set(0x5e74c8, 0x15e)
        t.set(0x5e7508, 0x3fd9999a)
        t.set(0x5e74cc, 0x1e0)
        t.set(0x5e74d0, 0x261)
        t.set(0x5e750c, 0x3f866666)
        return (f5, t)
    c2 = tn('monaco3')
    if c2:
        if reverse:
            t.set(0x5e74ac, 0xb9)
            t.set(0x5e74b0, 200)
            t.set(0x5e74fc, 0x3f8ccccd)
            t.set(0x5e74b4, 0x154)
            t.set(0x5e74b8, 0x19f)
            t.set(0x5e7500, 0x3f933333)
            t.set(0x5e74bc, 0x1fa)
            t.set(0x5e74c0, 0x212)
            t.set(0x5e7504, 0x3fa00000)
            t.set(0x5e74c4, 200)
            t.set(0x5e74c8, 300)
            t.set(0x5e7508, 0x3f933333)
            t.set(0x5e74cc, 0x82)
            t.set(0x5e74d0, 0xaa)
            t.set(0x5e750c, 0x3f8ccccd)
            t.set(0x5e74d4, 7)
            t.set(0x5e74d8, 0x2d)
            t.set(0x5e7510, 0x3fb33333)
            t.set(0x5e74dc, 0x2ab)
            t.set(0x5e74e0, 0x2b8)
            t.set(0x5e7514, 0x3fc00000)
            t.set(0x5e74e4, 0x1ea)
            t.set(0x5e74e8, 0x1fb)
            t.set(0x5e7518, 0x3fa00000)
            t.set(0x5e74ec, 0x46)
            t.set(0x5e74f0, 0x5a)
            t.set(0x5e751c, 0x3f933333)
            if v == 5:
                return (1.6, t)
            if v == 4:
                return (1.325, t)
            if v == 3:
                return (1.2, t)
            return (1.15, t)
        t.set(0x5e74ac, 0x41)
        t.set(0x5e74b0, 0x91)
        t.set(0x5e74fc, 0x3f8ccccd)
        t.set(0x5e74b4, 0x1eb)
        t.set(0x5e74b8, 0x1f9)
        t.set(0x5e7500, 0x3f933333)
        t.set(0x5e74bc, 0x23a)
        t.set(0x5e74c0, 0x273)
        t.set(0x5e7504, 0x3f933333)
        t.set(0x5e74c4, 0xe1)
        t.set(0x5e74c8, 0x118)
        t.set(0x5e7508, 0x3f4ccccd)
        if v == 5:
            return (1.6, t)
        if v == 4:
            return (1.325, t)
        if v == 3:
            return (1.275, t)
        if v == 2:
            return (1.225, t)
        return (1.2, t)
    c2 = tn('monaco4')
    if c2:
        if not reverse:
            t.set(0x5e74ac, 600)
            t.set(0x5e74b0, 0x2b8)
            t.set(0x5e74fc, 0x3fb33333)
            t.set(0x5e74b4, 300)
            t.set(0x5e74b8, 0x139)
            t.set(0x5e7500, 0x3fa00000)
            t.set(0x5e74c0, 0x7d)
            t.set(0x5e74c4, 0x2f8)
            t.set(0x5e74c8, 0x343)
            t.set(0x5e7508, 0x3dcccccd)
            t.set(0x5e74cc, 0x104)
            t.set(0x5e74d0, 0x113)
            t.set(0x5e74d4, 0x112)
            t.set(0x5e74d8, 300)
            t.set(0x5e7510, 0x3fe66666)
            t.set(0x5e74dc, 0x195)
            t.set(0x5e74e0, 0x1d6)
            t.set(0x5e7514, 0x3f933333)
            t.set(0x5e74e4, 0x3c)
            t.set(0x5e74e8, 0x72)
            t.set(0x5e7518, 0x3f8ccccd)
        else:
            t.set(0x5e74b0, 0xeb)
            t.set(0x5e74ac, 0x88)
            t.set(0x5e74c0, 0x88)
            t.set(0x5e74fc, 0x3f99999a)
            t.set(0x5e74b4, 0x12d)
            t.set(0x5e74b8, 0x13a)
            t.set(0x5e7500, 0x3f99999a)
            t.set(0x5e74c4, 0x139)
            t.set(0x5e74c8, 0x163)
            t.set(0x5e7508, 0x3fa00000)
            t.set(0x5e74cc, 0x122)
            t.set(0x5e74d0, 0x12e)
            t.set(0x5e74d4, 0x115)
            t.set(0x5e74d8, 0x123)
            t.set(0x5e7510, 0x3fc00000)
            t.set(0x5e74dc, 0x1e0)
            t.set(0x5e74e0, 0x1fe)
            t.set(0x5e7514, 0x3dcccccd)
            t.set(0x5e74e4, 0x2b7)
            t.set(0x5e74e8, 0x2ee)
            t.set(0x5e7518, 0x3f99999a)
            t.set(0x5e74ec, 0x1b8)
            t.set(0x5e74f0, 0x1e0)
            t.set(0x5e751c, 0x3f99999a)
            t.set(0x5e74f4, 5)
            t.set(0x5e74f8, 0x50)
            t.set(0x5e7520, 0x3f933333)
        t.set(0x5e750c, 0x3fa66666)
        t.set(0x5e7504, 0x3dcccccd)
        t.set(0x5e74bc, 0x70)
        if v == 5:
            return (1.375, t)
        if v == 4:
            return (1.325, t)
        if v == 3:
            return (1.275, t)
        if v == 2:
            return (1.2, t)
        if not reverse:
            t.set(0x5e74d4, 0x112)
            t.set(0x5e74d8, 300)
            t.set(0x5e7510, 0x3fb33333)
        return (1.2, t)
    c2 = tn('monaco5')
    if c2:
        if not reverse:
            t.set(0x5e74b0, 300)
            t.set(0x5e74ac, 0x116)
            t.set(0x5e74b4, 0x24e)
            t.set(0x5e74b8, 0x261)
            t.set(0x5e74bc, 0x212)
            t.set(0x5e74c0, 600)
            t.set(0x5e7504, 0x3f333333)
            t.set(0x5e74c4, 0xfa)
            t.set(0x5e74c8, 0x116)
            t.set(0x5e7508, 0x3f8ccccd)
            t.set(0x5e74cc, 400)
            t.set(0x5e74d0, 0x1d6)
            t.set(0x5e750c, 0x3fa00000)
        else:
            t.set(0x5e74ac, 0)
            t.set(0x5e74b0, 0x14)
            t.set(0x5e74b4, 0x116)
            t.set(0x5e74b8, 0x12f)
            t.set(0x5e74bc, 0x1c7)
            t.set(0x5e74c0, 0x1eb)
            t.set(0x5e7504, 0x3f933333)
            t.set(0x5e74c4, 0x1ea)
            t.set(0x5e74c8, 0x208)
            t.set(0x5e7508, 0x3fa66666)
            t.set(0x5e74cc, 0x3c)
            t.set(0x5e74d0, 0x8c)
            t.set(0x5e750c, 0x3f59999a)
        t.set(0x5e7500, 0x3dcccccd)
        t.set(0x5e74fc, 0x3dcccccd)
        if v == 5:
            return (1.5, t)
        if v == 4:
            return (1.325, t)
        if v == 3:
            return (1.275, t)
        return (1.2, t)
    c2 = tn('alps')
    if c2:
        t.set(0x5e74ac, 300)
        if not reverse:
            t.set(0x5e74b0, 0x14a)
            t.set(0x5e74fc, 0x3fcccccd)
            t.set(0x5e74b4, 0x15e)
            t.set(0x5e74b8, 400)
            t.set(0x5e7500, 0x3f99999a)
            t.set(0x5e74bc, 0x2ee)
            t.set(0x5e74c0, 0x348)
        else:
            t.set(0x5e74b0, 0x1c2)
            t.set(0x5e74fc, 0x3fb33333)
            t.set(0x5e74bc, 800)
            t.set(0x5e74c0, 900)
        t.set(0x5e7504, 0x3fc00000)
        t.set(0x5e74c4, 900)
        t.set(0x5e74c8, 0x546)
        t.set(0x5e7508, 0x3f59999a)
        t.set(0x5e74cc, 0x5dc)
        t.set(0x5e74d0, 0x6a4)
        t.set(0x5e750c, 0x3f333333)
        if v == 5:
            return (1.3, t)
        if 2 < v:
            return (1.2, t)
        if v == 2:
            return (1.15, t)
        # LAB_004a45c5:
        return (1.0, t)
    c2 = tn('autobahn')
    if c2:
        if not reverse:
            t.set(0x5e74ac, 0x23f)
            t.set(0x5e74b0, 0x25d)
            t.set(0x5e74fc, 0x3f99999a)
            t.set(0x5e7508, 0x3fa66666)
            t.set(0x5e74d4, 0x587)
            t.set(0x5e74d8, 0x5b9)
            t.set(0x5e7510, 0x3f8ccccd)
            t.set(0x5e74dc, 0x712)
            t.set(0x5e74e0, 0x742)
            t.set(0x5e7514, 0x3f8ccccd)
            t.set(0x5e74e4, 0xabe)
            t.set(0x5e74e8, 0xae3)
        else:
            t.set(0x5e74ac, 0x235)
            t.set(0x5e74b0, 0x262)
            t.set(0x5e74fc, 0x3fc00000)
            t.set(0x5e7508, 0x3f8ccccd)
            t.set(0x5e74d4, 0x1a4)
            t.set(0x5e74d8, 0x1d6)
            t.set(0x5e7510, 0x3f99999a)
            t.set(0x5e74dc, 0x2c1)
            t.set(0x5e74e0, 0x2e9)
            t.set(0x5e7514, 0x3f99999a)
            t.set(0x5e74e4, 0x741)
            t.set(0x5e74e8, 0x771)
            t.set(0x5e74ec, 0x3aa)
            t.set(0x5e74f0, 0x3c5)
            t.set(0x5e751c, 0x3fc00000)
            t.set(0x5e74f4, 0x582)
            t.set(0x5e74f8, 0x5b4)
            t.set(0x5e7520, 0x3f99999a)
        t.set(0x5e7518, 0x3f8ccccd)
        t.set(0x5e750c, 0x3fa66666)
        t.set(0x5e7504, 0x3f99999a)
        t.set(0x5e7500, 0x3f99999a)
        t.set(0x5e74d0, 0x5f0)
        t.set(0x5e74cc, 0x5be)
        t.set(0x5e74c8, 0x357)
        t.set(0x5e74c4, 0x325)
        t.set(0x5e74c0, 0x2b7)
        t.set(0x5e74bc, 0x294)
        t.set(0x5e74b8, 0x398)
        t.set(0x5e74b4, 0x36b)
        if v == 5:
            return (1.3, t)
        if v == 4:
            return (1.2, t)
        if 1 < v:
            return (1.1, t)
    else:
        c2 = tn('canyon')
        if c2:
            if not reverse:
                t.set(0x5e74ac, 400)
                t.set(0x5e74b0, 500)
                t.set(0x5e74b4, 0x3a2)
                t.set(0x5e74b8, 0x406)
                t.set(0x5e7500, 0x3f8ccccd)
                t.set(0x5e74bc, 0x438)
                t.set(0x5e74c0, 0x46a)
                t.set(0x5e74c4, 0x492)
                t.set(0x5e74c8, 0x4f6)
                t.set(0x5e7508, 0x3fa00000)
                t.set(0x5e74cc, 0x640)
                t.set(0x5e74d0, 0x686)
                t.set(0x5e750c, 0x3f8ccccd)
                t.set(0x5e74d4, 0x37)
                t.set(0x5e74d8, 0x172)
                t.set(0x5e7510, 0x3f733333)
            else:
                t.set(0x5e74ac, 0x2da)
                t.set(0x5e74b0, 0x33e)
                t.set(0x5e74b4, 0x492)
                t.set(0x5e74b8, 0x4f6)
                t.set(0x5e7500, 0x3fa00000)
                t.set(0x5e74bc, 0x640)
                t.set(0x5e74c0, 0x686)
                t.set(0x5e74c4, 0x690)
                t.set(0x5e74c8, 0x6c2)
                t.set(0x5e7508, 0x3f8ccccd)
                t.set(0x5e74cc, 0x37)
                t.set(0x5e74d0, 0xfa)
                t.set(0x5e750c, 0x3f59999a)
            t.set(0x5e7504, 0x3f8ccccd)
            t.set(0x5e74fc, 0x3f933333)
            if v == 5:
                return (1.2, t)
            if 2 < v:
                return (1.15, t)
            # LAB_004a4160:
            return (1.1, t)
        c2 = tn('castle')
        if c2:
            t.set(0x5e74ac, 0x32)
            t.set(0x5e74b0, 0xaf)
            if not reverse:
                t.set(0x5e74fc, 0x3f733333)
                t.set(0x5e74c0, 0xb7c)
                t.set(0x5e74f4, 0xd64)
                t.set(0x5e74f8, 0xd72)
                t.set(0x5e7520, 0x3fa66666)
            else:
                t.set(0x5e74fc, 0x3f666666)
                t.set(0x5e74c0, 0xab4)
            t.set(0x5e751c, 0x3fa66666)
            t.set(0x5e7518, 0x3f666666)
            t.set(0x5e7514, 0x3f59999a)
            t.set(0x5e7510, 0x3fb33333)
            t.set(0x5e750c, 0x3fc00000)
            t.set(0x5e7508, 0x3fa66666)
            t.set(0x5e7504, 0x3f666666)
            t.set(0x5e7500, 0x3fc00000)
            t.set(0x5e74f0, 0x3fc)
            t.set(0x5e74ec, 1000)
            t.set(0x5e74e8, 1000)
            t.set(0x5e74e4, 0x17c)
            t.set(0x5e74e0, 0xca8)
            t.set(0x5e74dc, 0xc30)
            t.set(0x5e74d8, 0xd3e)
            t.set(0x5e74d4, 0xd34)
            t.set(0x5e74d0, 0xcfd)
            t.set(0x5e74cc, 0xcf1)
            t.set(0x5e74c8, 3000)
            t.set(0x5e74c4, 0xb90)
            t.set(0x5e74bc, 0x965)
            t.set(0x5e74b8, 0x136)
            t.set(0x5e74b4, 0x122)
            t.set(0x5e6e34, 0x41200000)
            if 3 < v:
                return (1.1, t)
        else:
            c2 = tn('coastal')
            if c2:
                t.set(0x5e74ac, 0x10e)
                if not reverse:
                    t.set(0x5e74b0, 0x1b8)
                    t.set(0x5e74fc, 0x3f8ccccd)
                    t.set(0x5e74b4, 0x21c)
                    t.set(0x5e74b8, 0x230)
                    t.set(0x5e7500, 0x3f866666)
                    t.set(0x5e74bc, 0x276)
                    t.set(0x5e74c0, 800)
                    t.set(0x5e7504, 0x3f933333)
                    t.set(0x5e74c4, 0x3b6)
                    t.set(0x5e74c8, 0x3ca)
                    t.set(0x5e7508, 0x3f8ccccd)
                    t.set(0x5e74cc, 0x3ca)
                    t.set(0x5e74d0, 0x41a)
                    t.set(0x5e750c, 0x40000000)
                else:
                    t.set(0x5e74b0, 0x140)
                    t.set(0x5e74fc, 0x3f933333)
                    t.set(0x5e74b4, 0x1ae)
                    t.set(0x5e74b8, 500)
                    t.set(0x5e7500, 0x3fa00000)
                    t.set(0x5e74bc, 0x208)
                    t.set(0x5e74c0, 0x230)
                    t.set(0x5e7504, 0x3f866666)
                    t.set(0x5e74c4, 0x294)
                    t.set(0x5e74c8, 800)
                    t.set(0x5e7508, 0x3f99999a)
                    t.set(0x5e74cc, 0x334)
                    t.set(0x5e74d0, 0x366)
                    t.set(0x5e750c, 0x3fc00000)
                t.set(0x5e74d8, 0x41a)
                t.set(0x5e74d4, 0x3ca)
                t.set(0x5e7510, 0x3f99999a)
                t.set(0x5e74dc, 0x578)
                t.set(0x5e74e0, 0x5b6)
                t.set(0x5e7514, 0x3f99999a)
                if v == 5:
                    return (1.3, t)
                if 2 < v:
                    return (1.2, t)
                return (1.1, t)
            c2 = tn('farmland')
            if not c2:
                c2 = tn('foothills')
                if not c2:
                    c2 = tn('forest')
                    if c2:
                        t.set(0x5e74ac, 0x32)
                        t.set(0x5e74b0, 0x96)
                        t.set(0x5e74fc, 0x3f4ccccd)
                        t.set(0x5e74b4, 200)
                        t.set(0x5e74b8, 0x118)
                        t.set(0x5e7500, 0x3f666666)
                        if not reverse:
                            t.set(0x5e74c4, 0x334)
                            t.set(0x5e74c8, 0x41a)
                            t.set(0x5e74cc, 0x442)
                            t.set(0x5e74d0, 0x460)
                            t.set(0x5e750c, 0x3f933333)
                            t.set(0x5e74d4, 0x4e2)
                            t.set(0x5e74d8, 0x4f6)
                            t.set(0x5e7510, 0x3f8ccccd)
                            t.set(0x5e74dc, 0x546)
                            t.set(0x5e74e0, 0x5be)
                            t.set(0x5e7514, 0x3f333333)
                            t.set(0x5e74e4, 0x5be)
                            t.set(0x5e74e8, 0x6d6)
                            t.set(0x5e74ec, 0x73a)
                            t.set(0x5e74f0, 0x799)
                            t.set(0x5e751c, 0x3ecccccd)
                        else:
                            t.set(0x5e74c4, 0x352)
                            t.set(0x5e74c8, 900)
                            t.set(0x5e74cc, 0x3b6)
                            t.set(0x5e74d0, 0x41a)
                            t.set(0x5e750c, 0x3f666666)
                            t.set(0x5e74d4, 0x44c)
                            t.set(0x5e74d8, 0x47e)
                            t.set(0x5e7510, 0x3f933333)
                            t.set(0x5e74dc, 0x50a)
                            t.set(0x5e74e0, 0x546)
                            t.set(0x5e7514, 0x3fc00000)
                            t.set(0x5e74e4, 0x546)
                            t.set(0x5e74e8, 0x5aa)
                            t.set(0x5e74ec, 0x5f0)
                            t.set(0x5e74f0, 0x6d6)
                            t.set(0x5e751c, 0x3f666666)
                            t.set(0x5e74f4, 0x73a)
                            t.set(0x5e74f8, 0x799)
                            t.set(0x5e7520, 0x3ecccccd)
                        t.set(0x5e7518, 0x3f666666)
                        t.set(0x5e7508, 0x3f666666)
                        if v == 5:
                            t.set(0x5e6e34, 0x41100000)
                            return (1.25, t)
                        if v == 4:
                            t.set(0x5e6e34, 0x41100000)
                            return (1.15, t)
                        if v == 3:
                            t.set(0x5e6e34, 0x41100000)
                            return (1.05, t)
                        t.set(0x5e6e34, 0x41100000)
                        return (1.0, t)
                    c2 = tn('industrial')
                    if not c2:
                        return (1.0, t)
                    if not reverse:
                        t.set(0x5e74ac, 0x334)
                        t.set(0x5e74b0, 0x370)
                        t.set(0x5e74fc, 0x3f19999a)
                        t.set(0x5e74b4, 0x3de)
                        t.set(0x5e74b8, 0x578)
                        t.set(0x5e7500, 0x3f400000)
                        t.set(0x5e74bc, 0x604)
                        t.set(0x5e74c0, 0x640)
                        t.set(0x5e7504, 0x3faccccd)
                    else:
                        t.set(0x5e74ac, 0x262)
                        t.set(0x5e74b0, 0x2a8)
                        t.set(0x5e74fc, 0x3fa66666)
                        t.set(0x5e74b4, 0x334)
                        t.set(0x5e74b8, 0x370)
                        t.set(0x5e7500, 0x3f19999a)
                        t.set(0x5e74bc, 0x3de)
                        t.set(0x5e74c0, 0x578)
                        t.set(0x5e7504, 0x3f400000)
                    if v == 5:
                        return (1.1, t)
                    return (1.0, t)
                if not reverse:
                    t.set(0x5e74ac, 0x41a)
                    t.set(0x5e74b0, 0x44c)
                    t.set(0x5e74b4, 0x49c)
                    t.set(0x5e74b8, 0x528)
                    t.set(0x5e74bc, 0x366)
                    t.set(0x5e74c0, 0x398)
                    t.set(0x5e7504, 0x3f333333)
                else:
                    t.set(0x5e74ac, 0x26c)
                    t.set(0x5e74b0, 600)
                    t.set(0x5e74b4, 0x2a8)
                    t.set(0x5e74b8, 0x2d0)
                    t.set(0x5e74bc, 0x4d8)
                    t.set(0x5e74c0, 0x528)
                    t.set(0x5e7504, 0x3f8ccccd)
                    t.set(0x5e74c4, 0x366)
                    t.set(0x5e74c8, 0x3ca)
                    t.set(0x5e7508, 0x3f333333)
                t.set(0x5e7500, 0x3f99999a)
                t.set(0x5e74fc, 0x3f99999a)
                if v == 5:
                    return (1.4, t)
                if v == 4:
                    return (1.3, t)
                if v == 3:
                    return (1.25, t)
                # LAB_004a414d:
                return (1.2, t)
            if not reverse:
                t.set(0x5e74ac, 800)
                t.set(0x5e74b0, 0x4f6)
                t.set(0x5e74fc, 0x3f59999a)
                t.set(0x5e74b4, 0x514)
                t.set(0x5e74bc, 0x726)
                t.set(0x5e74c0, 0x73f)
                t.set(0x5e7504, 0x3f933333)
            else:
                t.set(0x5e74ac, 0x172)
                t.set(0x5e74b0, 0x226)
                t.set(0x5e74fc, 0x3f99999a)
                t.set(0x5e74b4, 0x3ca)
            t.set(0x5e7500, 0x3f59999a)
            t.set(0x5e74b8, 0x5aa)
            if v == 5:
                return (1.2, t)
            if v == 4:
                return (1.1, t)
        if v == 3:
            return (1.05, t)
    # LAB_004a45bb:
    return (1.0, t)
