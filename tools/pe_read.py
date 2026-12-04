"""Read-only access to Porsche.exe by virtual address (for tables the pseudo-C export references)."""
import struct
import sys


class PE:
    def __init__(self, path):
        self.d = open(path, 'rb').read()
        e = struct.unpack_from('<I', self.d, 0x3c)[0]
        n = struct.unpack_from('<H', self.d, e + 6)[0]
        opt = struct.unpack_from('<H', self.d, e + 20)[0]
        self.base = struct.unpack_from('<I', self.d, e + 24 + 28)[0]
        self.secs = []
        for i in range(n):
            o = e + 24 + opt + i * 40
            name = self.d[o:o + 8].rstrip(b'\0').decode('latin-1')
            vsz, va, rsz, raw = struct.unpack_from('<IIII', self.d, o + 8)
            self.secs.append((name, self.base + va, vsz, raw, rsz))

    def off(self, va):
        for name, sva, vsz, raw, rsz in self.secs:
            if sva <= va < sva + max(vsz, rsz):
                return raw + va - sva if va - sva < rsz else None
        return None

    def bytes(self, va, n):
        o = self.off(va)
        return self.d[o:o + n] if o is not None else b'\0' * n

    def u32(self, va, n=1):
        return list(struct.unpack('<%dI' % n, self.bytes(va, 4 * n)))

    def i32(self, va, n=1):
        return list(struct.unpack('<%di' % n, self.bytes(va, 4 * n)))

    def f32(self, va, n=1):
        return list(struct.unpack('<%df' % n, self.bytes(va, 4 * n)))

    def cstr(self, va):
        b = self.bytes(va, 256)
        return b[:b.index(b'\0')].decode('latin-1') if b'\0' in b else b.decode('latin-1')


if __name__ == '__main__':
    pe = PE(sys.argv[1])
    for a in sys.argv[2:]:
        va = int(a, 16)
        print(a, pe.i32(va, 8))
