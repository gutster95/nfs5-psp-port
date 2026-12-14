"""Offline render of an engine sound bank (.snd v3) with the same mixer as proto/src/audio.c (the original's
EngineAudio_PushState 0x4ac780 / EngineAudio_Mix 0x4ac290).

python -I tools/render_engine.py proto/data/sound/sd3a.snd proto/data/sound/spl/993coupe36.spl 6700 out.wav [mode]
mode: 0 cockpit, 1 bumper, 2 tail cameras (default), 3 other view.
Renders: idle on the start sample (2 s), idle -> redline on full throttle (6 s), coasting back down (4 s).
Writes the WAV at the port's output level (no normalisation) and prints the peak, the dominant frequency and the
level per 0.25 s, so clipping and pitch jumps at crossfades are visible without listening.
"""
import struct
import sys
import wave

import numpy as np

RATE, BLOCK, EV = 44100, 512, 32
UPDATE_HZ = 33.3
ENGINE_LEVEL = 0.6        # audio.c ENGINE_LEVEL (= MIX_LEVEL)
XFADE = [0, 3, 7, 10, 13, 16, 19, 22, 24, 27, 29, 31, 33, 35, 37, 39, 41, 43, 45, 46, 48, 50, 51, 53,
         54, 55, 57, 58, 60, 61, 62, 63, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80,
         81, 82, 83, 84, 84, 85, 86, 87, 88, 88, 89, 90, 91, 91, 92, 93, 94, 94, 95, 96, 96, 97, 98, 98,
         99, 100, 100, 101, 101, 102, 103, 103, 104, 104, 105, 106, 106, 107, 107, 108, 108, 109, 109,
         110, 110, 111, 111, 112, 112, 113, 113, 114, 114, 115, 115, 116, 116, 117, 117, 118, 118, 119,
         119, 119, 120, 120, 121, 121, 122, 122, 122, 123, 123, 124, 124, 125, 125, 125, 126, 127, 127]
SPL_DEFAULT = [0x32, 0, 0x46, 0x14, 0x40, 0x80, 0x80, 0xaa, 0x50, 0x68, 0x19, 0xdc, 0x1e]


def xf(i):
    return XFADE[min(max(i, 0), 128)]


def load_bank(path):
    d = open(path, 'rb').read()
    assert d[:4] == b'NF5S' and struct.unpack_from('<I', d, 4)[0] == 3
    n, lite = struct.unpack_from('<2I', d, 8)
    extra = struct.unpack_from('<8i', d, 16)   # shift, horn, start 0..2, stop 0..2 (sample index, -1 none)
    voices = []
    for i in range(EV):
        o = 48 + i * 524
        smp, a, b, slot = struct.unpack_from('<ihhB', d, o)
        voices.append(dict(sample=smp, start=a, end=b, slot=slot, vol=d[o + 12:o + 12 + 512]))
    so = 48 + EV * 524
    recs = []
    for i in range(n):
        off, ln, ls, le, rate, gain = struct.unpack_from('<4I2f', d, so + 24 * i)
        recs.append(dict(pcm=np.frombuffer(d, '<i2', ln, off).astype(float) if ln else None, len=ln, ls=ls, le=le,
                         rate=rate, gain=gain))
    return voices, recs, extra


class Engine:
    def __init__(self, voices, recs, extra, spl, redline, mode):
        self.v, self.r, self.spl, self.red, self.mode = voices, recs, spl, redline, mode
        self.ev = [0] * EV
        self.gain0 = [0.0] * EV
        self.pos = [None] * EV
        self.thr = 0
        self.acc = 0.0
        self.pitch = 1.0
        si = extra[2 + min(mode, 2)]
        st = recs[si] if si >= 0 else None
        self.start = st if st and st['len'] else None
        self.st_pos = 0.0

    def update(self, rpm, pedal):
        spl, mode = self.spl, self.mode
        target = int(pedal * 255 + 0.5)
        t = self.thr
        if t < target:
            t += max((target - t) // 2, 1)
        elif target < t:
            t += min(int((target - t) / 8), -1)
        self.thr = t = min(t, 255)
        volarg = (((127 * 16 * 0x55) >> 7) * 1016) >> 14   # game.spl [6] = 16 (audio.c SPL_ENGINE)
        rpm16 = int(min(max(rpm / self.red, 0), 4) * 65536)
        prod = spl[9] * rpm16
        b = prod >> 14 if (prod & 0xffffc000) < 0x7fc000 else 0x1ff
        load = t >> 1
        load = min(max(load + (load >> 6) + (load >> 5), 0), 128)
        if mode < 2:
            group, field = (spl[3], spl[2]) if mode == 0 else (spl[1], spl[0])
        else:
            group, field = spl[4], spl[7]
        master = min((field * volarg) >> 6, 0x7ff)
        gain = 512
        self.st_gain = 0.0
        if self.start is not None:
            left_cs = (self.start['len'] - self.st_pos) / self.start['rate'] * 100
            gain = min(max(512 - int(left_cs), 0), 512)
            self.st_gain = min(master, 127) / 127 * self.start['gain'] * ENGINE_LEVEL
        master = (master * gain) >> 9
        for i, v in enumerate(self.v):
            tv = 0
            ing = (mode != 0 and i < 16) or (mode == 0 and i > 15)
            if v['sample'] >= 0 and ing and v['start'] <= b < v['end'] and v['vol'][b]:
                lw = xf(128 - load) if (i & 15) < 8 else xf(load)
                gw = xf(group) if v['slot'] < 0x40 else xf(128 - group)
                tv = min((((gw * lw * v['vol'][b]) >> 3) * master) >> 18, 127)
            c = self.ev[i]
            self.ev[i] = c + 8 if c + 8 < tv else c - 8 if tv < c - 8 else tv
        self.pitch = ((spl[8] * (rpm16 + 0x3333)) >> 10) / 4096.0

    @staticmethod
    def stream(r, pos, step, n):
        ps = pos + step * np.arange(n)
        looped = r['le'] > r['ls']
        if looped:
            end, span = r['le'] + 1, r['le'] + 1 - r['ls']
            ps = np.where(ps >= end, r['ls'] + (ps - r['ls']) % span, ps)
        else:
            ps = np.minimum(ps, r['len'] - 2)
        ip = ps.astype(int)
        f = ps - ip
        x = r['pcm'][ip] * (1 - f) + r['pcm'][ip + 1] * f
        pn = pos + step * n
        if looped and pn >= r['le'] + 1:
            pn = r['ls'] + (pn - r['ls']) % (r['le'] + 1 - r['ls'])
        return x, pn

    def block(self, rpm, pedal):
        self.acc -= BLOCK / RATE
        if self.acc <= 0:
            self.acc += 1 / UPDATE_HZ
            self.update(rpm, pedal)
        out = np.zeros(BLOCK)
        ramp = np.arange(BLOCK) / BLOCK
        if self.start is not None:
            r = self.start
            x, self.st_pos = self.stream(r, self.st_pos, r['rate'] / RATE, BLOCK)
            out += x * self.st_gain
            if self.st_pos >= r['len'] - 2:
                self.start = None
        for i, v in enumerate(self.v):
            g1 = self.ev[i] / 127 * self.r[v['sample']]['gain'] * ENGINE_LEVEL if v['sample'] >= 0 else 0.0
            g0 = self.gain0[i]
            self.gain0[i] = g1
            if g0 < 1e-4 and g1 < 1e-4:
                self.pos[i] = None
                continue
            r = self.r[v['sample']]
            x, self.pos[i] = self.stream(r, self.pos[i] or 0.0, r['rate'] / RATE * self.pitch, BLOCK)
            out += x * (g0 + (g1 - g0) * ramp)
        return out


def main():
    path, splp, redline, wav = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
    mode = int(sys.argv[5]) if len(sys.argv) > 5 else 2
    spl = list(struct.unpack('<13i', open(splp, 'rb').read())) if splp != '-' else SPL_DEFAULT
    voices, recs, fx = load_bank(path)
    e = Engine(voices, recs, fx, spl, redline, mode)
    nb = int(12 * RATE / BLOCK)
    t = np.arange(nb) * BLOCK / RATE
    idle = 0.13 * redline
    rpm = np.where(t < 2, idle, np.where(t < 8, idle + (redline - idle) * (t - 2) / 6,
                                         redline - (redline - idle) * (t - 8) / 4))
    thr = np.where((t >= 2) & (t < 8), 1.0, 0.0)
    x = np.concatenate([e.block(r, p) for r, p in zip(rpm, thr)])
    peak = np.abs(x).max()
    y = np.clip(x, -32768, 32767).astype('<i2')
    with wave.open(wav, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(y.tobytes())
    win = int(0.25 * RATE)
    fs = []
    for i in range(0, len(x) - win, win):
        seg = x[i:i + win] * np.hanning(win)
        sp = np.abs(np.fft.rfft(seg))
        fq = np.fft.rfftfreq(win, 1 / RATE)
        band = (fq > 40) & (fq < 1200)
        fs.append(fq[band][np.argmax(sp[band])])
    rms = [np.sqrt((x[i:i + win] ** 2).mean()) for i in range(0, len(x) - win, win)]
    print('peak %.0f (%.1f dBFS)' % (peak, 20 * np.log10(max(peak, 1) / 32767)))
    print('f0/0.25s:', ' '.join('%.0f' % f for f in fs))
    print('rms/0.25s:', ' '.join('%.0f' % r for r in rms))


if __name__ == '__main__':
    main()
