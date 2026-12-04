"""Offline render of an engine sound bank (.snd) with the same crossfade/pitch logic as proto/src/audio.c.

python -I tools/render_engine.py proto/data/sound/sd3a.snd 6700 out.wav
Renders: idle -> redline on full throttle (6 s), then coasting back down (4 s), exterior player mix.
Prints the dominant frequency per 0.25 s so pitch jumps at crossfades are visible without listening.
"""
import struct
import sys
import wave

import numpy as np

RATE, AXIS = 44100, 447.0


def load_bank(path):
    d = open(path, 'rb').read()
    assert d[:4] == b'NF5S'
    n = struct.unpack_from('<I', d, 8)[0]
    tabs = []
    for t in range(4):
        o = 16 + t * (32 + 8 * 512)
        idx = struct.unpack_from('<8i', d, o)
        vol = [np.frombuffer(d, np.uint8, 512, o + 32 + k * 512).astype(float) for k in range(8)]
        tabs.append((idx, vol))
    so = 16 + 4 * (32 + 8 * 512)
    recs = []
    for i in range(n):
        off, ln, ls, le, rate, rpm = struct.unpack_from('<5If', d, so + 24 * i)
        recs.append(dict(pcm=np.frombuffer(d, '<i2', ln, off).astype(float), ls=ls, le=le, rate=rate, rpm=rpm))
    return tabs, recs


def render(tabs, recs, redline, rpm_curve, load_curve, block=512):
    out = np.zeros(len(rpm_curve) * block)
    pos = {}
    for b, (rpm, load) in enumerate(zip(rpm_curve, load_curve)):
        fi = min(max(rpm / redline * AXIS, 0), 509)
        i0 = int(fi)
        fr = fi - i0
        i1 = min(i0 + 1, 509)
        acc = np.zeros(block)
        for s, w in ((0, load), (1, 1 - load)):
            idx, vol = tabs[s]
            for k in range(8):
                si = idx[k]
                if si < 0:
                    continue
                g = (vol[k][i0] + (vol[k][i1] - vol[k][i0]) * fr) / 127 * w * 0.40
                if g < 0.002:
                    pos.pop((s, k), None)
                    continue
                r = recs[si]
                step = r['rate'] / RATE * min(max(rpm / r['rpm'], 0.25), 3.0)
                p = pos.get((s, k), float(r['ls']))
                ps = p + step * np.arange(block)
                span = r['le'] - r['ls']
                ps = np.where(ps >= r['le'], r['ls'] + (ps - r['ls']) % span, ps)
                ip = ps.astype(int)
                f = ps - ip
                acc += (r['pcm'][ip] * (1 - f) + r['pcm'][ip + 1] * f) * g
                pn = p + step * block
                if pn >= r['le']:
                    pn = r['ls'] + (pn - r['ls']) % span
                pos[(s, k)] = pn
        out[b * block:(b + 1) * block] = acc
    return out


def main():
    path, redline, wav = sys.argv[1], float(sys.argv[2]), sys.argv[3]
    tabs, recs = load_bank(path)
    nb = int(10 * RATE / 512)
    t = np.arange(nb) * 512 / RATE
    rpm = np.where(t < 6, 900 + (redline - 900) * t / 6, redline - (redline - 900) * (t - 6) / 4)
    thr = np.where(t < 6, 1.0, 0.0)
    x = render(tabs, recs, redline, rpm, thr)
    peak = np.abs(x).max()
    y = np.clip(x / max(peak, 1) * 30000, -32768, 32767).astype('<i2')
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
    print('peak %.0f' % peak, 'f0/0.25s:', ' '.join('%.0f' % f for f in fs))
    print('rms/0.25s:', ' '.join('%.0f' % r for r in rms))


if __name__ == '__main__':
    main()
