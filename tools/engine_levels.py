"""Engine loudness per car variant and view mode -> proto/data/sound/levels.txt (port addition, user wish 2026-12-12).

The original's per-variant data (.spl levels, the banks' volume curves) leaves some cars three to four times quieter
than others in a view (356 A/B in the driver's view, Boxster/996 under load). Every sim variant is rendered with the
mixer of tools/render_engine.py (= audio.c) through a full-throttle sweep in each view mode (0 driver's view,
1 bumper, 2 tail cameras, 3 other); its gain per mode is the median RMS of that mode over all variants divided by its
own, clamped to 0.5..3. audio.c multiplies the engine voices by it. Lines: "<sim variant> g0 g1 g2 g3".

    python -I tools/engine_levels.py NFS5 proto/data
"""
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import convert                   # noqa: E402
import render_engine as eng      # noqa: E402

MODES = (0, 1, 2, 3)


def loudness(bank, spl, redline, mode):
    voices, recs, fx = bank
    e = eng.Engine(voices, recs, fx, spl, redline, mode)
    e.start = None                                   # the start sample is not part of the running sound
    nb = int(6 * eng.RATE / eng.BLOCK)
    t = np.arange(nb) * eng.BLOCK / eng.RATE
    idle = 0.13 * redline
    rpm = np.where(t < 1.5, idle, idle + 0.8 * redline * np.minimum((t - 1.5) / 4.0, 1.0))
    thr = np.where(t >= 1.5, 1.0, 0.0)
    x = np.concatenate([e.block(r, p) for r, p in zip(rpm, thr)])
    x = x[int(0.5 * eng.RATE):]                      # skip the volume slew from zero
    return float(np.sqrt((x ** 2).mean()))


def main():
    root, out = sys.argv[1], sys.argv[2]
    table = convert.sim_sound_banks(root)            # sim variant -> bank, as the catalogue (+0x179) names it
    banks, rows = {}, []
    for sim, bank in sorted(table.items()):
        bp = os.path.join(out, 'sound', bank + '.snd')
        simp = os.path.join(out, 'sims', sim + '.sim')
        if not os.path.exists(bp) or not os.path.exists(simp):
            continue
        redline = struct.unpack_from('<f', open(simp, 'rb').read(), 148)[0]
        if not redline > 1000:
            continue
        splp = os.path.join(out, 'sound', 'spl', sim + '.spl')
        spl = list(struct.unpack('<13i', open(splp, 'rb').read())) if os.path.exists(splp) else eng.SPL_DEFAULT
        if bank not in banks:
            banks[bank] = eng.load_bank(bp)
        rows.append((sim, [loudness(banks[bank], spl, redline, m) for m in MODES]))
        print(sim, bank, ' '.join('%.0f' % v for v in rows[-1][1]), flush=True)
    med = [float(np.median([r[1][k] for r in rows if r[1][k] > 0])) for k in range(len(MODES))]
    with open(os.path.join(out, 'sound', 'levels.txt'), 'w') as f:
        for sim, lv in rows:
            g = [min(max(med[k] / lv[k], 0.5), 3.0) if lv[k] > 0 else 1.0 for k in range(len(MODES))]
            f.write('%s %s\n' % (sim, ' '.join('%.2f' % v for v in g)))
    print('median per mode', ' '.join('%.0f' % m for m in med), '->', len(rows), 'variants')


if __name__ == '__main__':
    main()
