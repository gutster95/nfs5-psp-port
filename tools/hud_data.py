"""Race HUD data from the game's GameData/DashHud art and the default HUD layout (savedata/XXhud1XX.hud).

Writes into <out>/fe/hud/ (read through the front end's file loader):
  <file>_<n>.img   one `NF5I` image (fe_data.write_image) per FSH shape, n = directory index, for the gauge
                   dials (speedK/speedKN/speedM/speedMN/tach/tachN: style index = shape index, as SPEEDOSTYLE*/
                   TACHSTYLE in the car record +0x300..), needles (needle/needleN tach, needle2/needle2N speedo:
                   NEEDLESTYLE index, shape 5 = centre cap), countdown digits (321go, 321go2), place digits
                   (congrats2..4), factory portraits (FactoryPeople)
  layout.txt       the default layout (config 0, 640x480): item positions as screen fractions (+0x188.., 11 pairs,
                   order of the globals 0x60c828..0x60c878) and sizes in pixels (+0x94..)

Usage: python -I tools/hud_data.py NFS5 proto/data
"""
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_proto_data import fsh_shapes   # noqa: E402
from fe_data import write_image           # noqa: E402
from refpack import decompress            # noqa: E402

FILES = ('circletach', 'circlefull', 'circleoutline', 'speedK', 'speedKN', 'speedM', 'speedMN', 'tach', 'tachN', 'needle', 'needleN', 'needle2', 'needle2N',
         '321go', '321go2', 'congrats1', 'congrats2', 'congrats3', 'congrats4', 'FactoryPeople', 'radar')


def find(root, *parts):
    """case-insensitive path lookup"""
    p = root
    for part in parts:
        names = {n.lower(): n for n in os.listdir(p)}
        p = os.path.join(p, names.get(part.lower(), part))
    return p


def main():
    root, out = sys.argv[1], sys.argv[2]
    od = os.path.join(out, 'fe', 'hud')
    os.makedirs(od, exist_ok=True)
    n = 0
    for name in FILES:
        d = open(find(root, 'GameData', 'DashHud', name + '.fsh'), 'rb').read()
        if d[:4] != b'SHPI':
            d = decompress(d)
        for i, (sname, img) in enumerate(fsh_shapes(d)):
            if img is None:
                continue
            write_image(np.asarray(img.convert('RGBA')), os.path.join(od, f'{name.lower()}_{i}.img'))
            n += 1
    lay = open(find(root, 'savedata', 'XXhud1XX.hud'), 'rb').read()[:0x1e0]
    pos = struct.unpack_from('<22f', lay, 0x188)
    size = struct.unpack_from('<22i', lay, 0x94)
    with open(os.path.join(od, 'layout.txt'), 'w') as f:
        f.write('# default HUD layout (XXhud1XX.hud config 0): x y fractions, then w h\n')
        for k in range(11):
            f.write('%.6f %.6f %d %d\n' % (pos[2 * k], pos[2 * k + 1], size[2 * k], size[2 * k + 1]))
    print(f'hud images {n}')


if __name__ == '__main__':
    main()
