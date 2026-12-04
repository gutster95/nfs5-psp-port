"""Large 4-view check render of a converted .car: python -I check_car_big.py <file.car> <out.png> [lod] [paint]"""
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_car_file as c  # noqa: E402

path, out = sys.argv[1], sys.argv[2]
lod = int(sys.argv[3]) if len(sys.argv) > 3 else 0
paint = int(sys.argv[4]) if len(sys.argv) > 4 else 0
pages, b, v, lf, lc, p = c.load(path, paint)
sel = range(lf[lod], lf[lod] + lc[lod])
views = [c.render(pages, b, v, sel, a, bb, W=640, H=400, scale=130)
         for a, bb in ((0.6 + np.pi, 0.35), (2.5 + np.pi, 0.35), (0.0, 1.45), (np.pi / 2, 0.05))]
Image.fromarray(np.concatenate([np.concatenate(views[:2], 1), np.concatenate(views[2:], 1)], 0)).save(out)
