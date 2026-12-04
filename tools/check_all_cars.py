"""Contact sheet of all converted cars (engine view of the .car files): python -I check_all_cars.py <cars dir> <out.png>"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_car_file as c  # noqa: E402

cdir, out = sys.argv[1], sys.argv[2]
cars = sorted(f for f in os.listdir(cdir) if f.endswith('.car'))
tiles = []
for i, f in enumerate(cars):
    pages, b, v, lf, lc, p = c.load(os.path.join(cdir, f), i)
    sel = range(lf[0], lf[0] + lc[0])
    a = c.render(pages, b, v, sel, 0.6 + np.pi, 0.35, W=320, H=200, scale=62)
    im = Image.fromarray(a)
    ImageDraw.Draw(im).text((4, 4), f[:-4], fill=(0, 0, 0))
    tiles.append(np.asarray(im))
cols = 6
while len(tiles) % cols:
    tiles.append(np.full_like(tiles[0], 235))
rows = [np.concatenate(tiles[r * cols:(r + 1) * cols], 1) for r in range(len(tiles) // cols)]
Image.fromarray(np.concatenate(rows, 0)).save(out)
print(len(cars), 'cars ->', out)
