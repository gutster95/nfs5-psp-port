"""Contact sheet of all cars (3/4 view, LOD1) for checking the converter."""
import os
import sys
import traceback

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import car_model as cm  # noqa: E402
import preview_car as pc  # noqa: E402

root, out = sys.argv[1], sys.argv[2]
lod = int(sys.argv[3]) if len(sys.argv) > 3 else 1
cars = sorted(f[:-4] for f in os.listdir(os.path.join(root, 'GameData', 'CarModel')) if f.lower().endswith('.crp'))
tiles = []
for car in cars:
    try:
        d, tpg, st = cm.load_car(root, car)
        pages = cm.texture_pages(d, tpg, st, root)
        for k in (0, 1):
            if k in pages:
                pages[k] = pc.paint(pages[k])
        mats = cm.materials(d)
        pcs = cm.car_mesh(d, cm.select_articles(d, st), lod)
        img = pc.render(pcs, pages, mats, 0.6, 0.35, 240, 160, 45)
        info = f"{car} {st['name'][:14]} {sum(len(p['pos']) // 3 for p in pcs)}"
    except Exception as e:
        img = np.full((160, 240, 3), 255, np.uint8)
        info = f'{car} ERR {e}'[:40]
        traceback.print_exc()
    im = Image.fromarray(img)
    ImageDraw.Draw(im).text((3, 2), info, fill=(0, 0, 0))
    tiles.append(im)
    print(info, flush=True)
cols = 6
sheet = Image.new('RGB', (240 * cols, 160 * ((len(tiles) + cols - 1) // cols)), 'white')
for i, t in enumerate(tiles):
    sheet.paste(t, ((i % cols) * 240, (i // cols) * 160))
sheet.save(out)
