"""XMB pictures of the EBOOT: ICON0.PNG (144x80, the icon), PIC0.PNG (310x180, the title over the background) and
PIC1.PNG (480x272, the background).

  python tools/xmb_images.py --release converter/
      Own artwork only (graphite, brushed metal, the game's amber/red accent lines, the port's name in a system
      font). Committed and used for the EBOOT in the release, so the release holds nothing of the game.
  python -I tools/xmb_images.py --web <pics folder> <out dir>
      From pictures found online (kept local in pics/web, not committed): LaunchBox fan art of the yellow 996
      Turbo (c04.png, 400x225) as the background, the clear logo (c06.png) as the title.
  python -I tools/xmb_images.py --game <game folder> <out dir>
      From the user's own copy, run by the converter: the era loading screen (three 911 generations) as the
      background, the game's red PORSCHE title, its crest logo and its Univers font. Never committed.
"""
from __future__ import annotations

import os
import random
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

VERSION = "v0.1 alpha"
AMBER = (255, 187, 0)       # the loading bar colour (0xffbb00)
RED = (200, 16, 30)
FONTS = ["C:/Windows/Fonts/arialbd.ttf", "C:/Windows/Fonts/ariblk.ttf",
         "/System/Library/Fonts/Supplemental/Arial Bold.ttf", "/Library/Fonts/Arial Bold.ttf",
         "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf"]


def sysfont(size: int, black: bool = False) -> ImageFont.ImageFont:
    order = FONTS[1:2] + FONTS if black else FONTS
    for f in order:
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


# ---------------------------------------------------------------------------------------------- own artwork
def brushed(w: int, h: int, seed: int = 5) -> Image.Image:
    """Dark graphite with horizontal brushed-metal grain and a soft light from the upper right."""
    rng = np.random.default_rng(seed)
    noise = ((rng.normal(0, 1, (h, w * 4)) * 18) + 128).clip(0, 255).astype(np.uint8)
    # squeezed 4:1 horizontally: the grain runs along x like brushed metal
    row = np.array(Image.fromarray(noise).resize((w, h), Image.BILINEAR).filter(ImageFilter.BoxBlur(1)), np.float32)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    light = np.exp(-(((xx - w * 0.78) / (w * 0.55)) ** 2 + ((yy - h * 0.05) / (h * 0.9)) ** 2))
    base = 16 + 38 * light + (row - 128) * 0.22
    rgb = np.stack([base * 0.96, base * 0.98, base * 1.04], -1)
    return Image.fromarray(rgb.clip(0, 255).astype(np.uint8), "RGB")


def shadowed(p: Image.Image, radius: float = 3.0, strength: int = 2) -> Image.Image:
    """p (RGBA) over a soft black shadow of itself, so the title reads over any background."""
    a = np.array(p)[..., 3]
    sh = Image.fromarray(np.minimum(255, a.astype(np.int32) * strength).astype(np.uint8)).filter(
        ImageFilter.GaussianBlur(radius))
    out = Image.new("RGBA", p.size, (0, 0, 0, 0))
    out.putalpha(sh.point(lambda v: min(255, int(v * 0.85))))
    out.alpha_composite(p)
    return out


def arcs(img: Image.Image, cx: float, cy: float, rs, color, width: int = 2) -> None:
    d = ImageDraw.Draw(img, "RGBA")
    for r, a0, a1, alpha in rs:
        d.arc([cx - r, cy - r, cx + r, cy + r], a0, a1, fill=color + (alpha,), width=width)


def release_images(out: str) -> None:
    os.makedirs(out, exist_ok=True)
    # PIC1: graphite, the era screens' ring of arcs (red inside, amber segment), a speed line
    w, h = 480, 272
    bg = brushed(w, h)
    glow = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    arcs(glow, 360, 150, [(150, 200, 340, 110), (118, 210, 330, 150), (182, 230, 300, 60)], RED, 2)
    arcs(glow, 360, 150, [(205, 250, 290, 200)], AMBER, 6)
    bg = Image.alpha_composite(bg.convert("RGBA"), glow.filter(ImageFilter.GaussianBlur(0.6)))
    d = ImageDraw.Draw(bg)
    d.rectangle([0, 238, w, 240], fill=AMBER)
    d.rectangle([0, 241, w, 241], fill=(90, 66, 0))
    bg.convert("RGB").save(os.path.join(out, "PIC1.PNG"))

    # PIC0: the name, left aligned like the XMB's title area
    p0 = Image.new("RGBA", (310, 180), (0, 0, 0, 0))
    d = ImageDraw.Draw(p0)
    d.text((8, 40), "NEED FOR SPEED", font=sysfont(20, True), fill=(235, 238, 242, 255))
    d.text((6, 62), "PORSCHE", font=sysfont(46, True), fill=RED + (255,))
    d.text((8, 114), "UNLEASHED", font=sysfont(22, True), fill=(235, 238, 242, 255))
    d.rectangle([8, 144, 120, 146], fill=AMBER + (255,))
    d.text((8, 152), "PSP port  " + VERSION, font=sysfont(13), fill=(190, 196, 205, 255))
    shadowed(p0).save(os.path.join(out, "PIC0.PNG"))

    # ICON0: brushed plate, red name bar, amber line
    ic = brushed(144, 80, 9).convert("RGBA")
    d = ImageDraw.Draw(ic)
    d.rectangle([0, 0, 143, 79], outline=(70, 74, 82, 255))
    d.text((8, 8), "NFS", font=sysfont(18, True), fill=(235, 238, 242, 255))
    d.text((8, 28), "PORSCHE", font=sysfont(22, True), fill=RED + (255,))
    d.rectangle([8, 58, 70, 59], fill=AMBER + (255,))
    d.text((8, 61), "PSP " + VERSION.split()[0], font=sysfont(11), fill=(200, 204, 212, 255))
    ic.convert("RGB").save(os.path.join(out, "ICON0.PNG"))


# ----------------------------------------------------------------------------------- from the user's game
def game_images(root: str, out: str) -> None:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import fe_data as F   # noqa: E402  (FSH and font readers)

    adir = F.find(root, "FEData", "Art")

    def era(k: int) -> Image.Image:
        tiles = [v for _k, v in F.fsh_shapes(F.load(os.path.join(adir, "era%d.fsh" % k)))]
        img = Image.new("RGB", (640, 480))
        i = 0
        for y, size in ((0, 32), (32, 64), (96, 128), (224, 128), (352, 128)):
            for x in range(0, 640, size):
                if i < len(tiles) and tiles[i] is not None:
                    img.paste(tiles[i].convert("RGB"), (x, y))
                i += 1
        return img

    def shape(name: str, k: int = 0) -> Image.Image:
        return [v for _k, v in F.fsh_shapes(F.load(os.path.join(adir, name))) if v is not None][k].convert("RGBA")

    fonts = F.load_fonts(root)
    os.makedirs(out, exist_ok=True)

    # PIC1: era 0 (three 911 generations), scaled to the width, the cars kept in view, darkened on the left where
    # the XMB lists its menu
    e = era(0).resize((480, 360), Image.LANCZOS).crop((0, 30, 480, 302))
    a = np.array(e, np.float32)
    xx = np.linspace(0, 1, 480, dtype=np.float32)[None, :, None]
    a *= 0.55 + 0.45 * np.clip(xx * 1.6, 0, 1)
    Image.fromarray(a.clip(0, 255).astype(np.uint8)).save(os.path.join(out, "PIC1.PNG"))

    # PIC0: NEED FOR SPEED (Univers), the red PORSCHE title, UNLEASHED, version line
    p0 = Image.new("RGBA", (310, 180), (0, 0, 0, 0))
    big, small = fonts.get("univers24b") or fonts.get("univers20b"), fonts.get("univers14b") or fonts.get("univers10b")
    if big:
        big.draw(p0, 10, 34, "NEED FOR SPEED", (240, 240, 240, 255))
    title = shape("porsche.fsh")
    title = title.resize((292, int(title.height * 292 / title.width)), Image.LANCZOS)
    p0.alpha_composite(title, (8, 66))
    if big:
        big.draw(p0, 10, 98, "UNLEASHED", (240, 240, 240, 255))
    ImageDraw.Draw(p0).rectangle([10, 136, 130, 137], fill=AMBER + (255,))
    if small:
        small.draw(p0, 10, 144, "PSP port  " + VERSION, (205, 205, 205, 255))
    shadowed(p0, 4.0, 3).save(os.path.join(out, "PIC0.PNG"))

    # ICON0: the three 911s from era 0, the crest logo on the left, the red title along the bottom
    ic = era(0).crop((60, 70, 520, 326)).resize((144, 80), Image.LANCZOS).convert("RGBA")
    shade = Image.new("RGBA", (144, 80), (0, 0, 0, 0))
    ImageDraw.Draw(shade).rectangle([0, 60, 144, 80], fill=(0, 0, 0, 170))
    ic = Image.alpha_composite(ic, shade)
    t = title.resize((130, int(title.height * 130 / title.width)), Image.LANCZOS)
    ic.alpha_composite(t, (7, 80 - t.height - 4))
    ic.convert("RGB").save(os.path.join(out, "ICON0.PNG"))


def web_images(src: str, out: str) -> None:
    os.makedirs(out, exist_ok=True)
    bg = Image.open(os.path.join(src, "c04.png")).convert("RGB")
    logo = Image.open(os.path.join(src, "c06.png")).convert("RGBA")
    p1 = bg.resize((484, 272), Image.LANCZOS).crop((2, 0, 482, 272)).filter(ImageFilter.UnsharpMask(1.2, 60, 2))
    a = np.array(p1, np.float32)
    x = np.linspace(0, 1, 480, dtype=np.float32)[None, :, None]
    a *= 0.45 + 0.55 * np.clip((x - 0.05) * 1.8, 0, 1)     # darker on the left, under the XMB's icons
    Image.fromarray(a.clip(0, 255).astype(np.uint8)).save(os.path.join(out, "PIC1.PNG"))
    p0 = Image.new("RGBA", (310, 180), (0, 0, 0, 0))
    p0.alpha_composite(logo.resize((300, logo.height * 300 // logo.width), Image.LANCZOS), (4, 4))
    ImageDraw.Draw(p0).text((14, 152), "PSP port  " + VERSION, font=sysfont(14), fill=(255, 255, 255, 255),
                            stroke_width=2, stroke_fill=(0, 0, 0, 200))
    p0.save(os.path.join(out, "PIC0.PNG"))
    ic = bg.crop((40, 10, 400, 210)).resize((144, 80), Image.LANCZOS).convert("RGBA")
    lg = logo.resize((92, logo.height * 92 // logo.width), Image.LANCZOS)
    ic.alpha_composite(lg, (144 - 92 - 2, 80 - lg.height))
    ic.convert("RGB").save(os.path.join(out, "ICON0.PNG"))


def main() -> None:
    if len(sys.argv) == 3 and sys.argv[1] == "--release":
        release_images(sys.argv[2])
    elif len(sys.argv) == 4 and sys.argv[1] == "--web":
        web_images(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 4 and sys.argv[1] == "--game":
        game_images(sys.argv[2], sys.argv[3])
    else:
        sys.exit(__doc__)
    print("xmb images ->", sys.argv[-1])


if __name__ == "__main__":
    random.seed(1)
    main()
