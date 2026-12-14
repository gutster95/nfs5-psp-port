"""Front-end data: the game's own layouts, strings, fonts and art, compiled for the PSP front end (fe.c).

The original front end is data-driven: `FEData/Layouts/*.lay` (640x480, one INI section per control),
`FEData/Locale/festrings.loc` (strings), `FEData/Art/*.ffn` (Univers bitmap fonts) and FSH art. This module
- reads layouts, strings and fonts,
- pre-renders the static graphics of each screen (pictures, gouraud boxes, rectangles, lines, the screen's
  background layout) into a 480x272 background,
- maps the dynamic controls (buttons, sliders, labels, accessor watches, lists ...) to PSP coordinates
  (x * 0.75, y * 272/480) with the original font closest to that scale,
- renders previews of how the PSP shows a screen (`--preview`).

Usage: python -I tools/fe_data.py NFS5 out_dir [--preview names|all]
"""
import os
import re
import struct
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_proto_data import fsh_shapes  # noqa: E402
from refpack import load, decompress  # noqa: E402

SX, SY = 480 / 640, 272 / 480
W, H = 480, 272

# original font -> font used on the PSP (closest to 0.6x height; the smallest original is 7b)
FONT_MAP = {
    'univers7b': 'univers7b', 'univers8b': 'univers7b', 'univers10b': 'univers7b',
    'univers11b': 'univers7b', 'universc11b': 'univers7b', 'universc11m': 'univers7b',
    'universc12b': 'univers7b', 'univers14b': 'univers8b', 'univers17b': 'univers10b',
    'univers20b': 'univers11b', 'univers24b': 'univers14b', 'univers45b': 'univers24b',
}
PSP_FONTS = sorted(set(FONT_MAP.values()))

# controls drawn into the static background
STATIC = {'NFS5.PICTURE', 'NFS5.GOURAUDBOX', 'NFS5.Rectangle', 'NFS5.OutlineRectangle',
          'NFS5.GLINTYLINE', 'NFS5.GlintyRectangle', 'NFS5.PANEL', 'NFS5.CAMERAPICTURE',
          'NFS5.POPUPCIRCLE', 'NFS5.ExtraCircle'}

# PopUp.ctr: one quarter (PopUp.fsh shape 0, 207x175) four times, flipped, at the control position (default 113,100)
POPUP_PARTS = ((0, 0, 0), (207, 0, 1), (0, 175, 2), (207, 175, 3))
# extracircle.ctr: the thin circle arc right of the menu and its foot, shapes 0..7 at fixed screen positions
EXTRA_PARTS = ((313, 99), (387, 115), (452, 147), (505, 211), (504, 275), (434, 339), (320, 413), (320, 414))


def find(root, *parts):
    """case-insensitive path lookup below root"""
    cur = root
    for p in parts:
        names = {n.lower(): n for n in os.listdir(cur)}
        if p.lower() not in names:
            return None
        cur = os.path.join(cur, names[p.lower()])
    return cur


# ------------------------------------------------------------------ strings
def load_strings(root, name='festrings.loc', language=0):
    """{id: text} from a LOCH string table (language 0 = English)"""
    d = load(find(root, 'FEData', 'Locale', name))
    assert d[:4] == b'LOCH', name
    index = struct.unpack_from('<I', d, 4)[0]
    count = struct.unpack_from('<I', d, index + 8)[0]
    chunk = struct.unpack_from('<I', d, 0x10 + language * 4)[0]
    out = {}
    for i in range(count):
        sid, slot = struct.unpack_from('<HH', d, index + 16 + i * 4)
        start = chunk + struct.unpack_from('<I', d, chunk + 16 + slot * 4)[0]
        end = d.index(b'\0', start)
        out[sid] = d[start:end].decode('cp1252')
    return out


# ------------------------------------------------------------------ fonts
class Font:
    def __init__(self, path):
        d = load(path)
        assert d[:4] == b'FNTF', path
        n = struct.unpack_from('<H', d, 0x0a)[0]
        self.line = d[0x12] - (d[0x12] & 0x80) * 2 + d[0x13] - (d[0x13] & 0x80) * 2
        atlas = struct.unpack_from('<I', d, 0x1c)[0]
        self.glyphs = {}
        for i in range(n):
            code, w, h, x, y, adv, xo, yo = struct.unpack_from('<HBBHHBbb', d, 0x20 + i * 11)
            self.glyphs[code] = (w, h, x, y, adv, xo, yo)
        assert d[atlas] == 0x7a
        aw, ah = struct.unpack_from('<HH', d, atlas + 4)
        packed = np.frombuffer(d, np.uint8, (aw * ah + 1) // 2, atlas + 16)
        a = np.stack([packed >> 4, packed & 15], axis=1).reshape(-1)[:aw * ah]
        self.alpha4 = a.reshape(ah, aw).astype(np.uint8)
        self.aw, self.ah = aw, ah
        # the height above the baseline: the y offset of 'A' plus its height
        g = self.glyphs.get(ord('A'))
        self.cap = g[1] if g else self.line

    def width(self, text):
        return sum(self.glyphs.get(ord(c), (0, 0, 0, 0, 0, 0, 0))[4] for c in text)

    def draw(self, img, x, y, text, color):
        """draws text with its line top at (x, y) onto an RGBA PIL image"""
        r, g, b, a = color
        for c in text:
            gl = self.glyphs.get(ord(c))
            if not gl:
                continue
            w, h, gx, gy, adv, xo, yo = gl
            if w and h:
                al = self.alpha4[gy:gy + h, gx:gx + w].astype(np.uint32) * 17 * a // 255
                tile = np.zeros((h, w, 4), np.uint8)
                tile[..., 0], tile[..., 1], tile[..., 2], tile[..., 3] = r, g, b, al
                img.alpha_composite(Image.fromarray(tile, 'RGBA'), (int(x + xo), int(y + yo)))
            x += adv


def load_fonts(root):
    fonts = {}
    for n in os.listdir(find(root, 'FEData', 'Art')):
        if n.lower().endswith('.ffn'):
            fonts[n[:-4].lower()] = Font(find(root, 'FEData', 'Art', n))
    return fonts


# ------------------------------------------------------------------ layouts
def read_lay(path):
    """[{key: value}] per section in file order (keys lower case)"""
    secs = []
    cur = None
    for line in open(path, encoding='latin-1'):
        line = line.strip()
        if re.match(r'\[section\.\d+\]', line):
            cur = {}
            secs.append(cur)
        elif cur is not None and '=' in line and not line.startswith(';'):
            k, v = line.split('=', 1)
            cur[k.strip().lower()] = v.strip()
    return secs


def ints(v, n=2):
    try:
        r = [int(x) for x in v.split(',')[:n]]
        return r + [0] * (n - len(r))
    except ValueError:
        return [0] * n


def argb(v, default=0xffffffff):
    try:
        c = int(v, 16) if v else default
    except ValueError:
        c = default
    return ((c >> 16) & 255, (c >> 8) & 255, c & 255, (c >> 24) & 255)


SCREEN_LAYOUTS = {'id_movieoval': 'ScreenMovieOval', 'id_fulloval': 'ScreenFullOval',
                  'id_darkoval': 'ScreenDarkOval', 'id_optionoval': 'ScreenOptionOval',
                  'id_optionovallite': 'ScreenOptionOvalLite', 'id_empty': 'screenempty',
                  'id_veryempty': 'screenveryempty'}


class Art:
    def __init__(self, root):
        self.root = root
        self.cache = {}

    def shape(self, name, index):
        key = name.lower()
        if key not in self.cache:
            p = find(self.root, 'FEData', 'Art', name) or find(self.root, 'FEData', name)
            self.cache[key] = fsh_shapes(load(p)) if p else []
        shapes = self.cache[key]
        if 0 <= index < len(shapes):
            return shapes[index][1]
        return None


def draw_static(img, c, art):
    """one static control onto the 640x480 RGBA canvas"""
    t = c.get('id', '')
    x, y = ints(c.get('pos', '0,0'))
    w, h = ints(c.get('size', '0,0'))
    if t == 'NFS5.PICTURE':
        try:
            im = art.shape(c.get('shapepathname', ''), int(c.get('shapeindex', '0') or 0))
        except ValueError:
            im = None
        if im is None:
            return
        f = int(c.get('flip', '0') or 0)
        if f & 1:
            im = im.transpose(Image.FLIP_LEFT_RIGHT)
        if f & 2:
            im = im.transpose(Image.FLIP_TOP_BOTTOM)
        img.alpha_composite(im, (x, y)) if -im.width < x < 640 and -im.height < y < 480 else None
    elif t == 'NFS5.POPUPCIRCLE':   # the translucent disc behind dialogs
        im = art.shape('PopUp.fsh', 0)
        if im is None:
            return
        if 'pos' not in c:
            x, y = 113, 100
        for dx, dy, f in POPUP_PARTS:
            q = im.transpose(Image.FLIP_LEFT_RIGHT) if f & 1 else im
            q = q.transpose(Image.FLIP_TOP_BOTTOM) if f & 2 else q
            img.alpha_composite(q, (x + dx, y + dy))
    elif t == 'NFS5.ExtraCircle':
        for i, (px, py) in enumerate(EXTRA_PARTS):
            im = art.shape('extracircle.fsh', i)
            if im is not None and px + im.width <= 640 and py + im.height <= 480:
                img.alpha_composite(im, (px, py))
    elif t == 'NFS5.CAMERAPICTURE':   # the picture is static; the selection outline is drawn at runtime
        im = art.shape('optart.fsh', int(c.get('picturenum', '0') or 0))
        if im is not None:
            img.alpha_composite(im, (x, y))
    elif t == 'NFS5.GOURAUDBOX':
        if w <= 0 or h <= 0:
            return
        cs = [np.array(argb(c.get(k)), np.float32) for k in ('cul', 'cur', 'cbl', 'cbr')]
        u = np.linspace(0, 1, w)[None, :, None]
        v = np.linspace(0, 1, h)[:, None, None]
        top = cs[0] * (1 - u) + cs[1] * u
        bot = cs[2] * (1 - u) + cs[3] * u
        a = (top * (1 - v) + bot * v).astype(np.uint8)
        img.alpha_composite(Image.fromarray(a, 'RGBA'), (x, y))
    elif t in ('NFS5.Rectangle', 'NFS5.PANEL'):
        if w > 0 and h > 0:
            img.alpha_composite(Image.new('RGBA', (w, h), argb(c.get('color'))), (x, y))
    elif t in ('NFS5.OutlineRectangle', 'NFS5.GlintyRectangle'):
        if w > 0 and h > 0:
            layer = Image.new('RGBA', img.size, (0, 0, 0, 0))
            ImageDraw.Draw(layer).rectangle([x, y, x + w - 1, y + h - 1], outline=argb(c.get('color')))
            img.alpha_composite(layer)
    elif t == 'NFS5.GLINTYLINE':
        if w > 0 and h > 0:
            img.alpha_composite(Image.new('RGBA', (w, h), argb(c.get('color'))), (x, y))


def screen_background(root, secs, art, layouts_dir):
    """640x480 RGBA of the static parts: screen layout first, then this layout's static controls. The original
    draws a layout's controls last to first (the big background panels end the files; e.g. createplayer's driver
    pictures come before the panel behind them, firstlicense's player picture before the licence card)."""
    img = Image.new('RGBA', (640, 480), (0, 0, 0, 0))
    scr = secs[0].get('screen', '').lower() if secs else ''
    if scr in SCREEN_LAYOUTS:
        p = find(layouts_dir, SCREEN_LAYOUTS[scr] + '.lay')
        if p:
            for c in read_lay(p)[:0:-1]:
                if c.get('id') in STATIC:
                    draw_static(img, c, art)
    for c in secs[:0:-1]:
        if c.get('id') in STATIC and not button_tick(c, secs):
            draw_static(img, c, art)
    return img


BUTTONS = {'NFS5.GOTOBUTTON', 'NFS5.ComboBoxSlider', 'NFS5.ColorBox', 'NFS5.TABBUTTON', 'NFS5.CARSETTINGBUTTON',
           'NFS5.CheckBox'}


def button_tick(c, secs):
    """A thin vertical line ending at a button's top or bottom edge (the little connector ticks under OK / DONE
    buttons): left out on the PSP (user request 2026-12-14; the buttons' stems are not drawn either)."""
    if c.get('id') not in ('NFS5.Rectangle', 'NFS5.GLINTYLINE', 'NFS5.PANEL'):
        return False
    x, y = ints(c.get('pos', '0,0'))
    w, h = ints(c.get('size', '0,0'))
    if w > 2 or h < 4:
        return False
    for b in secs[1:]:
        if b.get('id') not in BUTTONS:
            continue
        bx, by = ints(b.get('pos', '0,0'))
        bw = ints(b.get('width', '0'), 1)[0] or ints(b.get('size', '0,0'))[0]
        bh = ints(b.get('height', '0'), 1)[0] or ints(b.get('size', '0,0'))[1]
        if bx - 2 <= x <= bx + bw + 2 and (abs(y - (by + bh)) <= 3 or abs(y + h - by) <= 3):
            return True
    return False


# ------------------------------------------------------------------ preview
def fe_font(name):
    return FONT_MAP.get(name.lower().replace('.ffn', ''), 'univers7b')


def preview(root, name, strings, fonts, art, out_png):
    ldir = find(root, 'FEData', 'Layouts')
    secs = read_lay(find(ldir, name + '.lay'))
    bg = screen_background(root, secs, art, ldir)
    room = secs[0].get('room', '').upper()
    base = Image.new('RGBA', (640, 480), (40, 40, 44, 255) if room not in ('', 'ID_NONE') else (0, 0, 0, 255))
    base.alpha_composite(bg)
    img = base.resize((W, H), Image.LANCZOS)

    def text(x, y, s, font, color, align=0):
        f = fonts[font]
        px, py = x * SX, y * SY
        tw = f.width(s)
        if align == 2:
            px -= tw
        elif align == 1:
            px -= tw / 2
        f.draw(img, px, py, s, color)

    for c in secs[1:]:
        t = c.get('id', '')
        x, y = ints(c.get('pos', '0,0'))
        sid = c.get('stringid', '')
        s = strings.get(int(sid), '') if sid.isdigit() else ''
        if t == 'REAL.LABEL' or t == 'NFS5.NonLocalizedLabel':
            text(x, y, s, fe_font(c.get('fontpathname', '')), argb(c.get('forecolor')), int(c.get('align', '0') or 0))
        elif t == 'NFS5.HEADER':
            text(632, 12, s.upper(), 'univers10b', (255, 255, 255, 255), 2)
        elif t in ('NFS5.GOTOBUTTON', 'NFS5.ComboBoxSlider', 'NFS5.TABBUTTON'):
            w, h = ints(f"{c.get('width', '162')},{c.get('height', '18')}")
            col = argb(c.get('maincolor'), 0xffbc0000)
            d = ImageDraw.Draw(img)
            d.rectangle([x * SX, y * SY, (x + w) * SX, (y + h) * SY], outline=(255, 255, 255, 90))
            label = s
            if t == 'NFS5.ComboBoxSlider':
                label = f"{s}: <{c.get('accessor', '')}>"
            text(x + 6, y + 3, label, 'univers7b', col if t != 'NFS5.ComboBoxSlider' else (20, 20, 20, 255))
        elif t in ('NFS5.AccessorWatch', 'NFS5.WORDWRAPACCESSORWATCH'):
            text(x, y, '<' + c.get('accessor', '') + '>', fe_font(c.get('fontpathname', '')),
                 argb(c.get('forecolor')), int(c.get('align', '0') or 0))
        elif t in ('NFS5.3DCAR', 'NFS5.ListBox', 'NFS5.CarLogo'):
            w, h = ints(c.get('size', '0,0'))
            ImageDraw.Draw(img).rectangle([x * SX, y * SY, (x + w) * SX, (y + h) * SY], outline=(0, 200, 255, 160))
            text(x + 2, y + 2, t.split('.')[-1], 'univers7b', (0, 200, 255, 200))
    img.convert('RGB').save(out_png)


# ------------------------------------------------------------------ compile
# control types of the compiled layout (keep in sync with fe.c)
CT = {'REAL.LABEL': 1, 'NFS5.NonLocalizedLabel': 1, 'NFS5.HEADER': 2, 'NFS5.SUBHEADER': 3, 'NFS5.GOTOBUTTON': 4,
      'NFS5.ComboBoxSlider': 5, 'NFS5.ColorBox': 6, 'NFS5.AccessorWatch': 7, 'NFS5.WORDWRAPACCESSORWATCH': 8,
      'NFS5.WORDWRAPCONTROL': 9, 'NFS5.ListBox': 10, 'NFS5.3DCAR': 11, 'NFS5.CarLogo': 12,
      'NFS5.GouraudIndicatorBar': 13, 'NFS5.BOTTOMBARBUTTON': 14, 'NFS5.CheckBox': 15, 'NFS5.TABBUTTON': 16,
      'NFS5.CARSETTINGBUTTON': 17, 'NFS5.CarSettingSlider': 18, 'NFS5.GRAPHICTABBUTTON': 16,
      'NFS5.GraphicsComboBoxSlider': 5, 'NFS5.INPUTBOX': 19, 'NFS5.RADIOGROUP': 20, 'NFS5.BEVELEDOPTIONBOX': 21,
      'NFS5.PLAYERDRIVERPICTURE': 22, 'NFS5.FACTORYPIC': 23, 'NFS5.ShowcasePicture': 24,
      'NFS5.ANIMSHOWCASEPICTURE': 24, 'NFS5.ChroniclePicture': 25, 'NFS5.ChroniclePictureIcon': 26,
      'NFS5.CHRONICLESLIDER': 27, 'NFS5.FACTORYMAP': 28, 'NFS5.BADGE': 29, 'NFS5.MINIBADGE': 29,
      'NFS5.PRIZERACEMAP': 30, 'NFS5.TrackSmall2dSpline': 31, 'NFS5.KNOCKOUTTRACKLIST': 32,
      'NFS5.CAMERAPICTURE': 33, 'NFS5.CAMERASELECT': 34, 'NFS5.CONTROLLERSETUP': 35, 'NFS5.DEADZONE': 36,
      'NFS5.MOVIEBOX': 37, 'NFS5.MOVIECIRCLE': 37,
      'NFS5.AnimatingPicture': 40, 'NFS5.PLAYERPICTURE': 22, 'NFS5.MINIPLAYERPICTURE': 22, 'NFS5.HUD': 41,
      'NFS5.ChronicleMainBoxControl': 42}
FONT_IDS = {n: i for i, n in enumerate(PSP_FONTS)}
CTL = struct.Struct('<BBBBhhhhiiIII4h48s32s24s')   # 144 bytes


def color_u32(v, default):
    r, g, b, a = argb(v, default)
    return r | g << 8 | b << 16 | a << 24   # GE ABGR


def fill_bar(rec, recs):
    f = list(CTL.unpack(rec))
    if f[0] != 13 or f[-3].rstrip(b'\0'):
        return rec
    best, bd = None, 1 << 30
    for o in recs:
        g = CTL.unpack(o)
        if g[0] == 7 and abs(g[5] - f[5]) <= 4 and g[-3].rstrip(b'\0') and abs(g[4] - f[4]) < bd:
            best, bd = g[-3], abs(g[4] - f[4])
    if best is not None:
        f[-3] = best
    return CTL.pack(*f)


def inline_panels(ldir, secs):
    """A visible PANEL that is not a tab container (e.g. carsetup's gearratio.lay) shows its layout's controls
    in place, offset by the panel position; its colour is only an editor marker."""
    if not secs:
        return secs
    out = [secs[0]]
    for c in secs[1:]:
        f = c.get('filename', '')
        if c.get('id') == 'NFS5.PANEL' and f.lower().endswith('.lay') and 'tab' not in f.lower():
            if c.get('state', 'normal') == 'hidden':
                continue
            sub = read_lay(find(ldir, f))
            if sub:
                px, py = ints(c.get('pos', '0,0'))
                for d in sub[1:]:
                    d = dict(d)
                    x, y = ints(d.get('pos', '0,0'))
                    d['pos'] = '%d,%d' % (x + px, y + py)
                    out.append(d)
                continue
        out.append(c)
    return out


# buttons that have no function in the port and are left out (multiplayer is not ported)
DROP_CALLBACKS = {'SETTYPEMULTIPLAYER'}


def drop_buttons(secs):
    """Leaves out the DROP_CALLBACKS buttons. A button hangs on a stem (stemleft/rightheight, drawn up from its top
    edge) from the button above it; stems that ended in a dropped button are lengthened to the next button above."""
    def rect(c):
        x, y = ints(c.get('pos', '0,0'))
        w = ints(c.get('width', '162'), 1)[0]
        h = ints(c.get('height', '18'), 1)[0]
        return x, y, w, h
    gone = [c for c in secs[1:] if c.get('callback', '') in DROP_CALLBACKS]
    if not gone:
        return secs
    keep = [secs[0]] + [c for c in secs[1:] if c not in gone]
    buttons = [c for c in keep[1:] if c.get('id') in ('NFS5.GOTOBUTTON', 'NFS5.ComboBoxSlider', 'NFS5.TABBUTTON')]
    for c in buttons:
        x, y, w, h = rect(c)
        for key, sx in (('stemleftheight', x), ('stemrightheight', x + w - 1)):
            st = ints(c.get(key, '0'), 1)[0]
            if st <= 0:
                continue
            top = y - st
            if not any(rect(g)[0] <= sx < rect(g)[0] + rect(g)[2] and rect(g)[1] <= top <= rect(g)[1] + rect(g)[3] + 2
                       for g in gone):
                continue
            above = [rect(b)[1] + rect(b)[3] for b in buttons if b is not c and
                     rect(b)[0] <= sx < rect(b)[0] + rect(b)[2] and rect(b)[1] + rect(b)[3] <= y]
            if above:
                c[key] = str(y - max(above))
    return keep


_TEXT_CTX = {}   # build_fe: 'strings', 'fonts' (PSP font name -> Font) for contrast_fix


def _lum(rgb):
    c = np.asarray(rgb, np.float32) / 255
    c = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    return float(0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2])


def contrast_fix(rec, recs, bg, room):
    """Text on the PSP is smaller than on the PC and some original colours were already weak (black on a gradient
    that fades into black, grey on beige): where the background under a label / watch is known (opaque, no 3D room
    or button below it) and the contrast ratio is below 4.5, the text moves towards black or white (whichever reads better) until it reaches it."""
    f = list(CTL.unpack(rec))
    t, font, align, x, y, w, hh, sid, col = f[0], f[1], f[2], f[4], f[5], f[6], f[7], f[8], f[10]
    if t not in (1, 7, 8, 9) or not _TEXT_CTX:
        return rec
    fnt = _TEXT_CTX['fonts'].get(PSP_FONTS[font])
    if t == 1:
        text = _TEXT_CTX['strings'].get(sid, '') if sid >= 0 else f[-3].rstrip(b'\0').decode('latin-1')
        tw = fnt.width(text) if fnt else 5 * len(text)
    else:
        tw = w if t in (8, 9) else 40
    th = hh if t in (8, 9) and hh > 0 else (fnt.line if fnt else 10)
    if tw <= 0:
        return rec
    x0 = x - tw if align == 2 else x - tw // 2 if align == 1 else x
    x0, x1, y0, y1 = max(0, x0), min(W, x0 + tw), max(0, y), min(H, y + th)
    if x1 - x0 < 3 or y1 - y0 < 3:
        return rec
    for o in recs:   # text on a button / bar / list / picture: its colour belongs to that control
        g = CTL.unpack(o)
        if g[0] not in (1, 2, 3, 7, 8, 9) and g[6] > 0 and g[7] > 0 and g[4] < x1 and g[4] + g[6] > x0 and g[5] < y1 and g[5] + g[7] > y0:
            return rec
    reg = bg[y0:y1, x0:x1].astype(np.float32)
    al = reg[..., 3] / 255
    if room and (al < 0.8).mean() > 0.1:
        return rec
    rgb = (reg[..., :3] * (al[..., None] if not room else 1)).reshape(-1, 3).mean(0)
    lb = _lum(rgb)
    ca = (col >> 24) / 255   # translucent text (showcase labels 0x99000000) shows the background through
    crgb = np.array([col & 255, (col >> 8) & 255, (col >> 16) & 255], np.float64)
    lt = _lum(crgb * ca + rgb * (1 - ca))
    ratio = (max(lb, lt) + 0.05) / (min(lb, lt) + 0.05)
    if ratio >= 4.5:
        return rec
    lt = _lum(crgb)
    if (max(lb, lt) + 0.05) / (min(lb, lt) + 0.05) >= 4.5:   # opaque is enough
        f[10] = col | 0xff000000
        return CTL.pack(*f)
    col |= 0xff000000
    # towards black or white, whichever reads better, only as far as needed (keeps the original's hue)
    white = (1.05) / (lb + 0.05)
    black = (lb + 0.05) / 0.05
    goal = np.array([255.0] * 3 if white >= black else [0.0] * 3)
    c = np.array([col & 255, (col >> 8) & 255, (col >> 16) & 255], np.float64)
    for k in range(1, 11):
        m = c + (goal - c) * k / 10
        lt = _lum(m)
        if (max(lb, lt) + 0.05) / (min(lb, lt) + 0.05) >= 4.5:
            break
    m = np.round(m).astype(int)
    f[10] = (col & 0xff000000) | int(m[0]) | int(m[1]) << 8 | int(m[2]) << 16
    if os.environ.get('FE_DEBUG'):
        print('contrast', t, sid, _TEXT_CTX['strings'].get(sid, f[-3][:20]), hex(col), '->', hex(f[10]), 'ratio %.2f' % ratio)
    return CTL.pack(*f)


def _cap(f):
    """(top, height) of the capitals of a font ('L')"""
    g = f.glyphs.get(ord('L')) if f else None
    return (g[6], g[1]) if g else (1, 7)


def text_y(y, pcfont):
    """PSP y of a label / watch: our font is relatively about twice as tall as the PC's, so the text is placed with
    its capitals centred where the original's were (top-aligned it sat 2..3 px low, on the line below)."""
    if not _TEXT_CTX:
        return round(y * SY)
    name = pcfont.lower().replace('.ffn', '')
    t0, h0 = _cap(_TEXT_CTX['pcfonts'].get(name))
    t1, h1 = _cap(_TEXT_CTX['fonts'].get(fe_font(name)))
    return round((y + t0 + h0 / 2) * SY - (t1 + h1 / 2))


def _text_span(g):
    """x extent (PSP pixels) of a label / watch record; watches: their box"""
    t, align, x, y, w = g[0], g[2], g[4], g[5], g[6]
    if t == 1:
        fnt = _TEXT_CTX['fonts'].get(PSP_FONTS[g[1]]) if _TEXT_CTX else None
        text = _TEXT_CTX['strings'].get(g[8], '') if g[8] >= 0 else g[-3].rstrip(b'\0').decode('latin-1')
        tw = fnt.width(text) if fnt else 5 * len(text)
    else:
        tw = 0
    return (x - tw if align == 2 else x - tw // 2 if align == 1 else x), tw


def label_room(recs):
    """ex[3] of labels and watches = the room to the next control or text on their row (fe.c squeezes text that
    is wider: our smallest font is wider than the PC's condensed Univers). 0 = no neighbour."""
    out = []
    for r in recs:
        f = list(CTL.unpack(r))
        if f[0] not in (1, 7):
            out.append(r)
            continue
        x, y, align = f[4], f[5], f[2]
        left, right = 2, W - 2
        for o in recs:
            if o is r:
                continue
            g = CTL.unpack(o)
            if g[0] in (2, 3, 8, 9, 10, 11, 12, 37) or (g[0] not in (1, 7) and (g[6] <= 0 or g[7] <= 0)):
                continue
            if g[0] in (1, 7):
                gx, gw = _text_span(g)
                if g[0] == 7 and g[2] != 0:
                    continue   # a watch's own text extent is not known; only left-aligned ones start at x
                gy0, gy1 = g[5], g[5] + 9
            else:
                gx, gw, gy0, gy1 = g[4], g[6], g[5], g[5] + g[7]
            if min(gy1, y + 9) - max(gy0, y) < 3:
                continue
            if gx > x + 1:
                right = min(right, gx - 3)
            elif gx + gw < x - 1 and gw > 0:
                left = max(left, gx + gw + 3)
        room = right - x if align == 0 else x - left if align == 2 else 2 * min(x - left, right - x)
        f[16] = max(1, room) if room < W - 4 else 0   # ex[3]
        out.append(CTL.pack(*f))
    return out


def compile_used_views(root, art, out_dir):
    """usedcars.lay holds two views at one place: the damage panel (UsedCarDamage, shown) with the PARTS / UPGRADES
    button, and the parts panel (UsedCarParts, hidden) with the part list and the DAMAGE button; SHOWPARTS /
    SHOWDAMAGE swap them. -> usedcars (damage view) and usedcarsp (parts view)."""
    ldir = find(root, 'FEData', 'Layouts')
    secs = read_lay(find(ldir, 'usedcars.lay'))
    if not secs:
        return 0
    for view, name in ((0, 'usedcars'), (1, 'usedcarsp')):
        v = [secs[0]]
        for c in secs[1:]:
            f = c.get('filename', '').lower()
            if c.get('callback') == ('SHOWPARTS' if view else 'SHOWDAMAGE'):
                continue
            if not view and c.get('accessor') == 'Parts.UsedDamageList':
                continue
            if f in ('usedcardamage.lay', 'usedcarparts.lay'):
                c = dict(c, state='normal' if (f == 'usedcarparts.lay') == bool(view) else 'hidden')
            v.append(c)
        compile_layout(root, name, art, out_dir, secs=inline_panels(ldir, v))
    return 1


ICON_SETS = {'weeicons.fsh': 1, 'spinarrw.fsh': 2}   # icon buttons: fe/icon/<set>_<frame>.img


def compile_layout(root, name, art, out_dir, secs=None, page=False):
    ldir = find(root, 'FEData', 'Layouts')
    if secs is None:
        secs = inline_panels(ldir, read_lay(find(ldir, name + '.lay')))
    if not secs:
        return
    secs = drop_buttons(secs)
    h = secs[0]
    if h.get('screen', '').upper() == 'ID_MOVIEOVAL' and h.get('room', '').upper() == 'ID_NONE':
        # the movie oval screens reached from the main menu (single player, load replay, profiles): room ID_NONE
        # keeps the room shown before and the same screen frame keeps its film, so the garage and the demo loop of
        # GameSetup go on behind them (user's PC original); the oval rim pictures and the MOVIECIRCLE are added
        gs = read_lay(find(ldir, 'GameSetup.lay'))
        keep = [c for c in gs[1:] if c.get('id') == 'NFS5.MOVIECIRCLE' or
                (c.get('id') == 'NFS5.PICTURE' and c.get('shapepathname', '').lower() == 'movieoval.fsh')]
        h = dict(h, room='ID_GARAGE')
        secs = [h] + secs[1:] + keep
    bg = screen_background(root, secs, art, ldir).resize((W, H), Image.LANCZOS)
    a = np.array(bg)
    recs = []
    for c in secs[1:]:
        t = CT.get(c.get('id', ''))
        if not t:
            continue
        x, y = ints(c.get('pos', '0,0'))
        w, hh = ints(c.get('size', '0,0'))
        if c.get('width'):
            w = ints(c.get('width'), 1)[0]
        if c.get('height'):
            hh = ints(c.get('height'), 1)[0]
        if t == 10 and not hh:   # list boxes give their height as the selection box maximum
            v = c.get('selectionboxmaxheight', '')
            hh = int(v) if v.isdigit() else 100
        if t == 18 and c.get('width'):
            w, hh = ints(c['width'], 1)[0], ints(c.get('height', '11'), 1)[0]
        sid = c.get('stringid', '')
        sid = int(sid) if sid.lstrip('-').isdigit() else -1
        if t == 1 and c.get('id') == 'NFS5.NonLocalizedLabel':
            sid = -1
        ht = c.get('helptext', '')
        ht = int(ht) if ht.isdigit() else 0
        font = FONT_IDS[fe_font(c.get('fontpathname', c.get('fontpath', 'univers7b')))]
        try:
            align = int(c.get('align', '0') or 0)
        except ValueError:
            align = 0
        flags = 0
        try:
            medium = int(c.get('medium', '0') or 0)
        except ValueError:
            medium = 0
        if t == 2:
            x, y = 6, 4
        if t == 3:
            x, y = (x, y) if c.get('pos') else (6, 30)
        c0 = color_u32(c.get('forecolor', c.get('maincolor', c.get('regcolor', c.get('textcolor', c.get('c0'))))), 0xffbc0000 if t in (4, 5, 6, 35) else 0xffffffff)
        if t == 32:   # knockout track list: its translucent panel (KNOCKOUTTRACKLIST color)
            c0 = color_u32(c.get('color'), 0x80fedd81)
        c1 = color_u32(c.get('hovercolor', c.get('highlightcolorhover', c.get('c50'))), 0xffffbb00)
        c2 = color_u32(c.get('disabledcolor', c.get('highlightcolorselected', c.get('c100'))), 0x30ff0000)
        ex = [0, 0, 0, 0]
        for i, k in enumerate(('stemleftheight', 'stemrightheight', 'selectionboxmaxheight', 'step')):
            v = c.get(k, '')
            ex[i] = int(v) if v.lstrip('-').isdigit() else 0
        if t == 17:   # car setting button: icons
            ex = [int(c.get(k, '0') or 0) if (c.get(k, '0') or '0').lstrip('-').isdigit() else 0
                  for k in ('nonselindex', 'selindex', 'seldownindex', 'step')]
        if t in (22, 23, 24, 25, 26, 33, 40):
            ex[0] = int(c.get('shapeindex', '0') or 0) if (c.get('shapeindex', '0') or '0').isdigit() else 0
        if t == 22:   # player picture: ex[0] = ALLdrivr shape of a driver choice (createplayer), ex[1] = 1 choice
            ch = c.get('id') == 'NFS5.PLAYERDRIVERPICTURE'
            v = c.get('ournumber', '')
            ex[0], ex[1] = (int(v) if ch and v.isdigit() else 0), int(ch)
            if c.get('id') != 'NFS5.MINIPLAYERPICTURE':   # the mini one keeps its size (16 x 19)
                w, hh = 54, 64
        if t == 29:   # licence badge: the card (245 x 132); MINIBADGE (0x4cf610) = the card alone stretched to its size
            if c.get('id') == 'NFS5.MINIBADGE':
                ex[0] = 1
            else:
                w, hh = 245, 132
        if t == 26:   # chronicle picture icon: its item number
            v = c.get('number', '')
            ex[0] = int(v) if v.isdigit() else 0
        if t == 24:   # showcase picture: shape number of the car's showcase FSH (-1 = the animated one)
            v = c.get('number', '')
            ex[0] = int(v) if v.isdigit() else -1
        text = c.get('text', '') if t == 1 and sid < 0 else ''
        acc = c.get('accessor', c.get('boolaccessor', '')) or text
        if t == 14 and c.get('shapepathname', '').lower() in ICON_SETS and c.get('posx', '').isdigit():
            # icon button (BottomBarButton.ctr at posx/posy): CD player transport (weeicons), spin arrows (SPINArrw);
            # ex = start frame, end frame (animated over 128 ticks), hover frame, icon set | flip << 4
            x, y = int(c['posx']), int(c.get('posy', '0') or 0)
            num = lambda k: int(c.get(k, '0') or 0) if (c.get(k, '0') or '0').isdigit() else 0
            ex = [num('startframe'), num('endframe') or num('startframe'), num('hoverstartframe'),
                  ICON_SETS[c['shapepathname'].lower()] | (num('flip') & 1) << 4]
            im = art.shape(c['shapepathname'], ex[0])
            w, hh = (im.width, im.height) if im is not None else (40, 20)
        if t == 12:   # car logo: shows the car of the screen's 3D car (CarCompare1 = the left one); none = none
            cars = [o.get('accessor', '') for o in secs[1:] if o.get('id') == 'NFS5.3DCAR']
            src = c.get('othersource', '')
            if src == 'CarCompare1':
                acc = 'CarCompare.Data'
            elif acc not in cars:
                acc = cars[0] if cars else (acc if src != 'Chron' else '')
            hh = 20   # CarLogo.ctr part.area 1 x 20: the logo is centred on that height
        if t == 33:   # camera picture (optart.fsh shape picturenum, baked into the background): camera view k
            k = int(c.get('picturenum', '0') or 0)
            ex[0], acc = k, 'CamPic(%d)' % k
            w, hh = 127, 96
        if t == 34:   # camera select: player camera slot accessornum (Camera.1..4)
            k = int(c.get('accessornum', '0') or 0)
            ex[0], acc = k, 'CamSel(%d)' % k
            w, hh = int(c.get('width', '36') or 36), int(c.get('height', '18') or 18)
        if t == 37:   # movie box / circle: film source (FEMovieBox 0x4cd190), sound on, circle
            acc = 'Movie(%s)' % c.get('othersource', '')
            ex[0] = 1 if c.get('audio', '0') == '1' else 0
            ex[1] = 1 if c.get('id', '').upper() == 'NFS5.MOVIECIRCLE' else 0
            col = c.get('color', '')   # ex[2] = alpha of the layout colour (GameSetup 0x80FFffff)
            ex[2] = int(col, 16) >> 24 if col.lower().startswith('0x') else 0
        flags = medium & 7
        if c.get('id') == 'NFS5.GRAPHICTABBUTTON':
            # option tab drawn as a tabs.fsh wedge (fe/tabs<k>.img): open tab = selectedshape, cursor = hovershape,
            # flipit mirrors it; ex[3] = the label's centre x on the PSP (the middle of the wedge's top edge +
            # textoffsetx), the label's top at y + textoffsety
            sel, hov = int(c.get('selectedshape', '0') or 0), int(c.get('hovershape', '0') or 0)
            flip = int(c.get('flipit', '0') or 0)
            im = art.shape('tabs.fsh', sel)
            al = np.array(im.convert('RGBA'))[..., 3]
            row = np.nonzero(al[min(al.shape[0] - 1, 8)] > 0)[0]
            mid = (row[0] + row[-1]) / 2 if len(row) else im.width / 2
            if flip:
                mid = im.width - mid
            to = c.get('textoffsetx', '0') or '0'
            tx = x + mid + (int(to) if to.lstrip('-').isdigit() else 0)
            w, hh = im.width, im.height
            ex = [sel, hov, flip, round(tx * SX)]
            flags |= 0x40
        # transition on (FEControl 0x4c7550, keywords 0x5d83dc..: same 1, left 2, right 4, top 8, bottom 0x10,
        # fade 0x20): bits 3..5 = 1 fade, 2 left, 3 right, 4 top, 5 bottom
        flags |= {'FADE': 1, 'LEFT': 2, 'RIGHT': 3, 'TOP': 4, 'BOTTOM': 5}.get(c.get('transon', '').strip().upper(), 0) << 3
        cb = c.get('callback', '')
        if not cb and not c.get('destination', '') and c.get('name', '') in ('ID_CREDSFWD', 'ID_CREDSBACK'):
            cb = c['name'][3:]   # credits.lay: the buttons are found by name (FECreditsCallBackList)
        py = round(y * SY)
        px = round(x * SX)
        pcf = c.get('fontpathname', '').lower().replace('.ffn', '')
        if t == 1 and align == 0 and pcf in ('univers17b', 'univers20b', 'univers24b') and _TEXT_CTX:
            # big titles ("s i n g l e   p l a y e r" ends at the vertical line at x 314): keep the original's right
            # end, our smaller font is narrower
            txt = _TEXT_CTX['strings'].get(sid, '') if sid >= 0 else ''
            pf, of = _TEXT_CTX['pcfonts'].get(pcf), _TEXT_CTX['fonts'].get(fe_font(pcf))
            if txt and pf and of:
                px = round((x + pf.width(txt)) * SX) - of.width(txt)
        if t in (1, 7):
            py = text_y(y, c.get('fontpathname', c.get('fontpath', 'univers7b')))
        recs.append(CTL.pack(t, font, align, flags, px, py, round(w * SX), round(hh * SY),
                             sid, ht, c0, c1, c2, *ex, acc.encode('latin-1')[:47], cb.encode('latin-1')[:31],
                             c.get('destination', '').replace('.lay', '').encode('latin-1')[:23]))
    # indicator bars without an accessor (car compare) show the value of the watch on their row
    recs = [fill_bar(r, recs) for r in recs]
    recs = [contrast_fix(r, recs, a, h.get('room', '').upper() not in ('', 'ID_NONE')) for r in recs]
    recs = label_room(recs)
    music = h.get('musicfile', '')
    flags = (1 if a[..., 3].any() else 0) | (2 if h.get('canplaygame', '0') not in ('', '0') else 0) | (4 if page else 0)
    hdr = struct.pack('<4sHH16s16s24s', b'NF5Y', len(recs), flags,
                      h.get('room', '').encode()[:15], music.encode()[:15], h.get('callbacklist', '').encode()[:23])
    with open(os.path.join(out_dir, name.lower() + '.lyt'), 'wb') as f:
        f.write(hdr + b''.join(recs))
    write_image(a, os.path.join(out_dir, name.lower() + '.bg'))


def write_image(a, path, quant=True):
    """`NF5I` u16 w, h, buffer width, flags(1 = 8-bit + palette, 0 = 32-bit) + palette + pixels (unswizzled)"""
    h, w = a.shape[:2]
    bw = max(16, 1 << (w - 1).bit_length()) if w > 16 else 16
    bw = (w + 15) // 16 * 16
    img = Image.fromarray(a, 'RGBA')
    if quant:
        q = img.quantize(256, method=Image.FASTOCTREE, dither=Image.NONE)
        pal = np.array(q.getpalette('RGBA') or [], np.uint8).reshape(-1, 4)
        pal = np.concatenate([pal, np.zeros((256 - len(pal), 4), np.uint8)])[:256]
        idx = np.zeros((h, bw), np.uint8)
        idx[:, :w] = np.array(q)
        data = struct.pack('<4sHHHH', b'NF5I', w, h, bw, 1) + pal.tobytes() + idx.tobytes()
    else:
        px = np.zeros((h, bw, 4), np.uint8)
        px[:, :w] = a
        data = struct.pack('<4sHHHH', b'NF5I', w, h, bw, 0) + px.tobytes()
    with open(path, 'wb') as f:
        f.write(data)


HUD_STR = 100000   # proto/src/race.h


def write_strings(strings, path):
    ids = sorted(strings)
    blob = b''
    offs = []
    for i in ids:
        offs.append(len(blob))
        blob += strings[i].encode('cp1252', 'replace') + b'\0'
    with open(path, 'wb') as f:
        f.write(struct.pack('<4sI', b'NF5S', len(ids)))
        f.write(b''.join(struct.pack('<II', i, o) for i, o in zip(ids, offs)))
        f.write(blob)


def tighten(glyphs):
    """univers7b stands in for the condensed button fonts (UniversC11b at 0.75 x) and its own tracking makes text
    ~16 % wider than the original boxes allow: one pixel less advance per glyph (not below the glyph width; the
    space keeps its width)"""
    return {k: (w, h, x, y, adv if k == 32 else max(w, adv - 1), xo, yo)
            for k, (w, h, x, y, adv, xo, yo) in glyphs.items()}


def write_font(f, path):
    """`NF5F` u16 atlas w, h, buffer width (pow2 >= 32), line, cap, pad + 256 glyphs <BBHHBbbx> (10 B) + T4 atlas"""
    if os.path.basename(path) == 'univers7b.fnt':
        f.glyphs = tighten(f.glyphs)
    tw = max(32, 1 << (f.aw - 1).bit_length())
    th = max(8, 1 << (f.ah - 1).bit_length())
    a = np.zeros((th, tw), np.uint8)
    a[:f.ah, :f.aw] = f.alpha4
    packed = (a[:, 0::2] | (a[:, 1::2] << 4)).astype(np.uint8)   # T4: low nibble = left pixel
    gl = b''
    for code in range(256):
        g = f.glyphs.get(code)
        gl += struct.pack('<BBHHBbbx', *(g if g else (0, 0, 0, 0, 0, 0, 0)))
    with open(path, 'wb') as fh:
        fh.write(struct.pack('<4sHHHhhh', b'NF5F', tw, th, tw, f.line, f.cap, 0) + gl + packed.tobytes())


def build_fe(root, out):
    os.makedirs(os.path.join(out, 'lay'), exist_ok=True)
    strings = load_strings(root)
    # the in-race strings (hud.loc: pause menu, race summary ...) at HUD_STR (race.h) + id
    strings.update({HUD_STR + k: v for k, v in load_strings(root, 'hud.loc').items()})
    write_strings(strings, os.path.join(out, 'strings.str'))
    # the game's catalogues, read by fe_game.c / career.c at their original offsets
    for n in ('nfs5.car', 'nfs5.trk', 'nfs5.trn', 'nfs5.fac', 'nfs5.prt', 'nfs5.per'):
        with open(os.path.join(out, n), 'wb') as f:
            f.write(load(find(root, 'FEData', 'Data', n)))
    # Factory Driver mission pictures (FEData/Factory/<code>.fsh, one 256x192 shape) -> factory/<code>.img
    os.makedirs(os.path.join(out, 'factory'), exist_ok=True)
    fdir = find(root, 'FEData', 'Factory')
    for fn in sorted(os.listdir(fdir)):
        if fn.lower().endswith('.fsh'):
            d = open(os.path.join(fdir, fn), 'rb').read()
            if d[:4] != b'SHPI':
                d = decompress(d)
            for sname, img in fsh_shapes(d):
                if img is not None:
                    write_image(np.asarray(img.convert('RGBA')), os.path.join(out, 'factory', fn[:-4].lower() + '.img'))
                    break
    fonts = load_fonts(root)
    for n in PSP_FONTS:
        write_font(fonts[n], os.path.join(out, n + '.fnt'))
    _TEXT_CTX.update(strings=strings, fonts={n: fonts[n] for n in PSP_FONTS}, pcfonts=fonts)
    art = Art(root)
    ldir = find(root, 'FEData', 'Layouts')
    n = 0
    for fn in sorted(os.listdir(ldir)):
        if fn.lower().endswith('.lay'):
            compile_layout(root, fn[:-4], art, os.path.join(out, 'lay'))
            n += 1
    n += compile_used_views(root, art, os.path.join(out, 'lay'))
    n += compile_panel_screens(root, art, os.path.join(out, 'lay'), 'Options', 'opt_')
    n += compile_panel_screens(root, art, os.path.join(out, 'lay'), 'showcase', 'sc_', alias='showcase')
    build_showcase(root, out)
    build_chronicle(root, out)
    def scaled(im):
        im = im.convert('RGBA')
        return np.asarray(im.resize((round(im.width * SX), round(im.height * SY)), Image.LANCZOS))
    for k in range(9):   # player pictures (ALLdrivr.fsh: 0..3 male, 4..7 female, 8 = helmet, no picture)
        write_image(scaled(art.shape('ALLdrivr.fsh', k)), os.path.join(out, 'driver%d.img' % k), quant=False)
    for k, f in enumerate(('License.fsh', 'License2.fsh', 'License3.fsh', 'License4.fsh')):   # licence cards
        write_image(scaled(art.shape(f, 0)), os.path.join(out, 'lic%d.img' % k), quant=False)
    for k in range(2):   # their shadows: right, bottom
        write_image(scaled(art.shape('LicenseShadow.fsh', k)), os.path.join(out, 'licshd%d.img' % k), quant=False)
    # car logos (CarLogo 0x4c1949: file = car record +0x147, pair = +0x1f6; shape 2i, then 2i+1 to its right
    # unless that one is 1 pixel high) -> logo/<file digit>_<i>.img
    os.makedirs(os.path.join(out, 'logo'), exist_ok=True)
    for f in ('Finallogos1', 'Finallogos2'):
        shapes = fsh_shapes(load(find(root, 'FEData', 'Art', f + '.fsh')))
        for i in range(len(shapes) // 2):
            a, b = shapes[2 * i][1].convert('RGBA'), shapes[2 * i + 1][1].convert('RGBA')
            bw = 0 if b.height == 1 else b.width
            im = Image.new('RGBA', (a.width + bw, max(a.height, b.height if bw else 0)), (0, 0, 0, 0))
            im.alpha_composite(a, (0, 0))
            if bw:
                im.alpha_composite(b, (a.width, 0))
            write_image(scaled(im), os.path.join(out, 'logo', '%s_%d.img' % (f[-1], i)), quant=False)
    os.makedirs(os.path.join(out, 'icon'), exist_ok=True)
    for fn, frames in (('weeicons.fsh', range(40, 52)), ('SPINArrw.fsh', range(20))):   # icon buttons
        for k in frames:
            write_image(scaled(art.shape(fn, k)), os.path.join(out, 'icon', '%d_%d.img' % (ICON_SETS[fn.lower()], k)),
                        quant=False)
    for k in range(9):   # option tab wedges (GRAPHICTABBUTTON), scaled like the layouts
        im = art.shape('tabs.fsh', k).convert('RGBA')
        im = im.resize((round(im.width * SX), round(im.height * SY)), Image.LANCZOS)
        write_image(np.asarray(im), os.path.join(out, 'tabs%d.img' % k), quant=False)
    return n


# Porsche Chronicle (FEData/Chron): <t><F><yy><n><p>.fsh with t = p (beauty shot) / m (print media), F = family
# "CBADE"[race, 911, 356, 924, 914] (0x5074a0), n = 1.., p = a.. . Shapes 0/1 are the 41x25 icons, the rest come in
# rows of four tiles stacked top to bottom (458x286 photos, taller posters). -> chron/<name>.img (fitted into
# 360x272), chron/<name>_i.img (icon), chron/index.txt (lower-case names)
def build_chronicle(root, out):
    od = os.path.join(out, 'chron')
    os.makedirs(od, exist_ok=True)
    cdir = find(root, 'FEData', 'Chron')
    names = []
    for fn in sorted(os.listdir(cdir)):
        nm = fn[:-4].lower()
        if not fn.lower().endswith('.fsh') or nm[:1] not in 'pm' or len(nm) != 6:
            continue
        d = open(os.path.join(cdir, fn), 'rb').read()
        if d[:4] != b'SHPI':
            d = decompress(d)
        sh = [im for _, im in fsh_shapes(d)]
        tiles = [t for t in sh[2:] if t is not None]
        if not tiles or sh[0] is None:
            continue
        rows = [tiles[i:i + 4] for i in range(0, len(tiles), 4)]
        w = max(sum(t.size[0] for t in r) for r in rows)
        h = sum(max(t.size[1] for t in r) for r in rows)
        img = Image.new('RGBA', (w, h))
        y = 0
        for r in rows:
            x = 0
            for t in r:
                img.paste(t.convert('RGBA'), (x, y))
                x += t.size[0]
            y += max(t.size[1] for t in r)
        s = min(360 / w, 272 / h, 1.0)
        img = img.resize((max(1, round(w * s)), max(1, round(h * s))), Image.LANCZOS)
        img.putalpha(255)
        write_image(np.asarray(img), os.path.join(od, nm + '.img'))
        write_image(np.asarray(sh[0].convert('RGBA')), os.path.join(od, nm + '_i.img'))
        names.append(nm)
    with open(os.path.join(od, 'index.txt'), 'w') as f:
        f.write('\n'.join(names) + '\n')


# Showcase (FEData/Showcase/<code>.fsh: 8 photos of 128x90, two 2x2 pictures; the car record names the file at
# +0xe3 and its stats table FEData/Locale/<name>.loc at +0x4d) -> sc/<code>_<k>.img and sc/<name>.str
def build_showcase(root, out):
    od = os.path.join(out, 'sc')
    os.makedirs(od, exist_ok=True)
    sdir = find(root, 'FEData', 'Showcase')
    for fn in sorted(os.listdir(sdir)):
        if not fn.lower().endswith('.fsh'):
            continue
        d = open(os.path.join(sdir, fn), 'rb').read()
        if d[:4] != b'SHPI':
            d = decompress(d)
        for k, (sname, img) in enumerate(fsh_shapes(d)):
            if img is not None:
                write_image(np.asarray(img.convert('RGBA')), os.path.join(od, '%s_%d.img' % (fn[:-4].lower(), k)))
    ldir = find(root, 'FEData', 'Locale')
    for fn in sorted(os.listdir(ldir)):
        if fn.lower().endswith('.loc') and fn[:1].isdigit():
            write_strings(load_strings(root, fn), os.path.join(od, fn[:-4].lower() + '.str'))


# The options screen (Options.lay) is a stack of panels: the tab strip optiontabs plus one panel per tab, some of
# which hold a second tab strip and more panels (graphics, controllers, audio). On the PSP every leaf panel becomes
# a screen opt_<leaf> = Options header + the tab strips above it + the leaf's controls; tab buttons go to the
# screen of their panel (its first leaf).
# ---- option pages trimmed for the PSP (port decision; formerly done at run time in options.c) ----
# Hidden: force feedback, function keys and advanced controls (no buttons for them), look behind and default
# controls; the PC graphics settings (resolution, wide screen, car detail, chrome, special effects: fixed on the PSP)
# with their sub tabs (the top graphics tab opens the view distance page); ambient level, 3D audio and audio quality;
# the HUD settings except speed units and rear view mirror (the PSP HUD layout is fixed) and the HUD preview; the
# deadzone page's PC axis rows below the three PSP stick rows. Hiding a row takes its labels and background
# decoration along; the kept rows of a column move up into its first slots (whose decoration stays, so the column's
# outline keeps its shape). Hidden tabs take their stems along, the kept tabs of a staircase move up the same way.
PSP_HIDE_ACC = {'Graphics.Resolutions', 'Graphics.WideScreen', 'Graphics.CarDetail', 'Graphics.CarChrome',
                'Graphics.SpecialFX', 'Audio.AmbientLevel', 'Audio.Mode', 'Audio.Quality', 'Controller.LookBehind'}
PSP_KEEP_DISPLAY = {'Display.SpeedUnits', 'Display.RearView'}
PSP_HIDE_TABS = {'opt_forcefeedback', 'opt_funckeys', 'opt_fluffctrl', 'opt_graphicsettings'}
STICK_ROWS = ('steering sensitivity', 'steering dead zone', 'pedal dead zone')
ROW_KEYS = ('NFS5.ComboBoxSlider', 'NFS5.GraphicsComboBoxSlider', 'NFS5.GouraudIndicatorBar', 'NFS5.DEADZONE')
TEXTS = ('REAL.LABEL', 'NFS5.NonLocalizedLabel', 'NFS5.AccessorWatch')


def _box(c):
    x, y = ints(c.get('pos', '0,0'))
    w, h = ints(c.get('size', '0,0'))
    if c.get('width'):
        w = ints(c['width'], 1)[0]
    if c.get('height'):
        h = ints(c['height'], 1)[0]
    return x, y, w, h


def _psp_hidden(c):
    acc = c.get('accessor', '').split('(')[0]
    if c.get('callback', '') == 'DEFAULTCONTROLS' or acc in PSP_HIDE_ACC:
        return True
    return acc.startswith('Display.') and acc not in PSP_KEEP_DISPLAY


def psp_options(leaf, secs):
    head, ctl = secs[0], [dict(c) for c in secs[1:]]
    gone = set()
    # tabs
    for c in ctl:
        if c.get('id') == 'NFS5.TABBUTTON' or c.get('id') == 'NFS5.GRAPHICTABBUTTON':
            d = c.get('destination', '')
            if d in PSP_HIDE_TABS or (d == 'opt_advgraphics' and _box(c)[1] > 30):
                gone.add(id(c))
    for c in ctl:
        if c.get('destination') == 'opt_advgraphics':
            c['destination'] = 'opt_graphicsettings'
    stair = sorted((c for c in ctl if c.get('id') == 'NFS5.TABBUTTON'), key=lambda c: _box(c)[1])

    def stem_of(t):
        x, y, w, h = _box(t)
        h = h or 18
        return [c for c in ctl if c.get('id') == 'NFS5.Rectangle' and _box(c)[2] == 1 and _box(c)[0] == x and
                abs(_box(c)[1] - (y + h)) <= 2]
    if any(id(t) in gone for t in stair):
        slots = [ints(t.get('pos', '0,0')) for t in stair]
        stems = [stem_of(t) for t in stair]
        kept = [t for t in stair if id(t) not in gone]
        for t, (x, y) in zip(kept, slots):
            t['pos'] = '%d,%d' % (x, y)
        for st in stems[len(kept):]:   # the vacated slots: their stems go
            gone.update(id(s) for s in st)
    # other hidden controls (buttons, key binding rows): with the texts on their row
    for c in ctl:
        if c.get('id') not in ROW_KEYS and _psp_hidden(c):
            x, y, w, h = _box(c)
            gone.add(id(c))
            gone.update(id(t) for t in ctl if t.get('id') in TEXTS and abs(_box(t)[1] - y) <= 3)
            gone.update(id(t) for t in ctl if t.get('id') in STATIC and abs(_box(t)[1] - y) <= 3 and _box(t)[3] <= h + 8)
    # rows of the setting columns
    if leaf == 'deadzone':
        dz = sorted((c for c in ctl if c.get('id') == 'NFS5.DEADZONE'), key=lambda c: _box(c)[1])
        for k, c in enumerate(dz):
            if k >= len(STICK_ROWS):
                c['_hide'] = 1
                continue
            c['accessor'] = 'Stick.Row%d' % k
            x, y = _box(c)[:2]
            for l in ctl:
                if l.get('id') == 'REAL.LABEL' and _box(l)[0] < x and abs(_box(l)[1] - y) <= 3:
                    l.pop('stringid', None)
                    l['text'] = STICK_ROWS[k]
    cols = {}
    for c in ctl:
        if c.get('id') in ROW_KEYS and id(c) not in gone:
            cols.setdefault(_box(c)[0], []).append(c)
    for x0, keys in cols.items():
        keys.sort(key=lambda c: _box(c)[1])
        hide = [c for c in keys if _psp_hidden(c) or c.get('_hide')]
        if not hide:
            continue
        h = max(_box(c)[3] for c in keys) or 15

        def members(y, statics):
            lo, hi = y - 4, y + h + 4
            out = []
            for c in ctl:
                if id(c) in gone or c.get('id') in ('NFS5.TABBUTTON', 'NFS5.GRAPHICTABBUTTON', 'NFS5.HEADER'):
                    continue
                bx, by, bw, bh = _box(c)
                if c.get('id') in TEXTS or c.get('id') in ROW_KEYS:
                    if abs(by - y) <= 3 and (c.get('id') not in ROW_KEYS or bx == x0):
                        out.append(c)
                elif statics and c.get('id') in STATIC and lo <= by and by + max(bh, 1) <= hi + 1 and bh <= h + 8:
                    out.append(c)
            return out
        slots = [_box(c)[1] for c in keys]
        kept = [c for c in keys if c not in hide]
        for c in hide:   # the hidden rows' texts and controls (their slot decoration may be reused)
            gone.update(id(m) for m in members(_box(c)[1], False))
        moves = []
        for c, sy in zip(kept, slots):
            y = _box(c)[1]
            if sy != y:
                moves.append((members(y, False), sy - y))
        for mem, dy in moves:
            for m in mem:
                bx, by = ints(m.get('pos', '0,0'))
                m['pos'] = '%d,%d' % (bx, by + dy)
                m['_moved'] = 1
        for c in hide:
            gone.add(id(c))
        for sy in slots[len(kept):]:
            gone.update(id(m) for m in members(sy, True) if not m.get('_moved'))
    for c in ctl:   # the view distance combo (the only graphics setting left) gets room for "1200 m"
        if c.get('accessor') == 'Graphics.ViewDistance' and id(c) not in gone:
            c['width'] = '80'
    if leaf == 'display':   # the HUD preview (NFS5.HUD) and its frame
        gone.update(id(c) for c in ctl if c.get('id') != 'NFS5.TABBUTTON' and
                    340 <= _box(c)[0] and 180 <= _box(c)[1] and _box(c)[0] + _box(c)[2] <= 596 and
                    _box(c)[1] + _box(c)[3] <= 372)
    return [head] + [c for c in ctl if id(c) not in gone]


def compile_panel_screens(root, art, out_dir, top, prefix, alias=None):
    ldir = find(root, 'FEData', 'Layouts')

    def lay(name):
        p = find(ldir, name + '.lay')
        return read_lay(p) if p else []

    def panels(name):
        return [(c['name'], c.get('filename', '')) for c in lay(name)[1:] if c.get('id') == 'NFS5.PANEL']

    def strips(name):
        return [c.get('filename', '') for c in lay(name)[1:] if c.get('id') == 'NFS5.RADIOGROUP' or
                (c.get('id') == 'NFS5.PANEL' and 'tabs' in c.get('filename', '').lower())]

    leaves = {}   # panel id -> [(leaf file, [tab strips])]

    def walk(file, strip_list):
        ps = [(pid, fn) for pid, fn in panels(file) if 'tabs' not in fn.lower()]
        mine = strip_list + strips(file)
        if not ps:
            return [(file, mine)]
        out = []
        for pid, fn in ps:
            sub = walk(fn, mine)
            leaves[pid.lower()] = sub
            out += sub
        return out

    walk(top, [])
    first = {pid: prefix + sub[0][0].lower() for pid, sub in leaves.items() if sub}
    tops = sorted((ints(c.get('pos', '0,0'))[0], c['panel'].lower()) for s in strips(top) for c in lay(s)[1:]
                  if c.get('panel'))
    # a panel with its own tab strip opens on the strip's leftmost tab
    for pid, sub in leaves.items():
        tabs = sorted((ints(c.get('pos', '0,0'))[0], c['panel'].lower()) for s in (sub[0][1][-1:] if sub else [])
                      for c in lay(s)[1:] if c.get('panel'))
        inner = [p for _, p in tabs if p in leaves and len(leaves[p]) == 1 and leaves[p][0] in sub]
        if len(sub) > 1 and inner:
            first[pid] = prefix + leaves[inner[0]][0][0].lower()
    head = lay(top)[0]
    hdr = [c for c in lay(top)[1:] if c.get('id') == 'NFS5.HEADER']
    n = 0
    done = set()
    for pid, sub in leaves.items():
        for leaf, strip_list in sub:
            if leaf.lower() in done:
                continue
            done.add(leaf.lower())
            secs = [dict(head)] + hdr
            for s in strip_list:
                for c in lay(s)[1:]:
                    c = dict(c)
                    if c.get('panel'):
                        c['destination'] = first.get(c['panel'].lower(), '')
                    secs.append(c)
            secs += [c for c in lay(leaf)[1:] if c.get('id') not in ('NFS5.PANEL', 'NFS5.RADIOGROUP')]
            if prefix == 'opt_':
                secs = psp_options(leaf.lower(), secs)
            compile_layout(root, prefix + leaf.lower(), art, out_dir, secs, page=True)
            n += 1
            if alias and tops and first.get(tops[0][1]) == prefix + leaf.lower():
                compile_layout(root, alias, art, out_dir, secs, page=True)   # the container opens its first tab
    return n


def build_loading(root, out):
    """Race loading screens (0x4a4b40..): era<k>.fsh = a 640x480 picture in 45 tiles (a row of 20 x 32x32, a row of
    10 x 64x64, three rows of 5 x 128x128), MLoading.fsh = the bottom band (three pieces 256/256/128 x 158 at
    y 322: LOADING text, empty progress bar, 8 frames). Composed and scaled to 480x272 -> fe/load/era<k>.img;
    the progress bar (x 302, y 467, 6 high, 12.4 px per tenth, colour 0xffbb00) is drawn at run time."""
    adir = find(root, 'FEData', 'Art')
    band = [v for k, v in fsh_shapes(load(os.path.join(adir, 'MLoading.fsh')))][:3]
    os.makedirs(os.path.join(out, 'load'), exist_ok=True)
    n = 0
    for era in range(4):
        for suffix in ('', 'tr'):
            f = os.path.join(adir, 'era%d%s.fsh' % (era, suffix))
            if not os.path.exists(f):
                continue
            tiles = [v for k, v in fsh_shapes(load(f))]
            img = Image.new('RGBA', (640, 480), (0, 0, 0, 255))
            k = 0
            for y, size in ((0, 32), (32, 64), (96, 128), (224, 128), (352, 128)):
                for x in range(0, 640, size):
                    if k < len(tiles) and tiles[k] is not None:
                        img.paste(tiles[k].convert('RGBA'), (x, y))
                    k += 1
            for x, piece in zip((0, 256, 512), band):
                if piece is not None:
                    pc = piece.convert('RGBA')
                    img.alpha_composite(pc, (x, 322))
            a = np.array(img.resize((480, 272), Image.LANCZOS))
            a[..., 3] = 255
            write_image(a, os.path.join(out, 'load', 'era%d%s.img' % (era, suffix)))
            n += 1
    return n


def main():
    root, out = sys.argv[1], sys.argv[2]
    if '--preview' not in sys.argv:
        print('layouts', build_fe(root, out))
        print('loading screens', build_loading(root, out))
        return
    os.makedirs(out, exist_ok=True)
    strings = load_strings(root)
    fonts = load_fonts(root)
    art = Art(root)
    if '--preview' in sys.argv:
        names = sys.argv[sys.argv.index('--preview') + 1]
        ldir = find(root, 'FEData', 'Layouts')
        if names == 'all':
            names = ','.join(n[:-4] for n in sorted(os.listdir(ldir)) if n.endswith('.lay'))
        for n in names.split(','):
            preview(root, n, strings, fonts, art, os.path.join(out, n + '.png'))
            print('preview', n)


if __name__ == '__main__':
    main()
