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
          'NFS5.GLINTYLINE', 'NFS5.GlintyRectangle', 'NFS5.PANEL', 'NFS5.CAMERAPICTURE'}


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
    """640x480 RGBA of the static parts: screen layout first, then this layout's static controls"""
    img = Image.new('RGBA', (640, 480), (0, 0, 0, 0))
    scr = secs[0].get('screen', '').lower() if secs else ''
    if scr in SCREEN_LAYOUTS:
        p = find(layouts_dir, SCREEN_LAYOUTS[scr] + '.lay')
        if p:
            for c in read_lay(p)[1:]:
                if c.get('id') in STATIC:
                    draw_static(img, c, art)
    for c in secs[1:]:
        if c.get('id') in STATIC:
            draw_static(img, c, art)
    return img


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
      'NFS5.MOVIEBOX': 37, 'NFS5.MOVIECIRCLE': 37, 'NFS5.POPUPCIRCLE': 38, 'NFS5.ExtraCircle': 39,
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


def compile_layout(root, name, art, out_dir, secs=None, page=False):
    ldir = find(root, 'FEData', 'Layouts')
    if secs is None:
        secs = inline_panels(ldir, read_lay(find(ldir, name + '.lay')))
    if not secs:
        return
    h = secs[0]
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
        c0 = color_u32(c.get('forecolor', c.get('maincolor', c.get('textcolor', c.get('c0')))), 0xffbc0000 if t in (4, 5, 6) else 0xffffffff)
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
        if t == 26:   # chronicle picture icon: its item number
            v = c.get('number', '')
            ex[0] = int(v) if v.isdigit() else 0
        if t == 24:   # showcase picture: shape number of the car's showcase FSH (-1 = the animated one)
            v = c.get('number', '')
            ex[0] = int(v) if v.isdigit() else -1
        text = c.get('text', '') if t == 1 and sid < 0 else ''
        acc = c.get('accessor', c.get('boolaccessor', '')) or text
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
        flags = medium & 7
        # transition on (FEControl 0x4c7550, keywords 0x5d83dc..: same 1, left 2, right 4, top 8, bottom 0x10,
        # fade 0x20): bits 3..5 = 1 fade, 2 left, 3 right, 4 top, 5 bottom
        flags |= {'FADE': 1, 'LEFT': 2, 'RIGHT': 3, 'TOP': 4, 'BOTTOM': 5}.get(c.get('transon', '').strip().upper(), 0) << 3
        cb = c.get('callback', '')
        if not cb and not c.get('destination', '') and c.get('name', '') in ('ID_CREDSFWD', 'ID_CREDSBACK'):
            cb = c['name'][3:]   # credits.lay: the buttons are found by name (FECreditsCallBackList)
        recs.append(CTL.pack(t, font, align, flags, round(x * SX), round(y * SY), round(w * SX), round(hh * SY),
                             sid, ht, c0, c1, c2, *ex, acc.encode('latin-1')[:47], cb.encode('latin-1')[:31],
                             c.get('destination', '').replace('.lay', '').encode('latin-1')[:23]))
    # indicator bars without an accessor (car compare) show the value of the watch on their row
    recs = [fill_bar(r, recs) for r in recs]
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


def write_font(f, path):
    """`NF5F` u16 atlas w, h, buffer width (pow2 >= 32), line, cap, pad + 256 glyphs <BBHHBbbx> (10 B) + T4 atlas"""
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
    art = Art(root)
    ldir = find(root, 'FEData', 'Layouts')
    n = 0
    for fn in sorted(os.listdir(ldir)):
        if fn.lower().endswith('.lay'):
            compile_layout(root, fn[:-4], art, os.path.join(out, 'lay'))
            n += 1
    n += compile_panel_screens(root, art, os.path.join(out, 'lay'), 'Options', 'opt_')
    n += compile_panel_screens(root, art, os.path.join(out, 'lay'), 'showcase', 'sc_', alias='showcase')
    build_showcase(root, out)
    build_chronicle(root, out)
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
