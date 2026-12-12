/* Front-end engine: shows the original layouts (see fe.h). Controls are drawn after the .ctr definitions
 * (FEData/Controls): a goto button is a maincolor bar (dark red) with a white UniversC11b label, the hover
 * colour on focus; a combo slider is a red bar with the label left and the value right; labels and accessor
 * watches are text in their colour and alignment. Navigation: d-pad between focusable controls (nearest in the
 * pressed direction), left/right change a focused slider, X presses, O goes back, START races where the
 * layout allows it (canplaygame). */
#include <pspgu.h>
#include <pspctrl.h>
#include <pspkernel.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include "fe.h"

#define SW 480
#define SH 272

static char s_base[256];

/* ------------------------------------------------------------------ files */
static void *load_file(const char *rel, int *size) {
    char p[320];
    snprintf(p, sizeof(p), "%sdata/fe/%s", s_base, rel);
    FILE *f = fopen(p, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    void *b = memalign(64, n + 1);
    if (b && fread(b, 1, n, f) != (size_t)n) { free(b); b = NULL; }
    fclose(f);
    if (b) ((char *)b)[n] = 0;
    if (size) *size = n;
    return b;
}

void *fe_load_file(const char *rel, int *size) { return load_file(rel, size); }

/* ------------------------------------------------------------------ strings */
static uint8_t *s_str;
static int s_nstr;
const char *fe_str(int id) {
    if (!s_str || id <= 0) return "";   /* 0 = "Hello, World!" placeholder */
    const uint32_t *tab = (const uint32_t *)(s_str + 8);
    int lo = 0, hi = s_nstr - 1;
    while (lo <= hi) {
        int m = (lo + hi) / 2;
        if ((int)tab[m * 2] == id) return (const char *)(s_str + 8 + s_nstr * 8 + tab[m * 2 + 1]);
        if ((int)tab[m * 2] < id) lo = m + 1; else hi = m - 1;
    }
    return "";
}

/* ------------------------------------------------------------------ fonts */
typedef struct { uint8_t w, h; uint16_t x, y; uint8_t adv; int8_t xo, yo, pad; } Glyph;
typedef struct { uint16_t tw, th, bw; int16_t line, cap; Glyph g[256]; uint8_t *tex; } Font;
/* same order as tools/fe_data.py PSP_FONTS (sorted names) */
static const char *FONT_FILES[] = {"univers10b", "univers11b", "univers14b", "univers24b", "univers7b", "univers8b"};
#define NFONT 6
static Font s_font[NFONT];
static uint32_t __attribute__((aligned(16))) s_font_clut[16];

static int load_font(Font *f, const char *name) {
    char rel[64];
    snprintf(rel, sizeof(rel), "%s.fnt", name);
    int n;
    uint8_t *d = load_file(rel, &n);
    if (!d || memcmp(d, "NF5F", 4)) return -1;
    memcpy(&f->tw, d + 4, 2); memcpy(&f->th, d + 6, 2); memcpy(&f->bw, d + 8, 2);
    memcpy(&f->line, d + 10, 2); memcpy(&f->cap, d + 12, 2);
    memcpy(f->g, d + 16, sizeof(f->g));
    f->tex = d + 16 + sizeof(f->g);   /* 16-byte aligned: 16 + 2560 */
    return 0;
}
int fe_font_line(int font) { return s_font[font].line; }

/* ------------------------------------------------------------------ GE batching */
typedef struct { int16_t u, v; uint32_t c; int16_t x, y, z, pad; } TV;   /* textured */
typedef struct { uint32_t c; int16_t x, y, z, pad; } CV;                 /* colour only */

/* control transition (FEControl 0x4c8760 / 0x4c8840): offset and alpha applied by the primitives below */
static int s_tdx, s_tdy, s_ta = 256;
static uint32_t tcol(uint32_t c) { return s_ta >= 256 ? c : (c & 0x00FFFFFFu) | (((c >> 24) * s_ta >> 8) << 24); }

void fe_rect(int x, int y, int w, int h, uint32_t c) {
    x += s_tdx; y += s_tdy; c = tcol(c);
    if (w <= 0 || h <= 0 || !(c >> 24)) return;
    CV *v = sceGuGetMemory(2 * sizeof(CV));
    v[0].c = c; v[0].x = x; v[0].y = y; v[0].z = 0;
    v[1].c = c; v[1].x = x + w; v[1].y = y + h; v[1].z = 0;
    sceGuDisable(GU_TEXTURE_2D);
    sceGuDrawArray(GU_SPRITES, GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, 2, 0, v);
}

void fe_line(int x0, int y0, int x1, int y1, uint32_t c) {
    x0 += s_tdx; x1 += s_tdx; y0 += s_tdy; y1 += s_tdy; c = tcol(c);
    if (!(c >> 24)) return;
    CV *v = sceGuGetMemory(2 * sizeof(CV));
    v[0].c = c; v[0].x = x0; v[0].y = y0; v[0].z = 0;
    v[1].c = c; v[1].x = x1; v[1].y = y1; v[1].z = 0;
    sceGuDisable(GU_TEXTURE_2D);
    sceGuDrawArray(GU_LINES, GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, 2, 0, v);
}

static void outline(int x, int y, int w, int h, uint32_t c) {   /* through fe_rect: transition applied there */
    fe_rect(x, y, w, 1, c); fe_rect(x, y + h - 1, w, 1, c);
    fe_rect(x, y, 1, h, c); fe_rect(x + w - 1, y, 1, h, c);
}

int fe_text_width(int font, const char *s) {
    const Font *f = &s_font[font];
    int w = 0;
    for (; *s; s++) w += f->g[(uint8_t)*s].adv;
    return w;
}

static void bind_font(const Font *f) {
    sceGuEnable(GU_TEXTURE_2D);
    sceGuClutMode(GU_PSM_8888, 0, 0x0f, 0);
    sceGuClutLoad(2, s_font_clut);
    sceGuTexMode(GU_PSM_T4, 0, 0, 0);
    sceGuTexImage(0, f->tw, f->th, f->bw, f->tex);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
    sceGuTexFilter(GU_NEAREST, GU_NEAREST);
}

int fe_text(int font, int x, int y, const char *s, uint32_t c, int align) {
    x += s_tdx; y += s_tdy; c = tcol(c);
    if (font < 0 || font >= NFONT || !s_font[font].tex || !*s || !(c >> 24)) return 0;
    const Font *f = &s_font[font];
    int w = fe_text_width(font, s);
    if (align == 2) x -= w;
    else if (align == 1) x -= w / 2;
    int n = 0;
    for (const char *p = s; *p; p++) if (f->g[(uint8_t)*p].w) n++;
    if (!n) return w;
    TV *v = sceGuGetMemory(n * 2 * sizeof(TV));
    int k = 0, px = x;
    for (; *s; s++) {
        const Glyph *g = &f->g[(uint8_t)*s];
        if (g->w) {
            TV *a = &v[k * 2], *b = a + 1;
            a->u = g->x; a->v = g->y; a->c = c; a->x = px + g->xo; a->y = y + g->yo; a->z = 0;
            b->u = g->x + g->w; b->v = g->y + g->h; b->c = c; b->x = a->x + g->w; b->y = a->y + g->h; b->z = 0;
            k++;
        }
        px += g->adv;
    }
    bind_font(f);
    sceGuDrawArray(GU_SPRITES, GU_TEXTURE_16BIT | GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, k * 2, 0, v);
    return w;
}

/* wrapped text; scroll > 0 shifts it up by that many pixels and draws only the lines inside the box */
static int wrap_at(int font, int x, int y, int w, int h, const char *s, uint32_t c, int scroll);
int fe_wrap(int font, int x, int y, int w, int h, const char *s, uint32_t c) { return wrap_at(font, x, y, w, h, s, c, -1); }
static int wrap_at(int font, int x, int y, int w, int h, const char *s, uint32_t c, int scroll) {
    char line[256];
    int lines = 0, lh = s_font[font].line;
    while (*s) {
        int n = 0, last_sp = -1, width = 0;
        while (s[n] && s[n] != '\n') {
            width += s_font[font].g[(uint8_t)s[n]].adv;
            if (s[n] == ' ') last_sp = n;
            if (width > w && last_sp > 0) { n = last_sp; break; }
            if (n >= 254) break;
            n++;
        }
        memcpy(line, s, n);
        line[n] = 0;
        if (scroll >= 0) {
            int ly = lines * lh - scroll;
            if (ly >= 0 && ly + lh <= h + lh / 2) fe_text(font, x, y + ly, line, c, 0);
        } else if (h <= 0 || (lines + 1) * lh <= h + lh / 2) fe_text(font, x, y + lines * lh, line, c, 0);
        lines++;
        s += n;
        if (*s == ' ' || *s == '\n') s++;
    }
    return lines;
}

/* ------------------------------------------------------------------ images */
typedef FeImg Img;

#define F7 4   /* the small label font */
static int load_img(Img *im, const char *rel);
int fe_img_load(FeImg *im, const char *rel) { return load_img(im, rel); }
void fe_img_free(FeImg *im) { free(im->blob); memset(im, 0, sizeof(*im)); }

static int load_img(Img *im, const char *rel) {
    int n;
    uint8_t *d = load_file(rel, &n);
    memset(im, 0, sizeof(*im));
    if (!d || memcmp(d, "NF5I", 4)) { free(d); return -1; }
    memcpy(&im->w, d + 4, 2); memcpy(&im->h, d + 6, 2); memcpy(&im->bw, d + 8, 2); memcpy(&im->flags, d + 10, 2);
    im->blob = d;
    /* header 12 bytes: move the payload to a 16-byte boundary */
    memmove(d + 16, d + 12, n - 12);
    if (im->flags & 1) { im->pal = (uint32_t *)(d + 16); im->px = d + 16 + 1024; }
    else im->px = d + 16;
    sceKernelDcacheWritebackRange(d, n + 4);
    return 0;
}

/* bind an image as the current texture (TFX modulate: the vertex colour tints/fades it) */
static void bind_img(const Img *im, int linear) {
    int tw = 1, th = 1;
    while (tw < im->w) tw <<= 1;
    while (th < im->h) th <<= 1;
    sceGuEnable(GU_TEXTURE_2D);
    if (im->flags & 1) {
        sceGuClutMode(GU_PSM_8888, 0, 0xff, 0);
        sceGuClutLoad(32, im->pal);
        sceGuTexMode(GU_PSM_T8, 0, 0, 0);
    } else sceGuTexMode(GU_PSM_8888, 0, 0, 0);
    sceGuTexImage(0, tw > 512 ? 512 : tw, th > 512 ? 512 : th, im->bw, im->px);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
    sceGuTexFilter(linear ? GU_LINEAR : GU_NEAREST, linear ? GU_LINEAR : GU_NEAREST);
    sceGuTexWrap(GU_CLAMP, GU_CLAMP);
}

/* image scaled into a rectangle (bilinear when scaled) */
void fe_img_draw(const FeImg *im, int x, int y, int w, int h, uint32_t abgr) {
    x += s_tdx; y += s_tdy; abgr = tcol(abgr);
    if (!im->px || w <= 0 || h <= 0) return;
    bind_img(im, w != im->w || h != im->h);
    int strips = (im->w + 63) / 64;
    for (int i = 0; i < strips; i++) {
        int u0 = i * 64, u1 = u0 + 64 < im->w ? u0 + 64 : im->w;
        TV *v = sceGuGetMemory(2 * sizeof(TV));
        v[0].u = u0; v[0].v = 0; v[0].c = abgr; v[0].x = x + u0 * w / im->w; v[0].y = y; v[0].z = 0;
        v[1].u = u1; v[1].v = im->h; v[1].c = abgr; v[1].x = x + u1 * w / im->w; v[1].y = y + h; v[1].z = 0;
        sceGuDrawArray(GU_SPRITES, GU_TEXTURE_16BIT | GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, 2, 0, v);
    }
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
}

/* image on triangles: v = n vertices (x, y, u, v), u/v in texels */
void fe_img_tris(const FeImg *im, const float *v4, int n, uint32_t abgr) {
    if (!im->px || n < 3) return;
    bind_img(im, 1);
    typedef struct { float u, v; uint32_t c; float x, y, z; } FV;
    FV *v = sceGuGetMemory(n * sizeof(FV));
    for (int i = 0; i < n; i++) {
        v[i].u = v4[4 * i + 2]; v[i].v = v4[4 * i + 3]; v[i].c = tcol(abgr);
        v[i].x = v4[4 * i] + s_tdx; v[i].y = v4[4 * i + 1] + s_tdy; v[i].z = 0;
    }
    sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_2D, n, 0, v);
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
}

/* image mapped onto a quad: p = 4 screen points (x, y) for the corners top-left, top-right, bottom-right,
   bottom-left of the image */
void fe_img_quad(const FeImg *im, const float p[8], uint32_t abgr) {
    if (!im->px) return;
    bind_img(im, 1);
    typedef struct { float u, v; uint32_t c; float x, y, z; } FV;
    FV *v = sceGuGetMemory(6 * sizeof(FV));
    static const int idx[6] = {0, 1, 2, 0, 2, 3};
    const float uv[8] = {0, 0, (float)im->w, 0, (float)im->w, (float)im->h, 0, (float)im->h};
    for (int i = 0; i < 6; i++) {
        int k = idx[i];
        v[i].u = uv[2 * k]; v[i].v = uv[2 * k + 1]; v[i].c = tcol(abgr);
        v[i].x = p[2 * k] + s_tdx; v[i].y = p[2 * k + 1] + s_tdy; v[i].z = 0;
    }
    sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_2D, 6, 0, v);
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
}

static void draw_img(const Img *im, int x, int y) {
    if (!im->px) return;
    sceGuEnable(GU_TEXTURE_2D);
    int tw = 1, th = 1;
    while (tw < im->w) tw <<= 1;
    while (th < im->h) th <<= 1;
    if (im->flags & 1) {
        sceGuClutMode(GU_PSM_8888, 0, 0xff, 0);
        sceGuClutLoad(32, im->pal);
        sceGuTexMode(GU_PSM_T8, 0, 0, 0);
    } else sceGuTexMode(GU_PSM_8888, 0, 0, 0);
    sceGuTexImage(0, tw > 512 ? 512 : tw, th > 512 ? 512 : th, im->bw, im->px);
    sceGuTexFunc(GU_TFX_REPLACE, GU_TCC_RGBA);
    sceGuTexFilter(GU_NEAREST, GU_NEAREST);
    /* vertical strips of 64 texels for the texture cache */
    for (int sx = 0; sx < im->w; sx += 64) {
        int sw = im->w - sx < 64 ? im->w - sx : 64;
        TV *v = sceGuGetMemory(2 * sizeof(TV));
        v[0].u = sx; v[0].v = 0; v[0].c = 0xFFFFFFFF; v[0].x = x + sx; v[0].y = y; v[0].z = 0;
        v[1].u = sx + sw; v[1].v = im->h; v[1].c = 0xFFFFFFFF; v[1].x = x + sx + sw; v[1].y = y + im->h; v[1].z = 0;
        sceGuDrawArray(GU_SPRITES, GU_TEXTURE_16BIT | GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, 2, 0, v);
    }
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
}

/* ------------------------------------------------------------------ screens */
typedef struct {
    char name[32];
    char room[16], music[16], cbl[24];
    int n, flags;
    FeCtl *c;
    Img bg;
    int focus;
} Screen;

#define STACK 16
static char s_stack[STACK][32];
static int s_depth;
static Screen s_cur;
static char s_msg[512];
static char s_confirm[24];   /* a yes/no popup: callback run on X */
static int s_frame;

static int focusable(const FeCtl *c) {
    if (!fg_visible(c)) return 0;
    switch (c->type) {
    case CT_GOTO: case CT_COMBO: case CT_COLORBOX: case CT_LIST: case CT_BOTTOMBTN: case CT_CHECK: case CT_TAB:
    case CT_SETBTN: case CT_SETSLIDER: case CT_INPUT: case CT_CAMSEL: case CT_CAMPIC: case CT_CHRONICON: case CT_CHRONSLIDER: case CT_CHRONBOX:
        return fg_enabled(c);
    case CT_DEADZONE:   /* the stick rows (see stick_rows) */
        return c->acc[0] != 0;
    case CT_BAR:   /* level bars of the options (left/right change them) */
        return fg_value(c->acc) >= 0 && !strncmp(c->acc, "Audio.", 6);
    default:
        return 0;
    }
}

static void unload(Screen *s) {
    free(s->c);
    free(s->bg.blob);
    memset(s, 0, sizeof(*s));
}

/* the deadzone page (8 axis rows of a PC controller) shows the PSP stick options instead: the first three rows
   (top down) become steering sensitivity, steering dead zone and pedal dead zone (Stick.Row0..2, options.c); the
   other rows and their labels are hidden */
static void stick_rows(Screen *s) {
    static const char *names[3] = {"steering sensitivity", "steering dead zone", "pedal dead zone"};
    for (int i = 0; i < s->n; i++) {
        FeCtl *c = &s->c[i];
        if (c->type != CT_DEADZONE) continue;
        int row = 0;
        for (int j = 0; j < s->n; j++) if (s->c[j].type == CT_DEADZONE && s->c[j].y < c->y) row++;
        for (int j = 0; j < s->n; j++) {
            FeCtl *l = &s->c[j];
            if (l->type != CT_LABEL || l->x >= c->x || l->y < c->y - 1 || l->y > c->y + 1) continue;
            if (row < 3) { l->sid = -1; snprintf(l->acc, sizeof(l->acc), "%s", names[row]); }
            else l->type = 0;
        }
        if (row < 3) snprintf(c->acc, sizeof(c->acc), "Stick.Row%d", row);
        else c->type = 0;
    }
}

/* slider bars (x, y, w, h; deadzone / volume rows, at most 14 pixels high; combo columns smear) that no control covers any more: each pixel column of the rect (+2 around) takes the
   background pixel just above it, so the bars of hidden option rows disappear into the page */
static void patch_hidden_rows(Screen *s, short (*rc)[4], int nr) {
    Img *im = &s->bg;
    if (!im->px || !(im->flags & 1)) return;
    int changed = 0;
    for (int r = 0; r < nr; r++) {
        int x0 = rc[r][0] - 2, y0 = rc[r][1] - 2, x1 = rc[r][0] + rc[r][2] + 2, y1 = rc[r][1] + rc[r][3] + 2, used = 0;
        for (int i = 0; i < s->n && !used; i++) {
            const FeCtl *c = &s->c[i];
            if (!c->type || c->type == CT_TAB || c->type == CT_LABEL) continue;
            used = c->x < x1 && c->x + c->w > x0 && c->y < y1 && c->y + c->h > y0;
        }
        if (used || y0 < 1) continue;
        if (x0 < 0) x0 = 0;
        if (x1 > im->w) x1 = im->w;
        if (y1 > im->h) y1 = im->h;
        for (int y = y0; y < y1; y++)
            memcpy(im->px + (size_t)y * im->bw + x0, im->px + (size_t)(y0 - 1) * im->bw + x0, (size_t)(x1 - x0));
        changed = 1;
    }
    if (changed) sceKernelDcacheWritebackRange(im->px, (unsigned)im->bw * im->h);
}

static int s_wrap_t0;   /* frame the screen opened (scrolling briefing text starts there) */
static uint32_t s_trans_t0;   /* system time (us) of the last screen load: the controls' transition on */
static int load_screen(Screen *s, const char *name) {
    s_trans_t0 = sceKernelGetSystemTimeLow();
    unload(s);
    s_wrap_t0 = s_frame;
    char rel[64];
    snprintf(rel, sizeof(rel), "lay/%s.lyt", name);
    int n;
    uint8_t *d = load_file(rel, &n);
    if (!d || memcmp(d, "NF5Y", 4)) { free(d); return -1; }
    uint16_t cnt;
    memcpy(&cnt, d + 4, 2);
    uint16_t fl;
    memcpy(&fl, d + 6, 2);
    s->flags = fl;
    strncpy(s->name, name, 31);
    memcpy(s->room, d + 8, 15);
    memcpy(s->music, d + 24, 15);
    memcpy(s->cbl, d + 40, 23);
    s->n = cnt;
    s->c = malloc(cnt * sizeof(FeCtl) + 1);
    memcpy(s->c, d + 64, cnt * sizeof(FeCtl));
    free(d);
    /* option pages: the rows hidden for the PSP leave empty bars in the background; remember the control rects */
    int nr = 0, opt = !strncmp(name, "opt_", 4);
    short (*rc)[4] = opt ? malloc(sizeof(short[4]) * (s->n + 1)) : NULL;
    if (rc)
        for (int i = 0; i < s->n; i++)
            if ((s->c[i].type == CT_DEADZONE || s->c[i].type == CT_SETSLIDER || s->c[i].type == CT_BAR || s->c[i].type == CT_SETBTN) && s->c[i].h <= 16)
                { rc[nr][0] = s->c[i].x; rc[nr][1] = s->c[i].y; rc[nr][2] = s->c[i].w; rc[nr][3] = s->c[i].h; nr++; }
    stick_rows(s);
    options_filter(s->name, s->c, s->n);
    snprintf(rel, sizeof(rel), "lay/%s.bg", name);
    load_img(&s->bg, rel);
    if (rc) { patch_hidden_rows(s, rc, nr); free(rc); }
    if (s->flags & 4) {   /* option pages: the top tab labels keep 12 px between them (our font is wider than
                             the PC's: "graphics" ran into "display", user 2026-12-11) */
        int prev = -1;
        for (int pass = 0; pass < s->n; pass++) {   /* left to right */
            int best = -1;
            for (int i = 0; i < s->n; i++) {
                const FeCtl *t = &s->c[i];
                if (t->type != CT_TAB || t->y > 4) continue;
                if (prev >= 0 && (t->x < s->c[prev].x || (t->x == s->c[prev].x && i <= prev))) continue;
                if (best < 0 || t->x < s->c[best].x) best = i;
            }
            if (best < 0) break;
            if (prev >= 0) {
                int minx = s->c[prev].x + 4 + fe_text_width(F7, fe_str(s->c[prev].sid)) + 12;
                if (s->c[best].x < minx) s->c[best].x = minx;
            }
            prev = best;
        }
    }
    /* the first focusable control in reading order */
    s->focus = -1;
    int best = 1 << 30;
    for (int i = 0; i < s->n; i++)
        if (focusable(&s->c[i])) {
            int k = s->c[i].y * 4 + s->c[i].x;
            if (k < best) { best = k; s->focus = i; }
        }
    /* option pages: focus stays on the open tab */
    for (int i = 0; i < s->n; i++)
        if (s->c[i].type == CT_TAB && !strcmp(s->c[i].dest, s->name)) s->focus = i;
    return 0;
}

static void enter_top(void) {
    if (s_depth <= 0) return;
    char name[32];
    int i;
    for (i = 0; i < 31 && s_stack[s_depth - 1][i]; i++) {
        char ch = s_stack[s_depth - 1][i];
        name[i] = ch >= 'A' && ch <= 'Z' ? ch + 32 : ch;
    }
    name[i] = 0;
    load_screen(&s_cur, name);
    fg_enter(s_cur.name, s_cur.cbl);
}

void fe_goto(const char *screen) {
    if (s_depth < STACK) strncpy(s_stack[s_depth++], screen, 31);
    else strncpy(s_stack[STACK - 1], screen, 31);
    enter_top();
}
void fe_back(int n) {
    if (s_depth - n < 1) n = s_depth - 1;
    if (n <= 0) return;
    s_depth -= n;
    enter_top();
}
void fe_reset(const char *screen) { s_depth = 0; fe_goto(screen); }
const char *fe_screen(void) { return s_cur.name; }
const char *fe_music(void) { return s_cur.music; }
void fe_message(const char *t) { strncpy(s_msg, t, sizeof(s_msg) - 1); s_confirm[0] = 0; }
void fe_confirm(const char *t, const char *cb) { fe_message(t); snprintf(s_confirm, sizeof(s_confirm), "%s", cb); }

int fe_init(const char *base) {
    strncpy(s_base, base, sizeof(s_base) - 1);
    s_str = load_file("strings.str", NULL);
    if (!s_str || memcmp(s_str, "NF5S", 4)) return -1;
    memcpy(&s_nstr, s_str + 4, 4);
    for (int i = 0; i < NFONT; i++)
        if (load_font(&s_font[i], FONT_FILES[i])) return -2;
    for (int i = 0; i < 16; i++) s_font_clut[i] = 0x00FFFFFFu | ((uint32_t)(i * 17) << 24);
    sceKernelDcacheWritebackAll();
    return 0;
}

/* ------------------------------------------------------------------ drawing */
#define F8 5
#define F10 0
#define F11 1
#define F14 2

static uint32_t dim(uint32_t c) { return (c & 0x00FFFFFF) | ((c >> 26) << 24); }

static void draw_ctl(const FeCtl *c, int focused) {
    char buf[1024];   /* mission briefings run to ~700 characters */
    int en = fg_enabled(c);
    switch (c->type) {
    case CT_LABEL:
        fe_text(c->font, c->x, c->y, c->sid >= 0 ? fe_str(c->sid) : c->acc, c->c0, c->align);
        break;
    case CT_HEADER:
        fe_text(F10, c->x, c->y, fe_str(c->sid), 0xFFFFFFFF, 0);
        break;
    case CT_SUBHEADER:
        fe_text(F7, c->x, c->y, fe_str(c->sid), 0xFFFFFFFF, 0);
        break;
    case CT_GOTO: case CT_TAB: {
        uint32_t bg = !en ? c->c2 : focused ? c->c1 : c->c0;
        if (c->type == CT_TAB && !focused && c->dest[0] && !strcmp(c->dest, s_cur.name)) bg = 0xFF606060;   /* open tab */
        fe_rect(c->x, c->y, c->w, c->h, bg);
        if (c->ex[0] > 0) fe_rect(c->x, c->y - c->ex[0] * 272 / 480, 1, c->ex[0] * 272 / 480, 0xFF000000);
        if (c->ex[1] > 0) fe_rect(c->x + c->w - 1, c->y - c->ex[1] * 272 / 480, 1, c->ex[1] * 272 / 480, 0xFF000000);
        uint32_t tc = !en ? 0x30FFFFFF : focused ? 0xFF000000 : 0xFFFFFFFF;
        const char *s = fe_str(c->sid);
        if (c->flags & 7) fe_text(F7, c->x + c->w / 2, c->y + 1, s, tc, 1);
        else fe_text(F7, c->x + 4, c->y + 1, s, tc, 0);
        /* paint shop race number (CHANGEDECAL): its value on the right (port: left/right change it, X on/off) */
        if (!strcmp(c->cb, "CHANGEDECAL") && fg_text("OwnedCar.DecalNum", buf, sizeof(buf)))
            fe_text(F7, c->x + c->w - 4, c->y + 1, buf, tc, 2);
        break;
    }
    case CT_COMBO: case CT_COLORBOX: {
        uint32_t bg = !en ? 0x30BC0000 : focused ? 0xFF00BBFF : 0xFF0000BC;
        fe_rect(c->x, c->y, c->w, c->h, bg);
        if (c->ex[0] > 0) fe_rect(c->x, c->y - c->ex[0] * 272 / 480, 1, c->ex[0] * 272 / 480, 0xFF000000);
        uint32_t tc = focused ? 0xFF000000 : 0xFFFFFFFF;
        const char *lab = fe_str(c->sid);
        int lw = fe_text(F7, c->x + 4, c->y + 1, lab, tc, 0);
        buf[0] = 0;
        if (c->type == CT_COLORBOX) {
            fg_draw_ctl(c, focused);
        } else if (fg_text(c->acc, buf, sizeof(buf))) {
            /* the value, right-aligned, clipped against the label */
            int room = c->w - lw - 14;
            while (buf[0] && fe_text_width(F7, buf) > room) buf[strlen(buf) - 1] = 0;
            fe_text(F7, c->x + c->w - 4, c->y + 1, buf, focused ? 0xFF000000 : 0xFF80E0FF, 2);
        }
        if (focused) {
            fe_text(F7, c->x - 6, c->y + 1, "<", 0xFF00BBFF, 0);
            fe_text(F7, c->x + c->w + 2, c->y + 1, ">", 0xFF00BBFF, 0);
        }
        break;
    }
    case CT_WATCH:
        if (fg_text(c->acc, buf, sizeof(buf))) fe_text(c->font, c->x, c->y, buf, c->c0, c->align);
        break;
    case CT_CTRLSETUP:   /* key binding box: the PSP button of the action */
        if (fg_text(c->acc, buf, sizeof(buf))) fe_text(F7, c->x + c->w / 2, c->y + 1, buf, 0xFFFFFFFF, 1);
        break;
    case CT_WRAPWATCH:
        if (fg_text(c->acc, buf, sizeof(buf))) {
            /* text longer than its box (mission briefings): scrolls up a pixel every 3 frames after 3 s, holds
               3 s at the end, then starts over (port addition; the original's animating box was not traced) */
            int lh = s_font[c->font].line, over = wrap_at(c->font, 0, 0, c->w, 0, buf, 0, 1 << 20) * lh - c->h;
            int sc = -1;
            if (over > 0) {
                int t = (s_frame - s_wrap_t0) % (180 + over * 3 + 180);
                sc = t < 180 ? 0 : t < 180 + over * 3 ? (t - 180) / 3 : over;
            }
            wrap_at(c->font, c->x, c->y, c->w, c->h, buf, c->c0, sc);
        }
        break;
    case CT_WRAPTEXT:
        fe_wrap(c->font, c->x, c->y, c->w, c->h, fe_str(c->sid), c->c0);
        break;
    case CT_LIST: {
        int n = fg_list(c->acc, -1, NULL, 0);
        int sel = fg_list_sel(c->acc, -1);
        int lh = s_font[c->font].line;
        int rows = c->h / lh;
        if (rows < 1) rows = 1;
        int top = sel - rows / 2;
        if (top > n - rows) top = n - rows;
        if (top < 0) top = 0;
        if (focused) outline(c->x - 1, c->y - 1, c->w + 2, c->h + 2, 0x8000BBFF);
        for (int i = 0; i < rows && top + i < n; i++) {
            fg_list(c->acc, top + i, buf, sizeof(buf));
            int y = c->y + i * lh;
            if (top + i == sel) fe_rect(c->x, y, c->w, lh, focused ? 0xC000BBFF : 0x80BC0000 | 0);
            uint32_t tc = top + i == sel && focused ? 0xFF000000 : c->c0;
            if (!strchr(buf, '	')) { fe_text(c->font, c->x + 2, y, buf, tc, 0); continue; }
            /* columns: tab-separated, centred on the list's column positions */
            char *p = buf;
            for (int k = 0; p; k++) {
                char *t = strchr(p, '	');
                if (t) *t = 0;
                fe_text(c->font, c->x + (int)(c->w * fg_list_col(c->acc, k)), y, p, tc, 1);
                p = t ? t + 1 : NULL;
            }
        }
        break;
    }
    case CT_BAR: {
        float v = fg_value(c->acc);
        if (v < 0) break;
        fe_rect(c->x, c->y, c->w, c->h, 0x40000000);
        uint32_t col = v > 0.66f ? 0xFF00C000 : v > 0.33f ? 0xFF00C0FF : 0xFF0000FF;
        fe_rect(c->x, c->y, (int)(c->w * v + 0.5f), c->h, col);
        if (focused) outline(c->x - 2, c->y - 2, c->w + 4, c->h + 4, 0xFF00BBFF);
        break;
    }
    case CT_DEADZONE: {   /* stick option row: bar with the value's knob, the value at the right end */
        float v = fg_value(c->acc);
        if (v < 0) break;
        char vb[24];
        int y = c->y + c->h / 2, w = c->w - 40;
        fe_rect(c->x + 2, y - 1, w, 2, 0xFF606060);
        fe_rect(c->x + 2, y - 1, (int)(w * v + 0.5f), 2, focused ? 0xFF00BBFF : 0xFFC0C0C0);
        int kx = c->x + 2 + (int)((w - 4) * v + 0.5f);
        fe_rect(kx, c->y - 2, 4, c->h + 4, focused ? 0xFF00BBFF : 0xFFFFFFFF);
        if (fg_text(c->acc, vb, sizeof(vb))) fe_text(F7, c->x + c->w - 4, c->y - 2, vb, focused ? 0xFF00BBFF : 0xFF000000, 2);
        break;
    }
    case CT_SETSLIDER: {   /* car setup slider: track with the value's knob and the value text */
        float v = fg_value(c->acc);
        if (v < 0) break;
        char vb[24];
        int y = c->y + c->h / 2;
        fe_rect(c->x + 2, y - 1, c->w - 4, 2, 0xFF606060);
        int kx = c->x + 2 + (int)((c->w - 8) * v + 0.5f);
        fe_rect(kx, c->y + 1, 4, c->h - 2, focused ? 0xFF00BBFF : 0xFFFFFFFF);
        if (fg_text(c->acc, vb, sizeof(vb))) fe_text(F7, c->x + c->w / 2, c->y + 3, vb, 0xFF000000, 1);
        break;
    }
    case CT_BOTTOMBTN: {
        const char *s = c->sid > 0 ? fe_str(c->sid) : "";   /* string 0 is "Hello World!" */
        fe_text(F7, c->x, c->y, s[0] ? s : (strstr(c->cb, "INC") ? ">>" : "<<"), !en ? 0xFF808080 : focused ? 0xFF00BBFF : 0xFFFFFFFF, 0);
        break;
    }
    case CT_CHECK: {
        float v = fg_value(c->acc);
        outline(c->x, c->y, 7, 7, focused ? 0xFF00BBFF : 0xFFFFFFFF);
        if (v > 0.5f) fe_rect(c->x + 2, c->y + 2, 3, 3, 0xFFFFFFFF);
        break;
    }
    default:
        fg_draw_ctl(c, focused);
        if (focused) outline(c->x - 1, c->y - 1, c->w + 2, c->h + 2, 0xC000BBFF);
        break;
    }
}

void fe_begin2d(void) {
    sceGuDisable(GU_DEPTH_TEST);
    sceGuDisable(GU_FOG);
    /* drop fully transparent texels: blending them still writes the pixel, and the PSP's dither matrix then
       shows the sprite's square around soft-edged images (HUD dials, PSP screenshot 2026-12-12) */
    sceGuEnable(GU_ALPHA_TEST);
    sceGuAlphaFunc(GU_GREATER, 0, 0xff);
    sceGuEnable(GU_BLEND);
    sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
    sceGuShadeModel(GU_FLAT);
}
void fe_end2d(void) {
    sceGuShadeModel(GU_SMOOTH);
    sceGuDisable(GU_BLEND);
    sceGuEnable(GU_DEPTH_TEST);
    sceGuEnable(GU_FOG);
    sceGuEnable(GU_ALPHA_TEST);
    sceGuAlphaFunc(GU_GREATER, 0x80, 0xff);
    sceGuEnable(GU_TEXTURE_2D);
    sceGuTexFilter(GU_LINEAR, GU_LINEAR);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
}

/* transition on of a control (0x4e09e0: the counter runs 512 -> 0 over 64 ticks of the 128 Hz timer = 0.5 s;
   0x4c8760 moves left/right/up/down by a screen size x counter / 512, 0x4c8840 fades with alpha 255 - counter / 2).
   The transition off (the old screen's controls leaving before the new one loads) is not done. */
static void trans_begin(const FeCtl *c) {
    int kind = (c->flags >> 3) & 7;
    uint32_t dt = sceKernelGetSystemTimeLow() - s_trans_t0;
    s_tdx = s_tdy = 0;
    s_ta = 256;
    if (!kind || dt >= 500000) return;
    int k = 512 - (int)(dt * 512 / 500000);   /* 512 .. 0 */
    switch (kind) {
    case 1: s_ta = 256 - k / 2; break;
    case 2: s_tdx = -SW * k / 512; break;
    case 3: s_tdx = SW * k / 512; break;
    case 4: s_tdy = -SH * k / 512; break;
    case 5: s_tdy = SH * k / 512; break;
    }
}
static void trans_end(void) { s_tdx = s_tdy = 0; s_ta = 256; }

void fe_draw(void) {
    s_frame++;
    fe_begin2d();
    fg_draw_room(s_cur.room, s_cur.c, s_cur.n);
    fe_begin2d();
    draw_img(&s_cur.bg, 0, 0);
    for (int i = 0; i < s_cur.n; i++) {
        const FeCtl *c = &s_cur.c[i];
        if (c->type != CT_HEADER && fg_visible(c)) { trans_begin(c); draw_ctl(c, i == s_cur.focus); trans_end(); }
    }
    fg_draw_screen(s_cur.name);
    for (int i = 0; i < s_cur.n; i++)
        if (s_cur.c[i].type == CT_HEADER) { trans_begin(&s_cur.c[i]); draw_ctl(&s_cur.c[i], 0); trans_end(); }
    /* help text of the focused control, race and back hints */
    if (s_cur.focus >= 0 && s_cur.c[s_cur.focus].help > 0)
        fe_text(F7, 4, SH - 10, fe_str(s_cur.c[s_cur.focus].help), 0xFFC0C0C0, 0);
    if ((s_cur.flags & 2) && fg_can_race(s_cur.name)) {
        fe_rect(SW - 58, SH - 13, 56, 12, 0xFF0000BC);
        fe_text(F7, SW - 30, SH - 12, "START", 0xFFFFFFFF, 1);
    }
    if (s_msg[0]) {
        fe_rect(60, 80, 360, 112, 0xE0000000);
        outline(60, 80, 360, 112, 0xFF00BBFF);
        fe_wrap(F8, 70, 88, 340, 80, s_msg, 0xFFFFFFFF);
        if (s_confirm[0]) {   /* yes / no (hud.loc 18141 / 18142) */
            char yn[64];
            snprintf(yn, sizeof(yn), "X %s      O %s", fe_str(100000 + 18141), fe_str(100000 + 18142));
            fe_text(F7, 240, 178, yn, 0xFF00BBFF, 1);
        } else fe_text(F7, 240, 178, "X", 0xFF00BBFF, 1);
    }
    fe_end2d();
}

/* ------------------------------------------------------------------ input */
/* the focused control (autotest log) */
const char *fe_focus_info(void) {
    static char b[128];
    if (s_cur.focus < 0) return "-";
    const FeCtl *c = &s_cur.c[s_cur.focus];
    snprintf(b, sizeof(b), "t%d sid%d cb=%s dest=%s acc=%s", c->type, (int)c->sid, c->cb, c->dest, c->acc);
    return b;
}

/* option pages (header flag 4): the top row of tabs flips like cards. dir -1/+1 opens the neighbouring tab of the
   open one in place and keeps the focus on its tab; returns 1 when it switched */
static int flip_tab(int dir) {
    if (!(s_cur.flags & 4)) return 0;
    int top = 1 << 30, open = -1;
    for (int i = 0; i < s_cur.n; i++)
        if (s_cur.c[i].type == CT_TAB && s_cur.c[i].dest[0] && s_cur.c[i].y < top) top = s_cur.c[i].y;
    int idx[16], n = 0;
    for (int i = 0; i < s_cur.n && n < 16; i++) {
        const FeCtl *t = &s_cur.c[i];
        if (t->type != CT_TAB || !t->dest[0] || t->y > top + 4) continue;
        int k = n++;
        while (k > 0 && s_cur.c[idx[k - 1]].x > t->x) { idx[k] = idx[k - 1]; k--; }
        idx[k] = i;
    }
    for (int k = 0; k < n; k++)
        if (!strncmp(s_cur.c[idx[k]].dest, s_cur.name, strlen(s_cur.c[idx[k]].dest)) ||
            !strcmp(s_cur.c[idx[k]].dest, s_cur.name)) open = k;
    if (n < 2) return 0;
    int k = open < 0 ? 0 : (open + dir + n) % n;
    char dest[24];
    snprintf(dest, sizeof(dest), "%s", s_cur.c[idx[k]].dest);
    if (!strcmp(dest, s_cur.name)) return 0;
    fe_back(1);
    fe_goto(dest);
    for (int i = 0; i < s_cur.n; i++)   /* the new page's tab of the same name keeps the focus */
        if (s_cur.c[i].type == CT_TAB && !strcmp(s_cur.c[i].dest, dest)) { s_cur.focus = i; break; }
    return 1;
}

static int move_focus(int dx, int dy) {
    if (s_cur.focus < 0) return 0;
    const FeCtl *a = &s_cur.c[s_cur.focus];
    int ax = a->x + a->w / 2, ay = a->y + a->h / 2;
    int best = -1, bs = 1 << 30;
    for (int i = 0; i < s_cur.n; i++) {
        if (i == s_cur.focus || !focusable(&s_cur.c[i])) continue;
        const FeCtl *b = &s_cur.c[i];
        int bx = b->x + b->w / 2, by = b->y + b->h / 2;
        int along = (bx - ax) * dx + (by - ay) * dy;
        int across = (bx - ax) * dy + (by - ay) * dx;
        if (across < 0) across = -across;
        if (along <= 0) continue;
        int sc = along + across * 3;
        if (sc < bs) { bs = sc; best = i; }
    }
    if (best >= 0) s_cur.focus = best;
    return best >= 0;
}

/* up/down at the end of a column: the next/previous focusable control in layout order (the other column) */
static void cycle_focus(int d) {
    if (s_cur.focus < 0) return;
    for (int k = 1; k < s_cur.n; k++) {
        int i = ((s_cur.focus + d * k) % s_cur.n + s_cur.n) % s_cur.n;
        if (focusable(&s_cur.c[i])) { s_cur.focus = i; return; }
    }
}

int fe_update(unsigned buttons, unsigned pressed) {
    (void)buttons;
    if (s_msg[0]) {
        if (pressed & (PSP_CTRL_CROSS | PSP_CTRL_CIRCLE | PSP_CTRL_START)) {
            s_msg[0] = 0;
            if (s_confirm[0] && (pressed & PSP_CTRL_CROSS)) {
                char cb[24];
                strcpy(cb, s_confirm);
                s_confirm[0] = 0;
                int r = fg_callback(cb, "");
                if (r > 0) return r;
            }
            s_confirm[0] = 0;
        }
        return FE_NONE;
    }
    if (s_cur.focus >= 0 && !focusable(&s_cur.c[s_cur.focus])) {
        int f = -1;
        for (int i = 0; i < s_cur.n && f < 0; i++) if (focusable(&s_cur.c[i])) f = i;
        s_cur.focus = f;
    }
    FeCtl *c = s_cur.focus >= 0 ? &s_cur.c[s_cur.focus] : NULL;
    int lr = (pressed & PSP_CTRL_RIGHT) ? 1 : (pressed & PSP_CTRL_LEFT) ? -1 : 0;
    int ud = (pressed & PSP_CTRL_DOWN) ? 1 : (pressed & PSP_CTRL_UP) ? -1 : 0;
    if (c && c->type == CT_LIST && ud) {
        int n = fg_list(c->acc, -1, NULL, 0), sel = fg_list_sel(c->acc, -1);
        if (sel + ud >= 0 && sel + ud < n) { fg_list_sel(c->acc, sel + ud); ud = 0; }
    }
    /* X in a list without an action: on to the buttons below (keeps the selection) */
    if (c && c->type == CT_LIST && !c->cb[0] && !c->dest[0] && (pressed & PSP_CTRL_CROSS)) {
        if (!move_focus(0, 1)) cycle_focus(1);
        return FE_NONE;
    }
    if (c && c->type == CT_INPUT) {   /* name entry: up/down change the letter, left/right move the cursor */
        if (ud) { fg_step(c->acc, -ud); ud = 0; }
        if (lr) { fg_step(c->acc, 2 * lr); lr = 0; }
        if (pressed & PSP_CTRL_CROSS) { move_focus(0, 1); return FE_NONE; }   /* X: on to the buttons below */
    }
    if (c && lr && c->type == CT_CHRONBOX) { fg_step("Chronicle.Item", lr); lr = 0; }
    if (c && lr && (c->type == CT_COMBO || c->type == CT_COLORBOX || c->type == CT_SETSLIDER || c->type == CT_SETBTN || c->type == CT_BAR ||
                    c->type == CT_CHRONSLIDER || c->type == CT_DEADZONE) && fg_step(c->acc, lr)) lr = 0;
    if (c && lr && c->type == CT_GOTO && !strcmp(c->cb, "CHANGEDECAL")) { fg_step("OwnedCar.DecalNum", lr); lr = 0; }
    if (c && lr && c->type == CT_TAB && flip_tab(lr)) return FE_NONE;   /* on the tab row: flip the page */
    if (lr) move_focus(lr, 0);
    if (ud && !move_focus(0, ud)) cycle_focus(ud);
    /* L/R triggers: option pages flip to the previous/next tab; elsewhere focus to the left/right column */
    if ((pressed & (PSP_CTRL_LTRIGGER | PSP_CTRL_RTRIGGER)) && flip_tab(pressed & PSP_CTRL_LTRIGGER ? -1 : 1)) return FE_NONE;
    if (pressed & PSP_CTRL_LTRIGGER) move_focus(-1, 0);
    if (pressed & PSP_CTRL_RTRIGGER) move_focus(1, 0);
    if (c && (pressed & PSP_CTRL_CROSS)) {
        if (c->type == CT_CAMSEL || c->type == CT_CAMPIC) { fg_step(c->acc, 1); return FE_NONE; }
        if (c->type == CT_CHECK || c->type == CT_SETBTN) { fg_step(c->acc, c->ex[3] ? c->ex[3] : 1); return FE_NONE; }
        if (c->type == CT_CHRONBOX) { fg_callback("CHRONICLEOPEN", ""); return FE_NONE; }
        if (c->type == CT_CHRONICON) { char cb[16]; snprintf(cb, sizeof(cb), "CHRONICON%d", c->ex[0]); fg_callback(cb, ""); return FE_NONE; }
        char dest[24];
        strcpy(dest, c->dest);
        int r = fg_callback(c->cb, dest);
        if (r > 0) return r;
        if (r == 0 && !dest[0] && !strcmp(c->cb, "GOBACK")) { fe_back(1); return FE_NONE; }   /* "done" buttons */
        if (r == 0 && dest[0]) {
            /* option tabs switch the page in place, so O leaves the options in one step */
            if (c->type == CT_TAB && (s_cur.flags & 4)) {
                if (strcmp(dest, s_cur.name)) { fe_back(1); fe_goto(dest); }
            } else fe_goto(dest);
        }
        return FE_NONE;
    }
    if (pressed & PSP_CTRL_CIRCLE) {
        int r = fg_callback("GOBACK", "");
        if (r > 0) return r;
        if (r == 0) fe_back(1);
        return FE_NONE;
    }
    /* TRIANGLE: the options (the PC's bottom bar OPTIONS button) */
    if ((pressed & PSP_CTRL_TRIANGLE) && strncmp(s_cur.name, "opt_", 4)) { fg_callback("OPTIONS", ""); return FE_NONE; }
    if ((pressed & PSP_CTRL_START) && (s_cur.flags & 2) && fg_can_race(s_cur.name)) return fg_callback("PLAYGAME", "") > 0 ? FE_RACE : FE_NONE;
    return FE_NONE;
}
