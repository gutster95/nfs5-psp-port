/* Loading of converted tracks (.trk) and cars (.car), path and matrix helpers. Main CPU only. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include <pspkernel.h>
#include "engine.h"
#include "load.h"

/* NULL on failure, the reason (LOAD_*) in s_blob_err */
static int s_blob_err;
static uint8_t *load_blob(const char *path, int *size) {
    FILE *f = fopen(path, "rb");
    s_blob_err = LOAD_MISSING;
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *p = memalign(64, n);
    s_blob_err = p ? 0 : LOAD_NOMEM;
    if (p && (int)fread(p, 1, n, f) != n) { free(p); p = NULL; s_blob_err = -4; }
    fclose(f);
    if (size) *size = n;
    return p;
}

static TexRec **tex_table(uint8_t *p, int n) {
    TexRec **t = malloc(sizeof(TexRec *) * (n ? n : 1));
    if (!t) return NULL;
    for (int i = 0; i < n; i++) {
        t[i] = (TexRec *)p;
        int sz = sizeof(TexRec) + t[i]->w * t[i]->h;
        for (uint32_t k = 1; k <= t[i]->pad[0] && k <= 7; k++) sz += (t[i]->w >> k) * (t[i]->h >> k);
        p += (sz + 15) & ~15;
    }
    return t;
}

static void base_name(char *dst, const char *path) {
    const char *s = strrchr(path, '/');
    s = s ? s + 1 : path;
    strncpy(dst, s, 31);
    dst[31] = 0;
    char *dot = strrchr(dst, '.');
    if (dot) *dot = 0;
}

/* horizon ring from header words 16..61 (convert.py build_track) */
static void track_ring(Track *t, const uint32_t *h) {
    union { uint32_t u; float f; } c;
    c.u = h[16]; float rot = c.f;
    uint32_t start = h[17], cols = h[18] ? h[18] : 1, rows = h[19] ? h[19] : 1;
    c.u = h[20]; float base = c.f;
    c.u = h[21]; float height = c.f;
    if (!(height > 0)) { base = -100.0f; height = 250.0f; }
    const uint8_t *tiles = (const uint8_t *)&h[22];
    const uint32_t *hz = &h[30];
    t->ring_lo = base / 400.0f;
    t->ring_hi = (base + height) / 400.0f;
    for (int i = 0; i <= 16; i++) {
        /* original axes: x = sin, z = cos of the azimuth in turns; the port mirrors x */
        float a = (rot + i / 16.0f) * 6.2831853f;
        t->ring_x[i] = -sinf(a); t->ring_z[i] = cosf(a);
        t->ring_ct[i] = hz[(start + i) & 15] | 0xFF000000u;
        t->ring_cb[i] = hz[16 + ((start + i) & 15)] | 0xFF000000u;
    }
    for (int i = 0; i < 16; i++) {
        int tile = tiles[2 * i], mir = tiles[2 * i + 1];
        float u0 = (float)(tile % cols) / cols, u1 = (float)(tile % cols + 1) / cols;
        t->ring_u0[i] = mir ? u1 : u0; t->ring_u1[i] = mir ? u0 : u1;
        t->ring_vt[i] = ((float)(tile / cols) + 0.01f) / rows;
        t->ring_vb[i] = ((float)(tile / cols) + 0.98f) / rows;
    }
}

int g_uv_centre = 1;   /* autotest `uvcentre 0`: track UVs as converted (A/B check) */

int track_load(Track *t, const char *path) {
    memset(t, 0, sizeof(*t));
    t->blob = load_blob(path, &t->size);
    if (!t->blob) return s_blob_err;
    if (memcmp(t->blob, "NF5T", 4)) { free(t->blob); t->blob = NULL; return -2; }
    uint32_t *h = (uint32_t *)t->blob;
    if (h[1] != 2) { free(t->blob); t->blob = NULL; return -3; }
    t->ntex = h[2]; t->ngroups = h[3]; t->nverts = h[4]; t->npath = h[5];
    t->tex = tex_table(t->blob + h[6], t->ntex);
    if (!t->tex) { track_free(t); return LOAD_NOMEM; }
    t->groups = (Group *)(t->blob + h[7]);
    t->verts = (Vert *)(t->blob + h[8]);
    t->path = (PathPt *)(t->blob + h[9]);
    t->sky_tex = (int)h[10];
    t->sky_top = h[11]; t->sky_horizon = h[12]; t->fog = h[13];
    t->sky_dome = (int)(h[14] & 0xFFFF) - 1; t->sky_cloud = (int)(h[14] >> 16) - 1;
    if (t->sky_dome >= t->ntex) t->sky_dome = -1;
    if (t->sky_cloud >= t->ntex) t->sky_cloud = -1;
    track_ring(t, h);
    t->cloud_sx = h[15] & 255; t->cloud_sy = (h[15] >> 8) & 255; t->wind = (h[15] >> 16) & 255; t->wind_dir2 = h[15] >> 24;
    /* UVs centred per triangle (integer shift; textures repeat, so the picture is the same). The GE picks the mip
       level once per triangle from the screen gradient of the s/w and t/w planes (gpu probes in PPSSPP's software
       rasterizer), which grows with the size of s and t themselves: a triangle at u = 6..22 (tiled road and rock)
       got levels far too coarse next to one at u = 0..1 (user, PSP, 2026-12-14: some faces sharp, others mush) */
    for (uint32_t g = 0; g < (g_uv_centre ? t->ngroups : 0); g++) {
        Group *gr = &t->groups[g];
        if (gr->count % 3) continue;
        for (uint32_t i = 0; i < gr->count; i += 3) {
            Vert *v = t->verts + gr->first + i;
            float mu = (v[0].u + v[1].u + v[2].u) * (1.0f / 3), mv = (v[0].v + v[1].v + v[2].v) * (1.0f / 3);
            float su = (float)(int)(mu < 0 ? mu - 0.5f : mu + 0.5f), sv = (float)(int)(mv < 0 ? mv - 0.5f : mv + 0.5f);
            for (int k = 0; k < 3; k++) { v[k].u -= su; v[k].v -= sv; }
        }
    }
    base_name(t->name, path);
    t->nverts_file = t->nverts; t->ngroups_file = t->ngroups;
    sceKernelDcacheWritebackAll();
    return 0;
}

int track_grow(Track *t, int add_groups, int add_verts) {
    uint32_t *h = (uint32_t *)t->blob;
    uint32_t vofs = h[8];
    uint32_t gofs = ((uint32_t)t->size + 15) & ~15u;
    uint32_t gend = gofs + (uint32_t)(t->ngroups + add_groups) * sizeof(Group);
    uint32_t first = (gend - vofs + sizeof(Vert) - 1) / sizeof(Vert);   /* new vertices after the groups */
    uint32_t size = vofs + (first + (uint32_t)add_verts) * sizeof(Vert);
    uint32_t gold = (uint32_t)((uint8_t *)t->groups - t->blob);
    uint8_t *nb = memalign(64, size);   /* not realloc: texture data must stay 64-byte aligned */
    if (!nb) return LOAD_NOMEM;
    memcpy(nb, t->blob, (size_t)t->size);
    TexRec **tex = tex_table(nb + h[6], t->ntex);
    if (!tex) { free(nb); return LOAD_NOMEM; }
    free(t->blob);
    t->blob = nb;
    h = (uint32_t *)nb;
    memcpy(nb + gofs, nb + gold, (size_t)t->ngroups * sizeof(Group));
    t->groups = (Group *)(nb + gofs);
    t->verts = (Vert *)(nb + vofs);
    t->path = (PathPt *)(nb + h[9]);
    free(t->tex);
    t->tex = tex;
    t->size = (int)size;
    return (int)first;
}

int track_cells(Track *t) {
    free(t->cells);
    free(t->cell_groups);
    t->cells = NULL;
    t->cell_groups = NULL;
    t->ncells = 0;
    if (t->ngroups <= 0) return 0;
    const float CELL = 64.0f;
    float x0 = 1e30f, z0 = 1e30f, x1 = -1e30f, z1 = -1e30f;
    for (int i = 0; i < t->ngroups; i++) {
        const Group *g = &t->groups[i];
        if (g->cx < x0) x0 = g->cx;
        if (g->cx > x1) x1 = g->cx;
        if (g->cz < z0) z0 = g->cz;
        if (g->cz > z1) z1 = g->cz;
    }
    int nx = (int)((x1 - x0) / CELL) + 1, nz = (int)((z1 - z0) / CELL) + 1;
    if (nx < 1 || nz < 1 || nx * nz > 65536) return 0;
    int *cnt = calloc((size_t)(nx * nz + 1), sizeof(int));
    int *cell_of = malloc(sizeof(int) * (size_t)t->ngroups);
    t->cell_groups = malloc(sizeof(uint32_t) * (size_t)t->ngroups);
    if (!cnt || !cell_of || !t->cell_groups) { free(cnt); free(cell_of); free(t->cell_groups); t->cell_groups = NULL; return 0; }
    for (int i = 0; i < t->ngroups; i++) {
        const Group *g = &t->groups[i];
        int cx = (int)((g->cx - x0) / CELL), cz = (int)((g->cz - z0) / CELL);
        if (cx >= nx) cx = nx - 1;
        if (cz >= nz) cz = nz - 1;
        cell_of[i] = cz * nx + cx;
        cnt[cell_of[i]]++;
    }
    int used = 0;
    for (int k = 0; k < nx * nz; k++) used += cnt[k] > 0;
    t->cells = malloc(sizeof(TrackCell) * (size_t)used);
    int *slot = malloc(sizeof(int) * (size_t)(nx * nz));
    if (!t->cells || !slot) {
        free(cnt); free(cell_of); free(slot); free(t->cells); free(t->cell_groups);
        t->cells = NULL; t->cell_groups = NULL;
        return 0;
    }
    uint32_t pos = 0;
    int n = 0;
    for (int k = 0; k < nx * nz; k++) {
        slot[k] = -1;
        if (!cnt[k]) continue;
        TrackCell *c = &t->cells[n];
        c->x0 = c->y0 = c->z0 = 1e30f;
        c->x1 = c->y1 = c->z1 = -1e30f;
        c->first = pos;
        c->count = 0;
        pos += (uint32_t)cnt[k];
        slot[k] = n++;
    }
    for (int i = 0; i < t->ngroups; i++) {
        const Group *g = &t->groups[i];
        TrackCell *c = &t->cells[slot[cell_of[i]]];
        t->cell_groups[c->first + c->count++] = (uint32_t)i;
        float r = g->r + ((g->flags & 0x40) ? 20.0f : 0.0f);   /* objects that can be knocked away (objects.c) */
        if (g->cx - r < c->x0) c->x0 = g->cx - r;
        if (g->cy - r < c->y0) c->y0 = g->cy - r;
        if (g->cz - r < c->z0) c->z0 = g->cz - r;
        if (g->cx + r > c->x1) c->x1 = g->cx + r;
        if (g->cy + r > c->y1) c->y1 = g->cy + r;
        if (g->cz + r > c->z1) c->z1 = g->cz + r;
    }
    free(cnt);
    free(cell_of);
    free(slot);
    t->ncells = n;
    sceKernelDcacheWritebackAll();
    return n;
}

void track_free(Track *t) {
    free(t->cells);
    free(t->cell_groups);
    free(t->tex);
    free(t->blob);
    memset(t, 0, sizeof(*t));
}

int car_load(CarModel *c, const char *path) {
    memset(c, 0, sizeof(*c));
    int bsize = 0;
    c->blob = load_blob(path, &bsize);
    if (!c->blob) return s_blob_err;
    if (memcmp(c->blob, "NF5C", 4)) { free(c->blob); c->blob = NULL; return -2; }
    uint32_t *h = (uint32_t *)c->blob;
    c->npages = h[2]; c->nbatches = h[3];
    c->pages = tex_table(c->blob + h[5], c->npages);
    if (!c->pages) { car_free(c); return LOAD_NOMEM; }
    c->batches = (Batch *)(c->blob + h[6]);
    c->verts = (Vert *)(c->blob + h[7]);
    for (int i = 0; i < 4; i++) { c->lod_first[i] = h[8 + i]; c->lod_count[i] = h[12 + i]; }
    c->nverts = h[4];
    c->dmg = (h[1] >= 3 && h[26]) ? (const int8_t *)(c->blob + h[26]) : NULL;
    if (c->dmg) {   /* reflection vertices after the damage block: 'ENV0', u32 count, 8 pad, 16-byte vertices */
        uint32_t o = (h[26] + h[4] * 4 + 15) & ~15u;
        if (o + 16 <= (uint32_t)bsize && !memcmp(c->blob + o, "ENV0", 4)) {
            uint32_t n = ((uint32_t *)(c->blob + o))[1];
            if (o + 16 + n * sizeof(EnvVert) <= (uint32_t)bsize) { c->env = (const EnvVert *)(c->blob + o + 16); c->nenv = n; }
        }
    }
    c->ndeform = c->lod_count[2] ? c->batches[c->lod_first[2]].first : (uint32_t)c->nverts;
    c->npaints = h[16];
    for (int i = 0; i < 8; i++) c->paints[i] = h[17 + i];
    memcpy(&c->radius, &h[25], 4);
    c->int_first = h[27] & 0xFFFF; c->int_count = h[27] >> 16;
    if (c->int_first + c->int_count > (uint32_t)c->nbatches) c->int_first = c->int_count = 0;
    base_name(c->name, path);
    /* light glares: <name>.glr next to the .car ('NF5G', u32 count, 44-byte records) */
    char gp[320];
    int n = (int)strlen(path);
    if (n > 4 && n < (int)sizeof(gp)) {
        memcpy(gp, path, n - 4);
        strcpy(gp + n - 4, ".glr");
        int gsize = 0;
        c->glare_blob = load_blob(gp, &gsize);
        if (c->glare_blob && (gsize < 8 || memcmp(c->glare_blob, "NF5G", 4) ||
                              8 + ((uint32_t *)c->glare_blob)[1] * sizeof(Glare) > (uint32_t)gsize)) {
            free(c->glare_blob);
            c->glare_blob = NULL;
        }
        if (c->glare_blob) {
            c->glares = (const Glare *)(c->glare_blob + 8);
            c->nglares = (int)((uint32_t *)c->glare_blob)[1];
        }
    }
    sceKernelDcacheWritebackAll();
    return 0;
}

void car_free(CarModel *c) {
    free(c->glare_blob);
    free(c->pages);
    free(c->blob);
    memset(c, 0, sizeof(*c));
}

/* stripe packages (data/cars/packages.bin = CarModel/packages.ini, 0x443760): per package the colour slot 0..3 of
   each of the 18 colour bands; without the file every band takes colour 1 except 14/15 (colour 4) */
static uint8_t s_pkg[16][18];
static int s_npkg;
void car_packages_load(const char *base) {
    char p[320];
    snprintf(p, sizeof(p), "%sdata/cars/packages.bin", base);
    int n = 0;
    uint8_t *b = load_blob(p, &n);
    s_npkg = 0;
    if (b) {
        s_npkg = n / 18 > 16 ? 16 : n / 18;
        memcpy(s_pkg, b, s_npkg * 18);
        free(b);
    }
}

/* race number font (data/cars/decal.fnt = CarModel/RaceDecal.ffn): line height, per digit w, h, x/y offset,
   advance and 4-bit levels */
static uint8_t *s_dfont;
static int s_dfont_n;
void car_decal_font_load(const char *base) {
    char p[320];
    snprintf(p, sizeof(p), "%sdata/cars/decal.fnt", base);
    free(s_dfont);
    s_dfont = load_blob(p, &s_dfont_n);
    if (s_dfont && (s_dfont_n < 88 || memcmp(s_dfont, "NF5D", 4))) { free(s_dfont); s_dfont = NULL; }
}

/* race number texture (0x444c80, racedecal branch): the light grey field (232) with the number centred in it,
   "0%d" below 10, in RaceDecal.ffn; on a body colour with HSV value >= 190 (0x443ca0 -> +0xaa) black with a white
   outline, else white with a black outline. 128 x 64, 8-bit swizzled, the field (fw x fh) at the top left. The
   font's levels: 1..3 the outline/shadow, 9+ the number (between: blended). free() the result. */
TexRec *car_decal_make(int num, uint32_t body, int fw, int fh) {
    if (!s_dfont || num < 0) return NULL;
    enum { W = 128, H = 64 };
    TexRec *t = memalign(16, sizeof(TexRec) + W * H);
    if (!t) return NULL;
    memset(t, 0, sizeof(TexRec));
    t->w = W;
    t->h = H;
    int r = body & 255, g = (body >> 8) & 255, b = (body >> 16) & 255;
    int v = r > g ? (r > b ? r : b) : (g > b ? g : b);
    uint32_t fill = v < 190 ? 0xFFFFFFFFu : 0xFF000000u, edge = v < 190 ? 0xFF000000u : 0xFFFFFFFFu;
    for (int i = 0; i < 16; i++) {
        int k = i >= 9 ? 256 : i <= 3 ? 0 : (i - 3) * 256 / 6;
        uint32_t c = 0xFF000000u;
        for (int sh = 0; sh < 24; sh += 8) {
            int a = (edge >> sh) & 255, z = (fill >> sh) & 255;
            c |= (uint32_t)((a * (256 - k) + z * k) >> 8) << sh;
        }
        t->pal[i] = c;
    }
    t->pal[16] = 0xFFE8E8E8u;
    static uint8_t lin[W * H];
    memset(lin, 16, sizeof(lin));
    char txt[8];
    snprintf(txt, sizeof(txt), num < 10 ? "0%d" : "%d", num % 100);
    int line = s_dfont[4] | s_dfont[5] << 8, tw = 0;
    const uint8_t *rec = s_dfont + 8, *bits[10];
    const uint8_t *q = s_dfont + 8 + 80;
    for (int d = 0; d < 10; d++) { bits[d] = q; q += rec[d * 8] * rec[d * 8 + 1]; }
    if (q > s_dfont + s_dfont_n) { free(t); return NULL; }
    for (const char *c = txt; *c; c++) tw += rec[(*c - '0') * 8 + 4];
    int x = (fw - tw) / 2, y = (fh - line) / 2;
    for (const char *c = txt; *c; c++) {
        const uint8_t *e = rec + (*c - '0') * 8;
        int gw = e[0], gh = e[1], gx = x + (int8_t)e[2], gy = y + (int8_t)e[3];
        for (int j = 0; j < gh; j++)
            for (int i = 0; i < gw; i++) {
                int px = gx + i, py = gy + j, lv = bits[*c - '0'][j * gw + i];
                if (lv && px >= 0 && py >= 0 && px < fw && py < fh) lin[py * W + px] = (uint8_t)lv;
            }
        x += e[4];
    }
    uint8_t *o = (uint8_t *)t + sizeof(TexRec);   /* swizzled: 16-byte x 8-row blocks */
    for (int yy = 0; yy < H; yy++)
        for (int xx = 0; xx < W; xx++)
            o[((yy >> 3) * (W / 16) + (xx >> 4)) * 128 + (yy & 7) * 16 + (xx & 15)] = lin[yy * W + xx];
    sceKernelDcacheWritebackRange(t, sizeof(TexRec) + W * H);
    return t;
}

/* the car's paint palette (page compositor 0x444130 with the band colours of 0x443db0): every ramp of the shared
   paint palette is a colour band group (convert.py RAMP_LEVELS: group 0 = the bands that always take colour 1,
   then bands 1, 5, 6, 7, 12 and 14/15); entry = band colour x grey / 256. col: colours 1..4 (0xBBGGRR: body,
   stripe 1, stripe 2, interior), pkg: OwnedCar.PackageNum (0 = package1, no stripes). A .tpg style with stripe=1
   paints band 6 in colour 2 (0x437b00). Files with the old single ramp take colour 1 only. */
void car_make_clut(const CarModel *c, const uint32_t *col, int pkg, uint32_t *clut) {
    const TexRec *t = NULL;
    for (int i = 0; i < c->npages; i++)
        if (c->pages[i]->flags & TEX_PAINT) { t = c->pages[i]; break; }
    if (!t) return;
    memcpy(clut, t->pal, 1024);
    uint32_t layout = t->pad[1];
    static const uint8_t band[7] = {3, 1, 5, 6, 7, 12, 14};
    int o = 0;
    for (int g = 0; g < 7; g++) {
        int n = (layout & 0x80000000u) ? (int)(g ? (layout >> 8) & 255 : layout & 255) : (g ? 0 : t->npaint);
        int slot = 0;
        if (g && (layout & 0x80000000u)) {
            slot = pkg >= 0 && pkg < s_npkg ? s_pkg[pkg][band[g]] & 3 : (band[g] == 14 ? 3 : 0);
            if (g == 3 && (layout & 0x10000)) slot = 1;
        }
        uint32_t cc = col[slot];
        int cr = cc & 255, cg = (cc >> 8) & 255, cb = (cc >> 16) & 255;
        for (int i = 0; i < n && o + i < 256; i++) {
            int l = t->pal[o + i] & 255;
            clut[o + i] = 0xFF000000u | ((cb * l >> 8) << 16) | ((cg * l >> 8) << 8) | (cr * l >> 8);
        }
        o += n;
    }
    sceKernelDcacheWritebackRange(clut, 1024);
}

void path_at(const Track *t, float s, float *pos, float *fwd) {
    int n = t->npath;
    if (n < 2) { pos[0] = pos[1] = pos[2] = 0; fwd[0] = fwd[1] = 0; fwd[2] = 1; return; }
    if (s < 0) s = 0;
    if (s > n - 1.001f) s = n - 1.001f;
    int i = (int)s;
    float f = s - i;
    const PathPt *a = &t->path[i], *b = &t->path[i + 1];
    pos[0] = a->x + (b->x - a->x) * f; pos[1] = a->y + (b->y - a->y) * f; pos[2] = a->z + (b->z - a->z) * f;
    /* direction from the positions (the stored forward vectors are not always continuous at segment joins) */
    int j = i + 2 < n ? i + 2 : n - 1, k = i > 0 ? i - 1 : 0;
    float dx = t->path[j].x - t->path[k].x, dy = t->path[j].y - t->path[k].y, dz = t->path[j].z - t->path[k].z;
    float l = sqrtf(dx * dx + dy * dy + dz * dz);
    if (l < 1e-3f) { fwd[0] = a->fx; fwd[1] = a->fy; fwd[2] = a->fz; return; }
    fwd[0] = dx / l; fwd[1] = dy / l; fwd[2] = dz / l;
}

void mat_identity(float *m) {
    memset(m, 0, 64);
    m[0] = m[5] = m[10] = m[15] = 1;
}

void mat_lookat(float *a, const float *eye, const float *at, const float *up) {
    float f[3] = {at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]};
    float l = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    f[0] /= l; f[1] /= l; f[2] /= l;
    float s[3] = {f[1] * up[2] - f[2] * up[1], f[2] * up[0] - f[0] * up[2], f[0] * up[1] - f[1] * up[0]};
    l = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    s[0] /= l; s[1] /= l; s[2] /= l;
    float u[3] = {s[1] * f[2] - s[2] * f[1], s[2] * f[0] - s[0] * f[2], s[0] * f[1] - s[1] * f[0]};
    mat_identity(a);
    a[0] = s[0]; a[4] = s[1]; a[8] = s[2];
    a[1] = u[0]; a[5] = u[1]; a[9] = u[2];
    a[2] = -f[0]; a[6] = -f[1]; a[10] = -f[2];
    a[12] = -(s[0] * eye[0] + s[1] * eye[1] + s[2] * eye[2]);
    a[13] = -(u[0] * eye[0] + u[1] * eye[1] + u[2] * eye[2]);
    a[14] = (f[0] * eye[0] + f[1] * eye[1] + f[2] * eye[2]);
}

void mat_persp(float *a, float fovy_deg, float aspect, float n, float f) {
    float t = 1.0f / tanf(fovy_deg * 0.5f * 3.14159265f / 180.0f);
    memset(a, 0, 64);
    a[0] = t / aspect; a[5] = t;
    a[10] = (f + n) / (n - f); a[11] = -1;
    a[14] = 2 * f * n / (n - f);
}
