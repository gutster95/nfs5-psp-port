/* Scene builder: visibility, software clipping and GE list emission for one frame.
 *
 * Pure computation on memory (no syscalls, no libc allocation): it runs on the main CPU or on the
 * Media Engine. Input: SceneIn (camera, track, car instances). Output: a GE call list ending with RET,
 * plus generated vertices (clipped triangles, sky) in vbuf.
 *
 * Everything is tested in world space: the frustum and guard-band planes are turned into world planes once
 * per frame, so a group costs 6 dot products to cull and the clipped triangles need no matrix change.
 */
#include <math.h>
#include "engine.h"
#include "gecmd.h"

#define NEAR_Z 0.5f
#define GUARD 4.0f
#define MAX_TEX 1024
#define MAX_VIS 16384

typedef struct { float nx, ny, nz, d; } Plane;

#define SKY_SEG 24
static float s_cos[SKY_SEG + 1], s_sin[SKY_SEG + 1];
static int s_vis[MAX_VIS];
static uint16_t s_count[MAX_TEX], s_start[MAX_TEX];
static int s_sorted[MAX_VIS];
#define MAX_BLEND 512
static int s_blend[MAX_BLEND];      /* visible translucent track groups (flag 2), drawn back to front */
static float s_bdist[MAX_BLEND];

/* main CPU, once: tables so that the builder needs no libm calls (it may run on the Media Engine) */
void scene_init(void) {
    for (int i = 0; i <= SKY_SEG; i++) {
        s_cos[i] = cosf(6.2831853f * i / SKY_SEG);
        s_sin[i] = sinf(6.2831853f * i / SKY_SEG);
    }
}

/* view-space plane (n, d) -> world plane, normalised */
static Plane world_plane(const float *v, float nx, float ny, float nz, float d) {
    float l = __builtin_sqrtf(nx * nx + ny * ny + nz * nz);
    nx /= l; ny /= l; nz /= l; d /= l;
    Plane p;
    p.nx = v[0] * nx + v[1] * ny + v[2] * nz;
    p.ny = v[4] * nx + v[5] * ny + v[6] * nz;
    p.nz = v[8] * nx + v[9] * ny + v[10] * nz;
    p.d = v[12] * nx + v[13] * ny + v[14] * nz + d;
    return p;
}

static inline float pdist(const Plane *p, float x, float y, float z) { return p->nx * x + p->ny * y + p->nz * z + p->d; }

/* ---- clipping ---- */
typedef struct { float u, v, r, g, b, a, x, y, z; } CV;

static int clip_poly(CV *in, int n, CV *tmp, const Plane *pl, int np) {
    CV *src = in, *dst = tmp;
    for (int p = 0; p < np && n >= 3; p++) {
        int m = 0;
        for (int i = 0; i < n; i++) {
            CV *a = &src[i], *b = &src[(i + 1) % n];
            float da = pdist(&pl[p], a->x, a->y, a->z), db = pdist(&pl[p], b->x, b->y, b->z);
            if (da >= 0) dst[m++] = *a;
            if ((da >= 0) != (db >= 0)) {
                float t = da / (da - db);
                float *fa = (float *)a, *fb = (float *)b, *fo = (float *)&dst[m++];
                for (int k = 0; k < 9; k++) fo[k] = fa[k] + (fb[k] - fa[k]) * t;
            }
        }
        n = m;
        CV *s = src; src = dst; dst = s;
    }
    if (src != in)
        for (int i = 0; i < n; i++) in[i] = src[i];
    return n;
}

static inline void to_cv(CV *o, const Vert *s) {
    o->u = s->u; o->v = s->v;
    o->r = s->c & 255; o->g = (s->c >> 8) & 255; o->b = (s->c >> 16) & 255; o->a = s->c >> 24;
    o->x = s->x; o->y = s->y; o->z = s->z;
}

static inline void from_cv(Vert *w, const CV *v) {
    w->u = v->u; w->v = v->v;
    w->c = ((uint32_t)(v->a + 0.5f) << 24) | ((uint32_t)(v->b + 0.5f) << 16) | ((uint32_t)(v->g + 0.5f) << 8) |
           (uint32_t)(v->r + 0.5f);
    w->x = v->x; w->y = v->y; w->z = v->z;
}

/* ---- builder ---- */
typedef struct {
    GeList l;
    Vert *vb, *vend;
    const void *cur_tex, *cur_clut;   /* cur_tex: 0 = unknown, 1 = texturing off */
    int textures, use_mips;
    SceneStats *st;
} Ctx;

/* depth bias for the decal passes (translucent track groups: shadow decals, water; car shadows; skid marks):
   they lie on the road and drew with the same 16-bit depth, so they z-fought with it and flickered (user video,
   industrial, 2026-12-11). The GE has no polygon offset: the viewport's Z centre (0x47, sceGuDepthRange(65535, 0)
   gives 32767) moves the pass toward the camera (GEQUAL: larger = nearer) by ZBIAS units; they write no depth and
   the cars are drawn after them. */
#define ZBIAS 6.0f
static void zbias(GeList *l, int on) { ge_put(l, GE(0x47, ge_f24(32767.0f + (on ? ZBIAS : 0.0f)))); }

static void bind(Ctx *c, const TexRec *t, const uint32_t *clut) {
    if (!c->textures || !t) {
        if (c->cur_tex != (const void *)1) { ge_put(&c->l, GE(GE_TME, 0)); c->cur_tex = (const void *)1; }
        return;
    }
    /* the key is texture AND palette: several pages of one car share the paint CLUT */
    const void *pal = clut ? (const void *)clut : (const void *)t->pal;
    if (c->cur_tex == (const void *)t && c->cur_clut == pal) return;
    if (c->cur_tex == (const void *)1 || !c->cur_tex) ge_put(&c->l, GE(GE_TME, 1));
    c->cur_tex = t;
    c->cur_clut = pal;
    ge_texture(&c->l, tex_pixels(t), t->w, t->h, pal, c->use_mips ? (int)(t->pad[0] & 7) : 0);
    c->st->tex_binds++;
}

/* sky: dome, skirt, mountain panorama, cloud layer.
   The dome (Sky/<track>.txt layer 0, a 16x16 map with the zenith in its middle and the horizon at its rim) is mapped
   radially: azimuth = angle in the map, elevation = distance from the middle. Without a map: the old gradient from the
   horizon to the zenith colour. The cloud layer (layer 1, tiled noise with alpha) lies over it, tiled by its X/Y
   scale factors, drifting with its wind speed / direction and fading out toward the horizon. How the original projects
   the layers (sky level type MULTINORMAL, move ratio, warp) is not traced: approximation. */
#define SKY_RINGS 4
static void emit_sky(Ctx *c, const SceneIn *in) {
    const Track *tr = in->track;
    float R = in->view_dist * 0.8f;
    const int SEG = SKY_SEG;
    int dome = tr->sky_dome >= 0 && c->textures, cloud = tr->sky_cloud >= 0 && c->textures;
    int nv = SEG * 6 * (SKY_RINGS + 1) + 16 * 6 + (cloud ? SEG * 6 * SKY_RINGS : 0);
    if (c->vb + nv > c->vend) return;
    Vert *v0 = c->vb;
    Vert *w = c->vb;
    float ex = in->eye[0], ey = in->eye[1], ez = in->eye[2];
    float hb = ey - R * 0.04f;   /* dome bottom (just below the horizon) */
    uint32_t top = tr->sky_top | 0xFF000000u, hor = tr->sky_horizon | 0xFF000000u;
    /* ring k: elevation fraction e = k / SKY_RINGS (0 at the panorama bottom, 1 at the zenith) */
    static const float ce[SKY_RINGS + 1] = {1.0f, 0.92388f, 0.70711f, 0.38268f, 0.0f};   /* cos(e x 90 deg) */
    static const float se[SKY_RINGS + 1] = {0.0f, 0.38268f, 0.70711f, 0.92388f, 1.0f};
    for (int k = 0; k < SKY_RINGS; k++) {
        float y0 = k ? ey + R * 0.9f * se[k] : hb, y1 = ey + R * 0.9f * se[k + 1];
        float r0 = 0.47f * (1.0f - (float)k / SKY_RINGS), r1 = 0.47f * (1.0f - (float)(k + 1) / SKY_RINGS);
        uint32_t c0 = 0xFFFFFFFFu, c1 = 0xFFFFFFFFu;
        if (!dome) {   /* gradient: horizon colour up to the panorama top, then to the zenith colour */
            c0 = k <= 1 ? hor : top; c1 = k == 0 ? hor : top;
        }
        for (int i = 0; i < SEG; i++) {
            Vert q[4] = {{0.5f + r0 * s_cos[i], 0.5f + r0 * s_sin[i], c0, ex + s_cos[i] * R * ce[k], y0, ez + s_sin[i] * R * ce[k]},
                         {0.5f + r0 * s_cos[i + 1], 0.5f + r0 * s_sin[i + 1], c0, ex + s_cos[i + 1] * R * ce[k], y0, ez + s_sin[i + 1] * R * ce[k]},
                         {0.5f + r1 * s_cos[i + 1], 0.5f + r1 * s_sin[i + 1], c1, ex + s_cos[i + 1] * R * ce[k + 1], y1, ez + s_sin[i + 1] * R * ce[k + 1]},
                         {0.5f + r1 * s_cos[i], 0.5f + r1 * s_sin[i], c1, ex + s_cos[i] * R * ce[k + 1], y1, ez + s_sin[i] * R * ce[k + 1]}};
            *w++ = q[0]; *w++ = q[1]; *w++ = q[2]; *w++ = q[0]; *w++ = q[2]; *w++ = q[3];
        }
    }
    int ndome = (int)(w - v0);
    /* skirt below the panorama in the fog colour: where the track ends before the horizon (industrial: the sea
       below the hills strip) the clear colour showed as flat blocks under the mountains (user photo, 2026-12-11);
       distant geometry fades into this colour */
    Vert *vs = w;
    uint32_t fog = tr->fog | 0xFF000000u;
    for (int i = 0; i < SEG; i++) {
        float x0 = ex + s_cos[i] * R, z0 = ez + s_sin[i] * R, x1 = ex + s_cos[i + 1] * R, z1 = ez + s_sin[i + 1] * R;
        float lo = ey - R * 0.9f, hi = hb + R * 0.02f;
        Vert q[4] = {{0, 0, fog, x0, lo, z0}, {0, 0, fog, x1, lo, z1}, {0, 0, fog, x1, hi, z1}, {0, 0, fog, x0, hi, z0}};
        *w++ = q[0]; *w++ = q[1]; *w++ = q[2]; *w++ = q[0]; *w++ = q[2]; *w++ = q[3];
    }
    int nskirt = (int)(w - vs);
    Vert *vc = w;
    if (cloud) {
        /* no libm here (the builder runs on the ME): the direction from the sky segment table */
        int ai = (int)(tr->wind_dir2 * 2 * SKY_SEG / 360) % SKY_SEG;
        float t = in->time, sp = tr->wind * 0.004f;
        float du = s_sin[ai] * sp * t, dv = s_cos[ai] * sp * t;
        du -= (float)(int)du; dv -= (float)(int)dv;
        float sx = tr->cloud_sx ? tr->cloud_sx : 1, sy = tr->cloud_sy ? tr->cloud_sy : 1;
        for (int k = 0; k < SKY_RINGS; k++) {
            float y0 = k ? ey + R * 0.9f * se[k] : hb, y1 = ey + R * 0.9f * se[k + 1];
            float r0 = 1.0f - (float)k / SKY_RINGS, r1 = 1.0f - (float)(k + 1) / SKY_RINGS;
            uint32_t c0 = k == 0 ? 0x00FFFFFFu : 0xFFFFFFFFu, c1 = 0xFFFFFFFFu;
            for (int i = 0; i < SEG; i++) {
                Vert q[4] = {{du + sx * r0 * s_cos[i], dv + sy * r0 * s_sin[i], c0, ex + s_cos[i] * R * ce[k], y0, ez + s_sin[i] * R * ce[k]},
                             {du + sx * r0 * s_cos[i + 1], dv + sy * r0 * s_sin[i + 1], c0, ex + s_cos[i + 1] * R * ce[k], y0, ez + s_sin[i + 1] * R * ce[k]},
                             {du + sx * r1 * s_cos[i + 1], dv + sy * r1 * s_sin[i + 1], c1, ex + s_cos[i + 1] * R * ce[k + 1], y1, ez + s_sin[i + 1] * R * ce[k + 1]},
                             {du + sx * r1 * s_cos[i], dv + sy * r1 * s_sin[i], c1, ex + s_cos[i] * R * ce[k + 1], y1, ez + s_sin[i] * R * ce[k + 1]}};
                *w++ = q[0]; *w++ = q[1]; *w++ = q[2]; *w++ = q[0]; *w++ = q[2]; *w++ = q[3];
            }
        }
    }
    int ncloud = (int)(w - vc);
    Vert *v1 = w;
    /* horizon panorama (SkyHorizon_Build 0x459d30): 16 flat quads around the eye from ring_lo to ring_hi x R (the
       original: radius 400, heights base .. base + height), one `horz` tile per segment (mirrored or not), tinted by
       hzcl; blended, so the faded reflections under the waterline (industrial) stay soft. Until 2026-12-12 two strips
       were stretched over half a circle each, from just below the horizon up: the industrial waterline floated in
       the sky. */
    for (int i = 0; i < 16; i++) {
        float x0 = ex + tr->ring_x[i] * R, z0 = ez + tr->ring_z[i] * R, x1 = ex + tr->ring_x[i + 1] * R, z1 = ez + tr->ring_z[i + 1] * R;
        float yl = ey + tr->ring_lo * R, yh = ey + tr->ring_hi * R;
        Vert q[4] = {{tr->ring_u0[i], tr->ring_vb[i], tr->ring_cb[i], x0, yl, z0}, {tr->ring_u1[i], tr->ring_vb[i], tr->ring_cb[i + 1], x1, yl, z1},
                     {tr->ring_u1[i], tr->ring_vt[i], tr->ring_ct[i + 1], x1, yh, z1}, {tr->ring_u0[i], tr->ring_vt[i], tr->ring_ct[i], x0, yh, z0}};
        *w++ = q[0]; *w++ = q[1]; *w++ = q[2]; *w++ = q[0]; *w++ = q[2]; *w++ = q[3];
    }
    int nmount = (int)(w - v1);
    c->vb = w;
    ge_put(&c->l, GE(GE_ZTE, 0));
    ge_put(&c->l, GE(GE_FGE, 0));
    bind(c, dome ? tr->tex[tr->sky_dome] : NULL, NULL);
    ge_draw(&c->l, 3, v0, ndome);
    bind(c, NULL, NULL);
    ge_draw(&c->l, 3, vs, nskirt);
    if (ncloud) {
        ge_put(&c->l, GE(GE_ATE, 0));
        ge_put(&c->l, GE(GE_ABE, 1));
        bind(c, tr->tex[tr->sky_cloud], NULL);
        ge_draw(&c->l, 3, vc, ncloud);
        ge_put(&c->l, GE(GE_ABE, 0));
        ge_put(&c->l, GE(GE_ATE, 1));
    }
    if (tr->sky_tex >= 0 && tr->sky_tex < tr->ntex) {
        ge_put(&c->l, GE(GE_ATE, 0));
        ge_put(&c->l, GE(GE_ABE, 1));
        bind(c, tr->tex[tr->sky_tex], NULL);
        ge_draw(&c->l, 3, v1, nmount);
        ge_put(&c->l, GE(GE_ABE, 0));
        ge_put(&c->l, GE(GE_ATE, 1));
    }
    ge_put(&c->l, GE(GE_FGE, 1));
    ge_put(&c->l, GE(GE_ZTE, 1));
}

static int emit_clipped(Ctx *c, const Group *g, const Vert *verts, const Plane *pl, const float *org) {
    int ntri = g->count / 3, out = 0;
    Vert *start = c->vb;
    for (int t = 0; t < ntri; t++) {
        CV poly[12], tmp[12];
        const Vert *s = &verts[g->first + t * 3];
        /* quick accept: all three corners inside every clip plane */
        int inside = 1;
        for (int p = 0; pl && p < 5 && inside; p++)
            for (int k = 0; k < 3; k++)
                if (pdist(&pl[p], s[k].x, s[k].y, s[k].z) < 0) { inside = 0; break; }
        if (inside) {
            if (c->vb + 3 > c->vend) { c->st->overflow = 1; break; }
            c->vb[0] = s[0]; c->vb[1] = s[1]; c->vb[2] = s[2];
            c->vb += 3;
            out++;
            continue;
        }
        for (int k = 0; k < 3; k++) to_cv(&poly[k], &s[k]);
        int n = clip_poly(poly, 3, tmp, pl, 5);
        if (n < 3) continue;
        if (c->vb + (n - 2) * 3 > c->vend) { c->st->overflow = 1; break; }
        for (int i = 1; i + 1 < n; i++) {
            from_cv(c->vb++, &poly[0]);
            from_cv(c->vb++, &poly[i]);
            from_cv(c->vb++, &poly[i + 1]);
            out++;
        }
    }
    if (org)   /* moved to the render origin on the CPU (see s_zero) */
        for (Vert *v = start; v < c->vb; v++) { v->x -= org[0]; v->y -= org[1]; v->z -= org[2]; }
    if (out) ge_draw(&c->l, 3, start, out * 3);
    return out;
}

/* small triangles (skid marks, shadow grids): only the near plane matters (they cannot reach past the guard band
   unless they cross it); triangles reaching behind it are dropped instead of clipped */
static int emit_near(Ctx *c, const Group *g, const Vert *verts, const Plane *pl, const float *org) {
    int ntri = g->count / 3, out = 0;
    Vert *start = c->vb;
    const Plane *np = &pl[0];
    for (int t = 0; t < ntri; t++) {
        const Vert *s = &verts[g->first + t * 3];
        if (np && (pdist(np, s[0].x, s[0].y, s[0].z) < 0 || pdist(np, s[1].x, s[1].y, s[1].z) < 0 ||
                   pdist(np, s[2].x, s[2].y, s[2].z) < 0)) continue;
        if (c->vb + 3 > c->vend) { c->st->overflow = 1; break; }
        c->vb[0] = s[0]; c->vb[1] = s[1]; c->vb[2] = s[2];
        if (org)
            for (int k = 0; k < 3; k++) { c->vb[k].x -= org[0]; c->vb[k].y -= org[1]; c->vb[k].z -= org[2]; }
        c->vb += 3;
        out++;
    }
    if (out) ge_draw(&c->l, 3, start, out * 3);
    return out;
}

/* world matrix relative to the render origin (see SceneIn.org) */
/* Dynamic world-space geometry (car shadows, skid marks, glares) is moved to the render origin on the CPU: the GE
   computes with 24-bit floats, so vertices sent with absolute coordinates (industrial/castle reach 7 km: 6 cm
   steps) wobbled as the cars moved (user, industrial brake lights, 2026-12-11) */
static const float s_zero[3] = {0, 0, 0};
#define REBASE_DIST 60.0f   /* track groups within this distance of the eye (beyond their radius) */
static void put_world(Ctx *c, const float *m, const float *org) {
    float t[16];
    for (int k = 0; k < 16; k++) t[k] = m[k];
    t[12] -= org[0]; t[13] -= org[1]; t[14] -= org[2];
    ge_matrix43(&c->l, GE_WORLDN, GE_WORLDD, t);
}

static void emit_car(Ctx *c, const SceneIn *in, const CarInst *ci, const Plane *fr) {
    const CarModel *m = ci->model;
    float x = ci->m[12], y = ci->m[13], z = ci->m[14];
    for (int p = 0; p < 6; p++)
        if (pdist(&fr[p], x, y, z) < -m->radius) return;
    float dx = x - in->eye[0], dy = y - in->eye[1], dz = z - in->eye[2];
    float d = __builtin_sqrtf(dx * dx + dy * dy + dz * dz);
    int lod = d < 9 ? 0 : d < 30 ? 1 : d < 70 ? 2 : 3;
    put_world(c, ci->m, in->org);
    int cur = 0;   /* matrix in the GE: 0 body, 1..4 wheel */
    /* opaque pass: the page alpha is a reflectivity mask, so the alpha test is on only for cut-out batches
       (rims); the blended pass keeps the global test. With the top down the cockpit is drawn too (near LODs). */
    unsigned skip = ci->roof_down ? BATCH_ROOF_UP : BATCH_ROOF_DOWN;
    int nsets = ci->roof_down && lod <= 1 && m->int_count ? 2 : 1;
    int ate = 0;
    ge_put(&c->l, GE(GE_ATE, 0));
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 1) {
            /* translucent batches (wheel-arch shadows, glass): no alpha test, which cut their soft rims at 0x80
               into hard black arcs over the tyres (user photo 2026-12-11) */
            if (ate) ge_put(&c->l, GE(GE_ATE, 0));
            ate = 0;
            ge_put(&c->l, GE(GE_ABE, 1));
            ge_put(&c->l, GE(GE_ZMSK, 1));
        }
        for (int set = 0; set < nsets; set++) {
            const Batch *b = m->batches + (set ? m->int_first : m->lod_first[lod]);
            int n = set ? (int)m->int_count : (int)m->lod_count[lod];
            for (int i = 0; i < n; i++) {
                if (((b[i].flags & BATCH_BLEND) != 0) != pass || (b[i].flags & (skip | BATCH_HANDS))) continue;
                int part = b[i].part <= 4 ? b[i].part : 0;
                if (part != cur) {
                    put_world(c, part ? ci->wm[part - 1] : ci->m, in->org);
                    cur = part;
                }
                if (pass == 0 && ((b[i].flags & BATCH_CUTOUT) != 0) != ate) {
                    ate ^= 1;
                    ge_put(&c->l, GE(GE_ATE, ate));
                }
                if ((b[i].flags & BATCH_DECAL) && !ci->decal) continue;
                const TexRec *t = (b[i].flags & BATCH_DECAL) ? ci->decal
                                : (b[i].page >= 0 && b[i].page < m->npages) ? m->pages[b[i].page] : NULL;
                bind(c, t, (b[i].flags & BATCH_DECAL) ? NULL : batch_clut(t, b[i].flags, ci->clut));
                const Vert *vb = (ci->dverts && b[i].first < m->ndeform) ? ci->dverts : m->verts;
                ge_draw(&c->l, 3, vb + b[i].first, b[i].count);
                c->st->car_tris += b[i].count / 3;
            }
        }
        if (pass == 1) {
            ge_put(&c->l, GE(GE_ZMSK, 0));
            ge_put(&c->l, GE(GE_ABE, 0));
            ge_put(&c->l, GE(GE_ATE, 1));
        }
    }
    /* reflection pass (CarExtEnv / CarWindow, near LODs): the batch again with the sphere map SPC1..3, UV from the
       normal by the GE's environment mapping (lights 0/1 = camera right/up, set in scene_build), added with the
       map's alpha; same positions and matrix, so the depth test (GEQUAL) passes on the drawn surface */
    if (lod <= 1 && m->env && in->env_tex[0]) {
        const Batch *b = m->batches + m->lod_first[lod];
        int n = (int)m->lod_count[lod], on = 0;
        for (int i = 0; i < n; i++) {
            if (!(b[i].flags & BATCH_ENV) || (b[i].flags & skip)) continue;
            const EnvVert *ev = m->env;
            if (ci->dverts && b[i].first < m->ndeform) {   /* dented: the deformed copy of the stream */
                if (!ci->denv) continue;
                ev = ci->denv;
            }
            if (b[i].pad2 + b[i].count > m->nenv) continue;
            const TexRec *t = in->env_tex[(b[i].flags >> 12) & 3];
            if (!t) continue;
            if (!on) {
                on = 1;
                if (cur) { put_world(c, ci->m, in->org); cur = 0; }
                ge_put(&c->l, GE(GE_VTYPE, 0x1A0));           /* normal s8, position float */
                ge_put(&c->l, GE(0xC0, 2));                    /* TMAP: environment map */
                ge_put(&c->l, GE(0xC1, 0 | (1 << 8)));         /* u from light 0, v from light 1 */
                ge_put(&c->l, GE(GE_FGE, 0));
                ge_put(&c->l, GE(GE_ATE, 0));
                ge_put(&c->l, GE(GE_ABE, 1));
                ge_put(&c->l, GE(GE_ZMSK, 1));
                ge_put(&c->l, GE(GE_BLEND, 2 | (10 << 4)));   /* src alpha, fixed B = 1: added */
                ge_put(&c->l, GE(0xE1, 0xFFFFFF));
                ge_put(&c->l, GE(0x55, 0xFFFFFF));             /* material colour (no vertex colour) */
                ge_put(&c->l, GE(0x58, 0xFF));
            }
            bind(c, t, NULL);
            ge_draw(&c->l, 3, ev + b[i].pad2, b[i].count);
        }
        if (on) {
            ge_put(&c->l, GE(GE_BLEND, 2 | (3 << 4)));
            ge_put(&c->l, GE(GE_ZMSK, 0));
            ge_put(&c->l, GE(GE_ABE, 0));
            ge_put(&c->l, GE(GE_FGE, 1));
            ge_put(&c->l, GE(0xC0, 0));                        /* TMAP: UV */
            ge_put(&c->l, GE(GE_VTYPE, VT_TCV));
        }
    }
}

void scene_build(const SceneIn *in, uint32_t *list, int list_words, Vert *vbuf, int vbuf_verts, SceneStats *st) {
    const Track *tr = in->track;
    Ctx c;
    c.l.p = list;
    c.l.end = list + list_words - 8;   /* room for the final commands */
    c.vb = vbuf;
    c.vend = vbuf + vbuf_verts;
    c.cur_tex = 0;
    c.textures = in->textures;
    c.st = st;
    st->tris = st->groups = st->clipped_groups = st->clipped_tris = st->car_tris = st->tex_binds = 0;
    st->overflow = 0;

    const float *v = in->view;
    float kx = in->kx, ky = in->ky, vd = in->view_dist;
    Plane fr[6] = {
        world_plane(v, 0, 0, -1, -NEAR_Z), world_plane(v, 0, 0, 1, vd),
        world_plane(v, -kx, 0, -1, 0), world_plane(v, kx, 0, -1, 0),
        world_plane(v, 0, -ky, -1, 0), world_plane(v, 0, ky, -1, 0),
    };
    Plane clip[5] = {
        world_plane(v, 0, 0, -1, -NEAR_Z),
        world_plane(v, -kx, 0, -GUARD, 0), world_plane(v, kx, 0, -GUARD, 0),
        world_plane(v, 0, -ky, -GUARD, 0), world_plane(v, 0, ky, -GUARD, 0),
    };

    float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    put_world(&c, ident, in->org);   /* track, sky, shadows: world-space vertices */
    ge_put(&c.l, GE(GE_VTYPE, VT_TCV));
    ge_put(&c.l, GE(GE_TMODE, 1));          /* swizzled; ge_texture sets the mip levels */
    c.use_mips = in->use_mips;
    if (c.use_mips) {
        /* TFLT: mag linear, min linear between the two nearest mip levels (trilinear). With the nearest level
           (until 2026-12-12) the level boundary showed as an edge travelling along the road ahead (user, PSP) */
        ge_put(&c.l, GE(0xC6, (1 << 8) | 7));
        /* TLEVEL: auto, bias (s8 in 1/16 levels, bits 16..23). The PSP's level choice on 480x272 came out a level
           too coarse: the road and rock textures looked soft (user, PSP, 2026-12-14) */
        ge_put(&c.l, GE(0xC8, (in->mip_bias & 0xFF) << 16));
    }
    ge_put(&c.l, GE(GE_TPSM, 5));           /* GU_PSM_T8 */
    ge_put(&c.l, GE(GE_CMODE, 3 | (0xFF << 8)));   /* palette 8888, mask 0xff */

    if (!(in->skip & 1024)) emit_sky(&c, in);   /* 1024: autotest holes */

    /* visibility */
    int nvis = 0;
    int ntex = tr->ntex < MAX_TEX ? tr->ntex : MAX_TEX;
    for (int i = 0; i < ntex; i++) s_count[i] = 0;
    int untex = 0;
    /* culling cells: a cell outside one plane drops all its groups; a cell inside all planes takes them unchecked */
    int ncell = tr->ncells && tr->cells ? tr->ncells : 1;
    for (int ci = 0; ci < ncell && nvis < MAX_VIS; ci++) {
      int gfirst = 0, gcount = tr->ngroups, all_in = 0;
      if (tr->ncells && tr->cells) {
        const TrackCell *cc = &tr->cells[ci];
        int out = 0;
        all_in = 1;
        for (int p = 0; p < 6 && !out; p++) {
            const Plane *pl = &fr[p];
            /* corner farthest along the normal (in) and nearest (fully inside test) */
            float px = pl->nx >= 0 ? cc->x1 : cc->x0, py = pl->ny >= 0 ? cc->y1 : cc->y0, pz = pl->nz >= 0 ? cc->z1 : cc->z0;
            float qx = pl->nx >= 0 ? cc->x0 : cc->x1, qy = pl->ny >= 0 ? cc->y0 : cc->y1, qz = pl->nz >= 0 ? cc->z0 : cc->z1;
            if (pdist(pl, px, py, pz) < 0) out = 1;
            else if (pdist(pl, qx, qy, qz) < 0) all_in = 0;
        }
        if (out) continue;
        gfirst = (int)cc->first;
        gcount = (int)cc->count;
      }
      for (int gk = 0; gk < gcount && nvis < MAX_VIS; gk++) {
        int i = tr->ncells && tr->cells ? (int)tr->cell_groups[gfirst + gk] : gfirst + gk;
        const Group *g = &tr->groups[i];
        if (g->flags & 0x90) continue;   /* library prop template (instanced by mission.c) / smashed box (objects.c) */
        float r = g->r;
        if (all_in) goto visible;
        if (pdist(&fr[0], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[1], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[2], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[3], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[4], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[5], g->cx, g->cy, g->cz) < -r) continue;
      visible:
        s_vis[nvis++] = i;
        if (g->tex >= 0 && g->tex < ntex) s_count[g->tex]++;
        else untex++;
      }
    }
    /* counting sort by texture: one texture/palette bind per texture and frame */
    int pos = untex;
    for (int i = 0; i < ntex; i++) { s_start[i] = pos; pos += s_count[i]; }
    int upos = 0;
    for (int k = 0; k < nvis; k++) {
        const Group *g = &tr->groups[s_vis[k]];
        if (g->tex >= 0 && g->tex < ntex) s_sorted[s_start[g->tex]++] = s_vis[k];
        else s_sorted[upos++] = s_vis[k];
    }

    /* opaque groups in texture order; translucent ones (flag 2: tree shadows, water, neon) collected for later */
    int nblend = 0, world0 = 0;   /* world0: the GE's world matrix is the plain identity (rebased vertices) */
    /* back faces culled only in groups with back-to-back plates (group flag 0x200, convert.py: signs are a front
       and a back plate in one plane that z-fought, autobahn 374 pairs); culling every group cut out faces the data
       winds the other way (gaps at wall bases) */
    int cull_on = 0;
    ge_put(&c.l, GE(GE_CULLE, 0));
    for (int pass = 0; pass < 2; pass++) {
      int n = pass ? nblend : nvis;
      if (pass) {
          if (!nblend) break;
          /* back to front (insertion sort by squared distance, few groups) */
          for (int i = 1; i < nblend; i++) {
              int gi = s_blend[i];
              float di = s_bdist[i];
              int j = i - 1;
              while (j >= 0 && s_bdist[j] < di) { s_blend[j + 1] = s_blend[j]; s_bdist[j + 1] = s_bdist[j]; j--; }
              s_blend[j + 1] = gi; s_bdist[j + 1] = di;
          }
          ge_put(&c.l, GE(GE_ATE, 0));
          ge_put(&c.l, GE(GE_ABE, 1));
          ge_put(&c.l, GE(GE_ZMSK, 1));
          zbias(&c.l, 1);
      }
      for (int k = 0; k < n; k++) {
        const Group *g = &tr->groups[pass ? s_blend[k] : s_sorted[k]];
        if (!pass && (g->flags & 2)) {
            if (nblend < MAX_BLEND && !(in->skip & 1)) {
                float dx = g->cx - in->eye[0], dy = g->cy - in->eye[1], dz = g->cz - in->eye[2];
                s_bdist[nblend] = dx * dx + dy * dy + dz * dz;
                s_blend[nblend++] = s_sorted[k];
            }
            continue;
        }
        {
            int want = (g->flags & 0x200) && !(in->skip & 512);
            if (want != cull_on) { ge_put(&c.l, GE(GE_CULLE, want)); cull_on = want; }
        }
        bind(&c, (g->tex >= 0 && g->tex < tr->ntex) ? tr->tex[g->tex] : NULL, NULL);
        /* UV animation (LayerUVAnimate 0x448cc0): V scrolls by frac(t x 128 x speed x 0.0001) */
        if (g->flags & 0x20) {
            float x = in->time * 128.0f * (float)(int32_t)g->pad * 0.0001f;
            ge_put(&c.l, GE(0x4B, ge_f24(x - (float)(int)x)));
        }
        int needs_clip = 0;
        if (in->clip) {
            float r = g->r;
            needs_clip = pdist(&clip[0], g->cx, g->cy, g->cz) < r + 0.5f ||
                         pdist(&clip[1], g->cx, g->cy, g->cz) < r || pdist(&clip[2], g->cx, g->cy, g->cz) < r ||
                         pdist(&clip[3], g->cx, g->cy, g->cz) < r || pdist(&clip[4], g->cx, g->cy, g->cz) < r;
        }
        /* groups near the eye go through the CPU with their vertices moved to the render origin: the GE's 24-bit
           arithmetic on absolute coordinates (industrial/castle/alps reach 5.7..7.2 km) shook the nearby track
           as the camera turned (user, industrial, 2026-12-11); far groups keep the absolute path (sub-pixel) */
        float gdx = g->cx - in->eye[0], gdy = g->cy - in->eye[1], gdz = g->cz - in->eye[2];
        float gnear = g->r + REBASE_DIST;
        int rebase = gdx * gdx + gdy * gdy + gdz * gdz < gnear * gnear;
        if ((needs_clip || rebase) != world0) {
            world0 = needs_clip || rebase;
            put_world(&c, ident, world0 ? s_zero : in->org);
        }
        if (needs_clip || rebase) {
            int n = emit_clipped(&c, g, tr->verts, needs_clip ? clip : NULL, in->org);
            if (needs_clip) st->clipped_groups++;
            st->clipped_tris += n;
            st->tris += n;
        } else {
            ge_draw(&c.l, 3, tr->verts + g->first, g->count);
            st->tris += g->count / 3;
        }
        if (g->flags & 0x20) ge_put(&c.l, GE(0x4B, 0));
        st->groups++;
      }
      if (pass) {
          ge_put(&c.l, GE(GE_ZMSK, 0));
          ge_put(&c.l, GE(GE_ABE, 0));
          ge_put(&c.l, GE(GE_ATE, 1));
          zbias(&c.l, 0);
      }
    }

    ge_put(&c.l, GE(GE_CULLE, 0));
    /* car shadows: SHAD texture blended over the ground, no depth write, no alpha test (soft rim), before
       the cars */
    if (in->nshadow && in->shadow_v) {
        put_world(&c, ident, s_zero);   /* rebased on the CPU (emit_near), see s_zero */
        bind(&c, in->shadow_tex, NULL);
        ge_put(&c.l, GE(GE_ATE, 0));
        ge_put(&c.l, GE(GE_ABE, 1));
        ge_put(&c.l, GE(GE_ZMSK, 1));
        zbias(&c.l, 1);
        for (int i = 0; i < in->nshadow; i++) {
            const Group *g = &in->shadow_g[i];
            int vis = 1;
            for (int p = 0; p < 6 && vis; p++) vis = pdist(&fr[p], g->cx, g->cy, g->cz) >= -g->r;
            if (!vis) continue;
            int need = in->clip && (pdist(&clip[0], g->cx, g->cy, g->cz) < g->r + 0.5f ||
                                    pdist(&clip[1], g->cx, g->cy, g->cz) < g->r ||
                                    pdist(&clip[2], g->cx, g->cy, g->cz) < g->r ||
                                    pdist(&clip[3], g->cx, g->cy, g->cz) < g->r ||
                                    pdist(&clip[4], g->cx, g->cy, g->cz) < g->r);
            st->tris += emit_near(&c, g, in->shadow_v, need ? clip : NULL, in->org);
        }
        ge_put(&c.l, GE(GE_ZMSK, 0));
        zbias(&c.l, 0);
        ge_put(&c.l, GE(GE_ABE, 0));
        ge_put(&c.l, GE(GE_ATE, 1));
    }

    /* skid marks: same pass as the shadows (blended, no depth write, no alpha test) */
    if (in->nskid && in->skid_v && in->skid_tex) {
        put_world(&c, ident, s_zero);
        bind(&c, in->skid_tex, NULL);
        ge_put(&c.l, GE(GE_ATE, 0));
        ge_put(&c.l, GE(GE_ABE, 1));
        ge_put(&c.l, GE(GE_ZMSK, 1));
        zbias(&c.l, 1);
        for (int i = 0; i < in->nskid; i++) {
            const Group *g = &in->skid_g[i];
            if (!g->count) continue;
            int vis = 1;
            for (int p = 0; p < 6 && vis; p++) vis = pdist(&fr[p], g->cx, g->cy, g->cz) >= -g->r;
            if (!vis) continue;
            int need = in->clip && (pdist(&clip[0], g->cx, g->cy, g->cz) < g->r + 0.5f ||
                                    pdist(&clip[1], g->cx, g->cy, g->cz) < g->r ||
                                    pdist(&clip[2], g->cx, g->cy, g->cz) < g->r ||
                                    pdist(&clip[3], g->cx, g->cy, g->cz) < g->r ||
                                    pdist(&clip[4], g->cx, g->cy, g->cz) < g->r);
            st->tris += emit_near(&c, g, in->skid_v, need ? clip : NULL, in->org);
        }
        ge_put(&c.l, GE(GE_ZMSK, 0));
        zbias(&c.l, 0);
        ge_put(&c.l, GE(GE_ABE, 0));
        ge_put(&c.l, GE(GE_ATE, 1));
    }

    if (in->env_tex[0]) {   /* reflection basis: lights 0/1 (directional) = camera right / up in world space */
        ge_put(&c.l, GE(0x5F, 0));
        ge_put(&c.l, GE(0x60, 0));
        for (int k = 0; k < 3; k++) {
            ge_put(&c.l, GE(0x63 + k, ge_f24(v[k * 4])));
            ge_put(&c.l, GE(0x66 + k, ge_f24(v[k * 4 + 1])));
        }
    }
    for (int i = 0; i < in->ncars && !(in->skip & 2); i++) emit_car(&c, in, &in->cars[i], fr);
    st->tris += st->car_tris;

    put_world(&c, ident, in->org);
    /* night / dusk (approximation; the original's night lighting is not decoded): the whole frame so far is
       multiplied by a dark blue colour with one screen sprite (through mode), the light glares stay bright */
    if (in->night_mul) {
        static Vert nq[2] __attribute__((aligned(16)));
        typedef struct { uint32_t c; float x, y, z; } CV2;
        CV2 *q = (CV2 *)nq;
        q[0].c = q[1].c = 0xFF000000u | in->night_mul;
        q[0].x = 0; q[0].y = 0; q[0].z = 0;
        q[1].x = 480; q[1].y = 272; q[1].z = 0;
        ge_put(&c.l, GE(GE_VTYPE, (7u << 2) | (3u << 7) | (1u << 23)));   /* colour 8888, float xyz, through mode */
        ge_put(&c.l, GE(GE_TME, 0));
        ge_put(&c.l, GE(GE_FGE, 0));
        ge_put(&c.l, GE(GE_ZTE, 0));
        ge_put(&c.l, GE(GE_ATE, 0));
        ge_put(&c.l, GE(GE_ABE, 1));
        ge_put(&c.l, GE(GE_BLEND, 10 | (0 << 4)));   /* src x fixed 0 + dst x src colour */
        ge_put(&c.l, GE(0xE0, 0));                    /* FIXA = black */
        ge_draw(&c.l, 6, q, 2);
        ge_put(&c.l, GE(GE_BLEND, 2 | (3 << 4)));
        ge_put(&c.l, GE(GE_ABE, 0));
        ge_put(&c.l, GE(GE_ATE, 1));
        ge_put(&c.l, GE(GE_ZTE, 1));
        ge_put(&c.l, GE(GE_FGE, 1));
        ge_put(&c.l, GE(GE_VTYPE, VT_TCV));
        c.cur_tex = 0;   /* texturing state unknown: the next bind switches it on again */
    }

    /* car light glares (R3DCar_DrawGlare 0x43cdd0): screen-aligned sprites, added onto the frame (source alpha x
       vertex colour, destination x 1), depth tested so bodies and scenery in front hide them, no depth write */
    if (in->nglare[0] + in->nglare[1]) {
        ge_put(&c.l, GE(GE_ATE, 0));
        ge_put(&c.l, GE(GE_ABE, 1));
        ge_put(&c.l, GE(GE_ZMSK, 1));
        ge_put(&c.l, GE(GE_BLEND, 2 | (10 << 4)));   /* src alpha, fixed B */
        ge_put(&c.l, GE(0xE1, 0xFFFFFF));             /* FIXB = 1 */
        for (int p = 0; p < 2; p++)
            if (in->nglare[p] && in->glare_tex[p]) {
                bind(&c, in->glare_tex[p], NULL);
                int n = in->nglare[p];
                if (c.vb + n > c.vend) { st->overflow = 1; continue; }
                Vert *q = c.vb;
                for (int k = 0; k < n; k++) {
                    q[k] = in->glare_v[p][k];
                    q[k].x -= in->org[0]; q[k].y -= in->org[1]; q[k].z -= in->org[2];
                }
                c.vb += n;
                put_world(&c, ident, s_zero);
                ge_draw(&c.l, 6, q, n);
            }
        ge_put(&c.l, GE(GE_BLEND, 2 | (3 << 4)));    /* back to src alpha, 1 - src alpha */
        ge_put(&c.l, GE(GE_ZMSK, 0));
        ge_put(&c.l, GE(GE_ABE, 0));
        ge_put(&c.l, GE(GE_ATE, 1));
    }
    if (c.use_mips) ge_put(&c.l, GE(0xC6, (1 << 8) | 1));   /* back to linear / linear for the HUD and cockpit */
    ge_put(&c.l, GE(GE_TMODE, 1));
    c.l.end += 8;
    if (c.l.p >= c.l.end - 8) st->overflow = 1;
    ge_put(&c.l, GE(GE_RET, 0));
    st->words = (int)(c.l.p - list);
}
