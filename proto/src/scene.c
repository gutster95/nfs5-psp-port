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
    int textures;
    SceneStats *st;
} Ctx;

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
    ge_texture(&c->l, tex_pixels(t), t->w, t->h, pal);
    c->st->tex_binds++;
}

static void emit_sky(Ctx *c, const SceneIn *in) {
    const Track *tr = in->track;
    float R = in->view_dist * 0.8f;
    const int SEG = SKY_SEG;
    int nv = SEG * 6 * 2;
    if (c->vb + nv > c->vend) return;
    Vert *v0 = c->vb;
    Vert *w = c->vb;
    float ex = in->eye[0], ey = in->eye[1], ez = in->eye[2];
    float hb = ey - R * 0.04f, ht = ey + R * 0.30f, hz = ey + R * 0.9f;   /* band bottom/top, zenith */
    uint32_t top = tr->sky_top | 0xFF000000u, hor = tr->sky_horizon | 0xFF000000u;
    /* gradient dome band (untextured): horizon colour at the band top, sky colour at the zenith */
    for (int i = 0; i < SEG; i++) {
        float x0 = ex + s_cos[i] * R, z0 = ez + s_sin[i] * R, x1 = ex + s_cos[i + 1] * R, z1 = ez + s_sin[i + 1] * R;
        Vert q[4] = {{0, 0, hor, x0, ht - R * 0.05f, z0}, {0, 0, hor, x1, ht - R * 0.05f, z1},
                     {0, 0, top, x1 * 0.3f + ex * 0.7f, hz, z1 * 0.3f + ez * 0.7f},
                     {0, 0, top, x0 * 0.3f + ex * 0.7f, hz, z0 * 0.3f + ez * 0.7f}};
        *w++ = q[0]; *w++ = q[1]; *w++ = q[2]; *w++ = q[0]; *w++ = q[2]; *w++ = q[3];
    }
    int nband = (int)(w - v0);
    Vert *v1 = w;
    /* mountain panorama: the 256x256 'horz' image holds two 256x128 strips, each spread over half the circle */
    for (int i = 0; i < SEG; i++) {
        float x0 = ex + s_cos[i] * R, z0 = ez + s_sin[i] * R, x1 = ex + s_cos[i + 1] * R, z1 = ez + s_sin[i + 1] * R;
        int half = i >= SEG / 2;
        float u0 = (float)(i % (SEG / 2)) / (SEG / 2), u1 = (float)(i % (SEG / 2) + 1) / (SEG / 2);
        float vt = half ? 0.5f : 0.0f, vb = vt + 0.5f;
        Vert q[4] = {{u0, vb, 0xFFFFFFFFu, x0, hb, z0}, {u1, vb, 0xFFFFFFFFu, x1, hb, z1},
                     {u1, vt, 0xFFFFFFFFu, x1, ht, z1}, {u0, vt, 0xFFFFFFFFu, x0, ht, z0}};
        *w++ = q[0]; *w++ = q[1]; *w++ = q[2]; *w++ = q[0]; *w++ = q[2]; *w++ = q[3];
    }
    int nmount = (int)(w - v1);
    c->vb = w;
    ge_put(&c->l, GE(GE_ZTE, 0));
    ge_put(&c->l, GE(GE_FGE, 0));
    bind(c, NULL, NULL);
    ge_draw(&c->l, 3, v0, nband);
    if (tr->sky_tex >= 0 && tr->sky_tex < tr->ntex) {
        bind(c, tr->tex[tr->sky_tex], NULL);
        ge_draw(&c->l, 3, v1, nmount);
    }
    ge_put(&c->l, GE(GE_FGE, 1));
    ge_put(&c->l, GE(GE_ZTE, 1));
}

static int emit_clipped(Ctx *c, const Group *g, const Vert *verts, const Plane *pl) {
    int ntri = g->count / 3, out = 0;
    Vert *start = c->vb;
    for (int t = 0; t < ntri; t++) {
        CV poly[12], tmp[12];
        const Vert *s = &verts[g->first + t * 3];
        /* quick accept: all three corners inside every clip plane */
        int inside = 1;
        for (int p = 0; p < 5 && inside; p++)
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
    if (out) ge_draw(&c->l, 3, start, out * 3);
    return out;
}

static void emit_car(Ctx *c, const SceneIn *in, const CarInst *ci, const Plane *fr) {
    const CarModel *m = ci->model;
    float x = ci->m[12], y = ci->m[13], z = ci->m[14];
    for (int p = 0; p < 6; p++)
        if (pdist(&fr[p], x, y, z) < -m->radius) return;
    float dx = x - in->eye[0], dy = y - in->eye[1], dz = z - in->eye[2];
    float d = __builtin_sqrtf(dx * dx + dy * dy + dz * dz);
    int lod = d < 9 ? 0 : d < 30 ? 1 : d < 70 ? 2 : 3;
    ge_matrix43(&c->l, GE_WORLDN, GE_WORLDD, ci->m);
    int cur = 0;   /* matrix in the GE: 0 body, 1..4 wheel */
    /* opaque pass: the page alpha is a reflectivity mask, so the alpha test is on only for cut-out batches
       (rims); the blended pass keeps the global test. With the top down the cockpit is drawn too (near LODs). */
    unsigned skip = ci->roof_down ? BATCH_ROOF_UP : BATCH_ROOF_DOWN;
    int nsets = ci->roof_down && lod <= 1 && m->int_count ? 2 : 1;
    int ate = 0;
    ge_put(&c->l, GE(GE_ATE, 0));
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 1) {
            if (!ate) ge_put(&c->l, GE(GE_ATE, 1));
            ate = 1;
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
                    ge_matrix43(&c->l, GE_WORLDN, GE_WORLDD, part ? ci->wm[part - 1] : ci->m);
                    cur = part;
                }
                if (pass == 0 && ((b[i].flags & BATCH_CUTOUT) != 0) != ate) {
                    ate ^= 1;
                    ge_put(&c->l, GE(GE_ATE, ate));
                }
                const TexRec *t = (b[i].page >= 0 && b[i].page < m->npages) ? m->pages[b[i].page] : NULL;
                bind(c, t, batch_clut(t, b[i].flags, ci->clut, ci->iclut));
                const Vert *vb = (ci->dverts && b[i].first < m->ndeform) ? ci->dverts : m->verts;
                ge_draw(&c->l, 3, vb + b[i].first, b[i].count);
                c->st->car_tris += b[i].count / 3;
            }
        }
        if (pass == 1) {
            ge_put(&c->l, GE(GE_ZMSK, 0));
            ge_put(&c->l, GE(GE_ABE, 0));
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
    ge_matrix43(&c.l, GE_WORLDN, GE_WORLDD, ident);
    ge_put(&c.l, GE(GE_VTYPE, VT_TCV));
    ge_put(&c.l, GE(GE_TMODE, 1));          /* swizzled, no mipmaps */
    ge_put(&c.l, GE(GE_TPSM, 5));           /* GU_PSM_T8 */
    ge_put(&c.l, GE(GE_CMODE, 3 | (0xFF << 8)));   /* palette 8888, mask 0xff */

    emit_sky(&c, in);

    /* visibility */
    int nvis = 0;
    int ntex = tr->ntex < MAX_TEX ? tr->ntex : MAX_TEX;
    for (int i = 0; i < ntex; i++) s_count[i] = 0;
    int untex = 0;
    for (int i = 0; i < tr->ngroups && nvis < MAX_VIS; i++) {
        const Group *g = &tr->groups[i];
        if (g->flags & 0x10) continue;   /* library prop template (instanced by mission.c) */
        float r = g->r;
        if (pdist(&fr[0], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[1], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[2], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[3], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[4], g->cx, g->cy, g->cz) < -r) continue;
        if (pdist(&fr[5], g->cx, g->cy, g->cz) < -r) continue;
        s_vis[nvis++] = i;
        if (g->tex >= 0 && g->tex < ntex) s_count[g->tex]++;
        else untex++;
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
    int nblend = 0;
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
      }
      for (int k = 0; k < n; k++) {
        const Group *g = &tr->groups[pass ? s_blend[k] : s_sorted[k]];
        if (!pass && (g->flags & 2)) {
            if (nblend < MAX_BLEND) {
                float dx = g->cx - in->eye[0], dy = g->cy - in->eye[1], dz = g->cz - in->eye[2];
                s_bdist[nblend] = dx * dx + dy * dy + dz * dz;
                s_blend[nblend++] = s_sorted[k];
            }
            continue;
        }
        bind(&c, (g->tex >= 0 && g->tex < tr->ntex) ? tr->tex[g->tex] : NULL, NULL);
        int needs_clip = 0;
        if (in->clip) {
            float r = g->r;
            needs_clip = pdist(&clip[0], g->cx, g->cy, g->cz) < r + 0.5f ||
                         pdist(&clip[1], g->cx, g->cy, g->cz) < r || pdist(&clip[2], g->cx, g->cy, g->cz) < r ||
                         pdist(&clip[3], g->cx, g->cy, g->cz) < r || pdist(&clip[4], g->cx, g->cy, g->cz) < r;
        }
        if (needs_clip) {
            int n = emit_clipped(&c, g, tr->verts, clip);
            st->clipped_groups++;
            st->clipped_tris += n;
            st->tris += n;
        } else {
            ge_draw(&c.l, 3, tr->verts + g->first, g->count);
            st->tris += g->count / 3;
        }
        st->groups++;
      }
      if (pass) {
          ge_put(&c.l, GE(GE_ZMSK, 0));
          ge_put(&c.l, GE(GE_ABE, 0));
          ge_put(&c.l, GE(GE_ATE, 1));
      }
    }

    /* car shadows: blended over the ground, no depth write, before the cars */
    if (in->nshadow && in->shadow_v) {
        bind(&c, NULL, NULL);
        ge_put(&c.l, GE(GE_ABE, 1));
        ge_put(&c.l, GE(GE_ZMSK, 1));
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
            if (need) st->tris += emit_clipped(&c, g, in->shadow_v, clip);
            else { ge_draw(&c.l, 3, in->shadow_v + g->first, g->count); st->tris += g->count / 3; }
        }
        ge_put(&c.l, GE(GE_ZMSK, 0));
        ge_put(&c.l, GE(GE_ABE, 0));
    }

    for (int i = 0; i < in->ncars; i++) emit_car(&c, in, &in->cars[i], fr);
    st->tris += st->car_tris;

    ge_matrix43(&c.l, GE_WORLDN, GE_WORLDD, ident);
    c.l.end += 8;
    if (c.l.p >= c.l.end - 8) st->overflow = 1;
    ge_put(&c.l, GE(GE_RET, 0));
    st->words = (int)(c.l.p - list);
}
