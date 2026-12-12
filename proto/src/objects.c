/* Track objects that move or vanish: smackables (signs, cones, posts, parked trucks; physics in orig.c) and boxes
 * that smash on contact (orig.c object_pass).
 *
 * The converter flags the groups of those articles with 0x40 (tools/convert.py build_track). At load every such group
 * is matched to the nearest smackable (or smashing box) of the .col by position (port: the original keeps the article
 * with its object). When an object's pose changes its groups' vertices are rebuilt from a rest copy in place, the
 * way mission.c places its props; a smashed box's groups get flag 0x80 (the scene skips them).
 *
 * Smash animation (animdefs BBOX: 15 PIECE sections, QuatGroup BX01..BX15; selection 0x476380 starts all of them at
 * any speed > 0): the pieces are library templates of the track, tracks/<t>.smp holds their 31 frames (quaternion +
 * position relative to the crate's bottom centre, tools/convert.py build_smash_pieces). Every smashing box gets its own
 * hidden set of piece groups at load; when it smashes they play (frame time fitted to gravity, 0.025 s) and then lie
 * where the last frame put them (LANDFLAT) until the race restarts. Approximations: DIRECTED (the set turned toward the
 * car's travel, presumably) is not applied, the crate's yaw comes from its footprint (pieces are symmetric under 90
 * degree turns). Replays play the objects back from their own event stream (replay.c). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pspkernel.h>
#include "game.h"

typedef struct {
    int group;          /* track group */
    int smack;          /* OSmack index or -1 */
    int box;            /* OObj index or -1 */
    Vert *rest;         /* rest vertices (render space) */
    float c0[3];        /* rest group centre */
} ObjGroup;

int g_objects_flagged, g_objects_bytes;   /* flag-0x40 groups, rest copies (log) */
static ObjGroup *s_og;
static int s_nog;
static uint32_t *s_ver;   /* last drawn version per smackable */
static int s_nver;

/* smash pieces */
static int s_np, s_nf;            /* pieces, frames */
static float s_fdt;               /* frame time */
static float *s_fr;               /* [piece][frame][7]: quaternion x y z w, position (original space) */
static int s_tmpl[32];            /* template group per piece */
typedef struct {
    int box;                      /* OObj index */
    int g0;                       /* first of s_np piece groups */
    float org[3], ex[3], ez[3];   /* crate frame (original space): bottom centre, footprint axes */
    float t;                      /* seconds since the smash, < 0 idle */
} Debris;
static Debris *s_db;
static int s_ndb;

static int load_pieces(const char *path) {
    s_np = 0;
    free(s_fr); s_fr = NULL;
    FILE *f = path ? fopen(path, "rb") : NULL;
    if (!f) return 0;
    uint32_t h[4];
    if (fread(h, 4, 4, f) != 4 || h[0] != 0x5135464e || h[1] == 0 || h[1] > 32 || h[2] == 0 || h[2] > 256) { fclose(f); return 0; }
    memcpy(&s_fdt, &h[3], 4);
    int np = (int)h[1], nf = (int)h[2];
    s_fr = malloc(sizeof(float) * 7 * (size_t)np * (size_t)nf);
    if (!s_fr) { fclose(f); return 0; }
    for (int i = 0; i < np; i++) {
        uint32_t tag;
        if (fread(&tag, 4, 1, f) != 1 || fread(&s_fr[(size_t)i * nf * 7], sizeof(float) * 7, (size_t)nf, f) != (size_t)nf) {
            fclose(f); free(s_fr); s_fr = NULL; return 0;
        }
        s_tmpl[i] = (int)tag;   /* resolved to a group below */
    }
    fclose(f);
    s_np = np; s_nf = nf;
    if (!(s_fdt > 0.001f && s_fdt < 1.0f)) s_fdt = 0.025f;
    return np;
}

/* piece k of debris set b at time t -> its group's vertices */
static void place_piece(Track *t, const Debris *b, int k, float tm) {
    float fpos = tm / s_fdt;
    if (fpos < 0) fpos = 0;
    int f0 = (int)fpos;
    float a = fpos - (float)f0;
    if (f0 >= s_nf - 1) { f0 = s_nf - 1; a = 0; }
    int f1 = f0 + 1 < s_nf ? f0 + 1 : f0;
    const float *A = &s_fr[((size_t)k * s_nf + f0) * 7], *B = &s_fr[((size_t)k * s_nf + f1) * 7];
    float q[4], pos[3];
    float sgn = (A[0] * B[0] + A[1] * B[1] + A[2] * B[2] + A[3] * B[3]) < 0 ? -1.0f : 1.0f;
    for (int i = 0; i < 4; i++) q[i] = A[i] + (B[i] * sgn - A[i]) * a;
    float ql = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (ql < 1e-6f) { q[0] = q[1] = q[2] = 0; q[3] = 1; ql = 1; }
    for (int i = 0; i < 4; i++) q[i] /= ql;
    for (int i = 0; i < 3; i++) pos[i] = A[4 + i] + (B[4 + i] - A[4 + i]) * a;
    /* rotation matrix of q (column vectors applied to a local point) */
    float x = q[0], y = q[1], z = q[2], w = q[3];
    float R[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                     {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                     {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    const Group *tg = &t->groups[s_tmpl[k]];
    Group *g = &t->groups[b->g0 + k];
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    for (uint32_t i = 0; i < g->count; i++) {
        const Vert *sv = &t->verts[tg->first + i];
        Vert *dv = &t->verts[g->first + i];
        *dv = *sv;
        float l[3] = {-sv->x, sv->y, sv->z}, c[3];   /* template: x mirrored */
        for (int r = 0; r < 3; r++) c[r] = R[r][0] * l[0] + R[r][1] * l[1] + R[r][2] * l[2] + pos[r];
        float wpt[3];
        for (int r = 0; r < 3; r++) wpt[r] = b->org[r] + b->ex[r] * c[0] + (r == 1 ? c[1] : 0) + b->ez[r] * c[2];
        dv->x = -wpt[0]; dv->y = wpt[1]; dv->z = wpt[2];
        float pp[3] = {dv->x, dv->y, dv->z};
        for (int r = 0; r < 3; r++) { if (pp[r] < lo[r]) lo[r] = pp[r]; if (pp[r] > hi[r]) hi[r] = pp[r]; }
    }
    g->cx = (lo[0] + hi[0]) * 0.5f; g->cy = (lo[1] + hi[1]) * 0.5f; g->cz = (lo[2] + hi[2]) * 0.5f;
    float dx = hi[0] - g->cx, dy = hi[1] - g->cy, dz = hi[2] - g->cz;
    g->r = sqrtf(dx * dx + dy * dy + dz * dz) + 0.01f;
    sceKernelDcacheWritebackRange(&t->verts[g->first], g->count * sizeof(Vert));
}

static void debris_show(Track *t, const Debris *b, int show) {
    for (int k = 0; k < s_np; k++) {
        Group *g = &t->groups[b->g0 + k];
        g->flags = show ? (g->flags & ~0x80) : (g->flags | 0x80);
    }
    sceKernelDcacheWritebackRange(&t->groups[b->g0], (uint32_t)s_np * sizeof(Group));
}

/* one hidden piece set per smashing box (after the track and the mission props; groups added with track_grow) */
static int debris_setup(Track *t, const OWorld *w, const char *smp) {
    int nbox = 0;
    for (int k = 0; k < w->nobj; k++) nbox += (w->obj[k].flags & 2) != 0;
    if (!nbox || !load_pieces(smp)) return 0;
    uint32_t nv = 0;
    for (int k = 0; k < s_np; k++) {   /* template groups: flag 0x10, FourCC in pad */
        uint32_t tag = (uint32_t)s_tmpl[k];
        s_tmpl[k] = -1;
        for (int i = 0; i < t->ngroups; i++)
            if ((t->groups[i].flags & 0x10) && t->groups[i].pad == tag) { s_tmpl[k] = i; break; }
        if (s_tmpl[k] < 0) { s_np = 0; return 0; }
        nv += t->groups[s_tmpl[k]].count;
    }
    s_db = calloc((size_t)nbox, sizeof(Debris));
    if (!s_db) return 0;
    int g0 = t->ngroups;
    int first = track_grow(t, nbox * s_np, (int)(nv * (uint32_t)nbox));
    if (first < 0) { free(s_db); s_db = NULL; return 0; }
    t->ngroups += nbox * s_np;
    uint32_t vcur = (uint32_t)first;
    for (int k = 0; k < w->nobj; k++) {
        const OObj *o = &w->obj[k];
        if (!(o->flags & 2)) continue;
        Debris *b = &s_db[s_ndb];
        b->box = k; b->g0 = g0 + s_ndb * s_np; b->t = -1;
        float cx = 0, cz = 0;
        for (int c = 0; c < 4; c++) { cx += o->corner[c][0] * 0.25f; cz += o->corner[c][1] * 0.25f; }
        float ux = o->corner[1][0] - o->corner[0][0], uz = o->corner[1][1] - o->corner[0][1], ul = sqrtf(ux * ux + uz * uz);
        if (ul < 1e-4f) { ux = 1; uz = 0; ul = 1; }
        ux /= ul; uz /= ul;
        b->org[0] = cx; b->org[1] = o->bmin[1]; b->org[2] = cz;
        b->ex[0] = ux; b->ex[1] = 0; b->ex[2] = uz;
        b->ez[0] = -uz; b->ez[1] = 0; b->ez[2] = ux;
        for (int p = 0; p < s_np; p++) {
            const Group *tg = &t->groups[s_tmpl[p]];
            Group *g = &t->groups[b->g0 + p];
            *g = *tg;
            g->first = vcur; vcur += tg->count;
            g->flags = (uint16_t)((tg->flags & ~0x10) | 0x40 | 0x80);   /* moving object, hidden */
            g->pad = 0;
            place_piece(t, b, p, 0);
        }
        s_ndb++;
    }
    sceKernelDcacheWritebackRange(&t->groups[g0], (uint32_t)(nbox * s_np) * sizeof(Group));
    g_objects_bytes += (int)(nv * (uint32_t)nbox * sizeof(Vert));
    return s_ndb;
}

/* ambient article animations (tracks/<t>.anm, convert.py anim_deltas): vans, the church bell, the rescue helicopter,
   cranes, workers. Per frame the motion from the placed vertices, looped. Frame time 0.1 s as the original
   (WAnimatableArticleBundle 0x477740 builds the QuatAnim with the constant 0.1 at 0x4779eb; not in the data) */
typedef struct {
    int g0, ng, nf;
    float dt;
    const float *fr;     /* nf x 12: A (row-major), b */
    Vert *rest;          /* the groups' vertices as placed (frame of the .trk) */
    uint32_t nv;
} Anim;
static Anim *s_an;
static int s_nan;
static uint8_t *s_anblob;
static float s_at;       /* animation clock */
int g_anims, g_anim_verts;

static void anims_free(void) {
    for (int i = 0; i < s_nan; i++) free(s_an[i].rest);
    free(s_an); free(s_anblob);
    s_an = NULL; s_anblob = NULL; s_nan = 0; s_at = 0;
}

static int anims_setup(Track *t, const char *path) {
    anims_free();
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    s_anblob = malloc((size_t)n);
    if (!s_anblob || fread(s_anblob, 1, (size_t)n, f) != (size_t)n) { fclose(f); anims_free(); return 0; }
    fclose(f);
    uint32_t h[2];
    memcpy(h, s_anblob, 8);
    if (h[0] != 0x4d35464e || !h[1] || h[1] > 256) { anims_free(); return 0; }   /* 'NF5M' */
    s_an = calloc(h[1], sizeof(Anim));
    if (!s_an) { anims_free(); return 0; }
    long o = 8;
    for (uint32_t i = 0; i < h[1] && o + 16 <= n; i++) {
        uint32_t r[3];
        float dt;
        memcpy(r, s_anblob + o, 12);
        memcpy(&dt, s_anblob + o + 12, 4);
        o += 16;
        long sz = (long)r[2] * 48;
        if (o + sz > n) break;
        Anim *a = &s_an[s_nan];
        a->g0 = (int)r[0]; a->ng = (int)r[1]; a->nf = (int)r[2]; a->dt = dt > 0 ? dt : 0.1f;
        a->fr = (const float *)(s_anblob + o);
        o += sz;
        if (a->g0 < 0 || a->g0 + a->ng > t->ngroups_file || a->nf < 2) continue;
        uint32_t first = t->groups[a->g0].first, last = first;
        for (int g = a->g0; g < a->g0 + a->ng; g++) {
            uint32_t e = t->groups[g].first + t->groups[g].count;
            if (t->groups[g].first < first) first = t->groups[g].first;
            if (e > last) last = e;
        }
        a->nv = last - first;
        a->rest = malloc(sizeof(Vert) * a->nv);
        if (!a->rest) continue;
        memcpy(a->rest, &t->verts[first], sizeof(Vert) * a->nv);
        g_objects_bytes += (int)(sizeof(Vert) * a->nv);
        g_anim_verts += (int)a->nv;
        s_nan++;
    }
    return s_nan;
}

/* eye / back: camera position and view z axis of the last frame (the camera looks along -back; eye NULL = all).
   Articles behind the camera or past `far` are not rebuilt (they cannot be seen; the clock keeps running, so they
   are in phase when they come into view); every visible one is rebuilt every frame */
void objects_animate(Track *t, float dt, const float *eye, const float *back, float far) {
    if (!s_nan || dt <= 0) return;
    s_at += dt;
    for (int i = 0; i < s_nan; i++) {
        Anim *a = &s_an[i];
        if (eye) {
            int vis = 0;
            for (int k = 0; k < a->ng && !vis; k++) {
                const Group *g = &t->groups[a->g0 + k];
                float dx = g->cx - eye[0], dy = g->cy - eye[1], dz = g->cz - eye[2];
                float lim = far + g->r;
                vis = dx * dx + dy * dy + dz * dz < lim * lim && dx * back[0] + dy * back[1] + dz * back[2] < g->r;
            }
            if (!vis) continue;
        }
        /* QuatAnim frame lookup 0x470e90: looped animations take frame index % (frames - 2) and blend to the next,
           so the last frame is never shown */
        int span = a->nf > 2 ? a->nf - 2 : 1;
        float period = span * a->dt, ft = fmodf(s_at, period) / a->dt;
        int k = (int)ft;
        if (k > span - 1) k = span - 1;
        float u = ft - k, m[12];
        const float *p = a->fr + k * 12, *q = p + 12;
        for (int j = 0; j < 12; j++) m[j] = p[j] + (q[j] - p[j]) * u;
        Vert *d = &t->verts[t->groups[a->g0].first];
        for (uint32_t v = 0; v < a->nv; v++) {
            const Vert *s = &a->rest[v];
            d[v] = *s;
            d[v].x = m[0] * s->x + m[1] * s->y + m[2] * s->z + m[9];
            d[v].y = m[3] * s->x + m[4] * s->y + m[5] * s->z + m[10];
            d[v].z = m[6] * s->x + m[7] * s->y + m[8] * s->z + m[11];
        }
        sceKernelDcacheWritebackRange(d, a->nv * sizeof(Vert));
    }
}

void objects_free(void) {
    anims_free();
    for (int i = 0; i < s_nog; i++) free(s_og[i].rest);
    free(s_og); free(s_ver); free(s_db); free(s_fr);
    s_og = NULL; s_ver = NULL; s_nog = s_nver = 0;
    s_db = NULL; s_fr = NULL; s_ndb = s_np = 0;
}

int g_debris_sets;

int objects_setup(Track *t, const OWorld *w, const char *smp) {
    objects_free();
    g_objects_bytes = 0;
    g_debris_sets = debris_setup(t, w, smp);
    {   /* tracks/<t>.anm next to the .smp */
        char ap[256];
        snprintf(ap, sizeof(ap), "%s", smp);
        size_t l = strlen(ap);
        if (l > 4) { memcpy(ap + l - 4, ".anm", 4); g_anim_verts = 0; g_anims = anims_setup(t, ap); }
    }
    int n = 0;
    for (int i = 0; i < t->ngroups_file; i++) n += (t->groups[i].flags & 0x50) == 0x40;
    if (!n) return 0;
    s_og = calloc((size_t)n, sizeof(ObjGroup));
    s_ver = calloc((size_t)(w->nsmk + 1), sizeof(uint32_t));
    if (!s_og || !s_ver) { objects_free(); return -1; }
    s_nver = w->nsmk;
    int bytes = 0;
    for (int i = 0; i < t->ngroups_file; i++) {
        Group *g = &t->groups[i];
        if ((g->flags & 0x50) != 0x40) continue;
        float p[3] = {-g->cx, g->cy, g->cz};   /* original space */
        int best = -1, box = -1;
        float bd = 1e30f;
        for (int k = 0; k < w->nsmk; k++) {
            const OSmack *o = &w->smk[k];
            float dx = p[0] - o->pos0[0], dy = p[1] - o->pos0[1], dz = p[2] - o->pos0[2];
            float d = dx * dx + dy * dy + dz * dz, lim = g->r + sqrtf(o->half0[0] * o->half0[0] + o->half0[1] * o->half0[1] +
                                                                       o->half0[2] * o->half0[2]) + 1.0f;
            if (d < lim * lim && d < bd) { bd = d; best = k; }
        }
        if (best < 0) {   /* smashing boxes: the group centre inside the object's bounds (+0.5 m) */
            for (int k = 0; k < w->nobj; k++) {
                const OObj *o = &w->obj[k];
                if (!(o->flags & 2)) continue;
                if (p[0] < o->bmin[0] - 0.5f || p[0] > o->bmax[0] + 0.5f || p[1] < o->bmin[1] - 0.5f ||
                    p[1] > o->bmax[1] + 0.5f || p[2] < o->bmin[2] - 0.5f || p[2] > o->bmax[2] + 0.5f) continue;
                float cx = (o->bmin[0] + o->bmax[0]) * 0.5f - p[0], cz = (o->bmin[2] + o->bmax[2]) * 0.5f - p[2];
                float d = cx * cx + cz * cz;
                if (d < bd) { bd = d; box = k; }
            }
        }
        if (best < 0 && box < 0) continue;
        ObjGroup *og = &s_og[s_nog];
        og->group = i; og->smack = best; og->box = box;
        og->c0[0] = g->cx; og->c0[1] = g->cy; og->c0[2] = g->cz;
        if (best >= 0) {
            og->rest = malloc(sizeof(Vert) * g->count);
            if (!og->rest) continue;
            memcpy(og->rest, &t->verts[g->first], sizeof(Vert) * g->count);
            bytes += (int)(sizeof(Vert) * g->count);
        }
        s_nog++;
    }
    for (int k = 0; k < w->nsmk; k++) s_ver[k] = w->smk[k].version;
    g_objects_flagged = n;
    g_objects_bytes += bytes;
    return s_nog;
}

/* render space point of a rest point after the object moved from its rest pose to its current pose */
static void move_point(const OSmack *o, const float *r, float *out) {
    float p[3] = {-r[0] - o->pos0[0], r[1] - o->pos0[1], r[2] - o->pos0[2]}, l[3], q[3];
    for (int k = 0; k < 3; k++) l[k] = o->ax0[k][0] * p[0] + o->ax0[k][1] * p[1] + o->ax0[k][2] * p[2];
    for (int k = 0; k < 3; k++) q[k] = o->car.pos[k] + l[0] * o->car.ax[0][k] + l[1] * o->car.ax[1][k] + l[2] * o->car.ax[2][k];
    out[0] = -q[0]; out[1] = q[1]; out[2] = q[2];
}

int objects_update(Track *t, const OWorld *w, float dt) {
    int changed = 0;
    for (int i = 0; i < s_ndb; i++) {   /* smash pieces */
        Debris *b = &s_db[i];
        int smashed = (w->obj[b->box].flags & 0x80) != 0;
        if (!smashed) {
            if (b->t >= 0) { b->t = -1; debris_show(t, b, 0); changed++; }
            continue;
        }
        float end = s_fdt * (float)(s_nf - 1);
        if (b->t < 0) { b->t = 0; debris_show(t, b, 1); }
        else if (b->t > end) continue;   /* lying still */
        else b->t += dt;
        for (int k = 0; k < s_np; k++) place_piece(t, b, k, b->t);
        sceKernelDcacheWritebackRange(&t->groups[b->g0], (uint32_t)s_np * sizeof(Group));
        changed++;
    }
    for (int i = 0; i < s_nog; i++) {
        ObjGroup *og = &s_og[i];
        Group *g = &t->groups[og->group];
        if (og->box >= 0) {
            uint16_t f = (w->obj[og->box].flags & 0x80) ? (g->flags | 0x80) : (g->flags & ~0x80);
            if (f != g->flags) { g->flags = f; sceKernelDcacheWritebackRange(g, sizeof(*g)); changed++; }
            continue;
        }
        if (og->smack < 0 || og->smack >= s_nver || !og->rest) continue;
        const OSmack *o = &w->smk[og->smack];
        if (o->version == s_ver[og->smack]) continue;
        Vert *d = &t->verts[g->first];
        for (uint32_t k = 0; k < g->count; k++) {
            float p[3];
            d[k] = og->rest[k];
            move_point(o, &og->rest[k].x, p);
            d[k].x = p[0]; d[k].y = p[1]; d[k].z = p[2];
        }
        float c[3];
        move_point(o, og->c0, c);
        g->cx = c[0]; g->cy = c[1]; g->cz = c[2];
        sceKernelDcacheWritebackRange(d, g->count * sizeof(Vert));
        sceKernelDcacheWritebackRange(g, sizeof(*g));
        changed++;
    }
    for (int k = 0; k < s_nver; k++) s_ver[k] = w->smk[k].version;
    return changed;
}
