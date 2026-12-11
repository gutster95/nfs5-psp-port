/* Track objects that move or vanish: smackables (signs, cones, posts, parked trucks; physics in orig.c) and boxes
 * that smash on contact (orig.c object_pass).
 *
 * The converter flags the groups of those articles with 0x40 (tools/convert.py build_track). At load every such group
 * is matched to the nearest smackable (or smashing box) of the .col by position (port: the original keeps the article
 * with its object). When an object's pose changes its groups' vertices are rebuilt from a rest copy in place, the
 * way mission.c places its props; a smashed box's groups get flag 0x80 (the scene skips them). Approximations: the
 * smash animation (animdefs PIECE sections) is not played, the box just disappears; replays do not move objects. */
#include <math.h>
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

void objects_free(void) {
    for (int i = 0; i < s_nog; i++) free(s_og[i].rest);
    free(s_og); free(s_ver);
    s_og = NULL; s_ver = NULL; s_nog = s_nver = 0;
}

int objects_setup(Track *t, const OWorld *w) {
    objects_free();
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
    g_objects_bytes = bytes;
    return s_nog;
}

/* render space point of a rest point after the object moved from its rest pose to its current pose */
static void move_point(const OSmack *o, const float *r, float *out) {
    float p[3] = {-r[0] - o->pos0[0], r[1] - o->pos0[1], r[2] - o->pos0[2]}, l[3], q[3];
    for (int k = 0; k < 3; k++) l[k] = o->ax0[k][0] * p[0] + o->ax0[k][1] * p[1] + o->ax0[k][2] * p[2];
    for (int k = 0; k < 3; k++) q[k] = o->car.pos[k] + l[0] * o->car.ax[0][k] + l[1] * o->car.ax[1][k] + l[2] * o->car.ax[2][k];
    out[0] = -q[0]; out[1] = q[1]; out[2] = q[2];
}

int objects_update(Track *t, const OWorld *w) {
    int changed = 0;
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
