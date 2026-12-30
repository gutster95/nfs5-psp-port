/* Factory Driver scenario runtime (see mission.h).
 *
 * Sources: the .scn text records (GEOM_ELEMENT v4/v5, TRIGGER_ELEMENT v3..v5), the trigger predicate 0x4704e0 /
 * shape-1 geometry 0x4706c0 / car points 0x499946 and the sequence dispatch 0x4161c6 as recovered in
 * ref/prsche-disasm research/trigger-car-diagonals.md, arrow hiding/selection (0x483070, 0x4703d0) from
 * research/0m01-arrow-activation.md.
 *
 * Approximations (not recovered from the exe):
 *  - shape 0 triggers (only the v3 End of canyon_st210 needs one) count when the car centre is within `width` m;
 *  - the arrow shown is the one linked to the last trigger passed (start first);
 *  - cones run as smackables of the collision world (orig.c: the original object cars, Car_ObjectDynamicsTick)
 *    with the template's box; a cone counts as knocked once it was hit (+0x7c; the original counts +0x42c, set by
 *    the same pair contact for contact code 0x10). Without a collision world the old approximation is kept: it
 *    counts when it overlaps the car's collision box and then tips over and slides to a stop on its own;
 *  - other props are drawn but have no collision;
 *  - the GEOM matrix rows are taken as the object's right/up/forward axes in world space.
 * All positions here are in the original world (x of the render space negated). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pspkernel.h>
#include "mission.h"
#include "load.h"

Mission g_ms;

#define FCC(a, b, c, d) ((uint32_t)(a) | (uint32_t)(b) << 8 | (uint32_t)(c) << 16 | (uint32_t)(d) << 24)
#define CONE_R 0.22f

static float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

/* ---- parsing ---- */
typedef struct { char *p; } Rd;
static char *next_line(Rd *r) {   /* next non-empty line, trimmed; NULL at the end */
    for (;;) {
        if (!r->p || !*r->p) return NULL;
        char *s = r->p, *e = strchr(s, '\n');
        if (e) { *e = 0; r->p = e + 1; } else r->p = s + strlen(s);
        while (*s == ' ' || *s == '\t') s++;
        int l = strlen(s);
        while (l > 0 && (s[l - 1] == '\r' || s[l - 1] == ' ' || s[l - 1] == '\t')) s[--l] = 0;
        if (*s) return s;
    }
}
static char *peek_line(Rd *r) {
    Rd c = *r;
    char *s = c.p;
    while (s && *s && (*s == '\n' || *s == '\r' || *s == ' ' || *s == '\t')) s++;
    return s;
}
static int is_header(const char *s) {
    const char *sp = strchr(s, ' ');
    int l = sp ? (int)(sp - s) : (int)strlen(s);
    return l > 8 && !strncmp(s + l - 8, "_ELEMENT", 8);
}
static int nums(const char *s, float *o, int n) {
    int k = 0;
    while (k < n && *s) {
        char *e;
        float v = strtof(s, &e);
        if (e == s) break;
        o[k++] = v;
        s = e;
    }
    return k;
}

static int find_template(const Track *t, uint32_t fourcc) {
    for (int i = 0; i < t->ngroups_file; i++)
        if ((t->groups[i].flags & 0x10) && t->groups[i].pad == fourcc) return i;
    return -1;
}

/* render-space vertices of instance k from its template, tipped by angle `tip` about tip_axis at the base */
static void place_inst(Track *t, const MsInst *in) {
    Group *g = &t->groups[in->group];
    float R[3][3];
    memcpy(R, in->m, sizeof(R));
    if (in->tip != 0) {   /* rotate the axes about tip_axis (Rodrigues) */
        float c = cosf(in->tip), s = sinf(in->tip), *k = (float *)in->tip_axis;
        for (int r = 0; r < 3; r++) {
            float *v = R[r], kv = dot3(k, v);
            float cx = k[1] * v[2] - k[2] * v[1], cy = k[2] * v[0] - k[0] * v[2], cz = k[0] * v[1] - k[1] * v[0];
            float nv[3] = {v[0] * c + cx * s + k[0] * kv * (1 - c), v[1] * c + cy * s + k[1] * kv * (1 - c),
                           v[2] * c + cz * s + k[2] * kv * (1 - c)};
            memcpy(v, nv, sizeof(nv));
        }
    }
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    for (uint32_t i = 0; i < in->nverts; i++) {
        const Vert *s = &t->verts[in->tmpl_first + i];
        Vert *d = &t->verts[in->first + i];
        *d = *s;
        float lx = -s->x * in->scale, ly = s->y * in->scale, lz = s->z * in->scale;   /* template: x mirrored */
        float w[3];
        for (int k = 0; k < 3; k++) w[k] = in->pos[k] + lx * R[0][k] + ly * R[1][k] + lz * R[2][k];
        d->x = -w[0]; d->y = w[1]; d->z = w[2];
        float p[3] = {d->x, d->y, d->z};
        for (int k = 0; k < 3; k++) { if (p[k] < lo[k]) lo[k] = p[k]; if (p[k] > hi[k]) hi[k] = p[k]; }
    }
    g->cx = (lo[0] + hi[0]) * 0.5f; g->cy = (lo[1] + hi[1]) * 0.5f; g->cz = (lo[2] + hi[2]) * 0.5f;
    float dx = hi[0] - g->cx, dy = hi[1] - g->cy, dz = hi[2] - g->cz;
    g->r = sqrtf(dx * dx + dy * dy + dz * dz) + 0.01f;
    sceKernelDcacheWritebackRange(&t->verts[in->first], in->nverts * sizeof(Vert));
    sceKernelDcacheWritebackRange(g, sizeof(*g));
}

void mission_clear(Mission *m) { memset(m, 0, sizeof(*m)); m->start = -1; m->shown = -1; }

int mission_map(const char *scn_path, MsMapItem *items, int max) {
    FILE *f = fopen(scn_path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *txt = malloc(n + 1);
    if (!txt) { fclose(f); return -2; }
    fread(txt, 1, n, f);
    txt[n] = 0;
    fclose(f);
    Rd r = {txt};
    char *s;
    int k = 0;
    while ((s = next_line(&r)) && k < max) {
        if (!is_header(s)) continue;
        int is_geom = !strncmp(s, "GEOM_ELEMENT", 12), is_trig = !strncmp(s, "TRIGGER_ELEMENT", 15);
        if (!is_geom && !is_trig) continue;
        float pos[3] = {0}, mat[9], prm[24] = {0};
        char *l1 = next_line(&r), *l2 = next_line(&r), *l3 = next_line(&r);
        if (!l1 || !l2 || !l3) break;
        nums(l1, pos, 3);
        nums(l2, mat, 9);
        nums(l3, prm, 24);
        MsMapItem *it = &items[k];
        memset(it, 0, sizeof(*it));
        it->x = pos[0];
        it->z = pos[2];
        if (is_geom) {
            it->fourcc = (uint32_t)strtoul(strchr(l3, ' ') ? strchr(l3, ' ') + 1 : "0", NULL, 10);
            k++;
        } else {
            char *l4 = next_line(&r), *l5 = next_line(&r);
            if (!l4 || !l5) break;
            float e[6] = {0};
            nums(l4, e, 6);
            it->trig = 1;
            it->type = (int)prm[0];
            it->seq = (int16_t)(int)prm[7];
            it->ax = e[0]; it->az = e[2]; it->bx = e[3]; it->bz = e[5];
            if (it->type <= 2) k++;   /* start, waypoints, end (camera triggers are type 6) */
        }
        char *pk = peek_line(&r);
        if (pk && *pk && !is_header(pk)) next_line(&r);
    }
    free(txt);
    return k;
}

int mission_load(Mission *m, Track *t, const char *scn_path) {
    mission_clear(m);
    FILE *f = fopen(scn_path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *txt = malloc(n + 1);
    if (!txt) { fclose(f); return LOAD_NOMEM; }
    fread(txt, 1, n, f);
    txt[n] = 0;
    fclose(f);
    Rd r = {txt};
    char *s;
    int elem = 0;
    uint32_t addv = 0;
    while ((s = next_line(&r))) {
        if (!is_header(s)) continue;
        int ver = atoi(strchr(s, ' ') ? strchr(s, ' ') + 1 : "0");
        int is_geom = !strncmp(s, "GEOM_ELEMENT", 12), is_trig = !strncmp(s, "TRIGGER_ELEMENT", 15);
        if (is_geom || is_trig) {
            float pos[3] = {0}, mat[9] = {0}, prm[24] = {0};
            char *l1 = next_line(&r), *l2 = next_line(&r), *l3 = next_line(&r);
            if (!l1 || !l2 || !l3) break;
            nums(l1, pos, 3);
            nums(l2, mat, 9);
            int np = nums(l3, prm, 24);
            if (is_geom && m->ninst < MS_MAX_INST && np >= 2) {
                MsInst *in = &m->inst[m->ninst];
                memset(in, 0, sizeof(*in));
                /* params: 0, FourCC (as a decimal integer), 0, 0, -1, category, 1, scale % (v5: three scales) */
                in->fourcc = (uint32_t)strtoul(strchr(l3, ' ') ? strchr(l3, ' ') + 1 : "0", NULL, 10);
                in->elem = elem;
                memcpy(in->pos, pos, sizeof(pos));
                memcpy(in->pos0, pos, sizeof(pos));
                memcpy(in->m, mat, sizeof(mat));
                in->scale = np >= 8 && prm[7] > 0 ? prm[7] * 0.01f : 1.0f;
                int tg = find_template(t, in->fourcc);
                if (tg >= 0) {
                    in->tmpl_first = t->groups[tg].first;
                    in->nverts = t->groups[tg].count;
                    in->cone = in->fourcc == FCC('C', 'O', 'N', 'E');
                    /* animdefs.txt triggerable=1: ARW1..ARW4 */
                    in->arrow = (in->fourcc & 0x00FFFFFF) == FCC('A', 'R', 'W', 0) && ((in->fourcc >> 24) - '1') < 4;
                    addv += in->nverts;
                    m->ninst++;
                }
            } else if (is_trig && m->ntrig < MS_MAX_TRIG) {
                char *l4 = next_line(&r), *l5 = next_line(&r);
                if (!l4 || !l5) break;
                MsTrig *tr = &m->trig[m->ntrig++];
                memset(tr, 0, sizeof(*tr));
                tr->type = (int)prm[0];
                tr->shape = (int)prm[1];
                tr->width = prm[2];
                tr->vmin = prm[5];
                tr->vmax = prm[6];
                tr->seq = (int16_t)(int)prm[7];
                tr->link = ver >= 5 && np > 12 ? (int16_t)(int)prm[12] : -1;
                memcpy(tr->pos, pos, sizeof(pos));
                float e[6] = {0}, fl[8] = {0};
                nums(l4, e, 6);
                nums(l5, fl, 8);
                memcpy(tr->a, e, 12); memcpy(tr->b, e + 3, 12);
                memcpy(tr->vdir, fl + 1, 12); memcpy(tr->fdir, fl + 5, 12);
                if (tr->type == 2 && m->start < 0) m->start = m->ntrig - 1;
            }
            /* the name line (may be missing) */
            char *pk = peek_line(&r);
            if (pk && *pk && !is_header(pk)) next_line(&r);
        }
        elem++;
    }
    free(txt);
    if (m->ninst) {
        int first = track_grow(t, m->ninst, (int)addv);
        if (first < 0) { m->ninst = 0; return LOAD_NOMEM; }
        for (int i = 0; i < m->ninst; i++) {
            MsInst *in = &m->inst[i];
            in->first = (uint32_t)first;
            first += in->nverts;
            in->group = t->ngroups++;
            in->smk = -1;
            Group *g = &t->groups[in->group];
            *g = t->groups[find_template(t, in->fourcc)];
            g->first = in->first;
            g->flags = in->cone ? 0x40 : 0;   /* 0x40: culling cells allow for the cone being knocked away */
            g->pad = 0;
            place_inst(t, in);
        }
    }
    m->active = 1;
    return 0;
}

int mission_start_pose(const Mission *m, float pos[3], float fwd[3]) {
    if (!m->active || m->start < 0) return 0;
    const MsTrig *s = &m->trig[m->start];
    memcpy(pos, s->pos, 12);
    memcpy(fwd, s->fdir, 12);   /* 0x410442: the second vector of the final line */
    if (dot3(fwd, fwd) < 1e-6f) { fwd[0] = 0; fwd[1] = 0; fwd[2] = 1; }
    return 1;
}

static int inst_of_elem(const Mission *m, int elem) {
    for (int i = 0; i < m->ninst; i++) if (m->inst[i].elem == elem) return i;
    return -1;
}

/* arrows (triggerable props) are hidden except the one linked to `trig` */
static void show_arrow(Mission *m, Track *t, int trig) {
    int k = trig >= 0 ? inst_of_elem(m, m->trig[trig].link) : -1;
    for (int i = 0; i < m->ninst; i++) {
        if (!m->inst[i].arrow) continue;
        Group *g = &t->groups[m->inst[i].group];
        g->flags = i == k ? 0 : 0x10;
        sceKernelDcacheWritebackRange(g, sizeof(*g));
    }
    m->shown = k;
}

void mission_attach_smacks(Mission *m, Track *t, OWorld *w) {
    if (!m->active) return;
    for (int i = 0; i < m->ninst; i++) {
        MsInst *in = &m->inst[i];
        in->smk = -1;
        int endw = in->fourcc == FCC('E', 'N', 'D', 'W');   /* animdefs ENDW: collideType kBox (arrows: none) */
        if (!in->cone && !endw) continue;
        float R[3][3], lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
        for (int r = 0; r < 3; r++) {   /* unit axes (the GEOM rows; the scale is separate) */
            float l = sqrtf(dot3(in->m[r], in->m[r]));
            for (int k = 0; k < 3; k++) R[r][k] = l > 1e-6f ? in->m[r][k] / l : (r == k);
        }
        memcpy(in->m, R, sizeof(R));
        for (uint32_t k = 0; k < in->nverts; k++) {
            const Vert *s = &t->verts[in->tmpl_first + k];
            float l[3] = {-s->x * in->scale, s->y * in->scale, s->z * in->scale};
            for (int a = 0; a < 3; a++) { if (l[a] < lo[a]) lo[a] = l[a]; if (l[a] > hi[a]) hi[a] = l[a]; }
        }
        float half[3], pos[3];
        for (int a = 0; a < 3; a++) { in->off[a] = (lo[a] + hi[a]) * 0.5f; half[a] = (hi[a] - lo[a]) * 0.5f; }
        for (int k = 0; k < 3; k++) pos[k] = in->pos0[k] + in->off[0] * R[0][k] + in->off[1] * R[1][k] + in->off[2] * R[2][k];
        if (endw) {   /* a solid box like the track's kBox objects (no radius in animdefs: contact code 0) */
            oworld_add_box(w, pos, (const float (*)[3])R, half, in->fourcc);
            place_inst(t, in);   /* in->m now holds the unit axes */
            continue;
        }
        /* animdefs CONE: kSmackable, kAudPylon (contact code 0x10), mass 20 */
        in->smk = oworld_add_smack(w, pos, (const float (*)[3])R, half, 20.0f / 128.0f, in->fourcc, 0x10);
        in->smk_ver = in->smk >= 0 ? w->smk[in->smk].version : 0;
        place_inst(t, in);
    }
}

void mission_reset(Mission *m, Track *t) {
    if (!m->active) return;
    for (int i = 0; i < MAX_CARS; i++) { m->seq[i] = 1; m->done[i] = 0; }
    m->cones = 0;
    for (int i = 0; i < m->ninst; i++) {
        MsInst *in = &m->inst[i];
        if (in->smk >= 0 && in->smk < g_oworld.nsmk) memcpy(in->m, g_oworld.smk[in->smk].ax0, sizeof(in->m));
        if (in->hit || in->tip != 0 || in->smk >= 0) {
            memcpy(in->pos, in->pos0, 12);
            in->hit = 0; in->tip = 0; in->t = 0;
            memset(in->vel, 0, 12);
            place_inst(t, in);
        }
    }
    show_arrow(m, t, m->start);
}

/* 0x489cc0: finite XZ segments p0-p1 and q0-q1 intersect (parameters inclusive [0, 1]; parallel: no) */
static int seg_hit(const float *p0, const float *p1, const float *q0, const float *q1) {
    float rx = p1[0] - p0[0], rz = p1[2] - p0[2], sx = q1[0] - q0[0], sz = q1[2] - q0[2];
    float den = rx * sz - rz * sx;
    if (den == 0) return 0;
    float qx = q0[0] - p0[0], qz = q0[2] - p0[2];
    float tt = (qx * sz - qz * sx) / den, u = (qx * rz - qz * rx) / den;
    return tt >= 0 && tt <= 1 && u >= 0 && u <= 1;
}

/* 0x4704e0 for one car */
static int trig_pass(const MsTrig *tr, const OCar *c) {
    if (tr->shape == 1) {
        /* 0x499946: C = P - h*U, L = 0.7*len*F, W = 0.9*wid*R; points C+L-W, C+L+W, C-L-W, C-L+W */
        float C[3], L[3], W[3], p[4][3];
        for (int k = 0; k < 3; k++) {
            C[k] = c->pos[k] - c->half[1] * c->ax[1][k];
            L[k] = 0.7f * c->half[2] * c->ax[2][k];
            W[k] = 0.9f * c->half[0] * c->ax[0][k];
            p[0][k] = C[k] + L[k] - W[k]; p[1][k] = C[k] + L[k] + W[k];
            p[2][k] = C[k] - L[k] - W[k]; p[3][k] = C[k] - L[k] + W[k];
        }
        if (fabsf(p[0][1] - tr->a[1]) > 3.5f || fabsf(p[3][1] - tr->a[1]) > 3.5f) return 0;
        if (!seg_hit(p[0], p[3], tr->a, tr->b) && !seg_hit(p[1], p[2], tr->a, tr->b)) return 0;
    } else {
        float dx = c->pos[0] - tr->pos[0], dz = c->pos[2] - tr->pos[2];
        if (dx * dx + dz * dz > tr->width * tr->width || fabsf(c->pos[1] - tr->pos[1]) > 3.5f) return 0;
    }
    if (dot3(tr->fdir, tr->fdir) > 0 && dot3(tr->fdir, c->ax[2]) <= 0.5f) return 0;
    if (dot3(tr->vdir, tr->vdir) > 0) {
        float v[3] = {c->vel[0], c->vel[1], c->vel[2]}, l = sqrtf(dot3(v, v));
        if (l > 1e-6f) { v[0] /= l; v[1] /= l; v[2] /= l; } else { v[0] = 0; v[1] = 1; v[2] = 0; }
        if (dot3(tr->vdir, v) <= 0.5f) return 0;
    }
    return c->speed_35c + 0.1f > tr->vmin && tr->vmax + 0.1f > c->speed_35c;
}

static void cones_update(Mission *m, Track *t, const Vehicle *v, int n, float dt) {
    for (int i = 0; i < m->ninst; i++) {
        MsInst *in = &m->inst[i];
        if (!in->cone) continue;
        if (in->smk >= 0 && in->smk < g_oworld.nsmk) {   /* the original object car */
            const OSmack *o = &g_oworld.smk[in->smk];
            if (o->car.ground_on_7c && !in->hit) { in->hit = 1; m->cones++; }
            if (o->version == in->smk_ver) continue;
            in->smk_ver = o->version;
            memcpy(in->m, o->car.ax, sizeof(in->m));
            for (int k = 0; k < 3; k++)
                in->pos[k] = o->car.pos[k] - in->off[0] * o->car.ax[0][k] - in->off[1] * o->car.ax[1][k] - in->off[2] * o->car.ax[2][k];
            in->tip = 0;
            place_inst(t, in);
            continue;
        }
        if (!in->hit) {
            for (int k = 0; k < n; k++) {
                const OCar *c = &v[k].oc;
                float d[3] = {in->pos[0] - c->pos[0], in->pos[1] - c->pos[1], in->pos[2] - c->pos[2]};
                if (dot3(d, d) > 16) continue;
                float lx = dot3(d, c->ax[0]), ly = dot3(d, c->ax[1]), lz = dot3(d, c->ax[2]);
                if (fabsf(lx) > c->half[0] + CONE_R || fabsf(lz) > c->half[2] + CONE_R || ly > c->half[1] + 0.2f ||
                    ly < -c->half[1] - 0.8f) continue;
                in->hit = 1;
                if (k == 0) m->cones++;
                float sp = sqrtf(c->vel[0] * c->vel[0] + c->vel[2] * c->vel[2]);
                float ox = lx * c->ax[0][0] + lz * c->ax[2][0], oz = lx * c->ax[0][2] + lz * c->ax[2][2];
                float ol = sqrtf(ox * ox + oz * oz);
                if (ol > 1e-3f) { ox /= ol; oz /= ol; }
                in->vel[0] = c->vel[0] * 0.8f + ox * (1.5f + 0.2f * sp);
                in->vel[2] = c->vel[2] * 0.8f + oz * (1.5f + 0.2f * sp);
                float hl = sqrtf(in->vel[0] * in->vel[0] + in->vel[2] * in->vel[2]);
                /* tips over away from the car: axis = up x direction */
                if (hl > 1e-3f) { in->tip_axis[0] = in->vel[2] / hl; in->tip_axis[1] = 0; in->tip_axis[2] = -in->vel[0] / hl; }
                else { in->tip_axis[0] = 1; in->tip_axis[1] = 0; in->tip_axis[2] = 0; }
                break;
            }
            continue;
        }
        float hl = sqrtf(in->vel[0] * in->vel[0] + in->vel[2] * in->vel[2]);
        if (hl < 0.01f && in->tip >= 1.5f) continue;   /* at rest */
        in->t += dt;
        if (in->tip < 1.5f) { in->tip += 6.0f * dt; if (in->tip > 1.5f) in->tip = 1.5f; }
        float nl = hl - 7.0f * dt;   /* sliding friction */
        float k = hl > 0 && nl > 0 ? nl / hl : 0;
        in->vel[0] *= k; in->vel[2] *= k;
        in->pos[0] += in->vel[0] * dt;
        in->pos[2] += in->vel[2] * dt;
        place_inst(t, in);
    }
}

unsigned mission_update(Mission *m, Track *t, Vehicle *v, int n, float dt) {
    if (!m->active) return 0;
    unsigned ended = 0;
    for (int i = 0; i < n; i++) {
        if (m->done[i] || v[i].out) continue;
        for (int k = 0; k < m->ntrig; k++) {   /* 0x46d2e0: the trigger with the car's current sequence */
            const MsTrig *tr = &m->trig[k];
            if (tr->type == 2 || tr->seq != m->seq[i] || !trig_pass(tr, &v[i].oc)) continue;
            if (tr->type == 1) { m->done[i] = 1; ended |= 1u << i; }
            else {
                m->seq[i]++;
                if (i == 0) show_arrow(m, t, k);
            }
            break;
        }
    }
    cones_update(m, t, v, n, dt);
    return ended;
}

int mission_target(const Mission *m, int car, float tgt[3]) {
    if (!m->active || m->done[car]) return 0;
    for (int k = 0; k < m->ntrig; k++) {
        const MsTrig *tr = &m->trig[k];
        if (tr->type == 2 || tr->seq != m->seq[car]) continue;
        for (int j = 0; j < 3; j++) tgt[j] = tr->shape == 1 ? (tr->a[j] + tr->b[j]) * 0.5f : tr->pos[j];
        return 1;
    }
    return 0;
}
