/* The original NFS5 vehicle model and track collision, ported from the prsche-disasm recovery (see orig.h).
 * Section order follows the original call graph: specs (V1), support/edges, controls (V4), engine (V3),
 * tyres (V2), planar step (V5), integration, ground contact and attitude (V6), track locate, collisions,
 * scheduler. Comments name the original addresses. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "orig.h"
#include "load.h"

typedef float V3[3];
#define TWO_PI 6.28318548f   /* SinTurns multiplier 0x5bb2c0: 2 pi rounded to f32 */

int g_osched;
int g_odamage = 1;
void (*g_oinput_hook)(OCar **cars, int n);

/* ------------------------------------------------------------------------------------------- helpers -- */
static inline float fbits(uint32_t b) { union { uint32_t u; float f; } x; x.u = b; return x.f; }
static inline float dot(const V3 a, const V3 b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static inline void cross(V3 o, const V3 a, const V3 b) {
    float x = a[1] * b[2] - a[2] * b[1], y = a[2] * b[0] - a[0] * b[2], z = a[0] * b[1] - a[1] * b[0];
    o[0] = x; o[1] = y; o[2] = z;
}
static inline void normalize(V3 v) {
    float inv = 1.0f / sqrtf(v[2] * v[2] + v[1] * v[1] + v[0] * v[0]);
    v[0] *= inv; v[1] *= inv; v[2] *= inv;
}
static inline void vscale(V3 v, float s) { v[0] *= s; v[1] *= s; v[2] *= s; }
static inline void vcopy(V3 o, const V3 a) { o[0] = a[0]; o[1] = a[1]; o[2] = a[2]; }
static inline float fabs87(float v) { return v < 0 ? -v : v; }
static inline int fistp(float v) { return (int)rintf(v); }   /* round to nearest even */
static inline int ftol(float v) { return (int)v; }           /* truncation */
static inline float sin_turns(float a) { return sinf(a * TWO_PI); }
static inline float cos_turns(float a) { return cosf(a * TWO_PI); }
static inline float atan2_turns(float y, float x) { return atan2f(y, x) * (1.0f / TWO_PI); }

/* original random generator (0x5d1028 state, 0x5d102c multiplier, 0x655a0c product) */
static uint32_t g_rs = 0xf874af01u, g_rm = 1, g_rp;
static uint32_t rnd_word(void) {
    g_rp = g_rm * g_rs;
    g_rs = g_rp & 0xffff;
    return (g_rp >> 8) & 0xffff;
}
uint32_t orig_rand(void) { return rnd_word(); }
void orig_seed(uint32_t seed) {   /* Rand_Seed 0x4a4780 */
    g_rs = 0x3ade68b1u; g_rm = 0x075bcd15u;
    for (uint32_t i = 0; i < seed % 500; i++) { g_rp = g_rm * g_rs; g_rs = g_rp & 0xffff; }
}

/* ---------------------------------------------------------------------------------------- V1 specs -- */
#define F(off) OS_F(s, off)
#define I(off) OS_I(s, off)
static float max_torque(const OSpecs *s) {
    float m = 0;
    for (int i = 0; i < 21; i++) { float t = F(0x9c + 4 * i); if (!(m > t)) m = t; }
    return m;
}
static int name_is(const char *a, const char *b) {
    for (; *a && *b; a++, b++) {
        char x = *a, y = *b;
        if (x >= 'a' && x <= 'z') x -= 32;
        if (y >= 'a' && y <= 'z') y -= 32;
        if (x != y) return 0;
    }
    return *a == *b;
}
/* the part modifiers of Sim_DeriveFields [0x49cd0d..0x49d20c]: installed nfs5.prt records (360 bytes, the game
   keeps them unchanged in memory); stock parts are neutral, upgrades change mass, drag, torque, gearbox, brakes,
   suspension, downforce and tyres. Not applied to the 959, 928, GT2 and GT3. */
static float pf32(const uint8_t *p, int o) { float v; memcpy(&v, p + o, 4); return v; }
static int16_t pi16(const uint8_t *p, int o) { int16_t v; memcpy(&v, p + o, 2); return v; }
static int pname_is(const uint8_t *p, const char *n) { return !strcmp((const char *)p + 0x28, n); }
static void apply_parts(OSpecs *s, const uint8_t *const *parts, int nparts) {
    for (int k = 0; k < nparts && k < 20; k++) {
        const uint8_t *p = parts[k];
        int cat = p ? pi16(p, 0x26) : 0;
        if (!cat) continue;
        F(0x40) = pf32(p, 0x54) + F(0x40);                        /* mass */
        F(0x90) = F(0x90) / (pf32(p, 0x58) * 0.01f + 1.0f);       /* top speed (drag) */
        switch (cat) {
        case 1:   /* engine: "Engine" replaces the torque curve, the others add 0.67 x theirs */
            if (pname_is(p, "Engine")) {
                for (int o = 0x9c; o < 0xf0; o += 4) F(o) = pf32(p, 0x74 + o);
            } else {
                if (pname_is(p, "Turbo")) I(0x4c) = 1;
                else if (pname_is(p, "Supercharged")) I(0x4c) = 2;
                for (int o = 0x9c; o < 0xf0; o += 4) F(o) = pf32(p, 0x74 + o) * 0.67f + F(o);
            }
            break;
        case 2:   /* brakes */
            F(0x104) = (pf32(p, 0xc0) + 3.0f) * 0.25f * F(0x104);
            break;
        case 3:   /* "Gear Box" replaces the gearbox, a shifter changes the shift time */
            if (pname_is(p, "Gear Box")) {
                I(0x54) = pi16(p, 0xec);
                I(0x50) = pi16(p, 0xea) + 2;
                F(0x80) = pf32(p, 0xc0);
                for (int o = 0x60; o < 0x80; o += 4) F(o) = pf32(p, 0x90 + o);
            } else I(0x54) += pi16(p, 0xec);
            break;
        case 4:   /* springs */
            F(0x11c) = (pf32(p, 0xc0) + 4.0f) * F(0x11c) * 0.2f;
            F(0x130) = (pf32(p, 0xc0) + 4.0f) * F(0x130) * 0.2f;
            F(0xf4) = (pf32(p, 0xc0) + 15.0f) * F(0xf4) * 0.0625f;
            F(0x12c) = F(0x12c) / ((pf32(p, 0xc0) + 3.0f) * 0.25f);
            F(0x120) = pf32(p, 0xc4) * 0.001f;
            break;
        case 5:   /* shocks */
            F(0x114) = F(0x114) / ((pf32(p, 0xc0) + 4.0f) * 0.2f);
            F(0x118) = F(0x118) / ((pf32(p, 0xc0) + 4.0f) * 0.2f);
            F(0xf4) = (pf32(p, 0xc0) + 11.0f) * F(0xf4) * 0.083333336f;
            break;
        case 8:   /* sway bars */
            F(0x11c) = (pf32(p, 0xc0) + 4.0f) * F(0x11c) * 0.2f;
            F(0xf4) = (pf32(p, 0xc0) + 11.0f) * F(0xf4) * 0.083333336f;
            F(0x12c) = F(0x12c) / ((pf32(p, 0xc0) + 3.0f) * 0.25f);
            break;
        case 6: { /* front / rear downforce */
            float r = pf32(p, 0xc4) * 0.005f + 1.0f;
            F(0x10c) = (pf32(p, 0xc0) * 0.005f + 1.0f) * F(0x10c);
            F(0x110) = r * F(0x110);
            break;
        }
        case 9: { /* tyres: front / rear grip, tyre type */
            float m3 = F(0xf4) * 3.0f;
            float a = (m3 + pf32(p, 0xc0)) / (m3 + 1.0f);
            float b = (m3 + pf32(p, 0xc4)) / (m3 + 1.0f) + a;
            F(0xf4) = (b + 1.0f) * F(0xf4) * 0.33333334f;
            F(0xf0) = ((a + a) / b + 1.0f) * 0.5f * F(0xf0);
            { int32_t t; memcpy(&t, p + 200, 4); I(0x1c0) = t; }
            break;
        }
        default: break;   /* 7 body, 10 cosmetic: mass and drag only */
        }
    }
}

void ospecs_derive(OSpecs *s, const uint8_t sim[328], const char *model, int manual, const uint8_t *const *parts, int nparts,
                   const float *tune) {
    memset(s, 0, sizeof(*s));
    memcpy(s, sim, 328);
    /* Tuning::quick_race: fe.txt defaults, tyre pressures 30, res+0xc = automatic */
    const float fx = 1.0f / 65536.0f;
    float t_front_df = 3276800 * fx, t_rear_df = 3276800 * fx, t_brake_bias = (3276800 / 100) * fx;
    float t_ride = 0, t_travel = 0, t_toe = 0, t_stiff = 65536 * fx, t_pf = 30.0f, t_pr = 30.0f, t_final = 0;
    int flag_c = manual ? 0 : 1;
    /* the player's car setup (tune.c: FE float accessors 0x4f29a0 -> 16.16 tuning words; brake bias is divided by
       100 as an integer, as in the original) */
    if (tune) {
        t_front_df = tune[0];
        t_rear_df = tune[1];
        t_brake_bias = (float)((int)(tune[2] * 65536.0f) / 100) * fx;
        t_ride = tune[3];
        t_travel = tune[4];
        t_toe = tune[5];
        t_stiff = tune[6];
        t_pf = tune[7];
        t_pr = tune[8];
    }
    /* gear ratio offsets: REVERSERATIO res+0xf4, FIRST..SIXTHRATIO res+0xfc..0x110, FINALRATIO res+0xf0
       (config key table 0x5d37a8..); added to sim+0x60.. except neutral (0x64), as Sim_DeriveFields */
    float t_gear[8] = {0};
    if (tune) {
        t_gear[0] = tune[9];
        for (int g = 1; g <= 6; g++) t_gear[g + 1] = tune[9 + g];
        t_final = tune[16];
    }
    /* Sim_Load 0x49c82f: unit scaling */
    I(0x50) += 2;
    F(0x90) *= 0.44642857f;
    static const int pct[] = {0x58, 0x5c, 0x98, 0xf0, 0xf8, 0x108, 0x114, 0x118};
    static const int milli[] = {0x44, 0x10c, 0x110, 0x120, 0x124, 0x128, 0x12c};
    for (int i = 0; i < 8; i++) F(pct[i]) *= 0.01f;
    for (int i = 0; i < 7; i++) F(milli[i]) *= 0.001f;
    /* Sim_DeriveFields 0x49cb50 */
    I(0x1c0) = (name_is(model, "GT1") || name_is(model, "GT2") || name_is(model, "GT3") || name_is(model, "935")) ? 2 : 0;
    F(0x14c) = 1.0f / F(0x94);
    F(0x148) = (F(0x88) * 0.02f * F(0x84) + F(0x8c) * 25.4f) * 0.0031416f;
    float tmax0 = max_torque(s), mu0 = F(0xf4);
    if (name_is(model, "959")) OS_I(s, 0xf0) = 0x3eef5c29;   /* 0.4675 */
    if (parts && !name_is(model, "959") && !name_is(model, "928") && !name_is(model, "GT2") && !name_is(model, "GT3"))
        apply_parts(s, parts, nparts);
    float tmax = max_torque(s);
    F(0x90) = (tmax / tmax0 + 3.0f) * 0.25f * F(0x90);
    float mu_ratio = F(0xf4) / mu0;
    F(0x140) = F(0x140) / ((mu_ratio + 2.0f) * 0.33333334f);
    float front_df = (t_front_df * 0.02f + 1.0f) * 0.5f, rear_df = (t_rear_df * 0.02f + 1.0f) * 0.5f;
    F(0x90) = F(0x90) / ((rear_df + front_df + 3.0f) * 0.2f);
    F(0x10c) = front_df * F(0x10c);
    F(0x110) = rear_df * F(0x110);
    F(0x80) = t_final + F(0x80);
    for (int g = 0; g < 8; g++) if (g != 1) F(0x60 + 4 * g) = t_gear[g] + F(0x60 + 4 * g);
    F(0x108) = (t_brake_bias - 0.5f) * 0.5f + F(0x108);
    F(0x100) = t_toe + F(0x100);
    F(0x11c) = (t_stiff + 2.0f) * F(0x11c) * 0.33333334f;
    F(0xf4) = (F(0x11c) + 9.0f) * 0.1f * F(0xf4);
    F(0x114) = (1.0f - t_stiff) * 0.2f + F(0x114);
    F(0x118) = (1.0f - t_stiff) * 0.2f + F(0x118);
    F(0x12c) = F(0x12c) / ((F(0x11c) + 1.0f) * 0.5f);
    float travel = t_travel * 0.001f;
    F(0x124) = travel + F(0x124);
    F(0xf4) = (travel + 1.0f) * F(0xf4);
    F(0x12c) = F(0x12c) / (travel + 1.0f);
    F(0x120) = t_ride * 0.001f;
    F(0x12c) = F(0x12c) / (F(0x120) * 6.0f + 1.0f);
    float pf = t_pf * 0.033333335f, pr = t_pr * 0.033333335f;
    if (!(pf >= 1.0f)) pf *= 0.9090909f;
    if (!(pr >= 1.0f)) pr *= 0.9090909f;
    float sum = pr + pf;
    F(0xf4) = (sum + 8.0f) * F(0xf4) * 0.1f;
    F(0xf0) = ((pf + pf) / sum + 1.0f) * 0.5f * F(0xf0);
    for (int off = 0x60; off < 0x80; off += 4) F(off) = F(0x80) * F(off) * 60.0f / F(0x148);
    for (int g = 0; g < I(0x50) && g < 8; g++) {
        int ratio = 0x60 + 4 * g, inv = 0x170 + 4 * g, drive = 0x190 + 4 * g;
        if (F(ratio) == 0.0f) OS_I(s, inv) = 0x3dcccccd; else F(inv) = 1.0f / F(ratio);
        F(drive) = F(ratio) / F(0x40);
        F(drive) = F(drive) * 0.1f;
        F(drive) = F(0x58) * F(drive);
        if (flag_c == 0) F(drive) = F(drive) * 1.05f;
        F(0x150 + 4 * g) = 1.0f / (F(inv) * F(0x94));
    }
    /* cubic drag 0x49d87b: engine force at top speed in top gear over v^3 */
    int top = I(0x50);
    float rpm = (float)ftol(F(0x5c + 4 * top) * F(0x90));
    float red = F(0x94);
    if (!(red > rpm)) rpm = red;
    if (0.0f > rpm) rpm = 0;
    int idx = ftol(rpm * 0.002f);
    float t0 = F(0x9c + 4 * idx), t1 = F(0xa0 + 4 * idx);
    float frac = (rpm - (float)(idx * 500)) * 0.002f;
    float v = F(0x90);
    float force = ((t1 - t0) * frac + t0) * F(0x18c + 4 * top);
    F(0x1b0) = force / (v * v * v);
    F(0x1b4) = F(0x44) * 0.5f * 0.025f * 256.0f;
    F(0x1b8) = 1.0f / F(0x1b4);
    F(0x1bc) = 1.0f / F(0xf4);
}

/* ------------------------------------------------------------------------- support polygons, edges -- */
static int cross_sign(const float *a, const float *b, const float *p) {
    /* the callback compares the f32 bit pattern: -0.0 counts as negative */
    float c = (a[0] - b[0]) * (p[2] - b[2]) - (p[0] - b[0]) * (a[2] - b[2]);
    union { float f; int32_t i; } u; u.f = c;
    return u.i;
}
static int edges_agree(const OPoly *p, const float *pt, int winding) {
    for (int i = 0; i < p->nv; i++) {
        int s = cross_sign(p->v[i], p->v[(i + 1) % p->nv], pt);
        if (winding ? s > 0 : s < 0) return 0;
    }
    return 1;
}
static void poly_setup(OPoly *p) {
    int n = p->nv;
    float c[3];
    float k = n == 3 ? 0.33333334f : 0.25f;
    for (int a = 0; a < 3; a++) {
        float sum = p->v[1][a] + p->v[0][a] + p->v[2][a];
        if (n == 4) sum += p->v[3][a];
        c[a] = sum * k;
    }
    p->winding = (uint8_t)edges_agree(p, c, 1);
    vcopy(p->center, c);
    /* OriginalSupportOwner normal() */
    float a[3], b[3];
    for (int i = 0; i < 3; i++) {
        if (n == 3) { a[i] = p->v[1][i] - p->v[0][i]; b[i] = p->v[0][i] - p->v[2][i]; }
        else {
            a[i] = ((p->v[2][i] - p->v[3][i]) + (p->v[1][i] - p->v[0][i])) * 0.5f;
            b[i] = ((p->v[0][i] - p->v[3][i]) + (p->v[1][i] - p->v[2][i])) * 0.5f;
        }
    }
    float nn[3];
    if (p->winding) cross(nn, a, b); else cross(nn, b, a);
    float len = sqrtf(nn[0] * nn[0] + nn[1] * nn[1] + nn[2] * nn[2]);
    const float ymax = fbits(0x3f7ff972);
    if (len >= 0.01f) {
        nn[0] /= len; nn[1] /= len; nn[2] /= len;
        if (!(nn[1] < ymax)) nn[1] = ymax;
    } else nn[1] = ymax;
    vcopy(p->normal, nn);
    float e[3] = {p->v[0][0] - p->v[1][0], p->v[0][1] - p->v[1][1], p->v[0][2] - p->v[1][2]}, t[3];
    cross(t, e, nn);
    cross(t, t, nn);
    if (t[0] != 0 || t[1] != 0 || t[2] != 0) normalize(t);
    vcopy(p->tangent, t);
}
static const float *poly_vertex(const OPoly *p, int i) {
    if (p->nv == 4) return p->v[i & 3];
    return p->v[i % 3];
}

static int cell_of(const OWorld *w, float x, float z, int *cx, int *cz) {
    int ix = (int)floorf((x - w->x0) / w->cell), iz = (int)floorf((z - w->z0) / w->cell);
    *cx = ix; *cz = iz;
    return ix >= 0 && iz >= 0 && ix < w->nx && iz < w->nz;
}

/* builds a cell list: item k covers cells [x0..x1] x [z0..z1] */
static int build_cells(OWorld *w, int n, const float (*box)[4], uint32_t **start, uint32_t **idx) {
    int nc = w->nx * w->nz;
    uint32_t *cnt = calloc(nc + 1, 4);
    if (!cnt) return -1;
    for (int pass = 0; pass < 2; pass++) {
        for (int k = 0; k < n; k++) {
            int ax, az, bx, bz;
            cell_of(w, box[k][0], box[k][1], &ax, &az);
            cell_of(w, box[k][2], box[k][3], &bx, &bz);
            if (ax < 0) ax = 0;
            if (az < 0) az = 0;
            if (bx >= w->nx) bx = w->nx - 1;
            if (bz >= w->nz) bz = w->nz - 1;
            for (int z = az; z <= bz; z++)
                for (int x = ax; x <= bx; x++) {
                    int c = z * w->nx + x;
                    if (pass == 0) cnt[c + 1]++;
                    else (*idx)[cnt[c]++] = (uint32_t)k;
                }
        }
        if (pass == 0) {
            for (int c = 0; c < nc; c++) cnt[c + 1] += cnt[c];
            *start = malloc((nc + 1) * 4);
            *idx = malloc((cnt[nc] ? cnt[nc] : 1) * 4);
            if (!*start || !*idx) { free(cnt); return -1; }
            memcpy(*start, cnt, (nc + 1) * 4);
            w->bytes += (nc + 1) * 4 + cnt[nc] * 4;
        }
    }
    free(cnt);
    return 0;
}

static void smack_init(OSmack *o);
int oworld_load(OWorld *w, const char *path) {
    memset(w, 0, sizeof(*w));
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    uint32_t h[4];
    if (fread(h, 4, 4, f) != 4 || h[0] != 0x4c35464eu /* NF5L */ || h[1] < 1 || h[1] > 3) { fclose(f); return -2; }
    w->npoly = (int)h[2];
    w->nedge = (int)h[3];
    w->poly = malloc(sizeof(OPoly) * (w->npoly ? w->npoly : 1));
    w->edge = malloc(sizeof(OEdge) * (w->nedge ? w->nedge : 1));
    w->estamp = calloc(w->nedge ? w->nedge : 1, 4);
    if (!w->poly || !w->edge || !w->estamp) { fclose(f); oworld_free(w); return LOAD_NOMEM; }
    float lo[2] = {1e30f, 1e30f}, hi[2] = {-1e30f, -1e30f};
    for (int i = 0; i < w->npoly; i++) {
        uint8_t rec[4 + 48];
        if (fread(rec, sizeof(rec), 1, f) != 1) { fclose(f); oworld_free(w); return -4; }
        OPoly *p = &w->poly[i];
        memset(p, 0, sizeof(*p));
        memcpy(&p->flags, rec, 2);
        p->nv = rec[2] == 4 ? 4 : 3;
        memcpy(p->v, rec + 4, 48);
        poly_setup(p);
        for (int k = 0; k < p->nv; k++) {
            if (p->v[k][0] < lo[0]) lo[0] = p->v[k][0];
            if (p->v[k][2] < lo[1]) lo[1] = p->v[k][2];
            if (p->v[k][0] > hi[0]) hi[0] = p->v[k][0];
            if (p->v[k][2] > hi[1]) hi[1] = p->v[k][2];
        }
    }
    for (int i = 0; i < w->nedge; i++) {
        uint8_t rec[28];
        if (fread(rec, sizeof(rec), 1, f) != 1) { fclose(f); oworld_free(w); return -5; }
        memcpy(&w->edge[i].word, rec, 2);
        memcpy(w->edge[i].a, rec + 4, 12);
        memcpy(w->edge[i].b, rec + 16, 12);
    }
    uint32_t nobj = 0;
    if (h[1] >= 2 && fread(&nobj, 4, 1, f) == 1 && nobj > 0 && nobj < 100000) {
        w->obj = calloc(nobj, sizeof(OObj));
        for (uint32_t i = 0; w->obj && i < nobj; i++) {
            uint8_t rec[68];
            if (fread(rec, sizeof(rec), 1, f) != 1) break;
            OObj *o = &w->obj[w->nobj++];
            o->shape = rec[0]; o->flags = rec[1] & 3;
            memcpy(&o->id, rec + 2, 2); memcpy(&o->tag, rec + 4, 4);
            memcpy(o->bmin, rec + 8, 12); memcpy(o->bmax, rec + 20, 12);
            memcpy(o->corner, rec + 32, 32);
            memcpy(&o->radius, rec + 64, 4);
        }
        w->bytes += w->nobj * (int)sizeof(OObj);
    }
    uint32_t nsmk = 0;
    if (h[1] >= 3 && fread(&nsmk, 4, 1, f) == 1 && nsmk > 0 && nsmk < 4096) {
        w->smk = calloc(nsmk, sizeof(OSmack));
        for (uint32_t i = 0; w->smk && i < nsmk; i++) {
            uint8_t rec[72];
            if (fread(rec, sizeof(rec), 1, f) != 1) break;
            OSmack *o = &w->smk[w->nsmk++];
            memcpy(o->pos0, rec, 12); memcpy(o->ax0, rec + 12, 36); memcpy(o->half0, rec + 48, 12);
            memcpy(&o->mass0, rec + 60, 4); memcpy(&o->tag, rec + 64, 4); memcpy(&o->type, rec + 68, 2);
            if (!(o->mass0 > 1e-4f)) o->mass0 = 1e-4f;
        }
        w->bytes += w->nsmk * (int)sizeof(OSmack);
    }
    fclose(f);
    w->cell = 8.0f;
    w->x0 = lo[0] - 1; w->z0 = lo[1] - 1;
    for (;;) {
        w->nx = (int)((hi[0] - w->x0) / w->cell) + 2;
        w->nz = (int)((hi[1] - w->z0) / w->cell) + 2;
        if ((long)w->nx * w->nz <= 160000) break;
        w->cell *= 1.25f;
    }
    float (*box)[4] = malloc(sizeof(float) * 4 * (w->npoly > w->nedge ? w->npoly : w->nedge) + 16);
    if (!box) { oworld_free(w); return LOAD_NOMEM; }
    for (int i = 0; i < w->npoly; i++) {
        const OPoly *p = &w->poly[i];
        box[i][0] = box[i][2] = p->v[0][0];
        box[i][1] = box[i][3] = p->v[0][2];
        for (int k = 1; k < p->nv; k++) {
            if (p->v[k][0] < box[i][0]) box[i][0] = p->v[k][0];
            if (p->v[k][2] < box[i][1]) box[i][1] = p->v[k][2];
            if (p->v[k][0] > box[i][2]) box[i][2] = p->v[k][0];
            if (p->v[k][2] > box[i][3]) box[i][3] = p->v[k][2];
        }
    }
    int r = build_cells(w, w->npoly, (const float (*)[4])box, &w->pstart, &w->pidx);
    for (int i = 0; r == 0 && i < w->nedge; i++) {
        const OEdge *e = &w->edge[i];
        box[i][0] = fminf(e->a[0], e->b[0]); box[i][1] = fminf(e->a[2], e->b[2]);
        box[i][2] = fmaxf(e->a[0], e->b[0]); box[i][3] = fmaxf(e->a[2], e->b[2]);
    }
    if (r == 0) r = build_cells(w, w->nedge, (const float (*)[4])box, &w->estart, &w->eidx);
    free(box);
    if (r) { oworld_free(w); return LOAD_NOMEM; }
    w->bytes += w->npoly * (int)sizeof(OPoly) + w->nedge * (int)(sizeof(OEdge) + 4);
    for (int i = 0; i < w->nsmk; i++) smack_init(&w->smk[i]);   /* after the cells: smack_init needs no query */
    return 0;
}

void oworld_free(OWorld *w) {
    free(w->obj);
    free(w->smk);
    free(w->poly); free(w->edge); free(w->estamp);
    free(w->pstart); free(w->pidx); free(w->estart); free(w->eidx);
    memset(w, 0, sizeof(*w));
}

/* 0x474060: the polygon under the point (xz inside, surface nibble set, centre height nearest), cached */
static void owner_locate(OOwner *o, const OWorld *w, const float *pt, int reuse) {
    int old = o->poly;
    if (old >= 0 && reuse && edges_agree(&w->poly[old], pt, w->poly[old].winding)) { o->changed = 0; return; }
    int best = -1, cx, cz;
    if (cell_of(w, pt[0], pt[2], &cx, &cz)) {
        int c = cz * w->nx + cx;
        float bd = fbits(0x7e967699);
        for (uint32_t k = w->pstart[c]; k < w->pstart[c + 1]; k++) {
            const OPoly *p = &w->poly[w->pidx[k]];
            if (!(p->flags & 15) || !edges_agree(p, pt, p->winding)) continue;
            float d = fabs87(p->center[1] - pt[1]);
            if (d < bd) { bd = d; best = (int)w->pidx[k]; }
        }
    }
    o->poly = best;
    o->missing = best < 0;
    o->flags = best >= 0 ? w->poly[best].flags : 0;
    o->changed = best != old;
}
/* select: locate, then the plane height at the point; returns 1 with height, normal, base */
static int owner_select(OOwner *o, const OWorld *w, const float *pt, int reuse, float *height, const float **n,
                        const float **base) {
    owner_locate(o, w, pt, reuse);
    if (o->poly < 0) return 0;
    const OPoly *p = &w->poly[o->poly];
    if (!(p->normal[1] != 0)) return 0;
    float hgt = p->v[0][1] - ((pt[0] - p->v[0][0]) * p->normal[0] + (pt[2] - p->v[0][2]) * p->normal[2]) / p->normal[1];
    if (!isfinite(hgt)) return 0;
    if (height) *height = hgt;
    if (n) *n = p->normal;
    if (base) *base = p->v[0];
    return 1;
}

/* 0x489cc0: xz segment intersection predicate */
static int edge_hits(const OEdge *e, const float *a, const float *b) {
    float qx = b[0] - a[0], qz = b[2] - a[2];
    float ex = e->b[0] - e->a[0], ez = e->b[2] - e->a[2];
    float den = qx * ez - ex * qz;
    if (den == 0) return 0;
    float az = a[2] - e->a[2], ax = a[0] - e->a[0];
    float t = (az * ex - ax * ez) / den;
    if (!(t >= 0 && t <= 1)) return 0;
    float u = (az * qx - ax * qz) / den;
    return u >= 0 && u <= 1;
}
/* scene edge query: the crossed edge whose mid height is nearest the segment's */
static const OEdge *edge_query(OWorld *w, const float *a, const float *b) {
    float qy = (a[1] + b[1]) * 0.5f, bd = fbits(0x7e967699);
    const OEdge *best = NULL;
    int ax, az, bx, bz;
    cell_of(w, fminf(a[0], b[0]), fminf(a[2], b[2]), &ax, &az);
    cell_of(w, fmaxf(a[0], b[0]), fmaxf(a[2], b[2]), &bx, &bz);
    if (ax < 0) ax = 0;
    if (az < 0) az = 0;
    if (bx >= w->nx) bx = w->nx - 1;
    if (bz >= w->nz) bz = w->nz - 1;
    w->stamp++;
    for (int z = az; z <= bz; z++)
        for (int x = ax; x <= bx; x++) {
            int c = z * w->nx + x;
            for (uint32_t k = w->estart[c]; k < w->estart[c + 1]; k++) {
                uint32_t i = w->eidx[k];
                if (w->estamp[i] == w->stamp) continue;
                w->estamp[i] = w->stamp;
                const OEdge *e = &w->edge[i];
                if (!edge_hits(e, a, b)) continue;
                float d = fabs87((e->a[1] + e->b[1]) * 0.5f - qy);
                if (d < bd) { bd = d; best = e; }
            }
        }
    return best;
}

/* ------------------------------------------------------------------------------------- V4 controls -- */
enum { GEAR_R = 0, GEAR_N = 1, GEAR_1 = 2 };
static int8_t gear_request(int8_t gear, int count, int event) {   /* Input_GearRequest 0x413890 */
    if (event == 2) { if (gear < count - 1) return (int8_t)(gear + 1); }
    else if (event == 3 && gear > 0) return (int8_t)(gear - 1);
    return gear;
}
static void read_inputs(OCar *c) {   /* Car_ReadInputs 0x4991e0 (input word already unpacked) */
    c->gas_d7c = c->in_gas;
    c->brake_d7d = c->in_brake;
    c->steer_in_d90 = c->in_steer;
    c->handbrake_d85 = c->ai_da8 ? c->handbrake_d85 : c->in_handbrake;
    int8_t req = gear_request(c->gear_d82, OS_I(c->s, 0x50), c->in_event);
    c->in_event = 0;
    if (!(c->rpm_db4 > OS_F(c->s, 0x94)) || req >= c->gear_d82) c->gear_req_d7e = req;
}
static float ratio_clamped(uint8_t v, float div) { float r = v / div; return !(1.0f > r) ? 1.0f : r; }
static void auto_reverse(OCar *c, uint8_t gas, uint8_t brake) {
    int8_t gear = c->gear_d82;
    if (c->gear_req_d7e != gear || c->field_b50 != 0) { c->reverse_d98 = 0; return; }
    if (c->field_544 || c->field_540) return;
    int stopped = !(fabs87(c->speed_35c) >= 0.2f);
    if (stopped && brake > 0x80 && gas == 0 && gear > GEAR_N && c->reverse_d98 == 0) {
        c->gear_req_d7e = GEAR_R; c->reverse_d98 = 1;
    } else if (stopped && gas > 0x80 && gear == GEAR_R && c->reverse_d98) {
        c->gear_req_d7e = GEAR_1; c->reverse_d98 = 0;
    }
}
static void steer_rate(OCar *c) {
    if (c->ai_da8) c->steer_d94 = (c->steer_in_d90 + c->steer_d94) / 2;
    else if (c->res_14 == 0) c->steer_d94 = c->steer_in_d90;
    else {
        int rate = c->res_518 ? 0x12 : 0xc;
        int diff = c->steer_in_d90 - c->steer_d94;
        if (diff < 0) { int n = -diff; if (n > rate) n = rate; c->steer_d94 -= n; }
        else { int n = diff > rate ? rate : diff; c->steer_d94 += n; }
    }
}
static void apply_controls(OCar *c) {   /* Car_ApplyControls 0x49dd20 */
    const OSpecs *s = c->s;
    if (c->start_db0 != 0) c->start_db0++;
    int cut = ((c->flags_52c & 4) && c->field_b50 >= 2) || c->start_db0 == 0;
    if (cut) {
        c->gas_eff_d7f = 0; c->downshift_d83 = 0; c->shift_timer_d84 = 0; c->reverse_d98 = 0; c->brake_eff_d80 = 0xff;
    } else {
        uint8_t gas = c->gas_d7c, brake = c->brake_d7d;
        c->gas_eff_d7f = gas;
        c->brake_eff_d80 = brake;
        if (c->shift_timer_d84 > 0) c->shift_timer_d84--;
        if (g_osched > 0x1c0) {
            int autob = c->auto_box == 1;
            if (autob) {
                if (g_osched < 0x1c4) c->gear_req_d7e = GEAR_1;
                else auto_reverse(c, gas, brake);
            }
            int8_t req = c->gear_req_d7e, gear = c->gear_d82;
            if (req != gear) {
                int8_t st = (int8_t)(uint8_t)I(0x54);
                if (autob || c->ai_da8) {
                    if (req < GEAR_1) {
                        c->downshift_d83 = 0; c->prev_gear_d81 = gear; c->gear_d82 = req; c->shift_timer_d84 = st;
                    } else if (req == GEAR_1 && gear < GEAR_1) {
                        c->prev_gear_d81 = gear;
                        float red = F(0x94);
                        int pick = 2, n = I(0x50) > 2 ? I(0x50) : 2;
                        for (int i = 2; i < n && i < 8; i++)
                            if (!(red * F(0x170 + 4 * i) >= c->vel_g[2])) pick = i;
                        c->downshift_d83 = 0; c->gear_d82 = (int8_t)pick; c->shift_timer_d84 = st;
                    }
                } else {
                    c->downshift_d83 = gear > req && req > GEAR_N;
                    c->prev_gear_d81 = gear; c->gear_d82 = req; c->shift_timer_d84 = st;
                }
            }
        }
        steer_rate(c);
    }
    if (c->start_db0 < 0x40) { c->gas_eff_d7f = 0; c->brake_eff_d80 = 0xff; }
    else if (g_osched < 0x1c0) c->brake_eff_d80 = 0xff;
    else if (c->field_540 || c->field_544) {
        if (c->reverse_d98) { c->gas_eff_d7f = 0x80; c->brake_eff_d80 = 0; }
        else { c->gas_eff_d7f = 0; c->brake_eff_d80 = 0x80; }
        c->downshift_d83 = 0;
    }
    if (c->field_d2c == 2) c->gas_eff_d7f = 0;
    const float div = 252.0f;
    c->throttle = ratio_clamped(c->gas_eff_d7f, div);
    c->brake = ratio_clamped(c->brake_eff_d80, div);
    c->steer_abs = fabs87(c->steer_d94 / (div * 0.5f));
    if (c->auto_box == 1 && c->gear_d82 == GEAR_R && c->reverse_d98 == 1) {
        c->throttle = ratio_clamped(c->brake_eff_d80, div);
        c->brake = ratio_clamped(c->gas_eff_d7f, div);
    }
}

/* --------------------------------------------------------------------------------------- V3 engine -- */
static const float DOWNSHIFT_BLIP[16] = {0, 0, 250, 200, 175, 150, 125, 0, 0, 0, 200, 175, 150, 125, 100, 0};
static float W(const OSpecs *s, int base, int index) {
    int off = base + 4 * index;
    if (off < 0 || off > 0x1c4 - 4) return 0;
    return s->w[off >> 2].f;
}
static void auto_gearbox(OCar *c) {
    const OSpecs *s = c->s;
    uint32_t r = rnd_word();
    float red = F(0x94);
    float up_at = (float)r * 0.1f * red * (1.0f / 65536.0f) + red * 0.9f;
    float down_below = red * 0.8f;
    int8_t g = c->gear_d82;
    if (g < 2) return;
    float slip = fabs87(c->slip_ratio_dc0);
    int n = I(0x50);
    int skip = W(s, 0x168, n) * red > F(0x90);
    int top = n - skip - 1, gi = g;
    int up = gi < top ? gi + 1 : gi, down = g > 2 ? gi - 1 : gi;
    float speed = c->vel_g[2] < 0 ? -c->speed_35c : c->speed_35c;
    float product = speed * W(s, 0x60, gi), rpm = product;
    if (product * 1.2f > c->rpm_db4) rpm = c->rpm_db4;
    float rpm_down = speed * W(s, 0x60, down);
    int8_t st = (int8_t)(uint8_t)I(0x54);
    if (!(c->throttle > 0.5f) && !(fabs87(rpm) > red)) {
        if (rpm_down >= down_below || down <= 1 || slip >= 0.1f || down == gi) return;
        c->downshift_d83 = 1; c->gear_d82 = (int8_t)down; c->shift_timer_d84 = st;
        return;
    }
    if (rpm > up_at && gi < top) {
        if (up == gi) return;
        c->prev_gear_d81 = g;
        c->downshift_d83 = 0; c->gear_d82 = (int8_t)up; c->shift_timer_d84 = st;
        return;
    }
    if (rpm_down >= down_below || down == gi) return;
    c->prev_gear_d81 = g;
    c->downshift_d83 = 1; c->gear_d82 = (int8_t)down; c->shift_timer_d84 = st;
}
static void free_rev(OCar *c, float target, int misfire, int8_t gear) {
    float red = OS_F(c->s, 0x94), rpm = c->rpm_db4;
    if (misfire) { float v = rpm - 100.0f; c->rpm_db4 = v > 0 ? v : 0; }
    else if (!(rpm >= target) && c->shift_timer_d84 == 0) {
        float v = rpm + 250.0f; c->rpm_db4 = !(v > target) ? v : target;
    } else if (c->shift_timer_d84 <= 0 || c->prev_gear_d81 == 1) {
        if (!(c->rpm_db4 >= target)) return;
        float v = c->rpm_db4 - 200.0f;
        c->rpm_db4 = v > target ? v : target;
    } else if (c->downshift_d83) {
        int table = c->brake_eff_d80 > 0x40 ? 8 : 0;
        int k = table + c->gear_req_d7e;
        float blip = (k >= 0 && k < 16) ? DOWNSHIFT_BLIP[k] : 0;
        c->rpm_db4 = blip + rpm;
        if (c->rpm_db4 > red) c->rpm_db4 = red;
    } else {
        float fall = gear >= 4 ? 200.0f : 100.0f, v = rpm - fall;
        c->rpm_db4 = v > 0 ? v : 0;
    }
}
/* countdown: the engine revs in neutral while the car is held. The neutral branch of the drive step
   (0x49xxxx above: target = (redline + 250) x throttle, limiter at the redline) with free_rev; called at the
   dynamics rate (32 Hz). An idle floor of 800 rpm stands in for the running engine. */
void ocar_countdown_rev(OCar *c, float throttle) {
    float red = OS_F(c->s, 0x94), base = red + 250.0f;
    float target = base * throttle;
    if (target > base) target = base;
    if (c->rpm_db4 >= red && red + 250.0f > c->rpm_db4) {
        c->rpm_db4 = red + 50.0f;
        c->limiter_548 = ((int32_t)(rnd_word() * 20) >> 16) + 10;
    }
    if (c->limiter_548 > 0) { target = 0; c->limiter_548--; }
    c->shift_timer_d84 = 0;
    free_rev(c, target, 0, 1);
    if (c->rpm_db4 < 800.0f) c->rpm_db4 = 800.0f;
}

/* damage helpers 0x4938a0..0x493bc0: a part's damage is its stored damage plus the mean of the zones its flags
   (+0x48, 10 bytes) select, weighted by 1.5 - 0.005 x part+0x60 */
static int16_t part_cat(const uint8_t *p) { int16_t v; memcpy(&v, p + 0x26, 2); return v; }
static float part_zone_share(const OCar *c, const uint8_t *p) {
    float m = 0, k; int n = 0;
    for (int z = 0; z < 10; z++) if (p[0x48 + z]) { m += c->damage[z]; n++; }
    if (n > 1) m = m / (float)n;
    memcpy(&k, p + 0x60, 4);
    return m * (1.5f - k * 0.005f);
}
static float part_damage_sum(const OCar *c, int cat) {
    float s = 0;
    for (int i = 0; i < 20; i++)
        if (c->part[i] && part_cat(c->part[i]) == cat) s = part_zone_share(c, c->part[i]) + c->part_dmg[i] + s;
    return s;
}
void opart_damage_begin(OCar *c, const float stored[20]) {
    for (int i = 0; i < 20; i++) {
        int cat = c->part[i] ? part_cat(c->part[i]) : 0;
        c->part_dmg[i] = cat > 0 && cat < 11 ? stored[i] - part_zone_share(c, c->part[i]) : 0;
    }
}
void opart_damage_end(const OCar *c, float out[20]) {
    for (int i = 0; i < 20; i++) {
        int cat = c->part[i] ? part_cat(c->part[i]) : 0;
        float d = cat > 0 && cat < 11 ? part_zone_share(c, c->part[i]) + c->part_dmg[i] : 0;
        out[i] = d > 100.0f ? 100.0f : d;
    }
}
static float damage_engine(const OCar *c) {   /* Car_DamageEngine 0x4938a0: zone 1 and the engine parts, averaged */
    float s = c->damage[1];
    int n = 1;
    for (int i = 0; i < 20; i++)
        if (c->part[i] && part_cat(c->part[i]) == 1) { n++; s = part_zone_share(c, c->part[i]) + c->part_dmg[i] + s; }
    return s / (float)n;
}
static float damage_tyres(const OCar *c) { return part_damage_sum(c, 9); }     /* 0x493980 */
static float damage_brakes(const OCar *c) { return part_damage_sum(c, 2); }    /* 0x493a10 */
static float damage_gearbox(const OCar *c) { return part_damage_sum(c, 3); }   /* 0x493aa0 */
static float damage_aero(const OCar *c) { return part_damage_sum(c, 6); }      /* 0x493b30 */
static float alignment_noise(const OCar *c) {                                  /* 0x493bc0 */
    float s = 0; int n = 0;
    for (int i = 0; i < 20; i++) {
        int cat = c->part[i] ? part_cat(c->part[i]) : 0;
        if (cat == 4 || cat == 5 || cat == 8) { n++; s = part_zone_share(c, c->part[i]) + c->part_dmg[i] + s; }
    }
    return n > 1 ? s / (float)n : s;
}
static float engine_drive_force(OCar *c) {   /* Car_EngineDriveForce 0x49e440 */
    const OSpecs *s = c->s;
    float red = F(0x94), red8 = red * 0.125f;
    float draw = (float)rnd_word() * (1.0f / 65536.0f);
    int misfire = damage_engine(c) * 0.0033333334f > draw;
    float v = c->vel_g[2];
    float drag = v * F(0x1b0) * v * v;
    int8_t g = c->gear_d82;
    int rear = c->rear_contact;
    float base = red + ((g == 1 || !rear) ? 250.0f : 100.0f);
    float full = base * c->throttle;
    float target = full >= base ? base : full;
    if (c->rpm_db4 >= red && red + 250.0f > c->rpm_db4) {
        c->rpm_db4 = red + 50.0f;
        uint32_t r = rnd_word();
        if (g <= 1 || !rear) {
            if (!(c->flags_52c & 4) && g_osched < 0x1a0) c->limiter_548 = ((int32_t)(r * 20) >> 16) + 10;
            else c->limiter_548 = ((int32_t)(r << 1) >> 16) + 2;
        } else c->limiter_548 = ((int32_t)(r << 1) >> 16) + g * 3;
    }
    if (c->limiter_548 > 0) { c->throttle = 0; target = 0; c->limiter_548--; }
    int kind = I(0x4c);
    if (kind == 1 || kind == 2) {   /* turbo / supercharger boost */
        float lo, hi;
        if (kind == 2) { lo = red * 0.16666667f; hi = red * 0.6666667f; }
        else { lo = red * 0.25f; hi = red * 0.5f; }
        float d = c->rpm_db4 - lo, level = 0;
        if (d > 0) { level = d / (hi - lo); if (!(1.0f > level)) level = 1.0f; }
        float floor_ = (c->rpm_db4 / red) * 0.5f;
        if (kind == 1) floor_ = c->throttle * floor_;
        float want = level * c->throttle;
        float b = floor_ > want ? floor_ : want;
        if (c->shift_timer_d84 == 0) {
            float boost = c->boost_54c;
            if (kind == 2) {
                if (!(b > boost)) { float t = boost - 0.1f; if (!(b > t)) b = t; }
            } else if (b > boost) { float t = boost + 0.05f; if (b > t) b = t; }
            else { float t = boost - 0.05f; if (!(b > t)) b = t; }
            c->boost_54c = b;
        }
    }
    c->spin_front_dbc = 0;
    c->spin_rear_db8 = 0;
    if (g == 1 || c->shift_timer_d84 > 0 || !rear) { free_rev(c, target, misfire, g); return 0.0f - drag; }
    if (c->auto_box == 1 || c->ai_da8) auto_gearbox(c);
    float ratio = (c->shift_timer_d84 != 0 && c->downshift_d83 == 0) ? W(s, 0x60, c->prev_gear_d81)
                                                                     : W(s, 0x60, c->gear_d82);
    float wheel = ratio * c->vel_g[2];
    float r = red > c->rpm_db4 ? c->rpm_db4 : red;
    if (0 > r) r = 0;
    int idx = (int)(r * 0.002f);
    float t0 = W(s, 0x9c, idx), t1 = W(s, 0x9c, idx + 1);
    float torque = (r - (float)(idx * 500)) * 0.002f * (t1 - t0) + t0;
    int gear = c->gear_d82;
    float f0 = torque * W(s, 0x190, gear);
    float f1 = (1.0f - damage_engine(c) * 0.0033333334f) * f0;
    float full_force = (1.0f - damage_gearbox(c) * 0.005f) * f1;
    float wheel_abs = fabs87(wheel);
    float lag = target - wheel_abs;
    if (fabs87(lag) < 125.0f && red - 300.0f > target) lag = 0;
    float slip = c->rpm_db4 - wheel_abs;
    g = c->gear_d82;
    int slipping = (slip > 250.0f && c->shift_timer_d84 == 0 && g != 1) || (g > 1 && !(c->vel_g[2] >= -0.1f)) ||
                   (g == 0 && c->vel_g[2] > 0.1f) || (c->spin_rear_db8 == 1 && c->limiter_548 == 0);
    float force;
    if (slipping) {
        int awd = F(0x5c) > 0;
        float demand = fabs87(full_force * 15.0f);
        float excess = awd ? 120.0f - (demand - (c->w[3].grip + c->w[2].grip + c->w[1].grip + c->w[0].grip))
                           : 100.0f - (demand - (c->w[3].grip + c->w[2].grip));
        float gas = c->gas_d7c * 0.003937008f;
        if (0.3f > gas) gas = 0.3f;
        float fall = excess / gas + (1.0f - c->throttle) * 100.0f;
        if (I(0x54) <= 4 && g > 2) c->rpm_db4 = c->rpm_db4 - slip * 0.16666667f;
        if (!(c->throttle >= 0.5f) || misfire) c->rpm_db4 = c->rpm_db4 - slip * 0.16666667f;
        else {
            if (slip > red8) { if (awd) c->spin_front_dbc = 2; c->spin_rear_db8 = 2; }
            float step = slip > fall ? fall : slip;
            c->rpm_db4 = c->rpm_db4 - step;
        }
        force = full_force;
    } else if (!(lag >= 0)) {
        float limit = W(s, 0x170, g) * 81920.0f;
        float fall = -slip, delta;
        if (g == 0) delta = fall > limit ? fall : limit;
        else delta = fall > limit ? limit : fall;
        if (wheel_abs > red + 500.0f) { force = -full_force; c->rpm_db4 = delta + c->rpm_db4; }
        else {
            float f = full_force;
            if (c->limiter_548 > 0) f *= 4.0f;
            float braking = -(f * F(0x98));
            float gd = damage_gearbox(c) * 0.02f + 1.0f;   /* engine braking grows with gearbox damage, up to 5x */
            if (5.0f <= gd) gd = 5.0f;
            force = gd * braking;
            c->rpm_db4 = delta + c->rpm_db4;
            if (!(c->rpm_db4 > target)) c->rpm_db4 = target;
        }
    } else if (lag == 0) {
        force = drag;
        c->rpm_db4 = wheel;
    } else {
        if (misfire) { c->rpm_db4 = c->rpm_db4 - 100.0f; force = 0; }
        else {
            if (slip > 200.0f) c->rpm_db4 = c->rpm_db4 - 200.0f;
            else if (!(slip >= -200.0f)) c->rpm_db4 = c->rpm_db4 + 200.0f;
            else c->rpm_db4 = wheel;
            force = full_force * c->throttle;
        }
        if (c->rpm_db4 > target) c->rpm_db4 = target;
    }
    if (!(c->rpm_db4 >= 0)) {
        float stop = -(c->vel_g[2] * 32.0f);
        int keep = (force > 0 && stop > 0 && force - stop > 0) || (!(force >= 0) && !(stop >= 0) && !(force - stop >= 0));
        if (keep) return force - drag;
        c->rpm_db4 = 0;
        return stop - drag;
    }
    float cap = red * 1.25f;
    if (!(cap >= c->rpm_db4)) c->rpm_db4 = cap;
    return force - drag;
}

/* ---------------------------------------------------------------------------------------- V2 tyres -- */
const uint32_t ORIG_GRIP_TABLE[48] = {
    0x3f000000, 0x3f000000, 0x3f000000, 0x3f800000, 0x3f666666, 0x3f8ccccd, 0x3f59999a, 0x3f666666, 0x3f59999a,
    0x3f333333, 0x3f466666, 0x3f200000, 0x3f733333, 0x3f666666, 0x3f866666, 0x3f59999a, 0x3f600000, 0x3f4ccccd,
    0x3f333333, 0x3f4ccccd, 0x3f19999a, 0x3f666666, 0x3f666666, 0x3f800000, 0x3f19999a, 0x3f400000, 0x3f000000,
    0x3f2ccccd, 0x3f400000, 0x3f19999a, 0x3f59999a, 0x3f4ccccd, 0x3f733333, 0x3f666666, 0x3f59999a, 0x3f666666,
    0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000,
    0x3f800000, 0x3f800000, 0x3f800000};
const uint32_t ORIG_GRIP_TABLE_AUTOBAHN[48] = {
    0x3f000000, 0x3f000000, 0x3f000000, 0x3f666666, 0x3f800000, 0x3f8ccccd, 0x3f666666, 0x3f59999a, 0x3f59999a,
    0x3f466666, 0x3f333333, 0x3f200000, 0x3f666666, 0x3f733333, 0x3f866666, 0x3f600000, 0x3f59999a, 0x3f4ccccd,
    0x3f4ccccd, 0x3f333333, 0x3f19999a, 0x3f666666, 0x3f666666, 0x3f800000, 0x3f400000, 0x3f19999a, 0x3f000000,
    0x3f400000, 0x3f2ccccd, 0x3f19999a, 0x3f4ccccd, 0x3f59999a, 0x3f733333, 0x3f59999a, 0x3f666666, 0x3f666666,
    0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000,
    0x3f800000, 0x3f800000, 0x3f800000};
static const float SLIDE_FACTOR[3] = {8.0f, 8.0f, 6.0f};
static int g_autobahn_alt;   /* g_TrackIsAutobahn and no overhead support (0x473330 result 0) */

static void grip_limits(OCar *c) {   /* Car_WheelGripLimits 0x4a1900 */
    const OSpecs *s = c->s;
    float load = c->gnd[1][1] * F(0xf4) * 9.8f;
    int alt = g_autobahn_alt;
    int swap = (c->flags_52c & 8) || c->ai_da8;
    for (int i = 0; i < 4; i++) {
        OWheel *w = &c->w[i];
        int tyre = I(0x1c0);
        const uint32_t *table;
        if (alt) { if (swap && tyre == 0) tyre = 1; w->alt_grip = 1; table = ORIG_GRIP_TABLE_AUTOBAHN; }
        else { if (swap && tyre == 1) tyre = 0; w->alt_grip = 0; table = ORIG_GRIP_TABLE; }
        int k = tyre + (w->surface & 0xf) * 3;
        float factor = fbits(table[k < 48 ? k : 47]);
        w->grip = i < 2 ? factor * F(0xf0) * load * 0.5f : (1.0f - F(0xf0)) * factor * load * 0.5f;
    }
    float d = c->accel_d4c[2] * F(0xf8) * -0.10204081f * load * -0.2f / F(0x11c);
    if (c->gas_eff_d7f != 0 && c->vel_g[2] > 0) {
        float f = 1.0f - fabs87(c->slip_ratio_dc0) * 10.0f;
        if (0 > f) f = 0;
        d *= f;
    }
    c->w[0].grip -= d; c->w[1].grip -= d; c->w[2].grip += d; c->w[3].grip += d;
    float l = c->accel_d4c[0] * F(0xf8) * -0.10204081f * load * 0.2f / F(0x11c);
    float split = l / F(0x130);
    if (l > 0) { c->w[0].grip -= split; c->w[2].grip -= split; c->w[1].grip += l; c->w[3].grip += l; }
    else { c->w[0].grip -= l; c->w[2].grip -= l; c->w[1].grip += split; c->w[3].grip += split; }
    c->field_84 = fbits(0x3f947ae1);   /* 1.16 */
    if (c->vel_g[2] > 5.0f) {
        float aero = 1.0f - damage_aero(c) * 0.005f;
        float front = aero * F(0x10c) * c->vel_g[2];
        c->w[0].grip += front; c->w[1].grip += front;
        float rear = aero * F(0x110) * c->vel_g[2];
        c->w[2].grip += rear; c->w[3].grip += rear;
        if (c->ground_up_3a0 > 0.939f) c->field_84 = rear * 8.0f + c->field_84;
    }
}
static void locked_slide(OCar *c, OWheel *w) {
    float g = (1.0f - damage_tyres(c) * 0.005f) * w->grip;
    float lat = fabs87(w->cancel_lat), lng = fabs87(w->cancel_long);
    float sv = lat > lng ? lng * 0.25f + lat : lat * 0.25f + lng;
    float target = g - g / SLIDE_FACTOR[OS_I(c->s, 0x1c0)];
    w->skid = sv > g ? (sv - g + w->skid * 3.0f) * 0.25f : 0;
    float sk = w->skid * 0.1f;
    w->skid = sk > 1.0f ? 1.0f : sk;
    float factor = fabs87(sv) > 0.01f ? target / sv : lat;
    w->lat = factor * w->cancel_lat;
    w->lng = factor * w->cancel_long;
}
static void friction_circle(OCar *c, OWheel *w) {
    float lng = fabs87(w->lng * 0.9f), lat = fabs87(w->lat);
    float comb = lat > lng ? lng * 0.25f + lat : lat * 0.25f + lng;
    float g = (1.0f - damage_tyres(c) * 0.005f) * w->grip;
    int front = w->is_front;
    int over = fabs87(w->lng) > g && c->gas_eff_d7f > 0x80;
    int spinning = front ? (over || c->spin_front_dbc == 2) : (over || c->spin_rear_db8 == 2);
    float k = (!front && spinning) ? 4.0f : SLIDE_FACTOR[OS_I(c->s, 0x1c0)];
    int res20 = c->res_20 != 0;
    if (!(comb > g)) w->skid = 0;
    else {
        int scale_only = res20 && !front && fabs87(c->slip_ratio_dc0) < 0.15f;
        if (!scale_only && c->ai_da8 && (w->surface > 1 || OS_I(c->s, 0x1c0) == 2)) scale_only = 1;
        if (scale_only) {
            float q = g / comb;
            w->skid = 0;
            if (c->gear_d82 > 2 || c->ai_da8) w->lat = q * w->lat;
            w->lng = q * w->lng;
        } else {
            float excess = comb - g, a = excess / k, b = g / k;
            float drop = b > a ? a : b;
            float sc = (g - drop) / comb;
            float gain = front ? excess * 0.5f : excess * 12.0f;
            w->skid = (w->skid * 3.0f + gain) * 0.25f;
            w->lat = sc * w->lat;
            w->lng = sc * w->lng;
        }
    }
    if (!front && spinning && !res20) w->skid = comb;
    if (w->skid > 1.0f) w->skid = 1.0f;
    if (res20) w->skid *= 0.5f;
}
static void tyre_force(OCar *c, OWheel *w) {   /* Wheel_TyreForce 0x4a20d0 */
    const OSpecs *s = c->s;
    float grip = w->grip;
    w->skid = 0; w->locked = 0; w->lng = 0; w->lat = 0;
    float angle = F(0xfc) * w->steer * 0.05882353f;
    int rotate = !(angle == 0 || angle != angle);
    if (rotate) {
        float sn = sin_turns(angle * 0.00390625f), co = cos_turns(angle * 0.00390625f);
        float la = w->cancel_lat, lo = w->cancel_long;
        w->cancel_lat = co * la - sn * lo;
        w->cancel_long = co * lo + sn * la;
    }
    int clamped = 0;
    float demand = w->demand, cancel = w->cancel_long;
    if (!(demand >= 0) && !(cancel >= 0)) {
        if (!(c->throttle > 0.25f) || c->gear_d82 != 0) { w->demand = demand > cancel ? demand : cancel; clamped = 1; }
    } else if (demand > 0 && cancel > 0 && (!(c->throttle > 0.25f) || c->gear_d82 <= 1)) {
        w->demand = demand > cancel ? cancel : demand; clamped = 1;
    }
    demand = F(0xf4) * w->demand;
    w->demand = demand;
    int over_grip = clamped && fabs87(demand) > w->grip;
    int hb_rear = c->handbrake_d85 && !w->is_front && fabs87(c->vel_g[2]) > 0.5f;
    if (over_grip || hb_rear) {
        if (c->handbrake_d85) { locked_slide(c, w); w->locked = 1; goto rotate_back_locked; }
        if (c->res_24 == 0 && (16.0f - w->grip) * 2.0f >= c->vel_g[2] && c->brake_eff_d80 >= 0xec &&
            (fabs87(c->vel_g[2]) >= 5.0f || c->spin_rear_db8) &&
            (c->ai_da8 == 0 || (w->surface <= 1 && I(0x1c0) != 2))) {
            locked_slide(c, w); w->locked = 1; goto rotate_back_locked;
        }
        if (demand > w->grip) w->demand = w->grip;
        else if (demand < -w->grip) w->demand = -w->grip;
        if (c->res_24 && c->vel_g[2] < 25.0f) {
            if (g_osched % 4 == 0) { locked_slide(c, w); w->locked = 1; goto rotate_back_locked; }
            w->skid = 0;
        }
    }
    {
        float lat = w->cancel_lat, lng = w->cancel_long;
        float alpha = 0;
        if (!(fabs87(lng) == 0 || lng != lng)) {
            float t = atan2_turns(lat, lng * -0.5f);
            if (lng > 0) {
                if (lat > 0) alpha = (0.5f - t) * 256.0f;
                else if (lat < 0) alpha = (-0.5f - t) * 256.0f;
                else alpha = t * 256.0f;
            } else alpha = t * 256.0f;
        }
        int have = 1;
        float f;
        if (!w->is_front) {
            float a = fabs87(alpha);
            float m = !(a > 1.0f) ? 1.0f : (a > 2.0f ? 2.0f : a);
            f = m * grip * 0.5f;
            if (alpha < 0) f = -f;
        } else {
            f = fabs87(alpha);
            if (f > 16.0f) f = 16.0f;
            f = f * grip * 0.083333336f;
            if (alpha < 0) f = -f;
            w->lat = f;
            have = fabs87(lng) + fabs87(lat) < 32.0f;
        }
        if (have) {
            float la = w->cancel_lat, fa = fabs87(f);
            if (la > 0) w->lat = la > fa ? fa : la;
            else w->lat = la > -fa ? la : -fa;
        }
        w->f94 = 0;
        w->lng = w->demand;
        friction_circle(c, w);
    }
    if (rotate) {
        float sn = sin_turns(angle * -0.00390625f), co = cos_turns(angle * -0.00390625f);
        float la = w->lat, lo = w->lng;
        w->lat = co * la - sn * lo;
        w->lng = co * lo + sn * la;
    }
    return;
rotate_back_locked:
    /* lock() returns from tyre_force before the back rotation (the Rust port's early return) */
    return;
}

/* ------------------------------------------------------------------------------- V5 planar dynamics -- */
static void build_ground_frame(OCar *c, const float *n, float up) {   /* Car_BuildGroundFrame 0x49ba30 */
    if (!(c->flags_52c & 1) && up > 0.9f) {
        vcopy(c->gnd[0], c->ax[0]); vcopy(c->gnd[1], n); vcopy(c->gnd[2], c->ax[2]);
        return;
    }
    vcopy(c->gnd[1], n);
    if (!(up >= 0.5f)) {
        float d = dot(c->ax[0], n);
        float a = !(d >= 0) ? -d : d;
        if (a > 0.5f) {
            float gr[3], gf[3];
            cross(gr, n, c->ax[2]); normalize(gr);
            cross(gf, gr, n); normalize(gf);
            vcopy(c->gnd[0], gr); vcopy(c->gnd[2], gf);
            return;
        }
    }
    float gf[3], gr[3];
    cross(gf, c->ax[0], n); normalize(gf);
    cross(gr, n, gf); normalize(gr);
    vcopy(c->gnd[2], gf); vcopy(c->gnd[0], gr);
}
static float ground_speed(const float *v) {
    float a = fabs87(v[0]), b = fabs87(v[2]);
    return a <= b ? a * 0.25f + b : b * 0.25f + a;
}
static void slope_gravity(OCar *c) {   /* Car_SlopeGravity 0x49f0c0 */
    if (c->flags_52c & 0x10) return;
    if (c->brake_eff_d80 < 0x40) c->accel_d4c[2] = c->ax[2][1] * -4.9f + c->accel_d4c[2];
    float lat = fabs87(c->vel_g[0]);
    if (lat > 1.0f || !(c->ax[1][1] >= 0.833f)) c->accel_d4c[0] = c->ax[0][1] * -19.6f + c->accel_d4c[0];
}
static void planar_dynamics(OCar *c) {   /* Car_PlanarDynamics 0x49f160 */
    const OSpecs *s = c->s;
    int front = !(c->w[0].airborne && c->w[1].airborne && c->height_424 > 0.05f);
    int rear = !(c->w[2].airborne && c->w[3].airborne && c->height_424 > 0.05f);
    c->front_contact = front;
    c->rear_contact = rear;
    /* 1. ground-frame velocities, slip ratio */
    for (int k = 0; k < 3; k++) { c->vel_g[k] = dot(c->vel, c->gnd[k]); c->ang_g[k] = dot(c->ang, c->gnd[k]); }
    float d58 = c->vel_g[0], d5c = c->vel_g[1], d60 = c->vel_g[2];
    c->slip_ratio_dc0 = d60 > 5.0f ? d58 / d60 : 0;
    /* 2. cancel vectors, yaw damping */
    float lat = d58 * 32.0f * -0.5f, norm = d5c * 32.0f * -0.5f, fwd = d60 * 32.0f * -0.5f;
    float y = F(0x1b4) * c->ang[1] * 32.0f * -0.5f;
    float speed = c->speed_35c;
    y = !(speed >= 10.0f) ? (speed + 30.0f) * y * 0.025f : (speed + 70.0f) * y * 0.0125f;
    float grav[3] = {0, -9.8f, 0};
    for (int k = 0; k < 3; k++) c->gravity_local[k] = dot(grav, c->gnd[k]);
    for (int i = 0; i < 4; i++) {
        c->w[i].cancel_lat = i < 2 ? y + lat : lat - y;
        c->w[i].cancel_normal = norm;
        c->w[i].cancel_long = fwd;
    }
    /* 3. controls */
    apply_controls(c);
    /* 4. steering target: gravity drift, damage pull, alignment wobble */
    int drift = fistp(c->gravity_local[0] * 8.0f);
    if (drift < -0x40) drift = -0x40;
    if (drift > 0x40) drift = 0x40;
    float pull = c->damage[2] * 0.25f - c->damage[0] * 0.25f;
    if (g_osched % 4 == 0) {
        uint32_t r = rnd_word();
        float wobble = ((float)r * (1.0f / 65536.0f) - 0.5f) * alignment_noise(c) * 0.5f;
        if (!(speed >= 15.0f)) wobble = wobble * speed * 0.06666667f;
        pull = wobble + pull;
    }
    int target = fistp(pull) + c->steer_d94 + drift;
    if (target < -0x7f) target = -0x7f;
    if (target > 0x7f) target = 0x7f;
    /* 6. front wheel steer: toe, damage, speed-dependent lock */
    float lock = F(0xfc);
    if (!(speed >= 30.0f)) lock *= 1.75f - speed * 0.025f;
    if (!(20.0f > lock)) lock = 20.0f;
    lock = lock * (17.0f / F(0xfc));
    float st = (float)target;
    c->w[0].steer = (st + F(0x100)) * (1.0f - c->damage[0] * 0.001953125f) * lock * 0.007874016f;
    c->w[1].steer = (st - F(0x100)) * (1.0f - c->damage[2] * 0.001953125f) * lock * 0.007874016f;
    if (d60 > 80.0f) {
        float q = d60 * 0.0125f;
        c->w[0].steer /= q; c->w[1].steer /= q;
    }
    for (int i = 0; i < 2; i++) c->steer_smooth[i] = c->w[i].steer * 0.5f + c->steer_smooth[i] * 0.5f;
    /* 7. engine */
    float drive = engine_drive_force(c);
    if (!front && !rear) {
        c->accel_d4c[0] = c->accel_d4c[1] = c->accel_d4c[2] = 0;
        for (int i = 0; i < 4; i++) c->w[i].skid = 0;
        return;
    }
    c->field_d2c = 0;
    /* 8. brake */
    float brake = (1.0f - damage_brakes(c) * 0.005f) * F(0x104) * c->brake;
    float cap = fabs87(d60) * 32.0f;
    if (brake > cap) brake = cap;
    if (d60 > 0) brake = -brake;
    float brake_front = brake * F(0x108);
    /* 9. grip */
    grip_limits(c);
    c->accel_d4c[0] = c->accel_d4c[1] = c->accel_d4c[2] = 0;
    /* 10. demand: drive split by grip per axle, plus the brake */
    float share = F(0x5c), f = drive;
    float g0 = c->w[0].grip, g1 = c->w[1].grip, g2 = c->w[2].grip, g3 = c->w[3].grip;
    float sf = g1 + g0, sr = g2 + g3;
    c->w[0].demand = f * share * g0 / sf;
    c->w[1].demand = g1 * share * f / sf;
    c->w[2].demand = (1.0f - share) * g2 * f / sr;
    c->w[3].demand = (1.0f - share) * g3 * f / sr;
    for (int i = 0; i < 4; i++) { c->w[i].locked = 0; c->w[i].lng = 0; c->w[i].lat = 0; }
    float hf = brake_front * 0.5f, hr = (brake - brake_front) * 0.5f;
    for (int i = 0; i < 4; i++) c->w[i].demand = (i < 2 ? hf : hr) + c->w[i].demand;
    /* 11. tyre forces per axle in contact */
    for (int i = 0; i < 4; i++)
        if ((i < 2 && front) || (i >= 2 && rear)) tyre_force(c, &c->w[i]);
    /* 12. sums, yaw torque */
    float lng = ((c->w[3].lng + c->w[2].lng) + c->w[1].lng) + c->w[0].lng;
    float rear_lat = c->w[3].lat + c->w[2].lat, front_lat = c->w[1].lat + c->w[0].lat;
    float arm = F(0x1b8);
    float torque = (front_lat - rear_lat) * arm - (((c->w[2].lng + c->w[0].lng) - c->w[1].lng) - c->w[3].lng) * arm;
    c->accel_d4c[0] = front_lat + rear_lat;
    c->accel_d4c[1] = 0;
    c->accel_d4c[2] = lng * F(0x1bc);
    slope_gravity(c);
    /* 13. integrate at 32 Hz: world = transpose(ground frame) * local */
    for (int k = 0; k < 3; k++)
        c->accel_d40[k] = c->accel_d4c[0] * c->gnd[0][k] + c->accel_d4c[1] * c->gnd[1][k] + c->accel_d4c[2] * c->gnd[2][k];
    for (int k = 0; k < 3; k++) c->ang_accel_d34[k] = torque * c->gnd[1][k];
    for (int k = 0; k < 3; k++) c->vel[k] = c->accel_d40[k] * 0.03125f + c->vel[k];
    c->ang[0] = c->ang_accel_d34[0] * 0.03125f + c->ang[0];
    c->ang[2] = c->ang_accel_d34[2] * 0.03125f + c->ang[2];
    c->ang[1] = c->ang_accel_d34[1] * (c->res_518 == 0 ? 0.020833334f : 0.03125f) + c->ang[1];
    c->filter_e08 = c->accel_d4c[0] * 0.25f + c->filter_e08 * 0.75f;
    c->filter_e04 = c->filter_e04 * 0.9f + c->accel_d4c[2] * 0.1f;
    /* 14. damping */
    if (c->surface_464 == 3 && c->speed_35c > 44.64f) { vscale(c->vel, fbits(0x3f7eb852)); return; }
    speed = c->speed_35c;
    if (c->gear_d82 > 1) {
        if (!(c->throttle >= 0.25f) && !(speed >= 30.0f) && F(0xf4) > 2.5f) {
            float k = 1.0f - fabs87(c->ang[1]) * 0.05f;
            c->vel[0] *= k; c->vel[2] *= k;
            return;
        }
    } else if (c->gear_d82 == 1 && !(fabs87(c->gravity_local[2]) >= 0.5f)) {
        float k = (!(fabs87(d60) >= 20.0f) || abs(c->steer_d94) > 0x20) ? fbits(0x3f7d70a4) : fbits(0x3f7f7cee);
        vscale(c->vel, k); vscale(c->ang, k);
        return;
    }
    if (c->handbrake_d85 && !(speed >= 1.0f)) vscale(c->vel, 0.5f);
}
static void dynamics_tick(OCar *c) {   /* Car_DynamicsTick 0x49fd30 */
    if (c->ground_up_3a0 >= 0.5f) { planar_dynamics(c); return; }
    c->spin_rear_db8 = 0;
    c->slip_ratio_dc0 = 0;
    for (int i = 0; i < 4; i++) c->w[i].skid = 0;
    c->rpm_db4 = !(c->rpm_db4 > 500.0f) ? 0 : c->rpm_db4 - 500.0f;
    if (!(c->height_424 >= 0.5f)) {
        vscale(c->vel, fbits(0x3f733333));
        if (!(c->ground_up_3a0 >= 0.2f)) {
            float k = fbits(0x3f7ae148);
            c->ang[1] *= k; c->pitch_filter_dc4 *= k; c->roll_filter_dc8 *= k;
        }
    }
}

/* ---------------------------------------------------------------------------------- 64 Hz integration -- */
static void spin_wheels(OCar *c) {   /* Car_SpinWheels 0x4a2790 */
    const OSpecs *s = c->s;
    for (int i = 0; i < 4; i++) {
        OWheel *w = &c->w[i];
        if (w->locked) goto wrap;
        int front = i < 2;
        int undriven = (!(F(0x5c) >= 0.01f) && front) || (F(0x5c) > 0.99f && !front);
        float rate;
        if (undriven || c->gear_d82 == 1) rate = c->vel_g[2] / F(0x148);
        else {
            int g = c->gear_d82 >= 0 && c->gear_d82 < 8 ? c->gear_d82 : 1;
            rate = c->rpm_db4 / (F(0x60 + 4 * g) * F(0x148));
        }
        w->spin = rate * 0.015625f + w->spin;
    wrap:
        if (w->spin > 1.0f) w->spin = w->spin - (float)fistp(w->spin);
    }
}
static void update_world_points(OCar *c) {   /* Car_UpdateWorldPoints 0x49ae30 */
    for (int i = 0; i < c->npoints; i++) {
        const float *p = c->body_points[i];
        for (int k = 0; k < 3; k++)
            c->world_points[i][k] = p[0] * c->ax[0][k] + p[1] * c->ax[1][k] + p[2] * c->ax[2][k] + c->pos[k];
    }
}
static void integrate_position(OCar *c) {   /* Car_IntegratePosition 0x49b7a0 */
    if (!c->active_7f || c->frozen_7d) return;
    float d[3] = {c->vel[0] * 0.015625f, c->vel[1] * 0.015625f, c->vel[2] * 0.015625f};
    for (int k = 0; k < 3; k++) c->pos[k] += d[k];
    if (!(c->flags_52c & 0x80)) {
        for (int i = 0; i < 4; i++) for (int k = 0; k < 3; k++) c->w[i].point[k] += d[k];
        spin_wheels(c);
    }
}
static void mat_mul(float o[3][3], const float a[3][3], const float b[3][3]) {
    float t[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) t[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    memcpy(o, t, sizeof(t));
}
static void reorthonormalise(float m[3][3]) {   /* 0x4a4810 */
    static const float K[3] = {-0.125f, 0.09375f, -0.078125f};
    for (int round = 0; round < 4; round++) {
        float mt[3][3], p[3][3], e[3][3], q[3][3], sum[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) mt[i][j] = m[j][i];
        mat_mul(p, mt, m);
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
            e[i][j] = p[i][j] - (i == j ? 1.0f : 0.0f);
            q[i][j] = sum[i][j] = i == j ? 1.0f : 0.0f;
        }
        for (int k = 0; k < 3; k++) {
            mat_mul(q, q, e);
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) sum[i][j] += q[i][j] * K[k];
        }
        mat_mul(m, m, sum);
    }
}
static void integrate_orientation(OCar *c) {   /* Car_IntegrateOrientation 0x49b8e0 */
    if (!c->active_7f || c->frozen_7d) return;
    float a0 = c->ang[0] * 0.015625f, a1 = c->ang[1] * 0.015625f, a2 = c->ang[2] * 0.015625f;
    float sx = sin_turns(a0), cx = cos_turns(a0), sy = sin_turns(a1), cy = cos_turns(a1);
    float sz = sin_turns(a2), cz = cos_turns(a2);
    const float rx[3][3] = {{1, 0, 0}, {0, cx, sx}, {0, -sx, cx}};
    const float ry[3][3] = {{cy, 0, -sy}, {0, 1, 0}, {sy, 0, cy}};
    const float rz[3][3] = {{cz, sz, 0}, {-sz, cz, 0}, {0, 0, 1}};
    float t[3][3];
    mat_mul(t, rx, ry);
    mat_mul(t, t, rz);
    mat_mul(c->ax, c->ax, t);
    update_world_points(c);
    if (--c->reortho_80 == 0) { reorthonormalise(c->ax); c->reortho_80 = 0x20; }
}

/* ------------------------------------------------------------------------------ V6 ground, attitude -- */
static float plane_at(const float *q, const float *n, const float *base) {
    return (-((q[0] - base[0]) * n[0]) - (q[2] - base[2]) * n[2]) / n[1] + base[1];
}
static float material_noise(OCar *c, int i) {   /* 0x499730 */
    OWheel *w = &c->w[i];
    if (c->ground_up_3a0 < fbits(0x3f5c28f6)) return 0;
    float period, amp;
    switch (w->surface & 15) {
        case 3: case 9: case 5: period = 2.5f; amp = 0.1f; break;
        case 2: case 7: period = 0.25f; amp = fbits(0x3cf5c28f); break;
        case 4: case 10: period = 0.5f; amp = fbits(0x3cf5c28f); break;
        default: period = 0.5f; amp = 0; break;
    }
    float ph = c->speed_35c * 0.03125f + w->noise[2];
    w->noise[2] = ph;
    if (ph > period || amp < 0.01f) {
        w->noise[2] = 0;
        w->noise[0] = w->noise[1];
        uint32_t r = rnd_word();
        w->noise[1] = amp * 0.16666667f - (float)r * amp * (1.0f / 65536.0f);
    }
    return (w->noise[1] - w->noise[0]) * (w->noise[2] / period) + w->noise[0];
}
static void clamp_local_angular(OCar *c) {
    for (int k = 0; k < 3; k++) {
        if (c->ang_g[k] > 0.75f) c->ang_g[k] = 0.75f;
        else if (!(c->ang_g[k] >= -0.75f)) c->ang_g[k] = -0.75f;
    }
}
static void ground_height(OCar *c, const float *n, const float *mean) {   /* 0x49a900 */
    float low[4] = {1000, 1000, 1000, 1000};
    int upright = c->ground_up_3a0 > 0.939f && !(c->flags_52c & 0x80);
    int np = upright ? (c->npoints < 4 ? c->npoints : 4) : c->npoints;
    for (int i = 0; i < np; i++) {
        float r[3] = {c->world_points[i][0] - mean[0], c->world_points[i][1] - mean[1], c->world_points[i][2] - mean[2]};
        float d = dot(n, r);
        if (!(d > low[0])) { low[3] = low[2]; low[2] = low[1]; low[1] = low[0]; low[0] = d; }
        else if (!(d > low[1])) { low[3] = low[2]; low[2] = low[1]; low[1] = d; }
        else if (!(d > low[2])) { low[3] = low[2]; low[2] = d; }
        else if (!(d > low[3])) low[3] = d;
    }
    if (upright) {
        float h = ((low[3] + low[2] + low[1] + low[0]) * 0.25f + low[0]) * 0.5f;
        c->height_428 = c->height_424 = h;
        return;
    }
    c->height_424 = low[0];
    c->height_428 = (low[2] + low[1] + low[0]) * 0.33333334f;
}
static void attitude(OCar *c, int off) {   /* 0x49a432..0x49a8a4 */
    const OSpecs *s = c->s;
    float div = c->res_518 ? 4.0f : 8.0f;
    const float *r = c->ax[0], *u = c->ax[1], *f = c->ax[2];
    c->ang_g[0] = dot(c->ang, r);
    c->ang_g[1] = dot(c->ang, u);
    float roll_ext = dot(c->ang, f);
    c->ang_g[2] = roll_ext;
#define DISP(i) (c->w[i].disp[1])
    float pitch0 = ((DISP(2) + DISP(3)) - (DISP(0) + DISP(1))) / div;
    int simple = c->flags_52c & 0x20;
    float d54 = c->accel_d4c[2];
    if (simple) {
        float a = d54 > 10.0f ? 10.0f : (!(d54 >= -10.0f) ? -10.0f : d54);
        c->pitch_filter_dc4 = a * F(0x128) * 0.125f + c->pitch_filter_dc4 * 0.8f;
    } else if (c->res_518) c->pitch_filter_dc4 = d54 * F(0x128);
    else {
        float k = d54 > 0 ? 0.125f : 0.175f;
        c->pitch_filter_dc4 = F(0x128) * d54 * k + c->pitch_filter_dc4 * 0.8f;
    }
    float p = pitch0 - c->pitch_filter_dc4, lim = F(0x134);
    float pitch = p > 0 ? (p > lim ? lim : p) : (!(p > -lim) ? -lim : p);
    float roll0 = ((DISP(3) + DISP(1)) - (DISP(2) + DISP(0))) / div;
#undef DISP
    float d4c = c->accel_d4c[0];
    if (simple) c->roll_filter_dc8 = F(0x12c) * d4c * 0.15f + c->roll_filter_dc8 * 0.8f;
    else if (c->res_518) c->roll_filter_dc8 = F(0x12c) * d4c;
    else c->roll_filter_dc8 = F(0x12c) * d4c * 0.25f + c->roll_filter_dc8 * 0.8f;
    float gas = (1.0f - c->gas_eff_d7f * 0.0007843137f) * c->roll_filter_dc8;
    float roll = roll0 + gas, rlim = F(0x138);
    if (roll > 0) { if (!(roll <= rlim)) roll = rlim; }
    else if (!(roll > -rlim)) roll = -rlim;
    c->ang_g[0] = (F(0x114) * c->ang_g[0]) * 0.925f + pitch;
    c->ang_g[2] = roll_ext * F(0x118) + roll;
    clamp_local_angular(c);
    for (int k = 0; k < 3; k++) c->ang[k] = c->ang_g[0] * r[k] + c->ang_g[1] * u[k] + c->ang_g[2] * f[k];
    if (off == 0) return;
    int side_a = c->w[0].airborne || c->w[2].airborne, side_b = c->w[1].airborne || c->w[3].airborne;
    if (side_a && side_b) return;
    float rl = c->ang_g[2];
    float lx = sin_turns(rl) * c->half[0] * -2.0f, ly = cos_turns(rl) * c->half[1] * -2.0f;
    if ((side_a && rl < 0) || (side_b && rl > 0)) ly = -ly;
    for (int k = 0; k < 3; k++) c->pos[k] = (lx * r[k] + ly * u[k]) * 0.03125f + c->pos[k];
}

typedef struct { float mean[3], normal[3]; int off; } WheelGround;
static WheelGround wheel_ground_and_attitude(OCar *c, const OWorld *wo) {   /* 0x499a70 */
    const OSpecs *s = c->s;
    float ride = F(0x120), travel = F(0x124);
    const float *up = c->ax[1];
    float mult[4] = {1, 1, 1, 1}, sum[3] = {0, 0, 0}, contacts[4][3], queries[4][3];
    for (int i = 0; i < 4; i++) {
        const float *p = i < c->npoints ? c->world_points[i] : c->pos;
        queries[i][0] = p[0]; queries[i][1] = ride * up[1] + p[1]; queries[i][2] = p[2];
    }
    for (int i = 0; i < 4; i++) {
        float *q = queries[i];
        OWheel *w = &c->w[i];
        vcopy(w->query, q);
        float hgt; const float *n = NULL, *base = NULL;
        int hit = owner_select(&c->owner[i], wo, q, 1, &hgt, &n, &base);
        uint16_t flags = hit ? c->owner[i].flags : 0;
        w->surface = flags;
        int ok = hit && (flags & 15) && !(fabs87(plane_at(q, n, base) - c->pos[1]) > 4.0f);
        float nrm[3], height;
        if (!ok) {
            if (c->alt_normal[1] > 0.1f) vcopy(nrm, c->alt_normal);
            else { nrm[0] = 0; nrm[1] = 1; nrm[2] = 0; }
            height = plane_at(q, nrm, c->alt_base);
        } else {
            vcopy(nrm, n);
            height = material_noise(c, i) + plane_at(q, n, base);
            if (i < 2) height = sin_turns(i * 0.5f + w->spin) * alignment_noise(c) * 0.00066666666f + height;   /* front wobble */
        }
        float contact[3] = {q[0], height, q[2]};
        for (int k = 0; k < 3; k++) sum[k] += contact[k];
        vcopy(contacts[i], contact);
        vcopy(w->point, contact);
        vcopy(w->normal, nrm);
        if (g_osched < 2) { w->angle = 0; w->compression = 0; continue; }
        float delta[3] = {contact[0] - q[0], contact[1] - q[1], contact[2] - q[2]};
        float proj = dot(delta, up);
        if (up[1] < 0.3f) proj = -0.1f;
        if (proj > 0) {
            float ceiling = (travel - ride) * (i < 2 ? 0.9f : 0.75f);
            if (proj > ceiling + ceiling) mult[i] = 1.25f;
            if (proj > ceiling) proj = ceiling;
            w->compression = proj;
        } else {
            float fl = travel * (w->airborne ? -1.65f : -1.6f);
            if (!(proj > fl)) proj = fl;
            w->compression = (proj + w->compression) * 0.5f;
        }
        float arg = ride * 0.1f;
        if (proj > 0) arg = w->compression * 0.1f + arg;
        float a = asinf(arg);
        w->angle = (i == 1 || i == 3) ? -a : a;
    }
    WheelGround res;
    for (int k = 0; k < 3; k++) res.mean[k] = sum[k] * 0.25f;
    int off = 0;
    const float *r = c->ax[0], *f = c->ax[2];
    for (int i = 0; i < 4; i++) {
        OWheel *w = &c->w[i];
        float gap = w->point[1] - queries[i][1];
        w->gap = gap;
        float d = -0.30625f > gap ? -0.30625f : gap;
        float e4 = d * r[1], e0 = d * up[1], dc = d * f[1];
        if (!(c->ground_up_3a0 > 0)) { e4 = -e4; e0 = -e0; dc = -dc; }
        float extra = 0;
        if (!(d >= fbits(0xbe511111))) {
            w->airborne = 1;
            off++;
            if (c->res_518 == 0) e0 *= 0.8f;
            w->load = e0;
        } else {
            w->load = e0 / up[1];
            if (fabs87(c->vel[0]) > 0.01f && fabs87(c->vel[2]) > 0.01f) {
                float dir[3] = {-c->vel[0], 0, -c->vel[2]}, t[3], slide[3];
                normalize(dir);
                cross(t, w->normal, dir);
                cross(slide, t, w->normal);
                float sv = w->airborne ? fabs87(dot(c->vel, r)) * 0.06666667f : fabs87(dot(c->accel_d40, r)) * 0.0625f;
                vscale(slide, sv);
                extra = dot(slide, up);
            }
            w->airborne = 0;
        }
        w->disp[0] = e4 * mult[i];
        w->disp[1] = e0 * mult[i] + extra;
        w->disp[2] = dc * mult[i];
    }
    /* ground normal from the contact diagonals */
    float along[3], across[3];
    for (int k = 0; k < 3; k++) {
        along[k] = ((contacts[1][k] + contacts[0][k]) - (contacts[3][k] + contacts[2][k])) * 0.5f;
        across[k] = ((contacts[3][k] + contacts[1][k]) - (contacts[2][k] + contacts[0][k])) * 0.5f;
    }
    if ((across[0] == 0 && across[1] == 0 && across[2] == 0) || (along[0] == 0 && along[1] == 0 && along[2] == 0)) {
        res.normal[0] = 0; res.normal[1] = 1; res.normal[2] = 0;
    } else {
        normalize(along); normalize(across);
        float n[3];
        cross(n, along, across);
        normalize(n);
        float raw_y = n[1];
        if (n[1] < 0) { n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2]; }
        vcopy(res.normal, n);
        if (raw_y < 0.5f) off = 4;
    }
    if (!(c->ground_up_3a0 >= 0.707f)) { c->roll_filter_dc8 *= 0.5f; c->pitch_filter_dc4 *= 0.5f; }
    else if (off < 4) attitude(c, off);
    c->wheels_off_418 = off > 1;
    update_world_points(c);
    ground_height(c, res.normal, res.mean);
    res.off = off;
    return res;
}
static void clamp_compressions(OCar *c, float dh) {   /* 0x49aec0 */
    if (c->flags_52c & 0x80) return;
    float travel = OS_F(c->s, 0x124), ride = OS_F(c->s, 0x120), uy = c->ax[1][1];
    for (int i = 0; i < 4; i++) {
        float v = -(dh * uy) + c->w[i].compression;
        if (v > 0) { float lim = (travel - ride) * (i < 2 ? 0.9f : 0.75f); c->w[i].compression = v > lim ? lim : v; }
        else c->w[i].compression = !(v > -travel) ? -travel : v;
    }
}
/* Car_ClampAngularVelocity 0x4964d0 limit: 2.25 with resource +0x518, 6.75 for flag-0x80 cars lighter than 0.75 */
static float ang_limit(const OCar *c) {
    return c->res_518 ? 2.25f : ((c->flags_52c & 0x80) && c->mass < 0.75f) ? 6.75f : 0.75f;
}
static void clamp_angular(float *w, float lim) {
    for (int k = 0; k < 3; k++) {
        if (!(lim >= w[k])) w[k] = lim;
        else if (-lim > w[k]) w[k] = -lim;
    }
}
static const uint32_t BOUNCE[16] = {0x3f000000, 0x3f333333, 0x3f000000, 0x3f000000, 0x3f333333, 0x3f000000,
                                    0x3f000000, 0x3ecccccd, 0x3f333333, 0x3f000000, 0x3f19999a, 0x3f000000,
                                    0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000};
static const uint32_t TILT_FRICTION[16] = {0x3f000000, 0x3ecccccd, 0x3f19999a, 0x3f19999a, 0x3ecccccd, 0x3f19999a,
                                           0x3e800000, 0x3ecccccd, 0x3dcccccd, 0x3e4ccccd, 0x3f0ccccd, 0x3ecccccd,
                                           0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000};
static void soft_contact(OCar *c, float h, float rise, float vy) {
    c->pos[1] -= h;
    c->height_424 = 0;
    if (!(c->flags_52d & 4) && c->ground_up_3a0 > fbits(0x3f5c28f6)) c->wheels_off_418 = 0;
    c->vel[1] = (vy > 0 && rise > 0) ? (rise > vy ? rise : vy) : rise;
    clamp_compressions(c, -h);
}
static void impact_by_direction(OCar *c, const float *dir, int mode);
static void body_point_contact(OCar *c, const float *n, const float *pp, float k) {   /* 0x496610 */
    float deepest = -1.0f, count = 0, sum[3] = {0, 0, 0};
    for (int i = 0; i < c->npoints; i++) {
        float d[3] = {c->world_points[i][0] - pp[0], c->world_points[i][1] - pp[1], c->world_points[i][2] - pp[2]};
        float depth = -dot(d, n);
        if (depth > -0.01f) {
            count += 1.0f;
            if (depth > deepest) deepest = depth;
            for (int a = 0; a < 3; a++) sum[a] += c->world_points[i][a];
        }
    }
    if (count <= 0) return;
    if (deepest < 0) deepest = 0;
    float m[3] = {sum[0] / count, sum[1] / count, sum[2] / count};
    vscale(c->ang, TWO_PI);
    float r[3] = {m[0] - c->pos[0], m[1] - c->pos[1], m[2] - c->pos[2]}, vp[3];
    cross(vp, c->ang, r);
    for (int a = 0; a < 3; a++) vp[a] += c->vel[a];
    /* 0x495f30: impulse at m */
    {
        float tangent[3]; vcopy(tangent, vp);
        float normal_speed = dot(n, c->vel), cc[3];
        cross(cc, r, n);
        float num = dot(c->ang, cc) + normal_speed;
        float quarter = c->inv_mass * 0.25f;
        float len = sqrtf(dot(cc, cc));
        float den = ((c->inv_inertia + c->inv_inertia) * len) * 0.5f + quarter;
        float j0 = -(num / den);
        float ni = j0 * 0.3f;
        c->other_434 = 0;
        c->impact_430 = fabs87(normal_speed);
        if (k > 0) {
            float tl = 0;
            if (tangent[0] != 0 || tangent[1] != 0 || tangent[2] != 0) {
                float d = dot(tangent, n);
                for (int a = 0; a < 3; a++) tangent[a] -= n[a] * d;
                tl = sqrtf(dot(tangent, tangent));
                float fac = tl <= 0.01f ? -1.0f : -(0.5f / (tl * 0.5f));
                vscale(tangent, fac);
            }
            float fr = ni * k, lin[3], t2[3], spin[3];
            for (int a = 0; a < 3; a++) lin[a] = tangent[a] * (fr * c->inv_mass * 0.5f);
            cross(t2, tangent, r);
            cross(spin, t2, r);
            float sf = fr * c->inv_inertia * 2.0f;
            for (int a = 0; a < 3; a++) lin[a] += spin[a] * sf;
            float along = dot(lin, tangent);
            if (tl < along) fr = (tl / along) * fr;
            vscale(tangent, fr);
        }
        if (ni < 0.001f) { vscale(c->ang, 0.9f); vscale(c->vel, 0.9f); }
        else {
            float tot[3], turn[3];
            for (int a = 0; a < 3; a++) tot[a] = n[a] * ni + (k > 0 ? tangent[a] : 0);
            for (int a = 0; a < 3; a++) c->vel[a] += tot[a] * (c->inv_mass * 0.5f);
            cross(turn, r, tot);
            for (int a = 0; a < 3; a++) c->ang[a] += turn[a] * (c->inv_inertia + c->inv_inertia);
            int light = (c->flags_52c & 0x80) || c->ground_up_3a0 < 0.2f;
            if (light && c->height_428 < 0.005f && ni < 10.0f && fabs87(c->ang[0]) < 1 && fabs87(c->ang[1]) < 1 &&
                fabs87(c->ang[2]) < 1) {
                vscale(c->ang, 0.75f); vscale(c->vel, 0.95f);
            }
        }
    }
    for (int a = 0; a < 3; a++) c->pos[a] += n[a] * deepest;
    for (int i = 0; i < 4; i++) for (int a = 0; a < 3; a++) c->w[i].point[a] += n[a] * deepest;
    vscale(c->ang, fbits(0x3e22f987));   /* 1 / (2 pi) */
    clamp_angular(c->ang, ang_limit(c));
    c->impact_430 = fabs87(dot(n, c->vel)) * 4.0f;
    if (c->impact_430 > c->impact_max) c->impact_max = c->impact_430;
    impact_by_direction(c, n, 0);
}
/* sound event queue car +0x110c (0x40f020): kind, patch, volume; drained by main.c after the step */
static void snd_push(OCar *c, int kind, int patch, float vol) {
    if (c->nsnd >= 4) return;
    c->snd_kind[c->nsnd] = (uint8_t)kind;
    c->snd_patch[c->nsnd] = (uint8_t)patch;
    c->snd_vol[c->nsnd] = vol;
    c->nsnd++;
}

static WheelGround ground_contact_tick(OCar *c, const OWorld *wo) {   /* Car_GroundContactTick 0x49bd40 */
    WheelGround wg = {{0, 0, 0}, {0, 1, 0}, 0};
    if (!c->active_7f || !c->ground_on_7c || c->frozen_7d) return wg;
    wg = wheel_ground_and_attitude(c, wo);
    const float *normal = wg.normal;
    float h = c->height_424;
    float rise = (wg.mean[1] - c->ground_41c) * 32.0f;
    c->ground_41c = wg.mean[1];
    c->ground_right_39c = dot(c->ax[0], normal);
    c->ground_up_3a0 = dot(c->ax[1], normal);
    c->ground_fwd_3a4 = dot(c->ax[2], normal);
    build_ground_frame(c, normal, c->ground_up_3a0);
    float gravity = (c->height_428 > 0.005f || c->res_518) ? 0.30625f * c->field_84 : 0;
    float vy = c->vel[1] - gravity;
    c->vel[1] = vy;
    c->speed_35c = ground_speed(c->vel);
    c->ground_ay_40c = ((rise - c->ground_vy_420) + c->ground_ay_40c * 7.0f) * 0.125f;
    c->ground_vy_420 = rise;
    float closing = rise - vy;
    int upright = c->ground_up_3a0 >= 0.939f && !(c->flags_52c & 0x80);
    if (upright || h >= 0.001f) {
        if (closing > 6.0f) {
            if (h < -0.05f) {
                if (c->flags_52c & 1) {   /* 0x493dd0 */
                    c->vel_g[0] = dot(c->vel, c->gnd[0]);
                    c->vel_g[2] = dot(c->vel, c->gnd[2]);
                    c->slip_ratio_dc0 = 0;
                    for (int i = 0; i < 4; i++) c->w[i].skid = 0;
                    c->spin_rear_db8 = 0;
                }
                float dh = -0.05f - h;
                c->height_424 = -0.05f;
                c->pos[1] += dh;
                clamp_compressions(c, dh);
                if (!(c->flags_52d & 4) && c->ground_up_3a0 > 0.9f) c->wheels_off_418 = 0;
                c->landing_ad0 = closing;
                c->vel[1] = fbits(BOUNCE[c->body_surface_2c & 15]) * 0.4f * closing + rise;
                clamp_angular(c->ang, ang_limit(c));
            }
        } else if (h < 0.005f) soft_contact(c, h, rise, vy);
    } else {
        int s = c->body_surface_2c & 15;
        float k = (c->ground_up_3a0 > 0.707f && !(c->flags_52c & 0x80)) ? 0.1f : fbits(TILT_FRICTION[s]);
        body_point_contact(c, c->alt_normal, c->alt_base, k);
        if (c->ground_up_3a0 < 0) c->start_db0 = 0;
        if (c->ground_up_3a0 < 0.707f && vy < -2.0f) {
            c->vel[1] = c->vel[1] - fbits(BOUNCE[s]) * vy;
            c->vel[0] *= 0.95f; c->vel[2] *= 0.95f;
            vscale(c->ang, 0.95f);
        }
        if (g_odamage && c->ground_up_3a0 < -0.86f && c->damage[8] < 40.0f && c->field_b50 == 0) {   /* 0x49c095 */
            snd_push(c, 4, 3, 40.0f);
            c->damage[8] = 40.0f;
        }
    }
    if (c->vel[0] != 0 || c->vel[1] != 0 || c->vel[2] != 0) { vcopy(c->vel_dir, c->vel); normalize(c->vel_dir); }
    else vcopy(c->vel_dir, c->ax[2]);
    return wg;
}

/* ------------------------------------------------------------------------------------- track locate -- */
static void track_locate(OCar *c, const OWorld *wo) {   /* Car_TrackLocate 0x49af70 (support part) */
    if (!c->active_7f || c->frozen_7d || !c->ground_on_7c) return;
    owner_locate(&c->body, wo, c->pos, 1);
    if (c->body.changed) {   /* 0x499520: alternate plane from the body polygon */
        float old[3]; vcopy(old, c->alt_base);
        float acc[3] = {0, 0, 0};
        if (!c->body.missing) {
            const OPoly *p = &wo->poly[c->body.poly];
            for (int i = 0; i < 4; i++) { const float *v = poly_vertex(p, i); acc[0] += v[0]; acc[1] += v[1]; acc[2] += v[2]; }
            vscale(acc, 0.25f);
        }
        if (acc[0] == 0 && acc[1] == 0 && acc[2] == 0) vcopy(c->alt_base, old);
        else {
            vcopy(c->alt_base, acc);
            if (c->body.poly >= 0) vcopy(c->alt_normal, wo->poly[c->body.poly].normal);
        }
    }
    uint16_t flags = c->body.flags;
    c->body_surface_2c = flags;
    c->surface_464 = flags & 15;
}

/* --------------------------------------------------------------------------------------- collisions -- */
/* Car_ApplyImpact (0x493f10 family): zone damage, spin, the hard-hit kick */
static void apply_zone_damage(OCar *c, float strength, int zone) {
    float v = strength * 0.5f, d = v > 100.0f ? 100.0f : v;
    float *dm = c->damage;
    /* 0x4945bb: an even zone (lights, roof) passing 30 queues kind 4 (slot 0x20, breaking glass) at volume d */
    if (!(zone & 1) && zone <= 8 && d > 30.0f && dm[zone] < 30.0f) snd_push(c, 4, 3, d);
    if (dm[zone] > d) d = dm[zone];
    dm[zone] = d;
#define SPREAD(t, x, y) do { float mean_ = ((x) + (y)) * 0.5f; if (dm[t] <= mean_) dm[t] = mean_; } while (0)
    switch (zone) {
        case 0: SPREAD(1, dm[2], dm[0]); SPREAD(7, dm[6], dm[0]); break;
        case 1: SPREAD(0, dm[7], dm[1]); SPREAD(2, dm[3], dm[1]); break;
        case 6: SPREAD(5, dm[4], dm[6]); SPREAD(7, dm[0], dm[6]); break;
        case 7: SPREAD(0, dm[1], dm[7]); SPREAD(6, dm[5], dm[7]); break;
        case 2: case 3: case 4: case 5: SPREAD(zone + 1, d, dm[zone + 2]); SPREAD(zone - 1, dm[zone - 2], dm[zone]); break;
        default: break;
    }
#undef SPREAD
}
static void random_spin(OCar *c) {
    const float unit = 1.0f / 65536.0f;
    float k = (c->flags_52c & 0x80) || c->res_518 ? 4.0f : 1.0f;   /* objects: x20/10/20 */
    float x = (float)rnd_word() * 5.0f * k * unit - 2.5f * k;
    float y = (float)rnd_word() * 2.0f * k * unit - 1.0f * k;
    float z = (float)rnd_word() * 5.0f * k * unit - 2.5f * k;
    c->ang[0] = x; c->ang[1] = y; c->ang[2] = z;
}
static void apply_impact(OCar *c, float strength, int zone, int mode) {
    if (g_odamage && c->field_b50 == 0) apply_zone_damage(c, strength, zone);
    if (mode == 0) return;
    float factor = 1.0f, spin;
    if (c->res_518) strength = strength + strength;
    if (strength > 80.0f) {
        if (!c->res_518 && strength > 120.0f) c->start_db0 = 0;
        float hit = strength * 0.125f;
        c->wheels_off_418 = 1;
        if (c->height_424 < 0.1f) c->pos[1] += 0.1f;
        float v = hit * 0.03125f;
        spin = 2.0f <= v ? 2.0f : v;
        factor = c->res_518 ? 3.0f : 1.2f;
        c->vel[1] = hit * 0.33333334f + c->vel[1];
        if (mode == 2 && fabs87(c->ang[0]) < 0.5f && fabs87(c->ang[2]) < 0.5f) random_spin(c);
    } else {
        float v = strength * 0.03125f, lim = fbits(0x3ea8f5c3);
        spin = lim <= v ? lim : v;
    }
    float local[3] = {dot(c->ang, c->ax[0]), dot(c->ang, c->ax[1]), 0};
    float lz = dot(c->ang, c->ax[2]);
    float q = factor * spin * 0.5f;
    local[0] = zone <= 2 ? local[0] - q : local[0] + q;
    if (zone >= 2 && zone <= 4) { local[1] += q; local[2] = q + lz; }
    else { local[1] -= q; local[2] = lz - q; }
    vcopy(c->ang_g, local);
    if (!c->other_434) {
        float angle = local[2] * TWO_PI;
        float lift[2] = {-(sinf(angle) * c->half[0]), -(cosf(angle) * c->half[1])};
        c->pos[1] = (lift[0] * c->ax[0][1] + lift[1] * c->ax[1][1]) * 0.03125f + c->pos[1];
    }
    for (int k = 0; k < 3; k++) c->ang[k] = local[0] * c->ax[0][k] + local[1] * c->ax[1][k] + local[2] * c->ax[2][k];
    if (mode != 2) clamp_angular(c->ang, ang_limit(c));
}
static void impact_by_direction(OCar *c, const float *dir, int mode) {
    float r = dot(dir, c->ax[0]), u = dot(dir, c->ax[1]), f = dot(dir, c->ax[2]);
    float strength = c->impact_430;
    if (strength <= 10.0f) return;
    if (u < -0.5f && !(c->flags_52c & 0x80)) apply_impact(c, strength, 8, mode);
    const float t = 0.1f;
    int zone;
    if (fabs87(r) < t && f < -t) zone = 1;
    else if (fabs87(r) < t && f > t) zone = 5;
    else if (fabs87(f) < t && r > t) zone = 7;
    else if (fabs87(f) < t && r < -t) zone = 3;
    else if (f < -t && r > t) zone = 0;
    else if (f < -t && r < -t) zone = 2;
    else if (f > t && r > t) zone = 6;
    else if (f > t && r < -t) zone = 4;
    else return;
    apply_impact(c, strength, zone, mode);
}

/* Car_CollideTrackEdges 0x495020: the first body box point that leaves the support surface across a barrier
   edge, then the prepared-contact response 0x494000 (angular flag 1) */
static void barrier_pass(OCar *c, OWorld *wo) {
    OOwner own = c->body;
    owner_select(&own, wo, c->pos, 1, NULL, NULL, NULL);
    /* body_candidates: 4 lower corners at full length, 4 upper at half length */
    float w[3], h[3], l[3], cand[8][3];
    for (int k = 0; k < 3; k++) { w[k] = c->ax[0][k] * c->half[0]; h[k] = c->ax[1][k] * c->half[1]; l[k] = c->ax[2][k] * c->half[2]; }
    for (int k = 0; k < 3; k++) {
        float lo = c->pos[k] - h[k], hi = c->pos[k] + h[k], hl = l[k] * 0.5f;
        cand[0][k] = lo + l[k] - w[k]; cand[1][k] = lo + l[k] + w[k];
        cand[2][k] = lo - l[k] - w[k]; cand[3][k] = lo - l[k] + w[k];
        cand[4][k] = hi + hl - w[k];   cand[5][k] = hi + hl + w[k];
        cand[6][k] = hi - hl - w[k];   cand[7][k] = hi - hl + w[k];
    }
    float ref = c->pos[1];
    for (int ci = 0; ci < 8; ci++) {
        const float *pt = cand[ci];
        float hgt;
        if (owner_select(&own, wo, pt, 1, &hgt, NULL, NULL) && (own.flags & 15) && fabs87(hgt - ref) <= 4.0f) continue;
        float from[3]; vcopy(from, c->pos);
        if (!(owner_select(&own, wo, from, 1, &hgt, NULL, NULL) && (own.flags & 15) && fabs87(hgt - ref) <= 4.0f)) {
            for (int k = 0; k < 3; k++) from[k] = c->pos[k] - c->vel[k] * 0.03125f;
            owner_select(&own, wo, from, 1, NULL, NULL, NULL);
        }
        if (own.poly < 0) continue;
        const OEdge *e = edge_query(wo, from, pt);
        if (!e) continue;
        float dx = e->b[0] - e->a[0], dz = e->b[2] - e->a[2];
        float n[3] = {-dz, 0, dx};
        float len = sqrtf(n[0] * n[0] + n[2] * n[2]);
        if (len != 0) { n[0] /= len; n[2] /= len; }
        float t = ((pt[0] - e->a[0]) * dx + (pt[2] - e->a[2]) * dz) / (dx * dx + dz * dz);
        float proj[3] = {e->a[0] + dx * t, 0, e->a[2] + dz * t};
        float disp[3] = {(proj[0] - pt[0]) * 1.01f, 0, (proj[2] - pt[2]) * 1.01f};
        /* respond_scene_contact: positional correction only where the corrected point has support */
        float q[3] = {pt[0] + disp[0], pt[1] + disp[1], pt[2] + disp[2]};
        OOwner lo2 = own;
        owner_locate(&lo2, wo, q, 0);
        float corr[3] = {0, 0, 0};
        if (lo2.poly >= 0) for (int k = 0; k < 3; k++) corr[k] = disp[k] * 1.05f;
        /* respond_prepared_contact */
        float strength = -dot(c->vel, n);
        if (strength <= 0) return;
        float reported = c->speed_35c * 0.125f > strength ? c->speed_35c * 0.083333336f : strength;
        {   /* 0x4940d5: the edge's kind word (0x10..0x60, else 0x60) -> scrape 0x15.. when sliding along, else hit 8.. */
            unsigned k = e->word;
            if (k < 0x10 || k > 0x60) k = 0x60;
            int idx = (k & 15) ? 6 : (int)(k - 0x10) >> 4;
            int slide = c->speed_35c * 0.125f > strength;
            c->code_438 = 0x40000u | (idx == 6 ? 0x1fu : (unsigned)((slide ? 0x15 : 8) + idx));
        }
        float impulse = strength * 1.1f;
        for (int k = 0; k < 3; k++) { c->vel[k] += n[k] * impulse; c->pos[k] += corr[k]; }
        for (int i = 0; i < 4; i++) { c->w[i].point[0] += corr[0]; c->w[i].point[2] += corr[2]; }
        /* yaw kick */
        if (!(strength >= 15.0f && c->vel_g[2] >= 20.0f)) {
            float a = dot(n, c->gnd[2]), b = dot(n, c->gnd[0]);
            float v = fminf(fabs87(a), fabs87(b)) * 0.25f;
            if (a < 0) { if (b < 0) v = -v; }
            else { if (b > 0) v = -v; v *= 0.5f; }
            c->ang[1] = v;
        }
        vscale(c->vel, fbits(0x3f7f7cee));
        for (int k = 0; k < 3; k++) c->vel_g[k] = dot(c->vel, c->ax[k]);
        c->speed_35c = ground_speed(c->vel);
        float mag = fabs87(reported * 3.0f);
        c->edge_contacts++;
        if (20.0f < mag) {
            c->impact_430 = mag;
            if (mag > c->impact_max) c->impact_max = mag;
            impact_by_direction(c, n, 1);
        }
        return;
    }
}

/* ---- track objects (prsche-disasm original_track_objects.rs / original_track_pass.rs) ---- */
/* 0x493f10 yaw kick + 0x493e40 damping, as barrier_pass */
static void obj_kick_damp(OCar *c, float strength, const float *n) {
    c->other_434 = 0;
    if (!(strength >= 15.0f && c->vel_g[2] >= 20.0f)) {
        float a = dot(n, c->gnd[2]), b = dot(n, c->gnd[0]);
        float v = fminf(fabs87(a), fabs87(b)) * 0.25f;
        if (a < 0) { if (b < 0) v = -v; }
        else { if (b > 0) v = -v; v *= 0.5f; }
        c->ang[1] = v;
    }
    vscale(c->vel, fbits(0x3f7f7cee));
    for (int k = 0; k < 3; k++) c->vel_g[k] = dot(c->vel, c->ax[k]);
    c->speed_35c = ground_speed(c->vel);
}
/* 0x498380: push out by n.((a - b).n), push x32 into the velocity, speed cap, kick, damping, Car_ApplyImpact 1 */
int g_oobj_hits;   /* solid object contacts (log) */
static void block_response(OCar *c, const float *n, const float *a, const float *b) {
    g_oobj_hits++;
    float g = n[0] * (a[0] - b[0]) + n[1] * (a[1] - b[1]) + n[2] * (a[2] - b[2]);
    float push[3] = {n[0] * g, n[1] * g, n[2] * g};
    for (int k = 0; k < 3; k++) c->pos[k] += push[k];
    for (int i = 0; i < 4; i++) { c->w[i].point[0] += push[0]; c->w[i].point[2] += push[2]; }
    float along = dot(c->vel, n), strength = -along;
    c->impact_430 = fabs87(along * 3.0f);
    for (int k = 0; k < 3; k++) c->vel[k] += push[k] * 32.0f;
    float ax = fabs87(c->vel[0]), az = fabs87(c->vel[2]);
    float est = ax <= az ? az + ax * 0.25f : ax + az * 0.25f;
    if (est > 0) {
        float cap = c->speed_35c / est;
        if (cap < 1.0f) { vscale(c->vel, cap); c->impact_430 *= cap; }
    }
    obj_kick_damp(c, strength, n);
    if (c->impact_430 > c->impact_max) c->impact_max = c->impact_430;
    if (c->impact_430 > 10.0f) {
        float r = dot(n, c->ax[0]), f = dot(n, c->ax[2]);
        const float t = 0.95f;
        int zone = f < -t ? 1 : f > t ? 5 : r < -t ? 3 : r > t ? 7 : f >= 0 ? (r >= 0 ? 4 : 6) : (r >= 0 ? 2 : 0);
        apply_impact(c, c->impact_430, zone, 1);
    }
}
static void cylinder_response(OCar *c, const OObj *o) {   /* Car_CollideCylinder 0x498aa0 */
    float cc[3] = {(o->bmin[0] + o->bmax[0]) * 0.5f, 0, (o->bmin[2] + o->bmax[2]) * 0.5f};
    float pos[3] = {c->pos[0], 0, c->pos[2]};
    float v[3] = {pos[0] - cc[0], 0, pos[2] - cc[2]};
    float dist = sqrtf(v[0] * v[0] + v[2] * v[2]);
    if (dist <= 0.01f) return;
    float n[3] = {v[0] / dist, 0, v[2] / dist};
    float rr = fabs87(dot(n, c->ax[0])), rf = fabs87(dot(n, c->ax[2]));
    float sa = rr <= 0.1f ? 10.0f : c->half[0] / rr;
    float sf = rf <= 0.1f ? 10.0f : c->half[2] / rf;
    float s = sa <= sf ? sa : sf, r = o->radius;
    if (dist >= s + r) return;
    if (c->speed_35c > 5.0f) {
        float sp = sqrtf(dot(c->vel, c->vel));
        if (sp > 0 && dot(n, c->vel) / sp > 0.5f && dist < 0.75f) vscale(n, -1.0f);
    }
    float surf[3] = {cc[0] + n[0] * r, 0, cc[2] + n[2] * r};
    float body[3] = {pos[0] - n[0] * s, 0, pos[2] - n[2] * s};
    block_response(c, n, surf, body);
}
/* 0x489cc0: xz crossing of segments p (the point on p) and q */
static int xz_cross(const float *p0, const float *p1, const float *q0, const float *q1, float *out) {
    float qx = p1[0] - p0[0], qz = p1[2] - p0[2], ex = q1[0] - q0[0], ez = q1[2] - q0[2];
    float det = qx * ez - ex * qz;
    if (det == 0) return 0;
    float az = p0[2] - q0[2], ax = p0[0] - q0[0];
    float t = (az * ex - ax * ez) / det;
    if (!(t >= 0 && t <= 1)) return 0;
    float u = (az * qx - ax * qz) / det;
    if (!(u >= 0 && u <= 1)) return 0;
    for (int k = 0; k < 3; k++) out[k] = (p1[k] - p0[k]) * t + p0[k];
    return 1;
}
static int box_segment(const OObj *o, const float *s0, const float *s1, float *normal, float *point) {   /* 0x486d70 */
    int count = 0, have = 0;
    float f0[3] = {0, 0, 0}, f1[3] = {0, 0, 0};
    normal[0] = normal[1] = normal[2] = 0;
    for (int i = 0; i < 4; i++) {
        float e0[3] = {o->corner[i][0], 0, o->corner[i][1]}, e1[3] = {o->corner[(i + 1) & 3][0], 0, o->corner[(i + 1) & 3][1]};
        float x[3];
        if (!xz_cross(e0, e1, s0, s1, x)) continue;
        vcopy(point, x);
        count++;
        float dx = e1[0] - e0[0], dz = e1[2] - e0[2], l = sqrtf(dx * dx + dz * dz);
        if (l > 0) { dx /= l; dz /= l; }
        if (!have) { have = 1; vcopy(f0, e0); vcopy(f1, e1); normal[0] = -dz; normal[2] = dx; }
        else {
            float y[3];
            if (xz_cross(e0, e1, f0, f1, y)) vcopy(point, y);
            float sx = s1[0] - s0[0], sz = s1[2] - s0[2], sl = sqrtf(sx * sx + sz * sz);
            if (sl > 0) { sx /= sl; sz /= sl; }
            normal[0] = sz; normal[1] = 0; normal[2] = -sx;
        }
    }
    return count;
}
static void box_response(OCar *c, const OObj *o) {   /* Car_CollideBox 0x498690 */
    float fw[3], rt[3], dn[3], cr[4][3];
    for (int k = 0; k < 3; k++) { fw[k] = c->ax[2][k] * c->half[2]; rt[k] = c->ax[0][k] * c->half[0]; dn[k] = -c->ax[1][k] * c->half[1]; }
    for (int k = 0; k < 3; k++) {
        cr[0][k] = c->pos[k] + dn[k] + fw[k] - rt[k];
        cr[1][k] = c->pos[k] - dn[k] + fw[k] + rt[k];
        cr[2][k] = c->pos[k] - dn[k] - fw[k] - rt[k];
        cr[3][k] = c->pos[k] + dn[k] - fw[k] + rt[k];
    }
    static const uint8_t ed[4][2] = {{2, 0}, {0, 1}, {1, 3}, {3, 2}};   /* 0x5d0b6c */
    int chosen = 0;
    float best = 999.0f, cn[3] = {0, 0, 0}, cp[3] = {0, 0, 0}, normal[3], point[3] = {0, 0, 0};
    for (int e = 0; e < 4; e++) {
        float s0[3] = {cr[ed[e][0]][0], 0, cr[ed[e][0]][2]}, s1[3] = {cr[ed[e][1]][0], 0, cr[ed[e][1]][2]};
        int n = box_segment(o, s0, s1, normal, point);
        if (n > 1) { chosen = 1; vcopy(cn, normal); vcopy(cp, point); break; }
        if (n == 1) {
            float lim = c->speed_35c * 0.125f;
            if (lim < 0.1f) lim = 0.1f;
            float deepest = -99.0f;
            for (int i = 0; i < c->npoints; i++) {
                float d[3] = {c->world_points[i][0] - point[0], c->world_points[i][1] - point[1], c->world_points[i][2] - point[2]};
                float depth = -dot(d, normal);
                if (depth > -0.01f && depth > deepest) deepest = depth;
            }
            if (deepest < best && deepest > -0.01f && deepest < lim) { chosen = 1; best = deepest; vcopy(cn, normal); vcopy(cp, point); }
        }
    }
    if (chosen) { g_oobj_hits++; body_point_contact(c, cn, cp, 0.1f); }
}
int g_osmash, g_oobj_near;   /* boxes smashed so far, broad-phase candidates (log) */
extern int g_oobj_hits;
static void object_pass(OCar *c, OWorld *wo) {
    const float q = 5.0f;   /* QUERY_RADIUS */
    for (int i = 0; i < wo->nobj; i++) {
        OObj *o = &wo->obj[i];
        if (c->pos[0] + q < o->bmin[0] || c->pos[0] - q > o->bmax[0] || c->pos[2] + q < o->bmin[2] ||
            c->pos[2] - q > o->bmax[2]) continue;
        if (c->pos[1] + 4.0f < o->bmin[1] || c->pos[1] - 4.0f > o->bmax[1]) continue;   /* port: other levels */
        if (o->flags & 0x80) continue;                                                  /* smashed: gone */
        g_oobj_near++;
        /* Car_ObjectNearTest 0x498280 */
        float d[3] = {(o->bmin[0] + o->bmax[0]) * 0.5f - c->pos[0], 0, (o->bmin[2] + o->bmax[2]) * 0.5f - c->pos[2]};
        if (o->radius + c->half[0] < fabs87(dot(d, c->ax[0]))) continue;
        if (o->radius + c->half[2] < fabs87(dot(d, c->ax[2]))) continue;
        if (o->flags & 1) {   /* drive-through (bushes): above 2 m/s the contact is recorded at 15, code 0x6000f (0x498ed2) */
            if (c->speed_35c > 2.0f) { c->impact_430 = 15.0f; c->code_438 = 0x6000f; }
            continue;
        }
        if (o->flags & 2) {   /* smashes (0x487290 with pieces): the box goes, the contact is recorded at 15 */
            o->flags |= 0x80;
            g_osmash++;
            c->impact_430 = 15.0f;
            c->code_438 = 0x50000u | c->type_44c;   /* 0x498f21: the car's own +0x44c (0 for cars) */
            if (c->impact_max < 15.0f) c->impact_max = 15.0f;
            continue;
        }
        float before = c->impact_430;
        if (o->shape == 1) cylinder_response(c, o);
        else box_response(c, o);
        if (c->impact_430 != before) { c->code_438 = 0x50000u | o->id; c->other_434 = 0; }   /* 0x498a44 / 0x498db6 */
    }
}

/* ---- car pairs (CarPair_Collide 0x4980d0) ---- */
static int inside_box(const float *l, const float *e) {
    for (int i = 0; i < 3; i++) if (!(l[i] <= e[i] && -e[i] <= l[i])) return 0;
    return 1;
}
typedef struct { float b_in_a[3][3], a_in_b[3][3], a_off[3], b_off[3]; } PairFrame;
static void frame_init(PairFrame *f, const OCar *a, const OCar *b) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float d = dot(a->ax[i], b->ax[j]);
            f->b_in_a[i][j] = d * b->half[j];
            f->a_in_b[i][j] = d * a->half[i];
        }
}
static void frame_offset(PairFrame *f, const OCar *a, const OCar *b) {
    float d[3] = {b->pos[0] - a->pos[0], b->pos[1] - a->pos[1], b->pos[2] - a->pos[2]};
    for (int i = 0; i < 3; i++) { f->a_off[i] = dot(a->ax[i], d); f->b_off[i] = dot(b->ax[i], d); }
}
static void b_in_a(const PairFrame *f, const float *p, float *o) {
    for (int i = 0; i < 3; i++) o[i] = f->b_in_a[i][0] * p[0] + f->b_in_a[i][1] * p[1] + f->b_in_a[i][2] * p[2] + f->a_off[i];
}
static void a_in_b(const PairFrame *f, const float *p, float *o) {
    for (int j = 0; j < 3; j++) o[j] = f->a_in_b[0][j] * p[0] + f->a_in_b[1][j] * p[1] + f->a_in_b[2][j] * p[2] - f->b_off[j];
}
static void world_point(const OCar *o, const float *p, float *out) {
    for (int k = 0; k < 3; k++)
        out[k] = o->half[0] * o->ax[0][k] * p[0] + o->half[1] * o->ax[1][k] * p[1] + o->half[2] * o->ax[2][k] * p[2] + o->pos[k];
}
static void face_axis(const OCar *o, const float *p, float *out) {
    for (int k = 0; k < 3; k++) out[k] = p[0] * o->ax[0][k] + p[1] * o->ax[1][k] + p[2] * o->ax[2][k];
}
static const float FACES[6][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
static const float CORNERS[8][3] = {{1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {1, -1, -1},
                                    {-1, 1, 1}, {-1, 1, -1}, {-1, -1, 1}, {-1, -1, -1}};
static void corner_normal(const OCar *a, const OCar *b, const OCar *owner, const OCar *other, const float *local,
                          int corner_of_a, float *out) {
    float dx = fabs87(b->vel[0] - a->vel[0]), dy = fabs87(b->vel[1] - a->vel[1]), dz = fabs87(b->vel[2] - a->vel[2]);
    float mx = dx;
    if (dy > mx) mx = dy;
    if (dz > mx) mx = dz;
    if (mx > 15.0f) {
        float sg[3][3];
        for (int n = 0; n < 3; n++) {
            int flip = corner_of_a ? local[n] < 0 : local[n] > 0;
            for (int k = 0; k < 3; k++) sg[n][k] = flip ? -other->ax[n][k] : other->ax[n][k];
        }
        float d0 = fabs87(dot(sg[0], owner->vel)), d1 = fabs87(dot(sg[1], owner->vel)), d2 = fabs87(dot(sg[2], owner->vel));
        int n = (d1 < d0 && d2 < d0) ? 0 : (d2 < d1 ? 1 : 2);
        vcopy(out, sg[n]);
        return;
    }
    float depth[3];
    for (int n = 0; n < 3; n++) depth[n] = local[n] < 0 ? local[n] + other->half[n] : other->half[n] - local[n];
    int n = (depth[0] < depth[1] && depth[0] < depth[2]) ? 0 : (depth[1] < depth[2] ? 1 : 2);
    int keep = corner_of_a ? local[n] >= 0 : local[n] <= 0;
    for (int k = 0; k < 3; k++) out[k] = keep ? other->ax[n][k] : -other->ax[n][k];
}
static int find_contact(const PairFrame *f, const OCar *a, const OCar *b, float *pt, float *n) {
    float l[3];
    for (int i = 0; i < 6; i++) {
        b_in_a(f, FACES[i], l);
        if (inside_box(l, a->half)) { world_point(b, FACES[i], pt); face_axis(b, FACES[i], n); return 1; }
    }
    for (int i = 0; i < 6; i++) {
        a_in_b(f, FACES[i], l);
        if (inside_box(l, b->half)) { world_point(a, FACES[i], pt); face_axis(a, FACES[i], n); vscale(n, -1); return 1; }
    }
    for (int i = 0; i < 8; i++) {
        b_in_a(f, CORNERS[i], l);
        if (inside_box(l, a->half)) { world_point(b, CORNERS[i], pt); corner_normal(a, b, b, a, l, 0, n); return 1; }
    }
    for (int i = 0; i < 8; i++) {
        a_in_b(f, CORNERS[i], l);
        if (inside_box(l, b->half)) { world_point(a, CORNERS[i], pt); corner_normal(a, b, a, b, l, 1, n); return 1; }
    }
    return 0;
}
static int separate_overlap(OCar *a, OCar *b, float *pt, float *n) {
    PairFrame f;
    frame_init(&f, a, b);
    int last = 0, have_steps = 0;
    float sa[3], sb[3];
    for (int it = 0; it < 32; it++) {
        frame_offset(&f, a, b);
        float p2[3], n2[3];
        if (!find_contact(&f, a, b, p2, n2)) return last;
        last = 1; vcopy(pt, p2); vcopy(n, n2);
        if (!have_steps) {
            have_steps = 1;
            const float STEP = 0.03125f;
            float d[3] = {b->pos[0] - a->pos[0], b->pos[1] - a->pos[1], b->pos[2] - a->pos[2]};
            float vr[3] = {a->vel[0] - b->vel[0], a->vel[1] - b->vel[1], a->vel[2] - b->vel[2]};
            float vr_xz = vr[2] * vr[2] + vr[0] * vr[0];
            int rewind = 0;
            if (vr_xz > 3600.0f) {
                float dn[3], vn[3]; vcopy(dn, d); vcopy(vn, vr);
                normalize(dn); normalize(vn);
                rewind = (d[0] * d[0] + d[2] * d[2]) < 0.05f || dot(vn, dn) > 0.85f;
            }
            if (rewind) {
                float half = sqrtf(dot(vr, vr)) * 0.5f, k = half == 0 ? 1.0f : 0.5f / half;
                for (int i = 0; i < 3; i++) { sa[i] = a->vel[i] * -k * STEP; sb[i] = b->vel[i] * -k * STEP; }
            } else {
                if (dot(d, d) < 1e-8f) vcopy(d, a->ax[0]);   /* port: coincident centres (normalize would give NaN) */
                normalize(d);
                float tot = b->mass + a->mass, share_a = a->mass / tot, share_b = b->mass / tot;
                for (int i = 0; i < 3; i++) { sa[i] = d[i] * share_b * -STEP; sb[i] = d[i] * share_a * STEP; }
            }
        }
        for (int i = 0; i < 3; i++) { a->pos[i] += sa[i]; b->pos[i] += sb[i]; }
    }
    return last;
}
/* 0x496af3..0x496c3e; mass_cap: A's mass for both cars in the flag-0x80 cap (a quirk of the original, 0x496bcc) */
static float impact_strength(const OCar *c, float momentum, float cap, float mass_cap, float other_mass) {
    float v = fabs87(momentum * c->inv_mass);
    float lim;
    if ((c->flags_52c & 0x80) && c->mass < 3.0f) lim = (4.0f - mass_cap) * cap;
    else if (other_mass <= fbits(0x3f266666)) return 9.0f;
    else lim = cap;
    return lim > v ? v : lim;
}
static float spin_factor(const OCar *c) {   /* 0x496ddb..0x496e2d */
    if ((c->flags_52c & 0x80) && c->mass < 0.75f) return 1.5f / c->mass;
    return c->impact_430 > 80.0f ? 3.0f : 1.5f;
}
int g_osmack_hits;
static int apply_impulse(OCar *a, OCar *b, const float *pt, const float *n) {
    float ra[3] = {pt[0] - a->pos[0], pt[1] - a->pos[1], pt[2] - a->pos[2]};
    float rb[3] = {pt[0] - b->pos[0], pt[1] - b->pos[1], pt[2] - b->pos[2]};
    float ca[3], cb[3];
    cross(ca, ra, n); cross(cb, rb, n);
    float rel = dot(b->vel, n) - dot(a->vel, n);
    rel = rel - dot(a->ang, ca);
    rel = dot(b->ang, cb) + rel;
    float term_a = dot(ca, ca) * a->inv_inertia * 0.5f;
    float half_k = ((dot(cb, cb) * b->inv_inertia * 0.5f + term_a) + b->inv_mass * 0.5f) + a->inv_mass * 0.5f;
    float twice_j = rel / half_k;
    OCar *pc[2] = {a, b};
    for (int q = 0; q < 2; q++)   /* an object car's first hit always pushes it (+0x7c) */
        if ((pc[q]->flags_52c & 0x80) && !pc[q]->ground_on_7c) { twice_j = fabs87(twice_j); pc[q]->ground_on_7c = 1; g_osmack_hits++; }
    if (twice_j < 0) return 0;
    float j = twice_j * 0.5f, imp[3] = {n[0] * j, n[1] * j, n[2] * j};
    float momentum = (b->mass + a->mass) * (dot(a->vel, n) - dot(b->vel, n));
    float dv[3] = {a->vel[0] - b->vel[0], a->vel[1] - b->vel[1], a->vel[2] - b->vel[2]};
    float cap = sqrtf(dot(dv, dv)) * 4.0f;
    a->impact_430 = impact_strength(a, momentum, cap, a->mass, b->mass);
    b->impact_430 = impact_strength(b, momentum, cap, a->mass, a->mass);
    float la = a->impact_430 < 80.0f ? a->inv_mass : a->inv_mass * 1.25f;
    float lb = b->impact_430 < 80.0f ? b->inv_mass : b->inv_mass * 1.25f;
    for (int k = 0; k < 3; k++) a->vel[k] += imp[k] * la;
    a->other_434 = 1;
    a->code_438 = (b->flags_52c & 0x80) ? 0x50000u | b->type_44c : 0x50003u;   /* 0x496ca0 */
    b->code_438 = (a->flags_52c & 0x80) ? 0x50000u | a->type_44c : 0x50003u;
    float dir[3] = {a->pos[0] - b->pos[0], a->pos[1] - b->pos[1], a->pos[2] - b->pos[2]};
    if ((n[0] == 0 && n[1] == 0 && n[2] == 0) || dot(dir, dir) < 1e-8f) { dir[0] = 0; dir[1] = 1; dir[2] = 0; }   /* port: + coincident */
    else normalize(dir);
    for (int k = 0; k < 3; k++) b->vel[k] -= imp[k] * lb;
    b->other_434 = 1;
    float ka = spin_factor(a) * a->inv_inertia;
    float kb = -(spin_factor(b) * b->inv_inertia);
    float t[3];
    cross(t, ra, imp);
    for (int k = 0; k < 3; k++) a->ang[k] += t[k] * ka;
    cross(t, rb, imp);
    for (int k = 0; k < 3; k++) b->ang[k] += t[k] * kb;
    a->wheels_off_418++; b->wheels_off_418++;
    if (a->impact_430 > a->impact_max) a->impact_max = a->impact_430;
    if (b->impact_430 > b->impact_max) b->impact_max = b->impact_430;
    impact_by_direction(a, dir, 2);
    float nd[3] = {-dir[0], -dir[1], -dir[2]};
    impact_by_direction(b, nd, 2);
    return 1;
}
static void pair_collide(OCar *a, OCar *b, OWorld *wo) {
    float pt[3], n[3];
    if (!separate_overlap(a, b, pt, n)) return;
    apply_impulse(a, b, pt, n);
    if (!(a->flags_52c & 0x80)) barrier_pass(a, wo);
    if (!(b->flags_52c & 0x80)) barrier_pass(b, wo);
    int retries = 4;
    while (separate_overlap(a, b, pt, n)) {
        if (retries == 0) break;
        retries--;
        if (!apply_impulse(a, b, pt, n)) return;
        if (!(a->flags_52c & 0x80)) barrier_pass(a, wo);
        if (!(b->flags_52c & 0x80)) barrier_pass(b, wo);
    }
}
/* Car_ContactEffectsTick 0x40f891 (32 Hz): an impact above 1.5 becomes a sound event: class = code >> 16 (bit 28
   cleared) -> kind 0x5cc518, sound code: barriers (class 4) and others the code's low byte, ground classes <= 3 the
   surface patch 0x5cc4d8, objects (class 5) the low byte when another car was hit, else 0x5cc534[low byte] (track
   objects: their animdefs radius); volume = impact / 8 (objects x 8). Then the contact is cleared. Not ported: the
   sparks of barrier hits (0x43f4c0), the reset-watch arming. */
static void contact_sound_tick(OCar *c) {
    static const uint8_t kind_tab[7] = {3, 0, 0, 3, 3, 3, 3};
    static const uint8_t surf_patch[16] = {10, 5, 7, 12, 13, 12, 6, 9, 11, 10, 5, 8, 7, 7, 7, 10};
    static const uint8_t obj_patch[6] = {19, 18, 17, 20, 16, 14};
    if (c->impact_430 > 1.5f && c->code_438) {
        uint32_t code = c->code_438 & 0xefff0000u, low = c->code_438 & 0xff;
        int cls = (int)(code >> 16);
        float vol = c->impact_430 * 0.125f;
        int patch;
        if (cls == 4) patch = (int)low;
        else if (cls <= 3) patch = surf_patch[low & 15];
        else if (cls == 5) { vol *= 8.0f; patch = c->other_434 ? (int)low : (low < 6 ? obj_patch[low] : 0x13); }
        else patch = (int)low;
        if (c->nsnd < 4) {
            c->snd_kind[c->nsnd] = cls < 7 ? kind_tab[cls] : 3;
            c->snd_patch[c->nsnd] = (uint8_t)patch;
            c->snd_vol[c->nsnd] = vol;
            c->nsnd++;
        }
    }
    if (c->impact_430 > 1.5f || c->code_438) { c->impact_430 = 0; c->other_434 = 0; c->code_438 = 0; }
}

static int pick3(int base, int mem) {   /* 0x4a9380: rand() % 3, not the same as last time for this memory */
    static uint8_t last[40];
    static uint32_t r = 12345;
    r = r * 1103515245u + 12345u;
    int k = (int)((r >> 16) % 3);
    if (k == last[mem]) { k++; if (k == 3) k = 0; }
    last[mem] = (uint8_t)k;
    return base + k;
}
int orig_contact_slot(int kind, int p) {   /* 0x4a8e60 for the sound events (kinds 0, 3, 4, 0x1e) */
    if (kind == 0x1e) return 0x13;
    if (kind == 4) return 0x20;
    if (kind == 0) {
        switch (p) {
        case 5: case 8: case 9: return pick3(0x40, 0);
        case 0xa: return pick3(0x43, 8);
        case 0xb: return pick3(0x50, 9);
        case 7: return pick3(0x46, 3);
        case 0xc: return pick3(0x4c, 10);
        case 0x12: return pick3(0x73, 5);
        case 0x11: return pick3(0x76, 13);
        case 0x14: return pick3(0x79, 15);
        case 0x10: return pick3(0x56, 14);
        case 3: return pick3(0x30, 1);
        case 0: return pick3(0x40, 2);
        default: return -1;
        }
    }
    if (kind != 3) return -1;
    switch (p) {
    case 0xd: case 5: case 7: return pick3(0x3c, 12);
    case 0xa: case 0xb: return pick3(0x36, 8);
    case 0xc: return pick3(0x39, 30);
    case 9: return pick3(0x33, 11);
    case 8: return pick3(0x30, 1);
    case 0x13: return pick3(0x70, 5);
    case 0x12: return pick3(0x73, 5);
    case 0x11: return pick3(0x76, 13);
    case 0x14: return pick3(0x79, 15);
    case 0x10: return pick3(0x56, 14);
    case 0xe: return pick3(0x53, 7);
    case 0xf: return pick3(0x7c, 6);
    case 0x15: return pick3(0x60, 16);
    case 0x16: return pick3(0x63, 16);
    case 0x17: case 0x18: return pick3(0x66, 20);
    case 0x19: return pick3(0x69, 21);
    case 0x1a: return pick3(0x6c, 22);
    case 3: return pick3(0x30, 1);
    case 0: return pick3(0x40, 2);
    default: return -1;
    }
}
int orig_contact_level(int p, float vol) {   /* 0x4a942a: voice volume of a one-shot */
    int v;
    if (p >= 0x15 && p <= 0x1a) { v = (int)(vol * 127.0f * 0.6f); return v < 2 ? 2 : v > 127 ? 127 : v; }
    v = (int)(vol * 6.3f);
    return (v < 2 ? 2 : v > 63 ? 63 : v) + 0x40;
}

static void collide_pass(OCar **cars, int n, OWorld *wo) {   /* Car_CollideTick 0x498ff0 */
    for (int i = 0; i < n; i++) {
        OCar *a = cars[i];
        a->other_434 = 0;
        if (!(a->flags_52c & 0x80)) {
            barrier_pass(a, wo);
            if (wo->nobj) object_pass(a, wo);
        }
        for (int j = 0; j < i; j++) {
            OCar *b = cars[j];
            float r = a->radius + b->radius;
            if (fabs87(a->pos[0] - b->pos[0]) >= r || fabs87(a->pos[1] - b->pos[1]) >= r ||
                fabs87(a->pos[2] - b->pos[2]) >= r) continue;
            vscale(a->ang, TWO_PI); vscale(b->ang, TWO_PI);
            pair_collide(a, b, wo);
            vscale(a->ang, 1.0f / TWO_PI); vscale(b->ang, 1.0f / TWO_PI);
            clamp_angular(a->ang, ang_limit(a));
            clamp_angular(b->ang, ang_limit(b));
        }
    }
}

/* ------------------------------------------------------------------------------- smackable objects -- */
static const OSpecs s_no_specs;
static void smack_init(OSmack *o) {   /* 0x4a1280 + 0x49b510 + 0x4a1510: at rest on its record, asleep, not hit */
    OCar *c = &o->car;
    memset(c, 0, sizeof(*c));
    c->type_44c = o->type;
    c->s = &s_no_specs;
    vcopy(c->pos, o->pos0);
    memcpy(c->ax, o->ax0, sizeof(c->ax));
    vcopy(c->half, o->half0);
    c->mass = o->mass0; c->inv_mass = 1.0f / o->mass0;
    c->inertia = o->mass0 * 6.0f; c->inv_inertia = 1.0f / c->inertia;
    c->radius = sqrtf(dot(c->half, c->half));
    c->flags_52c = 0x80;
    c->active_7f = 1;
    c->frozen_7d = 1;
    c->ground_on_7c = 0;
    c->reortho_80 = 0x20;
    c->ground_up_3a0 = 1.0f;
    c->body.poly = -1;
    for (int i = 0; i < 4; i++) c->owner[i].poly = -1;
    c->npoints = 8;
    for (int i = 0; i < 8; i++) {
        c->body_points[i][0] = (i & 1) ? c->half[0] : -c->half[0];
        c->body_points[i][1] = (i & 2) ? c->half[1] : -c->half[1];
        c->body_points[i][2] = (i & 4) ? c->half[2] : -c->half[2];
    }
    update_world_points(c);
    o->own.poly = -1;
    /* support plane fallback: flat at the bottom of the box (signs mostly stand beside the support surface) */
    o->have_plane = 1;
    o->plane_n[0] = 0; o->plane_n[1] = 1; o->plane_n[2] = 0;
    float low = 1e30f;
    for (int i = 0; i < 8; i++) if (c->world_points[i][1] < low) low = c->world_points[i][1];
    o->plane_b[0] = c->pos[0]; o->plane_b[1] = low; o->plane_b[2] = c->pos[2];
    o->plane_surface = 0;
    o->ground_prev = low;
    o->version++;
}
int oworld_add_smack(OWorld *w, const float pos[3], const float ax[3][3], const float half[3], float mass, uint32_t tag,
                     uint16_t type) {
    OSmack *n = realloc(w->smk, sizeof(OSmack) * (size_t)(w->nsmk + 1));
    if (!n) return -1;
    w->smk = n;
    OSmack *o = &w->smk[w->nsmk];
    memset(o, 0, sizeof(*o));
    vcopy(o->pos0, pos);
    memcpy(o->ax0, ax, sizeof(o->ax0));
    vcopy(o->half0, half);
    o->mass0 = mass > 1e-4f ? mass : 1e-4f;
    o->tag = tag;
    o->type = type;
    smack_init(o);
    w->bytes += (int)sizeof(OSmack);
    return w->nsmk++;
}
/* a kBox object at run time (Factory Driver ENDW walls): bounds of the oriented box, footprint = its bottom face's
   corners in xz, broad radius as the converter (collision_data.track_objects) */
int oworld_add_box(OWorld *w, const float pos[3], const float ax[3][3], const float half[3], uint32_t tag) {
    OObj *n = realloc(w->obj, sizeof(OObj) * (size_t)(w->nobj + 1));
    if (!n) return -1;
    w->obj = n;
    OObj *o = &w->obj[w->nobj];
    memset(o, 0, sizeof(*o));
    o->shape = 2;
    o->tag = tag;
    for (int k = 0; k < 3; k++) { o->bmin[k] = 1e30f; o->bmax[k] = -1e30f; }
    static const int sg[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (int c = 0; c < 8; c++) {
        float p[3];
        for (int k = 0; k < 3; k++)
            p[k] = pos[k] + ((c & 1) ? half[0] : -half[0]) * ax[0][k] + ((c & 2) ? half[1] : -half[1]) * ax[1][k] +
                   ((c & 4) ? half[2] : -half[2]) * ax[2][k];
        for (int k = 0; k < 3; k++) { if (p[k] < o->bmin[k]) o->bmin[k] = p[k]; if (p[k] > o->bmax[k]) o->bmax[k] = p[k]; }
    }
    for (int c = 0; c < 4; c++) {
        o->corner[c][0] = pos[0] + sg[c][0] * half[0] * ax[0][0] + sg[c][1] * half[2] * ax[2][0];
        o->corner[c][1] = pos[2] + sg[c][0] * half[0] * ax[0][2] + sg[c][1] * half[2] * ax[2][2];
    }
    float cx = (o->bmin[0] + o->bmax[0]) * 0.5f, cz = (o->bmin[2] + o->bmax[2]) * 0.5f;
    float dx = o->bmax[0] - cx, dz = o->bmax[2] - cz;
    o->radius = sqrtf(dx * dx + dz * dz) * 1.05f;
    w->bytes += (int)sizeof(OObj);
    return w->nobj++;
}

void oworld_objects_reset(OWorld *w) {
    for (int i = 0; i < w->nobj; i++) w->obj[i].flags &= 3;
    for (int i = 0; i < w->nsmk; i++) smack_init(&w->smk[i]);
    g_osmack_hits = 0;
}
static void smack_dynamics(OSmack *o, int near) {   /* Car_ObjectDynamicsTick 0x4a1030 (32 Hz) */
    OCar *p = &o->car;
    if (p->frozen_7d) {
        if (p->ground_on_7c) { p->vel[0] = p->vel[1] = p->vel[2] = 0; p->ang[0] = p->ang[1] = p->ang[2] = 0; }
        if (near) p->frozen_7d = 0;
        return;
    }
    int skip_z = 0;
    if (!(p->height_424 < 0.005f)) {
        if (fabs87(p->ang[0]) > 4.0f) p->ang[0] *= 0.995f;
        if (fabs87(p->ang[1]) > 4.0f) p->ang[1] *= 0.995f;
        if (!(fabs87(p->ang[2]) > 4.0f)) skip_z = 1;
    } else {
        vscale(p->vel, fbits(0x3f6ccccd));
        p->ang[0] *= 0.995f;
        p->ang[1] *= 0.98f;
    }
    if (!skip_z) p->ang[2] *= 0.995f;
    if (fabs87(p->vel[0]) + fabs87(p->vel[1]) + fabs87(p->vel[2]) < 0.1f &&
        fabs87(p->ang[0]) + fabs87(p->ang[1]) + fabs87(p->ang[2]) < 0.05f && p->height_428 < 0.01f && !near)
        p->frozen_7d = 1;
}
/* object branch of Car_GroundContactTick 0x49bd40 with the support query 0x4998c0 (32 Hz, hit objects only).
   Port: off the support surface the last plane is kept (at first the flat plane the object stands on). */
static void smack_ground(OSmack *o, const OWorld *w) {
    OCar *c = &o->car;
    if (c->frozen_7d || !c->ground_on_7c) return;
    owner_locate(&o->own, w, c->pos, 1);
    if (o->own.poly >= 0) {
        const OPoly *pl = &w->poly[o->own.poly];
        /* the support polygon only counts when it is near the object (bridges above, roads below) */
        float hy = pl->normal[1] != 0 ? plane_at(c->pos, pl->normal, pl->v[0]) : 1e30f;
        if (fabs87(hy - (c->pos[1] - c->half[1])) < 3.0f) {
            vcopy(o->plane_n, pl->normal); vcopy(o->plane_b, pl->v[0]);
            o->plane_surface = pl->flags;
        }
    }
    const float *n = o->plane_n, *base = o->plane_b;
    if (n[1] <= 0.1f) return;
    float ground_y = plane_at(c->pos, n, base);
    float low[4] = {1000, 1000, 1000, 1000};
    for (int i = 0; i < c->npoints; i++) {
        float q[3] = {c->world_points[i][0] - base[0], c->world_points[i][1] - base[1], c->world_points[i][2] - base[2]};
        float d = dot(n, q);
        if (low[0] < d) {
            if (low[1] < d) {
                if (low[2] < d) { if (d <= low[3]) low[3] = d; }
                else { low[3] = low[2]; low[2] = d; }
            } else { low[3] = low[2]; low[2] = low[1]; low[1] = d; }
        } else { low[3] = low[2]; low[2] = low[1]; low[1] = low[0]; low[0] = d; }
    }
    float height = ((low[3] + low[2] + low[1] + low[0]) * 0.25f + low[0]) * 0.5f;
    if (height > 1000.0f) height = 1000.0f;
    c->height_424 = c->height_428 = height;
    float rate = (ground_y - o->ground_prev) * 32.0f;
    o->ground_prev = ground_y;
    float up = dot(c->ax[1], n);
    c->ground_up_3a0 = up;
    float vy = c->vel[1] - (height > 0.005f ? 0.30625f : 0.0f);
    c->vel[1] = vy;
    float ax = fabs87(c->vel[0]), az = fabs87(c->vel[2]);
    c->speed_35c = ax <= az ? ax * 0.25f + az : az * 0.25f + ax;
    float closing = rate - vy;
    int surf = o->plane_surface & 15;
    float k = fbits(TILT_FRICTION[surf]), bounce = fbits(BOUNCE[surf]);
    if (height >= 0.001f) {
        if (closing <= 6.0f && height < 0.005f) {
            c->height_424 = 0;
            c->pos[1] -= height;
            c->vel[1] = (vy <= 0 || rate <= 0) ? rate : (vy > rate ? vy : rate);
        }
    } else {
        body_point_contact(c, n, base, k);
        if (up < 0.707f && vy < -2.0f) { c->vel[1] -= bounce * vy; c->vel[0] *= 0.95f; c->vel[2] *= 0.95f; }
    }
    update_world_points(c);
    o->version++;
}

/* ---------------------------------------------------------------------------------------- scheduler -- */
void orig_step(OCar **cars, int n, const OWorld *w) {
    OWorld *wo = (OWorld *)w;   /* edge query stamps */
    g_autobahn_alt = w->autobahn;
    if ((g_osched & 1) == 0) {
        for (int i = 0; i < n; i++) track_locate(cars[i], w);
        if (g_oinput_hook) g_oinput_hook(cars, n);   /* AI planners (Car_ReadInputs for AI cars) */
        for (int i = 0; i < n; i++) read_inputs(cars[i]);
        for (int i = 0; i < n; i++) { dynamics_tick(cars[i]); ground_contact_tick(cars[i], w); }
        if (wo->nsmk) {
            static OCar *all[96];
            int na = 0;
            for (int i = 0; i < n && na < 96; i++) all[na++] = cars[i];
            for (int i = 0; i < wo->nsmk; i++) {
                OSmack *o = &wo->smk[i];
                int near = 0;   /* 0x4a0f80: a real car within 10 m (octagonal xz distance) */
                for (int k = 0; k < n && !near; k++) {
                    float dx = fabs87(o->car.pos[0] - cars[k]->pos[0]), dz = fabs87(o->car.pos[2] - cars[k]->pos[2]);
                    near = (dx <= dz ? dx * 0.25f + dz : dz * 0.25f + dx) < 10.0f;
                }
                smack_dynamics(o, near);
                smack_ground(o, wo);
                if (!o->car.frozen_7d && na < 96) all[na++] = &o->car;
            }
            collide_pass(all, na, wo);
        } else collide_pass(cars, n, wo);
        for (int i = 0; i < n; i++) contact_sound_tick(cars[i]);
    }
    for (int i = 0; i < n; i++) { integrate_position(cars[i]); integrate_orientation(cars[i]); }
    for (int i = 0; i < wo->nsmk; i++) {
        OSmack *o = &wo->smk[i];
        OCar *c = &o->car;
        if (c->frozen_7d) continue;
        if (c->vel[0] == 0 && c->vel[1] == 0 && c->vel[2] == 0 && c->ang[0] == 0 && c->ang[1] == 0 && c->ang[2] == 0) continue;
        integrate_position(c);
        integrate_orientation(c);
        o->version++;
    }
    g_osched++;
}

void ocar_init(OCar *c, const OSpecs *s, const float half[3], const float (*pts)[3], int npts, int racer) {
    memset(c, 0, sizeof(*c));
    c->s = s;
    c->res_14 = 1;
    c->auto_box = 1;
    c->body_surface_2c = 1;
    c->ground_on_7c = 1;
    c->active_7f = 1;
    c->reortho_80 = 0x20;
    c->vel_dir[2] = 1;
    c->ax[0][0] = c->ax[1][1] = c->ax[2][2] = 1;
    c->gnd[0][0] = c->gnd[1][1] = c->gnd[2][2] = 1;
    c->ground_up_3a0 = 1;
    c->alt_normal[1] = 1;
    vcopy(c->half, half);
    c->npoints = npts > OCAR_MAX_POINTS ? OCAR_MAX_POINTS : npts;
    memcpy(c->body_points, pts, sizeof(float) * 3 * c->npoints);
    for (int i = 0; i < 4; i++) { c->w[i].is_front = i < 2; c->owner[i].poly = -1; }
    c->body.poly = -1;
    c->gear_req_d7e = c->prev_gear_d81 = c->gear_d82 = GEAR_N;
    c->flags_52c = racer ? 1 : 0;
    c->start_db0 = 1;
    c->mass = OS_F(s, 0x40) / 128.0f;
    c->inv_mass = 1.0f / c->mass;
    c->inertia = 6.0f * c->mass;
    c->inv_inertia = 1.0f / c->inertia;
    c->radius = sqrtf(half[0] * half[0] + half[1] * half[1] + half[2] * half[2]);
    update_world_points(c);
}

void ocar_reset_drive(OCar *c) {
    c->gas_d7c = c->brake_d7d = 0;
    c->gas_eff_d7f = c->brake_eff_d80 = 0;
    c->steer_in_d90 = c->steer_d94 = 0;
    c->reverse_d98 = 0;
    c->handbrake_d85 = 0;
    c->gear_d82 = c->gear_req_d7e = c->prev_gear_d81 = c->auto_box == 1 ? GEAR_1 : GEAR_N;
    c->downshift_d83 = 0;
    c->shift_timer_d84 = 0;
    c->rpm_db4 = 0;
    c->limiter_548 = 0;
    c->spin_rear_db8 = c->spin_front_dbc = 0;
    c->slip_ratio_dc0 = 0;
    c->field_540 = c->field_544 = 0;
    for (int i = 0; i < 4; i++) {
        OWheel *w = &c->w[i];
        int front = w->is_front;
        float spin = w->spin;
        memset(w, 0, sizeof(*w));
        w->is_front = front;
        w->spin = spin;
        c->owner[i].poly = -1;
    }
    memset(c->accel_d4c, 0, sizeof(c->accel_d4c));
    memset(c->ang, 0, sizeof(c->ang));
    memset(c->vel, 0, sizeof(c->vel));
    c->wheels_off_418 = 0;
    c->ground_vy_420 = c->ground_ay_40c = 0;
    c->speed_35c = 0;
    c->pitch_filter_dc4 = c->roll_filter_dc8 = 0;
    c->start_db0 = 0x3c;
    c->body.poly = -1;
}

void ocar_place(OCar *c, const OWorld *w, const float pos[3], const float ax[3][3]) {
    vcopy(c->pos, pos);
    memcpy(c->ax, ax, sizeof(c->ax));
    memcpy(c->gnd, ax, sizeof(c->gnd));
    float v[3], a[3];
    vcopy(v, c->vel); vcopy(a, c->ang);
    update_world_points(c);
    /* GroundAdapter.place: a trial tick on a copy measures the height, the body moves by it */
    track_locate(c, w);
    static OCar probe;
    probe = *c;
    uint32_t rs = g_rs, rp = g_rp;
    int sched = g_osched;
    if (g_osched < 2) g_osched = 2;
    WheelGround g = ground_contact_tick(&probe, w);
    g_rs = rs; g_rp = rp;
    if (isfinite(probe.height_424)) c->pos[1] -= probe.height_424;
    vcopy(c->alt_normal, g.normal);
    vcopy(c->alt_base, g.mean);
    c->ground_41c = g.mean[1];
    update_world_points(c);
    ground_contact_tick(c, w);
    g_osched = sched;
    vcopy(c->vel, v); vcopy(c->ang, a);
    c->pitch_filter_dc4 = c->roll_filter_dc8 = 0;
}

void orig_race_start(OCar **cars, int n) {
    g_osched = 0x1c0;
    for (int i = 0; i < n; i++) if (cars[i]->start_db0 < 0x40) cars[i]->start_db0 = 0x40;
}
