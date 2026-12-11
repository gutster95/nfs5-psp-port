/* Race replays (pose samples) and the replay TV cameras: see replay.h. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <pspiofilemgr.h>
#include "replay.h"

/* ------------------------------------------------------------------ samples */
typedef struct {
    float pos[3];          /* render pose */
    int16_t ax[9];         /* axes * 32767 */
    int16_t speed;         /* cm/s */
    uint16_t rpm;
    int8_t steer;          /* front wheel angle, 1/128 rad */
    int8_t gear;
    uint8_t spin[4];       /* wheel roll angle, 1/256 turn */
    int8_t comp[4];        /* spring travel, mm */
    uint8_t throttle, slip, flags;   /* flags: 1 knocked out, 2 wall contact */
    uint8_t dmg[4];        /* damage zones, 1/255 */
} RpCar;                   /* 52 bytes */

#define RP_MAGIC 0x4C50524E   /* "NRPL" */
#define RP_VERSION 2          /* 2: + track object events after the car samples (1 still loads) */
#define TWO_PI 6.2831853f

static uint8_t *s_buf;     /* frames: float t + ncars * RpCar */
static int s_cap, s_n, s_ncars, s_fsize;
static float s_next;

static RpCar *frame_car(int f, int i) { return (RpCar *)(s_buf + (size_t)f * s_fsize + 4 + i * sizeof(RpCar)); }
static float frame_t(int f) { float t; memcpy(&t, s_buf + (size_t)f * s_fsize, 4); return t; }

static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

/* track object events */
typedef struct {
    float t;
    uint16_t idx;          /* OSmack or OObj index */
    uint8_t kind, pad;     /* 0 smackable pose, 1 box smashed */
    float pos[3];
    int16_t ax[9], pad2;
} RpObj;                   /* 40 bytes */
#define RP_OBJ_CAP 16384   /* 640 KB */
static RpObj *s_ob;
static int s_nob, s_ob_built;   /* events, events linked by s_onext */
static int32_t *s_onext;        /* next event of the same object, -1 none */
static uint32_t *s_over;        /* recording: last recorded version per smackable */
static uint8_t *s_obox;         /* recording: box smash recorded */
static int s_novr, s_nobx;
static float s_onext_t;         /* recording: next sample time */
static float s_ot = -1;         /* playback: time of the last apply */
static int s_ocur;              /* playback: events applied */
static int32_t *s_ostate;       /* playback: current event per smackable */
static int s_nostate;

static void world_free(void) {
    free(s_ob); free(s_onext); free(s_over); free(s_obox); free(s_ostate);
    s_ob = NULL; s_onext = NULL; s_over = NULL; s_obox = NULL; s_ostate = NULL;
    s_nob = s_ob_built = s_novr = s_nobx = s_nostate = 0;
    s_onext_t = 0; s_ot = -1; s_ocur = 0;
}

void replay_free(void) {
    free(s_buf);
    s_buf = NULL;
    s_cap = s_n = s_ncars = 0;
    world_free();
}

int replay_world_events(void) { return s_nob; }

void replay_record_world(const OWorld *w, float t) {
    if (!w || t < s_onext_t) return;
    s_onext_t = t + 1.0f / REPLAY_HZ;
    if (!s_ob) {
        s_ob = malloc(sizeof(RpObj) * RP_OBJ_CAP);
        s_over = calloc((size_t)w->nsmk + 1, 4);
        s_obox = calloc((size_t)w->nobj + 1, 1);
        if (!s_ob || !s_over || !s_obox) { world_free(); s_onext_t = 1e30f; return; }
        s_novr = w->nsmk; s_nobx = w->nobj;
        for (int i = 0; i < s_novr; i++) s_over[i] = w->smk[i].version;
    }
    for (int i = 0; i < s_novr && i < w->nsmk && s_nob < RP_OBJ_CAP; i++) {
        const OSmack *o = &w->smk[i];
        if (o->version == s_over[i]) continue;
        s_over[i] = o->version;
        RpObj *e = &s_ob[s_nob++];
        memset(e, 0, sizeof(*e));
        e->t = t; e->idx = (uint16_t)i; e->kind = 0;
        memcpy(e->pos, o->car.pos, 12);
        for (int k = 0; k < 9; k++) e->ax[k] = (int16_t)clampi((int)(o->car.ax[k / 3][k % 3] * 32767.0f), -32767, 32767);
    }
    for (int i = 0; i < s_nobx && i < w->nobj && s_nob < RP_OBJ_CAP; i++) {
        if (s_obox[i] || !(w->obj[i].flags & 0x80)) continue;
        s_obox[i] = 1;
        RpObj *e = &s_ob[s_nob++];
        memset(e, 0, sizeof(*e));
        e->t = t; e->idx = (uint16_t)i; e->kind = 1;
    }
}

static void world_reset(OWorld *w) {   /* objects back to their rest poses, boxes whole */
    for (int i = 0; i < w->nsmk; i++) {
        OSmack *o = &w->smk[i];
        memcpy(o->car.pos, o->pos0, 12);
        memcpy(o->car.ax, o->ax0, sizeof(o->ax0));
        o->version++;
    }
    for (int i = 0; i < w->nobj; i++) w->obj[i].flags &= 0x7f;
    for (int i = 0; i < s_nostate; i++) s_ostate[i] = -1;
    s_ocur = 0;
}

void replay_apply_world(OWorld *w, float t) {
    if (!w || !s_nob) return;
    if (s_ob_built != s_nob || s_nostate != w->nsmk) {   /* link each event to the next one of its object */
        free(s_onext); free(s_ostate);
        s_onext = malloc(sizeof(int32_t) * (size_t)s_nob);
        s_nostate = w->nsmk;
        s_ostate = malloc(sizeof(int32_t) * ((size_t)s_nostate + 1));
        int32_t *last = malloc(sizeof(int32_t) * ((size_t)s_nostate + 1));
        if (!s_onext || !s_ostate || !last) { free(last); free(s_onext); free(s_ostate); s_onext = NULL; s_ostate = NULL; s_nob = 0; return; }
        for (int i = 0; i < s_nostate; i++) last[i] = -1;
        for (int k = 0; k < s_nob; k++) {
            s_onext[k] = -1;
            if (s_ob[k].kind != 0 || s_ob[k].idx >= s_nostate) continue;
            if (last[s_ob[k].idx] >= 0) s_onext[last[s_ob[k].idx]] = k;
            last[s_ob[k].idx] = k;
        }
        free(last);
        s_ob_built = s_nob;
        s_ot = -1;
    }
    if (t < s_ot || s_ot < 0) world_reset(w);
    s_ot = t;
    for (; s_ocur < s_nob && s_ob[s_ocur].t <= t; s_ocur++) {
        const RpObj *e = &s_ob[s_ocur];
        if (e->kind == 1) { if (e->idx < w->nobj) w->obj[e->idx].flags |= 0x80; }
        else if (e->idx < s_nostate) s_ostate[e->idx] = s_ocur;
    }
    for (int i = 0; i < s_nostate; i++) {   /* moving objects: interpolate toward their next sample */
        int k = s_ostate[i];
        if (k < 0) continue;
        const RpObj *a = &s_ob[k], *b = s_onext[k] >= 0 ? &s_ob[s_onext[k]] : a;
        float u = b->t > a->t ? (t - a->t) / (b->t - a->t) : 0;
        if (u > 1) u = 1;
        if (b != a && b->t - a->t > 0.2f) u = 0;   /* the object rested in between */
        OSmack *o = &w->smk[i];
        for (int c = 0; c < 3; c++) o->car.pos[c] = a->pos[c] + (b->pos[c] - a->pos[c]) * u;
        for (int c = 0; c < 9; c++) o->car.ax[c / 3][c % 3] = (a->ax[c] + (b->ax[c] - a->ax[c]) * u) * (1.0f / 32767.0f);
        o->version++;
        if (b == a || u >= 1) s_ostate[i] = -2 - k;   /* settled: not touched again until the next event */
    }
    for (int i = 0; i < s_nostate; i++) if (s_ostate[i] <= -2) s_ostate[i] = -1;
}

int replay_begin(int ncars) {
    replay_free();
    s_ncars = ncars;
    s_fsize = 4 + ncars * (int)sizeof(RpCar);
    /* up to 5 MB: 8 cars ~8 min, 16 cars ~4 min; less when the heap is short */
    static const int sizes[] = {5 << 20, 3 << 20, 3 << 19, 1 << 19};
    for (int k = 0; k < 4 && !s_buf; k++) {
        s_buf = malloc(sizes[k]);
        if (s_buf) s_cap = sizes[k] / s_fsize;
    }
    s_n = 0;
    s_next = 0;
    return s_buf != NULL;
}

void replay_record(const Vehicle *v, const CarDamage *d, float t) {
    if (!s_buf || t < s_next || s_n >= s_cap) return;
    s_next = t + 1.0f / REPLAY_HZ;
    memcpy(s_buf + (size_t)s_n * s_fsize, &t, 4);
    for (int i = 0; i < s_ncars; i++) {
        const Vehicle *c = &v[i];
        RpCar *r = frame_car(s_n, i);
        memcpy(r->pos, c->rpos, 12);
        for (int k = 0; k < 9; k++) r->ax[k] = (int16_t)clampi((int)(c->rax[k / 3][k % 3] * 32767.0f), -32767, 32767);
        r->speed = (int16_t)clampi((int)(c->speed * 100.0f), -32767, 32767);
        r->rpm = (uint16_t)clampi((int)c->rpm, 0, 65535);
        r->steer = (int8_t)clampi((int)(c->steer * 128.0f), -127, 127);
        r->gear = (int8_t)c->gear;
        for (int w = 0; w < 4; w++) {
            float a = c->spin[w] / TWO_PI;
            a -= floorf(a);
            r->spin[w] = (uint8_t)(int)(a * 256.0f);
            r->comp[w] = (int8_t)clampi((int)(c->comp[w] * 1000.0f), -127, 127);
            r->dmg[w] = (uint8_t)clampi((int)(d[i].zone[w] * 255.0f + 0.5f), 0, 255);
        }
        r->throttle = (uint8_t)clampi((int)(c->throttle * 255.0f), 0, 255);
        r->slip = (uint8_t)clampi((int)(c->slip * 255.0f), 0, 255);
        r->flags = (c->out ? 1 : 0) | (c->wall_time > 0 ? 2 : 0);
    }
    s_n++;
}

float replay_length(void) { return s_n ? frame_t(s_n - 1) : 0; }
int replay_ncars(void) { return s_ncars; }

static float spin_lerp(uint8_t a, uint8_t b, float u) {
    int d = (int)b - (int)a;
    if (d > 128) d -= 256;
    if (d < -128) d += 256;
    return ((float)a + d * u) * (TWO_PI / 256.0f);
}

void replay_apply(Vehicle *v, CarDamage *d, float t) {
    if (!s_n) return;
    /* the frame pair around t (binary search) */
    int lo = 0, hi = s_n - 1;
    if (t <= frame_t(0)) hi = 0;
    else if (t >= frame_t(s_n - 1)) lo = hi = s_n - 1;
    else {
        while (hi - lo > 1) {
            int m = (lo + hi) / 2;
            if (frame_t(m) <= t) lo = m; else hi = m;
        }
    }
    float t0 = frame_t(lo), t1 = frame_t(hi);
    float u = t1 > t0 ? (t - t0) / (t1 - t0) : 0;
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    for (int i = 0; i < s_ncars; i++) {
        const RpCar *a = frame_car(lo, i), *b = frame_car(hi, i);
        Vehicle *c = &v[i];
        for (int k = 0; k < 3; k++) c->rpos[k] = a->pos[k] + (b->pos[k] - a->pos[k]) * u;
        for (int k = 0; k < 9; k++) c->rax[k / 3][k % 3] = (a->ax[k] + (b->ax[k] - a->ax[k]) * u) * (1.0f / 32767.0f);
        c->px = c->rpos[0]; c->py = c->rpos[1]; c->pz = c->rpos[2];
        c->yaw = atan2f(c->rax[2][0], c->rax[2][2]);
        c->speed = (a->speed + (b->speed - a->speed) * u) * 0.01f;
        c->rpm = a->rpm + ((float)b->rpm - a->rpm) * u;
        c->steer = (a->steer + (b->steer - a->steer) * u) * (1.0f / 128.0f);
        c->gear = a->gear;
        for (int w = 0; w < 4; w++) {
            c->spin[w] = spin_lerp(a->spin[w], b->spin[w], u);
            c->comp[w] = (a->comp[w] + (b->comp[w] - a->comp[w]) * u) * 0.001f;
            c->rcomp[w] = c->comp[w];
        }
        c->throttle = a->throttle / 255.0f;
        c->slip = a->slip / 255.0f;
        c->out = a->flags & 1;
        c->wall_time = (a->flags & 2) ? 0.1f : 0;
        /* damage: a zone that differs from the sample starts a rebuild (damage_update) */
        for (int w = 0; w < 4; w++) {
            float z = a->dmg[w] / 255.0f;
            if (fabsf(d[i].zone[w] - z) > 0.5f / 255.0f) { d[i].zone[w] = z; d[i].dirty = 2; }
        }
    }
}

int replay_save(const char *path, const ReplayInfo *info, const void *hdr, int hdr_len) {
    if (!s_n) return -1;
    FILE *f = fopen(path, "wb");
    if (!f) return -2;
    uint32_t h[6] = {RP_MAGIC, RP_VERSION, (uint32_t)hdr_len, (uint32_t)s_ncars, (uint32_t)s_n, sizeof(RpCar)};
    uint32_t nob[2] = {(uint32_t)s_nob, sizeof(RpObj)};
    int ok = fwrite(h, sizeof(h), 1, f) == 1 && fwrite(info, sizeof(*info), 1, f) == 1 &&
             fwrite(hdr, 1, hdr_len, f) == (size_t)hdr_len &&
             fwrite(s_buf, s_fsize, s_n, f) == (size_t)s_n &&
             fwrite(nob, sizeof(nob), 1, f) == 1 && (!s_nob || fwrite(s_ob, sizeof(RpObj), s_nob, f) == (size_t)s_nob);
    fclose(f);
    return ok ? 0 : -3;
}

int replay_load(const char *path, void *hdr, int hdr_len) {
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    uint32_t h[6];
    if (fread(h, sizeof(h), 1, f) != 1 || h[0] != RP_MAGIC || h[1] < 1 || h[1] > RP_VERSION || (int)h[2] != hdr_len ||
        h[5] != sizeof(RpCar) || h[3] < 1 || h[3] > MAX_CARS) { fclose(f); return -2; }
    ReplayInfo info;
    if (fread(&info, sizeof(info), 1, f) != 1 || fread(hdr, 1, hdr_len, f) != (size_t)hdr_len) { fclose(f); return -3; }
    replay_free();
    s_ncars = (int)h[3];
    s_fsize = 4 + s_ncars * (int)sizeof(RpCar);
    s_buf = malloc((size_t)h[4] * s_fsize);
    if (!s_buf) { fclose(f); return -4; }
    s_cap = s_n = (int)h[4];
    int ok = fread(s_buf, s_fsize, s_n, f) == (size_t)s_n;
    uint32_t nob[2];
    if (ok && h[1] >= 2 && fread(nob, sizeof(nob), 1, f) == 1 && nob[1] == sizeof(RpObj) && nob[0] && nob[0] <= RP_OBJ_CAP) {
        s_ob = malloc(sizeof(RpObj) * nob[0]);
        if (s_ob && fread(s_ob, sizeof(RpObj), nob[0], f) == nob[0]) s_nob = (int)nob[0];
        else { free(s_ob); s_ob = NULL; }
        s_onext_t = 1e30f;   /* loaded: no recording on top */
    }
    fclose(f);
    if (!ok) { replay_free(); return -5; }
    return 0;
}

int replay_peek(const char *path, ReplayInfo *info) {
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    uint32_t h[6];
    int ok = fread(h, sizeof(h), 1, f) == 1 && h[0] == RP_MAGIC && h[1] >= 1 && h[1] <= RP_VERSION && fread(info, sizeof(*info), 1, f) == 1;
    fclose(f);
    if (!ok) return -2;
    info->track[sizeof(info->track) - 1] = info->desc[sizeof(info->desc) - 1] = 0;
    return 0;
}

int replay_list(const char *dir, char names[][16], int max) {
    int n = 0;
    SceUID d = sceIoDopen(dir);
    if (d < 0) return 0;
    SceIoDirent e;
    memset(&e, 0, sizeof(e));
    while (sceIoDread(d, &e) > 0 && n < max) {
        int l = strlen(e.d_name);
        /* the memory stick reports 8.3 names in capitals */
        if (l > 4 && l < 20 && !strcasecmp(e.d_name + l - 4, ".rpl")) {
            for (int k = 0; k < l - 4; k++) names[n][k] = (char)tolower((unsigned char)e.d_name[k]);
            names[n][l - 4] = 0;
            n++;
        }
        memset(&e, 0, sizeof(e));
    }
    sceIoDclose(d);
    for (int i = 1; i < n; i++)   /* insertion sort by name */
        for (int j = i; j > 0 && strcmp(names[j - 1], names[j]) > 0; j--) {
            char t[16];
            memcpy(t, names[j], 16); memcpy(names[j], names[j - 1], 16); memcpy(names[j - 1], t, 16);
        }
    return n;
}

/* ------------------------------------------------------------------ TV cameras */
#define TV_MAX 96
#define TV_MAXTRIG 192
typedef struct {
    int elem;
    float pos[3], fwd[3];   /* render space */
    int track;              /* +0x88: aim at the car (0: fixed orientation) */
    float fov;              /* +0x9c when +0x98 is set */
} TvCam;
typedef struct {
    float a[3], b[3], vdir[3];   /* render space; vdir 0 = no direction constraint */
    int link;                    /* camera element index */
} TvTrig;
static TvCam s_cam[TV_MAX];
static TvTrig s_trig[TV_MAXTRIG];
static int s_ncam, s_ntrig, s_cur = -1;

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

static char *next_line(char **p) {   /* next non-empty line; NULL at the end */
    for (;;) {
        if (!*p || !**p) return NULL;
        char *s = *p, *e = strchr(s, '\n');
        if (e) { *e = 0; *p = e + 1; } else *p = s + strlen(s);
        while (*s == ' ' || *s == '\t') s++;
        if (*s && *s != '\r') return s;
    }
}

int tvcam_load(const char *path) {
    s_ncam = s_ntrig = 0;
    s_cur = -1;
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *txt = malloc(n + 1);
    if (!txt) { fclose(f); return 0; }
    fread(txt, 1, n, f);
    txt[n] = 0;
    fclose(f);
    char *p = txt, *s;
    int elem = -1;
    while ((s = next_line(&p))) {
        if (!strstr(s, "_ELEMENT")) continue;
        elem++;
        int cam = !strncmp(s, "CAMERA_ELEMENT", 14), trig = !strncmp(s, "TRIGGER_ELEMENT", 15);
        if (!cam && !trig) continue;
        char *l1 = next_line(&p), *l2 = next_line(&p), *l3 = next_line(&p);
        if (!l1 || !l2 || !l3) break;
        float pos[3] = {0}, m[9] = {0}, q[24] = {0};
        nums(l1, pos, 3);
        nums(l2, m, 9);
        if (cam && s_ncam < TV_MAX) {
            char *l4 = next_line(&p);
            if (!l4) break;
            float a[3] = {0}, b[9] = {0};
            nums(l3, a, 3);   /* +0x80 height flag, +0x84 height, +0x88 track */
            nums(l4, b, 9);   /* +0x8c, +0x7c, +0x78 mode, +0x90, +0xc0, +0x94, +0x98 fov flag, +0x9c fov, +0xa0 */
            TvCam *c = &s_cam[s_ncam++];
            c->elem = elem;
            c->pos[0] = -pos[0]; c->pos[1] = pos[1]; c->pos[2] = pos[2];
            c->fwd[0] = -m[6]; c->fwd[1] = m[7]; c->fwd[2] = m[8];   /* third row: the view direction */
            c->track = a[2] != 0;
            c->fov = b[7] > 1 ? b[7] : 45.0f;
        } else if (trig && s_ntrig < TV_MAXTRIG) {
            char *l4 = next_line(&p), *l5 = next_line(&p);
            if (!l4 || !l5) break;
            int np = nums(l3, q, 24);
            float e[6] = {0}, fl[8] = {0};
            nums(l4, e, 6);
            nums(l5, fl, 8);
            if ((int)q[0] != 6 || np < 12 || q[11] < 0) continue;   /* camera triggers only */
            TvTrig *t = &s_trig[s_ntrig++];
            t->a[0] = -e[0]; t->a[1] = e[1]; t->a[2] = e[2];
            t->b[0] = -e[3]; t->b[1] = e[4]; t->b[2] = e[5];
            t->vdir[0] = -fl[1]; t->vdir[1] = fl[2]; t->vdir[2] = fl[3];
            t->link = (int)q[11];
        }
    }
    free(txt);
    return s_ncam;
}

void tvcam_reset(void) { s_cur = -1; }

static int seg_hit(const float *p0, const float *p1, const float *q0, const float *q1) {
    float rx = p1[0] - p0[0], rz = p1[2] - p0[2], sx = q1[0] - q0[0], sz = q1[2] - q0[2];
    float den = rx * sz - rz * sx;
    if (den == 0) return 0;
    float qx = q0[0] - p0[0], qz = q0[2] - p0[2];
    float tt = (qx * sz - qz * sx) / den, u = (qx * rz - qz * rx) / den;
    return tt >= 0 && tt <= 1 && u >= 0 && u <= 1;
}

int tvcam_update(const float p0[3], const float p1[3], const float car_up[3], float eye[3], float at[3], float *fov) {
    (void)car_up;
    float mv[3] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
    float ml = sqrtf(mv[0] * mv[0] + mv[1] * mv[1] + mv[2] * mv[2]);
    if (ml > 1e-4f && ml < 30.0f) {   /* a jump (restart, reset) is no pass */
        for (int i = 0; i < s_ntrig; i++) {
            const TvTrig *t = &s_trig[i];
            if (fabsf(p1[1] - t->a[1]) > 3.5f) continue;
            if (!seg_hit(p0, p1, t->a, t->b)) continue;
            float vd = t->vdir[0] * t->vdir[0] + t->vdir[1] * t->vdir[1] + t->vdir[2] * t->vdir[2];
            if (vd > 0 && (mv[0] * t->vdir[0] + mv[1] * t->vdir[1] + mv[2] * t->vdir[2]) / ml <= 0.5f) continue;
            for (int c = 0; c < s_ncam; c++) if (s_cam[c].elem == t->link) { s_cur = c; break; }
        }
    }
    if (s_cur < 0) return 0;
    const TvCam *c = &s_cam[s_cur];
    memcpy(eye, c->pos, 12);
    if (c->track) { at[0] = p1[0]; at[1] = p1[1] + 0.6f; at[2] = p1[2]; }
    else for (int k = 0; k < 3; k++) at[k] = c->pos[k] + c->fwd[k] * 10.0f;
    *fov = c->fov;
    return 1;
}
