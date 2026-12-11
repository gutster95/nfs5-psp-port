/* Rain and snow of the race.
 *
 * Source: the prsche-disasm recovery (MIT, iteration 012: nfs-formats weather.rs, nfs-assets precipitation.rs).
 * The sky config Sky/<track>.bin holds weather keys per track node (rain, snow, lightning, fog; converted by
 * tools/convert.py build_weather -> tracks/<t>.wx). SkyManager_Draw 0x45d4f0 locates the camera's node and
 * interpolates the keys around it (0x45a560). The weather manager (built by 0x458c90, updated and drawn by
 * 0x459020) keeps two camera-space particle boxes, snow and rain (0x456ed0): every frame (0x4567d0) the particles
 * are turned and moved by the camera's own motion plus the wind (so they stand still in the world while the box
 * follows the camera), particles leaving the box re-enter on the opposite face (0x457040), the count follows the
 * intensity (0x456b00) and each particle is one textured triangle hanging along the world's down axis (0x4565f0).
 *
 * Approximations: particles at intensity 1 = 140 (the original's SPECIALFX level 1; level 3 = 300), own random
 * numbers, x of the wind mirrored like the track, lightning and the fog keys are not used. */
#include <pspkernel.h>
#include <pspgu.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "engine.h"
#include "weather.h"

typedef struct { int32_t node; float fog; uint32_t fogc; float rain, snow, light; } WxKey;   /* .wx record */
static float s_light_now;   /* lightning intensity at the last weather_at node */
static float s_fog_d;        /* world fog density (1/m) at the last weather_at node, 0 = none */
static uint32_t s_fog_c;     /* its colour, ABGR (GE order) */
#define FOG_EPS 3e-6f        /* below this a density counts as zero (prsche-disasm weather.rs) */
static uint32_t lerp_argb(uint32_t a, uint32_t b, float w) {   /* w = weight of a */
    uint32_t o = 0;
    for (int s = 0; s < 32; s += 8) {
        float v = w * (float)((a >> s) & 255) + (1 - w) * (float)((b >> s) & 255);
        o |= (uint32_t)(v + 0.5f) << s;
    }
    return o;
}
float weather_fog(uint32_t *abgr) {
    if (abgr) *abgr = s_fog_c;
    return s_fog_d;
}
static WxKey *s_key;
static int s_nkey;

#define WX_MAX 300
#define WX_FULL 140.0f
typedef struct {
    float x[3], y[3], z[3];     /* camera-space box: min, max, range (x right, y up, z forward) */
    float w, h;                 /* triangle width, height */
    float vel[3], gust[3];      /* per 64 Hz tick, our axes (x mirrored) */
    int flutter, tex;
} WxCfg;
/* 0x458c90 */
static const WxCfg k_cfg[2] = {
    {{-15, 15, 30}, {-3, 10, 13}, {2.5f, 15, 12.5f}, 0.2f, 0.5f, {0, -0.8f, 0}, {0, -0.32f, 0}, 0, TFX_RAIN},
    {{-15, 15, 30}, {-3, 10, 13}, {1, 30, 29}, 0.2f, 0.2f, {-0.01f, -0.01f, 0}, {-0.02f, -0.02f, 0.15f}, 1, TFX_SNOW},
};
typedef struct {
    int n, target;
    float intensity;
    float p[WX_MAX][3];
    float gust, gust_t;
    float phase[8], off[8][3], last_sine;
} WxSys;
static WxSys s_sys[2];
static float s_last_rows[3][3], s_last_eye[3];
static int s_have_last;
static uint32_t s_rand = 0x2545F491u;
static float s_sine[128];

#define WX_VERTS (2 * WX_MAX * 3)
static Vert __attribute__((aligned(16))) s_v[2][WX_VERTS];
static int s_nv[2][2];   /* [slot][system] vertex counts */

static float rnd(void) {   /* 0..1 */
    s_rand ^= s_rand << 13; s_rand ^= s_rand >> 17; s_rand ^= s_rand << 5;
    return (float)(s_rand & 0xffff) * (1.0f / 65536.0f);
}
static float rnd_in(const float a[3]) { return a[0] + rnd() * a[2]; }

static void sys_refill(WxSys *s, const WxCfg *c) {
    s->n = s->target;
    for (int i = 0; i < s->n; i++) { s->p[i][0] = rnd_in(c->x); s->p[i][1] = rnd_in(c->y); s->p[i][2] = rnd_in(c->z); }
    for (int k = 0; k < 8; k++) { s->phase[k] = rnd() * 1000.0f; s->off[k][0] = s->off[k][1] = s->off[k][2] = 0; }
    s->last_sine = 0;
}

void weather_free(void) {
    free(s_key);
    s_key = NULL;
    s_nkey = 0;
}

static void lightning_reset(void);
int weather_load(const char *path) {
    weather_free();
    lightning_reset();
    memset(s_sys, 0, sizeof(s_sys));
    s_have_last = 0;
    {   /* sine table, one turn in 128 steps (rotation by 2 pi / 128) */
        float x = 1, y = 0;
        for (int i = 0; i < 128; i++) {
            s_sine[i] = y;
            float nx = x * 0.99879546f - y * 0.049067674f, ny = x * 0.049067674f + y * 0.99879546f;
            x = nx; y = ny;
        }
    }
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    char m[4];
    uint32_t n = 0;
    if (fread(m, 1, 4, f) != 4 || memcmp(m, "NF5W", 4) || fread(&n, 4, 1, f) != 1 || n == 0 || n > 400) {
        fclose(f);
        return 0;
    }
    s_key = malloc(n * sizeof(WxKey));
    if (!s_key || fread(s_key, sizeof(WxKey), n, f) != n) {
        fclose(f);
        weather_free();
        return 0;
    }
    fclose(f);
    s_nkey = (int)n;
    return s_nkey;
}

static int wrapd(int d, int nn) {
    int half = nn / 2;
    if (d >= 1 && d > half) d -= nn;
    else if (d < 0 && d < -half) d += nn;
    if (d < 0) d += nn;
    return d;
}

void weather_at(int node, int nnodes, float *rain, float *snow) {   /* 0x45a560 key pair and weight */
    *rain = *snow = 0;
    int n = s_nkey;
    if (!n) return;
    int i = 0, nx = n < 2 ? 0 : 1;
    while (i + 1 < n) {
        if (s_key[i].node <= node && node < s_key[nx].node) break;
        i++;
        nx = i + 1 >= n ? 0 : i + 1;
    }
    float w = 1.0f;
    if (i != nx && s_key[nx].node != s_key[i].node && nnodes > 0) {
        int span = wrapd(s_key[nx].node - s_key[i].node, nnodes);
        int d = wrapd(node - s_key[i].node, nnodes);
        if (span) w = 1.0f - (float)d / (float)span;
    }
    *rain = w * s_key[i].rain + (1 - w) * s_key[nx].rain;
    *snow = w * s_key[i].snow + (1 - w) * s_key[nx].snow;
    s_light_now = w * s_key[i].light + (1 - w) * s_key[nx].light;
    /* world fog (0x45a6e0 / 0x45a800): density = lerp(value)^3; the colour is the pair's mix when the next key has
       fog too, else the current key's */
    float f = w * s_key[i].fog + (1 - w) * s_key[nx].fog;
    f = f * f * f;
    s_fog_d = 0;
    if (f > FOG_EPS) {
        uint32_t c = s_key[nx].fog > FOG_EPS ? lerp_argb(s_key[i].fogc, s_key[nx].fogc, w) : s_key[i].fogc;
        s_fog_d = f;
        s_fog_c = (c & 0xFF00FF00u) | ((c >> 16) & 0xFFu) | ((c & 0xFFu) << 16);   /* ARGB -> ABGR */
    }
}

/* lightning (0x45ccf0 / 0x45cd90): with the node's intensity >= 0.04 a flash starts with probability
   ticks x [1/30, 1/15, 1/10] (levels < 0.33, < 0.66, else; 64 Hz ticks) and lasts (1 + rand) x 60 ticks; its
   strength rand x [0.2, 0.1, 0.1] + [0.4, 0.3, 0.2]. The original draws a flash in the sky at a random bearing
   (0x45cef0, not decoded). Thunder: 10 % of the flashes (rand < 0.1) arm 0x4a8340: after 0x87 - [40, 80, 126][level]
   ticks of the 32 Hz audio tick (0x4a8380: 3.0 / 1.7 / 0.28 s) one of thunder_991..999 (0x3df + rand % 9) plays at
   full level; the third argument (rand x 65535) is taken as the pan here. Otherwise the frame is brightened (a double flicker at the
   start of the flash, approximation). */
static struct { int active; float t, end, amp; } s_fl;
static int s_nflash;
static struct { float wait; int k; float pan; } s_th = {-1, -1, 0};
static int s_nthunder;
int weather_thunders(void) { return s_nthunder; }
static void lightning_reset(void) { s_fl.active = 0; s_th.wait = -1; s_th.k = -1; s_nflash = s_nthunder = 0; }
int weather_thunder(float *pan) {
    if (s_th.wait >= 0 || s_th.k < 0) return -1;
    int k = s_th.k;
    s_th.k = -1;
    *pan = s_th.pan;
    s_nthunder++;
    return k;
}
int weather_flashes(void) { return s_nflash; }
static void lightning_step(float light, float ticks) {
    static const float chance[3] = {1.0f / 30.0f, 1.0f / 15.0f, 0.1f};
    static const float base[3] = {0.4f, 0.3f, 0.2f}, var[3] = {0.2f, 0.1f, 0.1f};
    s_fl.t += ticks;
    if (s_th.wait >= 0) s_th.wait -= ticks * 0.5f;   /* 32 Hz ticks */
    if (s_fl.active) {
        if (s_fl.t > s_fl.end) s_fl.active = 0;
        return;
    }
    if (light < 0.04f) return;
    int lv = light < 0.33f ? 0 : light < 0.66f ? 1 : 2;
    if (rnd() < ticks * chance[lv]) {
        s_fl.active = 1;
        s_nflash++;
        s_fl.t = 0;
        s_fl.end = (rnd() + 1.0f) * 60.0f;
        s_fl.amp = rnd() * var[lv] + base[lv];
        if (rnd() < 0.1f && s_th.wait < 0 && s_th.k < 0) {
            static const int lvl[3] = {40, 80, 126};
            s_th.wait = (float)(0x87 - lvl[lv]);
            s_th.k = (int)(rnd() * 9.0f) % 9;
            s_th.pan = rnd() * 2.0f - 1.0f;
        }
    }
}

float weather_flash(void) {
    if (!s_fl.active) return 0;
    float t = s_fl.t / 64.0f;   /* seconds into the flash */
    float f = t < 0.08f ? 1.0f : t < 0.16f ? 0.25f : t < 0.26f ? 0.8f : t < 0.8f ? 0.8f * (1.0f - (t - 0.26f) / 0.54f) : 0;
    return f * s_fl.amp;
}

int weather_particles(void) { return s_sys[0].n + s_sys[1].n; }

static void to_cam(const float r[3][3], const float v[3], float o[3]) {
    for (int k = 0; k < 3; k++) o[k] = r[k][0] * v[0] + r[k][1] * v[1] + r[k][2] * v[2];
}
static void to_world(const float r[3][3], const float p[3], float o[3]) {
    for (int k = 0; k < 3; k++) o[k] = r[0][k] * p[0] + r[1][k] * p[1] + r[2][k] * p[2];
}

/* 0x4567d0 + 0x456b00 + 0x457040 for one system */
static void sys_update(WxSys *s, const WxCfg *c, float intensity, float t, const float moved[3],
                       const float rows[3][3], const float last[3][3]) {
    if (s->intensity != intensity) {
        s->intensity = intensity;
        int tg = (int)(intensity * WX_FULL - 0.5f + 0.5f);
        s->target = tg < 3 ? 0 : tg > WX_MAX ? WX_MAX : tg;
    }
    if (s->n < s->target) {   /* new particles enter at the top, 20 per frame */
        int e = s->n + 20 < s->target ? s->n + 20 : s->target;
        for (int i = s->n; i < e; i++) { s->p[i][0] = rnd_in(c->x); s->p[i][1] = c->y[1]; s->p[i][2] = rnd_in(c->z); }
        s->n = e;
    } else if (s->n > s->target) s->n = s->target;
    if (!s->n) return;
    /* gusts */
    if (s->gust_t <= s->gust) {
        if (s->gust <= s->gust_t) {
            if (rnd() < t * 0.0015f) s->gust_t = 1.0f;
        } else {
            s->gust -= t * 0.0015f;
            if (s->gust < s->gust_t) s->gust = s->gust_t = 0;
        }
    } else {
        s->gust += t * 0.004f;
        if (s->gust_t < s->gust) s->gust_t = 0;
    }
    float calm = (1.0f - s->gust) * t, wv[3], shift[3];
    for (int k = 0; k < 3; k++) wv[k] = moved[k] + c->vel[k] * calm + (s->gust > 0 ? c->gust[k] * t * s->gust : 0);
    to_cam(rows, wv, shift);
    if (c->flutter)
        for (int k = 0; k < 8; k++) {
            s->phase[k] += t * 128.0f;
            int i = ((int)(s->phase[k] * 128.0f / 65536.0f)) & 127;
            float d = s_sine[i] - s->last_sine;
            s->off[k][0] = d * c->vel[0] * s->gust * 9.0f;
            s->off[k][1] = d;
            s->off[k][2] = d * c->vel[2] * s->gust * 9.0f;
            s->last_sine = s_sine[i];
        }
    int wrapped = 0;
    for (int i = 0; i < s->n; i++) {
        float w[3], p[3];
        to_world(last, s->p[i], w);
        to_cam(rows, w, p);
        for (int k = 0; k < 3; k++) p[k] += shift[k] + (c->flutter ? s->off[i & 7][k] : 0);
        int wr = 0;
        if (p[2] > c->z[1]) { p[2] = c->z[0]; p[0] = rnd_in(c->x); p[1] = rnd_in(c->y); wr = 1; }
        else if (p[2] < c->z[0]) { p[2] = c->z[1]; p[0] = rnd_in(c->x); p[1] = rnd_in(c->y); wr = 1; }
        if (p[0] > c->x[1]) { p[0] = c->x[0]; p[1] = rnd_in(c->y); p[2] = rnd_in(c->z); wr = 1; }
        else if (p[0] < c->x[0]) { p[0] = c->x[1]; p[1] = rnd_in(c->y); p[2] = rnd_in(c->z); wr = 1; }
        if (p[1] > c->y[1]) { p[1] = c->y[0] + 0.01f; p[0] = rnd_in(c->x); p[2] = rnd_in(c->z); wr = 1; }
        else if (p[1] < c->y[0]) { p[1] = c->y[1] - 0.01f; p[0] = rnd_in(c->x); p[2] = rnd_in(c->z); wr = 1; }
        wrapped += wr;
        memcpy(s->p[i], p, sizeof(p));
    }
    if (s->n > 20 && wrapped * 2 > s->n) sys_refill(s, c);   /* camera jump */
}

void weather_frame(int b, float dt, const float view[16], const float eye[3], const float org[3], int node,
                   int nnodes, uint32_t colour) {
    s_nv[b][0] = s_nv[b][1] = 0;
    if (!s_nkey) { s_fog_d = 0; return; }
    float in[2];
    weather_at(node, nnodes < 0 ? -nnodes - 1 : nnodes, &in[0], &in[1]);
    if (nnodes < 0) return;   /* particles off (the fog stays) */
    /* camera rows: right, up, forward (the view looks down -z) */
    float rows[3][3] = {{view[0], view[4], view[8]}, {view[1], view[5], view[9]}, {-view[2], -view[6], -view[10]}};
    float t = dt * 64.0f, moved[3] = {0, 0, 0};
    if (t > 10) t = 10;
    if (s_have_last)
        for (int k = 0; k < 3; k++) moved[k] = s_last_eye[k] - eye[k];
    else memcpy(s_last_rows, rows, sizeof(rows));
    if (t > 0) lightning_step(s_light_now, t);
    if (t > 0)
        for (int k = 0; k < 2; k++) sys_update(&s_sys[k], &k_cfg[k], in[k], t, moved, rows, s_last_rows);
    memcpy(s_last_rows, rows, sizeof(rows));
    memcpy(s_last_eye, eye, sizeof(s_last_eye));
    s_have_last = 1;
    /* 0x4565f0: triangles hanging along the world's down axis */
    Vert *v = s_v[b];
    int nv = 0;
    static const float down[3] = {0, -1, 0};
    float d[3];
    to_cam(rows, down, d);
    for (int k = 0; k < 2; k++) {
        const WxCfg *c = &k_cfg[k];
        const WxSys *s = &s_sys[k];
        float r[3] = {d[1] * c->w, -d[0] * c->w, 0}, u[3] = {d[0] * c->h, d[1] * c->h, d[2]};
        int first = nv;
        for (int i = 0; i < s->n && nv + 3 <= WX_VERTS; i++) {
            const float *p = s->p[i];
            float q[3][3];
            float uv[3][2];
            for (int j = 0; j < 3; j++) memcpy(q[j], p, sizeof(q[j]));
            if (!(i & 1)) {   /* P, P+R+U, P+U */
                for (int j = 0; j < 3; j++) { q[1][j] += r[j] + u[j]; q[2][j] += u[j]; }
                uv[0][0] = 0; uv[0][1] = 0; uv[1][0] = 1; uv[1][1] = 1; uv[2][0] = 0; uv[2][1] = 1;
            } else {          /* P, P+R, P+R+U */
                for (int j = 0; j < 3; j++) { q[1][j] += r[j]; q[2][j] += r[j] + u[j]; }
                uv[0][0] = 0; uv[0][1] = 0; uv[1][0] = 1; uv[1][1] = 0; uv[2][0] = 1; uv[2][1] = 1;
            }
            for (int j = 0; j < 3; j++) {
                float w[3];
                to_world(rows, q[j], w);
                Vert *o = &v[nv++];
                o->u = uv[j][0]; o->v = uv[j][1]; o->c = colour;
                o->x = eye[0] + w[0] - org[0]; o->y = eye[1] + w[1] - org[1]; o->z = eye[2] + w[2] - org[2];
            }
        }
        s_nv[b][k] = nv - first;
    }
    if (nv) sceKernelDcacheWritebackRange(v, nv * sizeof(Vert));
}

int weather_draw(int b, const float view_rebased[16]) {
    if (!s_nv[b][0] && !s_nv[b][1]) return 0;
    float id[16];
    mat_identity(id);
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)id);
    sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)view_rebased);
    sceGuDisable(GU_FOG);
    sceGuDisable(GU_CULL_FACE);
    sceGuDisable(GU_ALPHA_TEST);
    sceGuEnable(GU_BLEND);
    sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
    sceGuEnable(GU_DEPTH_TEST);
    sceGuDepthMask(GU_TRUE);   /* no depth writes */
    sceGuClutMode(GU_PSM_8888, 0, 0xff, 0);
    sceGuTexMode(GU_PSM_T8, 0, 0, 1);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
    sceGuTexFilter(GU_LINEAR, GU_LINEAR);
    sceGuTexWrap(GU_CLAMP, GU_CLAMP);
    int tris = 0, off = 0;
    for (int k = 0; k < 2; k++) {
        int n = s_nv[b][k];
        const TexRec *t = fx_tex(k_cfg[k].tex);
        if (n && t) {
            sceGuEnable(GU_TEXTURE_2D);
            sceGuClutLoad(32, t->pal);
            sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
            sceGuTexFlush();
            sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D, n,
                           NULL, s_v[b] + off);
            tris += n / 3;
        }
        off += n;
    }
    sceGuDepthMask(GU_FALSE);
    sceGuDisable(GU_BLEND);
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
    sceGuEnable(GU_FOG);
    return tris;
}
