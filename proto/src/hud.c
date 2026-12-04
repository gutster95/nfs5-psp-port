/* Race HUD with the original instruments (GameData/DashHud, converted by tools/hud_data.py into data/fe/hud):
 * analog tachometer and speedometer per car, chosen and calibrated by the car record (nfs5.car +0x300..+0x322, as
 * Porsche.exe passes them on as SPEEDOSTYLEKMH/MPH, NEEDLESTYLE, NEEDLEPIVOT, TACHSTYLE, TACH/SPEEDO STARTANGLE,
 * DEGREESPERUNIT, TOTALUNITS), placed by the default layout (savedata/XXhud1XX.hud, config 0: tach at the
 * fractions of item 6, speedo at item 7), needles built like the gauge constructor 0x4212a0.
 * The gear and digital speed inside the dials and the position/time placement are approximations: the original
 * item contents for those layout slots are not recovered yet.
 * Called between sceGuStart and sceGuFinish of the frame's main list, after the scene. */
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <pspgu.h>
#include "game.h"
#include "fe.h"

#define F10 0
#define F14 2
#define F7 4
#define F8 5

typedef struct {
    FeImg dial, needle, cap;
    float start, deg, total;   /* degrees, degrees per unit, units (km/h, mph or 10 rpm) */
    float fx, fy;              /* top-left as a screen fraction (640x480 layout) */
} Gauge;

static Gauge s_tach, s_speed;
static FeImg s_back;           /* circletach: dark disc behind each dial */
static FeImg s_count[3][2];
static FeImg s_disc, s_ring, s_car;   /* map: circlefull, circleoutline, radar car */    /* countdown 1, 2, 3: solid, outline */
static int s_ready, s_mph, s_pivot;
static float s_lay[11][2];

static int16_t rd16(const uint8_t *p) { return (int16_t)(p[0] | p[1] << 8); }

static void load_layout(void) {
    /* defaults = XXhud1XX.hud config 0, used if layout.txt is missing */
    static const float def[11][2] = {{0.867f, 0.925f}, {0.611f, 0.846f}, {0.667f, 0.069f}, {0, 0}, {0.784f, 0.002f},
                                     {0, 0}, {0.8f, 0.6396f}, {0.6f, 0.6646f}, {0, 0.7458f}, {0.195f, 0}, {0.289f, 0}};
    memcpy(s_lay, def, sizeof(s_lay));
    int n;
    char *t = fe_load_file("hud/layout.txt", &n);
    if (!t) return;
    int k = 0;
    for (char *l = strtok(t, "\n"); l && k < 11; l = strtok(NULL, "\n")) {
        float x, y;
        if (l[0] != '#' && sscanf(l, "%f %f", &x, &y) == 2) { s_lay[k][0] = x; s_lay[k][1] = y; k++; }
    }
    free(t);
}

static void free_all(void) {
    Gauge *g[2] = {&s_tach, &s_speed};
    for (int i = 0; i < 2; i++) { fe_img_free(&g[i]->dial); fe_img_free(&g[i]->needle); fe_img_free(&g[i]->cap); }
    fe_img_free(&s_back); fe_img_free(&s_disc); fe_img_free(&s_ring); fe_img_free(&s_car);
    for (int i = 0; i < 3; i++) { fe_img_free(&s_count[i][0]); fe_img_free(&s_count[i][1]); }
    s_ready = 0;
}

static void img(FeImg *im, const char *file, int n) {
    char rel[48];
    snprintf(rel, sizeof(rel), "hud/%s_%d.img", file, n);
    fe_img_load(im, rel);
}

void hud_setup(const uint8_t *car, int mph, int night) {
    free_all();
    load_layout();
    s_mph = mph;
    /* car record defaults: '50 356 (record 0) */
    static const int16_t def[19] = {0, 200, 0, -45, 1350, 18, 0, 100, 0, -44, 2702, 18, 1, 600, 0, -48, 500, 18, 0};
    int16_t v[19];
    for (int i = 0; i < 19; i++) v[i] = car ? rd16(car + 0x300 + 2 * i) : def[i];
    /* +0x300 kmh style, +0x302 total, +0x306 start, +0x308 deg*1000; +0x30c.. the same for mph;
       +0x318 tach style, +0x31a total, +0x31c needle style, +0x31e start, +0x320 deg*1000, +0x322 needle pivot */
    int so = mph ? 6 : 0;
    static const char *speed_files[4] = {"speedk", "speedkn", "speedm", "speedmn"};
    img(&s_speed.dial, speed_files[(night ? 1 : 0) + (mph ? 2 : 0)], v[so + 0]);
    s_speed.total = v[so + 1]; s_speed.start = v[so + 3]; s_speed.deg = v[so + 4] * 0.001f;
    img(&s_tach.dial, night ? "tachn" : "tach", v[12]);
    s_tach.total = v[13]; s_tach.start = v[15]; s_tach.deg = v[16] * 0.001f;
    int ns = v[14] >= 0 && v[14] < 5 ? v[14] : 0;
    img(&s_tach.needle, night ? "needlen" : "needle", ns);
    img(&s_tach.cap, night ? "needlen" : "needle", 5);
    img(&s_speed.needle, night ? "needle2n" : "needle2", ns);
    img(&s_speed.cap, night ? "needle2n" : "needle2", 5);
    s_pivot = v[17];
    img(&s_back, "circletach", 0);
    img(&s_disc, "circlefull", 0);
    img(&s_ring, "circleoutline", 0);
    img(&s_car, "radar", 0);
    /* 321go: 2Sol 3Sol 3OL 2OL, 321go2: 1Sol 1OL */
    img(&s_count[0][0], "321go2", 0); img(&s_count[0][1], "321go2", 1);
    img(&s_count[1][0], "321go", 0);  img(&s_count[1][1], "321go", 3);
    img(&s_count[2][0], "321go", 1);  img(&s_count[2][1], "321go", 2);
    s_tach.fx = s_lay[6][0]; s_tach.fy = s_lay[6][1];
    s_speed.fx = s_lay[7][0]; s_speed.fy = s_lay[7][1];
    s_ready = 1;
}

/* one gauge: background disc, dial, needle at value (units), centre cap; returns the dial's centre and size */
static void gauge(const Gauge *g, float value, float *cx, float *cy, float *size) {
    float S = SCR_H / 480.0f;                /* uniform scale keeps the dials round */
    float d = 128.0f * S;
    float x = g->fx * SCR_W, y = g->fy * SCR_H;
    if (x + d > SCR_W) x = SCR_W - d;
    fe_img_draw(&s_back, (int)x, (int)y, (int)d, (int)d, 0xFFFFFFFF);
    fe_img_draw(&g->dial, (int)x, (int)y, (int)d, (int)d, 0xFFFFFFFF);
    float c_x = x + d * 0.5f, c_y = y + d * 0.5f;
    if (value < 0) value = 0;
    if (value > g->total) value = g->total;
    /* 0x4212a0: angle = (start + i * degrees per unit) * 3.14 / 180; the needle points along -(cos a, sin a)
       in screen space (y down), its image tip first */
    float a = (g->start + value * g->deg) * 3.14f / 180.0f;
    float dx = -cosf(a), dy = -sinf(a);
    const FeImg *n = &g->needle;
    if (n->px) {
        float len = n->h * S, half = (n->w + 1) / 2 * S, piv = s_pivot * S;
        float tx = c_x + dx * (len - piv), ty = c_y + dy * (len - piv);
        float bx = c_x - dx * piv, by = c_y - dy * piv;
        float px = -dy * half, py = dx * half;
        float q[8] = {tx - px, ty - py, tx + px, ty + py, bx + px, by + py, bx - px, by - py};
        fe_img_quad(n, q, 0xFFFFFFFF);
    }
    if (g->cap.px) {
        float cs = g->cap.w * S;
        fe_img_draw(&g->cap, (int)(c_x - cs / 2), (int)(c_y - cs / 2), (int)cs, (int)cs, 0xFFFFFFFF);
    }
    *cx = c_x; *cy = c_y; *size = d;
}


/* circular map at layout item 8 (bottom left, 128x128 at 640x480): the centre line around the player, heading up,
   the other cars as dots. The range is an assumption (the original's scale is not recovered). */
#define MAP_RANGE 300.0f
static void draw_map(const HudInfo *h) {
    if (!h->path_xyz || h->npath < 2 || h->nmap < 1) return;
    float S = SCR_H / 480.0f, d = 128.0f * S, r = d * 0.5f;
    float x0 = s_lay[8][0] * SCR_W, y0 = s_lay[8][1] * SCR_H;
    if (y0 + d > SCR_H) y0 = SCR_H - d;
    float cx = x0 + r, cy = y0 + r, k = (r - 3) / MAP_RANGE;
    fe_img_draw(&s_disc, (int)x0, (int)y0, (int)d, (int)d, 0xA0FFFFFF);
    float sy = sinf(h->yaw), cyw = cosf(h->yaw), px = h->map_x[0], pz = h->map_z[0];
    /* world -> map: forward (sin yaw, cos yaw) is up, right (-cos yaw, sin yaw) is right */
#define MAPX(wx, wz) (cx + (((wx) - px) * -cyw + ((wz) - pz) * sy) * k)
#define MAPY(wx, wz) (cy - (((wx) - px) * sy + ((wz) - pz) * cyw) * k)
    /* the centre line as 2x2 dots every slice (6 m) */
    float r2 = (r - 3) * (r - 3);
    for (int i = 0; i < h->npath; i++) {
        const float *a = h->path_xyz + i * h->path_stride;
        float ax = MAPX(a[0], a[2]), ay = MAPY(a[0], a[2]);
        if ((ax - cx) * (ax - cx) + (ay - cy) * (ay - cy) > r2) continue;
        fe_rect((int)ax, (int)ay, 2, 2, 0xFF303030);
    }
    for (int i = 1; i < h->nmap; i++) {
        float mx = MAPX(h->map_x[i], h->map_z[i]), my = MAPY(h->map_x[i], h->map_z[i]);
        if ((mx - cx) * (mx - cx) + (my - cy) * (my - cy) > r2) continue;
        fe_rect((int)mx - 1, (int)my - 1, 3, 3, 0xFF0000E0);
    }
#undef MAPX
#undef MAPY
    if (s_car.px) {
        int cw = (int)(s_car.w * S * 0.35f), ch = (int)(s_car.h * S * 0.35f);
        fe_img_draw(&s_car, (int)cx - cw / 2, (int)cy - ch / 2, cw, ch, 0xFFFFFFFF);
    }
    fe_img_draw(&s_ring, (int)x0, (int)y0, (int)d, (int)d, 0xFFFFFFFF);
}

static void fmt_time(char *o, int n, float t) {
    int c = (int)(t * 100.0f + 0.5f);
    snprintf(o, n, "%d:%02d.%02d", c / 6000, (c / 100) % 60, c % 100);
}

void hud_draw(const HudInfo *h) {
    if (!s_ready) hud_setup(NULL, 0, 0);
    fe_begin2d();
    float cx, cy, d;
    char s[32];
    /* tachometer: units of 10 rpm */
    gauge(&s_tach, h->rpm / 10.0f, &cx, &cy, &d);
    if (h->gear < 0) snprintf(s, sizeof(s), "R");
    else if (h->gear == 0) snprintf(s, sizeof(s), "N");
    else snprintf(s, sizeof(s), "%d", h->gear);
    fe_text(F10, (int)cx, (int)(cy + d * 0.22f), s, 0xFF00BBFF, 1);
    /* speedometer */
    float sp = s_mph ? h->speed_kmh / 1.609344f : h->speed_kmh;
    gauge(&s_speed, sp, &cx, &cy, &d);
    snprintf(s, sizeof(s), "%d", (int)(sp + 0.5f));
    fe_text(F8, (int)cx, (int)(cy + d * 0.24f), s, 0xFFFFFFFF, 1);
    draw_map(h);
    /* position, top left; race time at layout item 2 */
    if (h->ncars > 1) {
        snprintf(s, sizeof(s), "%d/%d", h->position, h->ncars);
        fe_text(F14, 6, 4, s, 0xFFFFFFFF, 0);
    }
    fmt_time(s, sizeof(s), h->race_time);
    fe_text(F8, (int)(s_lay[2][0] * SCR_W), (int)(s_lay[2][1] * SCR_H), s, 0xFFFFFFFF, 0);
    fe_end2d();
}

/* countdown digit 3, 2, 1 (t = seconds left, 0..3), centred, fading out within each second */
void hud_countdown(float t) {
    int k = (int)t;
    if (k < 0 || k > 2 || !s_ready) return;
    float f = t - k;                         /* 1 -> 0 within the second */
    float S = SCR_H / 480.0f * 1.6f;
    uint32_t a = (uint32_t)(255 * (f > 0.25f ? 1.0f : f / 0.25f)) << 24;
    for (int l = 0; l < 2; l++) {
        const FeImg *im = &s_count[k][l];
        if (!im->px) continue;
        int w = (int)(im->w * S), hh = (int)(im->h * S);
        fe_img_draw(im, SCR_W / 2 - w / 2, SCR_H / 2 - 40 - hh / 2, w, hh, a | (l ? 0xFFFFFF : 0x00BBFF));
    }
}
