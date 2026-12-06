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
#include "fe_game.h"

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
static FeImg s_disc, s_ring, s_car;   /* map: circlefull, circleoutline, radar car */
static FeImg s_place[9], s_pring;      /* finishing place digits 1..8 (congrats2..4), ring (congrats1) */    /* countdown 1, 2, 3: solid, outline */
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
    for (int i = 0; i < 9; i++) fe_img_free(&s_place[i]);
    fe_img_free(&s_pring);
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
    (void)mph;
    s_mph = g_disp[DISP_UNITS] == 1;
    mph = s_mph;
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
    /* congrats2: 7OL 6OL 5OL 4OL, congrats3: 8OL 1, congrats4: 2 3, congrats1: ring */
    img(&s_place[1], "congrats3", 1); img(&s_place[2], "congrats4", 0); img(&s_place[3], "congrats4", 1);
    img(&s_place[4], "congrats2", 3); img(&s_place[5], "congrats2", 2); img(&s_place[6], "congrats2", 1);
    img(&s_place[7], "congrats2", 0); img(&s_place[8], "congrats3", 0);
    img(&s_pring, "congrats1", 0);
    s_tach.fx = s_lay[6][0]; s_tach.fy = s_lay[6][1];
    s_speed.fx = s_lay[7][0]; s_speed.fy = s_lay[7][1];
    s_ready = 1;
}

/* one gauge: background disc, dial, needle at value (units), centre cap; returns the dial's centre and size */
static uint32_t s_alpha = 0xFF000000;
static void gauge(const Gauge *g, float value, float *cx, float *cy, float *size) {
    float S = SCR_H / 480.0f;                /* uniform scale keeps the dials round */
    float d = 128.0f * S;
    float x = g->fx * SCR_W, y = g->fy * SCR_H;
    if (x + d > SCR_W) x = SCR_W - d;
    fe_img_draw(&s_back, (int)x, (int)y, (int)d, (int)d, s_alpha | 0xFFFFFF);
    fe_img_draw(&g->dial, (int)x, (int)y, (int)d, (int)d, s_alpha | 0xFFFFFF);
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
int g_hud_mirror;   /* MIRROR: the map is mirrored too (0x4a4a70) */

static void draw_map(const HudInfo *h) {
    if (!h->path_xyz || h->npath < 2 || h->nmap < 1) return;
    float S = SCR_H / 480.0f, d = 128.0f * S, r = d * 0.5f;
    float x0 = s_lay[8][0] * SCR_W, y0 = s_lay[8][1] * SCR_H;
    if (y0 + d > SCR_H) y0 = SCR_H - d;
    /* Display.MapScale default, 25 %, 50 %, 75 %, 100 %: ranges are an assumption */
    static const float range[5] = {300, 1200, 600, 400, 300};
    float cx = x0 + r, cy = y0 + r, k = (r - 3) / range[g_disp[DISP_MAPSCALE] % 5];
    fe_img_draw(&s_disc, (int)x0, (int)y0, (int)d, (int)d, 0xA0FFFFFF);
    float yaw = g_disp[DISP_MAP] == 2 ? 0.0f : h->yaw;   /* static: world z up */
    float sy = sinf(yaw), cyw = cosf(yaw), px = h->map_x[0], pz = h->map_z[0];
    /* world -> map: forward (sin yaw, cos yaw) is up, right (-cos yaw, sin yaw) is right */
    float mir = g_hud_mirror ? -1.0f : 1.0f;
#define MAPX(wx, wz) (cx + mir * (((wx) - px) * -cyw + ((wz) - pz) * sy) * k)
#define MAPY(wx, wz) (cy - (((wx) - px) * sy + ((wz) - pz) * cyw) * k)
    /* the centre line as 2x2 dots every slice (6 m) */
    float r2 = (r - 3) * (r - 3);
    for (int i = 0; g_disp[DISP_MAP] != 3 && i < h->npath; i++) {   /* radar: cars only */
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
        if (yaw == h->yaw)
            fe_img_draw(&s_car, (int)cx - cw / 2, (int)cy - ch / 2, cw, ch, 0xFFFFFFFF);
        else {   /* static map: the car icon turns with the heading */
            float fx = -sinf(h->yaw - yaw) * mir, fy = -cosf(h->yaw - yaw), ex = -fy, ey = fx;
            float hw = cw * 0.5f, hh = ch * 0.5f;
            float q[8] = {cx + fx * hh - ex * hw, cy + fy * hh - ey * hw, cx + fx * hh + ex * hw, cy + fy * hh + ey * hw,
                          cx - fx * hh + ex * hw, cy - fy * hh + ey * hw, cx - fx * hh - ex * hw, cy - fy * hh - ey * hw};
            fe_img_quad(&s_car, q, 0xFFFFFFFF);
        }
    }
    fe_img_draw(&s_ring, (int)x0, (int)y0, (int)d, (int)d, 0xFFFFFFFF);
}

static void fmt_time(char *o, int n, float t) {
    int c = (int)(t * 100.0f + 0.5f);
    snprintf(o, n, "%d:%02d.%02d", c / 6000, (c / 100) % 60, c % 100);
}

static uint32_t text_col(void) {
    static const uint32_t c[3] = {0xFF00BBFF, 0xFF2020FF, 0xFF20FF20};   /* Display.DispCols amber, red, green */
    return c[g_disp[DISP_COLS] % 3];
}

/* damage display (Display.Damage): bars or percentages for the zones front, rear, left, right; the car icon
   variant shows the radar car tinted by the worst zone (the original's car icon pieces are not placed yet) */
static void draw_damage(const HudInfo *h, int x, int y) {
    static const char *zn[4] = {"F", "R", "L", "R"};
    int mode = g_disp[DISP_DAMAGE];
    char s[16];
    if (mode == 1) {
        float m = 0;
        for (int k = 0; k < 4; k++) if (h->dmg[k] > m) m = h->dmg[k];
        int g = (int)(255 * (1 - m)), r = (int)(255 * m);
        float S = SCR_H / 480.0f;
        fe_img_draw(&s_car, x, y, (int)(s_car.w * S), (int)(s_car.h * S), 0xFF000000u | (uint32_t)g << 8 | (uint32_t)r);
    } else if (mode == 2) {
        for (int k = 0; k < 4; k++) {
            fe_text(F7, x, y + k * 9, zn[k], 0xFFFFFFFF, 0);
            fe_rect(x + 8, y + k * 9 + 2, 40, 5, 0x80000000);
            fe_rect(x + 8, y + k * 9 + 2, (int)(40 * h->dmg[k]), 5, 0xFF2020FF);
        }
    } else if (mode == 3) {
        for (int k = 0; k < 4; k++) {
            snprintf(s, sizeof(s), "%s %d%%", zn[k], (int)(h->dmg[k] * 100 + 0.5f));
            fe_text(F7, x, y + k * 9, s, 0xFFFFFFFF, 0);
        }
    }
}

void hud_draw(const HudInfo *h) {
    if (!s_ready) hud_setup(NULL, 0, 0);
    fe_begin2d();
    s_alpha = g_disp[DISP_TRANSLUCENT] == 0 ? 0xC0000000u : 0xFF000000u;
    float cx, cy, d;
    char s[48];
    uint32_t tc = text_col();
    float sp = s_mph ? h->speed_kmh / 1.609344f : h->speed_kmh;
    const char *gear = h->gear < 0 ? "R" : h->gear == 0 ? "N" : NULL;
    char gbuf[12];
    if (!gear) { snprintf(gbuf, sizeof(gbuf), "%d", h->gear); gear = gbuf; }
    /* tachometer (units of 10 rpm) and speedometer: analog dials or digital readouts at the dial positions */
    if (g_disp[DISP_TACH] == 2) {
        gauge(&s_tach, h->rpm / 10.0f, &cx, &cy, &d);
        if (g_disp[DISP_GEAR]) fe_text(F10, (int)cx, (int)(cy + d * 0.22f), gear, tc, 1);
    } else {
        int x = (int)(s_tach.fx * SCR_W) + 36, y = (int)(s_tach.fy * SCR_H) + 30;
        if (g_disp[DISP_TACH] == 1) { snprintf(s, sizeof(s), "%d rpm", (int)h->rpm); fe_text(F8, x, y, s, tc, 1); }
        if (g_disp[DISP_GEAR]) fe_text(F14, x, y + 12, gear, tc, 1);
    }
    if (g_disp[DISP_SPEEDO] == 2) {
        gauge(&s_speed, sp, &cx, &cy, &d);
        snprintf(s, sizeof(s), "%d", (int)(sp + 0.5f));
        fe_text(F8, (int)cx, (int)(cy + d * 0.24f), s, 0xFFFFFFFF, 1);
    } else if (g_disp[DISP_SPEEDO] == 1) {
        int x = (int)(s_speed.fx * SCR_W) + 36, y = (int)(s_speed.fy * SCR_H) + 30;
        snprintf(s, sizeof(s), "%d", (int)(sp + 0.5f));
        fe_text(F14, x, y, s, tc, 1);
        fe_text(F7, x, y + 18, s_mph ? "mph" : "km/h", tc, 1);
    }
    if (g_disp[DISP_MAP]) draw_map(h);
    draw_damage(h, (int)(s_lay[8][0] * SCR_W) + 76, SCR_H - 40);
    /* position and opponent list, top left */
    int y = 4;
    if (h->ncars > 1) {
        snprintf(s, sizeof(s), "%d/%d", h->position, h->ncars);
        fe_text(F14, 6, y, s, 0xFFFFFFFF, 0);
        y += 20;
        if (g_disp[DISP_OPPLIST] && h->names)
            for (int p = 0; p < h->nrace && p < 8; p++) {
                int i = h->order[p];
                if (i < 0 || i >= MAX_CARS) continue;
                snprintf(s, sizeof(s), "%d %s", p + 1, h->names[i] ? h->names[i] : "");
                fe_text(F7, 6, y, s, i == 0 ? tc : 0xFFFFFFFF, 0);
                y += 9;
            }
    }
    /* race time at layout item 2, split reference (record / best / last lap) and record time below it */
    int tx = (int)(s_lay[2][0] * SCR_W), ty = (int)(s_lay[2][1] * SCR_H);
    char t[24];
    fmt_time(t, sizeof(t), h->race_time);
    fe_text(F8, tx, ty, t, 0xFFFFFFFF, 0);
    ty += 11;
    float ref = g_disp[DISP_SPLITS] == 1 ? h->record : g_disp[DISP_SPLITS] == 2 ? h->best : g_disp[DISP_SPLITS] == 3 ? h->last : 0;
    if (ref > 0) { fmt_time(t, sizeof(t), ref); fe_text(F7, tx, ty, t, tc, 0); ty += 9; }
    if (g_disp[DISP_RECORD] && h->record > 0) {
        fmt_time(t, sizeof(t), h->record);
        snprintf(s, sizeof(s), "R %s", t);
        fe_text(F7, tx, ty, s, 0xFFC0C0C0, 0);
    }
    /* Factory Driver: the time limit counting down (0x42a23d) and the cones knocked */
    if (h->mission) {
        ty += 9;
        if (h->limit > 0) {
            float left = h->limit_left > 0 ? h->limit_left : 0;
            fmt_time(t, sizeof(t), left);
            fe_text(F10, tx, ty, t, h->limit_left > 5 ? 0xFFFFFFFF : 0xFF2020FF, 0);
            ty += 14;
        }
        if (h->cone_limit >= 0 || h->cones) {
            if (h->cone_limit >= 0) snprintf(s, sizeof(s), "Cones %d / %d", h->cones, h->cone_limit);
            else snprintf(s, sizeof(s), "Cones %d", h->cones);
            fe_text(F8, tx, ty, s, h->cone_limit >= 0 && h->cones > h->cone_limit ? 0xFF2020FF : 0xFFFFFFFF, 0);
        }
    }
    /* finishing place: the original congrats digit in its ring */
    if (h->place_done >= 1 && h->place_done <= 8 && s_place[h->place_done].px) {
        float S = SCR_H / 480.0f * 1.3f;
        const FeImg *im = &s_place[h->place_done];
        int rw = (int)(s_pring.w * S), w = (int)(im->w * S), hh = (int)(im->h * S);
        int px = SCR_W / 2, py = SCR_H / 2 - 50;
        fe_img_draw(&s_pring, px - rw / 2, py - rw / 2, rw, rw, 0xFFFFFFFF);
        fe_img_draw(im, px - w / 2, py - hh / 2, w, hh, 0xFF00BBFF);
    }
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
