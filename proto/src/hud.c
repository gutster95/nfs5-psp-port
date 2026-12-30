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
static FeImg s_dpc[7];                /* damage silhouette: car.fsh C1..C6, CarN */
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

static float s_ck[6] = {-45, 1.35f, 200, -48, 0.5f, 600};   /* start, degrees per unit, units: km/h dial, tach */

void hud_gauge_angles(float kmh, float rpm, float out[2]) {
    float v[2] = {kmh, rpm * 0.1f};
    for (int k = 0; k < 2; k++) {
        const float *g = &s_ck[3 * k];
        float x = v[k] < 0 ? 0 : v[k] > g[2] ? g[2] : v[k];
        out[k] = g[0] + x * g[1];
    }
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
    /* cockpit needles: the car's own km/h dial */
    s_ck[0] = v[3]; s_ck[1] = v[4] * 0.001f; s_ck[2] = v[1];
    s_ck[3] = v[15]; s_ck[4] = v[16] * 0.001f; s_ck[5] = v[13];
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
    for (int k = 0; k < 7; k++) img(&s_dpc[k], "car", k);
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
    /* port: the layout's 0.2 screen widths between the dials leave a 24 px gap at 480x272 (the dials are 72 px, not
       the PC's 128 of 640): the speedometer moves in next to the tachometer (user wish 2026-12-12) */
    if (s_speed.fx < s_tach.fx) s_speed.fx = s_tach.fx - (128.0f * SCR_H / 480.0f + 4.0f) / SCR_W;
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
    /* the original's square map (PC screenshot): dark box with a grid, the track white, bottom left */
    float S = SCR_H / 480.0f, d = 64.0f, r = d * 0.5f;
    float x0 = 0, y0 = SCR_H - d;
    /* Display.MapScale default, 25 %, 50 %, 75 %, 100 %: ranges are an assumption */
    static const float range[5] = {300, 1200, 600, 400, 300};
    float cx = x0 + r, cy = y0 + r, k = (r - 3) / range[g_disp[DISP_MAPSCALE] % 5];
    fe_rect((int)x0, (int)y0, (int)d, (int)d, 0xA0000000);
    for (int g = 1; g < 6; g++) {
        int o = (int)(d * g / 6);
        fe_rect((int)x0 + o, (int)y0, 1, (int)d, 0x40FFFFFF);
        fe_rect((int)x0, (int)y0 + o, (int)d, 1, 0x40FFFFFF);
    }
    float yaw = g_disp[DISP_MAP] == 2 ? 0.0f : h->yaw;   /* static: world z up */
    float sy = sinf(yaw), cyw = cosf(yaw), px = h->map_x[0], pz = h->map_z[0];
    /* world -> map: forward (sin yaw, cos yaw) is up, right (-cos yaw, sin yaw) is right */
    float mir = g_hud_mirror ? -1.0f : 1.0f;
#define MAPX(wx, wz) (cx + mir * (((wx) - px) * -cyw + ((wz) - pz) * sy) * k)
#define MAPY(wx, wz) (cy - (((wx) - px) * sy + ((wz) - pz) * cyw) * k)
    /* the centre line as 2x2 dots every slice (6 m) */
    float r2 = 1e9f;
#define INSIDE(ax, ay) ((ax) >= x0 + 1 && (ax) < x0 + d - 2 && (ay) >= y0 + 1 && (ay) < y0 + d - 2)
    for (int i = 0; g_disp[DISP_MAP] != 3 && i < h->npath; i++) {   /* radar: cars only */
        const float *a = h->path_xyz + i * h->path_stride;
        float ax = MAPX(a[0], a[2]), ay = MAPY(a[0], a[2]);
        if (!INSIDE(ax, ay)) continue;
        fe_rect((int)ax, (int)ay, 2, 2, 0xFFFFFFFF);
    }
    for (int i = 1; i < h->nmap; i++) {
        float mx = MAPX(h->map_x[i], h->map_z[i]), my = MAPY(h->map_x[i], h->map_z[i]);
        if (!INSIDE(mx, my)) continue;
        fe_rect((int)mx - 1, (int)my - 1, 3, 3, h->col[i] ? h->col[i] : 0xFF0000E0);
    }
#undef MAPX
#undef MAPY
#undef INSIDE
    (void)r2;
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
}

static void fmt_time(char *o, int n, float t) {
    int c = (int)(t * 100.0f + 0.5f);
    snprintf(o, n, "%d:%02d.%02d", c / 6000, (c / 100) % 60, c % 100);
}

static uint32_t text_col(void) {
    static const uint32_t c[3] = {0xFF00BBFF, 0xFF2020FF, 0xFF20FF20};   /* Display.DispCols amber, red, green */
    return c[g_disp[DISP_COLS] % 3];
}

/* ---- panels as in the original (PC screenshot): translucent dark boxes, the value in amber, a white label on
   a darker strip below it. Sizes are the PC's at about half scale. ---- */
#define HUD_STR 100000
#define PANEL_BG 0x90000000u
#define LABEL_BG 0xC0101010u
static const char *hs(int id) { return fe_str(HUD_STR + id); }

/* a value over its label (record, time, gear): w x 17 */
static void value_box(int x, int y, int w, const char *value, int label, uint32_t vc) {
    fe_rect(x, y, w, 10, PANEL_BG);
    fe_text(F8, x + w - 3, y, value, vc, 2);
    fe_rect(x, y + 10, w, 7, LABEL_BG);
    fe_text(F7, x + 2, y + 9, hs(label), 0xFFFFFFFF, 0);
}

/* damage silhouette (HGraphicDamage 0x4229d0 layout, 0x422470 update): a top view of the car, front left, built
   from the car.fsh pieces at fixed pixel offsets from the outline CarN (120 x 27 = the right half); the pieces
   C4/C5/C6 and the outline are drawn again flipped below (0x423c70 mode 1: shifted by 2 (27 - y) - h - 1, the
   outline by 27 - 1) for the left side. Each piece takes the colour of its zone: level = (int)(damage / 10),
   0 = 0x55058228, 1..10 from the table 0x42218c.. (green -> yellow -> red, alpha 0xaa); outline 0xcc000000. */
static void draw_silhouette(const float zd[9], float x0, float y0, float sc) {
    static const uint32_t lvl[11] = {0x55058228, 0xaa058228, 0xaa02912d, 0xaa009b32, 0xaaffe100, 0xaaffcd05,
                                     0xaaffb405, 0xaaffa005, 0xaadc6e05, 0xaadc4605, 0xaadc1905};
    /* piece (car.fsh index), offset, zone of the upper copy, zone of the flipped copy (-1 none) */
    static const struct { int8_t img, x, y, z0, z1; } pc[6] = {
        {3, 2, 2, 2, 0}, {0, 1, 5, 1, -1}, {4, 54, 1, 3, 7}, {5, 95, 4, 4, 6}, {2, 110, 17, 5, -1}, {1, 64, 9, 8, -1}};
    int opaque = s_alpha == 0xFF000000u;
    for (int i = 0; i <= 6; i++) {
        const FeImg *im = i < 6 ? &s_dpc[(int)pc[i].img] : &s_dpc[6];
        if (!im->px) continue;
        int px = i < 6 ? pc[i].x : 0, py = i < 6 ? pc[i].y : 0;
        for (int f = 0; f < 2; f++) {
            uint32_t argb;
            if (i < 6) {
                int z = f ? pc[i].z1 : pc[i].z0;
                if (z < 0) break;
                int l = (int)(zd[z] / 10.0f);
                argb = lvl[l < 0 ? 0 : l > 10 ? 10 : l];
            } else argb = 0xcc000000u;
            if (opaque) argb |= 0xFF000000u;
            uint32_t abgr = (argb & 0xFF00FF00u) | (argb >> 16 & 0xFF) | (argb & 0xFF) << 16;
            float y = (float)py;
            if (f) y += (i < 6 ? 2 * (27 - py) - im->h : 27) - 1;
            float l = x0 + px * sc, r = l + im->w * sc, t = y0 + y * sc, b = t + im->h * sc;
            float q[8] = {l, t, r, t, r, b, l, b};
            if (f) { q[1] = q[3] = b; q[5] = q[7] = t; }   /* flipped vertically */
            fe_img_quad(im, q, abgr);
        }
    }
}

/* damage display (Display.Damage): bars or percentages for the zones front, rear, left, right; the car icon
   variant is the original's silhouette coloured per zone over a legend bar */
static void draw_damage(const HudInfo *h, int x, int y) {
    static const char *zn[4] = {"F", "R", "L", "R"};
    int mode = g_disp[DISP_DAMAGE];
    char s[16];
    if (mode == 1) {   /* the original's panel: car silhouette, legend bar green -> yellow -> red, label */
        float m = 0;
        for (int k = 0; k < 4; k++) if (h->dmg[k] > m) m = h->dmg[k];
        const int w = 62, hh = 52;
        fe_rect(x, y, w, hh - 7, PANEL_BG);
        if (s_dpc[6].px) draw_silhouette(h->zdmg, x + 1, y + 1, 0.5f);
        else if (s_car.px) {   /* no silhouette data: radar car tinted by the worst zone */
            int r = m < 0.5f ? (int)(510 * m) : 255, g = m < 0.5f ? 200 : (int)(200 * (1 - m) * 2);
            float cx = x + w * 0.5f, cy = y + 15, hl = 26, hw = 11;
            float q[8] = {cx - hl, cy + hw, cx - hl, cy - hw, cx + hl, cy - hw, cx + hl, cy + hw};
            fe_img_quad(&s_car, q, 0xFF000000u | (uint32_t)g << 8 | (uint32_t)r);
        }
        for (int i = 0; i < w - 6; i++) {   /* legend: green -> yellow -> red */
            float f = (float)i / (w - 7);
            int lr = f < 0.5f ? (int)(510 * f) : 255, lg = f < 0.5f ? 200 : (int)(400 * (1 - f));
            fe_rect(x + 3 + i, y + 37, 1, 3, 0xFF000000u | (uint32_t)lg << 8 | (uint32_t)lr);
        }
        fe_rect(x + 3 + (int)(m * (w - 7)), y + 35, 1, 7, 0xFFFFFFFF);
        fe_text(F7, x + 2, y + 28, "0%", text_col(), 0);
        fe_text(F7, x + w - 2, y + 28, "100%", text_col(), 2);
        fe_rect(x, y + hh - 7, w, 7, LABEL_BG);
        fe_text(F7, x + 2, y + hh - 8, hs(12), 0xFFFFFFFF, 0);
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
    } else {
        int x = (int)(s_tach.fx * SCR_W) + 36, y = (int)(s_tach.fy * SCR_H) + 30;
        if (g_disp[DISP_TACH] == 1) { snprintf(s, sizeof(s), "%d rpm", (int)h->rpm); fe_text(F8, x, y, s, tc, 1); }
    }
    if (g_disp[DISP_SPEEDO] == 2) {
        gauge(&s_speed, sp, &cx, &cy, &d);
    } else if (g_disp[DISP_SPEEDO] == 1) {
        int x = (int)(s_speed.fx * SCR_W) + 36, y = (int)(s_speed.fy * SCR_H) + 30;
        snprintf(s, sizeof(s), "%d", (int)(sp + 0.5f));
        fe_text(F14, x, y, s, tc, 1);
        fe_text(F7, x, y + 18, s_mph ? "mph" : "km/h", tc, 1);
    }
    if (g_disp[DISP_MAP]) draw_map(h);
    draw_damage(h, 0, 0);
    /* top right: the opponent list (colour, name, metres ahead of the player) with the position row, and left of
       it the record and race time boxes */
    const int lw = 74, lx = SCR_W - lw;
    int y = 0;
    if (h->ncars > 1) {
        if (g_disp[DISP_OPPLIST] && h->names)
            for (int p = 0; p < h->nrace && p < 8; p++) {
                int i = h->order[p];
                if (i < 0 || i >= MAX_CARS) continue;
                fe_rect(lx, y, lw, 8, PANEL_BG);
                fe_rect(lx + 2, y + 2, 4, 4, h->col[i]);
                fe_text(F7, lx + 8, y - 1, h->names[i] ? h->names[i] : "", i == 0 ? tc : 0xFFFFFFFF, 0);
                if (i == 0) snprintf(s, sizeof(s), "-----");
                else {   /* seconds ahead (+) / behind (-) of the player; minutes past 60 s */
                    float g = h->gap[i], a = fabsf(g);
                    if (a < 60) snprintf(s, sizeof(s), "%c%d.%d", g >= 0 ? '+' : '-', (int)a, (int)(a * 10) % 10);
                    else snprintf(s, sizeof(s), "%c%d:%02d", g >= 0 ? '+' : '-', (int)a / 60, (int)a % 60);
                }
                fe_text(F7, SCR_W - 2, y - 1, s, tc, 2);
                y += 8;
            }
        fe_rect(lx, y, lw, 11, LABEL_BG);
        fe_text(F7, lx + 2, y + 1, hs(17), 0xFFFFFFFF, 0);
        snprintf(s, sizeof(s), "%d/%d", h->position, h->ncars);
        fe_text(F8, SCR_W - 2, y, s, tc, 2);
        y += 11;
    }
    if (h->nlaps > 0) {   /* circuits: the lap, then the last and best lap (unless Display.Splits shows them) */
        fe_rect(lx, y, lw, 11, LABEL_BG);
        fe_text(F7, lx + 2, y + 1, hs(19), 0xFFFFFFFF, 0);
        snprintf(s, sizeof(s), "%d/%d", h->lap, h->nlaps);
        fe_text(F8, SCR_W - 2, y, s, tc, 2);
        y += 11;
        for (int k = 0; k < 2; k++) {
            float v = k ? h->best : h->last;
            if (v <= 0 || g_disp[DISP_SPLITS] == (k ? 2 : 3)) continue;
            char lt[24];
            fmt_time(lt, sizeof(lt), v);
            fe_rect(lx, y, lw, 9, PANEL_BG);
            fe_text(F7, lx + 2, y, hs(k ? 23 : 24), 0xFFFFFFFF, 0);
            fe_text(F7, SCR_W - 2, y, lt, tc, 2);
            y += 9;
        }
    }
    /* the boxes as wide as a time ("10:00.00") plus a margin: at 39 px the values ran out on the left (PSP photo) */
    int bw = fe_text_width(F8, "10:00.00") + 6;
    if (bw < 39) bw = 39;
    int tx = lx - 1 - bw, ty = 0;
    char t[24];
    if (g_disp[DISP_RECORD] && h->record > 0) {
        fmt_time(t, sizeof(t), h->record);
        value_box(tx, ty, bw, t, 21, tc);
        ty += 18;
    }
    float ref = g_disp[DISP_SPLITS] == 1 ? 0 : g_disp[DISP_SPLITS] == 2 ? h->best : g_disp[DISP_SPLITS] == 3 ? h->last : 0;
    if (ref > 0) {   /* best / last lap */
        fmt_time(t, sizeof(t), ref);
        value_box(tx, ty, bw, t, g_disp[DISP_SPLITS] == 2 ? 23 : 24, tc);
        ty += 18;
    }
    fmt_time(t, sizeof(t), h->race_time);
    value_box(tx, ty, bw, t, 18, tc);
    ty += 18;
    /* bottom right: the gear box */
    if (g_disp[DISP_GEAR]) value_box(SCR_W - 34, SCR_H - 17, 34, gear, 10, tc);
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
