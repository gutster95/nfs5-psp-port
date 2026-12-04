/* Race HUD drawn by the GE as 2D sprites (no textures): rev bar, speed, gear, position, lap and race time as
 * seven-segment digits. Called between sceGuStart and sceGuFinish of the frame's main list, after the scene. */
#include <pspgu.h>
#include "game.h"

typedef struct { uint32_t c; int16_t x, y, z, pad; } SV;

static SV *s_v;
static int s_n, s_cap;

static void rect(int x, int y, int w, int h, uint32_t c) {
    if (s_n + 2 > s_cap) return;
    s_v[s_n].c = c; s_v[s_n].x = x; s_v[s_n].y = y; s_v[s_n].z = 0;
    s_v[s_n + 1].c = c; s_v[s_n + 1].x = x + w; s_v[s_n + 1].y = y + h; s_v[s_n + 1].z = 0;
    s_n += 2;
}

/* segments a b c d e f g */
static const uint8_t SEG[11] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F, 0x40 /* '-' */};

static void digit(int x, int y, int s, int d, uint32_t c) {
    int w = 5 * s, h = 9 * s, t = s;
    uint8_t m = d >= 0 && d <= 10 ? SEG[d] : 0;
    if (m & 0x01) rect(x + t, y, w - 2 * t, t, c);
    if (m & 0x02) rect(x + w - t, y + t, t, h / 2 - t, c);
    if (m & 0x04) rect(x + w - t, y + h / 2, t, h / 2 - t, c);
    if (m & 0x08) rect(x + t, y + h - t, w - 2 * t, t, c);
    if (m & 0x10) rect(x, y + h / 2, t, h / 2 - t, c);
    if (m & 0x20) rect(x, y + t, t, h / 2 - t, c);
    if (m & 0x40) rect(x + t, y + h / 2 - t / 2, w - 2 * t, t, c);
}

static int number(int x, int y, int s, int val, int mindig, uint32_t c) {
    char buf[8];
    int n = 0;
    if (val < 0) val = 0;
    do { buf[n++] = val % 10; val /= 10; } while (val && n < 8);
    while (n < mindig) buf[n++] = 0;
    for (int i = n - 1; i >= 0; i--) { digit(x, y, s, buf[i], c); x += 6 * s + s; }
    return x;
}

void hud_draw(const HudInfo *h) {
    s_cap = 600;
    s_v = sceGuGetMemory(s_cap * sizeof(SV));
    s_n = 0;
    const uint32_t white = 0xFFFFFFFF, dim = 0x80000000, amber = 0xFF20C0FF, red = 0xFF2020FF;

    /* panel bottom right */
    int px = SCR_W - 150, py = SCR_H - 58;
    rect(px - 6, py - 6, 156, 64, dim);
    /* rev bar: 24 segments, red above 90 % of the redline */
    int lit = (int)(h->rpm01 * 24.0f + 0.5f);
    for (int i = 0; i < 24; i++) {
        uint32_t c = i < lit ? (i >= 21 ? red : i >= 17 ? amber : white) : 0x60404040;
        rect(px + i * 6, py, 4, 8 + i / 3, c);
    }
    /* speed */
    int sp = (int)(h->speed_kmh + 0.5f);
    number(px, py + 22, 3, sp, 1, white);
    /* gear (- = reverse) */
    digit(px + 118, py + 22, 3, h->gear < 0 ? 10 : h->gear, amber);

    /* position and lap, top left below the debug lines */
    int x = 8, y = SCR_H - 50;
    rect(x - 4, y - 4, 100, 46, dim);
    x = number(x, y, 3, h->position, 1, white);
    rect(x, y + 22, 8, 3, white);   /* separator */
    number(x + 12, y + 10, 2, h->ncars, 1, white);
    number(70, y + 10, 2, h->lap, 1, amber);

    /* race time m ss.t */
    int t = (int)(h->race_time * 10.0f);
    int tx = SCR_W / 2 - 50, ty = SCR_H - 26;
    rect(tx - 4, ty - 4, 108, 26, dim);
    tx = number(tx, ty, 2, t / 600, 1, white);
    rect(tx, ty + 4, 2, 2, white); rect(tx, ty + 12, 2, 2, white);
    tx = number(tx + 6, ty, 2, (t / 10) % 60, 2, white);
    rect(tx, ty + 16, 2, 2, white);
    number(tx + 6, ty, 2, t % 10, 1, white);

    sceGuDisable(GU_DEPTH_TEST);
    sceGuDisable(GU_TEXTURE_2D);
    sceGuDisable(GU_FOG);
    sceGuDisable(GU_ALPHA_TEST);
    sceGuEnable(GU_BLEND);
    sceGuDrawArray(GU_SPRITES, GU_COLOR_8888 | GU_VERTEX_16BIT | GU_TRANSFORM_2D, s_n, 0, s_v);
    sceGuDisable(GU_BLEND);
    sceGuEnable(GU_ALPHA_TEST);
    sceGuEnable(GU_FOG);
    sceGuEnable(GU_DEPTH_TEST);
}
