/* Porsche Chronicle: timeline per model family (Chronicle.Year = 1948 + slider, family buttons 356/911/914/924/
 * RACEMODEL as 0x506d90: race, 911, 356, 924, 914 = letters "CBADE"), the year's beauty shots (p) and print media
 * (m) from FEData/Chron/<t><F><yy><n><p>.fsh (0x5074a0), shown in the main box as their icons and opened in
 * chroniclepicture / chroniclemedia. Data: tools/fe_data.py build_chronicle -> fe/chron. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fe.h"
#include "fe_game.h"

#define MAXN 400
#define F7 4   /* univers7b, as fe.c */
#define MAXI 24
static char s_name[MAXN][8];
static int s_n = -1;
static int s_fam = 2, s_year = 1948;   /* 356 lineage first */
static int s_item[MAXI], s_nitem, s_sel, s_view = -1;   /* items of the year: indices into s_name */
static FeImg s_icon[MAXI], s_pic;
static int s_icon_year = -1, s_icon_fam = -1, s_pic_idx = -1;
static const char FAM[5] = {'c', 'b', 'a', 'd', 'e'};

int chronicle_family(void) { return s_fam; }

static void index_load(void) {
    if (s_n >= 0) return;
    s_n = 0;
    int n = 0;
    char *t = fg_load("chron/index.txt", &n);
    if (!t) return;
    for (int i = 0; i < n && s_n < MAXN;) {
        int j = i;
        while (j < n && t[j] != '\n' && t[j] != '\r') j++;
        if (j - i == 6) { memcpy(s_name[s_n], t + i, 6); s_name[s_n][6] = 0; s_n++; }
        i = j + 1;
    }
    free(t);
}

static int name_year(const char *nm) { int y = (nm[2] - '0') * 10 + (nm[3] - '0'); return y < 48 ? 2000 + y : 1900 + y; }

/* the year's items of the family: beauty shots first, then print media, each by number and page */
static void items_build(void) {
    index_load();
    if (s_icon_year == s_year && s_icon_fam == s_fam) return;
    for (int k = 0; k < MAXI; k++) fe_img_free(&s_icon[k]);
    s_nitem = 0;
    for (int t = 0; t < 2; t++)
        for (int i = 0; i < s_n && s_nitem < MAXI; i++) {
            const char *nm = s_name[i];
            if (nm[0] != (t ? 'm' : 'p') || nm[1] != FAM[s_fam] || name_year(nm) != s_year) continue;
            s_item[s_nitem] = i;
            char rel[48];
            snprintf(rel, sizeof(rel), "chron/%s_i.img", nm);
            fe_img_load(&s_icon[s_nitem], rel);
            s_nitem++;
        }
    s_icon_year = s_year;
    s_icon_fam = s_fam;
    if (s_sel >= s_nitem) s_sel = 0;
}

static int first_year(int fam) {
    index_load();
    int y = 2001;
    for (int i = 0; i < s_n; i++)
        if (s_name[i][1] == FAM[fam] && name_year(s_name[i]) < y) y = name_year(s_name[i]);
    return y > 2000 ? 1948 : y;
}

int chronicle_text(const char *acc, char *o, int n) {
    if (!strncmp(acc, "Chronicle.Year", 14)) { snprintf(o, n, "%d", s_year); return 1; }
    return 0;
}

int chronicle_step(const char *acc, int d) {
    if (!strncmp(acc, "Chronicle.Year", 14)) {
        s_year += d;
        if (s_year < 1948) s_year = 1948;
        if (s_year > 2000) s_year = 2000;
        s_sel = 0;
        return 1;
    }
    if (!strcmp(acc, "Chronicle.Item")) {
        items_build();
        if (s_nitem) s_sel = (s_sel + d + s_nitem) % s_nitem;
        return 1;
    }
    return 0;
}

static void open_item(int k) {
    items_build();
    if (k < 0 || k >= s_nitem) return;
    s_view = s_item[k];
    s_sel = k;
}

int chronicle_callback(const char *cb) {
    static const char *fam[5] = {"RACEMODEL", "911", "356", "924", "914"};
    for (int f = 0; f < 5; f++)
        if (!strcmp(cb, fam[f])) { s_fam = f; s_year = first_year(f); s_sel = 0; return -1; }
    if (!strcmp(cb, "CHRONICLEOPEN")) {
        items_build();
        if (!s_nitem) return -1;
        open_item(s_sel);
        fe_goto(s_name[s_view][0] == 'm' ? "chroniclemedia" : "chroniclepicture");
        return -1;
    }
    if (!strncmp(cb, "CHRONICON", 9)) {   /* viewer icons: the year's other items of the same kind */
        int k = atoi(cb + 9), m = 0;
        items_build();
        char t = s_view >= 0 ? s_name[s_view][0] : 'p';
        for (int i = 0; i < s_nitem; i++)
            if (s_name[s_item[i]][0] == t && m++ == k) { open_item(i); break; }
        return -1;
    }
    return CB_UNKNOWN;
}

int chronicle_draw_ctl(const FeCtl *c, int focused) {
    char buf[16];
    switch (c->type) {
    case CT_CHRONSLIDER: {
        int y = c->y + c->h / 2;
        fe_rect(c->x, y - 1, c->w, 2, 0xFF808080);
        int kx = c->x + (s_year - 1948) * (c->w - 6) / 52;
        fe_rect(kx, c->y, 6, c->h, focused ? 0xFF00BBFF : 0xFFFFFFFF);
        snprintf(buf, sizeof(buf), "%d", s_year);
        fe_text(F7, kx + 3, c->y - 9, buf, 0xFFFFFFFF, 1);
        return 1;
    }
    case CT_CHRONBOX: {
        items_build();
        /* rows as the labels: beauty shots (y 239 of 175..335), print media (y 303) */
        int col[2] = {0, 0};
        for (int i = 0; i < s_nitem; i++) {
            int t = s_name[s_item[i]][0] == 'm';
            /* the background has five icon slots per row, 68 px apart */
            int x = c->x + c->w * 18 / 342 + col[t]++ * c->w * 68 / 342, y = c->y + c->h * (t ? 124 : 60) / 160;
            if (s_icon[i].px) fe_img_draw(&s_icon[i], x, y, 31, 14, 0xFFFFFFFF);
            else fe_rect(x, y, 31, 14, 0xFF404040);
            if (focused && i == s_sel) {
                fe_rect(x - 2, y - 2, 35, 1, 0xFF00BBFF); fe_rect(x - 2, y + 15, 35, 1, 0xFF00BBFF);
                fe_rect(x - 2, y - 2, 1, 18, 0xFF00BBFF); fe_rect(x + 32, y - 2, 1, 18, 0xFF00BBFF);
            }
        }
        if (!s_nitem) fe_text(F7, c->x + c->w / 2, c->y + c->h / 2 - 4, "-", 0xFFFFFFFF, 1);
        return 1;
    }
    case CT_CHRONPIC: {
        if (s_view < 0) return 1;
        if (s_pic_idx != s_view) {
            fe_img_free(&s_pic);
            char rel[48];
            snprintf(rel, sizeof(rel), "chron/%s.img", s_name[s_view]);
            fe_img_load(&s_pic, rel);
            s_pic_idx = s_view;
        }
        if (!s_pic.px) return 1;
        /* fit, keeping the aspect (posters are taller than the box) */
        float sx = (float)c->w / s_pic.w, sy = (float)c->h / s_pic.h, s = sx < sy ? sx : sy;
        int w = (int)(s_pic.w * s), h = (int)(s_pic.h * s);
        fe_img_draw(&s_pic, c->x + (c->w - w) / 2, c->y + (c->h - h) / 2, w, h, 0xFFFFFFFF);
        return 1;
    }
    case CT_CHRONICON: {
        items_build();
        char t = s_view >= 0 ? s_name[s_view][0] : 'p';
        int m = 0;
        for (int i = 0; i < s_nitem; i++) {
            if (s_name[s_item[i]][0] != t) continue;
            if (m++ != c->ex[0]) continue;
            if (s_icon[i].px) fe_img_draw(&s_icon[i], c->x, c->y, c->w, c->h, 0xFFFFFFFF);
            if (focused || s_item[i] == s_view)
                fe_rect(c->x, c->y + c->h, c->w, 1, focused ? 0xFF00BBFF : 0xFFFFFFFF);
        }
        return 1;
    }
    default:
        return 0;
    }
}

/* the viewer's icons exist only for items of the year */
int chronicle_enabled(const FeCtl *c) {
    if (c->type == CT_CHRONBOX) { items_build(); return s_nitem > 0; }
    if (c->type != CT_CHRONICON) return -1;
    items_build();
    char t = s_view >= 0 ? s_name[s_view][0] : 'p';
    int m = 0;
    for (int i = 0; i < s_nitem; i++) if (s_name[s_item[i]][0] == t) m++;
    return c->ex[0] < m;
}
