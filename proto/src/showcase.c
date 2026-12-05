/* Showcase: per-car pictures and stats (tools/fe_data.py build_showcase). The car record names its stats table
 * at +0x4d (FEData/Locale/<name>.loc -> fe/sc/<name>.str, Showcase.Text(n) = string n) and its photo set at
 * +0xe3 (FEData/Showcase/<code>.fsh -> fe/sc/<code>_<k>.img, ShowcasePicture number=k). The car is the one the
 * SHOWCASE.* callback named (dealer, used or owned car) or the quick race car. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fe.h"
#include "fe_game.h"

static int s_cat = -1, s_loaded = -2;
static uint8_t *s_str;
static int s_nstr;
static FeImg s_pic[8];

static void sc_free(void) {
    free(s_str);
    s_str = NULL;
    s_nstr = 0;
    for (int k = 0; k < 8; k++) fe_img_free(&s_pic[k]);
}

static void sc_load(void) {
    if (s_loaded == s_cat) return;
    sc_free();
    s_loaded = s_cat;
    const uint8_t *r = fg_car(s_cat);
    if (!r) return;
    char name[48], code[24], rel[96];
    snprintf(name, sizeof(name), "%.31s", (const char *)r + 0x4d);
    snprintf(code, sizeof(code), "%.15s", (const char *)r + 0xe3);
    for (char *p = name; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
    for (char *p = code; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
    snprintf(rel, sizeof(rel), "sc/%s.str", name);
    int n = 0;
    s_str = fg_load(rel, &n);
    if (s_str && (n < 8 || memcmp(s_str, "NF5S", 4))) { free(s_str); s_str = NULL; }
    if (s_str) memcpy(&s_nstr, s_str + 4, 4);
    for (int k = 0; k < 8; k++) {
        snprintf(rel, sizeof(rel), "sc/%s_%d.img", code, k);
        fe_img_load(&s_pic[k], rel);
    }
}

static const char *sc_str(int id) {
    if (!s_str) return "";
    const uint32_t *tab = (const uint32_t *)(s_str + 8);
    for (int i = 0; i < s_nstr; i++)
        if ((int)tab[i * 2] == id) return (const char *)(s_str + 8 + s_nstr * 8 + tab[i * 2 + 1]);
    return "";
}

void showcase_set(int cat) { s_cat = cat; }

int showcase_text(const char *acc, char *o, int n) {
    if (strncmp(acc, "Showcase.Text(", 14)) return 0;
    if (s_cat < 0) s_cat = g_race.car;
    sc_load();
    snprintf(o, n, "%s", sc_str(atoi(acc + 14)));
    return 1;
}

int showcase_draw_ctl(const FeCtl *c) {
    if (c->type != CT_SHOWPIC) return 0;
    if (s_cat < 0) s_cat = g_race.car;
    sc_load();
    int k = c->ex[0];
    if (k < 0) k = 0;   /* the animated picture: the first photo */
    if (k < 8 && s_pic[k].px) fe_img_draw(&s_pic[k], c->x, c->y, c->w, c->h, 0xFFFFFFFF);
    return 1;
}

/* ------------------------------------------------------------------ car compare */
/* CarCompare.Data(<k>CarCompareCar1|2) (0x4ca7xx): car record +0x324 + 2k (acceleration, top speed, braking,
   handling, overall; 0..100). Car 1 is the showcased car, car 2 the GenericCar2.Car selection. */
static int s_cmp2 = -1;

static int cmp_car(const char *acc) {
    if (s_cat < 0) s_cat = g_race.car;
    if (s_cmp2 < 0) s_cmp2 = s_cat;
    if (!strncmp(acc, "GenericCar2.Car", 15)) return s_cmp2;
    const char *p = strstr(acc, "CarCompareCar");
    return p && p[13] == '2' ? s_cmp2 : s_cat;
}

static int cmp_stat(const char *acc) {
    if (strncmp(acc, "CarCompare.Data(", 16)) return -1;
    int k = acc[16] - '0';
    const uint8_t *r = fg_car(cmp_car(acc));
    if (!r || k < 0 || k > 4) return -1;
    int16_t v;
    memcpy(&v, r + 0x324 + 2 * k, 2);
    return v;
}

int compare_text(const char *acc, char *o, int n) {
    int v = cmp_stat(acc);
    if (v >= 0) { snprintf(o, n, "%d", v); return 1; }
    if (!strncmp(acc, "GenericCar2.Car", 15)) { snprintf(o, n, "%s", fg_car_name(cmp_car(acc))); return 1; }
    return 0;
}

float compare_value(const char *acc) {
    int v = cmp_stat(acc);
    return v < 0 ? -1.0f : v / 100.0f;
}

int compare_step(const char *acc, int d) {
    if (strncmp(acc, "GenericCar2.Car", 15)) return 0;
    cmp_car(acc);
    int n = fg_ncars();
    for (int k = 0; k < n; k++) {
        s_cmp2 = ((s_cmp2 + d) % n + n) % n;
        if (fg_car_kind(s_cmp2) == 0) break;   /* the catalogue's real cars, not traffic or police */
    }
    return 1;
}

int compare_car3d_cat(const char *acc) {
    if (!strncmp(acc, "GenericCar2.Car", 15) || !strncmp(acc, "CarCompare.Data", 15)) return cmp_car(acc);
    return -2;
}

const char *compare_car3d(const char *acc) {
    if (!strncmp(acc, "GenericCar2.Car", 15) || !strncmp(acc, "CarCompare.Data", 15)) return fg_car_name(cmp_car(acc));
    return NULL;
}
